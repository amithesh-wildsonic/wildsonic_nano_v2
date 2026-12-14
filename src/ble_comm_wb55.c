/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Internal STM32WB55 BLE communication backend (replaces external AT-command BLE).
 * Implements the full ble_comm.h API over Zephyr Bluetooth + Nordic UART Service (NUS).
 */
#include "ble_comm.h"
#include "battery_monitor.h"
#include "console.h"
#include "main.h"
#include "recorder.h"
#include "rtc_calendar.h"
#include "scheduler.h"
#include "solar_calculator.h"
#include "wildsonic_trace.h"

#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <soc.h>
#include <stm32_ll_pwr.h>
#if defined(CONFIG_BT)
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#if defined(CONFIG_BT)
/* Nordic UART Service (NUS) UUIDs */
#define BT_UUID_NUS_VAL \
	BT_UUID_128_ENCODE(0x6e400001, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_RX_VAL \
	BT_UUID_128_ENCODE(0x6e400002, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_TX_VAL \
	BT_UUID_128_ENCODE(0x6e400003, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)

static struct bt_uuid_128 nus_svc_uuid = BT_UUID_INIT_128(BT_UUID_NUS_VAL);
static struct bt_uuid_128 nus_rx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_RX_VAL);
static struct bt_uuid_128 nus_tx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_TX_VAL);
#endif

#define BLE_COMM_STACK_SIZE 2048
#define BLE_RX_RB_SIZE      512
#define BLE_TX_RB_SIZE      512
/* BLE advertising intervals use 0.625 ms units: 1000 ms / 0.625 ms = 1600. */
#define WILDSONIC_BLE_ADV_INTERVAL_1S 1600U

static K_MUTEX_DEFINE(s_ble_report_mutex);
static K_SEM_DEFINE(s_ble_rx_sem, 0, 1);
RING_BUF_DECLARE(s_ble_rx_rb, BLE_RX_RB_SIZE);
RING_BUF_DECLARE(s_ble_tx_rb, BLE_TX_RB_SIZE);

static K_THREAD_STACK_DEFINE(s_ble_stack, BLE_COMM_STACK_SIZE);
static struct k_thread s_ble_thread;
static bool s_ble_thread_started = false;

static bool s_bt_ready = false;
static bool s_ble_connected = false;
static bool s_nus_notify_enabled = false;
static bool s_pairing_window_active = false;
/* Match the normal WildSonic behavior: the device accepts BLE connections
 * after boot and after a client disconnects. BLEPAIR LOCK can disable it. */
static bool s_advertising_connectable = true;
static bool s_lock_pending_on_disconnect = false;
static bool s_name_update_pending = false;
static bool s_ble_test_capture_enabled = false;
static int64_t s_pairing_window_end_ms = 0;

#if defined(CONFIG_BT)
static struct bt_conn *s_current_conn = NULL;
#endif
static char s_adv_name[16] = "WS:XXX-00";

static char s_ble_cmd_buf[BLE_UART_CMD_MAX_LEN];
static size_t s_ble_cmd_len = 0;
static bool s_ble_last_was_cr = false;
static bool s_ble_discard_until_terminator = false;

static void ble_lock_work_fn(struct k_work *work);
static K_WORK_DEFINE(s_ble_lock_work, ble_lock_work_fn);

static void ble_comm_process_line(char *line)
{
	if (!line) {
		return;
	}
	char *p = line;
	while (*p && isspace((unsigned char)*p)) {
		p++;
	}
	size_t len = strlen(p);
	while (len > 0 && isspace((unsigned char)p[len - 1])) {
		p[--len] = '\0';
	}
	if (len == 0) {
		return;
	}

	if (strcasecmp(p, "GET_DEV_INFO") == 0 || strcasecmp(p, "DEVINFO") == 0) {
		ble_comm_send_dev_info();
		return;
	}
	if (strcasecmp(p, "GET_STATUS_INFO") == 0 || strcasecmp(p, "STATUS") == 0 ||
	    strcasecmp(p, "GET_STATUS") == 0) {
		ble_comm_send_status_info();
		return;
	}

	if (!console_is_command_supported(p)) {
		TRACE("BLE RX ignored: unrecognized command line");
		return;
	}

	char resp_buf[128] = {0};
	int rc = console_process_line_source(p, true, resp_buf, sizeof(resp_buf));
	if (rc == 0) {
		if (resp_buf[0] != '\0') {
			ble_comm_printf("%s\r\n", resp_buf);
		} else {
			ble_comm_printf("OK\r\n");
		}
	} else {
		ble_comm_printf("ERR %d\r\n", rc);
	}
}

static void ble_comm_handle_rx_byte(char c)
{
	if (s_ble_discard_until_terminator) {
		if (c == '\r' || c == '\n') {
			s_ble_last_was_cr = (c == '\r');
			s_ble_cmd_len = 0;
			memset(s_ble_cmd_buf, 0, sizeof(s_ble_cmd_buf));
			s_ble_discard_until_terminator = false;
		}
		return;
	}

	if (c == '\r' || c == '\n') {
		if (c == '\n' && s_ble_last_was_cr) {
			s_ble_last_was_cr = false;
			return;
		}
		s_ble_last_was_cr = (c == '\r');
		if (s_ble_cmd_len > 0) {
			s_ble_cmd_buf[s_ble_cmd_len] = '\0';
			ble_comm_process_line(s_ble_cmd_buf);
		}
		s_ble_cmd_len = 0;
		memset(s_ble_cmd_buf, 0, sizeof(s_ble_cmd_buf));
		return;
	}

	if ((!isprint((unsigned char)c) && c != '\t') || c == '\0') {
		s_ble_cmd_len = 0;
		memset(s_ble_cmd_buf, 0, sizeof(s_ble_cmd_buf));
		s_ble_discard_until_terminator = true;
		s_ble_last_was_cr = false;
		return;
	}

	s_ble_last_was_cr = false;
	if (s_ble_cmd_len >= sizeof(s_ble_cmd_buf) - 1) {
		s_ble_discard_until_terminator = true;
		return;
	}
	s_ble_cmd_buf[s_ble_cmd_len++] = c;
}

#if defined(CONFIG_BT)
static ssize_t nus_rx_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			       const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(offset);
	ARG_UNUSED(flags);

	if (len > 0 && buf != NULL) {
		ring_buf_put(&s_ble_rx_rb, (const uint8_t *)buf, len);
		k_sem_give(&s_ble_rx_sem);
	}
	return len;
}

static void nus_tx_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	s_nus_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(nus_svc,
	BT_GATT_PRIMARY_SERVICE(&nus_svc_uuid),
	BT_GATT_CHARACTERISTIC(&nus_tx_uuid.uuid,
			       BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_NONE,
			       NULL, NULL, NULL),
	BT_GATT_CCC(nus_tx_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&nus_rx_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE,
			       NULL, nus_rx_write_cb, NULL),
);

static int start_advertising(bool connectable)
{
	if (!s_bt_ready) {
		return -ENODEV;
	}

	(void)bt_le_adv_stop();

	struct wildsonic_config *cfg = console_get_config();
	(void)ble_comm_build_advertised_name(cfg ? cfg->device_name : NULL,
					     cfg ? cfg->serial_number : NULL,
					     s_adv_name, sizeof(s_adv_name));

	const struct bt_data ad[] = {
		BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
		BT_DATA(BT_DATA_NAME_COMPLETE, s_adv_name, strlen(s_adv_name)),
	};

	const struct bt_data sd[] = {
		BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_VAL),
	};

	const uint32_t opts = connectable ? BT_LE_ADV_OPT_CONN : BT_LE_ADV_OPT_SCANNABLE;
	const struct bt_le_adv_param adv_param =
		BT_LE_ADV_PARAM_INIT(opts, WILDSONIC_BLE_ADV_INTERVAL_1S,
				     WILDSONIC_BLE_ADV_INTERVAL_1S, NULL);

	return bt_le_adv_start(&adv_param, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
}

static void on_connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		return;
	}
	s_current_conn = bt_conn_ref(conn);
	s_ble_connected = true;
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(reason);
	if (s_current_conn) {
		bt_conn_unref(s_current_conn);
		s_current_conn = NULL;
	}
	s_ble_connected = false;
	s_nus_notify_enabled = false;

	if (s_lock_pending_on_disconnect) {
		s_lock_pending_on_disconnect = false;
		s_pairing_window_active = false;
	}
	if (s_name_update_pending) {
		s_name_update_pending = false;
	}
	(void)start_advertising(s_advertising_connectable);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = on_connected,
	.disconnected = on_disconnected,
};
#else
static int start_advertising(bool connectable)
{
	ARG_UNUSED(connectable);
	return 0;
}
#endif /* CONFIG_BT */

static void ble_lock_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	ble_comm_lock_pairing();
}

static void ble_comm_thread_fn(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (1) {
		k_timeout_t wait = K_FOREVER;
		if (s_pairing_window_active) {
			int64_t remaining_ms = s_pairing_window_end_ms - k_uptime_get();
			wait = (remaining_ms <= 0) ? K_NO_WAIT : K_MSEC(remaining_ms);
		}
		int ret = k_sem_take(&s_ble_rx_sem, wait);

		if (s_pairing_window_active && k_uptime_get() >= s_pairing_window_end_ms) {
			s_pairing_window_active = false;
			s_advertising_connectable = false;
			if (s_ble_connected) {
				s_lock_pending_on_disconnect = true;
			} else {
				k_work_submit(&s_ble_lock_work);
			}
		}

		if (ret == 0) {
			uint8_t buf[64];
			uint32_t got;
			while ((got = ring_buf_get(&s_ble_rx_rb, buf, sizeof(buf))) > 0) {
				for (uint32_t i = 0; i < got; i++) {
					ble_comm_handle_rx_byte((char)buf[i]);
				}
			}
		}
	}
}

static void wb55_cpu2_shutdown(void)
{
#if defined(CONFIG_SOC_SERIES_STM32WBX)
	LL_PWR_DisableBootC2();
	LL_C2_PWR_DisableInternWU();
	LL_C2_PWR_SetPowerMode(LL_PWR_MODE_SHUTDOWN);
#endif
}

int ble_comm_init(const struct device *uart_dev)
{
	ARG_UNUSED(uart_dev);

	if (!s_ble_thread_started) {
		k_thread_create(&s_ble_thread, s_ble_stack, BLE_COMM_STACK_SIZE,
				ble_comm_thread_fn, NULL, NULL, NULL,
				K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
		k_thread_name_set(&s_ble_thread, "ble_comm");
		s_ble_thread_started = true;
	}

#if defined(CONFIG_BT)
	int err = bt_enable(NULL);
	if (err && err != -EALREADY) {
		TRACE("Internal BLE bt_enable failed: %d (CR4=0x%08x BDCR=0x%08x EXTCFGR=0x%08x C1MR=0x%08x C2TOC1SR=0x%08x)",
		      err, (unsigned int)PWR->CR4, (unsigned int)RCC->BDCR,
		      (unsigned int)RCC->EXTCFGR, (unsigned int)IPCC->C1MR,
		      (unsigned int)IPCC->C2TOC1SR);
		wb55_cpu2_shutdown();
		return err;
	}

	s_bt_ready = true;
	err = start_advertising(s_advertising_connectable);
	if (err) {
		TRACE("Internal BLE adv start failed: %d", err);
	} else {
		TRACE("Internal BLE initialized (%s)", s_adv_name);
	}
#else
	wb55_cpu2_shutdown();
	TRACE("Internal BLE disabled (CONFIG_BT=n)");
#endif
	return 0;
}

bool ble_comm_is_uart_ready(void) { return s_bt_ready; }
bool ble_comm_is_supervisor_online(void) { return s_bt_ready; }
bool ble_comm_is_active(void) { return s_bt_ready; }
bool ble_comm_is_connected(void) { return s_ble_connected; }
bool ble_comm_is_module_awake(void) { return s_bt_ready; }
bool ble_comm_is_pairing_window_active(void) { return s_pairing_window_active; }

uint32_t ble_comm_get_pairing_window_remaining(void)
{
	if (!s_pairing_window_active) {
		return 0;
	}
	int64_t rem = s_pairing_window_end_ms - k_uptime_get();
	return (rem > 0) ? (uint32_t)(rem / 1000) : 0;
}

void ble_comm_open_pairing_window(uint32_t seconds)
{
	if (seconds == 0) {
		seconds = BLE_PAIR_WINDOW_DEFAULT_SECONDS;
	} else if (seconds > BLE_PAIR_WINDOW_MAX_SECONDS) {
		seconds = BLE_PAIR_WINDOW_MAX_SECONDS;
	}
	s_pairing_window_active = true;
	s_advertising_connectable = true;
	s_lock_pending_on_disconnect = false;
	s_pairing_window_end_ms = k_uptime_get() + (int64_t)seconds * 1000;
	if (!s_ble_connected) {
		(void)start_advertising(true);
	}
	/* Wake the BLE worker so it can sleep until the new window deadline. */
	k_sem_give(&s_ble_rx_sem);
}

void ble_comm_lock_pairing(void)
{
	s_pairing_window_active = false;
	s_advertising_connectable = false;
	if (s_ble_connected) {
		s_lock_pending_on_disconnect = true;
	} else {
		s_lock_pending_on_disconnect = false;
		(void)start_advertising(false);
	}
}

int ble_comm_build_advertised_name(const char *dname, const char *sn, char *out, size_t max_len)
{
	if (!out || max_len < 13) {
		return -EINVAL;
	}
	char clean_dname[7] = {0};
	char clean_sn[4] = {0};

	if (dname) {
		size_t j = 0;
		for (size_t i = 0; dname[i] != '\0' && j < 6; i++) {
			if (isalnum((unsigned char)dname[i])) {
				clean_dname[j++] = dname[i];
			}
		}
	}
	if (clean_dname[0] == '\0') {
		strcpy(clean_dname, "XXX");
	}

	if (sn) {
		size_t j = 0;
		for (size_t i = 0; sn[i] != '\0' && j < 3; i++) {
			if (isalnum((unsigned char)sn[i])) {
				clean_sn[j++] = sn[i];
			}
		}
	}
	if (clean_sn[0] == '\0') {
		strcpy(clean_sn, "00");
	}

	int n = snprintf(out, max_len, "WS:%s-%s", clean_dname, clean_sn);
	if (n < 0 || (size_t)n >= max_len || n > 12) {
		return -EINVAL;
	}
	return 0;
}

void ble_comm_notify_name_changed(void)
{
	if (s_ble_connected) {
		s_name_update_pending = true;
	} else {
		ble_comm_apply_advertised_name();
	}
}

void ble_comm_apply_advertised_name(void)
{
	if (!s_bt_ready || s_ble_connected) {
		return;
	}
	(void)start_advertising(s_advertising_connectable);
}

uint32_t ble_comm_calc_fingerprint(const char *adv_name, const char *pin,
				   uint8_t ws_mode, uint8_t slpm,
				   uint8_t adty, uint8_t type)
{
	uint32_t h = 2166136261U;
	const char *parts[2] = { adv_name ? adv_name : "", pin ? pin : "" };
	for (int p = 0; p < 2; p++) {
		for (const char *s = parts[p]; *s; s++) {
			h ^= (uint8_t)*s;
			h *= 16777619U;
		}
	}
	const uint8_t vals[4] = { ws_mode, slpm, adty, type };
	for (int i = 0; i < 4; i++) {
		h ^= vals[i];
		h *= 16777619U;
	}
	return h;
}

int ble_comm_send_cmd_expect(const char *cmd, const char *expected_ack,
			     char *resp_out, size_t resp_max, uint32_t timeout_ms)
{
	ARG_UNUSED(cmd);
	ARG_UNUSED(expected_ack);
	ARG_UNUSED(resp_out);
	ARG_UNUSED(resp_max);
	ARG_UNUSED(timeout_ms);
	return 0;
}

int ble_comm_query_sleep_policy(uint8_t *mode)
{
	if (mode) {
		*mode = 1;
	}
	return 0;
}

int ble_comm_set_sleep_policy(uint8_t mode)
{
	ARG_UNUSED(mode);
	return 0;
}

int ble_comm_query_adv_type(uint8_t *adty)
{
	if (adty) {
		*adty = s_advertising_connectable ? 0 : 2;
	}
	return 0;
}

int ble_comm_tx(const uint8_t *data, size_t len)
{
	if (!data || len == 0) {
		return 0;
	}
	if (s_ble_test_capture_enabled) {
		ring_buf_put(&s_ble_tx_rb, data, len);
	}
	if (!s_ble_connected || !s_nus_notify_enabled) {
		return (int)len;
	}
#if defined(CONFIG_BT)
	if (!s_current_conn) {
		return (int)len;
	}
	uint16_t mtu = bt_gatt_get_mtu(s_current_conn);
	uint16_t max_chunk = (mtu > 3U) ? (mtu - 3U) : 20U;
	if (max_chunk > 240U) {
		max_chunk = 240U;
	}

	size_t off = 0;
	while (off < len) {
		uint16_t chunk = (uint16_t)MIN(len - off, max_chunk);
		int err = bt_gatt_notify(s_current_conn, &nus_svc.attrs[1], data + off, chunk);
		if (err) {
			return err;
		}
		off += chunk;
	}
#endif
	return (int)len;
}

int ble_comm_printf(const char *format, ...)
{
	char buf[256];
	va_list ap;
	va_start(ap, format);
	int n = vsnprintf(buf, sizeof(buf), format, ap);
	va_end(ap);
	if (n <= 0) {
		return n;
	}
	size_t len = ((size_t)n >= sizeof(buf)) ? (sizeof(buf) - 1U) : (size_t)n;
	return ble_comm_tx((const uint8_t *)buf, len);
}

void ble_comm_suspend(void) {}
void ble_comm_resume(void) {}

void ble_comm_send_dev_info(void)
{
	if (k_mutex_lock(&s_ble_report_mutex, K_MSEC(2000)) != 0) {
		return;
	}

	struct wildsonic_config *cfg = console_get_config();
	struct app_settings *settings = main_get_settings();
	if (!recorder_is_active()) {
		battery_monitor_refresh_now();
	}
	struct battery_status battery;
	battery_monitor_get_status(&battery);
	uint32_t sleep_sec = cfg ? cfg->sleep_pause_interval
				 : (settings ? settings->sleep_seconds : 60U);

	ble_comm_printf("SAMF %u\r\n", cfg->sampling_rate);
	ble_comm_printf("BTPS %u\r\n", cfg->audio_sampling_width);
	ble_comm_printf("NUMCH %u\r\n", cfg->num_audio_channels);
	ble_comm_printf("GAIN %d\r\n", cfg->mic_gain_times_ten);
	ble_comm_printf("LCUTOFF %u\r\n", cfg->lower_cutoff_frequency);
	ble_comm_printf("UCUTOFF %u\r\n", cfg->upper_cutoff_frequency);
	ble_comm_printf("RECT %u\r\n", cfg->recording_length);
	ble_comm_printf("SLEEP %u\r\n", sleep_sec);
	ble_comm_printf("VER 1.2.0, SHA d7a4f91, DT %s %s\r\n", __DATE__, __TIME__);

	uint64_t sd_used = 0, sd_total = 0;
	(void)recorder_get_sd_space(&sd_used, &sd_total);
	ble_comm_printf("SDUSED %llu, SDCAP %llu\r\n",
			(unsigned long long)sd_used, (unsigned long long)sd_total);

	const char *fldr_str = (cfg->folder_structure == 1) ? "daily" :
			       ((cfg->folder_structure == 2) ? "hourly" : "flat");
	ble_comm_printf("FLDR %s\r\n", fldr_str);

	ble_comm_printf("VBATT %s", (battery.valid_measurement && (battery.valid_fields & BATTERY_VALID_VOLTAGE)) ? "" : "N/A");
	if (battery.valid_measurement && (battery.valid_fields & BATTERY_VALID_VOLTAGE)) {
		ble_comm_printf("%u", battery.voltage_mv);
	}
	ble_comm_printf(", CBATT ");
	if (battery.valid_measurement && (battery.valid_fields & BATTERY_VALID_CURRENT)) {
		ble_comm_printf("%d", battery.current_ma);
	} else {
		ble_comm_printf("N/A");
	}
	ble_comm_printf(", REMBATT ");
	if (battery.valid_measurement && (battery.valid_fields & BATTERY_VALID_REMAINING_CAPACITY)) {
		ble_comm_printf("%u\r\n", battery.remaining_capacity_mah);
	} else {
		ble_comm_printf("N/A\r\n");
	}
	ble_comm_printf("NBAT 1\r\n");

	struct rtc_calendar_time now_cal;
	if (rtc_calendar_get(&now_cal) == 0 && rtc_calendar_is_valid()) {
		time_t cur_loc = scheduler_calendar_to_epoch(&now_cal) + cfg->time_zone_offset;
		struct rtc_calendar_time loc_cal;
		scheduler_epoch_to_calendar(cur_loc, &loc_cal);
		char tz_sign = (cfg->time_zone_offset < 0) ? '-' : '+';
		int32_t tz_abs = (cfg->time_zone_offset < 0) ? -cfg->time_zone_offset : cfg->time_zone_offset;
		ble_comm_printf("DATETIME %04d-%02d-%02d %02d:%02d:%02d.%03d %c%02d:%02d\r\n",
				loc_cal.year, loc_cal.month, loc_cal.day,
				loc_cal.hour, loc_cal.min, loc_cal.sec,
				now_cal.subsec, tz_sign, (uint16_t)(tz_abs / 3600),
				(uint16_t)((tz_abs % 3600) / 60));
		ble_comm_printf("TIMEZONE %c%02d:%02d\r\n", tz_sign,
				(uint16_t)(tz_abs / 3600), (uint16_t)((tz_abs % 3600) / 60));
	} else {
		ble_comm_printf("DATETIME N/A\r\nTIMEZONE +00:00\r\n");
	}

	struct schedule_config scfg;
	scheduler_get_config(&scfg);
	if (scfg.start_date.year == 0 || scfg.end_date.year == 0) {
		ble_comm_printf("DATERANGE 9999/99/99-9999/99/99\r\n");
	} else {
		ble_comm_printf("DATERANGE %04u/%02u/%02u-%04u/%02u/%02u\r\n",
				scfg.start_date.year, scfg.start_date.month, scfg.start_date.day,
				scfg.end_date.year, scfg.end_date.month, scfg.end_date.day);
	}

	ble_comm_printf("SUNMODE Disabled\r\n");
	for (int i = 0; i < 10; i++) {
		uint32_t s = scfg.tod_ranges[i].start_second;
		uint32_t e = scfg.tod_ranges[i].end_second;
		ble_comm_printf("TIMEOFDAY %d %02d:%02d:%02d-%02d:%02d:%02d\r\n", i,
				s / 3600, (s / 60) % 60, s % 60,
				e / 3600, (e / 60) % 60, e % 60);
	}

	ble_comm_printf("MODEL WS-STM32WB55\r\n");
	ble_comm_printf("FWVER 1.2.0-BLE\r\n");
	ble_comm_printf("MIC ANALOG\r\n");
	ble_comm_printf("BATTCAP 0\r\n");
	ble_comm_printf("TEMP 0.00, HUMID 0.00\r\n");

	k_mutex_unlock(&s_ble_report_mutex);
}

void ble_comm_send_status_info(void)
{
	if (k_mutex_lock(&s_ble_report_mutex, K_MSEC(2000)) != 0) {
		return;
	}
	uint64_t sd_used = 0, sd_total = 0;
	(void)recorder_get_sd_space(&sd_used, &sd_total);
	ble_comm_printf("SDUSED %llu, SDCAP %llu\r\n",
			(unsigned long long)sd_used, (unsigned long long)sd_total);
	ble_comm_printf("TEMP 0.00, HUMID 0.00\r\n");
	k_mutex_unlock(&s_ble_report_mutex);
}

int ble_comm_feed_rx_bytes(const uint8_t *data, size_t len)
{
	if (!data || len == 0) {
		return 0;
	}
	for (size_t i = 0; i < len; i++) {
		ble_comm_handle_rx_byte((char)data[i]);
	}
	return (int)len;
}

int ble_comm_drain_tx_bytes(uint8_t *buf, size_t max_len)
{
	if (!buf || max_len == 0) {
		return 0;
	}
	return (int)ring_buf_get(&s_ble_tx_rb, buf, max_len);
}

void ble_comm_set_test_capture(bool enabled) { s_ble_test_capture_enabled = enabled; }
void ble_comm_reset_test_state(void)
{
	s_ble_cmd_len = 0;
	memset(s_ble_cmd_buf, 0, sizeof(s_ble_cmd_buf));
	s_ble_last_was_cr = false;
	s_ble_discard_until_terminator = false;
	ring_buf_reset(&s_ble_rx_rb);
	ring_buf_reset(&s_ble_tx_rb);
}

int ble_comm_get_stack_free(size_t *total_bytes, size_t *unused_bytes)
{
	if (total_bytes) {
		*total_bytes = BLE_COMM_STACK_SIZE;
	}
	if (!unused_bytes) {
		return -EINVAL;
	}
	if (!s_ble_thread_started) {
		*unused_bytes = BLE_COMM_STACK_SIZE;
		return -ENODEV;
	}
	return k_thread_stack_space_get(&s_ble_thread, unused_bytes);
}
