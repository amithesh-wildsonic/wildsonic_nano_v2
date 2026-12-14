/* SPDX-License-Identifier: Apache-2.0 */
#include "wildsonic_trace.h"
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(__ZEPHYR__)
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_core.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log_output.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/ring_buffer.h>
#if defined(CONFIG_FILE_SYSTEM)
#include <zephyr/fs/fs.h>
#include "rtc_calendar.h"
#include "scheduler.h"
#endif

#define TRACE_LINE_MAX      200U
#define TRACE_RAW_MAX       512U
#define TRACE_RB_BYTES      768U
#define TRACE_BIN_RB_BYTES  512U
#define TRACE_SD_SLACK_BYTES (1024ULL * 1024ULL) /* 1 MiB slack space per StorageTask.cpp */
#define TRACE_PUMP_STACK    2048U
#define TRACE_PUMP_PRIORITY 12

static const struct device *const s_console_dev =
	DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

K_MUTEX_DEFINE(s_trace_tx_mutex);
RING_BUF_DECLARE(s_trace_rb, TRACE_RB_BYTES);
static struct k_spinlock s_rb_lock;
static K_SEM_DEFINE(s_trace_sem, 0, K_SEM_MAX_LIMIT);

static K_THREAD_STACK_DEFINE(s_trace_pump_stack, TRACE_PUMP_STACK);
static struct k_thread s_trace_pump_thread;
static k_tid_t s_trace_pump_tid = NULL;

static atomic_t s_async_enabled = ATOMIC_INIT(0);
static atomic_t s_pump_started = ATOMIC_INIT(0);
static atomic_t s_print_dropped = ATOMIC_INIT(0);
static atomic_t s_sd_trace_paused = ATOMIC_INIT(0);
static atomic_t s_bin_dropped = ATOMIC_INIT(0);
static volatile bool s_panic_mode = false;

static uint8_t s_bin_log_buf[TRACE_BIN_RB_BYTES];
static uint16_t s_bin_saved_offset = 0;
static uint16_t s_bin_write_offset = 0;
static uint16_t s_bin_bytes = 0;
K_MUTEX_DEFINE(s_trace_bin_sd_mutex);

static uint16_t trace_bin_pack_entry(uint8_t *dst, size_t dst_cap,
				     uint16_t file_id, uint16_t line,
				     int64_t timestamp, const char *msg)
{
	if (!dst || !msg) {
		return 0;
	}
	size_t msg_len = strlen(msg);
	while (msg_len > 0U && (msg[msg_len - 1U] == '\n' || msg[msg_len - 1U] == '\r')) {
		msg_len--;
	}
	if (msg_len > 180U) {
		msg_len = 180U;
	}
	uint16_t value_size = (uint16_t)(msg_len + 1U);
	uint16_t header_size = (uint16_t)sizeof(struct wildsonic_trace_log_hdr);
	uint16_t data_size = header_size + (uint16_t)sizeof(uint16_t) + value_size;
	uint32_t pad_align = sizeof(uint32_t) - (data_size & (sizeof(uint32_t) - 1U));
	if (pad_align == sizeof(uint32_t)) {
		pad_align = 0;
	}
	uint16_t entry_size = data_size + (uint16_t)pad_align;
	if (entry_size > dst_cap) {
		return 0;
	}

	memset(dst, 0, entry_size);
	struct wildsonic_trace_log_hdr *hdr = (struct wildsonic_trace_log_hdr *)dst;
	hdr->entry_size = entry_size;
	hdr->core = 0;
	hdr->rsvd0 = 0;
	hdr->trace_file_number = file_id;
	hdr->line_number = line;
	hdr->time = timestamp;

	uint8_t *p = dst + header_size;
	memcpy(p, &value_size, sizeof(value_size));
	p += sizeof(value_size);
	if (msg_len > 0U) {
		memcpy(p, msg, msg_len);
	}
	p[msg_len] = '\0';
	return entry_size;
}

static void trace_bin_queue_msg(uint16_t file_id, uint16_t line, int64_t timestamp, const char *msg)
{
	uint8_t tmp[224];
	uint16_t entry_size = trace_bin_pack_entry(tmp, sizeof(tmp), file_id, line, timestamp, msg);
	if (entry_size == 0U) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&s_rb_lock);
	uint16_t space_to_wrap = (uint16_t)(TRACE_BIN_RB_BYTES - s_bin_write_offset);
	uint16_t space_to_full = (uint16_t)(TRACE_BIN_RB_BYTES - s_bin_bytes);
	uint16_t space = (space_to_wrap < space_to_full) ? space_to_wrap : space_to_full;

	if (entry_size > space &&
	    entry_size > space_to_wrap &&
	    entry_size <= (uint16_t)(space_to_full - space_to_wrap)) {
		/* Zero out tail padding so trace_parse skips wrap boundary cleanly */
		memset(&s_bin_log_buf[s_bin_write_offset], 0, space_to_wrap);
		s_bin_write_offset = 0;
		s_bin_bytes = (uint16_t)(s_bin_bytes + space_to_wrap);
		space_to_wrap = TRACE_BIN_RB_BYTES;
		space_to_full = (uint16_t)(TRACE_BIN_RB_BYTES - s_bin_bytes);
		space = (space_to_wrap < space_to_full) ? space_to_wrap : space_to_full;
	}

	if (entry_size <= space) {
		memcpy(&s_bin_log_buf[s_bin_write_offset], tmp, entry_size);
		s_bin_write_offset = (uint16_t)(s_bin_write_offset + entry_size);
		if (s_bin_write_offset >= TRACE_BIN_RB_BYTES) {
			s_bin_write_offset = 0;
		}
		s_bin_bytes = (uint16_t)(s_bin_bytes + entry_size);
	} else {
		atomic_inc(&s_bin_dropped);
	}
	k_spin_unlock(&s_rb_lock, key);
}

static int64_t trace_bin_current_epoch(void)
{
#if defined(CONFIG_FILE_SYSTEM)
	if (!k_is_in_isr()) {
		struct rtc_calendar_time now_cal;
		if (rtc_calendar_get(&now_cal) == 0 && rtc_calendar_is_valid()) {
			return (int64_t)scheduler_calendar_to_epoch(&now_cal);
		}
	}
#endif
	return (int64_t)(k_uptime_get() / 1000LL);
}

static void uart_write_bytes(const char *buf, size_t len)
{
	if (!buf || len == 0) {
		return;
	}

	bool uart_ok = (s_console_dev != NULL) && device_is_ready(s_console_dev);
	if (uart_ok) {
		for (size_t i = 0; i < len; i++) {
			if (buf[i] == '\n') {
				uart_poll_out(s_console_dev, '\r');
			}
			uart_poll_out(s_console_dev, (unsigned char)buf[i]);
		}
	} else {
		for (size_t i = 0; i < len; i++) {
			printk("%c", buf[i]);
		}
	}
}

static void drain_rb_locked(void)
{
	uint8_t chunk[64];

	while (1) {
		k_spinlock_key_t key = k_spin_lock(&s_rb_lock);
		uint32_t got = ring_buf_get(&s_trace_rb, chunk, sizeof(chunk));
		k_spin_unlock(&s_rb_lock, key);
		if (got == 0) {
			break;
		}
		uart_write_bytes((const char *)chunk, got);
	}
}

static void submit_formatted(const char *buf, size_t len)
{
	if (!buf || len == 0) {
		return;
	}

	if (!s_panic_mode && atomic_get(&s_async_enabled) != 0) {
		bool queued = false;
		k_spinlock_key_t key = k_spin_lock(&s_rb_lock);
		if (ring_buf_space_get(&s_trace_rb) >= (uint32_t)len) {
			(void)ring_buf_put(&s_trace_rb, (const uint8_t *)buf, (uint32_t)len);
			queued = true;
		} else {
			atomic_inc(&s_print_dropped);
		}
		k_spin_unlock(&s_rb_lock, key);
		if (queued) {
			k_sem_give(&s_trace_sem);
		}
		return;
	}

	/* Synchronous boot / panic / pre-sleep path */
	if (k_is_in_isr() || s_panic_mode) {
		uart_write_bytes(buf, len);
		return;
	}

	k_mutex_lock(&s_trace_tx_mutex, K_FOREVER);
	drain_rb_locked();
	uart_write_bytes(buf, len);
	k_mutex_unlock(&s_trace_tx_mutex);
}

#if defined(CONFIG_LOG) && !defined(CONFIG_LOG_BACKEND_UART)
static uint8_t s_log_out_buf[64];
static char s_log_line_buf[160];
static size_t s_log_line_len = 0;

static void flush_log_line(void)
{
	if (s_log_line_len == 0) {
		return;
	}
	s_log_line_buf[s_log_line_len] = '\0';
	char prefix[32];
	int plen = snprintf(prefix, sizeof(prefix), "C:0 [F:(sdmmc), L:0] ");
	if (plen > 0) {
		uart_write_bytes(prefix, (size_t)plen);
	}
	uart_write_bytes(s_log_line_buf, s_log_line_len);
	uart_write_bytes("\n", 1);
	s_log_line_len = 0;
}

static int wildsonic_log_char_out(uint8_t *data, size_t length, void *ctx)
{
	ARG_UNUSED(ctx);

	for (size_t i = 0; i < length; i++) {
		char c = (char)data[i];
		if (c == '\r') {
			continue;
		}
		if (c == '\n') {
			flush_log_line();
		} else if (s_log_line_len < sizeof(s_log_line_buf) - 1U) {
			s_log_line_buf[s_log_line_len++] = c;
		}
	}
	return (int)length;
}

LOG_OUTPUT_DEFINE(s_wildsonic_log_output, wildsonic_log_char_out,
		  s_log_out_buf, sizeof(s_log_out_buf));

static void ws_log_process(const struct log_backend *const backend,
			   union log_msg_generic *msg)
{
	ARG_UNUSED(backend);
	uint32_t flags = LOG_OUTPUT_FLAG_LEVEL | LOG_OUTPUT_FLAG_CRLF_LFONLY;

	log_output_msg_process(&s_wildsonic_log_output, &msg->log, flags);
	if (s_log_line_len > 0) {
		flush_log_line();
	}
}

static void ws_log_dropped(const struct log_backend *const backend, uint32_t cnt)
{
	ARG_UNUSED(backend);
	atomic_add(&s_print_dropped, (atomic_val_t)cnt);
}

static void ws_log_panic(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
	s_panic_mode = true;
	atomic_set(&s_async_enabled, 0);
}

static void ws_log_init(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
}

static const struct log_backend_api s_wildsonic_log_api = {
	.process = ws_log_process,
	.dropped = ws_log_dropped,
	.panic = ws_log_panic,
	.init = ws_log_init,
};

LOG_BACKEND_DEFINE(wildsonic_log, s_wildsonic_log_api, true);
#endif /* CONFIG_LOG && !CONFIG_LOG_BACKEND_UART */

static void trace_pump_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		/* Project trace producers signal this semaphore immediately. Keep a
		 * 100 ms fallback to drain Zephyr's deferred log queue, which has no
		 * notification wired to this pump. This cuts idle polling from 20 Hz
		 * to 10 Hz without changing log delivery semantics. */
		k_sem_take(&s_trace_sem, K_MSEC(100));

		k_mutex_lock(&s_trace_tx_mutex, K_FOREVER);
		drain_rb_locked();
#if defined(CONFIG_LOG)
		while (log_process()) {
		}
#endif
		k_mutex_unlock(&s_trace_tx_mutex);

		(void)wildsonic_trace_bin_flush();
	}
}

void wildsonic_trace_init(void)
{
	/* Statically initialized */
}

void wildsonic_trace_start_pump(void)
{
	if (atomic_cas(&s_pump_started, 0, 1)) {
		s_trace_pump_tid = k_thread_create(
			&s_trace_pump_thread, s_trace_pump_stack,
			K_THREAD_STACK_SIZEOF(s_trace_pump_stack),
			trace_pump_fn, NULL, NULL, NULL,
			TRACE_PUMP_PRIORITY, 0, K_NO_WAIT);
		k_thread_name_set(s_trace_pump_tid, "trc");
	}
	atomic_set(&s_async_enabled, 1);
}

void wildsonic_trace_set_async(bool enable)
{
	if (!enable) {
		atomic_set(&s_async_enabled, 0);
		wildsonic_trace_flush();
	} else {
		atomic_set(&s_async_enabled, 1);
		k_sem_give(&s_trace_sem);
	}
}

void wildsonic_trace_flush(void)
{
	if (k_is_in_isr()) {
		return;
	}
	k_mutex_lock(&s_trace_tx_mutex, K_FOREVER);
	drain_rb_locked();
#if defined(CONFIG_LOG)
	while (log_process()) {
	}
#endif
	k_mutex_unlock(&s_trace_tx_mutex);
}

uint32_t wildsonic_trace_get_dropped(void)
{
	return (uint32_t)atomic_get(&s_print_dropped);
}

void wildsonic_trace_emit(const char *file, int line, const char *fmt, ...)
{
	if (!file || !fmt) {
		return;
	}

	const char *slash = strrchr(file, '/');
	const char *base = slash ? slash + 1 : file;
	char buf[TRACE_LINE_MAX];

	int hdr = snprintf(buf, sizeof(buf), "C:0 [F:(%s), L:%d] ", base, line);
	if (hdr < 0) {
		return;
	}
	size_t pos = (size_t)hdr;
	if (pos >= sizeof(buf) - 2U) {
		pos = sizeof(buf) - 2U;
	}

	va_list ap;
	va_start(ap, fmt);
	int body = vsnprintf(&buf[pos], sizeof(buf) - pos - 1U, fmt, ap);
	va_end(ap);

	if (body > 0) {
		size_t avail = sizeof(buf) - pos - 1U;
		pos += ((size_t)body < avail) ? (size_t)body : (avail - 1U);
	}

	if (pos == 0 || buf[pos - 1U] != '\n') {
		buf[pos++] = '\n';
	}
	buf[pos] = '\0';

	if ((size_t)hdr < pos) {
		trace_bin_queue_msg(wildsonic_trace_file_to_id(file),
				    (uint16_t)line,
				    trace_bin_current_epoch(),
				    &buf[hdr]);
	}

	submit_formatted(buf, pos);
}

static char s_raw_format_buf[TRACE_RAW_MAX];

void wildsonic_raw_emit(const char *fmt, ...)
{
	if (!fmt) {
		return;
	}

	if (k_is_in_isr()) {
		char isr_buf[128];
		va_list ap;
		va_start(ap, fmt);
		int n = vsnprintf(isr_buf, sizeof(isr_buf), fmt, ap);
		va_end(ap);
		if (n > 0) {
			submit_formatted(isr_buf, (size_t)n < sizeof(isr_buf) ? (size_t)n : (sizeof(isr_buf) - 1U));
		}
		return;
	}

	k_mutex_lock(&s_trace_tx_mutex, K_FOREVER);
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(s_raw_format_buf, sizeof(s_raw_format_buf), fmt, ap);
	va_end(ap);

	if (n > 0) {
		size_t len = ((size_t)n < sizeof(s_raw_format_buf)) ? (size_t)n : (sizeof(s_raw_format_buf) - 1U);
		drain_rb_locked();
		uart_write_bytes(s_raw_format_buf, len);
	}
	k_mutex_unlock(&s_trace_tx_mutex);
}

int wildsonic_trace_get_stack_free(size_t *total_bytes, size_t *unused_bytes)
{
	if (total_bytes) {
		*total_bytes = TRACE_PUMP_STACK;
	}
	if (!unused_bytes) {
		return -EINVAL;
	}
	if (!s_trace_pump_tid) {
		*unused_bytes = TRACE_PUMP_STACK;
		return -ENODEV;
	}
	return k_thread_stack_space_get(s_trace_pump_tid, unused_bytes);
}

uint16_t wildsonic_trace_file_to_id(const char *filename)
{
	if (!filename) {
		return WS_TRACE_FILE_MAIN_CPP;
	}
	const char *slash = strrchr(filename, '/');
	const char *base = slash ? slash + 1 : filename;

	if (strstr(base, "main")) return WS_TRACE_FILE_MAIN_CPP;
	if (strstr(base, "console") || strstr(base, "scheduler") || strstr(base, "solar")) return WS_TRACE_FILE_ADMIN_TASK_CPP;
	if (strstr(base, "recorder") || strstr(base, "config_store") || strstr(base, "wav")) return WS_TRACE_FILE_STORAGE_TASK_CPP;
	if (strstr(base, "audio") || strstr(base, "dsp")) return WS_TRACE_FILE_AUDIO_TASK_CPP;
	if (strstr(base, "ble")) return WS_TRACE_FILE_BLE_COMM_CPP;
	if (strstr(base, "rtc")) return WS_TRACE_FILE_W_HAL_RTC_CPP;
	if (strstr(base, "sd_resilient") || strstr(base, "sd_fault") || strstr(base, "sdmmc")) return WS_TRACE_FILE_W_HAL_SD_CARD_CPP;
	if (strstr(base, "psram") || strstr(base, "rate_check")) return WS_TRACE_FILE_W_HAL_SPI_CPP;
	if (strstr(base, "fatal") || strstr(base, "system_assert") || strstr(base, "watchdog") || strstr(base, "retained")) return WS_TRACE_FILE_W_HAL_SYSTEM_CPP;
	if (strstr(base, "trace")) return WS_TRACE_FILE_W_HAL_UART_CPP;
	if (strstr(base, "battery") || strstr(base, "pm")) return WS_TRACE_FILE_W_HAL_PM_CPP;

	return WS_TRACE_FILE_MAIN_CPP;
}

void wildsonic_trace_set_sd_paused(bool paused)
{
	atomic_set(&s_sd_trace_paused, paused ? 1 : 0);
	if (paused && !k_is_in_isr()) {
		/* Ensure any in-flight flush finishes cleanly before SD unmount */
		k_mutex_lock(&s_trace_bin_sd_mutex, K_FOREVER);
		k_mutex_unlock(&s_trace_bin_sd_mutex);
	}
}

uint32_t wildsonic_trace_bin_get_dropped(void)
{
	return (uint32_t)atomic_get(&s_bin_dropped);
}

int wildsonic_trace_bin_flush(void)
{
#if defined(CONFIG_FILE_SYSTEM)
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	if (atomic_get(&s_sd_trace_paused) != 0) {
		return 0;
	}
	extern bool recorder_is_storage_mounted(void);
	extern bool recorder_is_active(void);
	if (!recorder_is_storage_mounted() || recorder_is_active()) {
		return 0;
	}

	k_spinlock_key_t key = k_spin_lock(&s_rb_lock);
	uint16_t pending = s_bin_bytes;
	k_spin_unlock(&s_rb_lock, key);
	if (pending == 0U) {
		return 0;
	}

	extern bool recorder_sd_fs_lock(int32_t timeout_ms);
	extern void recorder_sd_fs_unlock(void);
	if (!recorder_sd_fs_lock(50)) {
		return -EBUSY;
	}
	if (k_mutex_lock(&s_trace_bin_sd_mutex, K_MSEC(50)) != 0) {
		recorder_sd_fs_unlock();
		return -EBUSY;
	}
	if (atomic_get(&s_sd_trace_paused) != 0 ||
	    !recorder_is_storage_mounted() || recorder_is_active()) {
		k_mutex_unlock(&s_trace_bin_sd_mutex);
		recorder_sd_fs_unlock();
		return 0;
	}

	/* Enforce 1 MiB slack space so trace logs never exhaust card capacity */
	struct fs_statvfs sv;
	if (fs_statvfs("/SD:", &sv) == 0) {
		uint64_t free_bytes = (uint64_t)sv.f_bfree * (uint64_t)sv.f_frsize;
		if (free_bytes < TRACE_SD_SLACK_BYTES) {
			k_mutex_unlock(&s_trace_bin_sd_mutex);
			recorder_sd_fs_unlock();
			return -ENOSPC;
		}
	}

	struct fs_file_t fp;
	fs_file_t_init(&fp);
	int rc = fs_open(&fp, "/SD:/trace_log.bin", FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
	if (rc != 0) {
		k_mutex_unlock(&s_trace_bin_sd_mutex);
		recorder_sd_fs_unlock();
		return rc;
	}

	while (1) {
		key = k_spin_lock(&s_rb_lock);
		uint16_t saved_off = s_bin_saved_offset;
		uint16_t bytes = s_bin_bytes;
		uint16_t chunk_len = 0;
		if (bytes > 0U) {
			uint16_t to_end = (uint16_t)(TRACE_BIN_RB_BYTES - saved_off);
			chunk_len = (bytes < to_end) ? bytes : to_end;
		}
		k_spin_unlock(&s_rb_lock, key);

		if (chunk_len == 0U) {
			break;
		}

		ssize_t w = fs_write(&fp, &s_bin_log_buf[saved_off], chunk_len);
		if (w <= 0) {
			rc = (w < 0) ? (int)w : -EIO;
			break;
		}

		key = k_spin_lock(&s_rb_lock);
		s_bin_saved_offset = (uint16_t)(s_bin_saved_offset + (uint16_t)w);
		if (s_bin_saved_offset >= TRACE_BIN_RB_BYTES) {
			s_bin_saved_offset = (uint16_t)(s_bin_saved_offset - TRACE_BIN_RB_BYTES);
		}
		s_bin_bytes = (uint16_t)(s_bin_bytes - (uint16_t)w);
		k_spin_unlock(&s_rb_lock, key);

		if ((uint16_t)w < chunk_len) {
			rc = -EIO;
			break;
		}
	}

	(void)fs_sync(&fp);
	(void)fs_close(&fp);
	k_mutex_unlock(&s_trace_bin_sd_mutex);
	recorder_sd_fs_unlock();
	return rc;
#else
	return -ENOTSUP;
#endif
}

int wildsonic_trace_bin_append(uint16_t file_id, uint16_t line, int64_t timestamp, const char *msg)
{
#if defined(CONFIG_FILE_SYSTEM)
	if (!msg) {
		return -EINVAL;
	}
	extern bool recorder_is_storage_mounted(void);
	extern bool recorder_is_active(void);
	extern bool recorder_sd_fs_lock(int32_t timeout_ms);
	extern void recorder_sd_fs_unlock(void);
	if (!recorder_is_storage_mounted()) {
		return -ENODEV;
	}
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	uint8_t entry_buf[224];
	uint16_t entry_size = trace_bin_pack_entry(entry_buf, sizeof(entry_buf),
						   file_id, line, timestamp, msg);
	if (entry_size == 0U) {
		return -EINVAL;
	}

	if (!recorder_sd_fs_lock(200)) {
		return -EBUSY;
	}
	k_mutex_lock(&s_trace_bin_sd_mutex, K_FOREVER);
	if (!recorder_is_storage_mounted() || recorder_is_active()) {
		k_mutex_unlock(&s_trace_bin_sd_mutex);
		recorder_sd_fs_unlock();
		return -EBUSY;
	}
	struct fs_statvfs sv;
	if (fs_statvfs("/SD:", &sv) == 0) {
		uint64_t free_bytes = (uint64_t)sv.f_bfree * (uint64_t)sv.f_frsize;
		if (free_bytes < TRACE_SD_SLACK_BYTES) {
			k_mutex_unlock(&s_trace_bin_sd_mutex);
			recorder_sd_fs_unlock();
			return -ENOSPC;
		}
	}

	struct fs_file_t fp;
	fs_file_t_init(&fp);
	int rc = fs_open(&fp, "/SD:/trace_log.bin", FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
	if (rc != 0) {
		k_mutex_unlock(&s_trace_bin_sd_mutex);
		recorder_sd_fs_unlock();
		return rc;
	}
	(void)fs_write(&fp, entry_buf, entry_size);
	(void)fs_sync(&fp);
	(void)fs_close(&fp);
	k_mutex_unlock(&s_trace_bin_sd_mutex);
	recorder_sd_fs_unlock();
	return 0;
#else
	return -ENOTSUP;
#endif
}

int wildsonic_trace_bin_record(const char *file, int line, const char *fmt, ...)
{
	if (!fmt) {
		return -EINVAL;
	}
#if defined(CONFIG_FILE_SYSTEM)
	extern bool recorder_is_storage_mounted(void);
	if (!recorder_is_storage_mounted()) {
		return -ENODEV;
	}
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
#endif

	char buf[184];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n < 0) {
		return -EINVAL;
	}

	uint16_t file_id = wildsonic_trace_file_to_id(file);
	int64_t epoch = trace_bin_current_epoch();
	return wildsonic_trace_bin_append(file_id, (uint16_t)line, epoch, buf);
}

#else

static uint32_t s_host_dropped = 0;

void wildsonic_trace_init(void) {}
void wildsonic_trace_start_pump(void) {}
void wildsonic_trace_flush(void) {}
void wildsonic_trace_set_async(bool enable) { (void)enable; }
uint32_t wildsonic_trace_get_dropped(void) { return s_host_dropped; }
int wildsonic_trace_bin_flush(void) { return 0; }
void wildsonic_trace_set_sd_paused(bool paused) { (void)paused; }
uint32_t wildsonic_trace_bin_get_dropped(void) { return 0; }
int wildsonic_trace_get_stack_free(size_t *total_bytes, size_t *unused_bytes)
{
	if (total_bytes) *total_bytes = 0;
	if (unused_bytes) *unused_bytes = 0;
	return -ENOTSUP;
}

uint16_t wildsonic_trace_file_to_id(const char *filename)
{
	if (!filename) {
		return WS_TRACE_FILE_MAIN_CPP;
	}
	const char *slash = strrchr(filename, '/');
	const char *base = slash ? slash + 1 : filename;

	if (strstr(base, "main")) return WS_TRACE_FILE_MAIN_CPP;
	if (strstr(base, "console")) return WS_TRACE_FILE_ADMIN_TASK_CPP;
	if (strstr(base, "recorder")) return WS_TRACE_FILE_STORAGE_TASK_CPP;
	if (strstr(base, "audio_in")) return WS_TRACE_FILE_W_HAL_I2S_CPP;
	if (strstr(base, "ble")) return WS_TRACE_FILE_BLE_COMM_CPP;
	if (strstr(base, "rtc")) return WS_TRACE_FILE_W_HAL_RTC_CPP;
	if (strstr(base, "sd_resilient") || strstr(base, "sd_fault")) return WS_TRACE_FILE_W_HAL_SD_CARD_CPP;
	if (strstr(base, "fatal") || strstr(base, "system_assert")) return WS_TRACE_FILE_W_HAL_SYSTEM_CPP;
	if (strstr(base, "trace")) return WS_TRACE_FILE_W_HAL_UART_CPP;
	if (strstr(base, "battery") || strstr(base, "pm")) return WS_TRACE_FILE_W_HAL_PM_CPP;

	return WS_TRACE_FILE_MAIN_CPP;
}

int wildsonic_trace_bin_append(uint16_t file_id, uint16_t line, int64_t timestamp, const char *msg)
{
	if (!msg) {
		return -EINVAL;
	}
	size_t msg_len = strlen(msg);
	if (msg_len > 240) {
		msg_len = 240;
	}
	uint16_t value_size = (uint16_t)(msg_len + 1U);
	uint16_t header_size = (uint16_t)sizeof(struct wildsonic_trace_log_hdr);
	uint16_t data_size = header_size + (uint16_t)sizeof(uint16_t) + value_size;
	uint32_t pad_align = sizeof(uint32_t) - (data_size & (sizeof(uint32_t) - 1U));
	if (pad_align == sizeof(uint32_t)) {
		pad_align = 0;
	}
	uint16_t entry_size = data_size + (uint16_t)pad_align;

	uint8_t entry_buf[288];
	memset(entry_buf, 0, entry_size);

	struct wildsonic_trace_log_hdr *hdr = (struct wildsonic_trace_log_hdr *)entry_buf;
	hdr->entry_size = entry_size;
	hdr->core = 0;
	hdr->rsvd0 = 0;
	hdr->trace_file_number = file_id;
	hdr->line_number = line;
	hdr->time = timestamp;

	uint8_t *p = entry_buf + header_size;
	memcpy(p, &value_size, sizeof(value_size));
	p += sizeof(value_size);
	memcpy(p, msg, msg_len);
	p[msg_len] = '\0';

	FILE *f = fopen("trace_log.bin", "ab");
	if (f) {
		fwrite(entry_buf, 1, entry_size, f);
		fclose(f);
	}
	return 0;
}

int wildsonic_trace_bin_record(const char *file, int line, const char *fmt, ...)
{
	if (!fmt) {
		return -EINVAL;
	}
	char buf[240];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n < 0) {
		return -EINVAL;
	}
	uint16_t file_id = wildsonic_trace_file_to_id(file);
	return wildsonic_trace_bin_append(file_id, (uint16_t)line, 1, buf);
}

void wildsonic_trace_emit(const char *file, int line, const char *fmt, ...)
{
	const char *slash = strrchr(file, '/');
	const char *base = slash ? slash + 1 : file;
	printf("C:0 [F:(%s), L:%d] ", base, line);
	va_list ap;
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	size_t len = strlen(fmt);
	if (len == 0 || fmt[len - 1] != '\n') {
		printf("\n");
	}
}

void wildsonic_raw_emit(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
}

#endif
