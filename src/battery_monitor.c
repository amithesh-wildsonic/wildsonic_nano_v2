/* SPDX-License-Identifier: Apache-2.0 */
#include "battery_monitor.h"
#include "wildsonic_trace.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

#define BQ34110_REG_VOLTAGE             0x08U
#define BQ34110_REG_CURRENT             0x0CU
#define BQ34110_REG_REMAINING_CAPACITY  0x10U
#define BQ34110_REG_FULL_CAPACITY       0x12U
#define BQ34110_REG_AVERAGE_CURRENT     0x14U
#define BQ34110_REG_TIME_TO_EMPTY       0x16U
#define BQ34110_REG_AVERAGE_POWER       0x24U
#define BQ34110_REG_INTERNAL_TEMP       0x28U
#define BATTERY_UPDATE_PERIOD           K_SECONDS(10)
#define BATTERY_RETRY_PERIOD            K_SECONDS(60)

#if DT_NODE_EXISTS(DT_NODELABEL(bq34110))
static const struct i2c_dt_spec s_gauge = I2C_DT_SPEC_GET(DT_NODELABEL(bq34110));
#endif

K_MUTEX_DEFINE(s_battery_status_mutex);
K_MUTEX_DEFINE(s_monitor_state_mutex);
K_MUTEX_DEFINE(s_i2c_poll_mutex);
static struct battery_status s_battery_status;
static bool s_monitor_suspended;
static bool s_gauge_available;
static struct k_work_delayable s_update_work;

static int bq34110_read_word(uint8_t command, uint16_t *value)
{
#if DT_NODE_EXISTS(DT_NODELABEL(bq34110))
	uint8_t rx[2];
	int ret;

	if (value == NULL) {
		return -EINVAL;
	}

	/* SMBus Read Word: command, repeated START, low data byte, high byte.
	 * The STM32 I2C driver bounds bus waits and returns an error on timeout.
	 */
	ret = i2c_write_read_dt(&s_gauge, &command, sizeof(command), rx, sizeof(rx));
	if (ret != 0) {
		return ret;
	}

	*value = (uint16_t)rx[0] | ((uint16_t)rx[1] << 8);
	return 0;
#else
	ARG_UNUSED(command);
	ARG_UNUSED(value);
	return -ENODEV;
#endif
}

static void battery_monitor_read_cycle(void)
{
	struct battery_status previous;
	struct battery_status current;
	uint16_t raw;
	int rc;

	k_mutex_lock(&s_i2c_poll_mutex, K_FOREVER);

#if DT_NODE_EXISTS(DT_NODELABEL(bq34110))
	if (!i2c_is_ready_dt(&s_gauge)) {
		s_gauge_available = false;
		k_mutex_unlock(&s_i2c_poll_mutex);
		return;
	}
#else
	s_gauge_available = false;
	k_mutex_unlock(&s_i2c_poll_mutex);
	return;
#endif

	if (!s_gauge_available) {
		uint16_t probe = 0;
		if (bq34110_read_word(BQ34110_REG_VOLTAGE, &probe) != 0) {
			k_mutex_unlock(&s_i2c_poll_mutex);
			return;
		}
		s_gauge_available = true;
	}

	battery_monitor_get_status(&previous);
	current = previous;
	/* Values remain as last-known data, while validity tracks this poll's
	 * successful register reads so stale readings are never reported as fresh.
	 */
	current.valid_fields = 0U;
	current.valid_measurement = false;

	rc = bq34110_read_word(BQ34110_REG_VOLTAGE, &raw);
	if (rc != 0) {
		k_busy_wait(200);
		rc = bq34110_read_word(BQ34110_REG_VOLTAGE, &raw);
	}
	if (rc == 0) {
		current.voltage_mv = raw; /* mV */
		current.valid_fields |= BATTERY_VALID_VOLTAGE;
		s_gauge_available = true;
	} else {
		s_gauge_available = false;
		goto publish_snapshot;
	}

	if (bq34110_read_word(BQ34110_REG_CURRENT, &raw) == 0) {
		current.current_ma = (int16_t)raw; /* signed mA */
		current.valid_fields |= BATTERY_VALID_CURRENT;
	}

	if (bq34110_read_word(BQ34110_REG_REMAINING_CAPACITY, &raw) == 0) {
		/* TI reports pack capacity in mAh. Do not multiply by a presumed
		 * cell count; the target has no verified pack/cell configuration.
		 */
		current.remaining_capacity_mah = raw;
		current.valid_fields |= BATTERY_VALID_REMAINING_CAPACITY;
	}

	if (bq34110_read_word(BQ34110_REG_FULL_CAPACITY, &raw) == 0) {
		current.full_charge_capacity_mah = raw;
		current.valid_fields |= BATTERY_VALID_FULL_CAPACITY;
	}

	if (bq34110_read_word(BQ34110_REG_AVERAGE_CURRENT, &raw) == 0) {
		current.average_current_ma = (int16_t)raw; /* signed mA */
		current.valid_fields |= BATTERY_VALID_AVERAGE_CURRENT;
	}

	if (bq34110_read_word(BQ34110_REG_TIME_TO_EMPTY, &raw) == 0) {
		current.time_to_empty_seconds = (uint32_t)raw * 60U; /* minutes -> s */
		current.valid_fields |= BATTERY_VALID_TIME_TO_EMPTY;
	}

	if (bq34110_read_word(BQ34110_REG_AVERAGE_POWER, &raw) == 0) {
		/* The TI BQ34110 TRM specifies AveragePower in mW. The MAX78000
		 * wrapper multiplies this register by ten; that conflicts with TI's
		 * unit and is intentionally not repeated here.
		 */
		current.average_power_mw = (int16_t)raw;
		current.valid_fields |= BATTERY_VALID_AVERAGE_POWER;
	}

	if (bq34110_read_word(BQ34110_REG_INTERNAL_TEMP, &raw) == 0) {
		/* TI reports 0.1 kelvin. Match reference integer Celsius conversion. */
		current.temperature_celsius = ((int32_t)raw - 2732) / 10;
		current.valid_fields |= BATTERY_VALID_TEMPERATURE;
	}

	publish_snapshot:
	current.valid_measurement =
		(current.valid_fields & BATTERY_VALID_VOLTAGE) != 0U;
	current.measurement_source = current.valid_measurement ?
		BATTERY_SOURCE_BQ34110 : BATTERY_SOURCE_UNAVAILABLE;
	current.last_update_timestamp = k_uptime_get() / MSEC_PER_SEC;
	battery_monitor_publish_status(&current);
	k_mutex_unlock(&s_i2c_poll_mutex);
}

static void battery_monitor_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&s_monitor_state_mutex, K_FOREVER);
	bool suspended = s_monitor_suspended;
	k_mutex_unlock(&s_monitor_state_mutex);
	if (suspended) {
		return;
	}

	battery_monitor_read_cycle();

	k_mutex_lock(&s_monitor_state_mutex, K_FOREVER);
	suspended = s_monitor_suspended;
	k_mutex_unlock(&s_monitor_state_mutex);
	if (!suspended) {
		/* Retry slowly if the gauge was transient/unplugged so recovery is automatic */
		k_timeout_t next = s_gauge_available ? BATTERY_UPDATE_PERIOD : BATTERY_RETRY_PERIOD;
		(void)k_work_schedule(&s_update_work, next);
	}
}

void battery_monitor_get_status(struct battery_status *status)
{
	if (status == NULL) {
		return;
	}

	k_mutex_lock(&s_battery_status_mutex, K_FOREVER);
	*status = s_battery_status;
	k_mutex_unlock(&s_battery_status_mutex);
}

void battery_monitor_publish_status(const struct battery_status *status)
{
	if (status == NULL) {
		return;
	}

	k_mutex_lock(&s_battery_status_mutex, K_FOREVER);
	s_battery_status = *status;
	k_mutex_unlock(&s_battery_status_mutex);
}

void battery_monitor_clear_status(void)
{
	k_mutex_lock(&s_battery_status_mutex, K_FOREVER);
	memset(&s_battery_status, 0, sizeof(s_battery_status));
	s_battery_status.measurement_source = BATTERY_SOURCE_UNAVAILABLE;
	k_mutex_unlock(&s_battery_status_mutex);
}

void battery_monitor_refresh_now(void)
{
	k_mutex_lock(&s_monitor_state_mutex, K_FOREVER);
	bool suspended = s_monitor_suspended;
	k_mutex_unlock(&s_monitor_state_mutex);
	if (suspended) {
		return;
	}
	battery_monitor_read_cycle();
}

int battery_monitor_init(void)
{
	k_work_init_delayable(&s_update_work, battery_monitor_work_handler);
	s_gauge_available = false;
#if DT_NODE_EXISTS(DT_NODELABEL(bq34110))
	uint16_t probe;
	if (!i2c_is_ready_dt(&s_gauge)) {
		return 0;
	}
	if (bq34110_read_word(BQ34110_REG_VOLTAGE, &probe) == 0) {
		s_gauge_available = true;
		battery_monitor_read_cycle();
	}
	(void)k_work_schedule(&s_update_work, s_gauge_available ? BATTERY_UPDATE_PERIOD : BATTERY_RETRY_PERIOD);
#endif
	return 0;
}

void battery_monitor_log_boot_status(void)
{
	if (s_gauge_available) {
		uint16_t mv = 0;
		if (bq34110_read_word(BQ34110_REG_VOLTAGE, &mv) == 0) {
			TRACE("Battery_voltage: %u mV", (unsigned int)mv);
			return;
		}
		struct battery_status st;
		battery_monitor_get_status(&st);
		if ((st.valid_fields & BATTERY_VALID_VOLTAGE) != 0U) {
			TRACE("Battery_voltage: %u mV", (unsigned int)st.voltage_mv);
			return;
		}
	}
	TRACE("Battery_voltage: N/A (gauge not present)");
}

void battery_monitor_suspend(void)
{
	struct k_work_sync sync;

	k_mutex_lock(&s_monitor_state_mutex, K_FOREVER);
	s_monitor_suspended = true;
	k_mutex_unlock(&s_monitor_state_mutex);
	(void)k_work_cancel_delayable_sync(&s_update_work, &sync);
}

void battery_monitor_resume(void)
{
	k_mutex_lock(&s_monitor_state_mutex, K_FOREVER);
	s_monitor_suspended = false;
	k_mutex_unlock(&s_monitor_state_mutex);
	battery_monitor_read_cycle();
	(void)k_work_schedule(&s_update_work, s_gauge_available ? BATTERY_UPDATE_PERIOD : BATTERY_RETRY_PERIOD);
}
