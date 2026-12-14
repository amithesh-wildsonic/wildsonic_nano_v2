/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file config_store.c
 * @brief Flash Configuration Persistence and SD Import/Export for WildSonic STM32.
 */

#include "config_store.h"
#include "console.h"
#include "main.h"
#include "scheduler.h"
#include "solar_calculator.h"
#include "recorder.h"
#include "audio_in.h"
#include "dsp.h"
#include "psram_is66wvs.h"
#include "rate_check.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>

#ifdef __ZEPHYR__
#include "wildsonic_trace.h"
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/fs/fs.h>
#if defined(PARTITION_ID)
#define STORAGE_PARTITION_ID PARTITION_ID(storage_partition)
#else
#define STORAGE_PARTITION_ID FIXED_PARTITION_ID(storage_partition)
#endif
#define STORAGE_PARTITION_NODE STORAGE_PARTITION_ID
#else
#include <errno.h>
#define TRACE(...) do {} while (0)
#endif

static int s_active_slot = -1; /* 0 or 1, or -1 if uninitialized */
static uint32_t s_seq = 0;
static uint32_t s_pending_gen = 0;
static uint32_t s_applied_gen = 0;
static bool s_has_pending = false;
static struct wildsonic_persisted_config s_last_valid_applied_record;
static bool s_has_last_valid_applied = false;

static __attribute__((noinline)) void unpack_record_to_system(const struct wildsonic_persisted_config *rec);
static void pack_system_to_record(struct wildsonic_persisted_config *rec);

static uint32_t crc32_for_byte(uint32_t byte_val)
{
	uint32_t crc = byte_val;
	for (int j = 0; j < 8; j++) {
		crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320U : 0);
	}
	return crc;
}

uint32_t config_store_calc_crc32(const struct wildsonic_persisted_config *cfg)
{
	if (!cfg) return 0;
	const uint8_t *p = (const uint8_t *)cfg;
	size_t check_len = offsetof(struct wildsonic_persisted_config, crc32);
	uint32_t crc = 0xFFFFFFFFU;

	for (size_t i = 0; i < check_len; i++) {
		crc = (crc >> 8) ^ crc32_for_byte((crc ^ p[i]) & 0xFFU);
	}
	return crc ^ 0xFFFFFFFFU;
}

uint32_t config_store_calc_checksum(const struct wildsonic_persisted_config *cfg)
{
	if (!cfg) return 0;
	uint32_t sum = 0;
	const uint8_t *p = (const uint8_t *)cfg;
	size_t check_len = offsetof(struct wildsonic_persisted_config, checksum);

	for (size_t i = 0; i < check_len; i++) {
		sum += p[i];
	}
	return sum;
}

int config_store_get_active_slot(void)
{
	return s_active_slot;
}

uint32_t config_store_get_sequence_number(void)
{
	return s_seq;
}

bool config_store_has_pending(void)
{
	return s_has_pending;
}

uint32_t config_store_get_pending_generation(void)
{
	return s_pending_gen;
}

uint32_t config_store_get_applied_generation(void)
{
	return s_applied_gen;
}

void config_store_rollback_pending(void)
{
	if (s_has_last_valid_applied) {
		unpack_record_to_system(&s_last_valid_applied_record);
		s_has_pending = false;
	}
}

void config_store_load_defaults(void)
{
	struct wildsonic_config *cfg = console_get_config();
	if (cfg) {
		strncpy(cfg->serial_number, "0", sizeof(cfg->serial_number) - 1);
		cfg->serial_number[sizeof(cfg->serial_number) - 1] = '\0';
		cfg->device_name[0] = '\0';
		cfg->device_password[0] = '\0';

		cfg->sampling_rate = 48000;
		cfg->recording_length = 600;
		cfg->sleep_pause_interval = 0;
		cfg->mic_gain_times_ten = 0;
		cfg->audio_sampling_width = 16;
		cfg->num_audio_channels = 1;
		cfg->lower_cutoff_frequency = 0;
		cfg->upper_cutoff_frequency = 24000;
		cfg->folder_structure = 2;
		cfg->save_config_flag = false;
		cfg->format_sd_card_flag = false;
		cfg->location_lat_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
		cfg->location_lon_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
		cfg->latitude_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
		cfg->longitude_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
		cfg->transmission_mode = 2;
		cfg->sms_frequency = 3600;
		cfg->low_battery_threshold = 2700;
		cfg->sun_recording_mode = SUN_MODE_DISABLED;
		cfg->sunrise_sunset_rounding = 0;
		cfg->sunrise_interval_before = 0;
		cfg->sunrise_interval_after = 0;
		cfg->sunset_interval_before = 0;
		cfg->sunset_interval_after = 0;
	}

	struct app_settings *settings = main_get_settings();
	if (settings) {
		settings->sample_rate = 48000;
		settings->record_seconds = 600;
		settings->sleep_seconds = 0;
		settings->cycles = 0;
		settings->digital_gain = 1.0f;
		settings->dsp_enabled = true;
		settings->dc_block_enabled = true;
		settings->hpf_enabled = false;
		settings->hpf_cutoff_hz = 0;
		settings->notch_enabled = false;
		settings->notch_freq_hz = 50;
		settings->notch_q = 10.0f;
		settings->harmonic_notch_enabled = false;
		settings->lpf_enabled = true;
		settings->lpf_cutoff_hz = 24000;
		if (psram_is_present() && psram_is_integrity_verified() && psram_is_quad_mode()) {
			settings->psram_staging_enabled = true;
		} else {
			settings->psram_staging_enabled = false;
		}
	}

	struct schedule_config scfg;
	scheduler_get_config(&scfg);
	scfg.start_date.year = 0;
	scfg.start_date.month = 0;
	scfg.start_date.day = 0;
	scfg.end_date.year = 0;
	scfg.end_date.month = 0;
	scfg.end_date.day = 0;
	scheduler_reset_tod_ranges(scfg.tod_ranges, SCHEDULER_MAX_TIME_OF_DAY_RANGES);
	scfg.day_of_week_mask = SCHEDULER_FULL_WEEK_MASK;
	scfg.time_zone_offset = 0;
	if (cfg) {
		cfg->time_zone_offset = 0;
	}
	scfg.record_length = 600;
	scfg.sleep_interval = 0;
	scfg.latitude_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
	scfg.longitude_e7 = SCHEDULER_INVALID_LOCATION_COORDINATE;
	scfg.sun_recording_mode = SUN_MODE_DISABLED;
	scfg.sunrise_sunset_rounding = 0;
	scfg.sunrise_interval_before = 0;
	scfg.sunrise_interval_after = 0;
	scfg.sunset_interval_before = 0;
	scfg.sunset_interval_after = 0;
	scheduler_set_config(&scfg);

	console_sync_staged_to_active();
}

static __attribute__((noinline)) bool config_record_validate_rate(
    const struct wildsonic_persisted_config *rec, rate_check_result_t *res_out)
{
	if (!rec || !res_out) {
		return false;
	}
	rate_check_params_t p;
	rate_check_init_params(&p);
	p.nominal_rate_hz = rec->sampling_rate;
	p.bits = (uint16_t)rec->audio_sampling_width;
	p.channels = (uint16_t)rec->num_audio_channels;
	p.duration_s = rec->recording_length;
#ifdef __ZEPHYR__
	p.psram_enabled = (rec->psram_staging_enabled != 0) ||
	                  (psram_is_present() && psram_is_integrity_verified() && psram_is_quad_mode());
#else
	p.psram_enabled = (rec->psram_staging_enabled != 0);
#endif
	p.dsp_cfg.mode = RATE_DSP_AUTO;
	p.dsp_cfg.hpf_hz = rec->lower_cutoff_frequency;
	p.dsp_cfg.lpf_hz = dsp_validate_lpf_cutoff(rec->sampling_rate,
	                                           rec->upper_cutoff_frequency);
	p.dsp_cfg.notch_enabled = false;
	rate_config_check_ex(&p, res_out);
	return (res_out->status != RATE_STATUS_IMPOSSIBLE);
}

static __attribute__((noinline)) bool config_system_validate_rate(rate_check_result_t *res_out)
{
	struct wildsonic_config *cfg = console_get_config();
	if (!cfg || !res_out) {
		return false;
	}
	rate_check_params_t p;
	rate_check_init_params(&p);
	p.nominal_rate_hz = cfg->sampling_rate;
	p.bits = (uint16_t)cfg->audio_sampling_width;
	p.channels = (uint16_t)cfg->num_audio_channels;
	p.duration_s = cfg->recording_length;
#ifdef __ZEPHYR__
	p.psram_enabled = (psram_is_present() && psram_is_integrity_verified() && psram_is_quad_mode());
#else
	p.psram_enabled = false;
#endif
	p.dsp_cfg.mode = RATE_DSP_AUTO;
	p.dsp_cfg.hpf_hz = cfg->lower_cutoff_frequency;
	p.dsp_cfg.lpf_hz = dsp_validate_lpf_cutoff(cfg->sampling_rate,
	                                           cfg->upper_cutoff_frequency);
	p.dsp_cfg.notch_enabled = false;
	rate_config_check_ex(&p, res_out);
	return (res_out->status != RATE_STATUS_IMPOSSIBLE);
}

static void revert_record_audio_fields(struct wildsonic_persisted_config *rec,
				       const struct wildsonic_persisted_config *good_fb)
{
	if (!rec) {
		return;
	}
	if (good_fb) {
		rec->sampling_rate = good_fb->sampling_rate;
		rec->audio_sampling_width = good_fb->audio_sampling_width;
		rec->num_audio_channels = good_fb->num_audio_channels;
		rec->recording_length = good_fb->recording_length;
		rec->upper_cutoff_frequency = good_fb->upper_cutoff_frequency;
	} else {
		rec->sampling_rate = CONFIG_AUDIO_SAMPLE_RATE;
		rec->audio_sampling_width = 16U;
		rec->num_audio_channels = 1U;
		if (rec->recording_length == 0 || rec->recording_length > 86400U) {
			rec->recording_length = 600U;
		}
		rec->upper_cutoff_frequency = dsp_validate_lpf_cutoff(rec->sampling_rate,
								      rec->upper_cutoff_frequency);
	}
}

static __attribute__((noinline)) void unpack_record_to_system(const struct wildsonic_persisted_config *rec)
{
	rate_check_result_t rc_res;
	uint32_t eff_rate = rec->sampling_rate;
	uint32_t eff_bits = (rec->audio_sampling_width == 32) ? 32 : 16;
	uint32_t eff_ch = (rec->num_audio_channels == 2) ? 2 : 1;
	if (!config_record_validate_rate(rec, &rc_res)) {
		TRACE("Persisted config rejected (%s); reverting to %u Hz/%u-bit",
		      rc_res.reason, (uint32_t)CONFIG_AUDIO_SAMPLE_RATE, 16U);
		eff_rate = CONFIG_AUDIO_SAMPLE_RATE;
		eff_bits = 16U;
		eff_ch = 1U;
	}

	struct wildsonic_config *cfg = console_get_config();
	if (cfg) {
		/* Migrate or sanitize legacy serial number and device name */
		if (strcmp(rec->serial_number, "WS4760001") == 0 || strlen(rec->serial_number) > 3) {
			strncpy(cfg->serial_number, "0", sizeof(cfg->serial_number) - 1);
		} else {
			strncpy(cfg->serial_number, rec->serial_number, sizeof(cfg->serial_number) - 1);
		}
		cfg->serial_number[sizeof(cfg->serial_number) - 1] = '\0';

		if (strcmp(rec->device_name, "WildSonic") == 0 || strlen(rec->device_name) > 6) {
			cfg->device_name[0] = '\0';
		} else {
			strncpy(cfg->device_name, rec->device_name, sizeof(cfg->device_name) - 1);
		}
		cfg->device_name[sizeof(cfg->device_name) - 1] = '\0';

		strncpy(cfg->device_password, rec->device_password, sizeof(cfg->device_password) - 1);
		cfg->device_password[sizeof(cfg->device_password) - 1] = '\0';

		cfg->sampling_rate = eff_rate;
		cfg->recording_length = rec->recording_length;
		cfg->sleep_pause_interval = rec->sleep_pause_interval;
		cfg->mic_gain_times_ten = rec->mic_gain_times_ten;
		cfg->audio_sampling_width = eff_bits;
		cfg->num_audio_channels = eff_ch;
		cfg->lower_cutoff_frequency = rec->lower_cutoff_frequency;
		/* Keep the requested UCUTOFF value for console/config reporting. The DSP
		 * settings below use a separately validated cutoff. */
		cfg->upper_cutoff_frequency = rec->upper_cutoff_frequency;
		cfg->folder_structure = rec->folder_structure;
		cfg->time_zone_offset = rec->time_zone_offset;

		if (rec->ext_fields_valid != 0) {
			cfg->transmission_mode = (rec->transmission_mode <= 2U) ? rec->transmission_mode : 2U;
			cfg->sms_frequency = rec->sms_frequency;
			cfg->low_battery_threshold = rec->low_battery_threshold;
			cfg->location_lat_e7 = rec->latitude_e7;
			cfg->location_lon_e7 = rec->longitude_e7;
		} else {
			cfg->transmission_mode = 2U;
			cfg->sms_frequency = 3600U;
			cfg->low_battery_threshold = 2700U;
			cfg->location_lat_e7 = rec->latitude_e7 ? rec->latitude_e7 : SCHEDULER_INVALID_LOCATION_COORDINATE;
			cfg->location_lon_e7 = rec->longitude_e7 ? rec->longitude_e7 : SCHEDULER_INVALID_LOCATION_COORDINATE;
		}
		cfg->latitude_e7 = cfg->location_lat_e7;
		cfg->longitude_e7 = cfg->location_lon_e7;
		cfg->sun_recording_mode = rec->sun_recording_mode;
		cfg->sunrise_sunset_rounding = rec->sunrise_sunset_rounding;
		cfg->sunrise_interval_before = rec->sunrise_interval_before;
		cfg->sunrise_interval_after = rec->sunrise_interval_after;
		cfg->sunset_interval_before = rec->sunset_interval_before;
		cfg->sunset_interval_after = rec->sunset_interval_after;
	}

	struct app_settings *settings = main_get_settings();
	if (settings) {
		uint32_t validated_lpf = dsp_validate_lpf_cutoff(eff_rate, rec->upper_cutoff_frequency);
		settings->sample_rate = eff_rate;
		settings->sample_bits = (uint16_t)eff_bits;
		settings->channels = (uint16_t)eff_ch;
		settings->record_seconds = rec->recording_length;
		settings->sleep_seconds = rec->sleep_pause_interval;
		settings->digital_gain = powf(10.0f, ((float)rec->mic_gain_times_ten / 10.0f) / 20.0f);
		settings->hpf_cutoff_hz = rec->lower_cutoff_frequency;
		settings->hpf_enabled = (rec->lower_cutoff_frequency > 0);
		settings->lpf_cutoff_hz = validated_lpf;
		settings->lpf_enabled = (validated_lpf > 0);
#if defined(CONFIG_AUDIO_PSRAM_STAGING)
		if (psram_is_present() && psram_is_integrity_verified() && psram_is_quad_mode()) {
			settings->psram_staging_enabled = true;
		} else {
			settings->psram_staging_enabled = false;
		}
#else
		settings->psram_staging_enabled = false;
#endif
	}

	struct schedule_config scfg;
	scheduler_get_config(&scfg);
	scfg.start_date.year = rec->start_year;
	scfg.start_date.month = rec->start_month;
	scfg.start_date.day = rec->start_day;
	scfg.end_date.year = rec->end_year;
	scfg.end_date.month = rec->end_month;
	scfg.end_date.day = rec->end_day;
	scfg.day_of_week_mask = rec->day_of_week_mask ? rec->day_of_week_mask : SCHEDULER_FULL_WEEK_MASK;
	scfg.time_zone_offset = rec->time_zone_offset;
	scfg.record_length = rec->recording_length;
	scfg.sleep_interval = rec->sleep_pause_interval;

	scfg.latitude_e7 = rec->latitude_e7 ? rec->latitude_e7 : SCHEDULER_INVALID_LOCATION_COORDINATE;
	scfg.longitude_e7 = rec->longitude_e7 ? rec->longitude_e7 : SCHEDULER_INVALID_LOCATION_COORDINATE;
	scfg.sun_recording_mode = rec->sun_recording_mode;
	scfg.sunrise_sunset_rounding = rec->sunrise_sunset_rounding;
	scfg.sunrise_interval_before = rec->sunrise_interval_before;
	scfg.sunrise_interval_after = rec->sunrise_interval_after;
	scfg.sunset_interval_before = rec->sunset_interval_before;
	scfg.sunset_interval_after = rec->sunset_interval_after;

	scheduler_reset_tod_ranges(scfg.tod_ranges, SCHEDULER_MAX_TIME_OF_DAY_RANGES);
	for (int i = 0; i < SCHEDULER_MAX_TIME_OF_DAY_RANGES && i < rec->num_tod_ranges; i++) {
		scfg.tod_ranges[i].start_second = rec->tod_start_seconds[i];
		scfg.tod_ranges[i].end_second = rec->tod_end_seconds[i];
	}
	scheduler_set_config(&scfg);

	console_sync_staged_to_active();
}

static void pack_system_to_record(struct wildsonic_persisted_config *rec)
{
	memset(rec, 0, sizeof(*rec));
	rec->magic = CONFIG_STORE_MAGIC;
	rec->version = CONFIG_STORE_VERSION;
	rec->sequence_number = s_seq;

	struct wildsonic_config *cfg = console_get_config();
	if (cfg) {
		snprintf(rec->serial_number, sizeof(rec->serial_number), "%s", cfg->serial_number);
		snprintf(rec->device_name, sizeof(rec->device_name), "%s", cfg->device_name);
		snprintf(rec->device_password, sizeof(rec->device_password), "%s", cfg->device_password);
		rec->sampling_rate = cfg->sampling_rate;
		rec->recording_length = cfg->recording_length;
		rec->sleep_pause_interval = cfg->sleep_pause_interval;
		rec->mic_gain_times_ten = cfg->mic_gain_times_ten;
		rec->audio_sampling_width = cfg->audio_sampling_width;
		rec->num_audio_channels = cfg->num_audio_channels;
		rec->lower_cutoff_frequency = cfg->lower_cutoff_frequency;
		rec->upper_cutoff_frequency = cfg->upper_cutoff_frequency;
		rec->folder_structure = cfg->folder_structure;
		rec->ext_fields_valid = 1;
		rec->transmission_mode = (cfg->transmission_mode <= 2U) ? (uint8_t)cfg->transmission_mode : 2U;
		rec->sms_frequency = cfg->sms_frequency;
		rec->low_battery_threshold = cfg->low_battery_threshold;
	}

	struct app_settings *settings = main_get_settings();
	if (settings) {
		rec->psram_staging_enabled = settings->psram_staging_enabled ? 1 : 0;
	}

	struct schedule_config scfg;
	scheduler_get_config(&scfg);
	rec->start_year = scfg.start_date.year;
	rec->start_month = scfg.start_date.month;
	rec->start_day = scfg.start_date.day;
	rec->end_year = scfg.end_date.year;
	rec->end_month = scfg.end_date.month;
	rec->end_day = scfg.end_date.day;
	rec->day_of_week_mask = scfg.day_of_week_mask;
	rec->time_zone_offset = scfg.time_zone_offset;
	rec->latitude_e7 = scfg.latitude_e7;
	rec->longitude_e7 = scfg.longitude_e7;
	rec->sun_recording_mode = scfg.sun_recording_mode;
	rec->sunrise_sunset_rounding = scfg.sunrise_sunset_rounding;
	rec->sunrise_interval_before = scfg.sunrise_interval_before;
	rec->sunrise_interval_after = scfg.sunrise_interval_after;
	rec->sunset_interval_before = scfg.sunset_interval_before;
	rec->sunset_interval_after = scfg.sunset_interval_after;

	uint8_t count = 0;
	for (int i = 0; i < SCHEDULER_MAX_TIME_OF_DAY_RANGES; i++) {
		if (scheduler_is_valid_tod_range(&scfg.tod_ranges[i])) {
			rec->tod_start_seconds[count] = scfg.tod_ranges[i].start_second;
			rec->tod_end_seconds[count] = scfg.tod_ranges[i].end_second;
			count++;
		}
	}
	rec->num_tod_ranges = count;

	rec->pending_apply = s_has_pending ? 1 : 0;
	rec->pending_generation = s_pending_gen;
	rec->applied_generation = s_applied_gen;

	rec->version = CONFIG_STORE_VERSION_2;
	rec->crc32 = config_store_calc_crc32(rec);
	rec->checksum = config_store_calc_checksum(rec);
}

static bool config_record_header_valid(const struct wildsonic_persisted_config *rec)
{
	if (!rec) return false;
	if (rec->magic != CONFIG_STORE_MAGIC) return false;
	if (config_store_calc_checksum(rec) != rec->checksum) return false;
	if (rec->version >= CONFIG_STORE_VERSION_2) {
		if (config_store_calc_crc32(rec) != rec->crc32) {
			return false;
		}
	}
	return true;
}

static bool config_record_is_valid(const struct wildsonic_persisted_config *rec)
{
	if (!config_record_header_valid(rec)) return false;

	if (rec->audio_sampling_width != 16 && rec->audio_sampling_width != 32) {
		return false;
	}
	if (rec->num_audio_channels != 1 && rec->num_audio_channels != 2) {
		return false;
	}
	if (rec->recording_length == 0 || rec->recording_length > 86400) {
		return false;
	}
	rate_check_result_t rc_res;
	if (!config_record_validate_rate(rec, &rc_res)) {
		return false;
	}
	return true;
}

static bool config_records_payload_equal(const struct wildsonic_persisted_config *a,
					 const struct wildsonic_persisted_config *b)
{
	if (!a || !b) {
		return false;
	}
	if (a->magic != b->magic) {
		return false;
	}
	/* Compare core configuration payload before pending metadata */
	if (memcmp(a->serial_number, b->serial_number,
	           offsetof(struct wildsonic_persisted_config, pending_apply) -
	           offsetof(struct wildsonic_persisted_config, serial_number)) != 0) {
		return false;
	}
	/* Compare solar/location configuration payload after pending metadata up to crc32 */
	if (memcmp(&a->latitude_e7, &b->latitude_e7,
	           offsetof(struct wildsonic_persisted_config, crc32) -
	           offsetof(struct wildsonic_persisted_config, latitude_e7)) != 0) {
		return false;
	}
	return true;
}

#ifdef __ZEPHYR__
static __attribute__((noinline)) int config_store_init_load_slots(bool *out_need_save)
{
	*out_need_save = false;
	const struct flash_area *fa = NULL;
	int rc = flash_area_open(STORAGE_PARTITION_ID, &fa);
	if (rc != 0) {
		TRACE("Storage partition open failed (%d)", rc);
		config_store_load_defaults();
		return rc;
	}

	struct wildsonic_persisted_config slot0, slot1;
	bool valid0 = false, valid1 = false;

	if (flash_area_read(fa, 0, &slot0, sizeof(slot0)) == 0) {
		if (slot0.magic == CONFIG_STORE_MAGIC &&
		    config_store_calc_checksum(&slot0) == slot0.checksum) {
			valid0 = true;
		}
	}

	if (flash_area_read(fa, CONFIG_STORE_SLOT_SIZE, &slot1, sizeof(slot1)) == 0) {
		if (slot1.magic == CONFIG_STORE_MAGIC &&
		    config_store_calc_checksum(&slot1) == slot1.checksum) {
			valid1 = true;
		}
	}

	flash_area_close(fa);

	struct wildsonic_persisted_config *primary = NULL;
	struct wildsonic_persisted_config *fallback = NULL;
	int primary_slot = -1;

	if (valid0 && valid1) {
		int32_t diff = (int32_t)(slot0.sequence_number - slot1.sequence_number);
		if (diff >= 0) {
			primary = &slot0;
			fallback = &slot1;
			primary_slot = 0;
		} else {
			primary = &slot1;
			fallback = &slot0;
			primary_slot = 1;
		}
	} else if (valid0) {
		primary = &slot0;
		fallback = NULL;
		primary_slot = 0;
	} else if (valid1) {
		primary = &slot1;
		fallback = NULL;
		primary_slot = 1;
	}

	if (primary) {
		s_active_slot = primary_slot;
		s_seq = primary->sequence_number;

		rate_check_result_t primary_rc;
		memset(&primary_rc, 0, sizeof(primary_rc));
		bool primary_rate_ok = config_record_validate_rate(primary, &primary_rc);
		if (primary_rate_ok && config_record_is_valid(primary)) {
			unpack_record_to_system(primary);
			struct app_settings *stg = main_get_settings();
			if (stg && primary->psram_staging_enabled != (stg->psram_staging_enabled ? 1 : 0)) {
				*out_need_save = true;
			}
			if (primary->pending_apply) {
				s_applied_gen = primary->pending_generation;
				s_pending_gen = primary->pending_generation;
				s_has_pending = false;
				s_has_last_valid_applied = false;

				/* Clear pending marker in flash atomically after releasing slot buffers */
				*out_need_save = true;
			} else {
				s_applied_gen = primary->applied_generation;
				s_pending_gen = primary->pending_generation;
				s_has_pending = false;
				s_last_valid_applied_record = *primary;
				s_has_last_valid_applied = true;
			}
			return 0;
		}

		TRACE("Stored config invalid (%s); reverting audio to last good config",
		      primary_rc.reason[0] ? primary_rc.reason : "invalid record");
		if (config_record_header_valid(primary)) {
			const struct wildsonic_persisted_config *good_fb =
				(fallback && config_record_is_valid(fallback)) ? fallback : NULL;
			revert_record_audio_fields(primary, good_fb);
			unpack_record_to_system(primary);
			s_applied_gen = primary->applied_generation;
			s_pending_gen = primary->applied_generation;
			s_has_pending = false;
			s_has_last_valid_applied = false;
			*out_need_save = true;
			return 0;
		}
		if (fallback && config_record_is_valid(fallback)) {
			unpack_record_to_system(fallback);
			s_applied_gen = fallback->applied_generation;
			s_pending_gen = fallback->applied_generation;
			s_has_pending = false;
			s_last_valid_applied_record = *fallback;
			s_has_last_valid_applied = true;
			*out_need_save = true;
			return 0;
		}

		TRACE("No valid fallback config; using defaults");
		config_store_load_defaults();
		s_applied_gen = 0;
		s_pending_gen = 0;
		s_has_pending = false;
		return 0;
	} else {
		/* Neither valid: load factory defaults */
		s_active_slot = -1;
		s_seq = 0;
		s_applied_gen = 0;
		s_pending_gen = 0;
		s_has_pending = false;
		config_store_load_defaults();
		return 0;
	}
}
#endif

int config_store_init(void)
{
#ifdef __ZEPHYR__
	bool need_save = false;
	int rc = config_store_init_load_slots(&need_save);
	if (rc != 0) {
		return rc;
	}
	if (need_save) {
		(void)config_store_save();
	}
	return 0;
#else
	config_store_load_defaults();
	return 0;
#endif
}

void config_store_stage_pending(void)
{
	s_has_pending = true;
	s_pending_gen++;
}

bool config_store_has_unsaved_changes(void)
{
	struct wildsonic_persisted_config rec;
	pack_system_to_record(&rec);
	if (!s_has_last_valid_applied) {
		return true;
	}
	return !config_records_payload_equal(&rec, &s_last_valid_applied_record);
}

__attribute__((noinline)) int config_store_save(void)
{
#ifdef __ZEPHYR__
	if (recorder_is_active()) {
		return -EBUSY;
	}
#endif
	struct wildsonic_persisted_config rec;
	pack_system_to_record(&rec);
	if (s_has_last_valid_applied &&
	    config_records_payload_equal(&rec, &s_last_valid_applied_record)) {
		s_has_pending = false;
		s_applied_gen = s_pending_gen;
		return 0;
	}

	s_has_pending = false;
	s_applied_gen = s_pending_gen;
	s_seq++;
	rec.pending_apply = 0;
	rec.applied_generation = s_applied_gen;
	rec.pending_generation = s_pending_gen;
	rec.sequence_number = s_seq;
	rec.crc32 = config_store_calc_crc32(&rec);
	rec.checksum = config_store_calc_checksum(&rec);

#ifdef __ZEPHYR__
	const struct flash_area *fa = NULL;
	int rc = flash_area_open(STORAGE_PARTITION_ID, &fa);
	if (rc != 0) {
		TRACE("Flash config open failed (%d)", rc);
		return rc;
	}

	int target_slot = (s_active_slot == 0) ? 1 : 0;
	off_t target_offset = target_slot * CONFIG_STORE_SLOT_SIZE;

	rc = flash_area_erase(fa, target_offset, CONFIG_STORE_SLOT_SIZE);
	if (rc != 0) {
		TRACE("Flash erase slot %d failed (%d)", target_slot, rc);
		flash_area_close(fa);
		return rc;
	}

	rc = flash_area_write(fa, target_offset, &rec, sizeof(rec));
	if (rc != 0) {
		TRACE("Flash write slot %d failed (%d)", target_slot, rc);
		flash_area_close(fa);
		return rc;
	}

	/* Verify write by reading back in small chunks and comparing */
	uint8_t vbuf[32];
	for (size_t off = 0; off < sizeof(rec); off += sizeof(vbuf)) {
		size_t chunk = sizeof(rec) - off;
		if (chunk > sizeof(vbuf)) chunk = sizeof(vbuf);
		rc = flash_area_read(fa, target_offset + off, vbuf, chunk);
		if (rc != 0 || memcmp(vbuf, ((const uint8_t *)&rec) + off, chunk) != 0) {
			TRACE("Flash verify slot %d failed", target_slot);
			flash_area_close(fa);
			return -EIO;
		}
	}

	flash_area_close(fa);
	s_active_slot = target_slot;
	s_last_valid_applied_record = rec;
	s_has_last_valid_applied = true;
	return 0;
#else
	s_active_slot = (s_active_slot == 0) ? 1 : 0;
	s_last_valid_applied_record = rec;
	s_has_last_valid_applied = true;
	return 0;
#endif
}

int config_store_save_pending(void)
{
	s_has_pending = true;
	s_pending_gen++;
	s_seq++;
	struct wildsonic_persisted_config rec;
	pack_system_to_record(&rec);
	rec.pending_apply = 1;
	rec.pending_generation = s_pending_gen;
	rec.applied_generation = s_applied_gen;
	rec.sequence_number = s_seq;
	rec.crc32 = config_store_calc_crc32(&rec);
	rec.checksum = config_store_calc_checksum(&rec);

#ifdef __ZEPHYR__
	const struct flash_area *fa = NULL;
	int rc = flash_area_open(STORAGE_PARTITION_ID, &fa);
	if (rc != 0) {
		TRACE("Flash pending open failed (%d)", rc);
		s_pending_gen--;
		s_seq--;
		return rc;
	}

	int target_slot = (s_active_slot == 0) ? 1 : 0;
	off_t target_offset = target_slot * CONFIG_STORE_SLOT_SIZE;

	rc = flash_area_erase(fa, target_offset, CONFIG_STORE_SLOT_SIZE);
	if (rc != 0) {
		TRACE("Flash pending erase slot %d failed (%d)", target_slot, rc);
		flash_area_close(fa);
		s_pending_gen--;
		s_seq--;
		return rc;
	}

	rc = flash_area_write(fa, target_offset, &rec, sizeof(rec));
	if (rc != 0) {
		TRACE("Flash pending write slot %d failed (%d)", target_slot, rc);
		flash_area_close(fa);
		s_pending_gen--;
		s_seq--;
		return rc;
	}

	/* Verify write by reading back in small chunks and comparing */
	uint8_t vbuf[32];
	for (size_t off = 0; off < sizeof(rec); off += sizeof(vbuf)) {
		size_t chunk = sizeof(rec) - off;
		if (chunk > sizeof(vbuf)) chunk = sizeof(vbuf);
		rc = flash_area_read(fa, target_offset + off, vbuf, chunk);
		if (rc != 0 || memcmp(vbuf, ((const uint8_t *)&rec) + off, chunk) != 0) {
			TRACE("Flash pending verify slot %d failed", target_slot);
			flash_area_close(fa);
			s_pending_gen--;
			s_seq--;
			return -EIO;
		}
	}

	flash_area_close(fa);
	s_active_slot = target_slot;
	return 0;
#else
	s_active_slot = (s_active_slot == 0) ? 1 : 0;
	return 0;
#endif
}

int config_store_apply_pending(void)
{
	if (!s_has_pending) {
		return 0;
	}
	return config_store_save();
}

#ifdef __ZEPHYR__
static atomic_t s_status_file_dirty = ATOMIC_INIT(0);
#else
static bool s_status_file_dirty = false;
#endif

void config_store_mark_status_dirty(void)
{
#ifdef __ZEPHYR__
	atomic_set(&s_status_file_dirty, 1);
#else
	s_status_file_dirty = true;
#endif
}

void config_store_sync_status_if_dirty(void)
{
#ifdef __ZEPHYR__
	if (atomic_get(&s_status_file_dirty) == 0) {
		return;
	}
	if (!recorder_is_storage_mounted() || recorder_is_active()) {
		return;
	}
	if (!recorder_sd_fs_lock(200)) {
		return;
	}
	if (!recorder_is_storage_mounted() || recorder_is_active() ||
	    !atomic_cas(&s_status_file_dirty, 1, 0)) {
		recorder_sd_fs_unlock();
		return;
	}
	(void)config_store_write_status_file("/SD:/config_status.txt");
	recorder_sd_fs_unlock();
#else
	s_status_file_dirty = false;
#endif
}

int config_store_write_status_file(const char *path)
{
#ifdef __ZEPHYR__
	if (!recorder_sd_fs_lock(500)) {
		config_store_mark_status_dirty();
		return -EBUSY;
	}
	if (!recorder_is_storage_mounted() || recorder_is_active()) {
		config_store_mark_status_dirty();
		recorder_sd_fs_unlock();
		return -EBUSY;
	}

	struct fs_file_t file;
	fs_file_t_init(&file);

	int rc = fs_open(&file, path, FS_O_CREATE | FS_O_WRITE);
	if (rc != 0) {
		TRACE("Status file open failed (%d)", rc);
		recorder_sd_fs_unlock();
		return rc;
	}

	/* Truncate if already exists; recreate cleanly if an existing entry has stale cluster/dir state */
	rc = fs_truncate(&file, 0);
	if (rc != 0) {
		TRACE("Status file truncate failed (%d)", rc);
		(void)fs_close(&file);
		(void)fs_unlink(path);
		fs_file_t_init(&file);
		rc = fs_open(&file, path, FS_O_CREATE | FS_O_WRITE);
		if (rc != 0) {
			recorder_sd_fs_unlock();
			return rc;
		}
	}

	static char buf[256];
	size_t buf_len = 0;
	struct wildsonic_config *cfg = console_get_config();
	struct schedule_config scfg;
	scheduler_get_config(&scfg);

#define STATUS_FLUSH_BUF() do { \
		if (buf_len > 0) { \
			ssize_t w = fs_write(&file, buf, buf_len); \
			if (w != (ssize_t)buf_len) { \
				int err_code = (w < 0) ? (int)w : -EIO; \
				TRACE("Status write failed (%d)", err_code); \
				fs_close(&file); \
				recorder_sd_fs_unlock(); \
				return err_code; \
			} \
			buf_len = 0; \
		} \
	} while (0)

#define STATUS_WRITE_LINE(fmt, ...) do { \
		int n = snprintf(buf + buf_len, sizeof(buf) - buf_len, fmt, ##__VA_ARGS__); \
		if (n < 0) { \
			fs_close(&file); \
			recorder_sd_fs_unlock(); \
			return -EINVAL; \
		} \
		if ((size_t)n >= sizeof(buf) - buf_len) { \
			STATUS_FLUSH_BUF(); \
			n = snprintf(buf, sizeof(buf), fmt, ##__VA_ARGS__); \
			if (n < 0) { \
				fs_close(&file); \
				recorder_sd_fs_unlock(); \
				return -EINVAL; \
			} \
			if ((size_t)n >= sizeof(buf)) { \
				n = (int)(sizeof(buf) - 1U); \
			} \
		} \
		buf_len += (size_t)n; \
	} while (0)

	STATUS_WRITE_LINE("Below are the parameters that are configured.\n");

	/* 0. system_time (local time: YYYY-MM-DD HH:MM:SS [+-]HH:MM) */
	struct rtc_calendar_time cur_cal;
	struct rtc_calendar_time loc_cal;
	char tz_sign = '+';
	int32_t tz_abs = scfg.time_zone_offset;
	if (tz_abs < 0) {
		tz_sign = '-';
		tz_abs = -tz_abs;
	}
	uint16_t tz_h = (uint16_t)(tz_abs / 3600);
	uint16_t tz_m = (uint16_t)((tz_abs % 3600) / 60);

	if (rtc_calendar_is_valid() && rtc_calendar_get(&cur_cal) == 0) {
		time_t epoch = scheduler_calendar_to_epoch(&cur_cal) + (time_t)scfg.time_zone_offset;
		scheduler_epoch_to_calendar(epoch, &loc_cal);
	} else {
		/* Fallback default timestamp (2025-01-01 00:00:00 UTC + time_zone) if RTC uncalibrated */
		struct rtc_calendar_time base_cal = {
			.year = 2025, .month = 1, .day = 1, .hour = 0, .min = 0, .sec = 0
		};
		time_t epoch = scheduler_calendar_to_epoch(&base_cal) + (time_t)scfg.time_zone_offset;
		scheduler_epoch_to_calendar(epoch, &loc_cal);
	}
	STATUS_WRITE_LINE("system_time=%04u-%02u-%02u %02u:%02u:%02u %c%02u:%02u\n",
	                  loc_cal.year, loc_cal.month, loc_cal.day,
	                  loc_cal.hour, loc_cal.min, loc_cal.sec,
	                  tz_sign, tz_h, tz_m);

	/* 1. time_zone */
	STATUS_WRITE_LINE("time_zone=%c%02u:%02u\n", tz_sign, tz_h, tz_m);

	/* 2. transmission_mode */
	const char *tx_mode = "4G";
	if (cfg) {
		if (cfg->transmission_mode == 0U) {
			tx_mode = "2G";
		} else if (cfg->transmission_mode == 1U) {
			tx_mode = "3G";
		} else {
			tx_mode = "4G";
		}
	}
	STATUS_WRITE_LINE("transmission_mode=%s\n", tx_mode);

	/* 3. sampling_frequency */
	STATUS_WRITE_LINE("sampling_frequency=%u\n", cfg ? cfg->sampling_rate : 192000);

	/* 4. record_length */
	STATUS_WRITE_LINE("record_length=%u\n", cfg ? cfg->recording_length : 20);

	/* 5. sleep_interval */
	STATUS_WRITE_LINE("sleep_interval=%u\n", cfg ? cfg->sleep_pause_interval : 60);

	/* 6. date_range */
	char date_buf[64];
	if (scfg.start_date.year == 0 || scfg.end_date.year == 0) {
		snprintf(date_buf, sizeof(date_buf), "9999/99/99-9999/99/99");
	} else {
		snprintf(date_buf, sizeof(date_buf), "%04u/%02u/%02u-%04u/%02u/%02u",
		         scfg.start_date.year, scfg.start_date.month, scfg.start_date.day,
		         scfg.end_date.year, scfg.end_date.month, scfg.end_date.day);
	}
	STATUS_WRITE_LINE("date_range=%s, Note: The date range is inclusive of the start and end dates. 9999/99/99 means no date is selected.\n", date_buf);

	/* 7. time_of_day (skipped per OnBootConfig.cpp:413) */

	/* 8-17. time_of_day_0 through time_of_day_9 */
	const struct schedule_tod_range *eff_tod = scfg.tod_ranges;
	struct schedule_tod_range sun_tod_ranges[SCHEDULER_MAX_TIME_OF_DAY_RANGES];
	if (scfg.sun_recording_mode != SUN_MODE_DISABLED) {
		uint32_t num_sun_ranges = 0;
		if (solar_compute_tod_ranges_for_date(&scfg, (int)loc_cal.year, (int)loc_cal.month,
		                                     (int)loc_cal.day, sun_tod_ranges, &num_sun_ranges) &&
		    num_sun_ranges > 0) {
			for (uint32_t j = num_sun_ranges; j < SCHEDULER_MAX_TIME_OF_DAY_RANGES; j++) {
				sun_tod_ranges[j].start_second = 0;
				sun_tod_ranges[j].end_second = 0;
			}
			eff_tod = sun_tod_ranges;
		}
	}
	for (int i = 0; i < SCHEDULER_MAX_TIME_OF_DAY_RANGES; i++) {
		if (scheduler_is_valid_tod_range(&eff_tod[i])) {
			STATUS_WRITE_LINE("time_of_day_%d=%02u:%02u:%02u-%02u:%02u:%02u\n",
			                  i,
			                  eff_tod[i].start_second / 3600,
			                  (eff_tod[i].start_second / 60) % 60,
			                  eff_tod[i].start_second % 60,
			                  eff_tod[i].end_second / 3600,
			                  (eff_tod[i].end_second / 60) % 60,
			                  eff_tod[i].end_second % 60);
		}
	}

	/* 18. days_of_week */
	char dow_buf[8];
	size_t d_idx = 0;
	static const char dow_chars[] = "MTWRFSU";
	for (int i = 0; i < 7; i++) {
		if (scfg.day_of_week_mask & (1U << i)) {
			dow_buf[d_idx++] = dow_chars[i];
		}
	}
	dow_buf[d_idx] = '\0';
	STATUS_WRITE_LINE("days_of_week=%s\n", dow_buf);

	/* 19. bits_per_sample */
	STATUS_WRITE_LINE("bits_per_sample=%u\n", cfg ? cfg->audio_sampling_width : 16);

	/* 20. number_of_channels */
	STATUS_WRITE_LINE("number_of_channels=%u\n", cfg ? cfg->num_audio_channels : 1);

	/* 21. mic_gain */
	STATUS_WRITE_LINE("mic_gain=%.1f\n", (double)(cfg ? cfg->mic_gain_times_ten : 0) / 10.0);

	/* 22. lower_cutoff_frequency */
	STATUS_WRITE_LINE("lower_cutoff_frequency=%u\n", cfg ? cfg->lower_cutoff_frequency : 80);

	/* 23. upper_cutoff_frequency */
	STATUS_WRITE_LINE("upper_cutoff_frequency=%u\n", cfg ? cfg->upper_cutoff_frequency : 20000);

	/* 24. folder_structure */
	const char *fldr_str = (cfg && cfg->folder_structure == 1) ? "daily" :
			       ((cfg && cfg->folder_structure == 2) ? "hourly" : "flat");
	STATUS_WRITE_LINE("folder_structure=%s\n", fldr_str);

	/* 25. location */
	if (scfg.latitude_e7 != SCHEDULER_INVALID_LOCATION_COORDINATE &&
	    scfg.longitude_e7 != SCHEDULER_INVALID_LOCATION_COORDINATE) {
		STATUS_WRITE_LINE("location=%.7f %.7f\n",
		                  (double)scfg.latitude_e7 / 10000000.0,
		                  (double)scfg.longitude_e7 / 10000000.0);
	} else {
		STATUS_WRITE_LINE("location=Not set\n");
	}

	/* 26. sms_frequency */
	STATUS_WRITE_LINE("sms_frequency=%u\n", cfg ? cfg->sms_frequency : 3600U);

	/* 27. low_battery_threshold */
	STATUS_WRITE_LINE("low_battery_threshold=%u\n", cfg ? cfg->low_battery_threshold : 2700U);

	/* 28. build_version */
	STATUS_WRITE_LINE("build_version=v1.2.0\n");

	/* 29. build_datetime */
	STATUS_WRITE_LINE("build_datetime=%s %s\n", __DATE__, __TIME__);

	/* 30. build_sha */
#ifndef WILDSONIC_GIT_COMMIT
#define WILDSONIC_GIT_COMMIT "unknown"
#endif
	STATUS_WRITE_LINE("build_sha=%s\n", WILDSONIC_GIT_COMMIT);

	/* 31. sun_recording_mode */
	const char *sun_mode_str = "Disabled";
	switch (scfg.sun_recording_mode) {
	case SUN_MODE_SUNRISE:
		sun_mode_str = "Sunrise";
		break;
	case SUN_MODE_SUNSET:
		sun_mode_str = "Sunset";
		break;
	case SUN_MODE_SUNRISE_AND_SUNSET:
		sun_mode_str = "Sunrise and Sunset";
		break;
	case SUN_MODE_SUNRISE_TO_SUNSET:
		sun_mode_str = "Sunrise to Sunset";
		break;
	case SUN_MODE_SUNSET_TO_SUNRISE:
		sun_mode_str = "Sunset to Sunrise";
		break;
	default:
		sun_mode_str = "Disabled";
		break;
	}
	STATUS_WRITE_LINE("sun_recording_mode=%s\n", sun_mode_str);

	/* 32-36. sun intervals (only when sun mode is not disabled) */
	if (scfg.sun_recording_mode != SUN_MODE_DISABLED) {
		STATUS_WRITE_LINE("sunrise_interval_before=%u\n", (unsigned int)scfg.sunrise_interval_before);
		STATUS_WRITE_LINE("sunrise_interval_after=%u\n", (unsigned int)scfg.sunrise_interval_after);
		STATUS_WRITE_LINE("sunset_interval_before=%u\n", (unsigned int)scfg.sunset_interval_before);
		STATUS_WRITE_LINE("sunset_interval_after=%u\n", (unsigned int)scfg.sunset_interval_after);
		STATUS_WRITE_LINE("sunrise_sunset_rounding=%u\n", (unsigned int)scfg.sunrise_sunset_rounding);
	}

	STATUS_FLUSH_BUF();

#undef STATUS_WRITE_LINE
#undef STATUS_FLUSH_BUF

	rc = fs_sync(&file);
	if (rc != 0) {
		TRACE("Status file sync failed (%d)", rc);
		fs_close(&file);
		recorder_sd_fs_unlock();
		return rc;
	}
	rc = fs_close(&file);
	if (rc != 0) {
		TRACE("Status file close failed (%d)", rc);
		recorder_sd_fs_unlock();
		return rc;
	}
	atomic_set(&s_status_file_dirty, 0);
	recorder_sd_fs_unlock();
	return 0;
#else
	ARG_UNUSED(path);
	return 0;
#endif
}

static bool sd_parse_u32(const char *s, uint32_t *out)
{
	if (!s || !isdigit((unsigned char)*s)) {
		return false;
	}
	char *endptr = NULL;
	errno = 0;
	unsigned long v = strtoul(s, &endptr, 10);
	if (endptr == s || *endptr != '\0' || errno == ERANGE || v > UINT32_MAX) {
		return false;
	}
	if (out) {
		*out = (uint32_t)v;
	}
	return true;
}

static bool sd_parse_double(const char *s, double *out)
{
	if (!s || *s == '\0') {
		return false;
	}
	char *endptr = NULL;
	errno = 0;
	double v = strtod(s, &endptr);
	if (endptr == s || *endptr != '\0' || errno == ERANGE || !isfinite(v)) {
		return false;
	}
	if (out) {
		*out = v;
	}
	return true;
}

static void sd_strip_date_note_suffix(char *val)
{
	if (!val) {
		return;
	}
	static const char note_tag[] = ", Note:";
	const size_t tag_len = sizeof(note_tag) - 1U;
	for (char *p = val; *p != '\0'; p++) {
		if (strncasecmp(p, note_tag, tag_len) == 0) {
			*p = '\0';
			break;
		}
	}
	size_t n = strlen(val);
	while (n > 0U && isspace((unsigned char)val[n - 1U])) {
		val[--n] = '\0';
	}
}

int config_store_import_sd(void)
{
#ifdef __ZEPHYR__
	const char *ini_path = "/SD:/config.ini";
	const char *bak_path = "/SD:/config.bak";
	const char *status_path = "/SD:/config_status.txt";

	struct fs_dirent entry;
	if (fs_stat(ini_path, &entry) != 0) {
		/* config.ini not present on SD card; refresh config_status.txt from active config */
		(void)config_store_write_status_file(status_path);
		return 0;
	}

	struct fs_file_t file;
	fs_file_t_init(&file);
	int rc = fs_open(&file, ini_path, FS_O_READ);
	if (rc != 0) {
		TRACE("Failed to open %s (%d)", ini_path, rc);
		config_store_write_status_file(status_path);
		return rc;
	}

	struct wildsonic_config orig_cfg = *console_get_config();
	struct schedule_config orig_scfg;
	scheduler_get_config(&orig_scfg);

	char line[256];
	size_t line_pos = 0;
	char ch;
	bool updated = false;
	bool import_error = false;
	bool discarding_oversized = false;
	bool tod_reset_done = false;
	ssize_t read_bytes = 0;

	while ((read_bytes = fs_read(&file, &ch, 1)) == 1 || line_pos > 0) {
		if (read_bytes == 1) {
			if (discarding_oversized) {
				if (ch == '\n') {
					discarding_oversized = false;
					line_pos = 0;
				}
				continue;
			}

			if (ch == '\r') {
				continue;
			}

			if (ch != '\n') {
				if (line_pos >= sizeof(line) - 1) {
					TRACE("SD config line >%uB, skipping", (unsigned int)(sizeof(line) - 1));
					import_error = true;
					discarding_oversized = true;
					line_pos = 0;
					continue;
				}
				line[line_pos++] = ch;
				continue;
			}
		}

		/* We have reached a newline or EOF with pending characters */
		line[line_pos] = '\0';
		line_pos = 0;

		/* Trim comment */
		char *hash = strchr(line, '#');
		if (hash) *hash = '\0';
		char *semi = strchr(line, ';');
		if (semi) *semi = '\0';

		/* Trim leading whitespace */
		char *start = line;
		while (*start && isspace((unsigned char)*start)) start++;

		/* Trim trailing whitespace */
		size_t len = strlen(start);
		while (len > 0 && isspace((unsigned char)start[len - 1])) {
			start[--len] = '\0';
		}

		if (len == 0) {
			if (read_bytes != 1) break;
			continue;
		}

		/* Section headers like [Config] and config_status banner are ignored without error */
		if ((start[0] == '[' && start[len - 1] == ']') ||
		    strcmp(start, "Below are the parameters that are configured.") == 0) {
			if (read_bytes != 1) break;
			continue;
		}

		char *eq = strchr(start, '=');
		if (!eq) {
			TRACE("Unknown/bad config option: %s", start);
			import_error = true;
			if (read_bytes != 1) break;
			continue;
		}

		*eq = '\0';
		char *key = start;
		char *val = eq + 1;

		/* Trim key trailing spaces */
		size_t klen = strlen(key);
		while (klen > 0 && isspace((unsigned char)key[klen - 1])) {
			key[--klen] = '\0';
		}

		/* Trim val leading spaces */
		while (*val && isspace((unsigned char)*val)) val++;
		/* Trim val trailing spaces */
		size_t vlen = strlen(val);
		while (vlen > 0 && isspace((unsigned char)val[vlen - 1])) {
			val[--vlen] = '\0';
		}

		/* Strip surrounding quotes from value if present */
		if (vlen >= 2 && ((val[0] == '"' && val[vlen - 1] == '"') ||
		                  (val[0] == '\'' && val[vlen - 1] == '\''))) {
			val++;
			vlen -= 2;
			val[vlen] = '\0';
		}

		if (val[0] == '\0') {
			TRACE("Missing value for config option: %s", key);
			import_error = true;
			if (read_bytes != 1) break;
			continue;
		}

		char cmd_buf[256];
		cmd_buf[0] = '\0';
		int fmt_len = 0;

		if (strcasecmp(key, "sampling_frequency") == 0 || strcasecmp(key, "samf") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SAMF %s", val);
		} else if (strcasecmp(key, "record_length") == 0 || strcasecmp(key, "rect") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "RECT %s", val);
		} else if (strcasecmp(key, "sleep_interval") == 0 || strcasecmp(key, "sleep") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SLEEP %s", val);
		} else if (strcasecmp(key, "bits_per_sample") == 0 || strcasecmp(key, "btps") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "BTPS %s", val);
		} else if (strcasecmp(key, "number_of_channels") == 0 || strcasecmp(key, "numch") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "NUMCH %s", val);
		} else if (strcasecmp(key, "mic_gain") == 0 || strcasecmp(key, "gain") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "GAIN %s", val);
		} else if (strcasecmp(key, "lower_cutoff_frequency") == 0 || strcasecmp(key, "lcutoff") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "LCUTOFF %s", val);
		} else if (strcasecmp(key, "upper_cutoff_frequency") == 0 || strcasecmp(key, "ucutoff") == 0) {
			uint32_t ucut_val = 0;
			if (sd_parse_u32(val, &ucut_val)) {
				struct wildsonic_config *cur_cfg = console_get_config();
				uint32_t cur_rate = cur_cfg ? cur_cfg->sampling_rate : 48000U;
				uint32_t max_nyquist = (cur_rate * 49U) / 100U;
				if (ucut_val > 0U && ucut_val >= max_nyquist) {
					ucut_val = dsp_validate_lpf_cutoff(cur_rate, ucut_val);
				}
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "UCUTOFF %u", ucut_val);
			} else {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "UCUTOFF %s", val);
			}
		} else if (strcasecmp(key, "date_range") == 0 || strcasecmp(key, "daterange") == 0) {
			sd_strip_date_note_suffix(val);
			if (strncmp(val, "9999", 4) == 0 &&
			    (val[4] == '\0' || strcmp(val, "9999/99/99") == 0 ||
			     strcmp(val, "9999/99/99-9999/99/99") == 0 ||
			     strcmp(val, "9999/99/99 - 9999/99/99") == 0 ||
			     strcmp(val, "99999999-99999999") == 0)) {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "DATERANGE clear");
			} else {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "DATERANGE %s", val);
			}
		} else if (strncasecmp(key, "time_of_day_", 12) == 0) {
			if (isdigit((unsigned char)key[12]) && key[13] == '\0') {
				int idx = key[12] - '0';
				if (!tod_reset_done) {
					struct schedule_config scfg;
					scheduler_get_config(&scfg);
					scheduler_reset_tod_ranges(scfg.tod_ranges, SCHEDULER_MAX_TIME_OF_DAY_RANGES);
					scheduler_set_config(&scfg);
					tod_reset_done = true;
				}
				if (strcasecmp(val, "00:00:00-24:00:00") == 0 ||
				    strcasecmp(val, "00:00:00 - 24:00:00") == 0) {
					if (read_bytes != 1) break;
					continue;
				}
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "TIMEOFDAY %d %s", idx, val);
			} else {
				TRACE("Unknown/bad config option: %s", key);
				import_error = true;
				if (read_bytes != 1) break;
				continue;
			}
		} else if (strcasecmp(key, "time_of_day") == 0 || strcasecmp(key, "timeofday") == 0) {
			if (!tod_reset_done) {
				struct schedule_config scfg;
				scheduler_get_config(&scfg);
				scheduler_reset_tod_ranges(scfg.tod_ranges, SCHEDULER_MAX_TIME_OF_DAY_RANGES);
				scheduler_set_config(&scfg);
				tod_reset_done = true;
			}
			if (strcasecmp(val, "00:00:00-24:00:00") == 0 ||
			    strcasecmp(val, "00:00:00 - 24:00:00") == 0) {
				if (read_bytes != 1) break;
				continue;
			}
			if (sd_parse_u32(val, NULL)) {
				TRACE("SD config invalid time_of_day: %s", val);
				import_error = true;
				if (read_bytes != 1) break;
				continue;
			}
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "TIMEOFDAY %s", val);
		} else if (strcasecmp(key, "days_of_week") == 0 || strcasecmp(key, "daysofweek") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "DAYSOFWEEK %s", val);
		} else if (strcasecmp(key, "time_zone") == 0 || strcasecmp(key, "timezone") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "TIMEZONE %s", val);
		} else if (strcasecmp(key, "system_time") == 0 || strcasecmp(key, "datetime") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "DATETIME %s", val);
		} else if (strcasecmp(key, "folder_structure") == 0 || strcasecmp(key, "fldr") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "FLDR %s", val);
		} else if (strcasecmp(key, "transmission_mode") == 0 || strcasecmp(key, "gsm") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "GSM %s", val);
		} else if (strcasecmp(key, "location") == 0) {
			if (strcasecmp(val, "Not set") == 0 || strcasecmp(val, "none") == 0 || strcasecmp(val, "clear") == 0) {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "LOC clear");
			} else {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "LOC %s", val);
			}
		} else if (strcasecmp(key, "sms_frequency") == 0 || strcasecmp(key, "smsfreq") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SMSFREQ %s", val);
		} else if (strcasecmp(key, "low_battery_threshold") == 0 || strcasecmp(key, "lbat") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "LBAT %s", val);
		} else if (strcasecmp(key, "latitude") == 0 || strcasecmp(key, "lat") == 0) {
			double lat_val = 0.0;
			if (sd_parse_double(val, &lat_val) && lat_val >= -90.0 && lat_val <= 90.0) {
				struct wildsonic_config *cfg = console_get_config();
				int32_t e7 = (lat_val >= 0.0) ? (int32_t)floor(lat_val * 10000000.0 + 0.5) : (int32_t)ceil(lat_val * 10000000.0 - 0.5);
				if (cfg) {
					cfg->location_lat_e7 = e7;
					cfg->latitude_e7 = e7;
				}
				struct schedule_config scfg;
				scheduler_get_config(&scfg);
				scfg.latitude_e7 = e7;
				scheduler_set_config(&scfg);
				updated = true;
			} else {
				TRACE("SD config invalid latitude: %s", val);
				import_error = true;
			}
			if (read_bytes != 1) break;
			continue;
		} else if (strcasecmp(key, "longitude") == 0 || strcasecmp(key, "lon") == 0) {
			double lon_val = 0.0;
			if (sd_parse_double(val, &lon_val) && lon_val >= -180.0 && lon_val <= 180.0) {
				struct wildsonic_config *cfg = console_get_config();
				int32_t e7 = (lon_val >= 0.0) ? (int32_t)floor(lon_val * 10000000.0 + 0.5) : (int32_t)ceil(lon_val * 10000000.0 - 0.5);
				if (cfg) {
					cfg->location_lon_e7 = e7;
					cfg->longitude_e7 = e7;
				}
				struct schedule_config scfg;
				scheduler_get_config(&scfg);
				scfg.longitude_e7 = e7;
				scheduler_set_config(&scfg);
				updated = true;
			} else {
				TRACE("SD config invalid longitude: %s", val);
				import_error = true;
			}
			if (read_bytes != 1) break;
			continue;
		} else if (strcasecmp(key, "sun_recording_mode") == 0 || strcasecmp(key, "sunmode") == 0) {
			uint32_t sun_num = 0;
			if (sd_parse_u32(val, &sun_num)) {
				static const char *const sun_names[] = {
					"Disabled", "Sunrise", "Sunset",
					"Sunrise and Sunset", "Sunrise to Sunset", "Sunset to Sunrise"
				};
				if (sun_num <= SUN_MODE_SUNSET_TO_SUNRISE) {
					fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNMODE %s", sun_names[sun_num]);
				} else {
					TRACE("SD config invalid sun_recording_mode: %s", val);
					import_error = true;
					if (read_bytes != 1) break;
					continue;
				}
			} else {
				fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNMODE %s", val);
			}
		} else if (strcasecmp(key, "sunrise_interval_before") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNRISEBEF %s", val);
		} else if (strcasecmp(key, "sunrise_interval_after") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNRISEAFT %s", val);
		} else if (strcasecmp(key, "sunset_interval_before") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNSETBEF %s", val);
		} else if (strcasecmp(key, "sunset_interval_after") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNSETAFT %s", val);
		} else if (strcasecmp(key, "sunrise_sunset_rounding") == 0) {
			fmt_len = snprintf(cmd_buf, sizeof(cmd_buf), "SUNROUND %s", val);
		} else if (strcasecmp(key, "build_version") == 0 ||
		           strcasecmp(key, "build_datetime") == 0 ||
		           strcasecmp(key, "build_sha") == 0 ||
		           strcasecmp(key, "psram_staging") == 0) {
			if (read_bytes != 1) break;
			continue;
		} else {
			TRACE("Unknown/bad config option: %s", key);
			import_error = true;
			if (read_bytes != 1) break;
			continue;
		}

		if (fmt_len < 0 || (size_t)fmt_len >= sizeof(cmd_buf)) {
			TRACE("SD config command truncated for key %s", key);
			import_error = true;
		} else if (cmd_buf[0] != '\0') {
			int rc = console_process_line_source(cmd_buf, false, NULL, 0);
			if (rc == 0) {
				updated = true;
			} else {
				TRACE("SD config command failed (%d): %s", rc, cmd_buf);
				import_error = true;
			}
		}

		if (read_bytes != 1) break;
	}

	if (read_bytes < 0) {
		TRACE("SD config read failed (%d)", (int)read_bytes);
		import_error = true;
	}

	fs_close(&file);

	/* Archive config.ini immediately to prevent infinite boot loop on any subsequent fault */
	struct fs_dirent bak_ent;
	if (fs_stat(bak_path, &bak_ent) == 0) {
		(void)fs_unlink(bak_path);
	}
	if (fs_rename(ini_path, bak_path) == 0) {
		TRACE("Config file archived to config.bak");
	} else {
		(void)fs_unlink(ini_path);
		TRACE("Config file deleted");
	}

	if (!import_error && updated) {
		rate_check_result_t imp_rc;
		if (!config_system_validate_rate(&imp_rc)) {
			TRACE("SD config rejected (%s); rolling back", imp_rc.reason);
			import_error = true;
		}
	}

	if (import_error) {
		TRACE("SD config import failed; rolling back");
		*console_get_config() = orig_cfg;
		scheduler_set_config(&orig_scfg);
		config_store_rollback_pending();
		console_sync_staged_to_active();
		updated = false;
	}
	if (updated) {
		config_store_save();
	}
	if (updated) {
		console_sync_staged_to_active();
	}

	config_store_write_status_file(status_path);
	return import_error ? -EINVAL : 0;
#else
	return 0;
#endif
}

void config_store_log_boot_status(void)
{
	if (s_active_slot >= 0) {
		TRACE("Configuration loaded (slot %d, seq %u)", s_active_slot, s_seq);
	} else {
		TRACE("Configuration loaded (defaults)");
	}
}
