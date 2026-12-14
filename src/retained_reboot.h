/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RETAINED_REBOOT_H_
#define RETAINED_REBOOT_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	REBOOT_REASON_NONE = 0,
	REBOOT_REASON_USER_RBT,
	REBOOT_REASON_USER_ARBT,
	REBOOT_REASON_ASSERT,
	REBOOT_REASON_WDT,
	REBOOT_REASON_SLEEP_FAIL,
	REBOOT_REASON_STORAGE_FAIL,
	REBOOT_REASON_PIN_RESET,
	REBOOT_REASON_POWER_ON_RESET,
	REBOOT_REASON_SOFTWARE_RESET,
	REBOOT_REASON_SLEEP_WAKE_RTC,
	REBOOT_REASON_SLEEP_WAKE_GPIO,
	REBOOT_REASON_FATAL,
	REBOOT_REASON_SAFE,
	REBOOT_REASON_UNKNOWN
} reboot_reason_t;

#define FATAL_RECORD_MAGIC 0x4641544CU /* "FATL" */

struct fatal_record {
	uint32_t magic;
	uint32_t reason;
	char thread_name[16];
	uint32_t pc;
	uint32_t lr;
	uint32_t xpsr;
	uint32_t cfsr;
	uint32_t mmfar;
	uint32_t bfar;
	uint32_t stack_free;
	uint32_t isr_stack_free;
	uint64_t uptime_ms;
	uint32_t rtc_epoch;
	char formatted_line[128];
};

struct retained_reboot_info {
	reboot_reason_t reason;
	uint32_t assert_id;
	uint32_t assert_line;
	char assert_file[32];
};

void retained_reboot_init(void);
void retained_reboot_capture_csr(uint32_t csr);
void retained_reboot_set_reason(reboot_reason_t reason);
void retained_reboot_set_assert(uint32_t id, const char *file, uint32_t line);
reboot_reason_t retained_reboot_get(struct retained_reboot_info *out_info);
const char *retained_reboot_reason_str(reboot_reason_t reason);

/* Retained fatal record and boot-loop protection */
void fatal_record_save(const struct fatal_record *rec);
bool fatal_record_get(struct fatal_record *out_rec);
void fatal_record_clear(void);

bool fatal_boot_guard_is_safe_mode(void);
void fatal_boot_guard_record_fatal(uint64_t now_epoch_s);
void fatal_boot_guard_reset(void);
void fatal_append_to_sd_log(void);

#ifdef __cplusplus
}
#endif

#endif /* RETAINED_REBOOT_H_ */
