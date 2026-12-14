/* SPDX-License-Identifier: Apache-2.0 */
#include "retained_reboot.h"
#include <string.h>

#if defined(__ZEPHYR__)
#include <zephyr/kernel.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/fs/fs.h>
#include "rtc_calendar.h"
#include "scheduler.h"
#include "wildsonic_trace.h"

#if defined(CONFIG_SOC_SERIES_STM32L4X) || defined(CONFIG_SOC_SERIES_STM32WBX)
#include <stm32_ll_usart.h>
#endif

#define FATAL_GUARD_MAGIC 0x47555244U /* "GURD" */

struct fatal_boot_guard {
	uint32_t magic;
	uint32_t count;
	uint32_t first_fatal_epoch_s;
	uint32_t last_fatal_epoch_s;
	bool safe_mode;
};

__attribute__((section(".noinit"))) static struct fatal_record s_retained_fatal;
__attribute__((section(".noinit"))) static struct fatal_boot_guard s_retained_guard;

static char s_fatal_line_buf[160];

static void put_str(char **p, const char *end, const char *s)
{
	while (*s && *p < end - 1) {
		*(*p)++ = *s++;
	}
}

static void put_u32_dec(char **p, const char *end, uint32_t val)
{
	char buf[12];
	int idx = 0;
	if (val == 0) {
		if (*p < end - 1) {
			*(*p)++ = '0';
		}
		return;
	}
	while (val > 0) {
		buf[idx++] = (char)('0' + (val % 10));
		val /= 10;
	}
	while (idx > 0 && *p < end - 1) {
		*(*p)++ = buf[--idx];
	}
}

static void put_u32_hex(char **p, const char *end, uint32_t val)
{
	static const char hex_digits[] = "0123456789abcdef";
	put_str(p, end, "0x");
	for (int shift = 28; shift >= 0; shift -= 4) {
		if (*p < end - 1) {
			*(*p)++ = hex_digits[(val >> shift) & 0x0FU];
		}
	}
}

void fatal_record_save(const struct fatal_record *rec)
{
	if (!rec) {
		return;
	}
	s_retained_fatal = *rec;
	s_retained_fatal.magic = FATAL_RECORD_MAGIC;
}

bool fatal_record_get(struct fatal_record *out_rec)
{
	if (!out_rec) {
		return false;
	}
	if (s_retained_fatal.magic == FATAL_RECORD_MAGIC) {
		*out_rec = s_retained_fatal;
		return true;
	}
	return false;
}

void fatal_record_clear(void)
{
	s_retained_fatal.magic = 0;
}

bool fatal_boot_guard_is_safe_mode(void)
{
	if (s_retained_guard.magic == FATAL_GUARD_MAGIC) {
		return s_retained_guard.safe_mode;
	}
	return false;
}

void fatal_boot_guard_record_fatal(uint64_t now_epoch_s)
{
	uint32_t now_s = (uint32_t)now_epoch_s;
	if (s_retained_guard.magic != FATAL_GUARD_MAGIC) {
		s_retained_guard.magic = FATAL_GUARD_MAGIC;
		s_retained_guard.count = 1;
		s_retained_guard.first_fatal_epoch_s = now_s;
		s_retained_guard.last_fatal_epoch_s = now_s;
		s_retained_guard.safe_mode = false;
	} else {
		if (now_s >= s_retained_guard.first_fatal_epoch_s &&
		    (now_s - s_retained_guard.first_fatal_epoch_s) <= 300U) {
			s_retained_guard.count++;
			s_retained_guard.last_fatal_epoch_s = now_s;
			if (s_retained_guard.count >= 3U) {
				s_retained_guard.safe_mode = true;
			}
		} else {
			s_retained_guard.count = 1;
			s_retained_guard.first_fatal_epoch_s = now_s;
			s_retained_guard.last_fatal_epoch_s = now_s;
			s_retained_guard.safe_mode = false;
		}
	}
}

void fatal_boot_guard_reset(void)
{
	s_retained_guard.magic = 0;
	s_retained_guard.count = 0;
	s_retained_guard.safe_mode = false;
}

void fatal_append_to_sd_log(void)
{
	if (s_retained_fatal.magic != FATAL_RECORD_MAGIC) {
		return;
	}
	struct fs_file_t fp;
	fs_file_t_init(&fp);
	if (fs_open(&fp, "/SD:/fatal.log", FS_O_CREATE | FS_O_WRITE | FS_O_APPEND) == 0) {
		struct rtc_calendar_time now_cal;
		char log_line[192];
		int n = 0;
		if (rtc_calendar_get(&now_cal) == 0 && rtc_calendar_is_valid()) {
			n = snprintf(log_line, sizeof(log_line), "[%04u-%02u-%02u %02u:%02u:%02u] %s\n",
				     now_cal.year, now_cal.month, now_cal.day,
				     now_cal.hour, now_cal.min, now_cal.sec,
				     s_retained_fatal.formatted_line);
		} else {
			n = snprintf(log_line, sizeof(log_line), "[uptime %llu s] %s\n",
				     s_retained_fatal.uptime_ms / 1000ULL,
				     s_retained_fatal.formatted_line);
		}
		if (n > 0) {
			(void)fs_write(&fp, log_line, (size_t)n);
			(void)fs_sync(&fp);
		}
		(void)fs_close(&fp);
		(void)wildsonic_trace_bin_append(WS_TRACE_FILE_W_HAL_SYSTEM_CPP, 0,
		                                 (int64_t)s_retained_fatal.rtc_epoch,
		                                 s_retained_fatal.formatted_line);
	}
	/* Do not clear magic immediately if needed by banner, cleared once processed */
}

/*
 * ============================================================================
 * Application Fatal Error Handler Override
 * ============================================================================
 * Overrides Zephyr's weak k_sys_fatal_error_handler().
 * Formats a single-line diagnostic without printf, saves state to __noinit RAM,
 * updates boot-loop guard, drains UART with 100 ms timeout, and cold reboots.
 * Never halts the system.
 * ============================================================================
 */
void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	k_tid_t cur = k_current_get();
	const char *tname = "unknown";
#if defined(CONFIG_THREAD_NAME)
	if (cur != NULL) {
		const char *n = k_thread_name_get(cur);
		if (n != NULL && n[0] != '\0') {
			tname = n;
		}
	}
#endif

	uint32_t pc = 0;
	uint32_t lr = 0;
	uint32_t xpsr = 0;
	if (esf != NULL) {
		pc = esf->basic.pc;
		lr = esf->basic.lr;
		xpsr = esf->basic.xpsr;
	}

	uint32_t cfsr = 0, mmfar = 0, bfar = 0;
#if defined(CONFIG_ARM)
	cfsr = SCB->CFSR;
	mmfar = SCB->MMFAR;
	bfar = SCB->BFAR;
#endif

	size_t stack_free = 0;
#if defined(CONFIG_THREAD_STACK_INFO)
	if (cur != NULL) {
		(void)k_thread_stack_space_get(cur, &stack_free);
	}
#endif

	uint64_t uptime_ms = (uint64_t)k_uptime_get();
	uint32_t epoch_s = (uint32_t)(uptime_ms / 1000ULL);
	struct rtc_calendar_time now_cal;
	if (rtc_calendar_get(&now_cal) == 0 && rtc_calendar_is_valid()) {
		epoch_s = (uint32_t)scheduler_calendar_to_epoch(&now_cal);
	}

	/* Format single diagnostic line:
	 * FATAL reason=<n> thread=<name> pc=0x.. lr=0x.. stack_free=<n>
	 */
	char *p = s_fatal_line_buf;
	char *end = s_fatal_line_buf + sizeof(s_fatal_line_buf);

	put_str(&p, end, "FATAL reason=");
	put_u32_dec(&p, end, (uint32_t)reason);
	put_str(&p, end, " thread=");
	put_str(&p, end, tname);
	put_str(&p, end, " pc=");
	put_u32_hex(&p, end, pc);
	put_str(&p, end, " lr=");
	put_u32_hex(&p, end, lr);
	put_str(&p, end, " stack_free=");
	put_u32_dec(&p, end, (uint32_t)stack_free);
	put_str(&p, end, "\n");
	*p = '\0';

	/* Save retained record */
	s_retained_fatal.magic = FATAL_RECORD_MAGIC;
	s_retained_fatal.reason = (uint32_t)reason;
	strncpy(s_retained_fatal.thread_name, tname, sizeof(s_retained_fatal.thread_name) - 1);
	s_retained_fatal.thread_name[sizeof(s_retained_fatal.thread_name) - 1] = '\0';
	s_retained_fatal.pc = pc;
	s_retained_fatal.lr = lr;
	s_retained_fatal.xpsr = xpsr;
	s_retained_fatal.cfsr = cfsr;
	s_retained_fatal.mmfar = mmfar;
	s_retained_fatal.bfar = bfar;
	s_retained_fatal.stack_free = (uint32_t)stack_free;
	s_retained_fatal.isr_stack_free = 0;
	s_retained_fatal.uptime_ms = uptime_ms;
	s_retained_fatal.rtc_epoch = epoch_s;
	strncpy(s_retained_fatal.formatted_line, s_fatal_line_buf, sizeof(s_retained_fatal.formatted_line) - 1);
	s_retained_fatal.formatted_line[sizeof(s_retained_fatal.formatted_line) - 1] = '\0';

	/* Update boot-loop guard */
	fatal_boot_guard_record_fatal(epoch_s);

#if defined(CONFIG_SOC_SERIES_STM32L4X) && defined(USART2)
	/* Output line directly over USART2 via polling */
	for (const char *ch = s_fatal_line_buf; *ch != '\0'; ch++) {
		uint32_t timeout_cnt = 0;
		while (!LL_USART_IsActiveFlag_TXE(USART2)) {
			if (++timeout_cnt > 100000U) {
				break;
			}
		}
		LL_USART_TransmitData8(USART2, (uint8_t)*ch);
	}
	/* Drain UART with max 100 ms timeout */
	uint32_t tc_start = k_uptime_get_32();
	while (!LL_USART_IsActiveFlag_TC(USART2)) {
		if ((uint32_t)(k_uptime_get_32() - tc_start) >= 100U) {
			break;
		}
	}
#endif

	/* Set reboot reason in backup domain */
	retained_reboot_set_reason(s_retained_guard.safe_mode ? REBOOT_REASON_SAFE : REBOOT_REASON_FATAL);

	/* Trigger hardware cold reboot */
	sys_reboot(SYS_REBOOT_COLD);

	/* In the impossible event sys_reboot returns, force hardware reset */
#if defined(NVIC_SystemReset)
	NVIC_SystemReset();
#endif
	while (1) {
		/* Halting avoided: wait for reset */
	}
}

#else /* !__ZEPHYR__ (Host test stub) */

static struct fatal_record s_host_fatal;
static bool s_host_safe_mode = false;

void fatal_record_save(const struct fatal_record *rec)
{
	if (rec) {
		s_host_fatal = *rec;
		s_host_fatal.magic = FATAL_RECORD_MAGIC;
	}
}

bool fatal_record_get(struct fatal_record *out_rec)
{
	if (out_rec && s_host_fatal.magic == FATAL_RECORD_MAGIC) {
		*out_rec = s_host_fatal;
		return true;
	}
	return false;
}

void fatal_record_clear(void)
{
	s_host_fatal.magic = 0;
}

bool fatal_boot_guard_is_safe_mode(void)
{
	return s_host_safe_mode;
}

void fatal_boot_guard_record_fatal(uint64_t now_epoch_s)
{
	(void)now_epoch_s;
}

void fatal_boot_guard_reset(void)
{
	s_host_safe_mode = false;
}

void fatal_append_to_sd_log(void) {}

#endif
