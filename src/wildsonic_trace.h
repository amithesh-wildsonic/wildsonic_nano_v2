/* SPDX-License-Identifier: Apache-2.0 */
#ifndef WILDSONIC_TRACE_H_
#define WILDSONIC_TRACE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void wildsonic_trace_init(void);
void wildsonic_trace_start_pump(void);
void wildsonic_trace_flush(void);
void wildsonic_trace_set_async(bool enable);
uint32_t wildsonic_trace_get_dropped(void);
int wildsonic_trace_get_stack_free(size_t *total_bytes, size_t *unused_bytes);

void wildsonic_trace_emit(const char *file, int line, const char *fmt, ...);
void wildsonic_raw_emit(const char *fmt, ...);

/* Binary Trace Log File Format (compatible with original WildSonic trace_parse) */
enum wildsonic_trace_file_id {
	WS_TRACE_FILE_MAIN_CPP           = 0,
	WS_TRACE_FILE_ADMIN_TASK_CPP      = 1,
	WS_TRACE_FILE_AUDIO_TASK_CPP      = 2,
	WS_TRACE_FILE_COMM_TASK_CPP       = 3,
	WS_TRACE_FILE_DETECT_TASK_CPP     = 4,
	WS_TRACE_FILE_STORAGE_TASK_CPP    = 5,
	WS_TRACE_FILE_BLE_COMM_CPP        = 6,
	WS_TRACE_FILE_W_HAL_GSM_CPP       = 7,
	WS_TRACE_FILE_W_HAL_GSM_MAXIM_CPP = 8,
	WS_TRACE_FILE_W_HAL_I2C_CPP       = 9,
	WS_TRACE_FILE_W_HAL_I2S_CPP       = 10,
	WS_TRACE_FILE_W_HAL_RTC_CPP       = 11,
	WS_TRACE_FILE_W_HAL_SD_CARD_CPP   = 12,
	WS_TRACE_FILE_W_HAL_SPI_CPP       = 13,
	WS_TRACE_FILE_W_HAL_SYSTEM_CPP    = 14,
	WS_TRACE_FILE_W_HAL_UART_CPP      = 15,
	WS_TRACE_FILE_W_HAL_I2S_SGTL_CPP  = 16,
	WS_TRACE_FILE_W_HAL_I2S_TLV_CPP   = 17,
	WS_TRACE_FILE_W_HAL_I2S_MXC_CPP   = 18,
	WS_TRACE_FILE_W_HAL_I2S_SPH_CPP   = 19,
	WS_TRACE_FILE_W_HAL_FLASH_CPP     = 20,
	WS_TRACE_FILE_W_HAL_PM_CPP        = 21,
};

struct wildsonic_trace_log_hdr {
	uint16_t entry_size;        /* Total entry size (header + args + pad) */
	uint8_t  core;              /* Core ID = 0 */
	uint8_t  rsvd0;             /* Reserved = 0 */
	uint16_t trace_file_number; /* Enum wildsonic_trace_file_id */
	uint16_t line_number;       /* File line number */
	int64_t  time;              /* RTC epoch seconds (64-bit) */
} __attribute__((packed));

uint16_t wildsonic_trace_file_to_id(const char *filename);
int wildsonic_trace_bin_append(uint16_t file_id, uint16_t line, int64_t timestamp, const char *msg);
int wildsonic_trace_bin_record(const char *file, int line, const char *fmt, ...);
int wildsonic_trace_bin_flush(void);
void wildsonic_trace_set_sd_paused(bool paused);
uint32_t wildsonic_trace_bin_get_dropped(void);

#define WILDSONIC_TRACE(fmt, ...) \
	wildsonic_trace_emit(__FILE__, __LINE__, fmt, ##__VA_ARGS__)

#define TRACE(fmt, ...) \
	wildsonic_trace_emit(__FILE__, __LINE__, fmt, ##__VA_ARGS__)

#define TRACE_RAW(fmt, ...) \
	wildsonic_raw_emit(fmt, ##__VA_ARGS__)

#if defined(CONFIG_WILDSONIC_TEST_OUTPUT)
#define TRACE_TEST(fmt, ...) \
	wildsonic_trace_emit(__FILE__, __LINE__, fmt, ##__VA_ARGS__)
#define TRACE_RAW_TEST(fmt, ...) \
	wildsonic_raw_emit(fmt, ##__VA_ARGS__)
#else
#define TRACE_TEST(fmt, ...) do { } while (0)
#define TRACE_RAW_TEST(fmt, ...) do { } while (0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* WILDSONIC_TRACE_H_ */
