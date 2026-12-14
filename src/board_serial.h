/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file board_serial.h
 * @brief Write-once, WRP-protected board serial storage on STM32L476.
 *
 * Format (18 characters + NUL):
 *   WS<MODEL:4>V<version:3><mfgdate:8>   e.g. WSULTRV10020260101
 *
 * Stored in dedicated DTS partition `board_serial_partition` (Bank 2 page 255,
 * 0x080FF800..0x080FFFFF, 2 KB), completely separate from config_store slots.
 * Once provisioned via SERNO, Option Byte WRP (Bank 2 Area A, page 255) is
 * enabled so only a hardware OB unlock/re-provision can modify it.
 */
#ifndef BOARD_SERIAL_H_
#define BOARD_SERIAL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_SERIAL_LEN      18U
#define BOARD_SERIAL_BUF_SIZE 20U

/**
 * @brief Read board serial from dedicated flash page once at boot and cache in RAM.
 *
 * Subsequent calls to board_serial_get() and board_serial_is_valid() use the RAM
 * cache without re-reading flash.
 *
 * @return 0 if a valid serial was loaded, -ENOENT if unprovisioned, or negative errno.
 */
int board_serial_init(void);

/**
 * @brief Validate a candidate 18-character board serial string.
 *
 * Expected format: WS<MODEL:4>V<version:3><mfgdate:8>
 *   - indices 0..1: "WS"
 *   - indices 2..5: 4 alphanumeric chars
 *   - index  6    : 'V'
 *   - indices 7..17: 11 decimal digits (3-digit version + YYYYMMDD)
 */
bool board_serial_validate(const char *serial);

/**
 * @brief Return cached board serial string (empty string "" if unset).
 */
const char *board_serial_get(void);

/**
 * @brief Return true if a valid board serial is cached in RAM.
 */
bool board_serial_is_valid(void);

/**
 * @brief Return true if Option Byte WRP is active on the dedicated serial page.
 */
bool board_serial_is_wrp_enabled(void);

/**
 * @brief Write-once provisioning of board serial + Option Byte WRP lock.
 *
 * Rejects if:
 *  - serial fails format validation (-EINVAL)
 *  - a valid serial record already exists (-EEXIST)
 *  - Option Byte WRP is already active on the serial page (-EACCES, *wrp_err = true)
 *
 * Programs the dedicated 2 KB page, verifies readback + CRC32, updates RAM cache,
 * and programs Bank 2 WRP (page 255 only; does NOT touch RDP or SWD).
 *
 * @param serial   18-char NUL-terminated board serial string.
 * @param wrp_err  Optional out flag set true when rejected/failed due to WRPERR.
 * @param ob_pending Optional out flag set true when OB WRP was programmed and
 *                   board_serial_apply_wrp_reset() should be called.
 * @return 0 on success, negative errno on rejection/failure.
 */
int board_serial_write_once(const char *serial, bool *wrp_err, bool *ob_pending);

/**
 * @brief Launch Option Byte reload (triggers MCU reset so WRP takes effect).
 */
void board_serial_apply_wrp_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_SERIAL_H_ */
