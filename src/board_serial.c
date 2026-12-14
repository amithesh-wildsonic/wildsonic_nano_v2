/* SPDX-License-Identifier: Apache-2.0 */
#include "board_serial.h"

#include <ctype.h>
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>

#if defined(CONFIG_SOC_SERIES_STM32L4X)
#include <stm32l4xx.h>
#endif

#define BOARD_SERIAL_PARTITION_NODE DT_NODELABEL(board_serial_partition)
#define BOARD_SERIAL_MAGIC          0x5753534EU /* "WSSN" */
#define BOARD_SERIAL_RECORD_VERSION 1U

/* STM32L476RG dual-bank 1 MB: Bank 2 has 256 x 2 KB pages (indices 0..255).
 * 0x080FF800 is Bank 2 page 255 (the last 2 KB page of flash). */
#define BOARD_SERIAL_BANK2_PAGE_IDX 255U

struct __attribute__((packed, aligned(8))) board_serial_record {
	uint32_t magic;
	uint16_t version;
	uint16_t reserved;
	char serial[BOARD_SERIAL_BUF_SIZE];
	uint32_t crc32;
};

BUILD_ASSERT(sizeof(struct board_serial_record) == 32U,
	     "board_serial_record must be 32 bytes (double-word aligned)");

static char s_cached_serial[BOARD_SERIAL_BUF_SIZE];
static bool s_serial_valid;

static uint32_t record_crc32(const struct board_serial_record *rec)
{
	const uint8_t *data = (const uint8_t *)rec;
	size_t len = offsetof(struct board_serial_record, crc32);
	uint32_t crc = 0xFFFFFFFFU;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
		}
	}
	return ~crc;
}

bool board_serial_validate(const char *serial)
{
	if (!serial) {
		return false;
	}
	if (strlen(serial) != BOARD_SERIAL_LEN) {
		return false;
	}
	if (serial[0] != 'W' || serial[1] != 'S' || serial[6] != 'V') {
		return false;
	}
	for (size_t i = 2; i < 6; i++) {
		if (!isalnum((unsigned char)serial[i])) {
			return false;
		}
	}
	for (size_t i = 7; i < BOARD_SERIAL_LEN; i++) {
		if (!isdigit((unsigned char)serial[i])) {
			return false;
		}
	}
	return true;
}

static bool record_is_valid(const struct board_serial_record *rec)
{
	if (!rec) {
		return false;
	}
	if (rec->magic != BOARD_SERIAL_MAGIC ||
	    rec->version != BOARD_SERIAL_RECORD_VERSION) {
		return false;
	}
	if (rec->serial[BOARD_SERIAL_LEN] != '\0') {
		return false;
	}
	if (record_crc32(rec) != rec->crc32) {
		return false;
	}
	return board_serial_validate(rec->serial);
}

static int read_record_from_flash(struct board_serial_record *rec)
{
#if DT_NODE_EXISTS(BOARD_SERIAL_PARTITION_NODE)
	const struct flash_area *fa = NULL;
	int rc = flash_area_open(PARTITION_ID(board_serial_partition), &fa);
	if (rc != 0) {
		return rc;
	}
	rc = flash_area_read(fa, 0, rec, sizeof(*rec));
	flash_area_close(fa);
	return rc;
#else
	ARG_UNUSED(rec);
	return -ENODEV;
#endif
}

int board_serial_init(void)
{
	struct board_serial_record rec;
	memset(&rec, 0, sizeof(rec));
	memset(s_cached_serial, 0, sizeof(s_cached_serial));
	s_serial_valid = false;

	int rc = read_record_from_flash(&rec);
	if (rc != 0) {
		return rc;
	}
	if (!record_is_valid(&rec)) {
		return -ENOENT;
	}

	memcpy(s_cached_serial, rec.serial, BOARD_SERIAL_BUF_SIZE);
	s_serial_valid = true;
	return 0;
}

const char *board_serial_get(void)
{
	return s_serial_valid ? s_cached_serial : "";
}

bool board_serial_is_valid(void)
{
	return s_serial_valid;
}

bool board_serial_is_wrp_enabled(void)
{
#if defined(CONFIG_SOC_SERIES_STM32L4X)
	uint32_t wrp2a = FLASH->WRP2AR;
	uint32_t a_start = (wrp2a & FLASH_WRP2AR_WRP2A_STRT_Msk) >> FLASH_WRP2AR_WRP2A_STRT_Pos;
	uint32_t a_end = (wrp2a & FLASH_WRP2AR_WRP2A_END_Msk) >> FLASH_WRP2AR_WRP2A_END_Pos;
	if (a_start <= BOARD_SERIAL_BANK2_PAGE_IDX && a_end >= BOARD_SERIAL_BANK2_PAGE_IDX) {
		return true;
	}

	uint32_t wrp2b = FLASH->WRP2BR;
	uint32_t b_start = (wrp2b & FLASH_WRP2BR_WRP2B_STRT_Msk) >> FLASH_WRP2BR_WRP2B_STRT_Pos;
	uint32_t b_end = (wrp2b & FLASH_WRP2BR_WRP2B_END_Msk) >> FLASH_WRP2BR_WRP2B_END_Pos;
	if (b_start <= BOARD_SERIAL_BANK2_PAGE_IDX && b_end >= BOARD_SERIAL_BANK2_PAGE_IDX) {
		return true;
	}
	return false;
#else
	return false;
#endif
}

#if defined(CONFIG_SOC_SERIES_STM32L4X)
static int wait_flash_not_busy(void)
{
	uint32_t start = k_uptime_get_32();
	while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
		if ((uint32_t)(k_uptime_get_32() - start) > 2000U) {
			return -ETIMEDOUT;
		}
	}
	return 0;
}

static int unlock_flash_and_ob(void)
{
	if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
		FLASH->KEYR = 0x45670123U;
		FLASH->KEYR = 0xCDEF89ABU;
		if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
			return -EIO;
		}
	}
	if ((FLASH->CR & FLASH_CR_OPTLOCK) != 0U) {
		FLASH->OPTKEYR = 0x08192A3BU;
		FLASH->OPTKEYR = 0x4C5D6E7FU;
		if ((FLASH->CR & FLASH_CR_OPTLOCK) != 0U) {
			FLASH->CR |= FLASH_CR_LOCK;
			return -EIO;
		}
	}
	return 0;
}

static void lock_flash_and_ob(void)
{
	FLASH->CR |= FLASH_CR_OPTLOCK;
	FLASH->CR |= FLASH_CR_LOCK;
}
#endif

static int program_wrp_page255(void)
{
#if defined(CONFIG_SOC_SERIES_STM32L4X)
	if (wait_flash_not_busy() != 0) {
		return -ETIMEDOUT;
	}
	int rc = unlock_flash_and_ob();
	if (rc != 0) {
		return rc;
	}

	/* Clear any sticky error flags before Option Byte programming */
	FLASH->SR = FLASH->SR;

	/* Configure WRP2AR (Bank 2 Area A) for ONLY page 255 (0x080FF800).
	 * Do NOT touch RDP, PCROP, or USER option bytes. */
	uint32_t wrp2a = FLASH->WRP2AR;
	wrp2a &= ~(FLASH_WRP2AR_WRP2A_STRT_Msk | FLASH_WRP2AR_WRP2A_END_Msk);
	wrp2a |= ((BOARD_SERIAL_BANK2_PAGE_IDX << FLASH_WRP2AR_WRP2A_STRT_Pos) &
		  FLASH_WRP2AR_WRP2A_STRT_Msk);
	wrp2a |= ((BOARD_SERIAL_BANK2_PAGE_IDX << FLASH_WRP2AR_WRP2A_END_Pos) &
		  FLASH_WRP2AR_WRP2A_END_Msk);
	FLASH->WRP2AR = wrp2a;

	FLASH->CR |= FLASH_CR_OPTSTRT;
	rc = wait_flash_not_busy();
	if (rc == 0 && (FLASH->SR & (FLASH_SR_PROGERR | FLASH_SR_WRPERR |
				     FLASH_SR_PGAERR | FLASH_SR_SIZERR |
				     FLASH_SR_PGSERR)) != 0U) {
		rc = -EIO;
	}

	lock_flash_and_ob();
	return rc;
#else
	return 0;
#endif
}

int board_serial_write_once(const char *serial, bool *wrp_err, bool *ob_pending)
{
	if (wrp_err) {
		*wrp_err = false;
	}
	if (ob_pending) {
		*ob_pending = false;
	}
	if (!board_serial_validate(serial)) {
		return -EINVAL;
	}

	/* Reject if already cached or valid record exists on flash */
	if (s_serial_valid) {
		return -EEXIST;
	}
	struct board_serial_record existing;
	memset(&existing, 0, sizeof(existing));
	if (read_record_from_flash(&existing) == 0 && record_is_valid(&existing)) {
		memcpy(s_cached_serial, existing.serial, BOARD_SERIAL_BUF_SIZE);
		s_serial_valid = true;
		return -EEXIST;
	}

	/* Reject if WRP is already active on Bank 2 page 255 */
	if (board_serial_is_wrp_enabled()) {
		if (wrp_err) {
			*wrp_err = true;
		}
		return -EACCES;
	}

#if DT_NODE_EXISTS(BOARD_SERIAL_PARTITION_NODE)
	const struct flash_area *fa = NULL;
	int rc = flash_area_open(PARTITION_ID(board_serial_partition), &fa);
	if (rc != 0) {
		return rc;
	}

	/* Erase dedicated page only if not already blank 0xFF */
	uint8_t blank_check[sizeof(struct board_serial_record)];
	rc = flash_area_read(fa, 0, blank_check, sizeof(blank_check));
	if (rc == 0) {
		bool all_ff = true;
		for (size_t i = 0; i < sizeof(blank_check); i++) {
			if (blank_check[i] != 0xFFU) {
				all_ff = false;
				break;
			}
		}
		if (!all_ff) {
			rc = flash_area_erase(fa, 0, fa->fa_size);
		}
	}
	if (rc != 0) {
		flash_area_close(fa);
		if (board_serial_is_wrp_enabled() && wrp_err) {
			*wrp_err = true;
		}
		return rc;
	}

	struct board_serial_record rec;
	memset(&rec, 0xFF, sizeof(rec));
	rec.magic = BOARD_SERIAL_MAGIC;
	rec.version = BOARD_SERIAL_RECORD_VERSION;
	rec.reserved = 0;
	memset(rec.serial, 0, sizeof(rec.serial));
	memcpy(rec.serial, serial, BOARD_SERIAL_LEN);
	rec.crc32 = record_crc32(&rec);

	rc = flash_area_write(fa, 0, &rec, sizeof(rec));
	if (rc != 0) {
		flash_area_close(fa);
		if (board_serial_is_wrp_enabled() && wrp_err) {
			*wrp_err = true;
		}
		return rc;
	}

	struct board_serial_record verify;
	memset(&verify, 0, sizeof(verify));
	rc = flash_area_read(fa, 0, &verify, sizeof(verify));
	flash_area_close(fa);
	if (rc != 0 || !record_is_valid(&verify) ||
	    strcmp(verify.serial, serial) != 0) {
		return -EIO;
	}

	memcpy(s_cached_serial, verify.serial, BOARD_SERIAL_BUF_SIZE);
	s_serial_valid = true;

	rc = program_wrp_page255();
	if (rc == 0 && ob_pending) {
		*ob_pending = true;
	}
	return rc;
#else
	return -ENODEV;
#endif
}

void board_serial_apply_wrp_reset(void)
{
#if defined(CONFIG_SOC_SERIES_STM32L4X)
	if (unlock_flash_and_ob() == 0) {
		/* Triggers Option Byte Reload system reset so WRP takes effect */
		FLASH->CR |= FLASH_CR_OBL_LAUNCH;
		(void)wait_flash_not_busy();
		lock_flash_and_ob();
	}
#endif
}
