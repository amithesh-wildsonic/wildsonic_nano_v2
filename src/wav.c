/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>
#include <stdbool.h>
#include "wav.h"

_Static_assert((WAV_HEADER_BYTES % 512U) == 0U, "WAV header must be 512-byte sector aligned");
_Static_assert(WAV_HEADER_BYTES >= 512U, "WAV header too small");

#define WAV_META_ENV_BYTES   12U /* "env " (4) + size=4 (4) + temp (2) + humid (2) */
#define WAV_META_BATT_BYTES  28U /* "batt" (4) + size=20 (4) + 5x int32 (20) */
#define WAV_META_LOC_BYTES   16U /* "loc " (4) + size=8 (4) + lat/lon (8) */
#define WAV_META_TOTAL_BYTES (WAV_META_ENV_BYTES + WAV_META_BATT_BYTES + WAV_META_LOC_BYTES)

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
}

static void put64(uint8_t *p, uint64_t v)
{
	p[0] = (uint8_t)(v & 0xff);
	p[1] = (uint8_t)((v >> 8) & 0xff);
	p[2] = (uint8_t)((v >> 16) & 0xff);
	p[3] = (uint8_t)((v >> 24) & 0xff);
	p[4] = (uint8_t)((v >> 32) & 0xff);
	p[5] = (uint8_t)((v >> 40) & 0xff);
	p[6] = (uint8_t)((v >> 48) & 0xff);
	p[7] = (uint8_t)((v >> 56) & 0xff);
}

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t get64(const uint8_t *p)
{
	return (uint64_t)p[0] | ((uint64_t)p[1] << 8) |
	       ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24) |
	       ((uint64_t)p[4] << 32) | ((uint64_t)p[5] << 40) |
	       ((uint64_t)p[6] << 48) | ((uint64_t)p[7] << 56);
}

static uint16_t get16(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

void wav_metadata_init_defaults(struct wav_metadata *meta)
{
	if (!meta) {
		return;
	}
	memset(meta, 0, sizeof(*meta));
	meta->time_to_empty = INT32_MIN;
	meta->latitude_e7 = INT32_MIN;
	meta->longitude_e7 = INT32_MIN;
}

static void wav_write_metadata_at(uint8_t *p, const struct wav_metadata *meta)
{
	struct wav_metadata def;
	if (!meta) {
		wav_metadata_init_defaults(&def);
		meta = &def;
	}

	/* "env " subchunk (12 B) */
	memcpy(p + 0, "env ", 4);
	put32(p + 4, 4U);
	put16(p + 8, meta->temperature);
	put16(p + 10, meta->humidity);

	/* "batt" subchunk (28 B) */
	memcpy(p + 12, "batt", 4);
	put32(p + 16, 20U);
	put32(p + 20, (uint32_t)meta->voltage);
	put32(p + 24, (uint32_t)meta->current);
	put32(p + 28, (uint32_t)meta->remaining_capacity);
	put32(p + 32, (uint32_t)meta->average_current);
	put32(p + 36, (uint32_t)meta->time_to_empty);

	/* "loc " subchunk (16 B) */
	memcpy(p + 40, "loc ", 4);
	put32(p + 44, 8U);
	put32(p + 48, (uint32_t)meta->latitude_e7);
	put32(p + 52, (uint32_t)meta->longitude_e7);
}

void wav_set_metadata(uint8_t hdr[WAV_HEADER_BYTES], const struct wav_metadata *meta)
{
	if (!hdr || !meta) {
		return;
	}
	size_t meta_off = (memcmp(hdr + 0, "RF64", 4) == 0) ? 72U : 36U;
	if (memcmp(hdr + meta_off, "env ", 4) == 0 &&
	    memcmp(hdr + meta_off + WAV_META_ENV_BYTES, "batt", 4) == 0 &&
	    memcmp(hdr + meta_off + WAV_META_ENV_BYTES + WAV_META_BATT_BYTES, "loc ", 4) == 0) {
		wav_write_metadata_at(hdr + meta_off, meta);
	}
}

int wav_get_metadata(const uint8_t hdr[WAV_HEADER_BYTES], struct wav_metadata *meta)
{
	if (!hdr || !meta) {
		return -1;
	}
	size_t meta_off = (memcmp(hdr + 0, "RF64", 4) == 0) ? 72U : 36U;
	if (memcmp(hdr + meta_off, "env ", 4) != 0 || get32(hdr + meta_off + 4U) != 4U ||
	    memcmp(hdr + meta_off + 12U, "batt", 4) != 0 || get32(hdr + meta_off + 16U) != 20U ||
	    memcmp(hdr + meta_off + 40U, "loc ", 4) != 0 || get32(hdr + meta_off + 44U) != 8U) {
		wav_metadata_init_defaults(meta);
		return -1;
	}
	meta->temperature = get16(hdr + meta_off + 8U);
	meta->humidity = get16(hdr + meta_off + 10U);
	meta->voltage = (int32_t)get32(hdr + meta_off + 20U);
	meta->current = (int32_t)get32(hdr + meta_off + 24U);
	meta->remaining_capacity = (int32_t)get32(hdr + meta_off + 28U);
	meta->average_current = (int32_t)get32(hdr + meta_off + 32U);
	meta->time_to_empty = (int32_t)get32(hdr + meta_off + 36U);
	meta->latitude_e7 = (int32_t)get32(hdr + meta_off + 48U);
	meta->longitude_e7 = (int32_t)get32(hdr + meta_off + 52U);
	return 0;
}

void wav_fill_header(uint8_t hdr[WAV_HEADER_BYTES], uint32_t sample_rate,
		     uint16_t channels, uint16_t bits_per_sample, uint32_t data_bytes)
{
	const uint16_t block_align = channels * (bits_per_sample / 8);
	/* 12 (RIFF) + 24 (fmt) + 56 (env+batt+loc) + 8 (JUNK hdr) + junk + 8 (data hdr) = WAV_HEADER_BYTES */
	const uint32_t junk_off = 12U + 24U + WAV_META_TOTAL_BYTES;
	const uint32_t junk_bytes = WAV_HEADER_BYTES - junk_off - 8U - 8U;

	memset(hdr, 0, WAV_HEADER_BYTES);

	memcpy(hdr + 0, "RIFF", 4);
	put32(hdr + 4, (WAV_HEADER_BYTES - 8) + data_bytes);
	memcpy(hdr + 8, "WAVE", 4);

	memcpy(hdr + 12, "fmt ", 4);
	put32(hdr + 16, 16);
	put16(hdr + 20, 1);			/* PCM */
	put16(hdr + 22, channels);
	put32(hdr + 24, sample_rate);
	put32(hdr + 28, sample_rate * block_align);
	put16(hdr + 32, block_align);
	put16(hdr + 34, bits_per_sample);

	wav_write_metadata_at(hdr + 36, NULL);

	memcpy(hdr + junk_off, "JUNK", 4);
	put32(hdr + junk_off + 4U, junk_bytes);
	/* junk payload is already zero */

	memcpy(hdr + WAV_HEADER_BYTES - 8U, "data", 4);
	put32(hdr + WAV_HEADER_BYTES - 4U, data_bytes);
}

void wav_fill_header_rf64(uint8_t hdr[WAV_HEADER_BYTES], uint32_t sample_rate,
			  uint16_t channels, uint16_t bits_per_sample, uint64_t data_bytes)
{
	const uint16_t block_align = channels * (bits_per_sample / 8U);
	const uint64_t riff_size = (uint64_t)(WAV_HEADER_BYTES - 8U) + data_bytes;
	const uint64_t sample_count = block_align ? (data_bytes / (uint64_t)block_align) : 0ULL;
	/* 12 (RF64) + 36 (ds64) + 24 (fmt) + 56 (env+batt+loc) + 8 (JUNK) + junk_bytes + 8 (data) = WAV_HEADER_BYTES */
	const uint32_t junk_off = 12U + 36U + 24U + WAV_META_TOTAL_BYTES;
	const uint32_t junk_bytes = WAV_HEADER_BYTES - junk_off - 8U - 8U;

	memset(hdr, 0, WAV_HEADER_BYTES);

	/* 0..11: RF64 0xFFFFFFFF WAVE */
	memcpy(hdr + 0, "RF64", 4);
	put32(hdr + 4, 0xFFFFFFFFU);
	memcpy(hdr + 8, "WAVE", 4);

	/* 12..47: ds64 chunk (36 bytes total = 8 byte header + 28 byte payload) */
	memcpy(hdr + 12, "ds64", 4);
	put32(hdr + 16, 28U);
	put64(hdr + 20, riff_size);
	put64(hdr + 28, data_bytes);
	put64(hdr + 36, sample_count);
	put32(hdr + 44, 0U); /* tableLength = 0 */

	/* 48..71: fmt chunk (24 bytes total) */
	memcpy(hdr + 48, "fmt ", 4);
	put32(hdr + 52, 16U);
	put16(hdr + 56, 1U); /* PCM */
	put16(hdr + 58, channels);
	put32(hdr + 60, sample_rate);
	put32(hdr + 64, sample_rate * block_align);
	put16(hdr + 68, block_align);
	put16(hdr + 70, bits_per_sample);

	wav_write_metadata_at(hdr + 72, NULL);

	/* 128..: JUNK chunk */
	memcpy(hdr + junk_off, "JUNK", 4);
	put32(hdr + junk_off + 4U, junk_bytes);

	/* Data chunk at (WAV_HEADER_BYTES - 8) */
	memcpy(hdr + (WAV_HEADER_BYTES - 8U), "data", 4);
	put32(hdr + (WAV_HEADER_BYTES - 4U), 0xFFFFFFFFU);
}

static int verify_tail_chunks(const uint8_t *hdr, size_t start_off)
{
	/* Accepts either canonical [env ][batt][loc ][JUNK] or legacy [JUNK]-only alignment */
	const size_t data_off = WAV_HEADER_BYTES - 8U;
	size_t off = start_off;

	if (off + WAV_META_TOTAL_BYTES + 8U <= data_off &&
	    memcmp(hdr + off, "env ", 4) == 0) {
		if (get32(hdr + off + 4U) != 4U) {
			return -12;
		}
		off += WAV_META_ENV_BYTES;
		if (memcmp(hdr + off, "batt", 4) != 0 || get32(hdr + off + 4U) != 20U) {
			return -12;
		}
		off += WAV_META_BATT_BYTES;
		if (memcmp(hdr + off, "loc ", 4) != 0 || get32(hdr + off + 4U) != 8U) {
			return -12;
		}
		off += WAV_META_LOC_BYTES;
	}

	if (memcmp(hdr + off, "JUNK", 4) != 0) {
		return -12;
	}
	uint32_t exp_junk = (uint32_t)(data_off - off - 8U);
	if (get32(hdr + off + 4U) != exp_junk) {
		return -13;
	}
	return 0;
}

int wav_verify_header(const uint8_t hdr[WAV_HEADER_BYTES], uint32_t expected_rate,
		      uint16_t expected_channels, uint16_t expected_bits, uint64_t expected_data_bytes)
{
	if (expected_rate == 0U || (expected_channels != 1U && expected_channels != 2U) ||
	    (expected_bits != 16U && expected_bits != 32U)) {
		return -16;
	}
	const uint16_t block_align = expected_channels * (expected_bits / 8U);
	if ((expected_data_bytes % block_align) != 0U) {
		return -17;
	}

	bool is_rf64 = (memcmp(hdr + 0, "RF64", 4) == 0);
	bool is_riff = (memcmp(hdr + 0, "RIFF", 4) == 0);

	if (!is_rf64 && !is_riff) {
		return -1;
	}

	if (memcmp(hdr + 8, "WAVE", 4) != 0) {
		return -3;
	}

	if (is_rf64) {
		if (get32(hdr + 4) != 0xFFFFFFFFU) {
			return -2;
		}
		if (memcmp(hdr + 12, "ds64", 4) != 0) {
			return -19;
		}
		if (get32(hdr + 16) < 28U) {
			return -20;
		}
		uint64_t exp_riff = (uint64_t)(WAV_HEADER_BYTES - 8U) + expected_data_bytes;
		if (get64(hdr + 20) != exp_riff) {
			return -21;
		}
		if (get64(hdr + 28) != expected_data_bytes) {
			return -22;
		}
		uint64_t exp_samples = block_align ? (expected_data_bytes / (uint64_t)block_align) : 0ULL;
		if (get64(hdr + 36) != exp_samples) {
			return -23;
		}
		/* fmt chunk is at offset 48 */
		if (memcmp(hdr + 48, "fmt ", 4) != 0) {
			return -4;
		}
		if (get32(hdr + 52) != 16U) {
			return -5;
		}
		if (get16(hdr + 56) != 1U) { /* PCM */
			return -6;
		}
		if (get16(hdr + 58) != expected_channels) {
			return -7;
		}
		if (get32(hdr + 60) != expected_rate) {
			return -8;
		}
		if (get32(hdr + 64) != expected_rate * block_align) {
			return -9;
		}
		if (get16(hdr + 68) != block_align) {
			return -10;
		}
		if (get16(hdr + 70) != expected_bits) {
			return -11;
		}
		int tail_rc = verify_tail_chunks(hdr, 72U);
		if (tail_rc != 0) {
			return tail_rc;
		}
		/* data chunk at (WAV_HEADER_BYTES - 8) */
		if (memcmp(hdr + (WAV_HEADER_BYTES - 8U), "data", 4) != 0) {
			return -14;
		}
		if (get32(hdr + (WAV_HEADER_BYTES - 4U)) != 0xFFFFFFFFU) {
			return -15;
		}
		return 0;
	}

	/* Standard RIFF WAV */
	if (expected_data_bytes > (uint64_t)(UINT32_MAX - (WAV_HEADER_BYTES - 8U))) {
		return -18;
	}

	uint32_t riff_size = get32(hdr + 4);
	if (riff_size != (WAV_HEADER_BYTES - 8) + (uint32_t)expected_data_bytes) {
		return -2;
	}
	if (memcmp(hdr + 12, "fmt ", 4) != 0) {
		return -4;
	}
	if (get32(hdr + 16) != 16) {
		return -5;
	}
	if (get16(hdr + 20) != 1) { /* PCM */
		return -6;
	}
	if (get16(hdr + 22) != expected_channels) {
		return -7;
	}
	if (get32(hdr + 24) != expected_rate) {
		return -8;
	}
	if (get32(hdr + 28) != expected_rate * block_align) {
		return -9;
	}
	if (get16(hdr + 32) != block_align) {
		return -10;
	}
	if (get16(hdr + 34) != expected_bits) {
		return -11;
	}
	int tail_rc = verify_tail_chunks(hdr, 36U);
	if (tail_rc != 0) {
		return tail_rc;
	}
	if (memcmp(hdr + (WAV_HEADER_BYTES - 8U), "data", 4) != 0) {
		return -14;
	}
	if (get32(hdr + (WAV_HEADER_BYTES - 4U)) != (uint32_t)expected_data_bytes) {
		return -15;
	}

	return 0;
}

