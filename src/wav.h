/* SPDX-License-Identifier: Apache-2.0 */
#ifndef WAV_H_
#define WAV_H_

#include <stdint.h>

/*
 * The WAV header is padded to cluster alignment (32768 bytes) so the audio data starts
 * on a cluster boundary (multiple of 32 KB). FatFS can then write whole 32 KB clusters
 * straight from our buffers without splitting across cluster boundaries.
 * Extra space is a standard 'JUNK' chunk that every WAV reader skips.
 */
#define WAV_HEADER_BYTES 32768

/*
 * WildSonic telemetry metadata embedded in WAV headers ("env ", "batt", "loc ")
 * matching canonical WildSonic_Firmware (WAVFile.hpp).
 */
struct wav_metadata {
	uint16_t temperature;         /* Temperature in Celsius */
	uint16_t humidity;            /* Relative humidity in % */
	int32_t  voltage;             /* Battery voltage in mV */
	int32_t  current;             /* Battery current in mA */
	int32_t  remaining_capacity;  /* Battery remaining capacity in mAh */
	int32_t  average_current;     /* Battery average current in mA */
	int32_t  time_to_empty;       /* Time to empty in seconds (INT32_MIN = unset) */
	int32_t  latitude_e7;         /* Latitude in degrees * 1e7 (INT32_MIN = unset) */
	int32_t  longitude_e7;        /* Longitude in degrees * 1e7 (INT32_MIN = unset) */
};

void wav_metadata_init_defaults(struct wav_metadata *meta);
void wav_set_metadata(uint8_t hdr[WAV_HEADER_BYTES], const struct wav_metadata *meta);
int wav_get_metadata(const uint8_t hdr[WAV_HEADER_BYTES], struct wav_metadata *meta);

/* Build standard RIFF WAV header (for files <= 4 GiB). data_bytes may be 0 while still recording. */
void wav_fill_header(uint8_t hdr[WAV_HEADER_BYTES], uint32_t sample_rate,
		     uint16_t channels, uint16_t bits_per_sample, uint32_t data_bytes);

/* Build EBU TECH 3306 RF64 WAV header (for files > 4 GiB or forced RF64). */
void wav_fill_header_rf64(uint8_t hdr[WAV_HEADER_BYTES], uint32_t sample_rate,
			  uint16_t channels, uint16_t bits_per_sample, uint64_t data_bytes);

/* Validate header fields against expected format and size (supports RIFF and RF64). Returns 0 on success, negative on error. */
int wav_verify_header(const uint8_t hdr[WAV_HEADER_BYTES], uint32_t expected_rate,
		      uint16_t expected_channels, uint16_t expected_bits, uint64_t expected_data_bytes);

#endif
