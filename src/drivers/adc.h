/* SPDX-License-Identifier: MIT */

#pragma once

#include <stddef.h>
#include <stdint.h>

void adc_init(void);

/* Number of leading io-channels entries that are known signals (battery voltage, current
 * sense); everything past this is a probe channel (dfm17.dts's zephyr,user node) */
#define ADC_KNOWN_CHANNELS 2

/* Reads probe channel `idx` (0-based, past the known channels). Returns 0 and
 * fills *out_mv on success, a negative errno otherwise. */
int adc_probe_mv(size_t idx, int32_t *out_mv);

// Human-readable pin name for probe channel `idx`, or NULL if out of range
const char *adc_probe_name(size_t idx);

size_t adc_probe_count(void);

/* Reads one of the two known channels on demand (idx 0 = battery voltage PA0, idx 1 = current
 * sense PB1 -- raw millivolts, no sense-resistor/gain conversion, see adc.c). Blocking. */
int adc_known_mv(size_t idx, int32_t *out_mv);
