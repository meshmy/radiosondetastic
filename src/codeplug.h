/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Fixed-slot codeplug store: NVS was ruled out -- only 160 bytes of the M24LR04E-R is writable.
 * Two replicated slots instead; a slot failing CRC/magic/version is skipped */

/* Keys from plan step 18 plus (firmware-written only) calibration fields from step 19 -- one
 * struct, one store, shared get/set/save API */
struct codeplug_settings {
	char callsign[7];      // up to 6 chars + NUL, AX.25 charset
	uint8_t callsign_ssid; // 0-15
	char dest[7];          // AX.25 destination callsign, default "APRS"
	uint8_t dest_ssid;     // 0-15
	char path[16];         // digipeater path, e.g. "WIDE1-1,WIDE2-1"
	char symbol_table;     // APRS symbol table char, e.g. '/'
	char symbol;           // APRS symbol char, e.g. 'O' (balloon)
	uint32_t tx_freq_hz;
	uint8_t tx_power; // Si4063 PA_PWR_LVL, 0-127 (AN633), plan §7 step 20
	char comment[16];
	uint16_t tx_interval_s;
	uint8_t time_sync_second; // 0-59

	/* 0-59 when configured ("cfg set syncoff"); UINT8_MAX means unset (aprs.c derives an offset
	 * from the device ID) -- 0 can't be the sentinel, it's a valid "no stagger" value */
	uint8_t time_sync_offset_s;

	/* GPSDO calibration (step 19): xo_tune_temp_c100==INT16_MIN means "never converged". Not
	 * reachable from "cfg set"; only gpsdo.c writes these, via codeplug_update_xo_tune().
	 * xo_tune_model_{a,b,c}_q8 are the quadratic temperature model's coefficients (plan §5 step
	 * 12), Q8.8 fixed point -- replaces step 11's per-bucket LUT, which was never persisted. */
	int8_t xo_tune_po_offset;
	int16_t xo_tune_temp_c100;
	int16_t xo_tune_model_a_q8;
	int16_t xo_tune_model_b_q8;
	int16_t xo_tune_model_c_q8;
};

/* Loads from EEPROM (highest-sequence valid slot), or falls back to compiled defaults. Must
 * run after i2c_eeprom_init() and before gpsdo_init(). */
void codeplug_init(void);

// Read-only view of the current in-RAM settings, for future Phase E frame-building code
const struct codeplug_settings *codeplug_get(void);

/* gpsdo.c's write-back hook (plan §2.7/step 19): call at most once per LOCKED recheck. Enforces
 * its own hysteresis and rate limit; returns true if this call wrote the EEPROM. */
bool codeplug_update_xo_tune(int8_t po_offset, int16_t temp_c100, int16_t model_a_q8,
			     int16_t model_b_q8, int16_t model_c_q8);

/* Force out a calibration update codeplug_update_xo_tune() staged but rate-limited -- called
 * from the power-off path so a dirty value isn't lost; no-op if nothing pending */
void codeplug_flush_xo_tune(void);

/* True and filled from persisted calibration if one exists; gpsdo_init()
 * seeds its starting offset and model from this instead of the compiled defaults */
bool codeplug_get_xo_tune(int8_t *po_offset, int16_t *temp_c100, int16_t *model_a_q8,
			  int16_t *model_b_q8, int16_t *model_c_q8);
