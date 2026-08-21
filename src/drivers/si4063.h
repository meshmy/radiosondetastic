/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

void si4063_init(void);

/* True once si4063_init() has confirmed GLOBAL_CLK_CFG + GPIO_PIN_CFG (DIV_CLK on PD0) --
 * i.e. it's safe to call clock_handover_to_tcxo() */
bool si4063_tcxo_ready(void);

/* Sets GLOBAL_XO_TUNE (the crystal/TCXO trim register the GPSDO P&O loop steers, gpsdo.c).
 * Blocking; do not call from ISR context. Returns 0 on success, a negative errno otherwise. */
int si4063_set_xo_tune(uint8_t value);

/* Reads the Si4063's internal temperature ADC into *out_c100 (hundredths of a degree C), used
 * to index the GPSDO LUT (gpsdo.c). Blocking; *out_c100 valid only on a 0 return. */
int si4063_read_temperature_c100(int32_t *out_c100);

/* Applies direct-mode async FSK TX config (plan §7 step 20): mod type, frequency, deviation,
 * power; reconfigures PA4 to GPIO output (inactive). Blocking; do not call from ISR context. */
int si4063_configure_tx(uint32_t freq_hz, uint8_t power);

/* Reads back the properties si4063_configure_tx() writes, via GET_PROPERTY, into out[0..9] --
 * console-only verification aid (plan §7 step 20, no SDR available this session) */
int si4063_read_tx_config(uint8_t *out);

/* Keys the PA into TX (CHANGE_STATE) -- call after si4063_configure_tx() and after GPIO3/PA4
 * is already toggling (afsk.c). Blocking; do not call from ISR context. */
int si4063_enter_tx_state(void);

/* Returns the chip to READY (PA off), idempotent. Blocking; afsk.c defers this to the
 * workqueue when ending TX from its TIM3 ISR. */
int si4063_enter_ready_state(void);
