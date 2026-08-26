/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* AFSK tone engine: TIM2 tone timer + TIM3 1200-baud symbol clock. Test mode plays a hard-coded
 * alternating tone; AX.25 mode plays back a real bitstream (ax25.c). */

void afsk_init(void);

// True while a previous afsk_transmit() is still playing back -- a second call would fail
bool afsk_is_busy(void);

/* Starts hardware TX and plays back bits[0..bit_count) at 1200 baud (post-NRZI levels from
 * ax25_build_ui_frame()); bits must stay valid for the transmission -- only the pointer is kept */
bool afsk_transmit(const uint8_t *bits, size_t bit_count);
