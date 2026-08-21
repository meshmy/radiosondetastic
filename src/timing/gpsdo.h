/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* GPSDO: Si4063 GLOBAL_XO_TUNE Perturb & Observe loop (plan §2.3, §5 step 11). Consumes gps.c's
 * PPS captures and steers si4063.c's XO_TUNE; its own file as a clock-discipline concern. */

void gpsdo_init(void);

/* Called once per accepted PPS capture (gps.c's pps_work_handler(), workqueue context only --
 * may block on SPI). delta_us is already validated against gps.c's own sanity window. */
void gpsdo_on_pps_capture(int32_t delta_us);

/* TX/idle transition hook (plan §2.3): afsk.c calls this around afsk_hw_start()/afsk_hw_stop()
 * so GLOBAL_XO_TUNE writes -- which retune the Si4063 TCXO that TIM2/TIM3 run from -- never
 * land mid-tone. */
void gpsdo_set_tx_active(bool active);
