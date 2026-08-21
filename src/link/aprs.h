/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdint.h>

/* APRS position report and status-packet fallback (plan §7 steps 23-24): builds a payload from
 * GPS fix/telemetry, frames it via ax25.c, hands the bitstream to afsk.c */

/* GPS-time-aligned automatic transmit scheduling (plan §7 step 26): called at most once per GGA
 * sentence; fires the same tx logic as the console's "aprs tx" command */
void aprs_gps_second_tick(uint32_t utc_sec_of_day);
