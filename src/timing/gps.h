/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

void gps_init(void);

/* Parsed GPS fix state (plan §7 step 23), read-only view of gps.c's internal instance (same
 * single-workqueue idiom as codeplug_get()); lat/lon pre-formatted into APRS's own fields */
struct gps_fix {
	bool pos_valid;          // GGA fix quality > 0
	char lat[8];             // "ddmm.mm" + NUL
	char lat_hemi;           // 'N' or 'S'
	char lon[9];             // "dddmm.mm" + NUL
	char lon_hemi;           // 'E' or 'W'
	bool alt_valid;          // GGA altitude field present
	int32_t alt_m;           // meters, truncated to a whole number
	bool course_speed_valid; // RMC status == 'A'
	uint16_t course_deg;     // 0-359, truncated to whole degrees
	uint16_t speed_knots;    // truncated to whole knots

	/* GGA's time field as UTC seconds-since-midnight (0-86399), full elapsed time-of-day so the
	 * scheduler aligns to any tx_interval_s. Known limitation: day rollover isn't tracked. */
	bool utc_valid;
	uint32_t utc_sec_of_day; // 0-86399
};

const struct gps_fix *gps_get_fix(void);
