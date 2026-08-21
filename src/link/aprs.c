// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/hwinfo.h>

#include "aprs.h"
#include "../timing/gps.h"
#include "../drivers/adc.h"
#include "../drivers/si4063.h"
#include "../codeplug.h"
#include "ax25.h"
#include "afsk.h"
#include "../console_cmd.h"

LOG_MODULE_REGISTER(aprs);

/* Position report payload, from APRS spec ch.8: '!' <lat><sym><lon><sym> [course/speed]
 * [ext/comment]; altitude uses the standard "/A=aaaaaa" feet extension */
#define APRS_DTI '!'

/* Status report (no-fix fallback), APRS spec ch.8: '>' <status text, no timestamp> -- GPS UTC
 * time is exactly what's unavailable in this path */
#define APRS_STATUS_DTI '>'

/* Static, never stack-local (AGENTS.md); sized to AX25_MAX_INFO_LEN+1 for aprs_append()'s NUL,
 * which is never transmitted (frame build uses the tracked length, not strlen()) */
static char aprs_payload[AX25_MAX_INFO_LEN + 1];

/* Appends src to dst, truncating silently rather than overflowing -- picolibc here has no
 * strlcat, so every string-building helper in src/ is hand-rolled like this one */
static size_t aprs_append(char *dst, size_t dst_len, size_t dst_pos, const char *src)
{
	size_t src_len = strlen(src);
	size_t room = (dst_pos < dst_len) ? (dst_len - 1 - dst_pos) : 0;
	size_t n = (src_len < room) ? src_len : room;

	memcpy(dst + dst_pos, src, n);
	dst_pos += n;
	dst[dst_pos] = '\0';
	return dst_pos;
}

/* Appends a fixed-width zero-padded unsigned decimal (course/speed/altitude extensions); value
 * is clamped to what `width` digits can hold */
static size_t aprs_append_udec(char *dst, size_t dst_len, size_t dst_pos, uint32_t value, int width)
{
	char digits[7];
	uint32_t max = 1;

	for (int i = 0; i < width; i++) {
		max *= 10U;
	}
	if (value >= max) {
		value = max - 1;
	}

	for (int i = width - 1; i >= 0; i--) {
		digits[i] = (char)('0' + (value % 10U));
		value /= 10U;
	}
	digits[width] = '\0';

	return aprs_append(dst, dst_len, dst_pos, digits);
}

/* Appends an unsigned decimal with no padding (raw ADC millivolt readings
 * in the telemetry comment) -- variable width, no leading zeros */
static size_t aprs_append_uint(char *dst, size_t dst_len, size_t dst_pos, uint32_t value)
{
	char tmp[10];
	char digits[11];
	int n = 0;

	do {
		tmp[n++] = (char)('0' + (value % 10U));
		value /= 10U;
	} while (value != 0 && n < (int)sizeof(tmp));

	for (int i = 0; i < n; i++) {
		digits[i] = tmp[n - 1 - i];
	}
	digits[n] = '\0';

	return aprs_append(dst, dst_len, dst_pos, digits);
}

/* Appends a signed hundredths-scaled value as "d.dd" -- avoids float/%f printf support (this
 * picolibc build has no float I/O) */
static size_t aprs_append_c100(char *dst, size_t dst_len, size_t dst_pos, int32_t value_c100)
{
	bool neg = value_c100 < 0;
	uint32_t mag = neg ? (uint32_t)(-value_c100) : (uint32_t)value_c100;
	uint32_t whole = mag / 100U;
	uint32_t frac = mag % 100U;
	char frac_digits[3];

	if (neg) {
		dst_pos = aprs_append(dst, dst_len, dst_pos, "-");
	}
	dst_pos = aprs_append_uint(dst, dst_len, dst_pos, whole);
	dst_pos = aprs_append(dst, dst_len, dst_pos, ".");
	frac_digits[0] = (char)('0' + frac / 10U);
	frac_digits[1] = (char)('0' + frac % 10U);
	frac_digits[2] = '\0';
	return aprs_append(dst, dst_len, dst_pos, frac_digits);
}

/* Telemetry + configured-comment tail shared by both payload types: battery/current-sense as
 * raw ADC millivolts (no confirmed divider/resistor value), Si4063 temperature as degrees C */
static size_t aprs_append_telemetry(char *buf, size_t buf_len, size_t pos)
{
	const struct codeplug_settings *cfg = codeplug_get();
	int32_t batt_mv, curr_mv, temp_c100;
	bool have_batt, have_curr, have_temp;

	have_batt = (adc_known_mv(0, &batt_mv) == 0);
	have_curr = (adc_known_mv(1, &curr_mv) == 0);
	have_temp = (si4063_read_temperature_c100(&temp_c100) == 0);

	pos = aprs_append(buf, buf_len, pos, "Vbat=");
	if (have_batt) {
		pos = aprs_append_uint(buf, buf_len, pos, (uint32_t)batt_mv);
		pos = aprs_append(buf, buf_len, pos, "mV");
	} else {
		pos = aprs_append(buf, buf_len, pos, "?");
	}

	pos = aprs_append(buf, buf_len, pos, " Isns=");
	if (have_curr) {
		pos = aprs_append_uint(buf, buf_len, pos, (uint32_t)curr_mv);
		pos = aprs_append(buf, buf_len, pos, "mV");
	} else {
		pos = aprs_append(buf, buf_len, pos, "?");
	}

	pos = aprs_append(buf, buf_len, pos, " T=");
	if (have_temp) {
		pos = aprs_append_c100(buf, buf_len, pos, temp_c100);
		pos = aprs_append(buf, buf_len, pos, "C");
	} else {
		pos = aprs_append(buf, buf_len, pos, "?");
	}

	if (cfg->comment[0] != '\0') {
		pos = aprs_append(buf, buf_len, pos, " ");
		pos = aprs_append(buf, buf_len, pos, cfg->comment);
	}

	return pos;
}

// Builds the position report info field; caller (cmd_tx()) has already checked pos_valid
static size_t aprs_build_payload(char *buf, size_t buf_len)
{
	const struct codeplug_settings *cfg = codeplug_get();
	const struct gps_fix *fix = gps_get_fix();
	size_t pos = 0;
	char c1[2] = {0, 0};

	buf[0] = '\0';

	c1[0] = (char)APRS_DTI;
	pos = aprs_append(buf, buf_len, pos, c1);

	pos = aprs_append(buf, buf_len, pos, fix->lat);
	c1[0] = fix->lat_hemi;
	pos = aprs_append(buf, buf_len, pos, c1);
	c1[0] = cfg->symbol_table;
	pos = aprs_append(buf, buf_len, pos, c1);
	pos = aprs_append(buf, buf_len, pos, fix->lon);
	c1[0] = fix->lon_hemi;
	pos = aprs_append(buf, buf_len, pos, c1);
	c1[0] = cfg->symbol;
	pos = aprs_append(buf, buf_len, pos, c1);

	if (fix->course_speed_valid) {
		pos = aprs_append_udec(buf, buf_len, pos, fix->course_deg, 3);
		pos = aprs_append(buf, buf_len, pos, "/");
		pos = aprs_append_udec(buf, buf_len, pos, fix->speed_knots, 3);
	}

	if (fix->alt_valid) {
		/* meters -> feet (x3.2808 as 32808/10000); fix->alt_m stays well under overflow at
		 * realistic altitudes. Negative readings clamp to 0 -- /A= has no negative form. */
		int32_t alt_ft = (fix->alt_m * 32808) / 10000;

		if (alt_ft < 0) {
			alt_ft = 0;
		}
		pos = aprs_append(buf, buf_len, pos, "/A=");
		pos = aprs_append_udec(buf, buf_len, pos, (uint32_t)alt_ft, 6);
	}

	pos = aprs_append(buf, buf_len, pos, " ");
	pos = aprs_append_telemetry(buf, buf_len, pos);

	return pos;
}

/* Builds the status-report info field, used when no GPS fix is available (plan §7 step 24) --
 * see APRS_STATUS_DTI's comment for the wire format */
static size_t aprs_build_status_payload(char *buf, size_t buf_len)
{
	size_t pos = 0;
	char c1[2] = {(char)APRS_STATUS_DTI, 0};

	buf[0] = '\0';
	pos = aprs_append(buf, buf_len, pos, c1);
	pos = aprs_append_telemetry(buf, buf_len, pos);

	return pos;
}

// Shared by cmd_tx()/aprs_send_payload(): reached from both `aprs tx` and the scheduler (§2.9)
static void aprs_log_prefix(void)
{
	if (console_cmd_is_background()) {
		printk("#");
	}
}

/* Shared tail for both payload types: logs the payload, frames it via ax25.c, hands the
 * bitstream to afsk.c. len comes from aprs_build_payload()/aprs_build_status_payload(). */
static void aprs_send_payload(size_t len)
{
	const struct codeplug_settings *cfg = codeplug_get();
	struct ax25_frame frame;

	aprs_log_prefix();
	LOG_INF("aprs tx: payload (%u bytes): %s", (unsigned int)len, aprs_payload);

	if (!ax25_build_ui_frame_from_path(cfg->dest, cfg->dest_ssid, cfg->callsign,
					   cfg->callsign_ssid, cfg->path,
					   (const uint8_t *)aprs_payload, len, &frame)) {
		aprs_log_prefix();
		LOG_ERR("aprs tx: AX.25 frame build failed");
		return;
	}

	aprs_log_prefix();
	LOG_INF("aprs tx: AX.25 frame built, %u raw byte(s), %u physical bit(s) -- handing "
		"off to afsk",
		(unsigned int)frame.raw_len, (unsigned int)frame.bit_count);

	if (!afsk_transmit(frame.bits, frame.bit_count)) {
		aprs_log_prefix();
		LOG_WRN("aprs tx: afsk busy or si4063 config failed, not transmitting");
	}
}

static void cmd_tx(void)
{
	const struct gps_fix *fix = gps_get_fix();
	size_t len;

	if (fix->pos_valid) {
		len = aprs_build_payload(aprs_payload, sizeof(aprs_payload));
	} else {
		aprs_log_prefix();
		LOG_INF("aprs tx: no GPS fix -- sending a status packet instead of a "
			"position report (plan §7 step 24)");
		len = aprs_build_status_payload(aprs_payload, sizeof(aprs_payload));
	}

	aprs_send_payload(len);
}

/* Plan §7 step 26 scheduling. De-collision offset: when time_sync_offset_s is unset, derive a
 * pseudorandom offset from the STM32's device ID so freshly-flashed units interleave. */
static bool hw_hash_valid;
static uint8_t hw_hash_raw;

static uint8_t compute_hw_hash_raw(void)
{
	uint8_t id[12] = {0};
	uint8_t acc = 0;
	ssize_t n = hwinfo_get_device_id(id, sizeof(id));

	if (n <= 0) {
		// Lazily computed on the first background GPS-second-tick -- unconditionally
		// background
		printk("#");
		LOG_WRN("aprs: hwinfo_get_device_id failed (%d), time-sync offset "
			"defaults to 0",
			(int)n);
		return 0;
	}

	for (ssize_t i = 0; i < n; i++) {
		acc ^= id[i];
	}

	return acc;
}

/* Resolves time_sync_offset_s: literal if configured, else hash-derived (cached raw byte, reduced
 * mod the caller's interval every call so a runtime `cfg set interval` rescales immediately) */
static uint8_t effective_time_sync_offset(const struct codeplug_settings *cfg, uint16_t interval)
{
	if (cfg->time_sync_offset_s != UINT8_MAX) {
		return cfg->time_sync_offset_s;
	}

	if (!hw_hash_valid) {
		hw_hash_raw = compute_hw_hash_raw();
		hw_hash_valid = true;
		printk("#");
		LOG_INF("aprs: time_sync_offset_s unset -- derived raw hash 0x%02x from "
			"device ID",
			(unsigned int)hw_hash_raw);
	}

	return (uint8_t)(hw_hash_raw % interval);
}

/* Alignment: phase = (time_sync_second + effective_offset) mod tx_interval_s; fires when
 * (utc_sec_of_day mod tx_interval_s) == phase -- full elapsed time-of-day, not second-of-minute */
static uint32_t last_checked_utc_sec_of_day = UINT32_MAX; // sentinel: nothing checked yet

void aprs_gps_second_tick(uint32_t utc_sec_of_day)
{
	const struct codeplug_settings *cfg = codeplug_get();
	uint16_t interval;
	uint32_t offset;
	uint32_t phase;

	if (utc_sec_of_day == last_checked_utc_sec_of_day) {
		/* Same value already evaluated -- guards against firing twice
		 * if gps.c ever hands this the same value more than once */
		return;
	}
	last_checked_utc_sec_of_day = utc_sec_of_day;

	/* tx_interval_s is validated >=1 by codeplug, but guard the modulo anyway against a
	 * hypothetical corrupted-but-CRC-valid EEPROM record */
	interval = cfg->tx_interval_s;
	if (interval == 0U) {
		interval = 60U;
	}

	offset = effective_time_sync_offset(cfg, interval);
	phase = ((uint32_t)cfg->time_sync_second + offset) % interval;

	if ((utc_sec_of_day % interval) != phase) {
		return;
	}

	/* aprs_gps_second_tick() only ever runs from gps.c's nmea_work_handler() -- unconditionally
	 * a background/deferred producer, AGENTS.md's console protocol '#' prefix always applies */
	printk("#");
	LOG_INF("aprs: scheduled tx firing at utc_sec_of_day=%u (interval=%u phase=%u "
		"syncsec=%u offset=%u)",
		(unsigned int)utc_sec_of_day, (unsigned int)interval, (unsigned int)phase,
		(unsigned int)cfg->time_sync_second, (unsigned int)offset);

	cmd_tx();
}

static int aprs_cmd(const char *args)
{
	args = console_args_trim(args);

	if (args != NULL && strcmp(args, "tx") == 0) {
		cmd_tx();
	} else {
		LOG_WRN("usage: aprs tx");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(aprs, aprs_cmd, "tx");
