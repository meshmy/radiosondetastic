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

/* Telemetry (APRS spec ch.13): 'T#'SEQ,A1..A5,BBBBBBBB, plus self-addressed PARM/UNIT/EQNS/BITS
 * definition messages labeling/scaling the channels for receivers -- see plan §7 step 26a. */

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

// Appends a signed decimal, no scaling -- real-unit scaling is the receiver's EQNS job, not ours
static size_t aprs_append_int(char *dst, size_t dst_len, size_t dst_pos, int32_t value)
{
	uint32_t mag;

	if (value < 0) {
		dst_pos = aprs_append(dst, dst_len, dst_pos, "-");
		mag = (uint32_t)(-value);
	} else {
		mag = (uint32_t)value;
	}
	return aprs_append_uint(dst, dst_len, dst_pos, mag);
}

// Appends the telemetry BITS field as 8 ASCII '0'/'1' chars, MSB (bit 1) first
static size_t aprs_append_bits8(char *dst, size_t dst_len, size_t dst_pos, uint8_t bits)
{
	char field[9];

	for (int i = 0; i < 8; i++) {
		field[i] = (bits & (0x80U >> i)) ? '1' : '0';
	}
	field[8] = '\0';

	return aprs_append(dst, dst_len, dst_pos, field);
}

/* Appends a message-addressee field: callsign(-ssid) space-padded to 9 chars (spec ch.14) --
 * shared by every PARM/UNIT/EQNS/BITS definition message, which are all self-addressed */
static size_t aprs_append_addressee(char *dst, size_t dst_len, size_t dst_pos, const char *callsign,
				    uint8_t ssid)
{
	char field[10];
	size_t n = strlen(callsign);

	memcpy(field, callsign, n);
	if (ssid != 0) {
		field[n++] = '-';
		if (ssid >= 10) {
			field[n++] = (char)('0' + ssid / 10U);
		}
		field[n++] = (char)('0' + ssid % 10U);
	}
	while (n < 9) {
		field[n++] = ' ';
	}
	field[9] = '\0';

	return aprs_append(dst, dst_len, dst_pos, field);
}

// Appends the configured comment tail, if any; battery/current/temperature now go out as T#
// telemetry
static size_t aprs_append_comment(char *buf, size_t buf_len, size_t pos)
{
	const struct codeplug_settings *cfg = codeplug_get();

	if (cfg->comment[0] != '\0') {
		pos = aprs_append(buf, buf_len, pos, " ");
		pos = aprs_append(buf, buf_len, pos, cfg->comment);
	}

	return pos;
}

// Builds the position report info field; caller (aprs_send_beacon()) has already checked pos_valid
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
	pos = aprs_append_comment(buf, buf_len, pos);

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
	pos = aprs_append_comment(buf, buf_len, pos);

	return pos;
}

/* T# sequence number (spec ch.13): wraps 000-999, RAM-only -- resets to 0 on boot like most
 * trackers, no persistence needed */
static uint16_t telemetry_seq;

// Builds one T# telemetry report; see this file's top-of-block comment for the wire format
static size_t aprs_build_telemetry_report(char *buf, size_t buf_len)
{
	int32_t batt_mv, curr_mv, temp_c100;
	bool have_batt, have_curr, have_temp;
	uint8_t bits;
	size_t pos = 0;

	have_batt = (adc_known_mv(0, &batt_mv) == 0);
	have_curr = (adc_known_mv(1, &curr_mv) == 0);
	have_temp = (si4063_read_temperature_c100(&temp_c100) == 0);

	// A numeric channel can't encode "unknown" -- missing readings go out as 0, flagged via
	// bits
	bits = (uint8_t)((have_batt ? 0x80U : 0U) | (have_curr ? 0x40U : 0U) |
			 (have_temp ? 0x20U : 0U));

	buf[0] = '\0';
	pos = aprs_append(buf, buf_len, pos, "T#");
	pos = aprs_append_udec(buf, buf_len, pos, telemetry_seq, 3);
	pos = aprs_append(buf, buf_len, pos, ",");
	pos = aprs_append_uint(buf, buf_len, pos, have_batt ? (uint32_t)batt_mv : 0U);
	pos = aprs_append(buf, buf_len, pos, ",");
	pos = aprs_append_uint(buf, buf_len, pos, have_curr ? (uint32_t)curr_mv : 0U);
	pos = aprs_append(buf, buf_len, pos, ",");
	pos = aprs_append_int(buf, buf_len, pos, have_temp ? temp_c100 : 0);
	pos = aprs_append(buf, buf_len, pos, ",0,0,");
	pos = aprs_append_bits8(buf, buf_len, pos, bits);

	telemetry_seq = (uint16_t)((telemetry_seq + 1) % 1000U);

	return pos;
}

/* Builds one self-addressed definition message (PARM/UNIT/EQNS/BITS, spec ch.13); msg_body is
 * one of the four keyword-prefixed bodies below, e.g. "PARM.Vbat,Isns,Temp,,,b1,b2,b3,,,,," */
static size_t aprs_build_message_payload(char *buf, size_t buf_len, const char *msg_body)
{
	const struct codeplug_settings *cfg = codeplug_get();
	size_t pos = 0;

	buf[0] = '\0';
	pos = aprs_append(buf, buf_len, pos, ":");
	pos = aprs_append_addressee(buf, buf_len, pos, cfg->callsign, cfg->callsign_ssid);
	pos = aprs_append(buf, buf_len, pos, ":");
	pos = aprs_append(buf, buf_len, pos, msg_body);

	return pos;
}

// Shared by every tx path/aprs_send_payload(): reached from both `aprs tx` and the scheduler (§2.9)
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

// Sends the position/status beacon only -- no telemetry side effects; shared by the scheduler
// and every manual "aprs tx" console command variant
static void aprs_send_beacon(void)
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

// Definition-message bodies, indexed by (slot kind - APRS_SLOT_PARM); see aprs_send_slot()
static const char *const aprs_telemetry_defs[4] = {
	"PARM.Vbat,Isns,Temp,,,b1,b2,b3,,,,,",
	"UNIT.V,A,C,,,val,val,val,,,,,",
	"EQNS.0,0.001,0,0,0.001,0,0,0.01,0",
	"BITS.11100000,",
};

enum aprs_slot_kind {
	APRS_SLOT_LOCATION,
	APRS_SLOT_TREPORT,
	APRS_SLOT_PARM,
	APRS_SLOT_UNIT,
	APRS_SLOT_EQNS,
	APRS_SLOT_BITS,
};

// Builds and sends exactly one frame of the given kind -- the only place any of these are sent
static void aprs_send_slot(enum aprs_slot_kind kind)
{
	size_t len;

	if (kind == APRS_SLOT_LOCATION) {
		aprs_send_beacon();
		return;
	}
	if (kind == APRS_SLOT_TREPORT) {
		len = aprs_build_telemetry_report(aprs_payload, sizeof(aprs_payload));
	} else {
		len = aprs_build_message_payload(aprs_payload, sizeof(aprs_payload),
						 aprs_telemetry_defs[kind - APRS_SLOT_PARM]);
	}
	aprs_send_payload(len);
}

// "aprs tx all"-only burst queue (manual "station inquiry", APRS12c.pdf ch.3); drains one
// entry per aprs_gps_second_tick() since only one frame can be in flight at a time
#define APRS_MANUAL_QUEUE_MAX 6
static uint8_t manual_queue[APRS_MANUAL_QUEUE_MAX];
static uint8_t manual_queue_len;

static void manual_queue_push(enum aprs_slot_kind kind)
{
	if (manual_queue_len < APRS_MANUAL_QUEUE_MAX) {
		manual_queue[manual_queue_len++] = (uint8_t)kind;
	}
}

static void aprs_manual_queue_drain(void)
{
	uint8_t kind;

	if (manual_queue_len == 0 || afsk_is_busy()) {
		return;
	}

	kind = manual_queue[0];
	for (uint8_t i = 1; i < manual_queue_len; i++) {
		manual_queue[i - 1] = manual_queue[i];
	}
	manual_queue_len--;

	aprs_send_slot((enum aprs_slot_kind)kind);
}

// Rotates PARM->UNIT->EQNS->BITS->PARM..., advanced once per automatic definition-slot firing
static uint8_t telem_def_rotation;

/* Plan §7 step 26 scheduling. De-collision offset: when time_sync_auto_offset is set, derive a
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

// Resolves the stagger offset: 0 when time_sync_auto_offset is off, else hash-derived (cached,
// reduced mod the caller's interval every call so a runtime `cfg set interval` rescales live)
static uint8_t effective_time_sync_offset(const struct codeplug_settings *cfg, uint16_t interval)
{
	if (!cfg->time_sync_auto_offset) {
		return 0;
	}

	if (!hw_hash_valid) {
		hw_hash_raw = compute_hw_hash_raw();
		hw_hash_valid = true;
		printk("#");
		LOG_INF("aprs: auto stagger offset -- derived raw hash 0x%02x from device ID",
			(unsigned int)hw_hash_raw);
	}

	return (uint8_t)(hw_hash_raw % interval);
}

// Three phase-aligned cadences (beacon/T#/one rotating definition), no queue/bursting -- see
// README.md's "APRS Telemetry Schedule"; the definition slot's quarter-offset avoids a guaranteed
// collision with the beacon phase
static uint32_t last_checked_utc_sec_of_day = UINT32_MAX; // sentinel: nothing checked yet

void aprs_gps_second_tick(uint32_t utc_sec_of_day)
{
	const struct codeplug_settings *cfg = codeplug_get();
	uint16_t interval;
	uint16_t def_interval;
	uint32_t offset;
	uint32_t phase;
	uint32_t half;
	uint32_t quarter;

	if (utc_sec_of_day == last_checked_utc_sec_of_day) {
		/* Same value already evaluated -- guards against firing twice
		 * if gps.c ever hands this the same value more than once */
		return;
	}
	if (last_checked_utc_sec_of_day == UINT32_MAX) {
		// First tick since boot: queue a full definition rotation now, so a receiver
		// never sees a T# report before it has PARM/UNIT/EQNS/BITS to interpret it --
		// otherwise the periodic rotation below could be up to telem_metadata_interval_s
		// away from firing even once
		for (uint8_t kind = APRS_SLOT_PARM; kind <= APRS_SLOT_BITS; kind++) {
			manual_queue_push((enum aprs_slot_kind)kind);
		}
	}
	last_checked_utc_sec_of_day = utc_sec_of_day;

	// A manual "aprs tx all" burst (or the bootstrap above) keeps draining every tick,
	// independent of the checks below
	aprs_manual_queue_drain();

	/* tx_interval_s is validated >=1 by codeplug, but guard the modulo anyway against a
	 * hypothetical corrupted-but-CRC-valid EEPROM record */
	interval = cfg->tx_interval_s;
	if (interval == 0U) {
		interval = 60U;
	}
	half = interval / 2U;
	quarter = interval / 4U;

	offset = effective_time_sync_offset(cfg, interval);
	phase = ((uint32_t)cfg->time_sync_second + offset) % interval;

	/* aprs_gps_second_tick() only ever runs from gps.c's nmea_work_handler() -- unconditionally
	 * a background/deferred producer, AGENTS.md's console protocol '#' prefix always applies */
	if ((utc_sec_of_day % interval) == phase) {
		printk("#");
		LOG_INF("aprs: scheduled beacon firing at utc_sec_of_day=%u (interval=%u phase=%u)",
			(unsigned int)utc_sec_of_day, (unsigned int)interval, (unsigned int)phase);
		aprs_send_slot(APRS_SLOT_LOCATION);
	} else if ((utc_sec_of_day % interval) == (phase + half) % interval) {
		printk("#");
		LOG_INF("aprs: scheduled telemetry report firing at utc_sec_of_day=%u",
			(unsigned int)utc_sec_of_day);
		aprs_send_slot(APRS_SLOT_TREPORT);
	}

	def_interval = cfg->telem_metadata_interval_s;
	if (def_interval == 0U) {
		def_interval = 900U;
	}
	if ((utc_sec_of_day % def_interval) == (phase + quarter) % def_interval) {
		printk("#");
		LOG_INF("aprs: scheduled telemetry definition (rotation=%u) firing at "
			"utc_sec_of_day=%u",
			(unsigned int)telem_def_rotation, (unsigned int)utc_sec_of_day);
		aprs_send_slot((enum aprs_slot_kind)(APRS_SLOT_PARM + telem_def_rotation));
		telem_def_rotation = (uint8_t)((telem_def_rotation + 1) % 4U);
	}
}

// Manual variants are always immediate and never touch the automatic schedule's state above
static int aprs_cmd(const char *args)
{
	args = console_args_trim(args);

	if (args != NULL && strcmp(args, "tx") == 0) {
		aprs_send_beacon();
	} else if (args != NULL && strcmp(args, "tx telem") == 0) {
		aprs_send_slot(APRS_SLOT_TREPORT);
	} else if (args != NULL && strcmp(args, "tx all") == 0) {
		// Slot kinds are contiguous 0..APRS_SLOT_BITS, in exactly this send order
		for (uint8_t kind = 0; kind <= APRS_SLOT_BITS; kind++) {
			manual_queue_push((enum aprs_slot_kind)kind);
		}
	} else {
		LOG_WRN("usage: aprs tx | aprs tx telem | aprs tx all");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(aprs, aprs_cmd, "tx | tx telem | tx all");
