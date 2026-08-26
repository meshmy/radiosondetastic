// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/printk.h>

#include "codeplug.h"
#include "drivers/i2c_eeprom.h"
#include "drivers/leds.h"
#include "console_cmd.h"

LOG_MODULE_REGISTER(codeplug);

/* Wire format (codeplug.h): magic+version+seq+payload+crc16. Two slots ping-ponged: save()
 * writes the inactive slot with seq+1, so a power-loss can't corrupt the active one. */
#define CODEPLUG_MAGIC   0xC9
// Bumped 5->6 for time_sync_second/time_sync_auto_offset; a version mismatch is just "slot
// invalid", no migration path
#define CODEPLUG_VERSION 6

#define CODEPLUG_PAYLOAD_LEN 71
#define CODEPLUG_HEADER_LEN  4 // magic + version + seq
#define CODEPLUG_CRC_LEN     2
#define CODEPLUG_SLOT_LEN    (CODEPLUG_HEADER_LEN + CODEPLUG_PAYLOAD_LEN + CODEPLUG_CRC_LEN)
#define CODEPLUG_NUM_SLOTS   2

/* Region/offset come from dfm17.dts (codeplug_partition), not a literal -- see i2c_eeprom.c's
 * matching BUILD_ASSERTs */
#define CODEPLUG_BASE_OFFSET   DT_REG_ADDR(DT_NODELABEL(codeplug_partition))
#define CODEPLUG_PARTITION_LEN DT_REG_SIZE(DT_NODELABEL(codeplug_partition))

BUILD_ASSERT(CODEPLUG_NUM_SLOTS *CODEPLUG_SLOT_LEN <= CODEPLUG_PARTITION_LEN,
	     "codeplug slots must stay inside codeplug_partition (dfm17.dts)");

/* Repeats the read-only check here too so codeplug.c is self-checking, without relying on a
 * reader to cross-check i2c_eeprom.c's asserts */
BUILD_ASSERT(DT_PROP(DT_NODELABEL(factory_partition), read_only),
	     "factory_partition must be marked read-only in dfm17.dts");

// "Never converged" sentinel for xo_tune_temp_c100 -- see codeplug.h
#define CODEPLUG_XO_TUNE_UNSET INT16_MIN

/* Hysteresis > gpsdo.c's single-count step size, so ordinary P&O dithering never churns the
 * EEPROM; rate limit on the order of tens of minutes */
#define CODEPLUG_XO_TUNE_HYSTERESIS      2
#define CODEPLUG_XO_TUNE_MIN_INTERVAL_MS (30 * 60 * 1000)

/* tx_freq_hz defaults to a private UHF test frequency, not the real 2m APRS calling frequency --
 * same rationale as AGENTS.md's NOCALL convention. tx_power=32 is a bench value, not computed. */
static const struct codeplug_settings codeplug_defaults = {
	.callsign = "NOCALL",
	.callsign_ssid = 11, // conventional APRS balloon/high-altitude SSID
	.dest = "APRS",
	.dest_ssid = 0,
	.path = "WIDE1-1,WIDE2-1",
	.symbol_table = '/',
	.symbol = 'O', // APRS primary table balloon symbol
	.tx_freq_hz = 438400000,
	.tx_power = 32,
	.comment = "",
	.tx_interval_s = 60,
	.time_sync_second = 0,
	.telem_metadata_interval_s = 900, // 15 min, within APRS12c.pdf ch.3's 10-30 min guidance
	.time_sync_auto_offset = true,
	.xo_tune_po_offset = 0,
	.xo_tune_temp_c100 = CODEPLUG_XO_TUNE_UNSET,
	.xo_tune_model_a_q8 = 0,
	.xo_tune_model_b_q8 = 0,
	.xo_tune_model_c_q8 = 0,
};

static struct codeplug_settings settings;

/* Which physical slot the active record came from (or was last written to),
 * and its sequence number -- save() targets the other slot with seq+1 */
static uint8_t active_slot;
static uint16_t active_seq;
static bool have_valid_record;

/* Health counters, surfaced by "cfg list" -- a store that silently loses data without saying
 * so is worse than one that logs it */
static uint32_t crc_fail_count;

// Rate-limited calibration write-back state (codeplug_update_xo_tune())
static bool xo_tune_dirty;
static int8_t xo_tune_pending_po_offset;
static int16_t xo_tune_pending_temp_c100;
static int16_t xo_tune_pending_model_a_q8;
static int16_t xo_tune_pending_model_b_q8;
static int16_t xo_tune_pending_model_c_q8;
static int64_t xo_tune_last_write_uptime_ms = -((int64_t)CODEPLUG_XO_TUNE_MIN_INTERVAL_MS);

static void codeplug_pack_payload(const struct codeplug_settings *s, uint8_t *out)
{
	size_t i = 0;

	memcpy(&out[i], s->callsign, sizeof(s->callsign));
	i += sizeof(s->callsign);
	out[i++] = s->callsign_ssid;
	memcpy(&out[i], s->dest, sizeof(s->dest));
	i += sizeof(s->dest);
	out[i++] = s->dest_ssid;
	memcpy(&out[i], s->path, sizeof(s->path));
	i += sizeof(s->path);
	out[i++] = (uint8_t)s->symbol_table;
	out[i++] = (uint8_t)s->symbol;
	sys_put_le32(s->tx_freq_hz, &out[i]);
	i += 4;
	out[i++] = s->tx_power;
	memcpy(&out[i], s->comment, sizeof(s->comment));
	i += sizeof(s->comment);
	sys_put_le16(s->tx_interval_s, &out[i]);
	i += 2;
	sys_put_le16(s->time_sync_second, &out[i]);
	i += 2;
	out[i++] = (uint8_t)s->time_sync_auto_offset;
	sys_put_le16(s->telem_metadata_interval_s, &out[i]);
	i += 2;
	out[i++] = (uint8_t)s->xo_tune_po_offset;
	sys_put_le16((uint16_t)s->xo_tune_temp_c100, &out[i]);
	i += 2;
	sys_put_le16((uint16_t)s->xo_tune_model_a_q8, &out[i]);
	i += 2;
	sys_put_le16((uint16_t)s->xo_tune_model_b_q8, &out[i]);
	i += 2;
	sys_put_le16((uint16_t)s->xo_tune_model_c_q8, &out[i]);
	i += 2;

	__ASSERT(i == CODEPLUG_PAYLOAD_LEN, "codeplug payload pack length mismatch");
}

static void codeplug_unpack_payload(const uint8_t *in, struct codeplug_settings *s)
{
	size_t i = 0;

	memcpy(s->callsign, &in[i], sizeof(s->callsign));
	s->callsign[sizeof(s->callsign) - 1] = '\0';
	i += sizeof(s->callsign);
	s->callsign_ssid = in[i++];
	memcpy(s->dest, &in[i], sizeof(s->dest));
	s->dest[sizeof(s->dest) - 1] = '\0';
	i += sizeof(s->dest);
	s->dest_ssid = in[i++];
	memcpy(s->path, &in[i], sizeof(s->path));
	s->path[sizeof(s->path) - 1] = '\0';
	i += sizeof(s->path);
	s->symbol_table = (char)in[i++];
	s->symbol = (char)in[i++];
	s->tx_freq_hz = sys_get_le32(&in[i]);
	i += 4;
	s->tx_power = in[i++];
	memcpy(s->comment, &in[i], sizeof(s->comment));
	s->comment[sizeof(s->comment) - 1] = '\0';
	i += sizeof(s->comment);
	s->tx_interval_s = sys_get_le16(&in[i]);
	i += 2;
	s->time_sync_second = sys_get_le16(&in[i]);
	i += 2;
	s->time_sync_auto_offset = (in[i++] != 0);
	s->telem_metadata_interval_s = sys_get_le16(&in[i]);
	i += 2;
	s->xo_tune_po_offset = (int8_t)in[i++];
	s->xo_tune_temp_c100 = (int16_t)sys_get_le16(&in[i]);
	i += 2;
	s->xo_tune_model_a_q8 = (int16_t)sys_get_le16(&in[i]);
	i += 2;
	s->xo_tune_model_b_q8 = (int16_t)sys_get_le16(&in[i]);
	i += 2;
	s->xo_tune_model_c_q8 = (int16_t)sys_get_le16(&in[i]);
	i += 2;

	__ASSERT(i == CODEPLUG_PAYLOAD_LEN, "codeplug payload unpack length mismatch");
}

static bool codeplug_parse_slot(const uint8_t *rec, uint16_t *seq_out,
				struct codeplug_settings *out)
{
	uint16_t stored_crc;
	uint16_t computed_crc;

	if (rec[0] != CODEPLUG_MAGIC) {
		// Erased (0xff) or never written -- not an error, just empty
		return false;
	}
	if (rec[1] != CODEPLUG_VERSION) {
		LOG_WRN("unknown record version %u, treating slot as invalid",
			(unsigned int)rec[1]);
		return false;
	}

	computed_crc = crc16_ansi(rec, CODEPLUG_HEADER_LEN + CODEPLUG_PAYLOAD_LEN);
	stored_crc = sys_get_le16(&rec[CODEPLUG_HEADER_LEN + CODEPLUG_PAYLOAD_LEN]);
	if (stored_crc != computed_crc) {
		LOG_WRN("CRC mismatch (stored=0x%04x computed=0x%04x), slot invalid", stored_crc,
			computed_crc);
		crc_fail_count++;
		return false;
	}

	*seq_out = sys_get_le16(&rec[2]);
	codeplug_unpack_payload(&rec[CODEPLUG_HEADER_LEN], out);
	return true;
}

static uint16_t codeplug_slot_offset(uint8_t slot)
{
	return CODEPLUG_BASE_OFFSET + (uint16_t)slot * CODEPLUG_SLOT_LEN;
}

/* Sequence-number comparison tolerating u16 wraparound: a is newer than b iff (a - b),
 * interpreted as signed 16-bit, is positive */
static bool seq_is_newer(uint16_t a, uint16_t b)
{
	return (int16_t)(a - b) > 0;
}

void codeplug_init(void)
{
	/* static, not stack-local: rec[]+candidate (~130 bytes) under a blocking I2C call's stack
	 * depth risks a guard fault; runs once, so no reentrancy concern */
	static uint8_t rec[CODEPLUG_SLOT_LEN];
	static struct codeplug_settings candidate;
	uint16_t seq;
	bool any_valid = false;

	settings = codeplug_defaults;
	have_valid_record = false;
	active_slot = 0;
	active_seq = 0;

	for (uint8_t slot = 0; slot < CODEPLUG_NUM_SLOTS; slot++) {
		int rc = i2c_eeprom_read_range(codeplug_slot_offset(slot), rec, sizeof(rec));

		if (rc != 0) {
			LOG_ERR("failed to read slot %u (%d)", (unsigned int)slot, rc);
			leds_report_boot_error();
			continue;
		}

		if (!codeplug_parse_slot(rec, &seq, &candidate)) {
			continue;
		}

		if (!any_valid || seq_is_newer(seq, active_seq)) {
			settings = candidate;
			active_slot = slot;
			active_seq = seq;
			any_valid = true;
		}
	}

	have_valid_record = any_valid;

	if (!any_valid) {
		LOG_INF("no valid record in either slot, using compiled defaults "
			"(crc_fail_count=%u)",
			(unsigned int)crc_fail_count);
	} else {
		LOG_INF("loaded from slot %u (seq=%u), callsign=%s-%u", (unsigned int)active_slot,
			(unsigned int)active_seq, settings.callsign,
			(unsigned int)settings.callsign_ssid);
	}
}

const struct codeplug_settings *codeplug_get(void)
{
	return &settings;
}

static void codeplug_build_record(uint8_t *rec, uint16_t seq)
{
	rec[0] = CODEPLUG_MAGIC;
	rec[1] = CODEPLUG_VERSION;
	sys_put_le16(seq, &rec[2]);
	codeplug_pack_payload(&settings, &rec[CODEPLUG_HEADER_LEN]);
	sys_put_le16(crc16_ansi(rec, CODEPLUG_HEADER_LEN + CODEPLUG_PAYLOAD_LEN),
		     &rec[CODEPLUG_HEADER_LEN + CODEPLUG_PAYLOAD_LEN]);
}

/* Writes `settings` to the inactive slot (ping-pong), seq = active_seq + 1. Shared by
 * "cfg save" and the calibration write-back path. */
static int codeplug_save(void)
{
	uint8_t rec[CODEPLUG_SLOT_LEN];
	uint16_t new_seq = have_valid_record ? (uint16_t)(active_seq + 1) : 0;
	uint8_t target_slot =
		have_valid_record ? (uint8_t)((active_slot + 1) % CODEPLUG_NUM_SLOTS) : 0;
	int rc;

	codeplug_build_record(rec, new_seq);

	rc = i2c_eeprom_write_range(codeplug_slot_offset(target_slot), rec, sizeof(rec));
	if (rc != 0) {
		// Shared by "cfg save" and the background calibration write-back path (§2.9)
		if (console_cmd_is_background()) {
			printk("#");
		}
		LOG_ERR("save to slot %u failed (%d)", (unsigned int)target_slot, rc);
		return rc;
	}

	active_slot = target_slot;
	active_seq = new_seq;
	have_valid_record = true;
	if (console_cmd_is_background()) {
		printk("#");
	}
	LOG_INF("saved to slot %u (seq=%u)", (unsigned int)target_slot, (unsigned int)new_seq);
	return 0;
}

/* "cfg factory": writes an identical seq=0 record to *both* slots -- a single-slot write
 * would leave the other slot's higher seq active, undoing the reset on next boot. */
static int codeplug_save_factory(void)
{
	uint8_t rec[CODEPLUG_SLOT_LEN];
	int rc;

	codeplug_build_record(rec, 0);

	for (uint8_t slot = 0; slot < CODEPLUG_NUM_SLOTS; slot++) {
		rc = i2c_eeprom_write_range(codeplug_slot_offset(slot), rec, sizeof(rec));
		if (rc != 0) {
			LOG_ERR("factory save to slot %u failed (%d)", (unsigned int)slot, rc);
			return rc;
		}
	}

	active_slot = 0;
	active_seq = 0;
	have_valid_record = true;
	LOG_INF("factory defaults saved to both slots (seq=0)");
	return 0;
}

bool codeplug_update_xo_tune(int8_t po_offset, int16_t temp_c100, int16_t model_a_q8,
			     int16_t model_b_q8, int16_t model_c_q8)
{
	int delta = (int)po_offset - (int)settings.xo_tune_po_offset;
	bool first_ever = (settings.xo_tune_temp_c100 == CODEPLUG_XO_TUNE_UNSET);

	if (delta < 0) {
		delta = -delta;
	}

	if (!xo_tune_dirty && !first_ever && delta <= CODEPLUG_XO_TUNE_HYSTERESIS) {
		return false;
	}

	xo_tune_dirty = true;
	xo_tune_pending_po_offset = po_offset;
	xo_tune_pending_temp_c100 = temp_c100;
	xo_tune_pending_model_a_q8 = model_a_q8;
	xo_tune_pending_model_b_q8 = model_b_q8;
	xo_tune_pending_model_c_q8 = model_c_q8;

	if (!first_ever) {
		int64_t since = k_uptime_get() - xo_tune_last_write_uptime_ms;

		if (since < CODEPLUG_XO_TUNE_MIN_INTERVAL_MS) {
			// No '#' prefix: LOG_DBG is compiled out at this project's default log
			// level
			LOG_DBG("xo_tune update pending (rate limited, %lld ms since "
				"last write)",
				(long long)since);
			return false;
		}
	}

	settings.xo_tune_po_offset = xo_tune_pending_po_offset;
	settings.xo_tune_temp_c100 = xo_tune_pending_temp_c100;
	settings.xo_tune_model_a_q8 = xo_tune_pending_model_a_q8;
	settings.xo_tune_model_b_q8 = xo_tune_pending_model_b_q8;
	settings.xo_tune_model_c_q8 = xo_tune_pending_model_c_q8;

	if (codeplug_save() != 0) {
		// Leave xo_tune_dirty set -- retry on the next call
		return false;
	}

	xo_tune_dirty = false;
	xo_tune_last_write_uptime_ms = k_uptime_get();
	return true;
}

void codeplug_flush_xo_tune(void)
{
	if (!xo_tune_dirty) {
		return;
	}

	settings.xo_tune_po_offset = xo_tune_pending_po_offset;
	settings.xo_tune_temp_c100 = xo_tune_pending_temp_c100;
	settings.xo_tune_model_a_q8 = xo_tune_pending_model_a_q8;
	settings.xo_tune_model_b_q8 = xo_tune_pending_model_b_q8;
	settings.xo_tune_model_c_q8 = xo_tune_pending_model_c_q8;

	if (codeplug_save() == 0) {
		xo_tune_dirty = false;
		xo_tune_last_write_uptime_ms = k_uptime_get();
		LOG_INF("flushed pending xo_tune calibration on shutdown");
	} else {
		LOG_ERR("failed to flush pending xo_tune calibration on shutdown");
	}
}

bool codeplug_get_xo_tune(int8_t *po_offset, int16_t *temp_c100, int16_t *model_a_q8,
			  int16_t *model_b_q8, int16_t *model_c_q8)
{
	if (settings.xo_tune_temp_c100 == CODEPLUG_XO_TUNE_UNSET) {
		return false;
	}
	*po_offset = settings.xo_tune_po_offset;
	*temp_c100 = settings.xo_tune_temp_c100;
	*model_a_q8 = settings.xo_tune_model_a_q8;
	*model_b_q8 = settings.xo_tune_model_b_q8;
	*model_c_q8 = settings.xo_tune_model_c_q8;
	return true;
}

// --- console command ("cfg ...") -------------------------------------

static bool is_ax25_callsign_char(char c)
{
	return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

static bool validate_callsign(const char *value, char *out, size_t out_len)
{
	size_t len = strlen(value);

	if (len == 0 || len > out_len - 1) {
		return false;
	}
	for (size_t i = 0; i < len; i++) {
		if (!is_ax25_callsign_char(value[i])) {
			return false;
		}
	}
	memset(out, 0, out_len);
	memcpy(out, value, len);
	return true;
}

static bool validate_range(const char *value, long min, long max, long *out)
{
	char *end;
	long v = strtol(value, &end, 10);

	if (end == value || *end != '\0' || v < min || v > max) {
		return false;
	}
	*out = v;
	return true;
}

static bool validate_ssid(const char *value, uint8_t *out)
{
	long v;

	if (!validate_range(value, 0, 15, &v)) {
		return false;
	}
	*out = (uint8_t)v;
	return true;
}

static bool validate_path(const char *value, char *out, size_t out_len)
{
	size_t len = strlen(value);

	if (len > out_len - 1) {
		return false;
	}
	for (size_t i = 0; i < len; i++) {
		char c = value[i];

		if (!is_ax25_callsign_char(c) && c != '-' && c != ',') {
			return false;
		}
	}
	memset(out, 0, out_len);
	memcpy(out, value, len);
	return true;
}

static bool validate_symbol_char(const char *value, char *out)
{
	if (strlen(value) != 1 || value[0] < 0x20 || value[0] > 0x7e) {
		return false;
	}
	*out = value[0];
	return true;
}

/* Bound is a typo guard, not a hardware limit -- matches
 * si4063_configure_tx()'s frequency-band table (si4063.c) */
static bool validate_freq(const char *value, uint32_t *out)
{
	long v;

	if (!validate_range(value, 100000000L, 1050000000L, &v)) {
		return false;
	}
	*out = (uint32_t)v;
	return true;
}

static bool validate_power(const char *value, uint8_t *out)
{
	long v;

	// Si4063 PA_PWR_LVL is a 7-bit register (AN633) -- 0-127
	if (!validate_range(value, 0, 127, &v)) {
		return false;
	}
	*out = (uint8_t)v;
	return true;
}

// 0 to (3600 - 1): matches validate_interval()'s upper bound, kept as a literal (not a shared
// #define) since tools/gen_webconfig_schema.py's regex expects a literal integer bound here
static bool validate_schedule_second(const char *value, uint16_t *out)
{
	long v;

	if (!validate_range(value, 0, 3599, &v)) {
		return false;
	}
	*out = (uint16_t)v;
	return true;
}

static bool validate_bool(const char *value, bool *out)
{
	long v;

	if (!validate_range(value, 0, 1, &v)) {
		return false;
	}
	*out = (v != 0);
	return true;
}

// Floor of 60s: shorter intervals push airtime/duty-cycle usage past what's reasonable
static bool validate_interval(const char *value, uint16_t *out)
{
	long v;

	if (!validate_range(value, 60, 3600, &v)) {
		return false;
	}
	*out = (uint16_t)v;
	return true;
}

static void set_comment(const char *value)
{
	size_t len = strlen(value);
	size_t max = sizeof(settings.comment) - 1;

	if (len > max) {
		LOG_WRN("cfg: comment truncated to %u chars", (unsigned int)max);
		len = max;
	}
	memset(settings.comment, 0, sizeof(settings.comment));
	memcpy(settings.comment, value, len);
}

/* Single key-name table shared by cmd_get()/cmd_set()/cmd_list(), instead of duplicating
 * strcmp() call sites per key in each -- flash is the binding constraint on this board (§0) */
enum cfg_key {
	CFG_CALLSIGN,
	CFG_SSID,
	CFG_DEST,
	CFG_DESTSSID,
	CFG_PATH,
	CFG_SYMTABLE,
	CFG_SYMBOL,
	CFG_FREQ,
	CFG_POWER,
	CFG_COMMENT,
	CFG_INTERVAL,
	CFG_SYNCSEC,
	CFG_SYNCOFF,
	CFG_TELEMMETADATAINTERVAL,
	CFG_KEY_COUNT,
	CFG_KEY_INVALID = CFG_KEY_COUNT,
};

static const char *const cfg_key_names[CFG_KEY_COUNT] = {
	[CFG_CALLSIGN] = "callsign", [CFG_SSID] = "ssid",
	[CFG_DEST] = "dest",         [CFG_DESTSSID] = "destssid",
	[CFG_PATH] = "path",         [CFG_SYMTABLE] = "symtable",
	[CFG_SYMBOL] = "symbol",     [CFG_FREQ] = "freq",
	[CFG_POWER] = "power",       [CFG_COMMENT] = "comment",
	[CFG_INTERVAL] = "interval", [CFG_SYNCSEC] = "syncsec",
	[CFG_SYNCOFF] = "syncoff",   [CFG_TELEMMETADATAINTERVAL] = "telemmetadatainterval",
};

static enum cfg_key cfg_key_from_name(const char *key)
{
	for (size_t i = 0; i < CFG_KEY_COUNT; i++) {
		if (strcmp(key, cfg_key_names[i]) == 0) {
			return (enum cfg_key)i;
		}
	}
	return CFG_KEY_INVALID;
}

/* Prints one key's current value using its cfg_key_names spelling -- shared by cmd_get() and
 * cmd_list() so "cfg list" output always uses keys "cfg get"/"cfg set" actually accept */
static void print_key_value(enum cfg_key k)
{
	switch (k) {
	case CFG_CALLSIGN:
		LOG_INF("cfg: callsign=%s", settings.callsign);
		break;
	case CFG_SSID:
		LOG_INF("cfg: ssid=%u", (unsigned int)settings.callsign_ssid);
		break;
	case CFG_DEST:
		LOG_INF("cfg: dest=%s", settings.dest);
		break;
	case CFG_DESTSSID:
		LOG_INF("cfg: destssid=%u", (unsigned int)settings.dest_ssid);
		break;
	case CFG_PATH:
		LOG_INF("cfg: path=%s", settings.path);
		break;
	case CFG_SYMTABLE:
		LOG_INF("cfg: symtable=%c", settings.symbol_table);
		break;
	case CFG_SYMBOL:
		LOG_INF("cfg: symbol=%c", settings.symbol);
		break;
	case CFG_FREQ:
		LOG_INF("cfg: freq=%u", (unsigned int)settings.tx_freq_hz);
		break;
	case CFG_POWER:
		LOG_INF("cfg: power=%u", (unsigned int)settings.tx_power);
		break;
	case CFG_COMMENT:
		LOG_INF("cfg: comment=\"%s\"", settings.comment);
		break;
	case CFG_INTERVAL:
		LOG_INF("cfg: interval=%u", (unsigned int)settings.tx_interval_s);
		break;
	case CFG_SYNCSEC:
		LOG_INF("cfg: syncsec=%u", (unsigned int)settings.time_sync_second);
		break;
	case CFG_SYNCOFF:
		LOG_INF("cfg: syncoff=%u", (unsigned int)settings.time_sync_auto_offset);
		break;
	case CFG_TELEMMETADATAINTERVAL:
		LOG_INF("cfg: telemmetadatainterval=%u",
			(unsigned int)settings.telem_metadata_interval_s);
		break;
	default:
		break;
	}
}

static void cmd_get(const char *key)
{
	enum cfg_key k = cfg_key_from_name(key);

	if (k == CFG_KEY_INVALID) {
		LOG_WRN("cfg: unknown key '%s'", key);
		return;
	}
	print_key_value(k);
}

static void cmd_list(void)
{
	for (size_t i = 0; i < CFG_KEY_COUNT; i++) {
		print_key_value((enum cfg_key)i);
	}
	if (settings.xo_tune_temp_c100 == CODEPLUG_XO_TUNE_UNSET) {
		LOG_INF("cfg: xo_tune calibration not yet converged");
	} else {
		LOG_INF("cfg: xo_tune po_offset=%d converged_temp=%d (1/100 C) model_q8=%d/%d/%d "
			"(a/b/c)",
			(int)settings.xo_tune_po_offset, (int)settings.xo_tune_temp_c100,
			(int)settings.xo_tune_model_a_q8, (int)settings.xo_tune_model_b_q8,
			(int)settings.xo_tune_model_c_q8);
	}
	LOG_INF("cfg: store %s (slot=%u seq=%u) crc_fail_count=%u",
		have_valid_record ? "loaded" : "defaults (nothing valid stored)",
		(unsigned int)active_slot, (unsigned int)active_seq, (unsigned int)crc_fail_count);
}

/* Resets `settings` to compiled defaults, preserving firmware-managed calibration fields
 * (codeplug.h) -- shared by "cfg defaults" (stage only) and "cfg factory" (stage + persist). */
static void codeplug_reset_to_defaults(void)
{
	int8_t xo_po = settings.xo_tune_po_offset;
	int16_t xo_temp = settings.xo_tune_temp_c100;
	int16_t xo_a = settings.xo_tune_model_a_q8;
	int16_t xo_b = settings.xo_tune_model_b_q8;
	int16_t xo_c = settings.xo_tune_model_c_q8;

	settings = codeplug_defaults;
	settings.xo_tune_po_offset = xo_po;
	settings.xo_tune_temp_c100 = xo_temp;
	settings.xo_tune_model_a_q8 = xo_a;
	settings.xo_tune_model_b_q8 = xo_b;
	settings.xo_tune_model_c_q8 = xo_c;
}

static void cmd_set(const char *key, const char *value)
{
	enum cfg_key k = cfg_key_from_name(key);
	bool ok;

	switch (k) {
	case CFG_CALLSIGN:
		ok = validate_callsign(value, settings.callsign, sizeof(settings.callsign));
		break;
	case CFG_SSID:
		ok = validate_ssid(value, &settings.callsign_ssid);
		break;
	case CFG_DEST:
		ok = validate_callsign(value, settings.dest, sizeof(settings.dest));
		break;
	case CFG_DESTSSID:
		ok = validate_ssid(value, &settings.dest_ssid);
		break;
	case CFG_PATH:
		ok = validate_path(value, settings.path, sizeof(settings.path));
		break;
	case CFG_SYMTABLE:
		ok = validate_symbol_char(value, &settings.symbol_table);
		break;
	case CFG_SYMBOL:
		ok = validate_symbol_char(value, &settings.symbol);
		break;
	case CFG_FREQ:
		ok = validate_freq(value, &settings.tx_freq_hz);
		break;
	case CFG_POWER:
		ok = validate_power(value, &settings.tx_power);
		break;
	case CFG_COMMENT:
		set_comment(value);
		ok = true;
		break;
	case CFG_INTERVAL:
		ok = validate_interval(value, &settings.tx_interval_s);
		break;
	case CFG_SYNCSEC:
		ok = validate_schedule_second(value, &settings.time_sync_second);
		break;
	case CFG_SYNCOFF:
		ok = validate_bool(value, &settings.time_sync_auto_offset);
		break;
	case CFG_TELEMMETADATAINTERVAL:
		ok = validate_interval(value, &settings.telem_metadata_interval_s);
		break;
	default:
		LOG_WRN("cfg: unknown key '%s'", key);
		return;
	}

	if (ok) {
		LOG_INF("cfg: %s set (not yet saved -- 'cfg save' to persist)", key);
	} else {
		LOG_WRN("cfg: rejected value for '%s' -- not stored", key);
	}
}

static int codeplug_cmd(const char *args)
{
	char buf[48];
	char *saveptr;
	char *sub;
	char *key;
	char *value;

	args = console_args_trim(args);

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	sub = strtok_r(buf, " ", &saveptr);

	if (sub == NULL || strcmp(sub, "list") == 0) {
		cmd_list();
	} else if (strcmp(sub, "get") == 0) {
		key = strtok_r(NULL, " ", &saveptr);
		if (key == NULL) {
			LOG_WRN("usage: cfg get <key>");
			return -EINVAL;
		}
		cmd_get(key);
	} else if (strcmp(sub, "set") == 0) {
		key = strtok_r(NULL, " ", &saveptr);
		value = strtok_r(NULL, "",
				 &saveptr); // rest of line verbatim -- comment may have spaces
		if (value != NULL) {
			while (*value == ' ') {
				value++;
			}
		}
		if (key == NULL || value == NULL || *value == '\0') {
			LOG_WRN("usage: cfg set <key> <value>");
			return -EINVAL;
		}
		cmd_set(key, value);
	} else if (strcmp(sub, "save") == 0) {
		int ret = codeplug_save();

		if (ret != 0) {
			return ret;
		}
		LOG_INF("cfg: saved");
	} else if (strcmp(sub, "defaults") == 0) {
		codeplug_reset_to_defaults();
		LOG_INF("cfg: configuration reset to compiled defaults (not yet saved -- 'cfg "
			"save' to persist)");
	} else if (strcmp(sub, "factory") == 0) {
		int ret;

		codeplug_reset_to_defaults();
		ret = codeplug_save_factory();
		if (ret != 0) {
			return ret;
		}
		LOG_INF("cfg: factory defaults saved");
	} else {
		LOG_WRN("usage: cfg | cfg list | cfg get <key> | cfg set <key> <value> | cfg "
			"save | cfg defaults | cfg factory");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(cfg, codeplug_cmd,
		     "list | get <key> | set <key> <value> | save | defaults | factory");
