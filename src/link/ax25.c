// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/printk.h>

#include "ax25.h"
#include "../console_cmd.h"
#include "../hex.h"

LOG_MODULE_REGISTER(ax25);

#define AX25_FLAG 0x7EU

/* Leading flag-byte run before the address field, not a HDLC framing requirement (that only
 * needs one) but a receiver-side necessity: AGC/squelch and bit-clock recovery need an extended,
 * predictable mark/space run to lock onto before addressed data starts. The Si4063 itself has no
 * comparable warm-up need (si4063.c's si4063_enter_tx_state()) -- this is purely for the far end.
 * 46 total leading flags (~307ms at 1200 baud) matches RS41ng's bell.c BELL_FLAG_FIELD_COUNT_1200,
 * empirically tuned on the same direct-FSK-bitbang APRS hardware class after real-world reception
 * failures with a shorter preamble. */
#define AX25_PREAMBLE_FLAGS 46

/* Raw (pre-stuffing) frame: up to (2 + AX25_MAX_DIGIPEATERS) 7-byte address
 * fields, control, PID, info, 2-byte FCS */
#define AX25_MAX_ADDRS     (2 + AX25_MAX_DIGIPEATERS)
#define AX25_MAX_RAW_BYTES (AX25_MAX_ADDRS * 7 + 1 + 1 + AX25_MAX_INFO_LEN + 2)

/* Physical (post-stuffing, post-NRZI) frame size: worst case all-ones data adds
 * floor(raw_bits/5) stuffing bits, plus AX25_PREAMBLE_FLAGS leading + 1 trailing unstuffed
 * flag bytes, rounded up with margin */
#define AX25_RAW_BITS (AX25_MAX_RAW_BYTES * 8)
#define AX25_MAX_FRAME_BITS                                                                        \
	(AX25_RAW_BITS + (AX25_RAW_BITS / 5) + (AX25_PREAMBLE_FLAGS + 1) * 8 + 8 /* margin */)
#define AX25_MAX_FRAME_BYTES ((AX25_MAX_FRAME_BITS + 7) / 8)

/* Static, not stack-local (AGENTS.md's 640B main-stack constraint) -- single in-flight frame,
 * matching this project's single-threaded console/workqueue model */
static uint8_t ax25_raw_frame[AX25_MAX_RAW_BYTES];
static uint8_t ax25_phys_bits[AX25_MAX_FRAME_BYTES];

/* Encodes one AX.25 address field at dst, returns dst+7. cbit is C-bit (dest/source) or H-bit
 * (digipeater); ext is the HDLC extension bit, set only on the frame's last address. */
static uint8_t *ax25_encode_addr(uint8_t *dst, const char *callsign, uint8_t ssid, bool cbit,
				 bool ext)
{
	size_t len = strnlen(callsign, AX25_MAX_CALLSIGN_LEN);

	for (size_t i = 0; i < AX25_MAX_CALLSIGN_LEN; i++) {
		char c = (i < len) ? callsign[i] : ' ';

		*dst++ = (uint8_t)(c << 1);
	}

	*dst++ = (uint8_t)((cbit ? 0x80 : 0x00) | 0x60 | ((ssid & 0x0FU) << 1) |
			   (ext ? 0x01 : 0x00));
	return dst;
}

// Per-bit encoder state, threaded by pointer through ax25_emit_bit()/ax25_emit_octet()
struct ax25_bitctx {
	uint8_t *out;
	size_t cap_bytes;
	size_t bit_count;
	uint8_t nrzi_level;
	uint8_t ones_run;
};

static void ax25_emit_bit(struct ax25_bitctx *ctx, uint8_t data_bit)
{
	if (data_bit == 0) {
		ctx->nrzi_level ^= 1;
	}

	size_t byte_idx = ctx->bit_count >> 3;

	if (byte_idx < ctx->cap_bytes && ctx->nrzi_level) {
		ctx->out[byte_idx] |= (uint8_t)(1U << (ctx->bit_count & 7U));
	}
	ctx->bit_count++;
}

/* Emits one octet's 8 bits, LSB first. When stuffed, a 0 bit is inserted after every 5th
 * consecutive 1; flag octets pass stuffed=false so 0x7E's own run reaches the wire untouched. */
static void ax25_emit_octet(struct ax25_bitctx *ctx, uint8_t byte, bool stuffed)
{
	for (int i = 0; i < 8; i++) {
		uint8_t bit = (byte >> i) & 1U;

		ax25_emit_bit(ctx, bit);

		if (!stuffed) {
			continue;
		}

		if (bit) {
			ctx->ones_run++;
			if (ctx->ones_run == 5) {
				ax25_emit_bit(ctx, 0);
				ctx->ones_run = 0;
			}
		} else {
			ctx->ones_run = 0;
		}
	}
}

/* Wraps frame[0..frame_len) in flags, bit-stuffs it, NRZI-encodes the whole
 * thing (flags included) into out, and returns the total bit count */
static size_t ax25_encode_physical(const uint8_t *frame, size_t frame_len, uint8_t *out,
				   size_t out_cap_bytes)
{
	memset(out, 0, out_cap_bytes);

	struct ax25_bitctx ctx = {
		.out = out,
		.cap_bytes = out_cap_bytes,
	};

	for (size_t i = 0; i < AX25_PREAMBLE_FLAGS; i++) {
		ax25_emit_octet(&ctx, AX25_FLAG, false);
	}
	for (size_t i = 0; i < frame_len; i++) {
		ax25_emit_octet(&ctx, frame[i], true);
	}
	ax25_emit_octet(&ctx, AX25_FLAG, false);

	return ctx.bit_count;
}

bool ax25_build_ui_frame(const char *dest, uint8_t dest_ssid, const char *src, uint8_t src_ssid,
			 const struct ax25_digi *digis, size_t num_digis, const uint8_t *info,
			 size_t info_len, struct ax25_frame *out)
{
	if (num_digis > AX25_MAX_DIGIPEATERS || info_len > AX25_MAX_INFO_LEN) {
		// Shared with aprs.c's background scheduler via ax25_build_ui_frame_from_path()
		// (§2.9)
		if (console_cmd_is_background()) {
			printk("#");
		}
		LOG_WRN("ax25: build rejected (num_digis=%u info_len=%u)", (unsigned int)num_digis,
			(unsigned int)info_len);
		return false;
	}

	size_t num_addrs = 2 + num_digis;
	size_t addr_idx = 0;
	uint8_t *p = ax25_raw_frame;

	p = ax25_encode_addr(p, dest, dest_ssid, true, (++addr_idx == num_addrs));
	p = ax25_encode_addr(p, src, src_ssid, false, (++addr_idx == num_addrs));
	for (size_t i = 0; i < num_digis; i++) {
		p = ax25_encode_addr(p, digis[i].callsign, digis[i].ssid, false,
				     (++addr_idx == num_addrs));
	}

	*p++ = 0x03U; // control: UI, unnumbered, no P/F
	*p++ = 0xF0U; // PID: no layer 3
	memcpy(p, info, info_len);
	p += info_len;

	size_t frame_len = (size_t)(p - ax25_raw_frame);

	/* CRC-16/X.25: crc16_ccitt() seeded 0xFFFF, XORed with 0xFFFF -- sanity-checked against
	 * the standard "123456789"->0x906E check value before being trusted */
	uint16_t fcs = crc16_ccitt(0xFFFFU, ax25_raw_frame, frame_len) ^ 0xFFFFU;

	*p++ = (uint8_t)(fcs & 0xFFU);        // FCS low byte first ...
	*p++ = (uint8_t)((fcs >> 8) & 0xFFU); // ... then high byte: "transmitted LSB-first"
	frame_len = (size_t)(p - ax25_raw_frame);

	size_t bit_count = ax25_encode_physical(ax25_raw_frame, frame_len, ax25_phys_bits,
						sizeof(ax25_phys_bits));

	out->raw = ax25_raw_frame;
	out->raw_len = frame_len;
	out->bits = ax25_phys_bits;
	out->bit_count = bit_count;
	return true;
}

bool ax25_build_ui_frame_from_path(const char *dest, uint8_t dest_ssid, const char *src,
				   uint8_t src_ssid, const char *path, const uint8_t *info,
				   size_t info_len, struct ax25_frame *out)
{
	/* Static, not stack-local -- path is copied, never mutated in place (may point at
	 * codeplug_get()'s read-only view) */
	static char scratch[16]; // matches codeplug_settings.path's size
	static char digi_calls[AX25_MAX_DIGIPEATERS][AX25_MAX_CALLSIGN_LEN + 1];
	static struct ax25_digi digis[AX25_MAX_DIGIPEATERS];
	size_t num_digis = 0;

	if (path != NULL && path[0] != '\0') {
		strncpy(scratch, path, sizeof(scratch) - 1);
		scratch[sizeof(scratch) - 1] = '\0';

		char *tok = scratch;

		while (tok != NULL && *tok != '\0' && num_digis < AX25_MAX_DIGIPEATERS) {
			char *comma = strchr(tok, ',');

			if (comma != NULL) {
				*comma = '\0';
			}

			char *dash = strchr(tok, '-');
			uint8_t ssid = 0;

			if (dash != NULL) {
				*dash = '\0';
				long v = strtol(dash + 1, NULL, 10);

				if (v < 0) {
					v = 0;
				} else if (v > 15) {
					v = 15;
				}
				ssid = (uint8_t)v;
			}

			size_t clen = strnlen(tok, AX25_MAX_CALLSIGN_LEN);

			memset(digi_calls[num_digis], 0, sizeof(digi_calls[num_digis]));
			memcpy(digi_calls[num_digis], tok, clen);
			digis[num_digis].callsign = digi_calls[num_digis];
			digis[num_digis].ssid = ssid;
			num_digis++;

			tok = (comma != NULL) ? comma + 1 : NULL;
		}
	}

	return ax25_build_ui_frame(dest, dest_ssid, src, src_ssid, digis, num_digis, info, info_len,
				   out);
}

/* Hex-dumps data in 16-byte rows via LOG_INF (every console command reply is
 * LOG_INF, AGENTS.md). linebuf is module-static, not stack-local. */
static void ax25_log_hex(const uint8_t *data, size_t len)
{
	static char linebuf[3 * 16 + 1];

	for (size_t i = 0; i < len; i += 16) {
		size_t chunk = (len - i > 16) ? 16 : (len - i);
		size_t pos = 0;

		for (size_t j = 0; j < chunk; j++) {
			byte_to_hex(data[i + j], &linebuf[pos]);
			pos += 2;
			linebuf[pos++] = ' ';
		}
		linebuf[pos] = '\0';
		LOG_INF("  %s", linebuf);
	}
}

static void cmd_test(void)
{
	static const uint8_t info[] = {'t', 'e', 's', 't'};
	struct ax25_frame frame;

	bool ok = ax25_build_ui_frame_from_path("APRS", 0, "TEST", 1, "WIDE1-1,WIDE2-1", info,
						sizeof(info), &frame);

	if (!ok) {
		LOG_ERR("ax25 test: build failed");
		return;
	}

	LOG_INF("ax25 test: raw frame (addr+control+pid+info+fcs), %u bytes:",
		(unsigned int)frame.raw_len);
	ax25_log_hex(frame.raw, frame.raw_len);

	LOG_INF("ax25 test: physical bits (flag+stuffed+flag, NRZI), %u bits, packed %u bytes "
		"(LSB-first per byte):",
		(unsigned int)frame.bit_count, (unsigned int)((frame.bit_count + 7) / 8));
	ax25_log_hex(frame.bits, (frame.bit_count + 7) / 8);
}

static int ax25_cmd(const char *args)
{
	args = console_args_trim(args);

	if (args != NULL && strcmp(args, "test") == 0) {
		cmd_test();
	} else {
		LOG_WRN("usage: ax25 test");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(ax25, ax25_cmd, "test");
