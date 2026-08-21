/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* AX.25 2.2 UI-frame builder (plan §7 step 22): standard addressing, CRC-16/X.25 FCS,
 * HDLC+bit-stuffing+NRZI precomputed to afsk.c's per-symbol levels */

#define AX25_MAX_CALLSIGN_LEN 6
#define AX25_MAX_DIGIPEATERS  2   // matches codeplug_settings.path[16]'s realistic capacity
#define AX25_MAX_INFO_LEN     100 // generous for step 23-25's position/status/weather payloads

struct ax25_digi {
	const char *callsign; // up to AX25_MAX_CALLSIGN_LEN chars, NUL-terminated
	uint8_t ssid;         // 0-15
};

struct ax25_frame {
	const uint8_t *raw; // address+control+PID+info+FCS octets, pre-stuffing
	size_t raw_len;
	const uint8_t *bits; // flag+stuffed+flag, NRZI-encoded, LSB-first packed
	size_t bit_count;
};

/* Builds a complete AX.25 UI frame into *out (points at ax25.c's static storage, valid until
 * the next call). digis/num_digis may be NULL/0 for no digipeaters. */
bool ax25_build_ui_frame(const char *dest, uint8_t dest_ssid, const char *src, uint8_t src_ssid,
			 const struct ax25_digi *digis, size_t num_digis, const uint8_t *info,
			 size_t info_len, struct ax25_frame *out);

/* Convenience wrapper: parses a codeplug-style comma-separated digipeater path (e.g.
 * "WIDE1-1,WIDE2-1") into ax25_digi entries and calls ax25_build_ui_frame() */
bool ax25_build_ui_frame_from_path(const char *dest, uint8_t dest_ssid, const char *src,
				   uint8_t src_ssid, const char *path, const uint8_t *info,
				   size_t info_len, struct ax25_frame *out);
