/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdint.h>

/* CONFIG_CBPRINTF_NANO drops printf field width, so "%02x" loses padding below 0x10 -- hex
 * output that must stay column-aligned formats nibbles by hand instead */
static inline char nibble_to_hex(uint8_t nibble)
{
	static const char digits[] = "0123456789abcdef";

	return digits[nibble & 0x0f];
}

static inline void byte_to_hex(uint8_t b, char out[2])
{
	out[0] = nibble_to_hex(b >> 4);
	out[1] = nibble_to_hex(b);
}
