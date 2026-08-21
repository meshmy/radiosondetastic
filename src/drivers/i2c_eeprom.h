/* SPDX-License-Identifier: MIT */

#pragma once

#include <stddef.h>
#include <stdint.h>

void i2c_eeprom_init(void);

/* Raw range read, no offset restriction -- codeplug.c uses this for its slots inside
 * 0x0160-0x01FF, but nothing stops reading the factory calibration region too */
int i2c_eeprom_read_range(uint16_t off, uint8_t *buf, size_t len);

/* The single write path into the M24LR04E-R's user memory (AGENTS.md); 0x0000-0x015F is refused
 * with -EACCES. Splits into 4-byte pages, blocking on multi-page writes. */
int i2c_eeprom_write_range(uint16_t off, const uint8_t *buf, size_t len);
