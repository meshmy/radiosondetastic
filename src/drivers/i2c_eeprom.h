/* SPDX-License-Identifier: MIT */

#pragma once

#include <stddef.h>
#include <stdint.h>

void i2c_eeprom_init(void);

/* Sonde serial number as read from factory memory at init, e.g. "2005 2648" -- distinct from the
 * STM32's own silicon UID (hwinfo_get_device_id()). Cached at init; "unknown" if the read failed
 * or hasn't run yet. */
const char *i2c_eeprom_sonde_serial(void);

/* Same serial, reformatted as GRAW's other printed label, e.g. "20247-052648" for "2005 2648" --
 * splices in a second factory field the first form omits. Cached alongside
 * i2c_eeprom_sonde_serial(); "unknown" under the same conditions. */
const char *i2c_eeprom_sonde_serial_ext(void);

/* Raw range read, no offset restriction -- codeplug.c uses this for its slots inside
 * 0x0160-0x01FF, but nothing stops reading the factory calibration region too */
int i2c_eeprom_read_range(uint16_t off, uint8_t *buf, size_t len);

/* The single write path into the M24LR04E-R's user memory (AGENTS.md); 0x0000-0x015F is refused
 * with -EACCES. Splits into 4-byte pages, blocking on multi-page writes. */
int i2c_eeprom_write_range(uint16_t off, const uint8_t *buf, size_t len);
