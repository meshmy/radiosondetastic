// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

#include "i2c_eeprom.h"
#include "../console_cmd.h"
#include "../hex.h"

LOG_MODULE_REGISTER(i2c_eeprom);

/* Bring-up plan §4 step 9: bus-scan I2C1 (PB6/PB7, this SoC's I2C1 pins despite plan §1's
 * table calling them "I2C2") and log every ACKing address -- the standard bus-scan probe */
#define I2C_SCAN_ADDR_MIN 0x08
#define I2C_SCAN_ADDR_MAX 0x77

static const struct device *const i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c1));

/* 0x53/0x57 is the ST25DV/M24LR-class NFC-tag device-select pair. Both widths exposed (`read`
 * 16-bit, `read8` 8-bit) to tell them apart. */
#define I2C_DUMP_MAX 32

static void i2c_hexdump(const char *tag, uint16_t off, const uint8_t *buf, size_t len)
{
	static char line[3 * 16 + 1];

	for (size_t i = 0; i < len; i += 16) {
		size_t n = MIN((size_t)16, len - i);
		unsigned int addr = off + i;
		char addrbuf[5];

		for (size_t j = 0; j < n; j++) {
			byte_to_hex(buf[i + j], &line[j * 3]);
			line[j * 3 + 2] = ' ';
		}
		line[n * 3] = '\0';

		for (int k = 3; k >= 0; k--) {
			addrbuf[k] = nibble_to_hex(addr & 0x0f);
			addr >>= 4;
		}
		addrbuf[4] = '\0';

		LOG_INF("%s %s: %s", tag, addrbuf, line);
	}
}

static void i2c_cmd_read(uint16_t addr, uint16_t off, size_t len, bool addr16)
{
	uint8_t obuf[2];
	uint8_t buf[I2C_DUMP_MAX];
	size_t olen;
	int rc;

	if (len == 0 || len > I2C_DUMP_MAX) {
		len = I2C_DUMP_MAX;
	}

	if (addr16) {
		obuf[0] = (uint8_t)(off >> 8);
		obuf[1] = (uint8_t)off;
		olen = 2;
	} else {
		obuf[0] = (uint8_t)off;
		olen = 1;
	}

	rc = i2c_write_read(i2c_dev, addr, obuf, olen, buf, len);
	if (rc != 0) {
		LOG_WRN("i2c: read 0x%02x off 0x%04x len %u (%u-bit addr) failed: %d", addr,
			(unsigned int)off, (unsigned int)len, addr16 ? 16 : 8, rc);
		return;
	}

	LOG_INF("i2c: 0x%02x, %u-bit addr:", addr, addr16 ? 16 : 8);
	i2c_hexdump("   ", off, buf, len);
}

static void i2c_cmd_scan(void)
{
	unsigned int found = 0;

	for (uint8_t addr = I2C_SCAN_ADDR_MIN; addr <= I2C_SCAN_ADDR_MAX; addr++) {
		if (i2c_write(i2c_dev, NULL, 0, addr) == 0) {
			LOG_INF("I2C1: device ACKed at 0x%02x", addr);
			found++;
		}
	}
	if (found == 0) {
		LOG_WRN("I2C1: no devices found");
	} else {
		LOG_INF("I2C1: scan complete, %u device(s) found", found);
	}
}

static int i2c_eeprom_cmd(const char *args)
{
	char buf[32];
	char *saveptr;
	char *sub;
	char *a1;
	char *a2;
	char *a3;

	if (!device_is_ready(i2c_dev)) {
		LOG_ERR("I2C1 not ready");
		return -ENODEV;
	}

	args = console_args_trim(args);

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	sub = strtok_r(buf, " ", &saveptr);
	a1 = strtok_r(NULL, " ", &saveptr);
	a2 = strtok_r(NULL, " ", &saveptr);
	a3 = strtok_r(NULL, " ", &saveptr);

	if (sub == NULL || strcmp(sub, "scan") == 0) {
		i2c_cmd_scan();
	} else if ((strcmp(sub, "read") == 0 || strcmp(sub, "read8") == 0) && a1 && a2) {
		/* all numeric args are hex -- addresses and offsets are only ever
		 * quoted in hex in the datasheets these are being checked against */
		i2c_cmd_read((uint16_t)strtoul(a1, NULL, 16), (uint16_t)strtoul(a2, NULL, 16),
			     a3 ? (size_t)strtoul(a3, NULL, 16) : 0, strcmp(sub, "read") == 0);
	} else {
		LOG_WRN("usage: i2c scan | read <addr> <off> [len] | read8 <addr> <off> [len] "
			"(all hex; read=16-bit offset, read8=8-bit)");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(i2c, i2c_eeprom_cmd,
		     "scan | read <addr> <off> [len] | read8 <addr> <off> [len] (all hex)");

/* Sonde serial number, read from factory memory at boot -- empirically at 0x0088 (little-endian
 * uint32); printed digit-by-digit (CONFIG_CBPRINTF_NANO has no field width) */
/* The M24LR04E-R's user-memory device-select code (§4 step 4) -- shared by
 * every access to that memory, not just the serial-number read below */
#define I2C_EEPROM_USER_ADDR 0x53
#define I2C_SERIAL_ADDR      I2C_EEPROM_USER_ADDR
/* A second factory field (little-endian uint16) the external label splices into the 0x0088
 * serial; the internal label omits it. Confirmed against two units' EEPROM dumps. */
#define I2C_SERIAL_EXT_OFFSET 0x0082
#define I2C_SERIAL_OFFSET     0x0088
#define I2C_SERIAL_READ_LEN   (I2C_SERIAL_OFFSET + 4 - I2C_SERIAL_EXT_OFFSET)

static char sonde_serial[10] = "unknown";
static char sonde_serial_ext[14] = "unknown";

const char *i2c_eeprom_sonde_serial(void)
{
	return sonde_serial;
}

const char *i2c_eeprom_sonde_serial_ext(void)
{
	return sonde_serial_ext;
}

static void i2c_report_serial(void)
{
	uint8_t obuf[2] = {I2C_SERIAL_EXT_OFFSET >> 8, I2C_SERIAL_EXT_OFFSET & 0xff};
	uint8_t buf[I2C_SERIAL_READ_LEN];
	uint32_t serial;
	uint16_t ext_code;
	char digits[10];

	if (i2c_write_read(i2c_dev, I2C_SERIAL_ADDR, obuf, sizeof(obuf), buf, sizeof(buf)) != 0) {
		LOG_WRN("sonde serial number: read failed");
		return;
	}

	ext_code = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
	serial = (uint32_t)buf[6] | ((uint32_t)buf[7] << 8) | ((uint32_t)buf[8] << 16) |
		 ((uint32_t)buf[9] << 24);

	// digits[4] is the label's group separator, so fill around it
	{
		uint32_t s = serial;

		for (int i = 8; i >= 0; i--) {
			if (i == 4) {
				digits[i] = ' ';
				continue;
			}
			digits[i] = '0' + (s % 10);
			s /= 10;
		}
	}
	digits[9] = '\0';
	memcpy(sonde_serial, digits, sizeof(sonde_serial));

	// first 2 digits + ext_code (3 digits) + '-' + last 6 digits, e.g. 20052648/247 -> "20247-052648"
	sonde_serial_ext[0] = digits[0];
	sonde_serial_ext[1] = digits[1];
	sonde_serial_ext[2] = '0' + (ext_code / 100) % 10;
	sonde_serial_ext[3] = '0' + (ext_code / 10) % 10;
	sonde_serial_ext[4] = '0' + ext_code % 10;
	sonde_serial_ext[5] = '-';
	sonde_serial_ext[6] = digits[2];
	sonde_serial_ext[7] = digits[3];
	sonde_serial_ext[8] = digits[5];
	sonde_serial_ext[9] = digits[6];
	sonde_serial_ext[10] = digits[7];
	sonde_serial_ext[11] = digits[8];
	sonde_serial_ext[12] = '\0';

	LOG_INF("\033[30;47msonde serial number: %s (label: %s)\033[0m", digits, sonde_serial_ext);
}

int i2c_eeprom_read_range(uint16_t off, uint8_t *buf, size_t len)
{
	uint8_t obuf[2] = {(uint8_t)(off >> 8), (uint8_t)off};
	int rc;

	if (!device_is_ready(i2c_dev)) {
		return -ENODEV;
	}
	if (len == 0) {
		return -EINVAL;
	}

	rc = i2c_write_read(i2c_dev, I2C_EEPROM_USER_ADDR, obuf, sizeof(obuf), buf, len);
	if (rc != 0) {
		LOG_ERR("read at 0x%04x (%u bytes) failed: %d", off, (unsigned int)len, rc);
	}
	return rc;
}

/* AGENTS.md: 0x0000-0x015F is factory content, never written; 0x0160-0x01FF is the only
 * writable space. Boundary comes from dfm17.dts; BUILD_ASSERTs below cross-check the DT regions. */
#define I2C_EEPROM_WRITABLE_MIN DT_REG_ADDR(DT_NODELABEL(codeplug_partition))
#define I2C_EEPROM_WRITABLE_END                                                                    \
	(DT_REG_ADDR(DT_NODELABEL(codeplug_partition)) +                                           \
	 DT_REG_SIZE(DT_NODELABEL(codeplug_partition)))
#define I2C_EEPROM_PAGE_SIZE       4
#define I2C_EEPROM_WRITE_SETTLE_MS 6 // datasheet: <=5ms write cycle, I2C mode

BUILD_ASSERT(DT_PROP(DT_NODELABEL(factory_partition), read_only),
	     "factory_partition must be marked read-only in dfm17.dts");
BUILD_ASSERT(DT_REG_ADDR(DT_NODELABEL(factory_partition)) +
			     DT_REG_SIZE(DT_NODELABEL(factory_partition)) ==
		     I2C_EEPROM_WRITABLE_MIN,
	     "factory_partition and codeplug_partition must be contiguous, no gap/overlap");
BUILD_ASSERT(I2C_EEPROM_WRITABLE_END <= 512,
	     "codeplug_partition must stay inside the 512-byte part");

int i2c_eeprom_write_range(uint16_t off, const uint8_t *buf, size_t len)
{
	size_t written = 0;

	if (!device_is_ready(i2c_dev)) {
		return -ENODEV;
	}
	if (len == 0 || off < I2C_EEPROM_WRITABLE_MIN ||
	    (uint32_t)off + (uint32_t)len > I2C_EEPROM_WRITABLE_END) {
		LOG_ERR("refusing write outside 0x%04x-0x%04x (off=0x%04x len=%u)",
			I2C_EEPROM_WRITABLE_MIN, I2C_EEPROM_WRITABLE_END - 1, off,
			(unsigned int)len);
		return -EACCES;
	}

	while (written < len) {
		uint16_t addr = off + written;
		size_t page_room = I2C_EEPROM_PAGE_SIZE - (addr % I2C_EEPROM_PAGE_SIZE);
		size_t chunk = MIN(page_room, len - written);
		uint8_t obuf[2 + I2C_EEPROM_PAGE_SIZE];
		int rc;

		obuf[0] = (uint8_t)(addr >> 8);
		obuf[1] = (uint8_t)addr;
		memcpy(&obuf[2], &buf[written], chunk);

		rc = i2c_write(i2c_dev, obuf, 2 + chunk, I2C_EEPROM_USER_ADDR);
		if (rc != 0) {
			LOG_ERR("write at 0x%04x (%u bytes) failed: %d", addr, (unsigned int)chunk,
				rc);
			return rc;
		}
		/* Blocking sleep, not busy-wait -- only ever called from workqueue context
		 * (cfg save or gpsdo.c's calibration write), never an ISR */
		k_sleep(K_MSEC(I2C_EEPROM_WRITE_SETTLE_MS));
		written += chunk;
	}
	return 0;
}

void i2c_eeprom_init(void)
{
	if (!device_is_ready(i2c_dev)) {
		LOG_ERR("I2C1 not ready");
		return;
	}

	LOG_DBG("I2C1 ready, scanning bus 0x%02x-0x%02x", I2C_SCAN_ADDR_MIN, I2C_SCAN_ADDR_MAX);

	i2c_cmd_scan();
	i2c_report_serial();
}
