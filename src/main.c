// SPDX-License-Identifier: MIT

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "drivers/leds.h"
#include "drivers/power.h"
#include "drivers/adc.h"
#include "drivers/i2c_eeprom.h"
#include "codeplug.h"
#include "timing/gps.h"
#include "drivers/si4063.h"
#include "link/afsk.h"
#include "timing/gpsdo.h"
#include "timing/clock_handover.h"
#include "sensor.h"
#include "console_cmd.h"

/* Bring-up plan §4: orchestrates subsystem init only -- each peripheral lives in its own
 * src/ *.c file. power_wait_for_latch() blocks briefly; everything else hands off and returns. */
LOG_MODULE_REGISTER(app);

int main(void)
{
	leds_init();
	power_wait_for_latch();
	power_init();
	adc_init();
	i2c_eeprom_init();

	// After i2c_eeprom_init(), not before -- the sonde serial number console_cmd_print_info()
	// reports is only populated once that read has happened.
	console_cmd_print_info();

	codeplug_init();
	gps_init();
	si4063_init();
	afsk_init();
	if (si4063_tcxo_ready()) {
		clock_handover_to_tcxo();
		gpsdo_init();
	} else {
		LOG_ERR("GPSDO: skipped init, Si4063 TCXO not confirmed ready");
		leds_report_boot_error();
	}
	sensor_init();
	console_cmd_init();

	leds_boot_complete();
	LOG_INF("init complete");

	return 0;
}
