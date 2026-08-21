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
 * src/ *.c file. Nothing here blocks; init hands off to timers/interrupts/workqueue and returns. */
LOG_MODULE_REGISTER(app);

#if CONFIG_LOG_DEFAULT_LEVEL == LOG_LEVEL_NONE
#define APP_LOG_LEVEL_NAME "NONE"
#elif CONFIG_LOG_DEFAULT_LEVEL == LOG_LEVEL_ERR
#define APP_LOG_LEVEL_NAME "ERROR"
#elif CONFIG_LOG_DEFAULT_LEVEL == LOG_LEVEL_WRN
#define APP_LOG_LEVEL_NAME "WARNING"
#elif CONFIG_LOG_DEFAULT_LEVEL == LOG_LEVEL_INF
#define APP_LOG_LEVEL_NAME "INFO"
#elif CONFIG_LOG_DEFAULT_LEVEL == LOG_LEVEL_DBG
#define APP_LOG_LEVEL_NAME "DEBUG"
#endif

int main(void)
{
	LOG_INF("log level: %s", APP_LOG_LEVEL_NAME);
	LOG_INF("DFM17 bring-up: plan §4 steps 1-7 (4a), 9-12 (4b), 13-14 tooling (4c)");

	leds_init();
	power_init();
	adc_init();
	i2c_eeprom_init();
	codeplug_init();
	gps_init();
	si4063_init();
	afsk_init();
	if (si4063_tcxo_ready()) {
		clock_handover_to_tcxo();
		gpsdo_init();
	} else {
		LOG_ERR("GPSDO: skipped init, Si4063 TCXO not confirmed ready");
	}
	sensor_init();
	console_cmd_init();

	LOG_INF("init complete");

	return 0;
}
