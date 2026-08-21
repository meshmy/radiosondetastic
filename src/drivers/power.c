// SPDX-License-Identifier: MIT

#include <zephyr/kernel.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/input/input.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

#include "power.h"
#include "leds.h"
#include "bootloader.h"
#include "../codeplug.h"

LOG_MODULE_REGISTER(power);

static const struct device *const longpress_dev = DEVICE_DT_GET(DT_NODELABEL(longpress));
static const struct device *const power_hold_dev = DEVICE_DT_GET(DT_NODELABEL(power_hold));
static const struct device *const dfu_longpress_dev = DEVICE_DT_GET(DT_NODELABEL(dfu_longpress));

/* Set when the 3s power-off threshold fires; power is cut only on release (button_callback),
 * so a hold continuing toward DFU isn't cut short */
static bool power_off_armed;

/* Set when the 10s DFU threshold fires; the bootloader jump happens on release, not while
 * still held */
static bool dfu_armed;

/* Button test (plan §4 step 2): press-and-hold gives LED feedback (green->amber->red as
 * thresholds arm) so PC8 wiring/polarity is confirmable by sight without a console */
static void button_callback(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_0) {
		return;
	}

	LOG_DBG("button: %s", evt->value ? "pressed" : "released");

	if (evt->value) {
		leds_set(LED_GREEN, true);
	} else {
		leds_set(LED_GREEN, false);
		leds_set(LED_AMBER, false);
		leds_set(LED_RED, false);
	}

	if (evt->value) {
		return;
	}

	if (dfu_armed) {
		LOG_INF("button released with DFU armed -- entering bootloader");
		bootloader_enter_dfu();
	}

	if (power_off_armed) {
		LOG_INF("button released with power-off armed -- releasing power hold");

		/* Flush any dirty-but-rate-limited calibration now, so it isn't lost across
		 * this power cycle. No-op if nothing is pending. */
		codeplug_flush_xo_tune();

		regulator_disable(power_hold_dev);

		/* On battery the BMS should already have cut power -- still running 1s later
		 * means something external (e.g. USB) is keeping the MCU alive */
		k_msleep(1000);
		LOG_WRN("still powered 1s after power-off -- forcing system reset");

		bootloader_drain_console_tx();
		sys_reboot(SYS_REBOOT_COLD);
	}
}
INPUT_CALLBACK_DEFINE(NULL, button_callback, NULL);

/* Long-press power-off: only arms power_off_armed here -- button_callback does the actual
 * regulator_disable() on release, so a hold continuing toward DFU isn't cut short */
static void longpress_callback(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_POWER || !evt->value) {
		return;
	}

	LOG_INF("long-press threshold reached -- power-off armed, release button to power off");
	power_off_armed = true;
	leds_set(LED_GREEN, false);
	leds_set(LED_AMBER, true);
}
INPUT_CALLBACK_DEFINE(longpress_dev, longpress_callback, NULL);

/* Independent long-press watcher (dfu_longpress); only arms the jump here -- button_callback
 * does bootloader_enter_dfu() on release so the user sees the red LED first */
static void dfu_longpress_callback(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_F13 || !evt->value) {
		return;
	}

	LOG_INF("long-press DFU threshold reached -- release button to enter bootloader");
	dfu_armed = true;
	leds_set(LED_AMBER, false);
	leds_set(LED_RED, true);
}
INPUT_CALLBACK_DEFINE(dfu_longpress_dev, dfu_longpress_callback, NULL);

/* Thresholds come from the devicetree nodes, so the boot hint below can't
 * drift out of sync with the delays the input subsystem actually uses */
#define POWER_OFF_DELAY_MS DT_PROP(DT_NODELABEL(longpress), long_delay_ms)
#define DFU_DELAY_MS       DT_PROP(DT_NODELABEL(dfu_longpress), long_delay_ms)

void power_init(void)
{
	if (!device_is_ready(power_hold_dev)) {
		LOG_ERR("power_hold: regulator not ready");
		return;
	}
	LOG_INF("power_hold: %s", regulator_is_enabled(power_hold_dev) ? "held" : "released");

	if (!device_is_ready(longpress_dev)) {
		LOG_ERR("longpress: input device not ready");
		return;
	}
	LOG_DBG("longpress: ready, %u ms threshold", POWER_OFF_DELAY_MS);

	if (!device_is_ready(dfu_longpress_dev)) {
		LOG_ERR("dfu longpress: input device not ready");
		return;
	}
	LOG_DBG("dfu longpress: ready, %u ms threshold", DFU_DELAY_MS);

	/* Printed last so it only appears once every device it describes is
	 * known good. Both actions happen on release, not at the threshold. */
	LOG_INF("button: green while held, amber past %u ms (release to power off), "
		"red past %u ms (release to enter DFU)",
		POWER_OFF_DELAY_MS, DFU_DELAY_MS);
}
