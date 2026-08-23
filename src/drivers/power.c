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

/* Set once power_wait_for_latch() completes -- the three callbacks below no-op until then.
 * volatile: written from main()'s thread, read from the callbacks' workqueue thread. */
static volatile bool power_latched;

/* Set when the power-off threshold fires; power is cut only on release (button_callback),
 * so a hold continuing toward DFU isn't cut short */
static bool power_off_armed;

/* Set when the 10s DFU threshold fires; the bootloader jump happens on release, not while
 * still held */
static bool dfu_armed;

static void button_callback(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!power_latched) {
		return;
	}

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_0) {
		return;
	}

	LOG_DBG("button: %s", evt->value ? "pressed" : "released");

	if (evt->value) {
		return;
	}

	/* Covers both "released before any threshold armed" and the armed paths below, where
	 * LED state becomes moot almost immediately after (DFU jump or regulator release) */
	leds_blink_stop(LED_ON);
	leds_set(LED_ON, true);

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

	if (!power_latched) {
		return;
	}

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_POWER || !evt->value) {
		return;
	}

	LOG_INF("long-press threshold reached -- power-off armed, release button to power off");
	power_off_armed = true;
	leds_blink_start(LED_ON, 500);
}
INPUT_CALLBACK_DEFINE(longpress_dev, longpress_callback, NULL);

/* Independent long-press watcher (dfu_longpress); only arms the jump here -- button_callback
 * does bootloader_enter_dfu() on release so the user sees the rapid-blink ON LED first */
static void dfu_longpress_callback(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!power_latched) {
		return;
	}

	if (evt->type != INPUT_EV_KEY || evt->code != INPUT_KEY_F13 || !evt->value) {
		return;
	}

	LOG_INF("long-press DFU threshold reached -- release button to enter bootloader");
	dfu_armed = true;
	leds_blink_set_period(LED_ON, 100);
}
INPUT_CALLBACK_DEFINE(dfu_longpress_dev, dfu_longpress_callback, NULL);

/* Thresholds come from the devicetree nodes, so the boot hint below can't
 * drift out of sync with the delays the input subsystem actually uses */
#define POWER_OFF_DELAY_MS DT_PROP(DT_NODELABEL(longpress), long_delay_ms)
#define DFU_DELAY_MS       DT_PROP(DT_NODELABEL(dfu_longpress), long_delay_ms)

/* Margin before unmasking the callbacks above: longpress_callback's own event for this same
 * hold, via gpio-keys debounce + dispatch, can still land a little after our wait finishes. */
#define POWER_LATCH_SETTLE_MS 300

/* .noinit: survives the system reset power_request_fast_reboot()'s caller triggers, but not
 * a power loss -- an unrelated cold boot won't coincidentally match the magic value */
#define FAST_REBOOT_MAGIC 0xfa57b007u
static uint32_t fast_reboot_marker __noinit;

void power_request_fast_reboot(void)
{
	fast_reboot_marker = FAST_REBOOT_MAGIC;
}

static void latch_power_hold(void)
{
	if (!device_is_ready(power_hold_dev)) {
		LOG_ERR("power_hold: regulator not ready, cannot latch power");
		leds_report_boot_error();
	} else {
		regulator_enable(power_hold_dev);
	}
	leds_set(LED_ON, true);
}

/* No GPIO polling: USB can power the MCU independent of the latch, so a pin read can't tell
 * "held" from "externally powered" -- staying awake this long is evidence enough. */
void power_wait_for_latch(void)
{
	if (fast_reboot_marker == FAST_REBOOT_MAGIC) {
		fast_reboot_marker = 0;
		latch_power_hold();
		power_latched = true;
		return;
	}

	leds_blink_start(LED_ON, 500);
	k_msleep(POWER_OFF_DELAY_MS);
	leds_blink_stop(LED_ON);
	latch_power_hold();

	k_msleep(POWER_LATCH_SETTLE_MS);
	power_latched = true;
}

void power_init(void)
{
	if (!device_is_ready(power_hold_dev)) {
		LOG_ERR("power_hold: regulator not ready");
		leds_report_boot_error();
		return;
	}
	LOG_INF("power_hold: %s", regulator_is_enabled(power_hold_dev) ? "held" : "released");

	if (!device_is_ready(longpress_dev)) {
		LOG_ERR("longpress: input device not ready");
		leds_report_boot_error();
		return;
	}
	LOG_DBG("longpress: ready, %u ms threshold", POWER_OFF_DELAY_MS);

	if (!device_is_ready(dfu_longpress_dev)) {
		LOG_ERR("dfu longpress: input device not ready");
		leds_report_boot_error();
		return;
	}
	LOG_DBG("dfu longpress: ready, %u ms threshold", DFU_DELAY_MS);

	/* Printed last so it only appears once every device it describes is
	 * known good. Both actions happen on release, not at the threshold. */
	LOG_INF("button: no LED change below %u ms, ON LED blinks slowly past that "
		"(release to power off), blinks rapidly past %u ms (release to enter DFU)",
		POWER_OFF_DELAY_MS, DFU_DELAY_MS);
}
