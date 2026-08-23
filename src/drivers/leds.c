// SPDX-License-Identifier: MIT

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "leds.h"

LOG_MODULE_REGISTER(leds);

#define LED_FLASH_MS 500

struct labeled_led {
	struct gpio_dt_spec spec;
	const char *name;
};

static const struct labeled_led leds[] = {
	[LED_ERROR] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_error), gpios), "error"},
	[LED_OK] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_ok), gpios), "ok"},
	[LED_ON] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_on), gpios), "on"},
};

static bool boot_had_error;

void leds_set(enum led_id id, bool on)
{
	if ((size_t)id >= ARRAY_SIZE(leds)) {
		return;
	}
	gpio_pin_set_dt(&leds[id].spec, on);
}

static void led_error_off_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	gpio_pin_set_dt(&leds[LED_ERROR].spec, 0);
}
static K_WORK_DEFINE(led_error_off_work, led_error_off_handler);

static void led_error_flash_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&led_error_off_work);
}
static K_TIMER_DEFINE(led_error_flash_timer, led_error_flash_timer_handler, NULL);

static void led_ok_off_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	gpio_pin_set_dt(&leds[LED_OK].spec, 0);
}
static K_WORK_DEFINE(led_ok_off_work, led_ok_off_handler);

static void led_ok_flash_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&led_ok_off_work);
}
static K_TIMER_DEFINE(led_ok_flash_timer, led_ok_flash_timer_handler, NULL);

void leds_flash(enum led_id id)
{
	switch (id) {
	case LED_ERROR:
		gpio_pin_set_dt(&leds[LED_ERROR].spec, 1);
		/* Once reported, ERROR must stay lit -- don't arm the auto-off timer here */
		if (!boot_had_error) {
			k_timer_start(&led_error_flash_timer, K_MSEC(LED_FLASH_MS), K_NO_WAIT);
		}
		break;
	case LED_OK:
		gpio_pin_set_dt(&leds[LED_OK].spec, 1);
		k_timer_start(&led_ok_flash_timer, K_MSEC(LED_FLASH_MS), K_NO_WAIT);
		break;
	default:
		break;
	}
}

static bool led_on_blink_level;

static void led_on_blink_toggle_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	led_on_blink_level = !led_on_blink_level;
	gpio_pin_set_dt(&leds[LED_ON].spec, led_on_blink_level);
}
static K_WORK_DEFINE(led_on_blink_toggle_work, led_on_blink_toggle_handler);

static void led_on_blink_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&led_on_blink_toggle_work);
}
static K_TIMER_DEFINE(led_on_blink_timer, led_on_blink_timer_handler, NULL);

void leds_blink_start(enum led_id id, uint32_t period_ms)
{
	if (id != LED_ON) {
		return;
	}
	led_on_blink_level = true;
	gpio_pin_set_dt(&leds[LED_ON].spec, 1);
	k_timer_start(&led_on_blink_timer, K_MSEC(period_ms / 2), K_MSEC(period_ms / 2));
}

void leds_blink_set_period(enum led_id id, uint32_t period_ms)
{
	if (id != LED_ON) {
		return;
	}
	k_timer_start(&led_on_blink_timer, K_MSEC(period_ms / 2), K_MSEC(period_ms / 2));
}

void leds_blink_stop(enum led_id id)
{
	if (id != LED_ON) {
		return;
	}
	k_timer_stop(&led_on_blink_timer);
}

void leds_report_boot_error(void)
{
	boot_had_error = true;
}

void leds_boot_complete(void)
{
	if (boot_had_error) {
		return;
	}
	gpio_pin_set_dt(&leds[LED_ERROR].spec, 0);
	gpio_pin_set_dt(&leds[LED_ON].spec, 1);
}

void leds_init(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		if (!gpio_is_ready_dt(&leds[i].spec)) {
			LOG_ERR("%s LED: GPIO not ready", leds[i].name);
			leds_report_boot_error();
			return;
		}
		gpio_pin_configure_dt(&leds[i].spec, GPIO_OUTPUT_INACTIVE);
	}

	LOG_INF("LEDs ready");

	/* Lit until leds_boot_complete() clears it (clean boot) or leaves it (boot error
	 * reported) -- this is the boot-in-progress / boot-failure indicator. */
	gpio_pin_set_dt(&leds[LED_ERROR].spec, 1);
}
