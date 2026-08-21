// SPDX-License-Identifier: MIT

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "leds.h"

LOG_MODULE_REGISTER(leds);

/* Bring-up plan §4 step 1: LEDs on this board are active-high -- confirm polarity before reusing
 * these GPIO assignments on a different board variant */
#define LAMP_TEST_MS 500

struct labeled_led {
	struct gpio_dt_spec spec;
	const char *name;
};

static const struct labeled_led leds[] = {
	[LED_RED] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_red), gpios), "red"},
	[LED_GREEN] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_green), gpios), "green"},
	[LED_AMBER] = {GPIO_DT_SPEC_GET(DT_ALIAS(led_amber), gpios), "amber"},
};

static void lamp_test(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		gpio_pin_set_dt(&leds[i].spec, 1);
	}
	k_msleep(LAMP_TEST_MS);
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		gpio_pin_set_dt(&leds[i].spec, 0);
	}
}

void leds_set(enum led_color color, bool on)
{
	if ((size_t)color >= ARRAY_SIZE(leds)) {
		return;
	}
	gpio_pin_set_dt(&leds[color].spec, on);
}

void leds_init(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		if (!gpio_is_ready_dt(&leds[i].spec)) {
			LOG_ERR("%s LED: GPIO not ready", leds[i].name);
			return;
		}
		gpio_pin_configure_dt(&leds[i].spec, GPIO_OUTPUT_INACTIVE);
	}

	LOG_DBG("LEDs ready, running lamp test");
	lamp_test();
	LOG_INF("lamp test done");
}
