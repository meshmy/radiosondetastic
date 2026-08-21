/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>

enum led_color {
	LED_RED,
	LED_GREEN,
	LED_AMBER,
};

void leds_init(void);
void leds_set(enum led_color color, bool on);
