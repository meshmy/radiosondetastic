/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

enum led_id {
	LED_ERROR,
	LED_OK,
	LED_ON,
};

void leds_init(void);
void leds_set(enum led_id id, bool on);

/* One-shot ~500ms pulse, auto-off, retriggerable. LED_ERROR / LED_OK only. */
void leds_flash(enum led_id id);

/* Continuous blink at period_ms (LED starts on). LED_ON only. */
void leds_blink_start(enum led_id id, uint32_t period_ms);
/* Reconfigure the rate of an already-running blink. LED_ON only. */
void leds_blink_set_period(enum led_id id, uint32_t period_ms);
/* Stops the blink timer; leaves the GPIO at whatever level it was -- caller must leds_set() the
 * final state. LED_ON only. */
void leds_blink_stop(enum led_id id);

/* Boot-error latch: any *_init() failure branch calls this. Idempotent. */
void leds_report_boot_error(void);
/* Called once at the end of main(). If no error was reported: ERROR off, ON steady-on. If an
 * error was reported: leaves ERROR lit, does not touch ON. */
void leds_boot_complete(void);
