/* SPDX-License-Identifier: MIT */

#pragma once

/* Blocks (blinking the ON LED) for the power-off threshold, then latches power_hold -- skipped
 * by a prior power_request_fast_reboot(). Call after leds_init() and before any other init. */
void power_wait_for_latch(void);

/* Marks the next boot as a deliberate reset (e.g. console 'reset') so power_wait_for_latch()
 * skips its button-hold wait -- never call this before the power-off path's forced reboot. */
void power_request_fast_reboot(void);

void power_init(void);
