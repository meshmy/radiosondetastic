/* SPDX-License-Identifier: MIT */

#pragma once

/* Call once si4063_tcxo_ready() confirms DIV_CLK is live. Moves SYSCLK to HSE-bypass-PLL (still
 * 24MHz); any failure restores HSI-PLL rather than leaving SYSCLK degraded. */
void clock_handover_to_tcxo(void);
