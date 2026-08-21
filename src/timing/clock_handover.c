// SPDX-License-Identifier: MIT

#include <stdbool.h>

#include <soc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "clock_handover.h"

LOG_MODULE_REGISTER(clock_handover);

/* Plan §2.1/§5 step 7: moves SYSCLK from boot HSI/2 x6=24MHz onto the Si4063 TCXO (12.8MHz HSE
 * bypass /8 x15 = 24MHz). STM32F100xB uses RCC_CFGR2.PREDIV1[3:0], not CFGR.PLLXTPRE, for this. */

#define RCC_HANDOVER_POLL_DELAY_US      10
// SW/SWS mux settle -- a few HCLK cycles per RM0041; generous ~10ms bound
#define RCC_HANDOVER_SW_TRIES           1000
// PLLON->0 to PLLRDY->0 -- a few PLL input clocks; ~10ms bound
#define RCC_HANDOVER_PLLRDY_CLEAR_TRIES 1000
/* HSEBYP detect -- TCXO is already running (si4063_init() confirmed it), so this is sync
 * time, not oscillator startup; ~50ms bound regardless */
#define RCC_HANDOVER_HSERDY_TRIES       5000
// PLL lock time; ~50ms bound
#define RCC_HANDOVER_PLLRDY_SET_TRIES   5000
/* USART1 TC after the "switching..." LOG_INF -- one byte time at 115200 baud is ~87us;
 * 200 tries * 10us = ~2ms bound, ample margin */
#define RCC_HANDOVER_TX_DRAIN_TRIES     200

/* Polls *reg until (*reg & mask) == value or max_tries is exhausted; returns the final
 * comparison result either way */
static bool rcc_wait_for(volatile uint32_t *reg, uint32_t mask, uint32_t value, int max_tries)
{
	for (int i = 0; i < max_tries; i++) {
		if ((*reg & mask) == value) {
			return true;
		}
		k_busy_wait(RCC_HANDOVER_POLL_DELAY_US);
	}
	return (*reg & mask) == value;
}

/* Common failure path from "PLL disabled" onward: restores the original HSI/2 x6 config and
 * re-selects PLL as SYSCLK -- an abort at any stage leaves SYSCLK on a working 24MHz source */
static void abort_and_restore(const char *stage)
{
	LOG_ERR("clock handover: %s failed -- restoring HSI-PLL (24MHz)", stage);

	// PLLSRC/PLLMULL/PREDIV1 may only change while the PLL is off
	RCC->CR &= ~RCC_CR_PLLON;
	rcc_wait_for(&RCC->CR, RCC_CR_PLLRDY, 0, RCC_HANDOVER_PLLRDY_CLEAR_TRIES);

	RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);

	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL)) | RCC_CFGR_PLLMULL6;
	RCC->CFGR2 &= ~RCC_CFGR2_PREDIV1;

	RCC->CR |= RCC_CR_PLLON;
	if (!rcc_wait_for(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, RCC_HANDOVER_PLLRDY_SET_TRIES)) {
		LOG_ERR("clock handover: restore FAILED to relock HSI-PLL -- SYSCLK left on "
			"raw HSI (~8MHz); expect a degraded/garbled console until reset");
		return;
	}

	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
	if (!rcc_wait_for(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, RCC_HANDOVER_SW_TRIES)) {
		LOG_ERR("clock handover: restore FAILED to select HSI-PLL (SWS) -- SYSCLK left "
			"on raw HSI (~8MHz); expect a degraded/garbled console until reset");
		return;
	}

	LOG_ERR("clock handover: restored HSI-PLL (24MHz); staying on the internal "
		"oscillator, not the Si4063 TCXO");
}

void clock_handover_to_tcxo(void)
{
	LOG_INF("clock handover: switching SYSCLK to Si4063 TCXO (HSE-bypass, target 24MHz)");

	/* uart_stm32_poll_out() waits for TXE, not TC -- a hardware capture showed the RCC rewrite
	 * corrupting a byte mid-shift when LOG_INF returned early; poll TC first */
	if (!rcc_wait_for(&USART1->SR, USART_SR_TC, USART_SR_TC, RCC_HANDOVER_TX_DRAIN_TRIES)) {
		LOG_ERR("clock handover: USART1 TX never confirmed complete (TC) -- proceeding "
			"anyway, console output around this point may be corrupted");
	}

	/* 1. SYSCLK -> HSI (so the PLL below can be safely reconfigured),
	 * confirm SWS. Nothing has been changed yet if this fails. */
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
	if (!rcc_wait_for(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI, RCC_HANDOVER_SW_TRIES)) {
		LOG_ERR("clock handover: SYSCLK never confirmed on HSI (SWS) -- aborting before "
			"touching the PLL; SYSCLK unchanged");
		return;
	}

	/* 2. PLL off, confirm PLLRDY clears -- required before PLLSRC/PREDIV1/
	 * PLLMULL can be changed on STM32F1 */
	RCC->CR &= ~RCC_CR_PLLON;
	if (!rcc_wait_for(&RCC->CR, RCC_CR_PLLRDY, 0, RCC_HANDOVER_PLLRDY_CLEAR_TRIES)) {
		abort_and_restore("PLL disable (PLLRDY clear)");
		return;
	}

	// 3. HSE bypass mode -- HSEBYP may only be written while HSE is disabled (RM0041)
	RCC->CR |= (RCC_CR_HSEBYP | RCC_CR_HSEON);
	if (!rcc_wait_for(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, RCC_HANDOVER_HSERDY_TRIES)) {
		abort_and_restore("HSE bypass ready (HSERDY)");
		return;
	}

	/* 4. PLLSRC=HSE, PREDIV1=/8, PLLMULL=x15 -- see the file header for why PREDIV1 is the
	 * real /8 control on this part. Safe to write: PLL is off (step 2). */
	RCC->CFGR2 = (RCC->CFGR2 & ~RCC_CFGR2_PREDIV1) | RCC_CFGR2_PREDIV1_DIV8;
	RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL)) | RCC_CFGR_PLLSRC |
		    RCC_CFGR_PLLMULL15;

	// 5. PLL on, confirm PLLRDY
	RCC->CR |= RCC_CR_PLLON;
	if (!rcc_wait_for(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, RCC_HANDOVER_PLLRDY_SET_TRIES)) {
		abort_and_restore("HSE-bypass PLL lock (PLLRDY)");
		return;
	}

	// 6. SYSCLK -> PLL, confirm SWS
	RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
	if (!rcc_wait_for(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, RCC_HANDOVER_SW_TRIES)) {
		abort_and_restore("SYSCLK select PLL (SWS)");
		return;
	}

	LOG_INF("clock handover: SYSCLK switched to Si4063 TCXO (HSE-bypass, 24MHz)");
}
