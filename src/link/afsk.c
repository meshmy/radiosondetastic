// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <soc.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "afsk.h"
#include "../drivers/si4063.h"
#include "../codeplug.h"
#include "../console_cmd.h"
#include "../timing/gpsdo.h"

LOG_MODULE_REGISTER(afsk);

/* TIM2 tone timer (DMA1_CH2 into GPIOA->BSRR) + TIM3 1200-baud symbol clock rewriting TIM2->ARR
 * each update; PA4 toggles at HALF the update rate, ARPE keeps it phase-continuous */
#define TIM2_ARR_MARK      9999U // 1200.000 Hz
#define TIM2_ARR_SPACE     5454U // 2199.817 Hz, 0.0083% off 2200Hz
#define TIM3_ARR_1200_BAUD 19999U

/* PA4 = GPIOA bit 4; BSRR's low/high halves set/reset with one write each, safe from any context
 * (why the ISR needs no locking here). Circular DMA source, never written after init. */
static const uint32_t tone_dma_buf[2] = {0x00000010UL, 0x00100000UL};

/* Hard-coded bring-up-only tone pattern: alternates mark/space every symbol. File-scope static --
 * this ISR runs on the 512B ISR stack, no locals/calls beyond one k_work_submit(). */
static const uint16_t afsk_test_tones[2] = {TIM2_ARR_MARK, TIM2_ARR_SPACE};
static volatile uint8_t afsk_test_idx;
static volatile bool afsk_running;

/* AX.25 bitstream playback (plan §7 step 23): ax25_build_ui_frame() precomputes the NRZI level
 * sequence, so this ISR just looks up tone-by-bit (mark=1200Hz="1"/steady, space=2200Hz="0") */
static const uint16_t afsk_tone_table[2] = {TIM2_ARR_SPACE, TIM2_ARR_MARK};
static const uint8_t *afsk_ax25_bits;
static volatile uint16_t afsk_ax25_bit_count;
static volatile uint16_t afsk_ax25_bit_idx;
#define AFSK_MODE_TEST 0U
#define AFSK_MODE_AX25 1U
static volatile uint8_t afsk_mode;

static void afsk_hw_stop(void);

static void afsk_tx_done_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	/* Un-keys the Si4063 here, not in tim3_isr() -- si4063_enter_ready_state() blocks on SPI,
	 * not ISR-legal. Un-key BEFORE the digital teardown below (same ordering as cmd_stop()'s
	 * manual path) -- tim3_isr() deliberately left TIM2/DMA running on the frame's real last
	 * tone instead of forcing PA4 to a static level, so the PA turns off mid-tone here rather
	 * than radiating a spurious static carrier at full TX power for this whole scheduling gap.
	 */
	int ret = si4063_enter_ready_state();

	// Fires after afsk_transmit() already returned -- unconditionally background (§2.9)
	if (ret < 0) {
		printk("#");
		LOG_WRN("afsk: Si4063 READY-state command failed (%d) after TX", ret);
	}

	afsk_hw_stop();

	printk("#");
	LOG_INF("afsk: AX.25 TX complete (%u bits played)", (unsigned int)afsk_ax25_bit_count);
}

static K_WORK_DEFINE(afsk_tx_done_work, afsk_tx_done_handler);

static void tim3_isr(void)
{
	// SR is rc_w0, same pattern as gps.c's tim4_isr(); only UIF is ever set here
	TIM3->SR = (uint32_t)~TIM_SR_UIF;

	if (afsk_mode == AFSK_MODE_TEST) {
		afsk_test_idx ^= 1;
		TIM2->ARR = afsk_test_tones[afsk_test_idx];
		return;
	}

	/* afsk_ax25_bit_idx is primed to 1 by afsk_transmit() (bit 0 preloaded into TIM2->ARR
	 * already), so this checks exhaustion against the next bit to load */
	if (afsk_ax25_bit_idx >= afsk_ax25_bit_count) {
		/* Stop TIM3 only -- leave TIM2/DMA phase-continuously repeating the frame's real
		 * last tone (not afsk_hw_stop()'s full teardown, which forces PA4 to a static
		 * level) until afsk_tx_done_handler() un-keys the PA from the workqueue. Un-keying
		 * while GPIO3 was already frozen (the old order) radiated that static level at full
		 * TX power for the whole un-key scheduling gap. */
		TIM3->DIER = 0;
		irq_disable(TIM3_IRQn);
		k_work_submit(&afsk_tx_done_work);
		return;
	}

	uint8_t byte = afsk_ax25_bits[afsk_ax25_bit_idx >> 3];
	uint8_t level = (byte >> (afsk_ax25_bit_idx & 7U)) & 1U;

	TIM2->ARR = afsk_tone_table[level];
	afsk_ax25_bit_idx++;
}

static void afsk_hw_start(uint16_t initial_arr)
{
	RCC->AHBENR |= RCC_AHBENR_DMA1EN;
	// RM0041 write-buffering workaround, same as gps.c's RCC enables
	(void)RCC->AHBENR;
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
	(void)RCC->APB1ENR;

	/* DMA1 ch2: TIM2_UP is its fixed hardware request-map slot. Circular, mem->periph, 32-bit;
	 * CNDTR reloaded every start since a prior stop may leave it mid-count. */
	DMA1_Channel2->CCR = 0;
	DMA1_Channel2->CPAR = (uint32_t)&GPIOA->BSRR;
	DMA1_Channel2->CMAR = (uint32_t)tone_dma_buf;
	DMA1_Channel2->CNDTR = ARRAY_SIZE(tone_dma_buf);
	DMA1_Channel2->CCR =
		DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_DIR;

	/* Preload ARR with the caller's first symbol via UG before ARPE/CEN, same ordering as
	 * gps.c's TIM4 init -- guarantees the first tone heard is initial_arr, not stale */
	TIM2->CR1 = 0;
	TIM2->PSC = 0;
	TIM2->ARR = initial_arr;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->SR = 0;
	TIM2->CR1 = TIM_CR1_ARPE;
	TIM2->DIER = TIM_DIER_UDE;

	// TIM3: fixed 1200-baud update rate, interrupt (not DMA) driven
	TIM3->CR1 = 0;
	TIM3->PSC = 0;
	TIM3->ARR = TIM3_ARR_1200_BAUD;
	TIM3->EGR = TIM_EGR_UG;
	TIM3->SR = 0;
	TIM3->DIER = TIM_DIER_UIE;

	// DMA armed before TIM2 starts -- a request arriving while disabled is dropped, not queued
	DMA1_Channel2->CCR |= DMA_CCR_EN;
	TIM2->CR1 |= TIM_CR1_CEN;
	TIM3->CR1 = TIM_CR1_CEN;

	irq_enable(TIM3_IRQn);

	afsk_running = true;
	gpsdo_set_tx_active(true);
}

static void afsk_hw_stop(void)
{
	irq_disable(TIM3_IRQn);

	TIM3->CR1 = 0;
	TIM3->DIER = 0;

	TIM2->CR1 = 0;
	TIM2->DIER = 0;

	DMA1_Channel2->CCR = 0;

	// Leave PA4 low, matching si4063_configure_tx()'s inactive-output convention for GPIO3
	GPIOA->BSRR = 0x00100000UL;

	afsk_running = false;
	gpsdo_set_tx_active(false);
}

void afsk_init(void)
{
	IRQ_CONNECT(TIM3_IRQn, 0, tim3_isr, NULL, 0);
}

static void cmd_start(void)
{
	if (afsk_running) {
		LOG_WRN("afsk: already running");
		return;
	}

	const struct codeplug_settings *cfg = codeplug_get();
	int ret = si4063_configure_tx(cfg->tx_freq_hz, cfg->tx_power);

	if (ret < 0) {
		LOG_WRN("afsk: si4063 tx configuration failed (%d), not starting", ret);
		return;
	}

	afsk_test_idx = 0;
	afsk_mode = AFSK_MODE_TEST;
	afsk_hw_start(TIM2_ARR_MARK);

	/* Key the PA up only after PA4 is already toggling (plan §7 step 23) -- without this
	 * ordering, "afsk start" drove the digital chain but nothing left the antenna */
	ret = si4063_enter_tx_state();
	if (ret < 0) {
		LOG_WRN("afsk: Si4063 TX-state command failed (%d), stopping", ret);
		afsk_hw_stop();
		return;
	}

	LOG_INF("afsk: test tone pattern started (freq=%u power=%u), alternating "
		"1200.000Hz/2199.817Hz every symbol at 1200.000 baud",
		(unsigned int)cfg->tx_freq_hz, (unsigned int)cfg->tx_power);
}

// Shared with aprs.c's console command and its background scheduler alike (§2.9)
static void afsk_transmit_log_prefix(void)
{
	if (console_cmd_is_background()) {
		printk("#");
	}
}

bool afsk_transmit(const uint8_t *bits, size_t bit_count)
{
	if (afsk_running) {
		afsk_transmit_log_prefix();
		LOG_WRN("afsk: busy, not starting AX.25 TX");
		return false;
	}
	if (bits == NULL || bit_count == 0) {
		afsk_transmit_log_prefix();
		LOG_WRN("afsk: empty bitstream, not starting AX.25 TX");
		return false;
	}

	const struct codeplug_settings *cfg = codeplug_get();
	int ret = si4063_configure_tx(cfg->tx_freq_hz, cfg->tx_power);

	if (ret < 0) {
		afsk_transmit_log_prefix();
		LOG_WRN("afsk: si4063 tx configuration failed (%d), not starting", ret);
		return false;
	}

	afsk_ax25_bits = bits;
	afsk_ax25_bit_count = (uint16_t)bit_count;
	afsk_ax25_bit_idx = 1; // bit 0 is the initial_arr preload below
	afsk_mode = AFSK_MODE_AX25;

	afsk_hw_start(afsk_tone_table[bits[0] & 1U]);

	// Key the PA up only after PA4 is already toggling -- same ordering as cmd_start() above
	ret = si4063_enter_tx_state();
	if (ret < 0) {
		afsk_transmit_log_prefix();
		LOG_WRN("afsk: Si4063 TX-state command failed (%d), stopping", ret);
		afsk_hw_stop();
		return false;
	}

	afsk_transmit_log_prefix();
	LOG_INF("afsk: AX.25 TX started, %u bits at 1200 baud (~%u ms)", (unsigned int)bit_count,
		(unsigned int)(bit_count * 1000U / 1200U));
	return true;
}

static void cmd_stop(void)
{
	int ret;

	if (!afsk_running) {
		LOG_WRN("afsk: not running");
		return;
	}

	/* Manual stop -- un-keys the PA before dropping PA4, same ordering afsk_tx_done_handler()
	 * uses for the automatic end-of-frame path */
	ret = si4063_enter_ready_state();
	if (ret < 0) {
		LOG_WRN("afsk: Si4063 READY-state command failed (%d)", ret);
	}

	afsk_hw_stop();
	LOG_INF("afsk: stopped");
}

static int afsk_cmd(const char *args)
{
	args = console_args_trim(args);

	if (args != NULL && strcmp(args, "start") == 0) {
		cmd_start();
	} else if (args != NULL && strcmp(args, "stop") == 0) {
		cmd_stop();
	} else {
		LOG_WRN("usage: afsk start | stop");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(afsk, afsk_cmd, "start | stop");
