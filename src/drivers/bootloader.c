// SPDX-License-Identifier: MIT

#include <soc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "bootloader.h"

LOG_MODULE_REGISTER(bootloader);

// AN2606: STM32F100 Value Line system memory bootloader, 2KB, USART1-only
#define SYSTEM_MEMORY_BASE 0x1FFFF000UL

// One USART1 byte time at 115200 baud is ~87us; 200 * 10us = ~2ms bound, ample margin
#define TX_DRAIN_TRIES    200
#define TX_DRAIN_DELAY_US 10

void bootloader_drain_console_tx(void)
{
	for (int i = 0; i < TX_DRAIN_TRIES; i++) {
		if (USART1->SR & USART_SR_TC) {
			return;
		}
		k_busy_wait(TX_DRAIN_DELAY_US);
	}
}

/* Direct live jump into the ROM bootloader -- STM32F1 has no SYSCFG/MEMRMP remap register
 * (unlike F0/F3/F4), so this is the established F1 app-to-bootloader idiom instead */
void __attribute__((noreturn)) bootloader_enter_dfu(void)
{
	LOG_INF("entering system bootloader");

	bootloader_drain_console_tx();

	// Mask interrupts at the core before touching anything else
	__disable_irq();

	// Reset USART1 to POR state so the ROM bootloader's autobaud/sync-byte handshake starts
	// clean -- otherwise a stale RXNE/ORE flag or unread DR byte from console RX survives the
	// jump and can corrupt the first transaction (observed as a first-attempt-only stm32flash
	// "Failed to init device" that a bare retry, with the board never actually resetting,
	// fixes).
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
	RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
	RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
	RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;

	// Stop Zephyr's SysTick
	SysTick->CTRL = 0;
	SysTick->LOAD = 0;
	SysTick->VAL = 0;

	// Disable every NVIC line and clear pending flags
	for (int i = 0; i < 8; i++) {
		NVIC->ICER[i] = 0xFFFFFFFF;
		NVIC->ICPR[i] = 0xFFFFFFFF;
	}

	// RCC deinit, mirroring STM32F1 HAL_RCC_DeInit()'s sequence as raw register writes
	RCC->CR |= RCC_CR_HSION;
	while (!(RCC->CR & RCC_CR_HSIRDY)) {
	}

	// SW=HSI switches SYSCLK off the PLL; HPRE/PPRE1/PPRE2/ADCPRE=DIV1, MCO off
	RCC->CFGR = 0;
	while (RCC->CFGR & RCC_CFGR_SWS) {
	}

	RCC->CR &= ~RCC_CR_PLLON;
	while (RCC->CR & RCC_CR_PLLRDY) {
	}

	RCC->CFGR = 0;

	RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON);
	while (RCC->CR & RCC_CR_HSERDY) {
	}

	RCC->CR &= ~RCC_CR_HSEBYP;

	RCC->CSR |= RCC_CSR_RMVF;
	RCC->CIR = 0;

	/* Put every GPIO port back to POR state (floating input, ODR=0), not just the LEDs driven,
	 * then gate the port clocks back off */
	GPIO_TypeDef *const gpio_ports[] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE};
	const uint32_t gpio_clocks = RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN |
				     RCC_APB2ENR_IOPDEN | RCC_APB2ENR_IOPEEN;

	RCC->APB2ENR |= gpio_clocks;

	for (size_t i = 0; i < ARRAY_SIZE(gpio_ports); i++) {
		gpio_ports[i]->CRL = 0x44444444UL;
		gpio_ports[i]->CRH = 0x44444444UL;
		gpio_ports[i]->ODR = 0;
	}

	RCC->APB2ENR &= ~gpio_clocks;

	/* Defensive: point VTOR at the bootloader's own vector table so any exception before it
	 * takes over goes through its table, not the app's -- a standard Cortex-M3 register */
	SCB->VTOR = SYSTEM_MEMORY_BASE;
	__DSB();
	__ISB();

	/* Every NVIC line is disabled above, so nothing can fire, but leaving PRIMASK set could
	 * interfere once the bootloader ROM sets up its own interrupts */
	__enable_irq();

	/* Both call sites run with CONTROL.SPSEL=1 (active PSP, not MSP) -- writing MSP alone is
	 * invisible until SPSEL clears, or the ROM runs on the app's undersized stack */
	__set_CONTROL(0);
	__ISB();

	__set_MSP(*(volatile uint32_t *)SYSTEM_MEMORY_BASE);
	__ISB();
	((void (*)(void))(*(volatile uint32_t *)(SYSTEM_MEMORY_BASE + 4)))();

	for (;;) {
	}
}
