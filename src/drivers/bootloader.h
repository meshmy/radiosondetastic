/* SPDX-License-Identifier: MIT */

#pragma once

/* Deinitializes clocks/interrupts and jumps to ST's AN2606 system-memory bootloader at
 * 0x1FFFF000 (STM32F100 Value Line, USART1-only). Never returns. */
void bootloader_enter_dfu(void);

/* Polls USART1 SR.TC (bounded): LOG_INF/WRN block on TXE (byte accepted), not TC (fully off the
 * wire) -- call before any USART1-silencing teardown (RCC/GPIO reset, sys_reboot()). */
void bootloader_drain_console_tx(void);
