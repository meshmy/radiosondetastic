/* SPDX-License-Identifier: MIT */

#pragma once

/* Deinitializes clocks/interrupts and jumps to ST's AN2606 system-memory bootloader at
 * 0x1FFFF000 (STM32F100 Value Line, USART1-only). Never returns. */
void bootloader_enter_dfu(void);

/* Polls USART1 SR.TC (bounded) so the console's last queued byte is confirmed off the wire.
 * LOG_INF/LOG_WRN only block on TXE (ready for next byte), not TC (byte fully shifted out), so
 * a log call can return before its last byte has actually left the UART -- call this
 * immediately before any teardown that could corrupt or silence USART1 (RCC reset, GPIO
 * reset, sys_reboot()). */
void bootloader_drain_console_tx(void);
