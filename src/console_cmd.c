// SPDX-License-Identifier: MIT

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/ring_buffer.h>

#include "console_cmd.h"
#include "drivers/bootloader.h"
#include "drivers/i2c_eeprom.h"
#include "drivers/leds.h"
#include "drivers/power.h"

LOG_MODULE_REGISTER(console_cmd);

#ifndef APP_GIT_VERSION
#define APP_GIT_VERSION "unknown"
#endif

#ifndef APP_BOARD_VENDOR
#define APP_BOARD_VENDOR "unknown"
#endif

void console_cmd_print_info(void)
{
	// APP_BOARD_VENDOR comes from board.yml's "vendor:" field (zephyr/CMakeLists.txt) --
	// board.yml isn't otherwise exposed to C, but this way it isn't hand-duplicated either.
	LOG_INF("make: %s", APP_BOARD_VENDOR);
	LOG_INF("board: %s", CONFIG_BOARD);
	LOG_INF("firmware: %s", APP_GIT_VERSION);
	// The sonde's factory-programmed serial, in both printed forms (i2c_eeprom.h) -- not the
	// STM32's own silicon UID. Only valid once i2c_eeprom_init() has read them (main.c calls
	// this after that, not before).
	LOG_INF("serial: %s", i2c_eeprom_sonde_serial());
	LOG_INF("serial_ext: %s", i2c_eeprom_sonde_serial_ext());
}

static int cmd_info(const char *args)
{
	ARG_UNUSED(args);

	console_cmd_print_info();
	return 0;
}

CONSOLE_CMD_REGISTER(info, cmd_info, "show firmware/board/serial info");

const char *console_args_trim(const char *args)
{
	if (args == NULL) {
		args = "";
	}
	while (*args == ' ') {
		args++;
	}
	return args;
}

/* Tiny custom line-parser -- deliberately not Zephyr's shell subsystem (tried and reverted for
 * RAM budget, dfm17_defconfig). Mirrors gps.c's ISR->line-buffer->workqueue pattern. */
#define CONSOLE_CMD_LINE_MAX 48

static const struct device *const console_uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static char console_rx_line[CONSOLE_CMD_LINE_MAX];
static size_t console_rx_len;
static uint8_t console_last_term;

/* Echo bytes queued here from the RX ISR (non-blocking) and drained via uart_poll_out on the
 * workqueue -- never blocked on TX from ISR context */
RING_BUF_DECLARE(console_echo_rb, 64);

static void console_echo_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint8_t c;

	while (ring_buf_get(&console_echo_rb, &c, 1) == 1) {
		uart_poll_out(console_uart, c);
	}
}

static K_WORK_DEFINE(console_echo_work, console_echo_work_handler);

/* Set for the duration of a *_cmd() handler's call, cleared right after -- see
 * console_cmd_is_background()'s doc comment (console_cmd.h) for what this decides. */
static bool console_cmd_dispatching;

bool console_cmd_is_background(void)
{
	return !console_cmd_dispatching;
}

static int cmd_dfu(const char *args)
{
	ARG_UNUSED(args);

	LOG_WRN("console: 'dfu' command received -- disconnect your serial terminal now "
		"to avoid the bootloader getting stuck; entering system bootloader in 5s");
	k_sleep(K_SECONDS(5));
	bootloader_enter_dfu();
	return 0;
}

CONSOLE_CMD_REGISTER(dfu, cmd_dfu, "enter the system bootloader (DFU)");

static int cmd_reset(const char *args)
{
	ARG_UNUSED(args);

	LOG_INF("console: 'reset' command received -- rebooting");

	power_request_fast_reboot();
	bootloader_drain_console_tx();
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

CONSOLE_CMD_REGISTER(reset, cmd_reset, "reboot the system");

static int cmd_help(const char *args)
{
	ARG_UNUSED(args);

	STRUCT_SECTION_FOREACH(console_cmd_entry, e) {
		LOG_INF("%s — %s", e->name, e->help);
	}
	return 0;
}

CONSOLE_CMD_REGISTER(help, cmd_help, "list available commands");

struct console_cmd_work_item {
	struct k_work work;
	char line[CONSOLE_CMD_LINE_MAX];
};

static void console_cmd_work_handler(struct k_work *work)
{
	struct console_cmd_work_item *item = CONTAINER_OF(work, struct console_cmd_work_item, work);
	const struct console_cmd_entry *matched = NULL;

	STRUCT_SECTION_FOREACH(console_cmd_entry, e) {
		size_t name_len = strlen(e->name);

		if (strncmp(item->line, e->name, name_len) == 0 &&
		    (item->line[name_len] == '\0' || item->line[name_len] == ' ')) {
			matched = e;
			break;
		}
	}

	if (matched == NULL) {
		LOG_WRN("console: unknown command '%s'", item->line);
		printk("ERR %d\n", -ENOENT);
		leds_flash(LED_ERROR);
		return;
	}

	int ret;

	console_cmd_dispatching = true;
	ret = matched->handler(item->line + strlen(matched->name));
	console_cmd_dispatching = false;

	if (ret == 0) {
		printk("OK\n");
		leds_flash(LED_OK);
	} else {
		printk("ERR %d\n", ret);
		leds_flash(LED_ERROR);
	}
}

static struct console_cmd_work_item console_cmd_work = {
	.work = Z_WORK_INITIALIZER(console_cmd_work_handler),
};

static void console_cmd_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
		return;
	}

	uint8_t c;

	while (uart_fifo_read(dev, &c, 1) == 1) {
		bool is_term = (c == '\r' || c == '\n');
		/* Widened from lowercase-alnum-only to printable ASCII for "cfg set" callsigns/APRS
		 * symbol punctuation; DEL/control chars still excluded */
		bool is_valid = is_term || (c >= 0x20 && c <= 0x7e);

		if (!is_valid) {
			continue;
		}

		bool suppress_echo = is_term && console_last_term && console_last_term != c;

		console_last_term = is_term ? c : 0;

		if (!suppress_echo) {
			if (is_term) {
				uint8_t crlf[2] = {'\r', '\n'};

				ring_buf_put(&console_echo_rb, crlf, 2);
			} else {
				ring_buf_put(&console_echo_rb, &c, 1);
			}
			k_work_submit(&console_echo_work);
		}

		if (is_term || console_rx_len >= CONSOLE_CMD_LINE_MAX - 1) {
			if (console_rx_len > 0) {
				console_rx_line[console_rx_len] = '\0';
				if (!k_work_is_pending(&console_cmd_work.work)) {
					memcpy(console_cmd_work.line, console_rx_line,
					       console_rx_len + 1);
					k_work_submit(&console_cmd_work.work);
				}
				console_rx_len = 0;
			}
		} else {
			console_rx_line[console_rx_len++] = c;
		}
	}
}

void console_cmd_init(void)
{
	if (!device_is_ready(console_uart)) {
		LOG_ERR("console UART not ready");
		leds_report_boot_error();
		return;
	}

	uart_irq_callback_set(console_uart, console_cmd_uart_isr);
	uart_irq_rx_enable(console_uart);
	LOG_INF("console command reader ready -- type 'help' for a list of commands");
}
