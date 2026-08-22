/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>

#include <zephyr/sys/iterable_sections.h>

void console_cmd_init(void);

/* Prints board/firmware-version/serial-number as plain LOG_INF lines -- shared by the boot
 * banner (main.c) and the "info" console command (console_cmd.c) so they can't drift apart. */
void console_cmd_print_info(void);

/* Skips leading spaces; NULL in yields "" out. Shared by every console
 * command handler's args parsing. */
const char *console_args_trim(const char *args);

/* True outside a *_cmd() handler's own call chain -- a background/deferred producer. See
 * AGENTS.md's "Console command protocol" and the plan doc's §2.9 for the full rationale. */
bool console_cmd_is_background(void);

/* One registered console command; see CONSOLE_CMD_REGISTER and the plan doc's §2.9. */
struct console_cmd_entry {
	const char *name;
	int (*handler)(const char *args);
	const char *help;
};

// Registers a console command at its own definition site -- see the plan doc's §2.9
#define CONSOLE_CMD_REGISTER(_name, _handler, _help)                                               \
	const STRUCT_SECTION_ITERABLE(console_cmd_entry, _console_cmd_##_name) = {                 \
		.name = #_name,                                                                    \
		.handler = (_handler),                                                             \
		.help = (_help),                                                                   \
	}
