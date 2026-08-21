#include <zephyr/linker/iterable_sections.h>

/* Backs console_cmd.h's CONSOLE_CMD_REGISTER()/STRUCT_SECTION_FOREACH() -- the self-registered
 * console command table (AGENTS.md, "Console command protocol"). */
ITERABLE_SECTION_ROM(console_cmd_entry, Z_LINK_ITERABLE_SUBALIGN)
