cmake_minimum_required(VERSION 3.20.0)

# Points Zephyr's board discovery at ../boards/graw/dfm17/ (HWMv2 layout:
# board.yml, Kconfig.dfm17, dfm17.dts, ...), the same layout a real
# zephyrproject-rtos/zephyr board PR uses, so the directory can be dropped
# into a fork later with minimal changes.
set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

include($ENV{ZEPHYR_BASE}/cmake/app/boilerplate.cmake NO_POLICY_SCOPE)
project(dfm17)

# Backs console_cmd.h's self-registered console command table (STRUCT_SECTION_ITERABLE/FOREACH
# over `struct console_cmd_entry`) -- the standard out-of-tree pattern for adding a new iterable
# ROM section type, confirmed against zephyr/samples/net/prometheus/ in this project's Zephyr
# framework version.
zephyr_linker_sources(SECTIONS sections-rom.ld)

FILE(GLOB_RECURSE app_sources ../src/*.c*)
target_sources(app PRIVATE ${app_sources})
