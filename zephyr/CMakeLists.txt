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

# Firmware version string for console_cmd.c's "info" command / boot banner (AGENTS.md, webconfig
# plan): prefer an exact tag; otherwise <branch>-<shortsha>[-dirty] instead of a bare hash, since
# this repo has no tags yet and a bare hash alone gives no branch context.
set(APP_REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# PlatformIO's Zephyr build runs CMake with a PATH restricted to its own toolchain packages
# (dtc/ninja/gperf only, confirmed via $ENV{PATH} here) -- plain "git" in execute_process() below
# fails with ENOENT, not a git error. find_program()'s implicit default search dirs don't cover
# this either, so HINTS lists common install locations explicitly (git itself is always found
# fine outside this sandboxed build, e.g. plain `git --version` from a shell).
find_program(APP_GIT_EXECUTABLE NAMES git
    HINTS /usr/bin /opt/homebrew/bin /usr/local/bin /Library/Developer/CommandLineTools/usr/bin)
if(NOT APP_GIT_EXECUTABLE)
    set(APP_GIT_EXECUTABLE git) # fall back to plain "git" so the execute_process() calls below
                                # still degrade to the "unknown" fallback instead of a hard error
endif()

execute_process(
    COMMAND ${APP_GIT_EXECUTABLE} describe --tags --exact-match
    WORKING_DIRECTORY ${APP_REPO_ROOT}
    OUTPUT_VARIABLE APP_GIT_TAG
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE APP_GIT_TAG_RESULT
    ERROR_QUIET
)

if(APP_GIT_TAG_RESULT EQUAL 0)
    set(APP_GIT_VERSION ${APP_GIT_TAG})
else()
    execute_process(
        COMMAND ${APP_GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
        WORKING_DIRECTORY ${APP_REPO_ROOT}
        OUTPUT_VARIABLE APP_GIT_BRANCH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND ${APP_GIT_EXECUTABLE} describe --always --dirty
        WORKING_DIRECTORY ${APP_REPO_ROOT}
        OUTPUT_VARIABLE APP_GIT_SHA
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(APP_GIT_BRANCH AND NOT APP_GIT_BRANCH STREQUAL "HEAD")
        set(APP_GIT_VERSION "${APP_GIT_BRANCH}-${APP_GIT_SHA}")
    else()
        # Detached HEAD (e.g. a CI checkout of a specific commit) -- rev-parse's "HEAD" isn't a
        # real branch name, so fall back to the bare sha rather than emitting "HEAD-<sha>".
        set(APP_GIT_VERSION ${APP_GIT_SHA})
    endif()
endif()

if(NOT APP_GIT_VERSION)
    set(APP_GIT_VERSION "unknown")
endif()

target_compile_definitions(app PRIVATE APP_GIT_VERSION="${APP_GIT_VERSION}")

# "Make" for console_cmd.c's "info" command: board.yml's own "vendor:" field (BOARD_DIR is set
# by Zephyr's board-discovery machinery, boards.cmake, by this point) -- not a Kconfig symbol
# (board.yml isn't exposed to C otherwise), and not hand-duplicated as a literal in C either.
set(APP_BOARD_VENDOR "unknown")
if(DEFINED BOARD_DIR AND EXISTS ${BOARD_DIR}/board.yml)
    file(STRINGS ${BOARD_DIR}/board.yml APP_BOARD_YML_VENDOR_LINES REGEX "^[ \t]*vendor:")
    if(APP_BOARD_YML_VENDOR_LINES)
        list(GET APP_BOARD_YML_VENDOR_LINES 0 APP_BOARD_YML_VENDOR_LINE)
        string(REGEX REPLACE "^[ \t]*vendor:[ \t]*" "" APP_BOARD_VENDOR "${APP_BOARD_YML_VENDOR_LINE}")
        string(STRIP "${APP_BOARD_VENDOR}" APP_BOARD_VENDOR)
    endif()
endif()

target_compile_definitions(app PRIVATE APP_BOARD_VENDOR="${APP_BOARD_VENDOR}")
