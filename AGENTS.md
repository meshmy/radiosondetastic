# AGENTS.md

## Flashing

The board flashes over its UART bootloader — `pio run -e dfm17 -t upload`
(protocol `serial` in `boards/dfm17.json`). No ST-Link/SWD is needed or used for
programming; the `debug` section of the board manifest
(`default_tools`/`onboard_tools`: `stlink`) is for OpenOCD-based debugging only,
unrelated to flashing.

### `pio run -t upload` enters DFU automatically

`platformio.ini`'s `extra_scripts = pre:tools/flash_pre_dfu.py` binds an
`env.AddPreAction("upload", ...)` hook that runs immediately before
`stm32flash` (after the build, not before it — it only fires for the upload
action itself). It probes the ROM bootloader's sync-byte handshake at the
configured upload port/baud; if that gets no response, it sends the console
`dfu` command and waits out the mandated disconnect margin (see "Entering DFU
programmatically" for the protocol it implements) before letting the upload
proceed. A plain `pio run -e dfm17 -t upload` now works whether the board is
running the normal application or already sitting in the bootloader — no
manual `dfu` step needed first.

### Upload sometimes needs a retry

Even once the board is actually sitting in the bootloader, `stm32flash`
itself still sometimes fails the first attempt with `Failed to init device`
(with or without `, timeout`) — likely the high upload baud (921600) or a
not-yet-drained buffer on the STM32 side. This has been observed to succeed
cleanly on an immediate plain retry with no other action taken. Just re-run
the same upload command, up to 3 attempts, before treating it as a real
failure. This is safe to do blindly: on a retry, `flash_pre_dfu.py`'s
bootloader probe correctly detects the board is already there and skips
resending `dfu`.

Do not probe or open the serial port through any other tool (`miniterm`,
`STM32CubeProgrammer -info`, etc.) between retries to "check" the port — that's
an extra connection attempt on the same autobaud-sensitive UART bootloader link
and risks wedging it, the same hazard the DFU disconnect protocol below exists
to avoid.

### Entering DFU programmatically

The console `dfu` command (`console_cmd.c`) logs a warning and waits 5s before
jumping to the ROM bootloader (`bootloader_enter_dfu()`, `bootloader.c`) — both
console and bootloader live on the same USART1 pins, so a terminal still
attached when the bootloader takes over can desync its autobaud or wedge it.
`tools/flash_pre_dfu.py` is the reference implementation of the protocol
below; reach for the steps directly only when scripting DFU entry outside the
upload flow (e.g. ad hoc port diagnostics).

1. Send `dfu\r`, watch for the disconnect warning, then close/release the serial
   connection immediately — don't wait for the "entering system bootloader"
   line.
2. Make no serial connection attempts of any kind — not even a failed/aborted
   probe — for 5s + 2s safety margin (7s total) from when the warning was seen.
   This includes the upload tool's own port probing: don't invoke
   `pio run -t upload` (or `STM32_Programmer_CLI`/ `stm32flash` directly)
   until the 7s have elapsed.
3. After the 7s have elapsed, start the flash as normal.

### Scripted console access needs DTR/RTS asserted explicitly

Opening the console port from a plain shell (`stty` + a bash `exec 3<>`
redirect) can leave the line silent — no boot log, no reply to a command sent
into it — even against a correctly-wired, working board, and even though the
port itself is reachable (not busy, not erroring). This looks identical to a
dead board or a bad connection but isn't one: it's DTR/RTS not being asserted
by that open path. Use PlatformIO's bundled pyserial instead
(`<platformio venv>/bin/python3`, e.g. found via `python3 -c "import
platformio, os; print(os.path.dirname(platformio.__file__))"` or just the
`libexec/bin/python3` next to the `pio` binary) and set `ser.dtr = True` /
`ser.rts = True` right after opening, before writing or reading anything.
`pio device monitor` itself won't work from a non-interactive script — it
requires a real interactive terminal on stdin and throws
`termios.error: Operation not supported by device` otherwise.

### Iterative testing: prefer `reset`/`dfu` over power-cycling

The console also has a `reset` command — `sys_reboot(SYS_REBOOT_COLD)`, no
bootloader involved. Use it (autonomously, without asking first) whenever a test
cycle just needs the _running_ firmware back at a clean boot state — no code
change, no reflash. Send `reset\r` and keep the serial connection open; the full
boot log reprints on the same connection in well under a second. None of the DFU
disconnect/wait protocol above applies here, since the reset path never leaves
the application and never touches the ROM bootloader's autobaud.

When new firmware actually needs to be flashed, just run `pio run -t upload`
directly — `flash_pre_dfu.py` handles DFU entry itself now, so there's no
separate manual `dfu` step. Prefer `reset` (for a no-reflash restart) and
`pio run -t upload` (for a reflash) over asking the user to power-cycle or
physically reset the board — they're the way to keep an edit/flash/test loop
running end-to-end without human intervention.

## Logging conventions

Zephyr logging only — no printk/printf. `LOG_MODULE_REGISTER(<name>)` per
`src/*.c`, no second argument, no `CONFIG_APP_*_LOG_LEVEL` Kconfig symbol. Every
module compiles at Zephyr's own default ceiling; this project does not set or
override it. "Explicit level" means the macro chosen at each call site (below),
not the module's compiled ceiling: always call
`LOG_ERR`/`LOG_WRN`/`LOG_INF`/`LOG_DBG` directly — Zephyr has no generic
`LOG(level, ...)` macro, so a bare `LOG(...)` call is always a mistake, never a
valid alternative.

- `LOG_ERR` — Subsystem unusable or operation failed: device not ready,
  transaction error.
- `LOG_WRN` — Degraded but continuing, or operator input error (unknown command,
  usage).
- `LOG_INF` — One-shot lifecycle events and **every console command reply**
  (anything answering something typed at the console). Default ceiling.
- `LOG_DBG` — Autonomous/periodic output emitted at 1 Hz or faster without
  operator action, and per-step init narration. Compiled out by default.

Never demote a command reply below INF — it must not be inhibitable by a level
change. Prefer one INF readiness line per subsystem, with the steps leading to
it at DBG.

No log-level Kconfig value lives in this repo — not `prj.conf`, not per-module.
To see demoted `LOG_DBG` lines temporarily (no tracked file changes), write a
throwaway ini and build against it with `-c`:

```bash
cat > /tmp/dfm17-debug.ini <<'INI'
[env:dfm17]
platform = ststm32
board = dfm17
framework = zephyr
board_build.zephyr.cmake_extra_args =
    -DCONFIG_LOG_DEFAULT_LEVEL=4  # LOG_LEVEL_DBG
INI
pio run -c /tmp/dfm17-debug.ini -e dfm17 -t upload
```

This raises **every** module to DBG at once — there is no per-module verbose
build. Discard the throwaway ini afterward. Adding a module:
`LOG_MODULE_REGISTER(name)`, nothing else.

`CONFIG_LOG_MODE_MINIMAL=y` (was `CONFIG_LOG_MODE_IMMEDIATE=y` until the
2026-08-21 lean-tooling flash reclamation pass) — every call still blocks its caller for the UART TX, and a log
line is still guaranteed on the wire before a fault can swallow it: minimal mode
routes each call through `vprintk()` straight to the same per-byte-blocking
`uart_poll_out()` immediate mode's own backend used, just without immediate
mode's `log_msg`/`log_output` formatting machinery, which was costing real flash
for little value on this single-backend, no-runtime-filtering board. What
changed observably: no more per-line `[hh:mm:ss.mmm,uuu] <lvl> module:` prefix —
just a bare level letter, colon, and space (`I:`, `W:`, `E:`), no module name,
no timestamp. Never log from an ISR; defer to the system workqueue (see
`gps.c`). `CONFIG_CBPRINTF_NANO` + `REDUCED_INTEGRAL` — no 64-bit specifiers
(`%lld`); cast to 32-bit.

## Console command protocol

Every `*_cmd(const char *args)` handler must return `int` (0 = success,
negative = an errno-style code), not `void`. After dispatch,
`console_cmd_work_handler()` (`src/console_cmd.c`) prints a fixed
terminator line — `OK` or `ERR <n>` — so a scripted client (a Python tool,
or a browser WebSerial configuration tool) can tell unambiguously where
one command's response ends and whether it succeeded, without
semantically parsing human-oriented body text. Do not add a
start-of-response marker — a client already knows where its own command
begins, since every character is echoed back by the console UART ISR.

Every line emitted by a background/deferred producer (`gps.c`'s NMEA
handler, `gpsdo.c`'s periodic status, or any other `*_work_handler()` not
triggered by a console command) must be prefixed with `#`. A `*_cmd()`
handler's own response-body lines never get this prefix. This lets a
scripted client treat any `#`-prefixed line as async noise, never counted
toward a command's response — defense-in-depth against a future change
that reintroduces output interleaving (see the invariant below).

Commands are registered, not dispatched by a hand-edited chain: each
command's own `.c` file calls `CONSOLE_CMD_REGISTER(name, handler, help)`
at file scope (`console_cmd.h`), which places a `const struct
console_cmd_entry` into a linker-iterable section via Zephyr's
`STRUCT_SECTION_ITERABLE`. `console_cmd_work_handler()` dispatches by
walking that same table with `STRUCT_SECTION_FOREACH`, and the `help`
command prints it. Adding a command means adding one
`CONSOLE_CMD_REGISTER(...)` line at its definition site — never add a new
branch to `console_cmd_work_handler()`'s dispatch loop, and never
hand-maintain a separate command list anywhere.

Deliberately minimal by design — no structured (JSON/TLV) wire format, no
"quiet mode" suppressing background logs, no start marker, no modal
(exec/configure) command tree. Matches the terminator-line pattern
documented in Memfault's "Building a Tiny CLI Shell for Tiny Firmware"
(<https://interrupt.memfault.com/blog/firmware-shell>).

Config changes (`cfg set`) take effect live, immediately, not gated behind
`cfg save` or a reboot — `codeplug_get()` returns a pointer to the single
in-RAM settings struct that every consumer (`aprs.c`, `afsk.c`,
`si4063.c`) reads fresh each time it needs a value. Do not add a staged
copy or gate RAM mutation behind a commit step.

**Load-bearing invariant, not just a logging-style preference: every log
call must run on the system workqueue, never from ISR context** (already
required by the Logging conventions above) **and logging must stay
synchronous at its call site** (`CONFIG_LOG_MODE_MINIMAL`/
`CONFIG_LOG_MODE_IMMEDIATE`, never a deferred-to-a-log-thread mode). Both
together are why command-response output doesn't interleave with anything
else without the `#` prefix's help — break either one and interleaving
comes back silently.

## Peripheral and GPIO allocation

### 1PPS outranks everything for interrupts

**GPS 1PPS (PB8) has first claim on any interrupt resource it needs.** It is the
project's only external time reference: the GPSDO loop (plan §2.3) measures the
TCXO's error as a few microseconds per second against it, so latency or jitter
added to a PPS edge is measurement error that no amount of downstream filtering
recovers. Nothing else on this board is timing-critical in that sense.

When any peripheral decision — a devicetree node, a driver, an EXTI line, a
timer, a DMA channel — could touch PPS timing, work out the timing implication
_before_ committing to it, and resolve contention in PPS's favour. Everything
else on this board is either human-paced (button), self-clocked (UART), or has
its own hardware timer.

### STM32 EXTI multiplexes by pin number, not by port

This is the trap the board's pinout walks straight into: EXTI line _N_ serves
pin N of exactly one port. **PB8 (1PPS) and PC8 (button) are both pin 8.** Only
one can have an interrupt.

PPS gets line 8. `gpio_keys` in `dfm17.dts` therefore carries `polling-mode`,
which makes Zephyr's `input_gpio_keys.c` poll the button from its existing
`k_work_delayable` on the system workqueue instead — no extra thread, no extra
stack, and unnoticeable against a 3000 ms long-press threshold. `gps.c` checks
the return of `gpio_pin_interrupt_configure_dt()` and logs a warning naming this
cause if the line is ever taken away again; a silently discarded `-EBUSY` there
is precisely how this went unnoticed until PPS was measured (PPS was present on
the wire the whole time and the firmware simply never saw an edge).

Before adding any new GPIO interrupt, check its pin number against the ones
already spoken for:

| Pin no. | Port in use | Owner                                       |
| ------- | ----------- | ------------------------------------------- |
| 8       | **B**       | GPS 1PPS — interrupt, non-negotiable        |
| 8       | C           | User button — polled, must stay polled      |
| 12      | A           | LMV761 comparator OUT (sensor edge capture) |
| 15      | B           | LMV761 second net (sensor diagnostics)      |

Timers and DMA are allocated in plan §2.5; check there before claiming one.

### Reserved: factory calibration in the I2C part

The I2C part at 0x53 is a confirmed **STMicroelectronics M24LR04E-R** (4-Kbit
dual-interface EEPROM/NFC tag; datasheet DocID022208). It ships with GRAW
factory data, including what decode as little-endian IEEE-754 **sensor
calibration coefficients**. It is
irreplaceable — it is specific to this unit's sensor boom, and nothing can
regenerate it.

The writable/read-only ranges are defined in `dfm17.dts` (`i2c1-eeprom-map`):
`factory_partition` carries `read-only` and must never be written;
`codeplug_partition` is the only writable range, erased (0xff) as shipped. Use
that `read-only` property, not a hardcoded address, as the source of truth for
where write guards belong. The part is 512 bytes total, address space wraps at
0x0200; page write is 4 bytes max, write time ≤5 ms (I²C), byte addressing is
16-bit.

**Decision (made, not autonomous): firmware-side address-range checking only —
no hardware sector write-protect.** The part's sector-security bits could lock
the factory region permanently, but that was deliberately not done; every
write path must instead reject writes outside `codeplug_partition` in
software. This is reversible; a hardware sector-lock would not have been.

## Devicetree changes need the build directory cleared

PlatformIO's Zephyr integration **does not re-run the devicetree step when only
the `.dts` changes.** `zephyr.dts` is left stale, the build succeeds, and the
resulting firmware silently carries the _old_ devicetree — a `polling-mode`
property added to `dfm17.dts` did not reach the binary this way, and the symptom
was a peripheral behaving exactly as it had before the fix.

After editing `boards/graw/dfm17/dfm17.dts` (or any binding under
`boards/graw/dfm17/`), `rm -rf .pio/build/dfm17` before building. Confirm the
change landed by grepping the generated tree, not by trusting the build:

```bash
grep -n "<your-property>" .pio/build/dfm17/zephyr/zephyr.dts
```

Plain `.c`/`.h`/`prj.conf` edits rebuild correctly and need none of this.

## Lint and format before considering a change done

This repo uses trunk.io (`.trunk/trunk.yaml`). Run `trunk fmt` on files you
touched, then `trunk check` (or `trunk fmt --all --index`/`trunk check --all
--index` for a full-tree pass) before calling a change finished.

## Upstreaming is not active work

Phase G of the bring-up plan (forking `zephyrproject-rtos/zephyr`,
moving the board directory in-tree, registering the `graw` vendor prefix,
opening a draft PR) has no current plan and no milestone that triggers it —
not "once flight-verified," not "once the APRS goal is feature-complete." Do
not start any Phase G step on your own judgment; wait for explicit
instruction.

Licensing is out of scope for this too: the repo is MIT throughout (see each
file's `SPDX-License-Identifier`) and stays that way. Do not add Apache-2.0
headers to new files or otherwise prepare for Zephyr's licensing requirement
pre-emptively — if upstreaming ever actually starts, the files that need it
get dual-licensed at that time, not before.

What _does_ still apply day to day, independent of whether Phase G ever
happens: write board-support code (peripheral drivers — Phases A-C) the way
an in-tree Zephyr board would be written — the existing HWMv2 layout under
`boards/graw/dfm17/`, ordinary Zephyr driver/devicetree idioms, no
project-specific shortcuts baked into that layer — and keep it lint/format
clean per the section above. This is about not making future upstreaming
_harder_ through everyday drift, not about doing upstreaming prep work now.

## Callsign during bring-up

Use `NOCALL` (`cfg set callsign NOCALL`, or `cfg defaults`) as the codeplug's
stored callsign for all bring-up/bench testing — never a real or
plausible-looking callsign. `NOCALL` is also the compiled default
(`codeplug.c`), so a bare `cfg defaults` + `cfg save` resets it along with every
other configuration key.
