# DFM17 web configuration tool

A single static page (`index.html`) that connects to a DFM17 board over Web
Serial, reads/writes its codeplug (`cfg` console command), can reboot the
radio, and can flash a firmware `.bin` onto it. No build step.

## Requirements

- **A Chromium-based browser** (Chrome, Edge) — Web Serial is not
  implemented in Firefox or Safari. The page shows a notice and disables the
  Connect button if unsupported.
- **Git submodules checked out.** This folder's CSS (`vendor/pico/`) is a
  git submodule, not vendored inline. If you cloned this repo without
  `--recurse-submodules`, run:

  ```sh
  git submodule update --init
  ```

  before opening `index.html` — otherwise the stylesheet link 404s and the
  page renders unstyled. (A future GitHub Pages workflow publishing this
  folder needs the same thing: its checkout step must set
  `submodules: true`/`recursive`.)

## Usage

Open `index.html` directly (`file://` works) or serve the folder with any
static file server, then click Connect and pick the board's USB-serial port.

## Flashing firmware

Click "🔥 Flash firmware" and pick a `.bin` — e.g. one attached to a
[GitHub release](https://github.com/meshmy/radiosondetastic/releases), or a
local `pio run -e dfm17` build output. This drives the same
probe-bootloader / trigger-DFU / flash procedure as `tools/flash_pre_dfu.py`
and `AGENTS.md`'s "Entering DFU programmatically", implemented in
`an3155.js` (the STM32 ROM bootloader's AN3155 USART protocol, ported from
[Gamadril/stm-serial-flasher](https://github.com/Gamadril/stm-serial-flasher),
MIT). Works whether or not the tool is currently connected to the console.
If flashing fails partway, click the button again — the radio will still be
in the bootloader, and it's safe to erase and rewrite from scratch.

## Unlocking a factory-firmware radio

Factory GRAW firmware ships with readout protection (RDP) enabled, which the
bootloader refuses to flash over until it's removed. Click the unlock button
and the wizard walks through it: short the BOOT0 pins on the programming
header, connect the cable, then click "Read unprotect". This sends the
AN3155 Readout Unprotect command (also implemented in `an3155.js`), which
mass-erases flash as a side effect and triggers a reset — the wizard reopens
the port and re-syncs afterward to confirm the radio came back up live in
the bootloader before reporting success. See the root `README.md`'s
"Unlocking" section for the equivalent manual procedure (STM32CubeProgrammer
/ `stm32flash` / OpenOCD), needed on non-Chromium browsers.

## Keeping the codeplug form in sync with firmware

`cfg-schema.js` is generated from `src/codeplug.c` by
`tools/gen_webconfig_schema.py` — never edit it by hand. `trunk check`
already fails if it's stale relative to `codeplug.c` (see
`.trunk/trunk.yaml`'s `webconfig-schema-sync` linter); to fix, regenerate
it:

```sh
python3 tools/gen_webconfig_schema.py
```
