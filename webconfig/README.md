# DFM17 web configuration tool

A single static page (`index.html`) that connects to a DFM17 board over Web
Serial, reads/writes its codeplug (`cfg` console command), and can reset or
DFU the radio. No build step.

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

## Keeping the codeplug form in sync with firmware

`cfg-schema.js` is generated from `src/codeplug.c` by
`tools/gen_webconfig_schema.py` — never edit it by hand. `trunk check`
already fails if it's stale relative to `codeplug.c` (see
`.trunk/trunk.yaml`'s `webconfig-schema-sync` linter); to fix, regenerate
it:

```sh
python3 tools/gen_webconfig_schema.py
```
