# Radiosondetastic

[![CI](https://github.com/meshmy/radiosondetastic/actions/workflows/ci.yml/badge.svg)](https://github.com/meshmy/radiosondetastic/actions/workflows/ci.yml)

> [!NOTE]
> Need a better name&hellip;

Firmware for the [GRAW DFM-17 radiosonde](https://www.graw.de/products/radiosondes/radiosonde-dfm-17).

## Features

- Peripheral support
  - LEDs: error, ok, on (boot health, CLI/TX feedback, power status)
  - Button: Hold >2s to power on/off (see [Button](#button)), hold >10s for reboot-to-bootloader
  - Power: Latch, battery voltage, battery current
  - GNSS (U-Blox MAX-M8C-0-10)
  - Radio (Silicon Labs Si4063)
  - EEPROM (STMicroelectronics M24LR04E-R)
- Firmware
  - Shutdown, reboot-to-bootloader
  - Serial console
  - Codeplug
    - Saved in EEPROM
    - Configurable from console or the [web configurator](#web-configuration)
  - GPS disciplined oscillator
    - Thermal compensation with 3-parameter fixed-point quadratic model, automatically saved to codeplug
  - AFSK &rarr; AX.25 &rarr; APRS (1200 baud)
    - Callsign, SSID & symbol
    - Location
    - Telemetry (internal sensors only, no sensor stalk support)
- [Web configurator](#web-configuration): browser-based (Web Serial) alternative to the console for reading/writing the codeplug, plus reboot and bootloader-mode controls

Sensor stalk support is incomplete - the GPIO are wired up, some test functions are in the codebase and console, but the functionality has not been reverse-engineered.

## Building

1. Clone the repository
2. Open the repository directory in [PlatformIO](https://platformio.org/)
3. Wait for dependencies to resolve and install
4. Build

## Flashing

> [!WARNING]
> If the radiosonde is running factory firmware, you must [unlock it first](#unlocking).

<!-- -->

> [!IMPORTANT]
> If the radiosonde is running other firmware, such as [RS41ng](https://github.com/mikaelnousiainen/RS41ng), you must [put it in bootloader first](#bootloader-mode). If already running Radiosondetastic, PlatformIO automatically reboots the radiosonde into bootloader when uploading.

1. Connect the custom GRAW DFM-17 Custom Mini-USB Cable
2. Upload in PlatformIO (CLI: `pio run -t upload`)

## User Guide

### Button

Controls power and reaches the ROM bootloader, without opening the enclosure or shorting BOOT0.

#### Power On

Hold the button (>2s) until the amber ON LED goes from slow blinking to steadily lit.

#### Power Off

Hold the button (2-10s) until the amber ON LED starts blinking slowly, then release.

#### Enter DFU

Hold the button (>10s) until the amber ON LED blinks rapidly, then release. Board reboots into bootloader (upload new firmware or power cycle to exit).

### Web Configuration

A browser-based alternative to the [manual](#serial-console-configuration) `cfg` commands: [meshmy.github.io/radiosondetastic](https://meshmy.github.io/radiosondetastic/) reads and writes the codeplug over [Web Serial](https://developer.mozilla.org/en-US/docs/Web/API/Web_Serial_API), and can reboot the radiosonde or put it in bootloader mode. Requires a Chromium-based browser (Chrome, Edge) and the [custom Mini-USB cable](#graw-dfm-17-custom-mini-usb-cable).

Source: [`webconfig/`](webconfig/).

### Serial Console Configuration

1. Connect the custom GRAW DFM-17 Custom Mini-USB Cable
2. Connect to the serial port with a terminal emulator e.g. [Tera Term](https://teratermproject.github.io/index-en.html) on Windows
3. `cfg list` (type commands in followed by `Enter`)
4. `cfg set <key> <value>`
5. `cfg save`

### APRS Telemetry Schedule

Position beacons and telemetry (`T#`) reports alternate every half of `interval`; telemetry definition messages (`PARM`/`UNIT`/`EQNS`/`BITS`) rotate one at a time, spaced `telemmetadatainterval` seconds apart, offset so nothing overlaps:

| Packet                                             | Cadence                                             | Config key              |
| -------------------------------------------------- | --------------------------------------------------- | ----------------------- |
| Position/status beacon                             | every `interval`s                                   | `interval`              |
| Telemetry (`T#`) report                            | every `interval`s, offset `interval`/2              | `interval`              |
| Telemetry definition (rotates PARM→UNIT→EQNS→BITS) | every `telemmetadatainterval`s, offset `interval`/4 | `telemmetadatainterval` |

Defaults and minimums are enforced in `codeplug_defaults`/`validate_interval()` in [`src/codeplug.c`](src/codeplug.c), not duplicated here.

A full `PARM`/`UNIT`/`EQNS`/`BITS` rotation is also sent once, immediately, on the very first schedule tick after boot (regardless of `telemmetadatainterval`) — so a receiver never sees a `T#` report before it has the definitions to interpret it.

```text
LOCATION─15s─PARM─15s─T#─30s─LOCATION─30s─T#─ ··· ─LOCATION─15s─UNIT─15s─T#
└───────────────────────── telemmetadatainterval ─────────────────────────┘
```

## Bootloader Mode

1. Prepare the custom Mini-USB cable (but don&rsquo;t connect it yet)
2. Short the 2 pins (BOOT0 pin + 3.3V) in the middle of the radiosonde&rsquo;s programming header e.g. with tweezers
   ![BOOT0 pins](images/dfm-17_boot0.png)
3. Connect the custom Mini-USB cable

> [!TIP]
> The radiosonde must have the BOOT0 pin already shorted high before being powered up; if it is already powered up (LED(s) on) before shorting the pins, it won&rsquo;t enter the bootloader

## Unlocking

The [webconfig tool](webconfig/README.md#unlocking-a-factory-firmware-radio)
automates this procedure with an Unlock button/wizard in Chromium-based
browsers. The steps below are the manual/CLI equivalent, needed on other
browsers or without a Chromium-based browser handy.

The radiosonde must be put in [bootloader mode](#bootloader-mode) first.

- GUI method
  1. Launch [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)
  2. Select UART connection and the correct serial port for your USB-TTL adapter
  3. Read Unprotect (MCU) must also be checked
  4. Click Connect
  5. If connection succeeds, you can disconnect the shorted BOOT0 pins
  6. You can now program the DFM-17 as you like (Read Unprotect (MCU) does not need to be checked for future re-connection attempts)
- CLI methods
  - STM32CubeProg:\
    `STM32_Programmer_CLI -c port=YOUR_COM_PORT_OR_TTY br=115200 -rdu`
  - stm32flash:\
    `stm32flash -k YOUR_COM_PORT_OR_TTY`
  - OpenOCD:\
    `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "init" -c "reset init" -c "stm32f1x unlock 0" -c "reset halt" -c "exit"`

> [!IMPORTANT]
> The [BOOT0 pins](#bootloader-mode) must remain shorted throughout the unlocking procedure as the unprotect command triggers a reset, we want it to re-enter bootloader after.

## Hardware

### GRAW DFM-17 Custom Mini-USB Cable

The GRAW DFM-17&rsquo;s mini-USB port does not actually support native USB. The USB D+ and D- pins are actually wired to TTL serial; a direct USB connection won&rsquo;t enumerate.

A USB-TTL serial adapter (commonly known as an FTDI cable) is required, along with a snipped mini-USB cable that's wired according to this pinout:

| USB Mini-B | Color Code (USB) | Signal |
| :--------: | :--------------: | :----: |
|    +5V     |       Red        |  +5V   |
|   USBD-    |      White       |  TXD   |
|   USBD+    |      Green       |  RXD   |
|    GND     |      Black       |  GND   |
