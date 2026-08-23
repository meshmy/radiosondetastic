# SPDX-License-Identifier: MIT
#
# Puts the board in the ROM UART bootloader immediately before the upload action runs (not
# before the build -- AddPreAction binds to the "upload" action specifically), so a plain
# `pio run -t upload` works without a manual `dfu` console command first. See AGENTS.md's "Send
# dfu first" section for the protocol this automates and the hazards it's written to avoid.

import time

import serial

Import("env")

CONSOLE_BAUD = 115200  # &usart1 current-speed, boards/graw/dfm17/dfm17.dts -- not a pio setting
DFU_WAIT_S = 7  # 5s warning + 2s margin, AGENTS.md's dfu disconnect protocol


def bootloader_present(port, baud):
    # Same sync-byte handshake stm32flash itself opens with (AN3155): 0x7F, then ACK (0x79) or
    # NACK (0x1F) either mean a bootloader is already listening. Must run at the exact upload
    # baud -- the ROM bootloader autobauds off this first byte and stays locked to it.
    with serial.Serial(port, baud, bytesize=8, parity="E", stopbits=1, timeout=0.5) as ser:
        ser.reset_input_buffer()
        ser.write(b"\x7f")
        return ser.read(1) in (b"\x79", b"\x1f")


def enter_dfu(port):
    with serial.Serial(port, CONSOLE_BAUD, timeout=1) as ser:
        ser.dtr = True
        ser.rts = True
        time.sleep(0.2)
        ser.write(b"dfu\r")
        ser.flush()
    # No serial connection attempts of any kind until this elapses -- risks desyncing the
    # bootloader's autobaud (AGENTS.md).
    time.sleep(DFU_WAIT_S)


def before_upload(source, target, env):
    if env.get("UPLOAD_PROTOCOL", "serial") != "serial":
        return  # stlink/blackmagic/cmsis-dap don't go through the ROM bootloader

    port = env.get("UPLOAD_PORT")
    if not port:
        env.AutodetectUploadPort()
        port = env.get("UPLOAD_PORT")
    if not port:
        print("flash_pre_dfu: no upload port resolved, leaving DFU entry to the normal flow")
        return

    baud = int(env.get("UPLOAD_SPEED", 115200))

    try:
        if bootloader_present(port, baud):
            print("flash_pre_dfu: %s already in ROM bootloader, skipping dfu" % port)
            return
    except serial.SerialException as e:
        print("flash_pre_dfu: bootloader probe on %s failed (%s), trying dfu anyway" % (port, e))

    print("flash_pre_dfu: sending console 'dfu', waiting %ds..." % DFU_WAIT_S)
    try:
        enter_dfu(port)
    except serial.SerialException as e:
        print("flash_pre_dfu: dfu send on %s failed (%s), upload will likely fail" % (port, e))


env.AddPreAction("upload", before_upload)
