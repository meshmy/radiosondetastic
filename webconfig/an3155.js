// SPDX-License-Identifier: MIT
//
// STM32 AN3155 USART bootloader protocol client for the Web Serial API.
//
// Protocol framing (sync byte, command/checksum layout, GET/erase/write/go byte
// sequences) ported from Gamadril/stm-serial-flasher (MIT), src/api/STMapi.js:
// https://github.com/Gamadril/stm-serial-flasher
//
// Trimmed to only what this board's bootloader needs: no BOOT0/NRST pin toggling (BOOT0
// stays a manual physical step for factory-locked radios -- Web Serial has no control
// over it -- and this board's own firmware enters the bootloader via the console "dfu"
// command instead), no STM8 support. The GET response parsing is reimplemented from the
// AN3155 spec directly rather than ported, using a buffered byte reader that doesn't
// depend on how the browser happens to chunk incoming bytes (the ported library's own GET
// parsing branches on that and admits uncertainty about it).

(function () {
  "use strict";

  const SYNC = 0x7f;
  const ACK = 0x79;
  const NACK = 0x1f;

  const CMD_GET = 0x00;
  const CMD_GO = 0x21;
  const CMD_WRITE = 0x31;
  const CMD_ERASE = 0x43;
  const CMD_EXTENDED_ERASE = 0x44;
  const CMD_READOUT_UNPROTECT = 0x92;

  const WRITE_BLOCK_SIZE = 256; // AN3155 max, must be a multiple of 4

  function sleep(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  function xor(bytes) {
    let result = 0;
    for (const b of bytes) result ^= b;
    return result;
  }

  function cmdFrame(cmd) {
    return new Uint8Array([cmd, 0xff ^ cmd]);
  }

  function addressFrame(address) {
    const bytes = [
      (address >>> 24) & 0xff,
      (address >>> 16) & 0xff,
      (address >>> 8) & 0xff,
      address & 0xff,
    ];
    bytes.push(xor(bytes));
    return new Uint8Array(bytes);
  }

  // Buffers raw bytes off a ReadableStreamDefaultReader<Uint8Array> with per-call
  // timeouts. Never issues a second reader.read() while one is still outstanding --
  // instead re-races the same pending read on a retry, so no bytes are ever dropped
  // between a timed-out wait and the next one.
  class ByteReader {
    constructor(reader) {
      this.reader = reader;
      this.queue = [];
      this.pendingRead = null;
    }

    _nextRead() {
      if (!this.pendingRead) {
        this.pendingRead = this.reader.read().then((result) => {
          this.pendingRead = null;
          return result;
        });
      }
      return this.pendingRead;
    }

    async readBytes(n, timeoutMs) {
      const deadline = Date.now() + timeoutMs;
      while (this.queue.length < n) {
        const remaining = deadline - Date.now();
        if (remaining <= 0) throw new Error("timed out waiting for a response");
        let timer;
        const timeout = new Promise((_, reject) => {
          timer = setTimeout(
            () => reject(new Error("timed out waiting for a response")),
            remaining,
          );
        });
        let result;
        try {
          result = await Promise.race([this._nextRead(), timeout]);
        } finally {
          clearTimeout(timer);
        }
        if (result.done)
          throw new Error("port closed while waiting for a response");
        for (const b of result.value) this.queue.push(b);
      }
      const out = this.queue.slice(0, n);
      this.queue.splice(0, n);
      return out;
    }

    async readByte(timeoutMs) {
      return (await this.readBytes(1, timeoutMs))[0];
    }
  }

  class AN3155Client {
    constructor(reader, writer) {
      this.byteReader = new ByteReader(reader);
      this.writer = writer;
      this.commands = [];
    }

    async write(bytes) {
      await this.writer.write(
        bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes),
      );
    }

    // Discards whatever is already sitting in the OS-level receive buffer -- stale
    // boot-log bytes, or framing noise from the baud/parity switch -- before starting a
    // protocol exchange. Without this, a leftover byte gets consumed as if it were the
    // bootloader's response to our first command, desyncing everything after it.
    // Mirrors pyserial's reset_input_buffer() in
    // tools/flash_pre_dfu.py::bootloader_present().
    async flushInput(idleTimeoutMs = 100) {
      this.byteReader.queue = [];
      for (;;) {
        try {
          await this.byteReader.readBytes(1, idleTimeoutMs);
        } catch (e) {
          return; // no more buffered bytes arriving -- assume drained
        }
      }
    }

    async expectAck(timeoutMs) {
      const b = await this.byteReader.readByte(timeoutMs);
      if (b === ACK) return;
      if (b === NACK) throw new Error("device NACKed");
      throw new Error("unexpected response byte 0x" + b.toString(16));
    }

    // Single sync attempt -- never throws, returns whether a bootloader answered.
    async probe(timeoutMs) {
      try {
        await this.write([SYNC]);
        const b = await this.byteReader.readByte(timeoutMs);
        return b === ACK || b === NACK;
      } catch (e) {
        return false;
      }
    }

    // Retries the sync handshake -- reopening the port right at the DFU disconnect
    // margin's boundary can still race the bootloader's autobaud lock-on.
    async sync(attempts, timeoutMs) {
      for (let i = 0; i < attempts; i++) {
        if (await this.probe(timeoutMs)) return;
        await sleep(300);
      }
      throw new Error("bootloader did not respond to sync");
    }

    async get() {
      await this.write(cmdFrame(CMD_GET));
      await this.expectAck(2000);
      const n = await this.byteReader.readByte(2000); // command byte count that follows the version byte
      const version = await this.byteReader.readByte(2000);
      const commands = await this.byteReader.readBytes(n, 2000);
      await this.expectAck(2000);
      this.commands = commands;
      return { blVersion: (version >> 4) + "." + (version & 0x0f), commands };
    }

    // STM32F100 medium-density uses the plain Erase command (0x43); Extended Erase
    // (0x44) is only used by newer families. Pick whichever GET actually reported
    // rather than hardcoding, since availability varies by product line.
    async eraseGlobal() {
      if (this.commands.includes(CMD_ERASE)) {
        await this.write(cmdFrame(CMD_ERASE));
        await this.expectAck(2000);
        await this.write([0xff, 0x00]);
        await this.expectAck(30000); // mass erase can take several seconds
      } else if (this.commands.includes(CMD_EXTENDED_ERASE)) {
        await this.write(cmdFrame(CMD_EXTENDED_ERASE));
        await this.expectAck(2000);
        await this.write([0xff, 0xff, 0x00]);
        await this.expectAck(30000);
      } else {
        throw new Error("bootloader reports no erase command");
      }
    }

    // Removes readout protection (RDP), mass-erasing flash as an inseparable side effect
    // (RDP1 -> RDP0 always wipes flash on this chip). No plain/extended variant to choose
    // between here, unlike eraseGlobal() -- Readout Unprotect is a single command across
    // AN3155 bootloader versions. The bootloader ACKs the command, then ACKs again once
    // the erase completes, then resets internally -- that reset happens on the MCU side
    // regardless of what the host does, so the caller's reader/writer/serialPort go stale
    // right after this returns and must be closed and reopened to talk to the bootloader
    // again (mirrors the AN3155 spec and stm32flash's -k implementation).
    async readoutUnprotect() {
      await this.write(cmdFrame(CMD_READOUT_UNPROTECT));
      await this.expectAck(2000);
      await this.expectAck(30000); // mass erase, same order as eraseGlobal()
    }

    async writeMemoryBlock(address, data) {
      await this.write(cmdFrame(CMD_WRITE));
      await this.expectAck(2000);
      await this.write(addressFrame(address));
      await this.expectAck(2000);
      const frame = new Uint8Array(data.length + 2);
      frame[0] = data.length - 1;
      frame.set(data, 1);
      frame[frame.length - 1] = xor(data) ^ (data.length - 1);
      await this.write(frame);
      await this.expectAck(5000);
    }

    // Writes `bytes` to flash starting at `address`, splitting into <=256-byte pages
    // (padded to a multiple of 4 with 0xFF, matching erased-flash value). Retries each
    // page a bounded number of times before giving up.
    async writeMemory(address, bytes, { onProgress, attempts = 3 } = {}) {
      const totalBlocks = Math.ceil(bytes.length / WRITE_BLOCK_SIZE);
      for (let i = 0; i < totalBlocks; i++) {
        const start = i * WRITE_BLOCK_SIZE;
        let block = bytes.subarray(start, start + WRITE_BLOCK_SIZE);
        if (block.length % 4 !== 0) {
          const padded = new Uint8Array(
            block.length + (4 - (block.length % 4)),
          );
          padded.set(block);
          padded.fill(0xff, block.length);
          block = padded;
        }
        let lastErr;
        let ok = false;
        for (let attempt = 0; attempt < attempts; attempt++) {
          try {
            await this.writeMemoryBlock(address + start, block);
            ok = true;
            break;
          } catch (e) {
            lastErr = e;
            await sleep(200);
          }
        }
        if (!ok) {
          throw new Error(
            "write failed at 0x" +
              (address + start).toString(16) +
              ": " +
              lastErr.message,
          );
        }
        if (onProgress) onProgress(i + 1, totalBlocks);
      }
    }

    async go(address) {
      await this.write(cmdFrame(CMD_GO));
      await this.expectAck(2000);
      await this.write(addressFrame(address));
      await this.expectAck(2000);
    }
  }

  window.AN3155 = { Client: AN3155Client, sleep };
})();
