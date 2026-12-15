#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""driver/aic15d4.c against the emulated firmware: the driver, built for the host with tests/driver/shim.h,
reaches the chip of radio_emu.Radio through callbacks, and the test runs the firmware's main loop and the
driver's poller in turn. It checks that the driver

- applies live.aicp to a chip without the patch, reading back no more than the firmware sends at once;
- hooks the radio and hands out INFO first;
- holds a second request of a kind until the radio has applied the first;
- passes on a received frame, a transmit's completion and an energy scan's result, each cut to its length;
- unhooks the radio and stops reception on close.

    test_driver.py OUT_DIR
"""
import ctypes as C
import errno
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ieee802154 as phy  # noqa: E402
import mailbox  # noqa: E402
import radio_emu  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
RECEIVING = 0x15BA18
RFTEST_SET_RX, RFTEST_SET_RXSTOP, RFTEST_RDWR_DRVIBIT = 3, 5, 23
READ_MAX = 120
POLL_CYCLES = 160_000  # the driver's 1 ms
INFO, CONFIG, TX, TX_DONE, RX, SCAN, SCAN_DONE = 1, 2, 4, 5, 6, 7, 8
CHANNEL, PAN, SHORT = 15, 0xE564, 0x1234
EXT = bytes(range(0x80, 0x88))

RD = C.CFUNCTYPE(C.c_int, C.c_uint32, C.c_uint32, C.c_void_p)
WR = C.CFUNCTYPE(C.c_int, C.c_uint32, C.c_uint32, C.c_void_p)
RF = C.CFUNCTYPE(C.c_int, C.c_uint32, C.c_uint32, C.POINTER(C.c_uint8), C.POINTER(C.c_uint32))


def build(lib):
    subprocess.run(["cc", "-shared", "-fPIC", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Werror",
                    "-D__KERNEL__", "-I", REPO / "tests/driver", "-I", REPO / "driver", "-I", REPO / "include",
                    "-o", lib, REPO / "tests/driver/shim.c", REPO / "driver/aic15d4.c"], check=True)
    return C.CDLL(str(lib))


def record(t, body):
    body = bytes(body)
    return struct.pack("<BBH", t, 0, len(body)) + body


class Bench:
    def __init__(self, out, lib):
        self.out = out
        live = (out / "live.aicp").read_bytes()
        nhooks, = struct.unpack_from("<I", live, 4)
        self.hooks = [struct.unpack_from("<III", live, 8 + 12 * i) for i in range(nhooks)]
        self.code_addr, nwords = struct.unpack_from("<II", live, 8 + 12 * nhooks)
        self.code = live[16 + 12 * nhooks:]
        assert len(self.code) == 4 * nwords

        self.r = radio_emu.Radio(out, np.zeros(0, dtype=np.uint32))
        chip = self.r.chip
        self.main_loop_call = chip.read(radio_emu.sym_addr(out, "main_loop_call") & ~1, 4)
        # The chip as the firmware loader leaves it: no patch, no reception.
        chip.write(self.code_addr, bytes(len(self.code)))
        for addr, old, _ in self.hooks:
            chip.write(addr, struct.pack("<I", old))
        chip.write(RECEIVING, b"\x00")

        self.max_read = 0
        self._rd, self._wr, self._rf = RD(self.read), WR(self.write), RF(self.rftest)
        self.lib = lib
        lib.shim_read.restype = lib.shim_write.restype = C.c_long
        self._patch = C.create_string_buffer(str(out / "live.aicp").encode())  # the driver keeps the pointer
        lib.shim_init(self._rd, self._wr, self._rf, self._patch)

    def read(self, addr, n, out):
        C.memmove(out, self.r.chip.read(addr, n), n)
        return 0

    def write(self, addr, n, data):
        self.r.chip.write(addr, C.string_at(data, n))
        return 0

    def rftest(self, cmd, argc, argv, result):
        chip = self.r.chip
        args = bytes(argv[i] for i in range(argc))
        if cmd == RFTEST_SET_RX:
            chip.write(RECEIVING, b"\x01")
        elif cmd == RFTEST_SET_RXSTOP:
            chip.write(RECEIVING, b"\x00")
        elif cmd == RFTEST_RDWR_DRVIBIT and args[:1] == b"\x01":
            addr, old, _ = self.hooks[0]
            if struct.unpack("<I", chip.read(addr, 4))[0] == old:
                return 0  # the vendor's handler: a read of nothing
            chip.write(radio_emu.REQ, struct.pack("<II", cmd, argc) + args + bytes(30 - argc))
            chip.call(self.r.syms["radio_cmd"] | 1, radio_emu.REQ, radio_emu.REPLY)
            for i, w in enumerate(struct.unpack("<4I", chip.read(radio_emu.REPLY, 16))):
                result[i] = w
        else:
            raise RuntimeError(f"RF-test command {cmd} {args.hex()} the driver should not send")
        return 0

    def run(self, cycles, until=None):
        """Run the main loop, polling every POLL_CYCLES, until `cycles` pass or until() holds."""
        end = self.r.chip.cycles + cycles
        next_poll = self.r.chip.cycles
        while self.r.chip.cycles < end and not (until and until()):
            self.r.idle()
            if self.r.chip.cycles >= next_poll:
                self.lib.shim_poll()
                next_poll += POLL_CYCLES

    def take(self):
        """The next record (type, body), or None."""
        buf = C.create_string_buffer(512)
        n = self.lib.shim_read(buf, 512)
        if n == -errno.EAGAIN:
            return None
        if n < 0:
            raise RuntimeError(f"read: {n}")
        t, _, ln = struct.unpack_from("<BBH", buf.raw)
        if ln != n - 4:
            raise RuntimeError(f"record of {n} bytes says {ln}")
        return t, buf.raw[4:n]

    def put(self, t, body):
        return self.lib.shim_write(record(t, body), len(record(t, body)))


def main():
    out = Path(sys.argv[1])
    mailbox.check()
    fail = []
    with tempfile.TemporaryDirectory() as d:
        b = Bench(out, build(Path(d) / "libaic15d4.so"))
        chip, lib = b.r.chip, b.lib

        err = lib.shim_open(1)
        if err:
            sys.exit(f"open: {err}")
        text = radio_emu.aicpatch.elf(out / "patch.elf")[0][0]  # .text: what running the radio leaves alone
        if chip.read(text[0], len(text[1])) != text[1]:
            fail.append("patch code not in chip RAM")
        if lib.shim_max_read() > READ_MAX:
            fail.append(f"a block read of {lib.shim_max_read()} bytes")
        if chip.read(RECEIVING, 1) != b"\x01":
            fail.append("reception not started")
        print(f"open: patch applied ({len(b.code)} bytes), largest read {lib.shim_max_read()} bytes")

        t, body = b.take()
        eui, sens = body[:8], struct.unpack_from("<b", body, 8)[0]
        print(f"INFO: eui64 {eui.hex()} sensitivity {sens} dBm")
        if t != INFO or eui != bytes.fromhex("880033fffe123456") or sens != -85:
            fail.append("INFO")

        cfg = mailbox.Config(channel=CHANNEL, rx_on=1, pan_id=PAN, short_addr=SHORT, cca_threshold_dbm=-75)
        cfg.ext_addr[:] = list(EXT)
        if b.put(CONFIG, cfg) != C.sizeof(cfg) + 4:
            fail.append("CONFIG refused")
        second = b.put(CONFIG, cfg)
        b.run(3 * POLL_CYCLES, until=lambda: b.r.read().config_ack == b.r.read().config_seq)
        b.lib.shim_poll()
        third = b.put(CONFIG, cfg)
        print(f"CONFIG: second write before the radio applied the first {second}, after {third}")
        if second != -errno.EAGAIN or third != C.sizeof(cfg) + 4:
            fail.append("CONFIG handshake")

        if_hz = ((2405 + 5 * (CHANNEL - 11)) - b.r.tuned[-1]) * 1e6
        psdu = bytes([0x41, 0x88, 0x07, PAN & 0xFF, PAN >> 8, SHORT & 0xFF, SHORT >> 8, 0x34, 0x12]) + b"for us"
        frame = phy.ppdu(psdu)
        s = phy.baseband(phy.chips(frame), offset_hz=if_hz, amplitude=400.0)
        t0 = int(chip.cycles) + 100_000
        sig = np.zeros(t0 + 300_000, complex)
        sig[t0:t0 + len(s)] = s
        chip.signal = phy.to_ring_words(sig, noise_rms=10, rng=np.random.default_rng(5))
        got = []
        b.run(len(sig) - 20_000 - chip.cycles)
        while (rec := b.take()):
            got.append(rec)
        rx = [body for t, body in got if t == RX]
        want = psdu + phy.ppdu(psdu)[-2:]
        print(f"RX: {len(rx)} record(s){', ' + rx[0][13:].hex() if rx else ''}")
        if len(rx) != 1 or rx[0][13:] != want or rx[0][12] != len(want):
            fail.append("RX")

        tx = mailbox.Tx(channel=CHANNEL, flags=0, len=len(psdu) + 2)
        tx.psdu[:len(psdu)] = list(psdu)
        body = bytes(tx)[:3 + len(psdu) + 2]
        if b.put(TX, body) != len(body) + 4:
            fail.append("TX refused")
        b.run(20 * POLL_CYCLES, until=lambda: b.r.read().tx_done_seq == b.r.read().tx_seq)
        b.lib.shim_poll()
        rec = b.take()
        print(f"TX_DONE: {rec[1].hex() if rec else None}")
        if not rec or rec[0] != TX_DONE or len(rec[1]) != 4 or rec[1][0] != 0 or rec[1][3] != 0:
            fail.append("TX_DONE")

        if b.put(SCAN, struct.pack("<BBH", 20, 0, 1)) != 8:
            fail.append("ENERGY_SCAN refused")
        b.run(20 * POLL_CYCLES, until=lambda: b.r.read().scan_done_seq == b.r.read().scan_seq)
        b.lib.shim_poll()
        rec = b.take()
        print(f"ENERGY_SCAN_DONE: {rec[1].hex() if rec else None}")
        if not rec or rec[0] != SCAN_DONE or struct.unpack_from("<b", rec[1])[0] != -90:
            fail.append("ENERGY_SCAN_DONE")

        lib.shim_close()
        loop = chip.read(radio_emu.sym_addr(out, "main_loop_call") & ~1, 4)
        print(f"close: main loop call {'restored' if loop == b.main_loop_call else loop.hex()}, "
              f"reception {'stopped' if chip.read(RECEIVING, 1) == b'\x00' else 'on'}")
        if loop != b.main_loop_call or chip.read(RECEIVING, 1) != b"\x00":
            fail.append("close")
        c = b.r.read().counters
        print("counters", " ".join(f"{k}={getattr(c, k)}" for k, _ in c._fields_))
    print("PASS" if not fail else "FAIL: " + "; ".join(fail))
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
