# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""The built radio patch in the emulator, set up as the firmware runs it: the main loop's hook installed with
the patch's own command, vendor functions stubbed (the message queue is empty, tuning and the transmit ramp
only record that they ran), and the mailbox read and written as the driver would."""
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import aicpatch  # noqa: E402
import emu  # noqa: E402
import ieee802154 as phy  # noqa: E402
import mailbox  # noqa: E402

REQ, REPLY = 0x1F8000, 0x1F8100
ENERGY = 0x4033B20C
TONE_ON = 1 << 28


def sym_addr(out, name):
    """A firmware symbol from the target's symbols.ld, without the Thumb bit."""
    for line in (Path(__file__).parent.parent / "targets/lmacfw_rf_8800d80_u02/symbols.ld").read_text().splitlines():
        parts = line.replace(";", " ").split()
        if len(parts) >= 3 and parts[0] == name and parts[1] == "=":
            return int(parts[2], 0) & ~1
    raise KeyError(f"{name} not in symbols.ld")


class Radio:
    def __init__(self, out, words, cpi=1.0, chip=emu.Chip):
        image = next(p for p in Path(out).iterdir() if p.suffix == ".bin").read_bytes()
        _, self.syms = aicpatch.elf(Path(out) / "patch.elf")
        self.chip = chip(image, words, cpi=cpi)
        self.mb = self.syms["aic15d4_mb"]
        self.tuned = []  # MHz of each rf_tune call
        self.ramps = 0
        self.chip.stub(sym_addr(out, "msg_drain"))
        self.chip.stub(sym_addr(out, "rf_tune"), self._tune)
        self.chip.stub(sym_addr(out, "rf_tx_ramp"), self._ramp)
        self.chip.write(0x15BA18, b"\x01")  # set_rx has started reception
        self.set_energy(-90)

    def _tune(self, chip):
        self.tuned.append(struct.unpack("<H", chip.read(chip.reg(1) + 4, 2))[0])

    def _ramp(self, chip):
        self.ramps += 1

    def set_energy(self, dbm):
        self.chip.write(ENERGY, struct.pack("<i", dbm))

    def start(self):
        self.chip.write(REQ, struct.pack("<II", 23, 2) + bytes([1, 1]) + bytes(28))
        self.chip.call(self.syms["radio_cmd"] | 1, REQ, REPLY)
        tag, addr, hooked, ok = struct.unpack("<4sIII", self.chip.read(REPLY, 16))
        if (tag, addr, hooked, ok) != (b"RAD1", self.mb, 1, 1):
            raise RuntimeError(f"hook install failed: reply {tag} {addr:#x} hooked={hooked} ok={ok}")

    def read(self):
        return mailbox.Mailbox.from_buffer_copy(self.chip.read(self.mb, mailbox.C.sizeof(mailbox.Mailbox)))

    def put(self, field, value):
        self.chip.write(self.mb + getattr(mailbox.Mailbox, field).offset, bytes(value))

    def bump(self, seq):
        """Make the request whose sequence number is `seq` pending."""
        n = getattr(self.read(), seq) + 1
        self.put(seq, struct.pack("<I", n))
        return n

    def idle(self):
        self.chip.call(self.syms["radio_idle"] | 1)

    def run_until(self, cycles, busy=0):
        while self.chip.cycles < cycles:
            self.idle()
            self.chip.cycles += busy


def tone_word_mhz(v):
    w = (v >> 12) & 0x3FFF
    return (w - (1 << 14) if w & (1 << 13) else w) / 204.8


def bursts(writes):
    """Each transmission in a list of tone writes: (cycle of the first modulated chip, complex baseband per
    cycle from there to the tone going off). The write that turns the tone on sets the carrier; the
    modulation starts with the next one."""
    out, on, cur = [], False, None
    for t, v in writes:
        was, on = on, bool(v & TONE_ON)
        if on and was:
            cur.append((t, tone_word_mhz(v)))
        elif on:
            cur = []
        elif was and cur:
            out.append(_synth(cur, t))
    return out


def _synth(segments, t_end):
    t0 = segments[0][0]
    f = np.zeros(t_end - t0)
    for (t, mhz), (t1, _) in zip(segments, segments[1:] + [(t_end, 0)]):
        f[t - t0:t1 - t0] = mhz
    phase = 2 * np.pi * np.cumsum(f * 1e6 / phy.FS)
    return t0, np.exp(1j * phase)


EVM_MAX = 0.35  # 802.15.4-2020 12.3.10: transmit EVM, measured at the chip instants


def match(x, ppdu, offset_hz=0.0):
    """How a transmission (from its first modulated chip, offset_hz from the channel centre) compares with
    the O-QPSK model of a PPDU at the chip instants, aligned where it fits best: (frequency-bit errors, EVM
    after removing one gain, phase and frequency offset for the frame, as an EVM measurement does). The
    model's chip instant j is at (j + 1) chips."""
    x = x * np.exp(-2j * np.pi * offset_hz * np.arange(len(x)) / phy.FS)
    ref = phy.baseband(phy.chips(ppdu), amplitude=1.0)
    spc = phy.SPC
    n = len(phy.chips(ppdu))
    j = np.arange(1, n - 1)
    r = ref[(j + 1) * spc]
    best = None
    for off in range(-spc, spc):
        idx = j * spc + off
        if idx[0] < 0 or idx[-1] >= len(x):
            continue
        a = x[idx]
        drift = np.polyfit(j, np.unwrap(np.angle(a * np.conj(r))), 1)[0]
        a = a * np.exp(-1j * drift * j)
        g = np.vdot(a, r) / np.vdot(a, a)
        evm = float(np.sqrt(np.mean(abs(g * a - r) ** 2) / np.mean(abs(r) ** 2)))
        if best is None or evm < best[1]:
            errors = int(np.sum((np.imag(a[1:] * np.conj(a[:-1])) > 0) != (np.imag(r[1:] * np.conj(r[:-1])) > 0)))
            best = (errors, evm)
    return best if best else (n, 1.0)
