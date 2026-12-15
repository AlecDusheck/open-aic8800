#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Run the built radio patch in the emulator as the firmware would: install its main-loop hook with the
patch's own command, switch reception on through the mailbox, then call the main loop's hook over modelled
802.15.4 frames and check what reaches the mailbox's receive ring.

    test_radio.py OUT_DIR [--cpi 1.0] [--snr-db 20] [--cfo-khz 30] [--offset-mhz -2] [--busy 0]

The frames carry different addresses: those for this radio (its short or extended address, broadcast,
beacons) must arrive in order with their FCS, the rest must be counted as filtered. --busy adds that many
cycles of other firmware work after each pass of the main loop.
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import aicpatch  # noqa: E402
import emu  # noqa: E402
import ieee802154 as phy  # noqa: E402
import mailbox  # noqa: E402

PAN, SHORT, EXT = 0xE564, 0x1234, bytes(range(0x10, 0x18))
OTHER_EXT = bytes(range(0x80, 0x88))
MSG_DRAIN = 0x14CF60  # stubbed: the firmware's message queue is empty
REQ, REPLY = 0x1F8000, 0x1F8100


def mac(fcf, seq, dpan=None, dst=b"", span=None, src=b"", payload=b""):
    """An MPDU without its FCS."""
    h = struct.pack("<HB", fcf, seq)
    if dpan is not None:
        h += struct.pack("<H", dpan)
    h += dst
    if span is not None:
        h += struct.pack("<H", span)
    return h + src + payload


def fcf(ftype, ack=False, comp=False, dmode=0, smode=0, ver=1):
    return ftype | ack << 5 | comp << 6 | dmode << 10 | ver << 12 | smode << 14


S = lambda a: struct.pack("<H", a)  # noqa: E731
CASES = [  # (mpdu, for us, wants an ACK)
    (mac(fcf(1, ack=True, comp=True, dmode=2, smode=3), 1, PAN, S(SHORT), None, OTHER_EXT, b"to short"), True, True),
    (mac(fcf(1, ack=True, comp=True, dmode=2, smode=3), 2, PAN, S(0x9999), None, OTHER_EXT, b"elsewhere"), False, False),
    (mac(fcf(1, comp=True, dmode=2, smode=2), 3, PAN, S(0xFFFF), None, S(0x0042), b"broadcast"), True, False),
    (mac(fcf(0, smode=2), 4, None, b"", 0x1111, S(0x0001), b"\xff\x0f\x00\x00beacon"), True, False),
    (mac(fcf(3, ack=True, comp=True, dmode=2, smode=2), 5, PAN, S(SHORT), None, S(0x0042), b"\x04"), True, True),
    (mac(fcf(1, ack=True, comp=True, dmode=3, smode=3), 6, PAN, EXT, None, OTHER_EXT, b"to ext"), True, True),
    (mac(fcf(1, comp=True, dmode=2, smode=2), 7, 0x7777, S(SHORT), None, S(0x0042), b"other pan"), False, False),
    (mac(fcf(1, ack=True, comp=True, dmode=3, smode=3, ver=2), 8, None, EXT, None, OTHER_EXT, b"2015"), True, True),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--cpi", type=float, default=1.0)
    ap.add_argument("--snr-db", type=float, default=20.0)
    ap.add_argument("--cfo-khz", type=float, default=30.0)
    ap.add_argument("--offset-mhz", type=float, default=-2.0, help="Thread centre minus tuned centre")
    ap.add_argument("--busy", type=int, default=0)
    a = ap.parse_args()
    mailbox.check()

    image = bytearray(next(p for p in a.out.iterdir() if p.suffix == ".bin").read_bytes())
    _, syms = aicpatch.elf(a.out / "patch.elf")
    mb_addr = syms["aic15d4_mb"]

    rng = np.random.default_rng(7)
    amp = 400.0
    gap, start = 250_000, 200_000
    sent, x = [], np.zeros(start + gap * (len(CASES) + 2), dtype=complex)
    for i, (mpdu, mine, ack) in enumerate(CASES):
        at = start + i * gap
        psdu = phy.ppdu(mpdu)[6:]  # PSDU with its FCS, after the SHR and PHR
        s = phy.baseband(phy.chips(phy.ppdu(mpdu)), offset_hz=a.offset_mhz * 1e6 + a.cfo_khz * 1e3, amplitude=amp,
                         phase=rng.uniform(0, 2 * np.pi))
        x[at:at + len(s)] += s
        sent.append((at, psdu, mine, ack))
    x += 150 - 80j
    words = phy.to_ring_words(x, noise_rms=amp / 10 ** (a.snr_db / 20), rng=rng)

    image[MSG_DRAIN - emu.LOAD:MSG_DRAIN - emu.LOAD + 2] = b"\x70\x47"  # bx lr
    chip = emu.Chip(bytes(image), words, cpi=a.cpi)

    chip.write(REQ, struct.pack("<II", 23, 2) + bytes([1, 1]) + bytes(28))
    chip.call(syms["radio_cmd"] | 1, REQ, REPLY)
    tag, addr, hooked, ok = struct.unpack("<4sIII", chip.read(REPLY, 16))
    if (tag, addr, hooked, ok) != (b"RAD1", mb_addr, 1, 1):
        sys.exit(f"hook install failed: reply {tag} {addr:#x} hooked={hooked} ok={ok}")

    M = mailbox.Mailbox
    cfg = mailbox.Config(channel=15, rx_on=1, pan_id=PAN, short_addr=SHORT)
    cfg.ext_addr[:] = list(EXT)
    chip.write(mb_addr + M.config.offset, bytes(cfg))
    chip.write(mb_addr + M.config_seq.offset, struct.pack("<I", 1))

    end = len(words) - 50_000
    while chip.cycles < end:
        chip.call(syms["radio_idle"] | 1)
        chip.cycles += a.busy

    mb = M.from_buffer_copy(chip.read(mb_addr, mailbox.C.sizeof(M)))
    c = mb.counters
    print(" ".join(f"{n}={getattr(c, n)}" for n, _ in c._fields_), f"config_ack={mb.config_ack}",
          f"cycles={int(chip.cycles)} ring_wraps={chip.wraps}")
    got = [mb.rx[i % mailbox.RX_SLOTS] for i in range(mb.rx_tail, mb.rx_head)]
    for r in got:
        print(f"rx t={r.timestamp_us}us len={r.len} lqi={r.lqi} rssi={r.rssi_dbm} flags={r.flags} "
              f"psdu={bytes(r.psdu[:r.len]).hex()}")
    want = [(at, p) for at, p, mine, _ in sent if mine]
    fail = []
    if mb.config_ack != 1:
        fail.append(f"config not applied (ack {mb.config_ack})")
    if [bytes(r.psdu[:r.len]) for r in got] != [p for _, p in want]:
        fail.append(f"received {len(got)} frames, wanted {len(want)} in order")
    for r, (at, _) in zip(got, want):
        if abs(r.timestamp_us - at / 160) > 50:
            fail.append(f"timestamp {r.timestamp_us} us for a frame sent at {at / 160:.0f} us")
    if c.filtered != sum(not mine for *_, mine, _ in sent):
        fail.append(f"filtered {c.filtered}")
    if c.acks_owed != sum(ack for *_, ack in sent):
        fail.append(f"acks_owed {c.acks_owed}")
    print("PASS" if not fail else "FAIL: " + "; ".join(fail))
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
