#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Profile the radio patch in the emulator on noise: cycles per function across main-loop passes.

    prof.py OUT_DIR [CYCLES]
"""
import bisect
import collections
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import aicpatch  # noqa: E402
import emu  # noqa: E402
import mailbox  # noqa: E402
from test_radio import MSG_DRAIN, REPLY, REQ  # noqa: E402


class Profiled(emu.Chip):
    def __init__(self, *a, **k):
        self.hits = collections.Counter()
        super().__init__(*a, **k)

    def _tick(self, u, addr, size, _):
        self.cycles += 1
        self.hits[addr] += 1


def main():
    out = Path(sys.argv[1])
    total = int(sys.argv[2]) if len(sys.argv) > 2 else 1_000_000
    image = bytearray(next(p for p in out.iterdir() if p.suffix == ".bin").read_bytes())
    image[MSG_DRAIN - emu.LOAD:MSG_DRAIN - emu.LOAD + 2] = b"\x70\x47"  # bx lr
    _, syms = aicpatch.elf(out / "patch.elf")
    rng = np.random.default_rng(1)
    n = total + 100_000
    words = (((rng.integers(-200, 200, n) & 0xFFF) << 20) | ((rng.integers(-200, 200, n) & 0xFFF) << 4)).astype(np.uint32)
    chip = Profiled(bytes(image), words)
    chip.write(REQ, struct.pack("<II", 23, 2) + bytes([1, 1]) + bytes(28))
    chip.call(syms["radio_cmd"] | 1, REQ, REPLY)
    mb, M = syms["aic15d4_mb"], mailbox.Mailbox
    chip.write(mb + M.config.offset, bytes(mailbox.Config(channel=15, rx_on=1)))
    chip.write(mb + M.config_seq.offset, struct.pack("<I", 1))
    passes = 0
    while chip.cycles < total:
        chip.call(syms["radio_idle"] | 1)
        passes += 1
    c = M.from_buffer_copy(chip.read(mb, mailbox.C.sizeof(M))).counters
    print(f"passes={passes}", " ".join(f"{k}={getattr(c, k)}" for k, _ in c._fields_))
    fn = sorted((v & ~1, k) for k, v in syms.items() if 0x161000 < v < 0x170000 and not k.startswith("$"))
    addrs = [a for a, _ in fn]
    by = collections.Counter()
    for a, k in chip.hits.items():
        i = bisect.bisect_right(addrs, a) - 1
        by[fn[i][1] if i >= 0 else hex(a)] += k
    for name, k in by.most_common(12):
        print(f"{name:16} {k:9} {100 * k / chip.cycles:5.1f}%")


if __name__ == "__main__":
    main()
