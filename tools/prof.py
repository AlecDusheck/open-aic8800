#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Profile the radio patch in the emulator on noise: cycles per function across main-loop passes.

    prof.py OUT_DIR [CYCLES]
"""
import bisect
import collections
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import emu  # noqa: E402
import mailbox  # noqa: E402
import radio_emu  # noqa: E402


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
    rng = np.random.default_rng(1)
    n = total + 100_000
    words = (((rng.integers(-200, 200, n) & 0xFFF) << 20) | ((rng.integers(-200, 200, n) & 0xFFF) << 4)).astype(np.uint32)
    r = radio_emu.Radio(out, words, chip=Profiled)
    r.start()
    r.put("config", mailbox.Config(channel=15, rx_on=1))
    r.bump("config_seq")
    passes = 0
    while r.chip.cycles < total:
        r.idle()
        passes += 1
    c = r.read().counters
    print(f"passes={passes}", " ".join(f"{k}={getattr(c, k)}" for k, _ in c._fields_))
    fn = sorted((v & ~1, k) for k, v in r.syms.items() if 0x161000 < v < 0x170000 and not k.startswith("$"))
    addrs = [a for a, _ in fn]
    by = collections.Counter()
    for a, k in r.chip.hits.items():
        i = bisect.bisect_right(addrs, a) - 1
        by[fn[i][1] if i >= 0 else hex(a)] += k
    for name, k in by.most_common(12):
        print(f"{name:16} {k:9} {100 * k / r.chip.cycles:5.1f}%")


if __name__ == "__main__":
    main()
