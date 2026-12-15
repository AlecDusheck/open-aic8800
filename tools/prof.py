# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Profile the thread patch in the emulator on noise: segment stop times and the hottest instructions."""
import struct, sys, collections
import numpy as np
from pathlib import Path
from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB
import emu, aicpatch
out = Path(sys.argv[1]); segs = int(sys.argv[2]) if len(sys.argv) > 2 else 4
img = (out / "lmacfw_rf_8800d80_u02.bin").read_bytes(); _, syms = aicpatch.elf(out / "patch.elf")
rng = np.random.default_rng(1)
words = (((rng.integers(-200, 200, 4_000_000) & 0xfff) << 20) | ((rng.integers(-200, 200, 4_000_000) & 0xfff) << 4)).astype(np.uint32)
class P(emu.Chip):
    def __init__(s, *a, **k):
        s.h = collections.Counter(); super().__init__(*a, **k)
    def _tick(s, u, addr, size, _):
        s.cycles += 1; s.h[addr] += 1
    def _write(s, u, acc, addr, size, val, _):
        if addr == emu.CAP_CTRL and val == 0x309: print("stop at", s._now())
        return super()._write(u, acc, addr, size, val, _)
c = P(img, words)
c.write(syms["cfg"], struct.pack("<III", 5600, segs, 0))
c.write(0x1F8000, struct.pack("<II", 23, 2) + bytes([1, 1]) + bytes(28))
try:
    c.call(syms["thread_cmd"] | 1, 0x1F8000, 0x1F8100)
except Exception as e:
    print("ERR", e)
print("stats", struct.unpack("<9I", c.read(syms["stats"], 36)))
md = Cs(CS_ARCH_ARM, CS_MODE_THUMB)
for a, n in sorted(c.h.most_common(400)):
    i = next(md.disasm(img[a - 0x120000:a - 0x120000 + 4], a)); print(hex(a), n, i.mnemonic, i.op_str)
import bisect
fn = sorted((v & ~1, k) for k, v in syms.items() if 0x161000 < v < 0x170000 and not k.startswith("$"))
addrs = [x for x, _ in fn]
agg = collections.Counter()
for a, n in c.h.items():
    i = bisect.bisect_right(addrs, a) - 1
    agg[fn[i][1] if i >= 0 else "?"] += n
print("by function:", agg.most_common(12))
