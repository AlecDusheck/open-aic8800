#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Receive modelled 802.15.4 frames with the built thread patch in the emulator.

    test_thread.py OUT_DIR [--cpi 1.0] [--snr-db 20] [--cfo-khz 30] [--phase 0]

OUT_DIR is aicpatch.py's output for patches/thread. The frames sit 2 MHz below the receiver's centre, as on a
Thread channel under the nearest Wi-Fi channel, with a crystal offset, a DC offset and noise.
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

FRAMES = 16
FRAME_SIZE = 136


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--cpi", type=float, default=1.0)
    ap.add_argument("--snr-db", type=float, default=20.0)
    ap.add_argument("--cfo-khz", type=float, default=30.0)
    ap.add_argument("--offset-mhz", type=float, default=-2.0, help="Thread centre minus tuned centre")
    ap.add_argument("--phase", type=int, default=0)
    ap.add_argument("--segments", type=int, default=320)
    ap.add_argument("--seg-cycles", type=int, default=5600)
    a = ap.parse_args()

    image = next(p for p in a.out.iterdir() if p.suffix == ".bin").read_bytes()
    _, syms = aicpatch.elf(a.out / "patch.elf")

    rng = np.random.default_rng(7)
    sent = [
        (150_000, bytes(rng.integers(0, 256, 20, dtype=np.uint8))),
        (700_000, bytes(rng.integers(0, 256, 60, dtype=np.uint8))),
        (1_500_000, bytes([0x02, 0x00, 0x2A])),  # an acknowledgement
    ]
    total = 3_500_000
    amp = 400.0
    noise = amp / 10 ** (a.snr_db / 20)
    x = np.zeros(total, dtype=complex)
    for at, psdu in sent:
        s = phy.baseband(phy.chips(phy.ppdu(psdu)), offset_hz=a.offset_mhz * 1e6 + a.cfo_khz * 1e3, amplitude=amp,
                         phase=rng.uniform(0, 2 * np.pi))
        x[at:at + len(s)] += s
    x += 150 - 80j
    words = phy.to_ring_words(x, noise_rms=noise, rng=rng)

    chip = emu.Chip(image, words, cpi=a.cpi)
    cfg = syms["cfg"]
    chip.write(cfg, struct.pack("<III", a.seg_cycles, a.segments, a.phase))
    req = 0x1F8000
    reply = 0x1F8100
    chip.write(req, struct.pack("<II", 23, 2) + bytes([1, 1]) + bytes(28))
    chip.call(syms["thread_cmd"] | 1, req, reply)
    st = struct.unpack("<9I", chip.read(syms["stats"], 36))
    names = "segments samples overruns preambles sfds frames crc_ok max_decode late".split()
    print(" ".join(f"{n}={v}" for n, v in zip(names, st)), f"cycles={int(chip.cycles)} ring_wraps={chip.wraps}")
    got = []
    for i in range(min(st[5], FRAMES)):
        f = chip.read(syms["frames"] + i * FRAME_SIZE, FRAME_SIZE)
        t, ln, ok, pol, err = struct.unpack_from("<IBBBB", f)
        got.append((ok, f[8:8 + ln - 2]))
        print(f"frame {i}: t={t * 40} len={ln} crc_ok={ok} polarity={pol} symbol_errors={err}")
    want = [p for at, p in sent if at + 400_000 < int(chip.cycles)]
    ok = [p for good, p in got if good]
    missing = [p.hex() for p in want if p not in ok]
    print(f"sent {len(want)} in range, received {len(ok)} with good CRC" + (f"; missing {missing}" if missing else ""))
    sys.exit(1 if missing else 0)


if __name__ == "__main__":
    main()
