#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Receive modelled 802.15.4 frames with the built radio patch in the emulator, run as the firmware runs it
(radio_emu.Radio), and check what reaches the mailbox's receive ring and which frames it acknowledges.

    test_radio.py OUT_DIR [--cpi 1.0] [--snr-db 20] [--cfo-khz 30] [--busy 0]

The frames carry different addresses: those for this radio (its short or extended address, broadcast,
beacons) must arrive in order with their FCS, the rest must be counted as filtered. Each one that wants an
Imm-ACK must get one, starting 192 us after it ends or as soon after as the radio can, and before the sender
stops waiting. --busy adds that many cycles of other firmware work after each pass of the main loop.
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ieee802154 as phy  # noqa: E402
import mailbox  # noqa: E402
import radio_emu  # noqa: E402

CHANNEL = 15
PAN, SHORT, EXT = 0xE564, 0x1234, bytes(range(0x10, 0x18))
OTHER_EXT = bytes(range(0x80, 0x88))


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
CASES = [  # (mpdu, for us, wants an ACK: 1 Imm-ACK, 2 Enh-ACK)
    (mac(fcf(1, ack=True, comp=True, dmode=2, smode=3), 1, PAN, S(SHORT), None, OTHER_EXT, b"to short"), True, True),
    (mac(fcf(1, ack=True, comp=True, dmode=2, smode=3), 2, PAN, S(0x9999), None, OTHER_EXT, b"elsewhere"), False, False),
    (mac(fcf(1, comp=True, dmode=2, smode=2), 3, PAN, S(0xFFFF), None, S(0x0042), b"broadcast"), True, False),
    (mac(fcf(0, smode=2), 4, None, b"", 0x1111, S(0x0001), b"\xff\x0f\x00\x00beacon"), True, False),
    (mac(fcf(3, ack=True, comp=True, dmode=2, smode=2), 5, PAN, S(SHORT), None, S(0x0042), b"\x04"), True, True),
    (mac(fcf(1, ack=True, comp=True, dmode=3, smode=3), 6, PAN, EXT, None, OTHER_EXT, b"to ext"), True, True),
    (mac(fcf(1, comp=True, dmode=2, smode=2), 7, 0x7777, S(SHORT), None, S(0x0042), b"other pan"), False, False),
    (mac(fcf(1, ack=True, comp=True, dmode=3, smode=3, ver=2), 8, None, EXT, None, OTHER_EXT, b"2015"), True, 2),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--cpi", type=float, default=1.0)
    ap.add_argument("--snr-db", type=float, default=20.0)
    ap.add_argument("--cfo-khz", type=float, default=30.0)
    ap.add_argument("--busy", type=int, default=0)
    a = ap.parse_args()
    mailbox.check()

    r = radio_emu.Radio(a.out, np.zeros(0, dtype=np.uint32), cpi=a.cpi)
    r.start()
    cfg = mailbox.Config(channel=CHANNEL, rx_on=1, pan_id=PAN, short_addr=SHORT)
    cfg.ext_addr[:] = list(EXT)
    r.put("config", cfg)
    r.bump("config_seq")
    r.idle()
    centre = 2405 + 5 * (CHANNEL - 11)
    if len(r.tuned) != 1:
        sys.exit(f"tuned {r.tuned} for one configuration")
    if_hz = (centre - r.tuned[0]) * 1e6

    rng = np.random.default_rng(7)
    amp = 400.0
    gap, start = 250_000, 200_000
    sent, x = [], np.zeros(start + gap * (len(CASES) + 2), dtype=complex)
    for i, (mpdu, mine, ack) in enumerate(CASES):
        at = start + i * gap
        ppdu = phy.ppdu(mpdu)
        s = phy.baseband(phy.chips(ppdu), offset_hz=if_hz + a.cfo_khz * 1e3, amplitude=amp,
                         phase=rng.uniform(0, 2 * np.pi))
        x[at:at + len(s)] += s
        end = at + (len(phy.chips(ppdu)) + 1) * phy.SPC  # the last Q chip's half-sine ends a chip after its start
        sent.append((at, end, ppdu[6:], mine, ack))
    x += 150 - 80j
    r.chip.signal = phy.to_ring_words(x, noise_rms=amp / 10 ** (a.snr_db / 20), rng=rng)
    r.run_until(len(x) - 50_000, busy=a.busy)

    mb = r.read()
    c = mb.counters
    print(" ".join(f"{n}={getattr(c, n)}" for n, _ in c._fields_), f"tuned={r.tuned} MHz ramps={r.ramps}",
          f"cycles={int(r.chip.cycles)} ring_wraps={r.chip.wraps}")
    got = [mb.rx[i % mailbox.RX_SLOTS] for i in range(mb.rx_tail, mb.rx_head)]
    for f in got:
        print(f"rx t={f.timestamp_us}us len={f.len} lqi={f.lqi} rssi={f.rssi_dbm} flags={f.flags} "
              f"psdu={bytes(f.psdu[:f.len]).hex()}")
    acks = radio_emu.bursts(r.chip.tone)
    fail = []
    want = [s for s in sent if s[3]]
    by_psdu = {bytes(f.psdu[:f.len]): f for f in got}
    missing = [f"seq {p[2]}" for _, _, p, _, _ in want if p not in by_psdu]
    if missing or len(got) != len(want):
        fail.append(f"received {len(got)} of {len(want)} frames for us; missing {missing}")
    if [bytes(f.psdu[:f.len]) for f in got] != [p for _, _, p, _, _ in want if p in by_psdu]:
        fail.append("frames out of order")
    for at, end, psdu, _, ack in want:
        f = by_psdu.get(psdu)
        if f is None:
            continue
        sfd_end = (at + (10 * 32 + 1) * phy.SPC) / 160  # chip instant 320, the SFD's last
        if abs(f.timestamp_us - sfd_end) > 1:
            fail.append(f"timestamp {f.timestamp_us} us for an SFD ending at {sfd_end:.1f} us")
        if f.rssi_dbm != -90:
            fail.append(f"rssi {f.rssi_dbm}")
        pending = psdu[0] & 7 == 3 and psdu[-3] == 0x04  # a data request; no source matching, so all pending
        if f.flags != (0 if ack != 1 else 1 | (2 if pending else 0)):
            fail.append(f"flags {f.flags} for {psdu.hex()}")
    acked = [s for s in want if s[4] == 1 and s[2] in by_psdu]
    if len(acks) != len(acked):
        fail.append(f"{len(acks)} ACKs sent for {len(acked)} received frames that want one")
    for (t0, wave), (at, end, psdu, _, _) in zip(acks, acked):
        pending = psdu[0] & 7 == 3 and psdu[-3] == 0x04
        ack = phy.ppdu(bytes([0x12 if pending else 0x02, 0, psdu[2]]))
        errors, evm = radio_emu.match(wave, ack, if_hz)
        late = (t0 - end) / 160
        print(f"ack for seq {psdu[2]}: starts {late:.0f} us after the frame, {errors} chip errors, "
              f"EVM {100 * evm:.1f}%")
        if errors or evm > radio_emu.EVM_MAX:
            fail.append(f"ACK for seq {psdu[2]} does not match the model")
        if not 192 <= late <= 864 - 352:
            fail.append(f"ACK for seq {psdu[2]} starts {late:.0f} us after the frame")
    if c.acks_owed != sum(s[4] == 2 and s[2] in by_psdu for s in want):
        fail.append(f"acks_owed {c.acks_owed}")
    if c.filtered != sum(not s[3] for s in sent):
        fail.append(f"filtered {c.filtered}")
    print("PASS" if not fail else "FAIL: " + "; ".join(fail))
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
