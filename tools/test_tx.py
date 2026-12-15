#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""The host's transmit and energy scan with the built radio patch in the emulator (radio_emu.Radio):

- a frame without an ACK request goes out as the O-QPSK model of its PPDU, FCS included;
- a frame that requests one completes with the ACK a peer sends 192 us after it ends, and without one
  completes as not acknowledged once the ACK wait is over;
- with the clear-channel check, energy above the threshold completes it as channel busy, unsent;
- an energy scan reports the highest energy on its channel, then the radio tunes back.

    test_tx.py OUT_DIR [--cpi 1.0]
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ieee802154 as phy  # noqa: E402
import mailbox  # noqa: E402
import radio_emu  # noqa: E402

CHANNEL, SCAN_CHANNEL = 15, 20
TX_OK, TX_NO_ACK, TX_BUSY = 0, 1, 2
CCA, WAIT_ACK = 0x01, 0x02
TURNAROUND = 192 * 160
LENGTH = 20_000_000


def centre(ch):
    return 2405 + 5 * (ch - 11)


class Peer:
    """Answers each transmission with an ACK for its sequence number, if `answer` is set."""

    def __init__(self, radio, if_hz):
        self.radio, self.if_hz, self.answer, self.on = radio, if_hz, False, False
        self.seq = 0
        radio.chip.on_tone = self.tone

    def tone(self, t, v):
        was, self.on = self.on, bool(v & radio_emu.TONE_ON)
        if was and not self.on and self.answer:
            ppdu = phy.ppdu(bytes([0x02, 0x00, self.seq]))
            x = phy.baseband(phy.chips(ppdu), offset_hz=self.if_hz, amplitude=400.0)
            at = t + TURNAROUND
            self.radio.chip.signal[at:at + len(x)] = phy.to_ring_words(x + (150 - 80j))


def transmit(r, psdu, flags):
    tx = mailbox.Tx(channel=CHANNEL, flags=flags, len=len(psdu) + 2)
    tx.psdu[:len(psdu)] = list(psdu)
    r.put("tx", tx)
    n = r.bump("tx_seq")
    sent = len(r.chip.tone)
    t0 = r.chip.cycles
    while r.read().tx_done_seq != n:
        r.idle()
        if r.chip.cycles - t0 > 5_000_000:
            raise RuntimeError("transmit did not complete")
    return r.read().tx_done, radio_emu.bursts(r.chip.tone[sent:]), (r.chip.cycles - t0) / 160


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--cpi", type=float, default=1.0)
    a = ap.parse_args()
    mailbox.check()

    words = phy.to_ring_words(np.full(LENGTH, 150 - 80j), noise_rms=10, rng=np.random.default_rng(3))
    r = radio_emu.Radio(a.out, words, cpi=a.cpi)
    r.start()
    r.put("config", mailbox.Config(channel=CHANNEL, rx_on=1, cca_threshold_dbm=-75))
    r.bump("config_seq")
    r.idle()
    if_hz = (centre(CHANNEL) - r.tuned[-1]) * 1e6
    peer = Peer(r, if_hz)
    fail = []

    data = bytes([0x41, 0x88, 0x07, 0x64, 0xE5, 0xFF, 0xFF, 0x34, 0x12]) + b"hello thread"
    done, sent, us = transmit(r, data, 0)
    errors, evm = radio_emu.match(sent[0][1], phy.ppdu(data), if_hz) if sent else (None, 1.0)
    print(f"no ACK wanted: status {done.status}, {len(sent)} transmission, {errors} chip errors, "
          f"EVM {100 * evm:.1f}%, {us:.0f} us")
    if done.status != TX_OK or len(sent) != 1 or errors or evm > radio_emu.EVM_MAX:
        fail.append("frame without an ACK request")

    peer.answer, peer.seq = True, 0x21
    req = bytes([0x61, 0x88, 0x21, 0x64, 0xE5, 0x00, 0x00, 0x34, 0x12]) + b"ack me"
    done, sent, us = transmit(r, req, WAIT_ACK | CCA)
    ack = bytes(done.ack[:done.ack_len])
    print(f"ACK wanted, peer answers: status {done.status}, ack {ack.hex()} rssi {done.ack_rssi_dbm}, {us:.0f} us")
    if done.status != TX_OK or ack != bytes([0x02, 0x00, 0x21]) + phy.ppdu(bytes([2, 0, 0x21]))[-2:]:
        fail.append("ACK not taken")

    peer.answer = False
    done, sent, us = transmit(r, req, WAIT_ACK)
    print(f"ACK wanted, no answer: status {done.status}, {us:.0f} us")
    if done.status != TX_NO_ACK or len(sent) != 1:
        fail.append("missing ACK not reported")

    r.set_energy(-60)
    done, sent, us = transmit(r, data, CCA)
    print(f"channel busy (-60 dBm, threshold -75): status {done.status}, {len(sent)} transmissions")
    if done.status != TX_BUSY or sent:
        fail.append("busy channel not reported")

    tuned = len(r.tuned)
    r.put("scan", mailbox.Scan(channel=SCAN_CHANNEL, duration_ms=2))
    n = r.bump("scan_seq")
    t0 = r.chip.cycles
    while r.read().scan_done_seq != n:
        r.idle()
        if r.chip.cycles - t0 > 2_000_000:
            fail.append("energy scan did not complete")
            break
    mb = r.read()
    print(f"energy scan: {mb.scan_done.max_rssi_dbm} dBm after {(r.chip.cycles - t0) / 160:.0f} us, "
          f"tuned {r.tuned[tuned:]} MHz")
    if mb.scan_done.max_rssi_dbm != -60 or r.tuned[tuned:] != [r.tuned[0] + 5 * (SCAN_CHANNEL - CHANNEL), r.tuned[0]]:
        fail.append("energy scan")
    print("counters", " ".join(f"{k}={getattr(mb.counters, k)}" for k, _ in mb.counters._fields_))
    print("PASS" if not fail else "FAIL: " + "; ".join(fail))
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
