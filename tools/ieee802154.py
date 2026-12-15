# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""IEEE 802.15.4 2.4 GHz O-QPSK PHY model: frames to baseband as the AIC8800 capture ring holds it.

The receiver in patches/ieee802154 sees the signal as MSK: during each chip interval the phase turns +pi/2 or
-pi/2, and the sign of the phase change across one chip is a "frequency bit". symbol_fbits() gives the
frequency bits of each symbol's 32 chips; gen_tables.py writes them into the patch.
"""
import numpy as np

FS = 160e6  # capture sample rate = CPU clock
TC = 0.5e-6  # chip period (2 Mchip/s)
SPC = int(FS * TC)  # samples per chip: 80

# Symbol 0's chip sequence, c0 first (802.15.4-2020 table 12-1). Symbols 1..7 are it cyclically shifted
# right by 4 chips each; symbols 8..15 are 0..7 with every odd-indexed chip inverted.
_S0 = "11011001110000110101001000101110"


def chip_table():
    s0 = np.array([int(c) for c in _S0], dtype=np.uint8)
    t = [np.roll(s0, 4 * k) for k in range(8)]
    odd = np.arange(32) % 2 == 1
    t += [np.where(odd, 1 - c, c) for c in t[:8]]
    return np.array(t, dtype=np.uint8)


CHIPS = chip_table()


def crc16(data):
    """802.15.4 FCS: CRC-16/KERMIT (poly 0x1021 reflected, init 0), sent low byte first."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def ppdu(psdu_without_fcs):
    """Preamble (4 zero bytes), SFD 0xA7, PHR (length), PSDU with FCS appended."""
    psdu = bytes(psdu_without_fcs)
    fcs = crc16(psdu)
    psdu += bytes([fcs & 0xFF, fcs >> 8])
    if len(psdu) > 127:
        raise ValueError("PSDU longer than 127 bytes")
    return bytes(4) + bytes([0xA7, len(psdu)]) + psdu


def symbols(frame_bytes):
    """4-bit symbols, low nibble of each byte first."""
    return [n for b in frame_bytes for n in (b & 0xF, b >> 4)]


def chips(frame_bytes):
    return np.concatenate([CHIPS[s] for s in symbols(frame_bytes)])


def baseband(chip_bits, offset_hz=0.0, amplitude=600.0, phase=0.0):
    """Complex baseband at FS: half-sine O-QPSK, even chips on I, odd chips on Q delayed by one chip."""
    n = len(chip_bits)
    total = (n + 2) * SPC
    t = np.arange(total)
    i = np.zeros(total)
    q = np.zeros(total)
    pulse = np.sin(np.pi * np.arange(2 * SPC) / (2 * SPC))  # half-sine over two chip periods
    for k in range(n):
        v = 1.0 if chip_bits[k] else -1.0
        start = k * SPC
        if k % 2 == 0:
            i[start:start + 2 * SPC] += v * pulse
        else:
            q[start:start + 2 * SPC] += v * pulse
    x = (i + 1j * q) * np.exp(1j * (2 * np.pi * offset_hz * t / FS + phase))
    return amplitude * x / np.sqrt(2)


def to_ring_words(x, noise_rms=0.0, rng=None):
    """Capture-ring words: 12-bit I in [31:20], 12-bit Q in [15:4]."""
    if noise_rms:
        rng = rng or np.random.default_rng(1)
        x = x + noise_rms * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x))) / np.sqrt(2)
    i = np.clip(np.round(x.real), -2048, 2047).astype(np.int64) & 0xFFF
    q = np.clip(np.round(x.imag), -2048, 2047).astype(np.int64) & 0xFFF
    return ((i << 20) | (q << 4)).astype(np.uint32)


def symbol_fbits():
    """Frequency bits of each symbol: bit k = 1 when the phase turns positive across chip interval k.

    Measured on the modelled waveform with the receiver's own discriminator (one chip apart, on the grid that
    lines up with the chip instants), for every symbol after every other symbol. Returns (table, mask): bits
    that never depend on the neighbouring symbols are set in mask."""
    table = np.zeros(16, dtype=np.uint64)
    seen = {}
    for prev in range(16):
        for nxt in range(16):
            for s in range(16):
                c = np.concatenate([CHIPS[prev], CHIPS[s], CHIPS[nxt]])
                x = baseband(c)
                # interval k of the middle symbol: from instant (32 + k) to (33 + k), instant j at j*SPC + SPC
                j = np.arange(32) + 32
                a = x[j * SPC + SPC]
                b = x[(j + 1) * SPC + SPC]
                f = (np.imag(b * np.conj(a)) > 0).astype(np.uint64)
                seen.setdefault(s, []).append(f)
    mask = 0
    for k in range(32):
        if all(len({int(f[k]) for f in seen[s]}) == 1 for s in range(16)):
            mask |= 1 << k
    for s in range(16):
        table[s] = sum(int(seen[s][0][k]) << k for k in range(32))
    return [int(v) for v in table], mask
