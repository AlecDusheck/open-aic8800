# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Run patch code from a patched firmware image in Unicorn, with the capture ring and SysTick modelled.

One instruction counts as `cpi` cycles (1 = optimistic; the Cortex-M4 takes 2 for most loads). The capture
model follows what the chip does: 0x301 starts writing at ring index 0, one sample per cycle; 0x309 keeps it
writing for CAP_STOP_CYCLES more with bit 31 of the status set; the ring holds the samples once the control
register is back at 0. Writes to the test tone are recorded with their cycle in `tone`, and stub() replaces a
firmware function with a bare return and an optional callback.
"""
import struct

import numpy as np
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP

LOAD = 0x120000
RAM = (0x100000, 0x100000)  # 0x100000..0x200000: ring, image, RAM, stack
RETURN = 0x1F0000
CAP_CTRL, CAP_STATUS, TONE = 0x40342004, 0x40342228, 0x4034206C
SYST_CSR, SYST_RVR, SYST_CVR = 0xE000E010, 0xE000E014, 0xE000E018
RING, RING_WORDS, STOP_CYCLES = 0x100000, 32768, 1305


class Chip:
    def __init__(self, image, signal, cpi=1.0, lead=0):
        """signal: ring words by absolute cycle (numpy uint32); lead: cycles from a 0x301 write to the
        sample that lands at ring index 0."""
        self.signal, self.cpi, self.lead = signal, cpi, lead
        self.cycles = 0.0
        self.wraps = 0
        self.cap_start = self.stop_at = None
        self.rvr = 0xFFFFFF
        self.cvr_base = 0
        self.tone = []  # (cycle, value) of each write to TONE
        self.on_tone = None  # called with (cycle, value) on each write to TONE
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)  # a Cortex-M4
        u.mem_map(*RAM)
        u.mem_write(LOAD, image)
        for base in (0x40330000, 0x4033B000, 0x40340000, 0x40342000, 0x40344000, 0xE000E000):
            u.mem_map(base, 0x1000)
        u.hook_add(UC_HOOK_CODE, self._tick)
        u.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=0x40330000, end=0x40342FFF)
        u.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=0xE000E000, end=0xE000EFFF)
        u.hook_add(UC_HOOK_MEM_READ, self._read, begin=0x40342000, end=0x40342FFF)
        u.hook_add(UC_HOOK_MEM_READ, self._read, begin=0xE000E000, end=0xE000EFFF)

    def _sig(self, a, b):
        """Signal words for cycles a..b, zeros past the end of the signal."""
        out = np.zeros(b - a, dtype=np.uint32)
        part = self.signal[a:b]
        out[:len(part)] = part
        return out

    def _tick(self, u, addr, size, _):
        self.cycles += self.cpi

    def _now(self):
        return int(self.cycles)

    def _write(self, u, access, addr, size, value, _):
        t = self._now()
        if addr == CAP_CTRL:
            if value == 0x301:
                self.cap_start, self.stop_at = t, None
            elif value == 0x309 and self.cap_start is not None:
                self.stop_at = t + STOP_CYCLES
            elif value == 0 and self.cap_start is not None and self.stop_at is not None:
                if t < self.stop_at:
                    raise RuntimeError(f"capture released while busy at cycle {t}")
                n = self.stop_at - self.cap_start
                s0 = self.cap_start + self.lead
                if n <= RING_WORDS:
                    u.mem_write(RING, self._sig(s0, s0 + n).tobytes())
                else:  # wrapped: each index holds the last sample written to it
                    idx = (np.arange(n - RING_WORDS, n)) % RING_WORDS
                    ring = np.empty(RING_WORDS, dtype=np.uint32)
                    ring[idx] = self._sig(s0 + n - RING_WORDS, s0 + n)
                    u.mem_write(RING, ring.tobytes())
                    self.wraps += 1
                self.cap_start = self.stop_at = None
        elif addr == SYST_CVR:
            self.cvr_base = t
        elif addr == TONE:
            self.tone.append((t, value))
            if self.on_tone:
                self.on_tone(t, value)

    def _read(self, u, access, addr, size, value, _):
        t = self._now()
        if addr == CAP_STATUS:
            v = 0
            if self.cap_start is not None:
                if self.stop_at is None or t < self.stop_at:
                    v = 0x80000000 | ((t - self.cap_start) & 0xFFFF)
                else:
                    v = (self.stop_at - self.cap_start) & 0xFFFF
            u.mem_write(addr, struct.pack("<I", v))
        elif addr == SYST_CVR:
            v = (self.rvr - (t - self.cvr_base)) % (self.rvr + 1)
            u.mem_write(addr, struct.pack("<I", v))

    def stub(self, addr, fn=None):
        """Make the Thumb function at addr return at once; fn(chip) runs on each call, before it returns."""
        self.u.mem_write(addr, b"\x70\x47")  # bx lr
        if fn:
            self.u.hook_add(UC_HOOK_CODE, lambda u, a, size, _: fn(self), begin=addr, end=addr)

    def reg(self, n):
        return self.u.reg_read((UC_ARM_REG_R0, UC_ARM_REG_R1)[n])

    def call(self, func, *args, stack=0x1A0000):
        """Call a Thumb function (address with bit 0 set) with up to 4 word arguments."""
        u = self.u
        for reg, v in zip((UC_ARM_REG_R0, UC_ARM_REG_R1), args):
            u.reg_write(reg, v)
        u.reg_write(UC_ARM_REG_SP, stack)
        u.reg_write(UC_ARM_REG_LR, RETURN | 1)
        u.emu_start(func, RETURN)
        return u.reg_read(UC_ARM_REG_R0)

    def read(self, addr, n):
        return bytes(self.u.mem_read(addr, n))

    def write(self, addr, data):
        self.u.mem_write(addr, bytes(data))

    def pc(self):
        return self.u.reg_read(UC_ARM_REG_PC)
