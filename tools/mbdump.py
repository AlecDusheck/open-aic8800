#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Decode a mailbox read off the chip: `aicmem IFACE r <mailbox> <words>` output ("ADDR WORD" lines, or
words alone) on stdin; prints the status block and the counters.

    mbdump.py < dump.txt
"""
import ctypes as C
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import mailbox  # noqa: E402


def main():
    words = [int(line.split()[-1], 16) for line in sys.stdin if line.strip()]
    raw = struct.pack(f"<{len(words)}I", *words)
    need = C.sizeof(mailbox.Mailbox)
    if len(raw) < need:
        sys.exit(f"{len(raw)} bytes read, the mailbox has {need}: read {need // 4} words")
    mb = mailbox.Mailbox.from_buffer_copy(raw[:need])
    for name, fields in (("status", mailbox.Status._fields_), ("counters", mailbox.Counters._fields_)):
        src = mb if name == "status" else mb.counters
        print(name, " ".join(f"{n}={getattr(src, n):#x}" if n == "magic" else f"{n}={getattr(src, n)}"
                             for n, _ in fields))


if __name__ == "__main__":
    main()
