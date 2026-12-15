# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""include/aic15d4_mailbox.h as ctypes structures, for tests that read and write the mailbox in emulated chip
RAM. check() has the C compiler assert every offset these structures assume, so a drift fails loudly."""
import ctypes as C
import subprocess
import tempfile
from pathlib import Path

INCLUDE = Path(__file__).resolve().parent.parent / "include"
PSDU_MAX, SRC_SHORT_MAX, SRC_EXT_MAX, RX_SLOTS = 127, 32, 16, 8
MAGIC = 0x34443531


class Packed(C.LittleEndianStructure):
    _pack_ = 1


class Config(Packed):
    _fields_ = [("channel", C.c_uint8), ("rx_on", C.c_uint8), ("promiscuous", C.c_uint8), ("src_match", C.c_uint8),
                ("tx_power_dbm", C.c_int8), ("cca_threshold_dbm", C.c_int8), ("pan_id", C.c_uint16),
                ("short_addr", C.c_uint16), ("ext_addr", C.c_uint8 * 8)]


class SrcMatch(Packed):
    _fields_ = [("n_short", C.c_uint8), ("n_ext", C.c_uint8), ("short_addr", C.c_uint16 * SRC_SHORT_MAX),
                ("ext_addr", (C.c_uint8 * 8) * SRC_EXT_MAX)]


class Tx(Packed):
    _fields_ = [("channel", C.c_uint8), ("flags", C.c_uint8), ("len", C.c_uint8), ("psdu", C.c_uint8 * PSDU_MAX)]


class TxDone(Packed):
    _fields_ = [("status", C.c_uint8), ("ack_rssi_dbm", C.c_int8), ("ack_lqi", C.c_uint8), ("ack_len", C.c_uint8),
                ("ack", C.c_uint8 * PSDU_MAX)]


class Rx(Packed):
    _fields_ = [("timestamp_us", C.c_uint64), ("channel", C.c_uint8), ("rssi_dbm", C.c_int8), ("lqi", C.c_uint8),
                ("flags", C.c_uint8), ("len", C.c_uint8), ("psdu", C.c_uint8 * PSDU_MAX)]


class Scan(Packed):
    _fields_ = [("channel", C.c_uint8), ("reserved", C.c_uint8), ("duration_ms", C.c_uint16)]


class ScanDone(Packed):
    _fields_ = [("max_rssi_dbm", C.c_int8), ("reserved", C.c_uint8 * 3)]


class Counters(C.LittleEndianStructure):
    _fields_ = [(n, C.c_uint32) for n in
                "segments overruns late preambles frames fcs_errors filtered acks_owed transmits tx_late rx_dropped".split()]


def words(*fields):
    """The fields, each padded to whole words (AIC15D4_WORDS)."""
    out = []
    for n, t in fields:
        out.append((n, t))
        if C.sizeof(t) % 4:
            out.append((f"_pad{n}", C.c_uint8 * (-C.sizeof(t) % 4)))
    return out


class Status(C.LittleEndianStructure):
    _fields_ = [("magic", C.c_uint32), ("lacks", C.c_uint32), ("rx_sensitivity_dbm", C.c_int32),
                ("config_ack", C.c_uint32), ("src_match_ack", C.c_uint32), ("tx_done_seq", C.c_uint32),
                ("scan_done_seq", C.c_uint32), ("rx_head", C.c_uint32)]


class Mailbox(C.LittleEndianStructure):
    _anonymous_ = ("st",)
    _fields_ = [("st", Status),
                ("config_seq", C.c_uint32), ("src_match_seq", C.c_uint32), ("tx_seq", C.c_uint32),
                ("scan_seq", C.c_uint32), ("rx_tail", C.c_uint32),
                *words(("config", Config), ("src_match", SrcMatch), ("tx", Tx), ("tx_done", TxDone),
                       ("scan", Scan), ("scan_done", ScanDone), ("rx", Rx * RX_SLOTS)),
                ("counters", Counters)]


def check(cc="clang", target="--target=thumbv7em-none-eabi"):
    """Fail unless every Mailbox field sits where the C header puts it on the chip."""
    asserts = [f"_Static_assert(offsetof(struct aic15d4_mailbox, {n}) == {getattr(Mailbox, n).offset}, \"{n}\");"
               for n, _ in Mailbox._fields_ if not n.startswith("_")]
    asserts += [f"_Static_assert(offsetof(struct aic15d4_mailbox, st.{n}) == {Status.__dict__[n].offset}, \"{n}\");"
                for n, _ in Status._fields_]
    asserts.append(f"_Static_assert(sizeof(struct aic15d4_mailbox) == {C.sizeof(Mailbox)}, \"size\");")
    src = '#include <stddef.h>\n#include "aic15d4_mailbox.h"\n' + "\n".join(asserts) + "\n"
    with tempfile.TemporaryDirectory() as d:
        c = Path(d) / "probe.c"
        c.write_text(src)
        r = subprocess.run([cc, target, "-fsyntax-only", "-I", str(INCLUDE), str(c)], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"mailbox layout differs from include/aic15d4_mailbox.h:\n{r.stderr}")
