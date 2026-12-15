#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""Build a patch against a vendor firmware image.

    aicpatch.py TARGET_DIR PATCH_DIR --fw FIRMWARE.bin -o OUT_DIR

Compiles the patch's .c and .S files for the target CPU, links them into the target's free RAM against its
symbols.ld, and applies the patch's hooks (hooks.toml), each checked against the bytes it expects in the vendor
image. Writes to OUT_DIR:
    <firmware file>   the vendor image with the patch code appended and the hooks applied
    live.seq          aicmem sequence that writes the patch code, then the hook words, into a running chip
    live.expect       "ADDR WORD" for each hook word as the unpatched firmware holds it
    revert.seq        aicmem sequence that puts the hook words back
    live.aicp         the same for the driver (driver/aic15d4.c), little-endian words: "AICP", the hook count,
                      {address, unpatched word, patched word} per hook, the code address, its word count, the code
    symbols.txt       "NAME ADDRESS" for the patch's global symbols, for host scripts
    patch.elf, patch.map
"""
import argparse
import hashlib
import struct
import subprocess
import sys
import tomllib
from pathlib import Path

CC = "clang"
LD = "ld.lld"
CFLAGS = ["--target=thumbv7em-none-eabi", "-mthumb", "-O2", "-ffreestanding", "-fno-builtin", "-nostdlib",
          "-ffunction-sections", "-fdata-sections", "-Wall", "-Wextra", "-Werror"]


def fail(msg):
    sys.exit(f"aicpatch: {msg}")


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        fail(f"{' '.join(map(str, cmd))}\n{r.stdout}{r.stderr}")


def elf(path):
    """Loaded sections [(addr, bytes)] (.noinit left out, .bss as zeros) and symbols {name: value} of a
    32-bit little-endian ELF."""
    d = path.read_bytes()
    shoff, = struct.unpack_from("<I", d, 0x20)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 0x2E)
    sh = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
    names = sh[shstrndx][4]
    secs, syms = [], {}
    for s in sh:
        name = d[names + s[0]:].split(b"\0", 1)[0].decode()
        if s[2] & 2 and s[5] and not name.startswith(".noinit"):  # SHF_ALLOC
            secs.append((s[3], bytes(s[5]) if s[1] == 8 else d[s[4]:s[4] + s[5]]))  # SHT_NOBITS
        if s[1] == 2:  # SHT_SYMTAB
            strtab = sh[s[6]][4]
            for j in range(s[5] // 16):
                n, value = struct.unpack_from("<II", d, s[4] + j * 16)
                n = d[strtab + n:].split(b"\0", 1)[0].decode()
                if n:
                    syms[n] = value
    return secs, syms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", type=Path)
    ap.add_argument("patch", type=Path)
    ap.add_argument("--fw", type=Path, required=True)
    ap.add_argument("-o", "--out", type=Path, required=True)
    a = ap.parse_args()

    t = tomllib.loads((a.target / "target.toml").read_text())
    hooks = tomllib.loads((a.patch / "hooks.toml").read_text()).get("hook", [])
    fw = a.fw.read_bytes()
    if hashlib.sha256(fw).hexdigest() != t["sha256"]:
        fail(f"{a.fw} is not {t['file']} (sha256 {t['sha256']})")
    load = t["load"]
    lo, hi = t["free"]
    if load + len(fw) > lo:
        fail(f"free region {lo:#x} overlaps the image (ends {load + len(fw):#x})")

    a.out.mkdir(parents=True, exist_ok=True)
    objs = []
    for src in [*sorted(a.patch.glob("*.[cS]")), Path(__file__).parent / "rt" / "rt.c"]:
        o = a.out / (src.name + ".o")
        run([CC, *CFLAGS, f"-mcpu={t.get('cpu', 'cortex-m4')}", "-I", a.target, "-I", a.patch, "-I", Path(__file__).parent.parent / "include", "-c", src, "-o", o])
        objs.append(o)
    ld = a.out / "link.ld"
    ld.write_text(f"""MEMORY {{ PATCH (rwx) : ORIGIN = {lo:#x}, LENGTH = {hi - lo:#x} }}
INCLUDE "{(a.target / 'symbols.ld').resolve()}"
SECTIONS {{
  .text : {{ *(.text*) *(.rodata*) }} > PATCH
  .data : {{ *(.data*) }} > PATCH
  .bss : {{ *(.bss*) *(COMMON) }} > PATCH
  /* Not loaded and not cleared: buffers the code fills before reading. */
  .noinit (NOLOAD) : {{ *(.noinit*) }} > PATCH
  /DISCARD/ : {{ *(.ARM.exidx*) *(.comment) }}
}}
""")
    out_elf = a.out / "patch.elf"
    roots = [f"--undefined={h['target']}" for h in hooks]  # what the hooks reach is all that is kept
    run([LD, "-T", ld, "--gc-sections", *roots, "-Map", a.out / "patch.map", "-o", out_elf, *objs])
    segs, syms = elf(out_elf)
    if not segs:
        fail("the patch has no code")
    start = min(s for s, _ in segs)
    end = max(s + len(b) for s, b in segs)
    blob = bytearray(end - start)
    for s, b in segs:
        blob[s - start:s - start + len(b)] = b
    blob += bytes(-len(blob) % 4)
    if start < lo or start + len(blob) > hi:
        fail(f"patch code {start:#x}..{start + len(blob):#x} is outside the free region")

    img = bytearray(fw) + bytes(start - load - len(fw)) + blob
    words = {}  # hook word address -> (original, patched)
    for h in hooks:
        tbl = t["tables"][h["table"]]
        if tbl["kind"] != "tbh" or not 0 <= h["index"] < tbl["count"]:
            fail(f"hook {h}: bad table or index")
        if h["target"] not in syms:
            fail(f"hook {h}: no symbol {h['target']} in the patch")
        dest = syms[h["target"]] & ~1
        off = (dest - tbl["base"]) // 2
        if dest % 2 or not 0 <= off <= 0xFFFF:
            fail(f"hook {h}: {h['target']} at {dest:#x} is out of tbh range from {tbl['base']:#x}")
        addr = tbl["base"] + 2 * h["index"]
        cur, = struct.unpack_from("<H", fw, addr - load)
        if cur != h["expect"]:
            fail(f"hook {h}: firmware holds {cur:#06x} at {addr:#x}, hooks.toml expects {h['expect']:#06x}")
        struct.pack_into("<H", img, addr - load, off)
        w = addr & ~3
        words[w] = (struct.unpack_from("<I", fw, w - load)[0], struct.unpack_from("<I", img, w - load)[0])

    name = t["file"]
    (a.out / name).write_bytes(img)
    seq = [f"w {start + i:#010x} {struct.unpack_from('<I', blob, i)[0]:#010x}" for i in range(0, len(blob), 4)]
    seq += [f"w {w:#010x} {new:#010x}" for w, (_, new) in sorted(words.items())]
    (a.out / "live.seq").write_text("\n".join(seq) + "\n")
    (a.out / "live.expect").write_text("".join(f"{w:#010x} {old:#010x}\n" for w, (old, _) in sorted(words.items())))
    glob = sorted((v, k) for k, v in syms.items() if lo <= v < hi and not k.startswith("$") and "." not in k)
    (a.out / "symbols.txt").write_text("".join(f"{k} {v:#010x}\n" for v, k in glob))
    live = struct.pack("<4sI", b"AICP", len(words))
    live += b"".join(struct.pack("<III", w, old, new) for w, (old, new) in sorted(words.items()))
    (a.out / "live.aicp").write_bytes(live + struct.pack("<II", start, len(blob) // 4) + blob)
    (a.out / "revert.seq").write_text("".join(f"w {w:#010x} {old:#010x}\n" for w, (old, _) in sorted(words.items())))
    print(f"patch code {start:#x}..{start + len(blob):#x} ({len(blob)} bytes), {len(hooks)} hook(s); {a.out / name}")


if __name__ == "__main__":
    main()
