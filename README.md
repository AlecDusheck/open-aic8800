# open-aic8800

Patches for the vendor firmware of the AICSemi AIC8800 Wi-Fi/Bluetooth chip, and the toolchain that builds them. No open-source firmware for this chip exists, so the vendor image stays as it is: a patch is new code in C, linked into RAM the image leaves free, reached through a few hook words checked against the bytes the image holds. Patches are applied to a running chip over the driver's memory interface, so no modified image is ever distributed.

## Layout

- `targets/<image>/`: one vendor image. `target.toml` names it (URL, sha256, load address), its free RAM and its hookable tables; `symbols.ld` the vendor functions a patch may call; `firmware.h` registers and structures.
- `patches/<name>/`: one patch. C and assembly sources and `hooks.toml`, which says which table entries to point at which symbols.
- `tools/aicpatch.py`: builds a patch against a target.
- `tools/emu.py`: a Cortex-M4 emulator (Unicorn) with the capture ring and SysTick modelled, for running a patch on the Mac.
- `host/`: tools for the Linux host that runs the chip. `aicmem` reads and writes chip memory, `aicpriv` sends the driver's RF-test commands, `apply.sh` applies a built patch, `thread.sh` runs the Thread receiver.

## Build a patch

```sh
nix develop
mkdir -p firmware
curl -fLo firmware/lmacfw_rf_8800d80_u02.bin "$(sed -n 's/^url = "\(.*\)"/\1/p' targets/lmacfw_rf_8800d80_u02/target.toml)"
python3 tools/aicpatch.py targets/lmacfw_rf_8800d80_u02 patches/thread --fw firmware/lmacfw_rf_8800d80_u02.bin -o out/thread
```

`aicpatch` refuses an image whose sha256 differs from `target.toml`. It writes the patched image, `live.seq` and `live.expect` (to apply to a running chip), `revert.seq`, `symbols.txt`, `patch.elf` and `patch.map` to `out/thread`.

## The Thread receiver (`patches/thread`)

An IEEE 802.15.4 2.4 GHz receiver for the RF-test firmware (`lmacfw_rf_8800d80_u02.bin`). The chip's capture block records the receive path at 160 MS/s into a 32768-word ring. The patch captures in segments, keeps two samples per chip, and demodulates O-QPSK as MSK while the next segment captures. It is reached through RF-test command 23 (`rdwr_drvibit`), which the vendor firmware treats as a read with no effect.

Test it in the emulator against modelled frames:

```sh
python3 tools/test_thread.py out/thread                  # 3 frames, Thread channel 2 MHz below the tuned centre
python3 tools/test_thread.py out/thread --snr-db 8 --phase 20 --cpi 1.25 --offset-mhz -7
```

`--cpi` sets emulated cycles per instruction, `--phase` the sample grid against the chips, `--offset-mhz` the Thread centre against the tuned one, `--cfo-khz` the crystal error.

On the host, with the RF-test firmware loaded, the driver up as `wlan0`, `aicmem` and `aicpriv` in `/tmp`, and the build output in `/tmp/thread`:

```sh
sh apply.sh /tmp/thread
sh thread.sh 15 25 /tmp/thread   # Thread channel 15, 25 receive commands
sh scan.sh 100                   # channels 11 to 26, 100 receive commands each
```

`thread.sh` prints each frame (time, length, CRC, polarity, symbol errors, PSDU) and the receiver's counters: `overruns` and `late` count segments whose decoding fell behind the capture.

The receiver has no channel filter: any offset of a whole number of MHz decodes as if centred, so it hears a transmitter on neighbouring channels too: one nearby device decoded cleanly on channels 18 to 26. The polarity of a frame tells odd from even channel distance.

The RF-test firmware replaces the Wi-Fi firmware, so Wi-Fi is down while the receiver runs.

## Licence

GPL-2.0-only. The vendor firmware is not part of this repository.
