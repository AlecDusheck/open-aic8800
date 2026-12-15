# open-aic8800

Patches for the vendor firmware of the AICSemi AIC8800 Wi-Fi/Bluetooth chip, and the toolchain that builds them. No open-source firmware for this chip exists, so the vendor image stays as it is: a patch is new code in C, linked into RAM the image leaves free, reached through a few hook words checked against the bytes the image holds. Patches are applied to a running chip over the driver's memory interface, so no modified image is ever distributed.

## Layout

- `targets/<image>/`: one vendor image. `target.toml` names it (URL, sha256, load address), its free RAM and its hookable tables; `symbols.ld` the vendor functions a patch may call; `firmware.h` registers and structures.
- `patches/<name>/`: one patch. C and assembly sources and `hooks.toml`, which says which table entries to point at which symbols.
- `tools/aicpatch.py`: builds a patch against a target.
- `tools/emu.py`: a Cortex-M4 emulator (Unicorn) with the capture ring and SysTick modelled, for running a patch on the Mac.
- `include/`: what the host and the radio share. `aic15d4.h` is the record format of `/dev/aic8800-15d4`; `aic15d4_mailbox.h` the mailbox in chip RAM that the driver reads and writes.
- `host/`: tools for the Linux host that runs the chip. `aicmem` reads and writes chip memory, `aicpriv` sends the driver's RF-test commands, `apply.sh` applies a built patch.

## Build a patch

```sh
nix develop
mkdir -p firmware
curl -fLo firmware/lmacfw_rf_8800d80_u02.bin "$(sed -n 's/^url = "\(.*\)"/\1/p' targets/lmacfw_rf_8800d80_u02/target.toml)"
python3 tools/aicpatch.py targets/lmacfw_rf_8800d80_u02 patches/ieee802154 --fw firmware/lmacfw_rf_8800d80_u02.bin -o out/ieee802154
```

`aicpatch` refuses an image whose sha256 differs from `target.toml`. It writes the patched image, `live.seq` and `live.expect` (to apply to a running chip), `revert.seq`, `symbols.txt`, `patch.elf` and `patch.map` to `out/ieee802154`.

## The 802.15.4 radio (`patches/ieee802154`)

An IEEE 802.15.4 2.4 GHz radio for the RF-test firmware (`lmacfw_rf_8800d80_u02.bin`). The chip's capture block records the receive path at 160 MS/s into a 32768-word ring. The radio captures in segments, keeps two samples per chip, and demodulates O-QPSK as MSK while the next segment captures. It runs from the firmware's main loop and talks to the host through a mailbox in chip RAM (`include/aic15d4_mailbox.h`): the host writes the configuration and the source match table, and reads received frames from a ring. Frames are filtered by PAN and address as 802.15.4-2015 says, and data requests are matched against the source table for the frame-pending bit.

RF-test command 23 (`rdwr_drvibit 1 N`), which the vendor firmware treats as a read with no effect, controls it: `N = 0` replies `RAD1` and the mailbox address, `N = 1` starts it from the main loop, `N = 2` stops it. To start it, the patch points the main loop's call to the message-queue drain at its own `radio_idle`, which drains the queue and then runs the radio; it checks that call first and refuses when it is not there.

The mailbox's `lacks` word says what is still missing: transmit (so also ACKs), tuning (the host tunes with `set_rx`) and signal levels.

Test it in the emulator against modelled frames with different addresses:

```sh
python3 tools/test_radio.py out/ieee802154                    # Thread channel 2 MHz below the tuned centre
python3 tools/test_radio.py out/ieee802154 --snr-db 8 --cpi 1.5 --offset-mhz 3 --busy 8000
python3 tools/prof.py out/ieee802154                          # cycles per function on noise
```

`--cpi` sets emulated cycles per instruction, `--offset-mhz` the Thread centre against the tuned one, `--cfo-khz` the crystal error, `--busy` the cycles of other firmware work per main-loop pass.

The radio tunes to a Wi-Fi channel a whole number of MHz from the Thread channel: 2 MHz above it for channels 12 to 24, channel 1 for 11, 13 for 25 and 14 for 26. It has no channel filter, so it hears a transmitter on neighbouring channels too: on hardware one nearby device decoded cleanly on channels 18 to 26.

The RF-test firmware replaces the Wi-Fi firmware, so Wi-Fi is down while the radio runs.

## Licence

GPL-2.0-only. The vendor firmware is not part of this repository.
