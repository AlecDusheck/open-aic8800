# open-aic8800

Patches for the vendor firmware of the AICSemi AIC8800 Wi-Fi/Bluetooth chip, and the toolchain that builds them. No open-source firmware for this chip exists, so the vendor image stays as it is: a patch is new code in C, linked into RAM the image leaves free, reached through a few hook words checked against the bytes the image holds. Patches are applied to a running chip over the driver's memory interface, so no modified image is ever distributed.

## Layout

- `targets/<image>/`: one vendor image. `target.toml` names it (URL, sha256, load address), its free RAM and its hookable tables; `symbols.ld` the vendor functions a patch may call; `firmware.h` registers and structures.
- `patches/<name>/`: one patch. C and assembly sources and `hooks.toml`, which says which table entries to point at which symbols.
- `tools/aicpatch.py`: builds a patch against a target.
- `tools/emu.py`: a Cortex-M4 emulator (Unicorn) with the capture ring and SysTick modelled, for running a patch on the Mac.
- `include/`: what the host and the radio share. `aic15d4.h` is the record format of `/dev/aic8800-15d4`; `aic15d4_mailbox.h` the mailbox in chip RAM that the driver reads and writes.
- `driver/`: `/dev/aic8800-15d4` for the vendor's Linux driver.
- `rcp/`: OpenThread's radio co-processor on `/dev/aic8800-15d4`; `tests/` its end-to-end test against a fake radio.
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

An IEEE 802.15.4 2.4 GHz radio for the RF-test firmware (`lmacfw_rf_8800d80_u02.bin`). It runs from the firmware's main loop and talks to the host through a mailbox in chip RAM (`include/aic15d4_mailbox.h`): the host writes the configuration, the source match table, transmits and energy scans, and reads received frames from a ring and the results of its requests.

- Receive: the chip's capture block records the receive path at 160 MS/s into a 32768-word ring. The radio captures in segments, keeps two samples per chip and demodulates O-QPSK as MSK while the next segment captures. Frames are filtered by PAN and address as 802.15.4-2015 says. Each frame carries the time its SFD ended (0.25 µs resolution on the radio's clock) and its RSSI, the highest reading of the receiver's energy register across the frame.
- Tuning: the radio tunes the synthesizer itself, 2 MHz above the Thread channel so the signal sits away from the receiver's DC.
- Transmit: the radio frequency-modulates the RF-test tone. O-QPSK with half-sine chips is MSK, so each chip interval is a tone 500 kHz above or below the channel centre. An assembly loop (`modulate.S`) writes the tone's frequency word once per chip and corrects the phase from SysTick, so a late write is put right on the next chip.
- ACKs: a received frame that requests one gets an Imm-ACK 192 µs after it ends, with frame pending for data requests from sources in the table (or every source with source matching off). Frames of version 2015, which want an Enh-ACK, are counted in `acks_owed` instead; the mailbox's `lacks` word says so.
- The host's transmit: an optional clear-channel check against the energy threshold, then the frame, then a wait of `macAckWaitDuration` for its ACK.
- Energy scan: the highest energy reading on a channel for the given milliseconds, with reception paused, then back to the configured channel.

RF-test command 23 (`rdwr_drvibit 1 N`), which the vendor firmware treats as a read with no effect, controls it: `N = 0` replies `RAD1` and the mailbox address, `N = 1` starts it from the main loop, `N = 2` stops it. To start it, the patch points the main loop's call to the message-queue drain at its own `radio_idle`, which drains the queue and then runs the radio; it checks that call first and refuses when it is not there. It also refuses until `set_rx` has started reception, which tuning relies on.

Test it in the emulator, which runs the patched firmware with the radio's registers modelled (`tools/radio_emu.py`):

```sh
python3 tools/test_radio.py out/ieee802154       # modelled frames: filtering, timestamps, RSSI, ACK waveform and timing
python3 tools/test_radio.py out/ieee802154 --snr-db 8 --cfo-khz -100 --cpi 1.5 --busy 8000
python3 tools/test_tx.py out/ieee802154          # transmit, ACK wait, busy channel, energy scan
python3 tools/prof.py out/ieee802154             # cycles per function on noise
```

`--cpi` sets emulated cycles per instruction, `--cfo-khz` the crystal error, `--busy` the cycles of other firmware work per main-loop pass. The transmitted waveform is compared with the O-QPSK model at the chip instants. EVM (802.15.4 allows 35%) is 3.6% at one cycle per instruction, 8.4% at 1.5 and 34% at 2.0.

Taken from the firmware's code and not yet checked on hardware: the transmit ramp and its settling time, the sign of the tone's frequency word, whether the energy register reads true while the capture runs, the tuning routine's hardware semaphores (it waits on them without a timeout) and the microsecond counter behind the vendor's delays. At low SNR the receiver misses frames a hardware radio would decode: at 8 dB with 100 kHz of crystal error the test misses one of its six frames.

The RF-test firmware replaces the Wi-Fi firmware, so Wi-Fi is down while the radio runs.

## The driver (`driver`)

`driver/aic15d4.c` serves `/dev/aic8800-15d4` from the vendor's full driver (`aic8800_fdrv`) when `aic8800_bsp` loaded the RF-test firmware (`testmode=1`). To build it in, copy it with `driver/aic15d4_fdrv.h`, `include/aic15d4.h` and `include/aic15d4_mailbox.h` into `aic8800_fdrv/` and apply `driver/aic8800_fdrv.patch`, which adds it to the Makefile and registers it once the chip is up. The firmware file `aic15d4.aicp` must be where `request_firmware` finds it.

Opening the device applies the patch from the firmware file `aic15d4.aicp` (`live.aicp` from `aicpatch`) unless the chip already runs it, starts RF-test reception, and hooks the radio into the main loop. A kernel thread polls the mailbox's status words every millisecond and turns what the radio did into records; writes go into the mailbox. Any failed chip access ends the session with its error. Closing unhooks the radio. Block reads go 120 bytes at a time: the firmware refuses to send the host a message with more than 128 bytes of parameters. `driver/check.sh <vendor aic8800 dir>` compiles it against Linux 6.18. `tools/test_driver.py out/ieee802154` runs it on the Mac against the emulated firmware, with the kernel and the vendor driver stubbed (`tests/driver/shim.h`): it applies the patch to an unpatched chip, holds a request until the radio has applied the one before, passes on a received frame, a transmit's completion and a scan's result, and unhooks on close. It has not run on a chip yet.

## OpenThread (`rcp`)

`ot-aic8800-rcp` is OpenThread's radio co-processor app on our platform, for the posix host stack: `ot-daemon` or `ot-cli` with `spinel+hdlc+forkpty://ot-aic8800-rcp?forkpty-arg=/dev/aic8800-15d4`. It reads and writes the records of `include/aic15d4.h`. OpenThread does retries, CSMA-CA backoff and frame security; the radio does what must be timed on the chip.

```sh
cmake -S rcp -B ../rcp-build -G Ninja && ninja -C ../rcp-build
python3 tests/rcp_attach.py ../rcp-build        # Linux: attaches through tests/fake_radio.c, becomes a router, pings
```

The build fetches OpenThread at a pinned commit. The test needs `SOCK_SEQPACKET` Unix sockets, which macOS lacks. Still missing: the radio's clock in received frames (the RCP stamps them on arrival), an RSSI reading outside energy scans, Enh-ACKs and CSL.

## Licence

GPL-2.0-only. The vendor firmware is not part of this repository.
