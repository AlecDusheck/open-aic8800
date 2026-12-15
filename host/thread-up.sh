#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# Restart the AIC8800 on the RF-test firmware and start OpenThread on its 802.15.4 radio. For the Gemba lab
# kernel (aic8800_fdrv.lab_power, aic8800_bsp.fw_lab_dir, aic15d4 built in). $1 = a directory holding
#   rf/lmacfw_rf_8800d80_u02.bin, rf/aic_userconfig_8800d80.txt   the vendor's RF-test firmware
#   aic15d4.aicp                                                 the radio patch (aicpatch's live.aicp)
#   ot-daemon ot-ctl ot-aic8800-rcp                              nix build .#thread
# OpenThread logs to the journal under the unit lab-ot-daemon. Wi-Fi is down until the next reload.
set -eu
D=$1
P=/sys/module/aic8800_fdrv/parameters/lab_power
H=$(basename "$(readlink -f /sys/bus/platform/devices/104d0000.mmc)")
DRV=$(basename "$(readlink -f /sys/bus/platform/devices/104d0000.mmc/driver)")
systemctl stop lab-ot-daemon 2>/dev/null || true
systemctl stop gemba-hotspotd 2>/dev/null || true
# With the hotspot down and no video source, vind reboots the unit after its stall back-off.
systemctl stop gemba-vind
# A stop after a failed start crashes the kernel.
[ -e /sys/class/net/wlan0 ] || { echo "no wlan0: the last start failed; reboot first"; exit 1; }
echo 0 > $P
echo "$H" > /sys/bus/platform/drivers/"$DRV"/unbind
echo "$H" > /sys/bus/platform/drivers/"$DRV"/bind
echo "$D" > /sys/module/firmware_class/parameters/path
printf '%s\0' rf > /sys/module/aic8800_bsp/parameters/fw_lab_dir
echo 1 > /sys/devices/platform/aic-bsp/aicbsp_info/cpmode
echo 1 > $P
[ -c /dev/aic8800-15d4 ] || { echo "no /dev/aic8800-15d4 after the restart:"; dmesg | grep -iE "aic15d4|testmode|fail" | tail; exit 1; }
mkdir -p /var/lib/thread
systemd-run --unit=lab-ot-daemon --collect "$D/ot-daemon" -I wpan0 -d 5 \
  "spinel+hdlc+forkpty://$D/ot-aic8800-rcp?forkpty-arg=/dev/aic8800-15d4"
echo "started lab-ot-daemon; next: thread-test.sh $D"
