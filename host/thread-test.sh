#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# The radio's first checks over the air, after thread-up.sh. $1 = its directory.
#   energy scan   the receiver's energy register reads (a channel under Wi-Fi reads higher)
#   active scan   transmit works: Thread routers nearby answer our beacon requests
#   discover      MLE both ways: joinable networks answer a discovery request
# Then the whole mailbox, for tools/mbdump.py (with aicmem and aicpriv in the same directory, from
# nix build .#host), and OpenThread's log.
set -u
C="$1/ot-ctl"
$C state
$C ifconfig up
echo "== energy scan (dBm per channel)"; $C scan energy 100
echo "== active scan"; $C scan
echo "== discover"; $C discover
if [ -x "$1/aicpriv" ] && [ -x "$1/aicmem" ]; then
  # The patch's ping (rdwr_drvibit 1 0) replies "RAD1" and then the mailbox address, little-endian.
  set -- $("$1/aicpriv" wlan0 rdwr_drvibit 1 0 | sed 's/.*hex://')
  MB=$((0x$8$7$6$5))
  echo "== mailbox at $(printf 0x%x $MB) (decode on the Mac: tools/mbdump.py)"
  "$1/aicmem" wlan0 r $MB 426
fi
journalctl -u lab-ot-daemon --no-pager | tail -30
