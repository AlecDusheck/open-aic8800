# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# Listen on each Thread channel; $1 = receive commands per channel. Counters in thread.sh's last line are
# cumulative, so print them after each channel.
for k in $(seq 11 26); do
  echo "== channel $k"
  sh "$(dirname "$0")/thread.sh" $k ${1:-40} /tmp/thread 2>&1 | grep -E "^frame|^[0-9]+ |not answering|failed|Thread channel"
done
