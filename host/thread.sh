# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# Receive 802.15.4 frames on Thread channel $1 with patches/thread applied (host/apply.sh).
#   thread.sh CHANNEL [RUNS] [DIR]
# RUNS receive commands of cfg.segments capture segments each (about 0.2 s); DIR holds the build's
# symbols.txt (default /tmp/thread). Prints each frame: time (us), length, CRC, polarity, symbol errors, PSDU.
set -u
K=$1; RUNS=${2:-25}; D=${3:-/tmp/thread}; I=wlan0
M="/tmp/aicmem $I"; P="/tmp/aicpriv $I"
sym() { awk -v n="$1" '$1 == n { print $2 }' "$D/symbols.txt"; }
word() { $M r "$(printf 0x%x "$1")" 1 | cut -d' ' -f2; }

# The Wi-Fi channel the receiver tunes to. Across one chip an offset of a whole number of MHz turns the
# phase a whole number of half turns: even multiples look centred, odd ones invert the polarity, which the
# preamble search detects.
case $K in
11) C=1 ;;
25) C=13 ;;
26) C=14 ;;
*) [ "$K" -ge 12 ] && [ "$K" -le 24 ] || { echo "Thread channels are 11..26"; exit 1; }; C=$((K - 11)) ;;
esac

ip link set "$I" up || exit 1
ping=$($P rdwr_drvibit 1 0)
echo "$ping" | grep -q "hex: 54 48 52 31" || { echo "patch not answering: $ping"; exit 1; }
STATS=$(sym stats); FR=$(sym frames)
[ -n "$STATS" ] && [ -n "$FR" ] || { echo "no stats/frames in $D/symbols.txt"; exit 1; }
$P set_rx "$C" 0 > /dev/null
echo "Thread channel $K on Wi-Fi channel $C"

seen=$((0x$(word $((STATS + 20)))))
for r in $(seq "$RUNS"); do
  $P rdwr_drvibit 1 1 > /dev/null || { echo "receive command failed"; break; }
  n=$((0x$(word $((STATS + 20)))))
  while [ "$seen" -lt "$n" ]; do
    set -- $($M r "$(printf 0x%x $((FR + (seen % 16) * 136)))" 34 | cut -d' ' -f2)
    t=$((0x$1)); h=$((0x$2)); len=$((h & 0xff)); shift 2
    psdu=; i=0
    for w in "$@"; do
      for sh in 0 8 16 24; do
        [ "$i" -lt "$len" ] && psdu=$psdu$(printf %02x $(((0x$w >> sh) & 0xff)))
        i=$((i + 1))
      done
    done
    echo "frame t=$((t / 4))us len=$len crc_ok=$(((h >> 8) & 0xff)) pol=$(((h >> 16) & 0xff)) errs=$(((h >> 24) & 0xff)) psdu=$psdu"
    seen=$((seen + 1))
  done
done
$P set_rxstop > /dev/null
echo "segments samples overruns preambles sfds frames crc_ok max_decode late"
for w in $($M r "$STATS" 9 | cut -d' ' -f2); do printf '%d ' "0x$w"; done
echo
