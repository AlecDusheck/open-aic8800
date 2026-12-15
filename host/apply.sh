# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# Apply a built patch to the running chip with /tmp/aicmem. $1 = the patch's output directory on the unit
# (live.expect, live.seq), $2 = interface (default wlan0). Checks every hook word against the unpatched firmware first,
# writes the code, reads it all back, and writes the hook words last.
set -u
D=$1; I=${2:-wlan0}; M="/tmp/aicmem $I"
while read a v; do
  got=$($M r "$a" 1 | cut -d' ' -f2)
  [ "0x$got" = "$v" ] || { echo "hook word $a holds 0x$got, not $v: wrong firmware or already patched"; exit 1; }
done < "$D/live.expect"
nhook=$(($(wc -l < "$D/live.expect")))
total=$(($(wc -l < "$D/live.seq")))
head -n $((total - nhook)) "$D/live.seq" > "$D/code.seq"
tail -n "$nhook" "$D/live.seq" > "$D/hooks.seq"
$M s < "$D/code.seq" > /dev/null || exit 1
printf 'r %s\n' $(cut -d' ' -f2 "$D/code.seq") | $M s > "$D/readback.txt" || exit 1
paste -d' ' "$D/readback.txt" "$D/code.seq" | while read ra rv w wa wv; do
  [ "0x$rv" = "$wv" ] || { echo "readback at $wa: 0x$rv, wrote $wv"; exit 1; }
done || exit 1
$M s < "$D/hooks.seq" > /dev/null || exit 1
while read w a v; do
  got=$($M r "$a" 1 | cut -d' ' -f2)
  [ "0x$got" = "$v" ] || { echo "hook word $a reads 0x$got after writing $v"; exit 1; }
done < "$D/hooks.seq"
echo "applied $((total - nhook)) code words and $nhook hook word(s)"
