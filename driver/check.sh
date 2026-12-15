#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
# Compile aic15d4.o and the hooked rwnx_main.o against Linux 6.18's build tree from nixpkgs (on Linux, with
# Nix). $1 = the vendor's aic8800 directory (holding aic8800_fdrv and aic8800_bsp); it is copied, not changed.
set -eu
R=$(cd "$(dirname "$0")/.." && pwd)
W=$(mktemp -d)
cp -R "$1" "$W/aic8800"
cp "$R/driver/aic15d4.c" "$R/driver/aic15d4_fdrv.h" "$R/include/aic15d4.h" "$R/include/aic15d4_mailbox.h" "$W/aic8800/aic8800_fdrv/"
(cd "$W/aic8800" && patch -p1 < "$R/driver/aic8800_fdrv.patch")
K=$(nix build --no-link --print-out-paths 'nixpkgs#linuxPackages_6_18.kernel.dev')
nix shell nixpkgs#gnumake nixpkgs#gcc nixpkgs#binutils nixpkgs#elfutils nixpkgs#flex nixpkgs#bison nixpkgs#bc -c \
  make -C "$(echo "$K"/lib/modules/*/build)" M="$W/aic8800/aic8800_fdrv" W=1 aic15d4.o rwnx_main.o
echo "built in $W/aic8800/aic8800_fdrv"
