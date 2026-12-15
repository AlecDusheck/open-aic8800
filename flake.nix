# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
{
  description = "Patches for the AIC8800 Wi-Fi chip's vendor firmware";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";

  outputs =
    { self, nixpkgs }:
    let
      inherit (nixpkgs) lib;
      forAll = f: lib.genAttrs [ "aarch64-darwin" "x86_64-linux" ] (system: f nixpkgs.legacyPackages.${system});
    in
    {
      # clang and ld.lld for the chip's Cortex-M4; Python for aicpatch, the emulator and the PHY model;
      # CMake and Ninja for the OpenThread RCP and its tests (built with the host's C compiler).
      devShells = forAll (pkgs: {
        default = pkgs.mkShellNoCC {
          packages = [
            pkgs.llvmPackages.clang-unwrapped
            pkgs.lld
            pkgs.cmake
            pkgs.ninja
            (pkgs.python3.withPackages (p: [
              p.capstone
              p.numpy
              p.unicorn
            ]))
          ];
        };
      });

      # aicmem and aicpriv for an aarch64 Linux host with the aic8800 driver, linked statically.
      packages = forAll (pkgs: {
        host = pkgs.pkgsCross.aarch64-multiplatform.pkgsStatic.stdenv.mkDerivation {
          name = "aic8800-host-tools";
          src = ./host;
          buildPhase = "$CC -O2 -Wall -o aicmem aicmem.c && $CC -O2 -Wall -o aicpriv aicpriv.c";
          installPhase = "install -Dm755 -t $out/bin aicmem aicpriv && install -Dm755 -t $out/share apply.sh thread.sh";
        };
      });
    };
}
