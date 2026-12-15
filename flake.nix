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

      # For an aarch64 Linux host with the aic8800 driver, linked statically so they run from anywhere:
      #   host    aicmem and aicpriv (lab chip access) and apply.sh
      #   thread  OpenThread's posix host stack (ot-daemon, ot-ctl) and ot-aic8800-rcp, whose radio is
      #           /dev/aic8800-15d4; settings in /var/lib/thread
      packages = forAll (
        pkgs:
        let
          cross = pkgs.pkgsCross.aarch64-multiplatform.pkgsStatic;
          openthread = pkgs.fetchFromGitHub {
            owner = "openthread";
            repo = "openthread";
            rev = "0ac4ff7a7c808b9b70d0c91b03a65154ec3a97a3"; # as rcp/CMakeLists.txt
            fetchSubmodules = true; # mbedtls
            hash = "sha256-SNsltYagFOcwer0t8Cb4R0eYe4jNwYx2J+9rKObQWi0=";
          };
        in
        {
          host = cross.stdenv.mkDerivation {
            name = "aic8800-host-tools";
            src = ./host;
            buildPhase = "$CC -O2 -Wall -o aicmem aicmem.c && $CC -O2 -Wall -o aicpriv aicpriv.c";
            installPhase = "install -Dm755 -t $out/bin aicmem aicpriv && install -Dm755 -t $out/share apply.sh thread-up.sh thread-test.sh";
          };
          thread = cross.stdenv.mkDerivation {
            name = "aic8800-thread";
            src = lib.fileset.toSource {
              root = ./.;
              fileset = lib.fileset.unions [
                ./rcp
                ./include
              ];
            };
            nativeBuildInputs = [
              pkgs.cmake
              pkgs.ninja
              pkgs.python3
            ];
            dontUseCmakeConfigure = true;
            buildPhase = ''
              cross="-DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=aarch64 -DCMAKE_AR=$(command -v $AR) -DCMAKE_RANLIB=$(command -v $RANLIB)"
              cmake -S ${openthread} -B daemon -G Ninja $cross -DCMAKE_BUILD_TYPE=Release -DOT_PLATFORM=posix \
                -DOT_DAEMON=ON -DOT_FTD=ON -DOT_MTD=OFF -DOT_RCP=OFF -DOT_READLINE=OFF -DBUILD_TESTING=OFF \
                -DOT_PACKAGE_VERSION=${builtins.substring 0 7 openthread.rev} \
                -DOT_POSIX_SETTINGS_PATH='"/var/lib/thread"'
              ninja -C daemon ot-daemon ot-ctl
              cmake -S rcp -B rcp-build -G Ninja $cross -DCMAKE_BUILD_TYPE=Release \
                -DFETCHCONTENT_SOURCE_DIR_OPENTHREAD=${openthread} -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
                -DOT_PACKAGE_VERSION=${builtins.substring 0 7 openthread.rev}
              ninja -C rcp-build ot-rcp
            '';
            installPhase = "install -Dm755 -t $out/bin daemon/src/posix/ot-daemon daemon/src/posix/ot-ctl rcp-build/ot-aic8800-rcp";
          };
        }
      );
    };
}
