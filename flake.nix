# SPDX-License-Identifier: MIT
{
  description = "SoftMAC firmware and driver for the AIC8800D80";

  inputs.nixpkgs.url = "nixpkgs";
  inputs.rust-overlay = {
    url = "github:oxalica/rust-overlay";
    inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { self, nixpkgs, rust-overlay }:
    let
      system = "x86_64-linux";
      pkgs = import nixpkgs {
        inherit system;
        overlays = [ rust-overlay.overlays.default ];
      };
      # pyelftools: fw/mkimage.py
      py = pkgs.python3.withPackages (p: [ p.pyelftools ]);
      # The firmware we write (fw/): Rust for the chip's Cortex-M4F, no_std.
      rust = pkgs.rust-bin.stable.latest.default.override {
        targets = [ "thumbv7em-none-eabihf" ];
        extensions = [ "rust-src" "llvm-tools-preview" ];
      };
    in {
      devShells.${system} = {
        default = pkgs.mkShell {
          packages = [
            pkgs.gcc-arm-embedded   # arm-none-eabi-{gcc,objdump,objcopy,nm}: the chip is a Cortex-M4F
            pkgs.binutils           # strings, readelf for host-side files
            pkgs.llvmPackages.clang-unwrapped  # cross-compiling small tools for the board (aarch64 musl,
            pkgs.lld                           # against a sysroot of the board's system: tools/board-cc)
            pkgs.xxd
            pkgs.file
            pkgs.git
            py
            rust                    # cargo/rustc with core for thumbv7em-none-eabihf
          ];
        };
      };
    };
}
