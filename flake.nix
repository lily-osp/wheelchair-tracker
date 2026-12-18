# Development environment for the ESP32-C3 tracker firmware.
#
#   nix develop            # toolchain (pinned by firmware_rs/rust-toolchain.toml), espflash
#   nix run .#flash        # build + flash + monitor the board
#   nix run .#monitor      # monitor only
#
# Rust is pinned by firmware_rs/rust-toolchain.toml via rust-overlay, so every
# developer gets the same rustc with the riscv32imc target preinstalled.
{
  description = "wheelchair-tracker: ESP32-C3 + SIM7600 Rust firmware";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { self, nixpkgs, rust-overlay }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAll = f: builtins.listToAttrs
        (builtins.map (s: { name = s; value = f s; }) systems);
    in
    {
      devShells = forAll (system:
        let
          pkgs = import nixpkgs {
            inherit system;
            overlays = [ (import rust-overlay) ];
          };
          toolchain = pkgs.rust-bin.fromRustupToolchainFile
            ./firmware_rs/rust-toolchain.toml;
        in
        {
          default = pkgs.mkShell {
            packages = [
              toolchain
              pkgs.espflash
              pkgs.rust-analyzer
            ];
            env.RUST_SRC_PATH =
              "${toolchain}/lib/rustlib/src/rust/library/src";
          };
        });

      apps = forAll (system:
        let
          pkgs = import nixpkgs {
            inherit system;
            overlays = [ (import rust-overlay) ];
          };
          toolchain = pkgs.rust-bin.fromRustupToolchainFile
            ./firmware_rs/rust-toolchain.toml;
          fw = "firmware_rs/target/riscv32imc-unknown-none-elf/debug/firmware_rs";
          probe = "firmware_rs/target/riscv32imc-unknown-none-elf/debug/modem_probe";
          # Build from firmware_rs/ so its .cargo/config.toml (C3 target,
          # rustflags, esp-config) is discovered; `--manifest-path` from the
          # repo root silently builds for the host instead.
          flash = pkgs.writeShellScript "flash" ''
            set -euo pipefail
            export PATH="${toolchain}/bin:${pkgs.espflash}/bin:$PATH"
            [ -d firmware_rs ] || { echo "run from the wheelchair-tracker repo root" >&2; exit 1; }
            (cd firmware_rs && cargo build --bin firmware_rs)
            exec espflash flash --chip esp32c3 --monitor ${fw}
          '';
          probe_app = pkgs.writeShellScript "probe" ''
            set -euo pipefail
            export PATH="${toolchain}/bin:${pkgs.espflash}/bin:$PATH"
            [ -d firmware_rs ] || { echo "run from the wheelchair-tracker repo root" >&2; exit 1; }
            (cd firmware_rs && cargo build --bin modem_probe)
            exec espflash flash --chip esp32c3 --monitor ${probe}
          '';
        in
        {
          flash = {
            type = "app";
            program = toString flash;
          };
          probe = {
            type = "app";
            program = toString probe_app;
          };
          monitor = {
            type = "app";
            program = toString (pkgs.writeShellScript "monitor" ''
              exec ${pkgs.espflash}/bin/espflash monitor --chip esp32c3 "''${1:-/dev/ttyACM0}"
            '');
          };
        });
    };
}
