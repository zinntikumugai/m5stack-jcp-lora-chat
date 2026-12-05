# AGENTS.md - working rules for this repository

Read this before touching code. These rules exist because this firmware
transmits radio waves under a Japanese certification whose conditions are
narrow (922.0-923.4 MHz / 8 channels, TX caps of 5 mW for Cap LoRa-1262 and
8 mW for Stamp LoRa-1262).

## Radio safety rules (non-negotiable)

1. Frequencies come only from `jcp1_core::phy::channel_freq_hz` (the 8
   certified channels). Never hard-code a frequency anywhere else, and never
   copy default parameters from vendor samples (they use 868 MHz / 22 dBm,
   which are outside the certification).
2. Every transmission goes through the TX gate in `jcp1_core::gate`
   (time-on-air check + airtime budget) and a carrier-sense (LBT) check in
   platform code. No direct radio TX calls elsewhere.
3. TX power comes only from `jcp1_core::phy::Profile`. No user-facing
   TX power setting.
4. No automatic or periodic transmissions (no beacons, no auto-HELLO,
   no auto-relay). Transmission is user-initiated or a direct response
   (ACK/PONG) only.
5. Default builds have TX disabled (`tx-enabled` cargo feature off).
   Enabling TX is a deliberate, reviewed step per milestone.

## Code rules

- `crates/jcp1-core` stays `no_std` and dependency-free unless a change is
  justified in the PR description. All protocol behaviour changes must
  update `spec/SPEC.md` and the test vectors in the same PR.
- One writer per crate at a time. Coordinate through the maintainer agent.
- Host-side tests (`cargo test`) must pass before any firmware build is
  considered good.

## Build environment rules (dev VM muse-dev-1)

- This VM is shared between projects. Check the resource log
  (`~/logs/resources.log`) before heavy work.
- Heavy builds run through `~/bin/heavy-build.sh` (machine-wide build lock).
- Rust is managed by mise (see `mise.toml`); the xtensa `esp` toolchain
  comes from espup (`~/export-esp.sh`).
- Do not install system packages (sudo is the owner's job).
