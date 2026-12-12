# m5stack-jcp-lora-chat

Short-text chat over raw LoRa for M5Stack devices, designed to stay inside
the Japanese radio certification conditions of the radio modules it runs on
(Cap LoRa-1262 / Stamp LoRa-1262: 922.0-923.4 MHz, certified TX caps).

- Protocol: **JCP** - see [spec/SPEC.md](spec/SPEC.md) (Part 1: protocol,
  Part 2: Cardputer ADV application).
- Primary use: short messages between friends at event venues / indoors.
- Implementation language: Rust (from the start). The protocol core is a
  single `no_std` crate shared by all devices.

## Layout

| Path | Contents |
|---|---|
| `spec/` | Protocol + application specification, test vectors |
| `crates/jcp1-core/` | Protocol core (frame codec, PHY profile, TX gate) |
| `crates/jcp1-chat/` | Chat state shared by the ADV and Zero apps (routing, DM/ACK, log, commands, wire encoder) |
| `firmware/adv/` | Cardputer ADV firmware (ESP32-S3, esp-idf-svc) |
| `firmware/core2/` | Core2 firmware (ESP32, Module13.2 M149) |
| `zero/` | Cardputer Zero daemon (Linux) |
| `tools/` | Host-side tools (log analysis etc.) |

## Development

- Heavy builds run on the shared dev VM `muse-dev-1` under `~/projects/`,
  through the build-lock wrapper (see AGENTS.md).
- Rust toolchain is managed by mise (`mise.toml`).
- The ESP32 (xtensa) toolchain is provided by espup and is intentionally
  outside mise's management.

## Non-goals (v1)

Mesh relaying, automatic beacons, LoRaWAN, Japanese text input,
position/telemetry frames. See the spec's non-goals section.
