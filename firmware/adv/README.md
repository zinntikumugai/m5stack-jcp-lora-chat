# firmware/adv - Cardputer ADV chat app

ESP32-S3 + Cap LoRa-1262 (U214). Rust on esp-idf-svc, SX1262 via
lora-phy. This is the full JCP chat application designed in
`spec/ADV-APP-DESIGN.md` (protocol: `spec/SPEC.md`): on-device
display + keyboard UI, broadcast chat, DMs with ACK/retry,
PING/PONG, an address book learned from HELLO frames, optional
AES-128-GCM group encryption, and NVS persistence. The serial
console mirrors the chat and carries the same commands as a
debug/fallback path -- every user-facing function also exists
on the device (standalone principle).

## Transmission is OFF by default (AGENTS.md rule 5)

The default build contains **no transmission path**: every send
answers "TX disabled in this build" and the app is a receive
monitor with the full UI. Bench builds enable TX explicitly:

```sh
cargo build --release --features tx-enabled
```

With the feature, every transmission -- CHAT, DM, ACK, PING,
PONG, HELLO -- goes through the single `gated_tx` funnel in
`src/radio.rs`: ToA gate (< 350 ms), the 720 s/h + 360 s/h per
channel airtime budget (checked and recorded *before* the
transmission; the ledger is persisted to NVS and restored at
boot), then two-set LBT at the -80 dBm carrier-sense threshold
(5 samples per set; a set with no valid sample fails the
transmission, never clears it), then lora-phy TX at the JP-CAP
profile power (6 dBm, from `jcp1-core` only). Nothing is
transmitted at boot; there is no automatic or periodic TX (ACK
and PONG are direct answers to a received frame, per SPEC).

## The UI (design doc section 5)

240x135 landscape, 30x8 character grid (8x16 font). **Tab** cycles
Chat -> Peers -> Settings; **Esc** goes back / clears the DM
target.

- **Chat**: inverted status bar (`id:nick`, channel + frequency,
  TX airtime used, DM target, last RSSI, battery %), 6-line
  message log, input row with remaining-count (117 plain / 109
  encrypted). Enter sends (DM when a target is set). Up/Down
  scroll. DM delivery shows `...` -> `ok` / `!` on the message
  line.
- **Peers**: the address book (ID, nickname, last-heard age,
  last RSSI). Enter sets the DM target; `p` pings the selected
  peer.
- **Settings**: Node ID and Nickname editors, Channel on
  Left/Right, Group key (masked passphrase entry, or
  arm-then-Enter to clear; the passphrase is never displayed
  again and never logged), `HELLO`, and `HELLO (plain)` --
  HELLO is encrypted whenever a group key is set, on every
  normal path; the plain row is the one explicit plaintext
  exception (design decision D4).

## Serial commands (debug/fallback; the log channel)

`S` status - `send <text>` - `dm <id> <text>` - `ping <id>` -
`hello` - `hello plain` - `peers` - `id <n>` - `name <text>` -
`ch <0-7>` - `key <passphrase>` - `key off` - `help`. The
passphrase is never echoed back (the log only states that the
key was set). Same effects as the UI paths, including NVS
persistence.

## Persistence (design doc section 8)

NVS namespace `jcp1`: `budget` (airtime ledger, saved by the
funnel before every TX), `seq` (Seq high-water mark, saved
before every TX attempt so a reboot after a radio error can
never rewind it into nonce reuse; corrupt -> random start
fail-safe),
`cfg` (ID/channel/nickname/has_key), `gkey` (the *derived* key
only -- the passphrase is never stored), `book` (address book,
rate-limited saves). First-boot defaults: ID 1, nickname
`adv1`, CH4, no key.

## Encryption (SPEC section 8.1)

Group key = PBKDF2-HMAC-SHA256(passphrase, salt
`JCP-GROUP-KEY-v1`, 100 000 iterations), first 16 bytes.
AES-128-GCM, nonce = Src || Seq(LE) || 0x00 x7, tag truncated
to 8 bytes. Test vectors: `spec/test-vectors/v1.json`.

## Pin mapping and its basis (primary sources)

From M5Stack's official "Cap LoRa868 / LoRa-1262 Arduino Tutorial"
(docs.m5stack.com/en/arduino/projects/cap/cap_lora868):

| Signal | GPIO | Note |
|---|---|---|
| LoRa NSS (CS) | G5 | tutorial text + `SX1262 radio = new Module(GPIO_NUM_5, ...)` |
| LoRa MOSI | G14 | tutorial text (SPI bus shared with microSD) |
| LoRa MISO | G39 | tutorial text |
| LoRa SCK | G40 | tutorial text |
| LoRa IRQ (DIO1) | G4 | tutorial text |
| LoRa RST | G3 | tutorial text |
| LoRa BUSY | G6 | tutorial text |
| Display SCK / MOSI / CS / DC / RST / BL | G36 / G35 / G37 / G34 / G33 / G38 | M5Cardputer `esp32s3_board_data.hpp` (display on its own SPI3 bus) |
| Internal I2C SDA / SCL | G8 / G9 | shared: PI4IOE 0x43, TCA8418 keyboard 0x34 (INT G11) |
| Battery ADC | G10 | M5Unified Power_Class: ADC1, divider ratio 2.0 |
| microSD CS | G12 | same SPI bus as LoRa; unused by this firmware |

RF antenna switch: the Cap LoRa-1262 carries a PI4IOE5V6408 I/O
expander (I2C address 0x43); its P0 is driven high to enable the
RF antenna switch (without this the receiver is deaf). Register
semantics follow M5Unified's `PI4IOE5V6408_Class`.

Display: ST7789V2, init sequence and rotation geometry
transcribed from LovyanGFX (`Panel_ST7789` / `Panel_LCD`),
verified against its source. The one parameter a build cannot
prove is the MADCTL RGB-vs-BGR bit; if reds and blues look
swapped on hardware, flip `MADCTL` in `src/display.rs` from
0x64 to 0x6C.

## Radio parameters

All values come from `crates/jcp1-core` (`jcp1_core::phy`): 8
channels 922.0-923.4 MHz (CH4 = 922.8 MHz default), BW 125 kHz,
SF7, CR 4/5, preamble 8, explicit header + CRC, private sync
word 0x12. TX power JP-CAP 6 dBm. The M5Stack sample's own
defaults (868 MHz, SF12, 22 dBm, sync 0x34) are outside the JP
certification and are **not** used. TCXO 3.0 V / LDO regulator
follow the official sample (`Ctrl3V0`, `use_dcdc = false`).

## Build (on muse-dev-1)

```sh
export PATH="$HOME/.cargo/bin:$PATH"
export RUSTUP_TOOLCHAIN=esp   # espup toolchain; do NOT use the mise rust here
export LD_LIBRARY_PATH="$HOME/local-libs"  # see "Build environment notes"
source ~/export-esp.sh
cd firmware/adv
~/bin/heavy-build.sh cargo build --release                    # RX monitor
~/bin/heavy-build.sh cargo build --release --features tx-enabled
```

Artifacts in `target/xtensa-esp32s3-espidf/release/`:

- `jcp1-adv` - ELF
- merged flash image (bootloader + partition table + app) for
  offset 0x0:
  `espflash save-image --chip esp32s3 --merge --flash-size 8mb --flash-mode dio --flash-freq 80mhz jcp1-adv <out.bin>`

Flash (from the host PC): `esptool --chip esp32s3 --port
/dev/cu.usbmodem* write-flash 0x0 <image>`.

## Build environment notes (muse-dev-1, learned at M1)

- Use the **rustup esp toolchain** (`RUSTUP_TOOLCHAIN=esp`); if
  the mise Rust shim shadows it, cargo tries to build xtensa
  targets with the host stable toolchain and fails with "can't
  find crate for `core`".
- `ldproxy` and `espflash` are in `~/.cargo/bin`.
- esp-idf-sys defaults to **ESP-IDF v5.2.3** for esp-idf-svc
  0.52; its tools live workspace-locally under
  `firmware/adv/.embuild/` (gitignored).
- The ESP-IDF v5.2.3 `esp-clang` needs `libxml2.so.2`; the VM
  ships only `libxml2.so.16`. Workaround: `~/local-libs/libxml2.so.2`
  is a symlink to the system `libxml2.so.16` and
  `LD_LIBRARY_PATH` points there.
- `sdkconfig.defaults` sets `CONFIG_SPI_MASTER_ISR_IN_IRAM=n`:
  with the IRAM option on, esp-idf-hal compiles out its async
  `embedded_hal_async::spi::SpiDevice` impl for SpiDeviceDriver,
  which lora-phy requires.

## Crates

- esp-idf-svc 0.52 (ESP-IDF bindings; exact versions pinned in
  Cargo.lock)
- lora-phy 3.x (SX1262 driver)
- jcp1-core (path dependency, protocol source of truth; also
  carries the group-key crypto: aes-gcm / pbkdf2 / sha2 / ghash)
- futures (block_on executor for lora-phy's async API)
