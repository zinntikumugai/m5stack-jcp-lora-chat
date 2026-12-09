# firmware/adv - Cardputer ADV

ESP32-S3 + Cap LoRa-1262 (U214). Rust on esp-idf-svc, SX1262 via lora-phy.

## M1 status: RX-only serial monitor (implemented)

`src/main.rs` boots, enables the Cap's RF antenna switch, initialises the
SX1262 with the JCP PHY profile from `jcp1-core`, and receives continuously.
Every received packet is printed to the serial console (USB Serial/JTAG):

- raw bytes (hex), RSSI / SNR
- the JCP frame decoded by `jcp1-core` (type, Src, Dst, Seq, flags,
  payload as ASCII), or a decode-failure line with a running counter

There is **no transmission code path** in this firmware: no lora-phy TX API
is called and no TX power is configured anywhere.

Terminal UX:

- Boot prints the banner `jcp1-adv rx: starting in 5s, open your terminal
  now` and waits 5 s before initialising the radio, so a terminal opened
  right after plugging in USB catches the init logs from the top.
- Sending `S` (or `s`) on the serial console clears the screen (ANSI
  `ESC[2J ESC[H`) and prints a status summary: SX1262 init state, the JCP
  PHY (922.8 MHz / BW125 / SF7 / CR 4/5), JCP-decode-ok frame count,
  decode-failure count, radio-error count, and the last received frame's
  RSSI/SNR plus its decoded header summary. Input is read by a small
  stdin thread (the ESP-IDF USB Serial/JTAG VFS read is non-blocking, so
  it polls) and handled in the RX loop, which races the packet wait
  against a 100 ms timeout; the radio stays in continuous RX throughout,
  so receiving keeps working while commands are handled.

## Pin mapping and its basis (primary sources)

From M5Stack's official "Cap LoRa868 / LoRa-1262 Arduino Tutorial"
(docs.m5stack.com/en/arduino/projects/cap/cap_lora868), which targets
Cardputer-Adv + Cap LoRa-1262:

| Signal | GPIO | Note |
|---|---|---|
| LoRa NSS (CS) | G5 | tutorial text + `SX1262 radio = new Module(GPIO_NUM_5, ...)` |
| LoRa MOSI | G14 | tutorial text (SPI bus shared with microSD) |
| LoRa MISO | G39 | tutorial text |
| LoRa SCK | G40 | tutorial text |
| LoRa IRQ (DIO1) | G4 | tutorial text |
| LoRa RST | G3 | tutorial text |
| LoRa BUSY | G6 | tutorial text |
| Internal I2C SDA / SCL | G8 / G9 | receiver example: `In_I2C.begin(I2C_NUM_0, 8, 9)` |
| microSD CS | G12 | same SPI bus; unused by this firmware |

RF antenna switch: the Cap LoRa-1262 carries a PI4IOE5V6408 I/O expander
(I2C address 0x43). The official tutorial detects it and drives its P0
high to enable the RF antenna switch (without this the receiver is deaf).
Register semantics implemented in `main.rs` follow M5Unified's
`PI4IOE5V6408_Class` (github.com/m5stack/M5Unified,
`src/utility/PI4IOE5V6408_Class.inl`):

- 0x01 device ID (read; nonzero = expander present)
- 0x03 direction (bit = 1 -> output)
- 0x07 high-impedance (bit = 1 -> Hi-Z; cleared for P0)
- 0x05 output port (P0 set high)

## Radio parameters

All values come from `crates/jcp1-core` (`jcp1_core::phy`): channel CH4 =
922.8 MHz, BW 125 kHz, SF7, CR 4/5, preamble 8, explicit header + CRC,
private sync word 0x12 (`LoRa::new(..., is_public_network = false)`).

The M5Stack sample's own defaults (868 MHz, SF12, 22 dBm, sync 0x34) are
outside the JP certification and are **not** used. TCXO/regulator settings
do follow the official sample, which calls RadioLib
`begin(..., tcxoVoltage = 3.0, useRegulatorLDO = true)`, hence
`TcxoCtrlVoltage::Ctrl3V0` and `use_dcdc = false` in the lora-phy config.

Hardware-verification notes for the first on-device run:

- If SX1262 init fails with an XOSC/oscillator error, the TCXO assumption
  (3.0 V) is the first suspect; the fallback candidates are 1.8 V or a
  plain crystal (`tcxo_ctrl = None`). Meshtastic's board definition treats
  the TCXO as optional, so this needs one real-device check.
- Antenna must be attached before powering the Cap (M5Stack warns the
  hardware may be damaged otherwise) - RX-only firmware still counts.

## Build (on muse-dev-1)

```sh
export PATH="$HOME/.cargo/bin:$PATH"
export RUSTUP_TOOLCHAIN=esp   # espup toolchain; do NOT use the mise rust here
export LD_LIBRARY_PATH="$HOME/local-libs"  # see "Build environment notes"
source ~/export-esp.sh
cd firmware/adv
~/bin/heavy-build.sh cargo build --release
```

Artifacts in `target/xtensa-esp32s3-espidf/release/`:

- `jcp1-adv` - ELF (can be flashed directly: `espflash flash --monitor jcp1-adv`)
- `jcp1-adv-flash-8MB.bin` - merged image (bootloader + partition table +
  app) for writing at offset 0x0, produced by
  `espflash save-image --chip esp32s3 --merge --flash-size 8mb --flash-mode dio --flash-freq 80mhz jcp1-adv jcp1-adv-flash-8MB.bin`

## Build environment notes (muse-dev-1, learned at M1)

- Use the **rustup esp toolchain** (`RUSTUP_TOOLCHAIN=esp`); if the mise
  Rust shim shadows it, cargo tries to build xtensa targets with the host
  stable toolchain and fails with "can't find crate for `core`".
- `ldproxy` and `espflash` are installed in `~/.cargo/bin`
  (`cargo install ldproxy espflash`).
- esp-idf-sys defaults to **ESP-IDF v5.2.3** for esp-idf-svc 0.52; its
  tools are installed workspace-locally under `firmware/adv/.embuild/`
  (gitignored).
- The ESP-IDF v5.2.3 `esp-clang` tool cannot run on this VM's Ubuntu
  (it needs `libxml2.so.2`; the distro ships only `libxml2.so.16`).
  Workaround in use: `~/local-libs/libxml2.so.2` is a symlink to the
  system `libxml2.so.16` and `LD_LIBRARY_PATH` points there (clang runs
  fine; only "no version information available" warnings). A cleaner fix
  on zin3's side would be providing a real libxml2.so.2 (e.g. from the
  Ubuntu 24.04 package) in the same directory.
- `sdkconfig.defaults` sets `CONFIG_SPI_MASTER_ISR_IN_IRAM=n`: with the
  IRAM option on, esp-idf-hal compiles out its async
  `embedded_hal_async::spi::SpiDevice` impl for SpiDeviceDriver, which
  lora-phy requires.

## Crates

- esp-idf-svc 0.52 (ESP-IDF bindings; exact versions pinned in Cargo.lock)
- lora-phy 3.x (SX1262 driver)
- jcp1-core (path dependency, protocol source of truth)
- futures (block_on executor for lora-phy's async API)
