# zero - Cardputer Zero

JCP chat for Cardputer Zero + Cap LoRa-1262, in Rust, reusing
`jcp1-core` and `jcp1-chat` from this repository (the protocol and
the chat rules are not reimplemented here).

Status (2026-12-12): **stage 2 - receive-only with a minimal
screen**. No transmission path exists in this build (the
`tx-enabled` feature has no code yet).

## Hardware (verified on the device, 2026-12-12)

| Item | Value |
|---|---|
| Module / OS | Raspberry Pi CM0 (aarch64), Debian 13 trixie, kernel 6.18 |
| SX1262 SPI | `/dev/spidev0.1` (SPI0 CE1 = GPIO7, kernel-owned CS), 1 MHz |
| RESET / BUSY / DIO1 | GPIO26 / GPIO22 / GPIO23 on `/dev/gpiochip0` |
| Cap 5 V | `/sys/class/leds/ext_5v_out/brightness` (group `gpio`, writable by `pi`) |
| RF switch | PI4IOE5V6408 @ `/dev/i2c-1` 0x43, P0 output high (ID reg 0x01 = 0xA2 after power-up, 0xA0 once read) |
| TCXO | DIO3, 3.0 V (same as the ADV; also what the preinstalled pocket-lorascan uses) |
| LCD | `/dev/fb0` (`/dev/fb_lcd`), 320x170 RGB565, stride 640 |
| Keyboard | TCA8418 as `/dev/input/by-path/platform-3f804000.i2c-event` |
| Launcher | APPLaunch reads `/usr/share/APPLaunch/applications/*.desktop` |

The `pi` user is in the `spi`, `gpio`, `i2c`, `video` and `input`
groups, so the app needs no root.

## Build (on the Mac)

```sh
rustup target add aarch64-unknown-linux-musl   # once
cd zero && cargo build --release               # target + rust-lld from .cargo/config.toml
```

The result is a static binary:
`target/aarch64-unknown-linux-musl/release/jcp1-zero`.

## Install / run

```sh
scp target/aarch64-unknown-linux-musl/release/jcp1-zero pi@<zero>:/home/pi/jcp1/
# once: register in the launcher (needs sudo)
scp dist/jcp-chat.desktop pi@<zero>:/home/pi/jcp1/
ssh pi@<zero> 'sudo install -m 644 /home/pi/jcp1/jcp-chat.desktop /usr/share/APPLaunch/applications/'
```

Start "JCP Chat" from the launcher; Esc quits. The log is
appended to `/home/pi/jcp1/zero.log`.

For development over SSH, pause the launcher so it does not draw
over the app, and resume it afterwards:

```sh
kill -STOP $(pgrep -f M5CardputerZero-APPLaunch)
/home/pi/jcp1/jcp1-zero          # stdin takes the jcp1-chat commands: status, key <pass>, ch <n>, peers ...
kill -CONT $(pgrep -f M5CardputerZero-APPLaunch)
```

## Screen

40 x 10 text grid (8x16 font): row 0 is the status (node ID,
channel, frames received, last RSSI, `RX-only`), rows 1-9 the chat
log, newest at the bottom.

## Defaults (until the settings stage)

Node ID 3, nickname `zero`, CH4 (922.8 MHz), no group key.
Settings changed over stdin are not persisted yet.
