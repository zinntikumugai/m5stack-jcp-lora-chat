# zero - Cardputer Zero

JCP chat for Cardputer Zero + Cap LoRa-1262, in Rust, reusing
`jcp1-core` and `jcp1-chat` from this repository (the protocol and
the chat rules are not reimplemented here).

Status (2026-12-12): **stage 3 - chat with on-device input**.
The default build is receive-only (no transmission path is
compiled in); `--features tx-enabled` adds the gated TX funnel
(ToA gate, airtime budget, two-set LBT, JP-CAP 6 dBm), the same
rules as the ADV (AGENTS.md).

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
cd zero && cargo build --release               # receive-only; target + rust-lld from .cargo/config.toml
cargo build --release --features tx-enabled    # bench TX build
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

Start "JCP Chat" from the launcher. The log is appended to
`/home/pi/jcp1/zero.log`; settings, the derived group key, the Seq
high-water mark, the address book and the airtime ledger are kept
in `~/.local/state/jcp1-zero/` (0700/0600; the passphrase is never
stored). Every copy of the app uses that one directory, so the
airtime ledger cannot be split between two binaries.

For development over SSH, pause the launcher so it does not draw
over the app, and resume it afterwards:

```sh
L=$(pgrep -f '^/usr/share/APPLaunch/bin/M5CardputerZero-APPLaunch')   # anchored: must not match this shell
kill -STOP $L
/home/pi/jcp1/jcp1-zero          # stdin takes the jcp1-chat commands: status, key <pass>, ch <n>, peers ...
kill -CONT $L
```

## Screen and keys

40 x 10 text grid (8x16 font): row 0 is the status (node ID,
channel, key state, last RSSI, `TX` / `RX-only`) or a notice for 3
s, rows 1-8 the chat log (newest at the bottom), row 9 the input.

- Type, Enter: send to everyone.
- `/` + command, Enter: the shared command set, e.g. `/dm 1 hi`,
  `/key <passphrase>` (masked on screen), `/key off`, `/ch 4`,
  `/id 3`, `/name zero`, `/hello`, `/peers`, `/status`.
- Backspace edits; Esc clears the input, or quits when it is empty.
- Tab (or `/set`): settings screen -- Node ID, nickname, channel,
  group key, HELLO, HELLO (plain), the ADV's rows. Up/Down (or `;`
  `.`) select, Enter edits / runs, Left/Right (or `,` `/`) change the
  channel, Esc returns. A set key is cleared with Enter twice
  (`clear?`). Changes go through the same commands as `/id` etc.,
  so they are validated and saved the same way.

Defaults on first start: node ID 3, nickname `zero`, CH4 (922.8
MHz), no group key.
