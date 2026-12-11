# JCP Chat App for Cardputer ADV — Design

- Status: APPROVED by zin3 on 2026-12-10 (D1-D4 decided, see §13).
  Implementation follows on branch `adv-chat-app`.
- Scope of this document: the product chat application for Cardputer ADV
  (SPEC.md Part 2 milestones M2 + M3 + M4 delivered as one app).
- Binding inputs: `spec/SPEC.md` (protocol + ADV app spec) and the
  repository rules in `AGENTS.md`. Where this design deviates from or
  pins down something SPEC.md leaves open, the deviation is called out
  explicitly (§11, §12).

## 1. What the app is

A single firmware for Cardputer ADV + Cap LoRa-1262 that turns the
existing M1 RX monitor into the JCP chat node of SPEC Part 2:

- On-device chat UI (ST7789V2 display + TCA8418 keyboard): message log,
  input line, status line.
- Gated broadcast CHAT; HELLO (manual send only); address book learned
  from HELLO; DM with ACK and bounded retries; PING/PONG.
- Optional group-key encryption (AES-128-GCM) per SPEC §8.
- Persistent airtime budget, Seq counter, settings and address book
  (NVS).
- Serial console kept as the debug / fallback channel (5 s boot
  banner, `S` status, line commands) with a parallel set of config
  commands. The M1 monitor behaviour (serial RX log lines) is
  preserved in parallel with the display UI.

**Standalone principle (zin3, approval amendment):** the Cardputer's
strength is operating on its own, so *no user-facing function may be
serial-only*. Every function has an on-device path: chat send (Chat
screen), DM target + send (Peers → Chat), PING (Peers `p`), HELLO
and plaintext HELLO (Settings rows), and full settings editing —
nickname, node ID, channel, group-key set *and* clear (Settings
screen, §5). Serial remains the debug/fallback + log channel, never
the only way to do something.

Non-goals are SPEC Part 2 §7's (no relay/beacons/Japanese input/
LoRaWAN/OTA). Nothing in this design adds an automatic transmission:
the only TX triggers are explicit user actions (Enter key, serial
commands, HELLO button) and direct responses (ACK, PONG), which
AGENTS.md rule 4 and SPEC §1.2 explicitly allow.

## 2. Hardware facts (verified from primary sources)

### 2.1 Display — ST7789V2, 240 × 135 landscape

| Item | Value | Source |
|---|---|---|
| Controller | ST7789V2, 1.14" | docs.m5stack.com/en/core/Cardputer-Adv (spec table + LCD PinMap) |
| Native geometry | 135 (w) × 240 (h) portrait memory; panel offsets X=52, Y=40 | M5GFX `esp32s3_board_data.hpp`, `specs::cardputer_adv::panel_st7789v2` |
| Used geometry | 240 × 135 landscape (panel rotation 1; `rotation_offset = 1`) | same |
| Colour inversion | ON (`invert = 1`, INVON) | same |
| SPI host | SPI3_HOST (dedicated; LoRa stays on SPI2) | same, `specs::cardputer_adv::bus_host` |
| SPI clock | write 40 MHz, read 16 MHz, 3-wire (no MISO) | same, `bus_freq_write/read`, `bus_three_wire` |
| SCK / MOSI | G36 / G35 | docs PinMap (LCD) + M5GFX `wiring::cardputer_adv` |
| CS / DC (RS) / RST | G37 / G34 / G33 | same |
| Backlight | G38, LEDC PWM (M5GFX Light_PWM: ch 7, 256 Hz) | docs PinMap (DISP_BL) + M5GFX wiring/specs |
| Init sequence | Transcribe LovyanGFX `Panel_ST7789.hpp` init list (incl. porctrl/gamma) at implementation time; MADCTL for rotation 1, COLMOD 16-bit RGB565 | LovyanGFX (pinned as transcription source) |

No pin conflicts with the radio (G3/G4/G5/G6/G14/G39/G40), keyboard
INT (G11) or battery ADC (G10).

### 2.2 Keyboard — TCA8418 keypad controller

The ADV keyboard is **not** the original Cardputer's 74HC138 GPIO
matrix. M5Cardputer's `Keyboard_Class::begin()` selects
`TCA8418KeyboardReader` for `board_M5CardputerADV` (and the IO-matrix
reader only for the original Cardputer).

| Item | Value | Source |
|---|---|---|
| Controller | TCA8418 (TCA8418RTWR) | docs.m5stack.com/en/core/Cardputer-Adv (Keyboard PinMap) |
| I2C address | 0x34 (`TCA8418_DEFAULT_ADDR`) | M5Cardputer `Adafruit_TCA8418.h` |
| Bus | internal I2C, SDA=G8 / SCL=G9 (shared with PI4IOE 0x43, BMI270, ES8311 — no address conflicts) | docs PinMap + M5GFX wiring |
| INT line | G11 (falling edge on FIFO entry) | docs PinMap + M5Cardputer `TCA8418.cpp` (`DEFAULT_TCA8418_INT_PIN 11`) |
| Matrix config | `matrix(7, 8)` — 7 rows × 8 cols keypad mode | M5Cardputer `TCA8418.cpp` |
| Init sequence | `Adafruit_TCA8418::begin()`: GPIO_DIR_1..3 = 0x00; GPI_EM_1..3 = 0xFF; GPIO_INT_LVL_1..3 = 0x00; GPIO_INT_EN_1..3 = 0xFF; then `matrix(7,8)` writes KP_GPIO_1..3; `flush()`; `enableInterrupts()` sets CFG bits KE_IEN + GPI_IEN | M5Cardputer `Adafruit_TCA8418.cpp` |
| Event protocol | Read `KEY_LCK_EC` (0x03) low nibble = FIFO count; pop events from `KEY_EVENT_A` (0x04). Event byte: bit7 = press(1)/release(0); bits 6..0 = key code = row*10 + col + 1 | TCA8418 register map in `Adafruit_TCA8418_registers.h` + `TCA8418.cpp get_key_event_raw()` |
| Coordinate remap | TCA8418 (row, col) → logical (x, y): `x = row*2 + (col>3 ? 1 : 0)`, `y = (col+4) % 4` | M5Cardputer `TCA8418.cpp remap()` |
| Key map | 4 rows × 14 cols `{plain, shifted, Fn}` table (`_key_value_map`) transcribed verbatim from M5Cardputer `Keyboard.h` (letters, digits, `` ` ``=Esc on Fn, `1..=`=F1..F12 on Fn, `;`=Up / `,`=Left / `.`=Down / `/`=Right on Fn, Backspace=Delete on Fn, plus Tab/Fn/Shift/Ctrl/Opt/Alt/Enter/Space keys) | M5Cardputer `Keyboard.h`, `Keyboard_def.h` |

Driver plan: poll, don't interrupt. The main loop polls the FIFO
(KEY_LCK_EC → drain KEY_EVENT_A) once per loop iteration; the INT
line is not wired to an ISR in v1 (polling latency ≤ one loop period
is fine for typing, and it keeps all I2C traffic on one task). INT
(G11) is configured as input only, available for a later wake source.

### 2.3 Radio (unchanged, already hardware-verified)

Cap LoRa-1262: NSS G5 / MOSI G14 / MISO G39 / SCK G40 (SPI2), DIO1 G4,
RST G3, BUSY G6; RF switch via PI4IOE5V6408 @ I2C 0x43 P0 (internal
I2C bus). TCXO 3.0 V, LDO mode. PHY values only from
`jcp1_core::phy` (CH4 default, BW125, SF7, CR 4/5, preamble 8, sync
0x12, JP-CAP profile 6 dBm fixed).

One I2C driver (I2C_NUM_0, G8/G9, 400 kHz) is kept alive for the
whole run and shared by PI4IOE (boot only) and the TCA8418 (polling) —
unlike the M1 monitor, which dropped the bus after the RF-switch step.

### 2.4 Battery (status bar, cosmetic)

Battery sense is an ADC input on G10 (docs PinMap). The divider ratio
must be transcribed from M5Unified's Cardputer battery code at
implementation time; the status bar shows a percentage **only if**
that ratio is verified, otherwise the field is omitted (see audit
§12). Battery display is not load-bearing for any other feature.

## 3. Architecture

Single-task async main loop (`futures::executor::block_on`), the same
shape as the current ADV monitor — no new RTOS tasks except the
existing stdin reader thread:

```
loop {
    drain serial commands (line buffer; 'S' single-key kept)
    poll keyboard FIFO -> key events -> UI state machine
    race lora.rx() against 20 ms poll timer
    on packet: decode -> dedup -> route (chat log / ACK / PONG /
              address-book update / DM delivery state)
    on pending TX request (from UI or serial): run gated_tx()
    on ACK-wait deadline: retry or mark undelivered
    redraw dirty display regions
}
```

- All drawing happens in the main loop (SPEC Part 2 §4: no drawing
  from interrupt context; there are no ISRs at all in this design).
- Radio TX uses lora-phy's `LoRa::tx()` (DIO1 IRQ path). The
  zero-read IRQ problem is Core2-specific (vendored lora-phy patch
  stays in firmware/core2 only); on ADV the lora-phy path is used
  as-is, exactly as the M1 monitor already uses it for RX.
- LBT needs raw SX1262 commands (SetRx / GetRssiInst) that lora-phy
  3.0.1 does not expose, so the SPI device is shared behind a mutex
  exactly as in firmware/core2 (`SharedSpi`, Arc<Mutex<SpiDeviceDriver>>),
  and the raw helpers are ported from firmware/core2 (async
  multi-operation framing, checked BUSY waits from round 7). The
  Core2 *diagnostics* (read self-test, single-transfer experiments)
  are NOT ported.

Module layout (firmware/adv/src/):

| Module | Contents |
|---|---|
| `main.rs` | boot, wiring, main loop, serial command dispatch |
| `display.rs` | ST7789V2 driver (SPI3, init list, window writes, backlight) + strip renderer |
| `font.rs` | 6×8 bitmap font for ASCII 0x20–0x7E (public-domain style table, generated in-repo) |
| `keyboard.rs` | TCA8418 driver + remap + key map → `KeyEvent { Press(char) / Control(..) }` |
| `ui.rs` | screens (Chat / Peers / Settings), input line editor state, log model |
| `radio.rs` | SharedSpi, raw LBT sampling, `gated_tx()` funnel, RX routing helpers |
| `store.rs` | NVS load/save: cfg, seq, budget, address book |
| `chat.rs` | protocol state: dedup is in core; DM outstanding state, ACK wait, PING state |

## 4. Changes to `crates/jcp1-core`

All additions are pure / host-testable. The wire format does not
change. Per AGENTS.md, the implementation PR must also amend SPEC.md
§8 (pin the KDF and nonce layout decided in §9 below) and add an
encrypted-frame test vector.

1. **`frame.rs` — auth-tag access (gap found in audit).** Today
   `Frame::encode` reserves the 8 tag bytes in `wire_len()` but does
   not write them, and `Frame::decode` does not expose them. Add:
   - `Frame::auth_tag(input: &[u8]) -> Option<[u8; 8]>` (validates
     like `decode`, returns the trailing tag of an ENCRYPTED frame);
   - document that after `encode` of an encrypted frame the caller
     writes the tag into `out[HEADER_LEN + paylen .. +8]`.
   Add an encrypted round-trip unit test.
2. **`gate.rs` — `lbt_decide()`**: pure two-set LBT decision (§7).
   Host tests for: clear, busy-consistent, outlier→second set,
   second-set busy, all-invalid.
3. **`book.rs` (new)**: address book (≤ 32 entries: id, nickname
   ≤ 12 B, last_heard_ms, last_rssi) with `learn_hello`,
   `note_heard`, lookup, and blob (de)serialisation for NVS; dedup
   ring of the last 64 (Src, Seq) pairs (SPEC §9). Host tests.
4. **`text.rs` (new)**: `sanitize_ascii` (keep 0x20–0x7E, drop the
   rest — SPEC §5) and payload-length clamping helpers shared by UI
   and serial paths. Host tests.
5. **`crypto.rs` (new)**: AES-128-GCM encrypt/decrypt for JCP
   payloads + passphrase KDF (§9). Dependencies `aes-gcm` and `sha2`
   are added to jcp1-core. Justification (AGENTS.md asks for one):
   SPEC Part 2 §1 mandates RustCrypto aes-gcm as the *shared* crypto
   implementation for ADV/Core2/Zero and forbids mbedTLS; both crates
   are `no_std`. Core stays no_std; the in-place detached-tag API is
   used so core needs no allocator.

## 5. UI design (240 × 135, 8×16 font → 30 cols × 8 rows)

> Acceptance amendment (2026-12-11): the original 6×8 font /
> 40×16 grid proved too small to read on the 1.14" panel in
> zin3's hardware acceptance, so the UI moved to an 8×16 font
> (Spleen 8x16, BSD-2-Clause) and a 30×8 grid. The layout below
> is the amended one; behaviour is unchanged.

Strip rendering: no full framebuffer (Stamp-S3A = ESP32-S3FN8, no
PSRAM). Each text row is rendered into a 240×16 RGB565 strip
buffer (7.7 KB, on the 64 KB main-task stack) and pushed; only
dirty rows are redrawn. The 8 rows cover 128 of the 135 panel
lines; the bottom 7 lines stay black.

```
row 0   status bar (inverted): "1:adv1 4/922.8 ENC T12" + "-24 85%"
rows 1-6   message log (6 lines, wraps at 30 cols, 2-space indent)
row 7   input line: "> hello world_       109"
```

- Status bar fields, compacted for 30 cols: node `id:nickname`
  (nickname capped at 6 chars here; full value on the Settings
  screen), `channel/freq MHz`, DM target as `>id`, `ENC` when a
  group key is set (`FAULT` when the key state is latched
  broken), airtime used in the rolling hour as `T<secs>`,
  last-RSSI (dBm) and battery % right-aligned, transient notice
  slot (gate rejections overwrite the right side for 3 s:
  `busy, not sent`, `too long`, `tx budget exhausted`,
  `no ack`). Battery % only per §2.4. In the worst case (long
  nickname + ENC + RSSI) the TX total truncates first; every
  other field survives.
- Log lines follow SPEC Part 2 §2.1: `name> text (rssi/snr)` —
  wrapped lines continue with a two-space indent, and the
  RSSI/SNR suffix rides on the last wrapped row (or its own
  continuation row) instead of being dropped (full values always
  in the serial log). Own messages are
  prefixed `me>`. DM lines are marked `dm name>` / `dm me> name`;
  delivery state is appended: `...` waiting, `ok` acked, `!` failed.
  Undecryptable receptions appear as a status counter increment and
  a log line `(encrypted frame, cannot decrypt)` — never the body
  (SPEC §8; same discipline as the M1 monitor's redaction).
- Input line: text + block cursor + remaining-characters count
  (117 plain / 109 encrypted). Input is hard-clamped at the limit
  (SPEC Part 2 §3: no fragmentation, no silent truncation of a
  composed message — extra keystrokes are ignored with a beep-less
  status flash).

Screens and keys (keyboard map §2.2; Fn layer from `_key_value_map`):

| Key | Chat screen | Peers screen | Settings screen |
|---|---|---|---|
| printable | append to input | — | — |
| Enter | send (CHAT, or DM if a DM target is set) | select peer → set DM target, back to Chat | activate row (HELLO row = send HELLO) |
| Backspace | delete char | — | — |
| Fn+Backspace | clear input | — | — |
| Esc (Fn+`` ` ``) | clear DM target / clear input | back to Chat | back to Chat |
| Tab | → Peers | → Settings | → Chat |
| Fn+`;` / Fn+`.` (Up/Down) | scroll log | move selection | move selection |
| Fn+`,` / Fn+`/` (Left/Right) | — | — | change channel (CH0–CH7 only) |
| `p` | — | PING selected peer | — |

DM target is shown in the status bar (`>2` after the nickname);
Esc clears it. Peers shows 5 entries per window (header + 5 +
footer); Settings is header + the 6 rows below filling rows 1–7,
with the key hints in the header instead of a footer.
This fixes the SPEC Part 2 §3 "Fn combinations decided at
implementation" point.

### Settings screen rows (approval amendment: D2 full on-device editing)

| Row | Enter behaviour |
|---|---|
| Node ID: `1` | open editor (digits, 1–254 validated on commit) |
| Nickname: `adv1` | open editor (ASCII ≤ 12) |
| Channel: `CH4 922.8` | Left/Right changes immediately (selection only) |
| Group key: `not set` / `set` | not set → open masked passphrase editor; set → Enter once arms `clear?`, Enter again clears |
| HELLO | send HELLO (encrypted when a key is set, §9/D4) |
| HELLO (plain) | send a *plaintext* HELLO — the explicit D4 action |

The editor is the chat input-line editor rendered in place of the
row: printable keys append, Backspace deletes, Enter commits (and
persists), Esc cancels. The passphrase editor shows `*` per
character instead of the text, has no length display beyond the
mask, and the passphrase is never written to the serial log (the
log records only "group key set/cleared", as over serial). After
entry the Settings screen shows only `set` / `not set`; the
passphrase itself is never displayed again. The same editing is
available over serial (`id` / `name` / `ch` / `key`, §10) as a
parallel fallback path.

## 6. Radio behaviour

### 6.1 The TX funnel

Every transmission — CHAT, DM, ACK, PONG, HELLO, PING — goes through
one function, `gated_tx(frame)`, ported from firmware/core2's
round-7 implementation and adapted to ADV (lora-phy `tx()` instead
of the Core2 raw SetTx/DIO1 polling):

1. `gate::check_toa(wire_len)` — reject ≥ 350 ms (UI: `too long`).
2. LBT (§7) — busy/invalid → skip, never force (UI: `busy, not sent`).
3. Minimum post-TX interval 10 ms since the last transmission
   (SPEC §6.5), tracked in the radio module.
4. `budget.check_and_record(now, channel, toa)` — reject at the
   720 s / 360 s limits (UI: `tx budget exhausted`); on success the
   budget snapshot is written to NVS **before** the frame goes out
   (Core2 round-7 rule).
5. `prepare_for_tx` with `Profile::JpCap` (6 dBm) → `lora.tx()` →
   on success: Seq is consumed (see §8), own message is logged,
   radio returns to continuous RX (`prepare_for_rx`).

There is no other call site of a radio TX API (AGENTS.md rule 2).

### 6.2 Frame routing on RX

- Bad magic/version/length → drop, count (SPEC §9).
- Duplicate (Src, Seq) → drop silently (dedup ring, core `book.rs`).
- Any valid frame → `note_heard(src, rssi)` in the address book.
- HELLO → `learn_hello` (nickname), log a join line, persist book.
- CHAT → log. DM to me → log + if ACK_REQ, send ACK through the
  funnel (a gate rejection drops the ACK; no queue, no retry of ACKs).
  DM to someone else → log as overheard? No: display only DMs
  addressed to me or broadcast; others are counted, not shown.
- ACK → matches the outstanding DM (dst = me, payload = acked Seq):
  mark delivered, cancel retries.
- PING to me → PONG through the funnel (payload copied). PING to
  broadcast → also answered (SPEC §4.1 allows broadcast PING);
  PONG to me → log RTT + RSSI/SNR.
- Encrypted frames: if a group key is set and the frame is for me /
  broadcast, attempt decrypt (§9); failure → counter + notice line
  only. If no key is set, encrypted frames are counted as
  undecryptable (current monitor behaviour).

### 6.3 DM retry state machine

One outstanding DM at a time (a second DM send while one is pending
is refused with a status notice — simple, and chat-paced usage makes
it a non-issue). After the first send: wait 1.5 s for ACK
(SPEC Part 2 §4); on timeout, retry up to 2 more times at
800 ms + random jitter 0–200 ms (SPEC §6.6), each attempt through
the full funnel (fresh LBT + budget record — retries count against
the budget, SPEC §6.6). After the last timeout: mark `!` in the log.
Broadcast CHAT is never retried (SPEC §6.6).

## 7. LBT two-set hardening (TX-check homework)

Observed on the conducted link (Core2 rounds): a single raw sample
of 0x80 (−64 dBm) among 0xC0 (−96 dBm) samples made the max-of-5
aggregate declare a quiet channel busy. The fix must not weaken the
gate: **no confirmed ≥ −80 dBm measurement may ever be ignored.**

Rule (implemented as the pure function `gate::lbt_decide` in core;
platform code only samples):

- A *set* = 5 GetRssiInst samples, 5 ms apart, raw 0x00 discarded as
  invalid (Core2 rule). Set value = max of valid samples; a set with
  zero valid samples is *invalid*.
- Set 1 value < −80 dBm → **clear**.
- Set 1 value ≥ −80 dBm and spread (max − min of valid samples)
  < 10 dB → **busy** (consistent energy, no second set).
- Set 1 value ≥ −80 dBm and spread ≥ 10 dB → wait 30 ms settle,
  take set 2. Decision = set 2's value against −80 dBm, at face
  value (no third set). Set 2 invalid → **measurement failure**
  (skip TX, distinct log line — never treated as clear).
- The whole measurement is one LBT attempt; SPEC §6.3's backoff
  (random 20–80 ms, ≤ 5 attempts) applies between attempts as
  before.

Compliance rationale: the threshold and the "busy means no TX" rule
are unchanged. What changes is only the *measurement procedure* for
a self-contradictory sample set: a genuine ≥ −80 dBm signal present
in the channel persists into a set taken ~55 ms later and still
blocks; a one-sample transient does not reproduce. The only path to
TX after an initial busy reading is a fresh, complete measurement
that reads clear.

## 8. Persistence (NVS)

One namespace, `jcp1` (same name as Core2), opened read/write at
boot. Saves are event-driven (on change / on recorded TX), never
periodic.

| Key | Content | Written when |
|---|---|---|
| `budget` | `Budget` snapshot blob (existing format, `BUDGET_SNAPSHOT_LEN`) | before every gated TX (after `check_and_record`); restored at boot before any TX; corrupt → `Budget::exhausted` fail-safe (Core2 round-7 semantics, unchanged) |
| `seq` | next Seq (u32 LE) | after every successful TX |
| `cfg` | versioned blob: node_id u8, channel u8, nickname (len + ≤12 B), has_key flag | on any config change |
| `gkey` | derived AES-128 key (16 B), present only if a group key is set | on `key` command (derived key stored, passphrase never stored — §9) |
| `book` | address-book blob (core `book.rs` format) | on HELLO learn / book change (rate-limited: at most once per 10 s, plus on change of nickname mapping) |

Seq discipline (SPEC §4/§5 of Part 2): Seq starts at the persisted
value and increments only after a *successful* transmission, so it
never rewinds across reboots. If the `seq` key is unreadable/corrupt
the fail-safe is to jump forward: start from a random u32 (ESP RNG)
rather than risk nonce/seq reuse — recorded in the boot log.

Settings defaults (first boot): node ID 1, nickname `adv1`,
channel CH4, no group key (plaintext mode). Node ID is validated to
1–254 on every set path (0 and 0xFF are rejected).

## 9. Encryption (SPEC §8, with the under-specified parts pinned)

- Algorithm: AES-128-GCM (RustCrypto `aes-gcm`, in-place detached
  API). Ciphertext length = plaintext length; the 16-byte GCM tag
  is truncated to its first 8 bytes and carried in the frame's
  AuthTag field. Max payload when encrypted: 109 bytes.
- Nonce (12 B) = `Src (1) ‖ Seq (LE u32, 4) ‖ 0x00 × 7`. Uniqueness
  rests on (a) Seq never rewinds (§8) and (b) node IDs being unique
  in the group (SPEC §7 operational rule). Residual risk, stated
  plainly: two devices configured with the *same* node ID and the
  same key would reuse nonces; the config UI cannot detect this.
- KDF — **D1, decided at approval**: PBKDF2-HMAC-SHA256, salt =
  ASCII `JCP-GROUP-KEY-v1`, 100 000 iterations, output 32 B, key =
  first 16 B. Derivation runs once per key change (not per frame);
  only the derived key is kept (RAM + `gkey` NVS blob). (The
  single-SHA-256 alternative was considered and rejected.)
- Passphrase entry: on-device Settings editor (masked, §5) or
  serial `key <passphrase>` / `key off` (D2, decided at approval).
  The passphrase is never transmitted, never written to NVS, and
  never echoed back in logs (the command handler prints only
  "group key set/cleared"). Plaintext mode remains the default;
  the status bar shows `ENC` when a key is set, and the boot log
  states the SPEC §8 caveat when no key is set (plaintext is visible
  to anyone in range).
- RX: decrypt is attempted only for frames addressed to me or
  broadcast, with FLAG_ENCRYPTED set. Failure → counter + notice,
  body never displayed (§6.2). Frames I send while a key is set are
  always encrypted (CHAT/DM payloads; HELLO nickname is also
  encrypted — a peer without the key then cannot learn the nickname,
  which is the correct privacy direction; ACKs are encrypted too
  (SPEC §8.3, 2026-12-11) so a key-less node cannot forge DM
  delivery; PING/PONG payloads are protocol values, sent
  unencrypted so link checks work across key/no-key mixes).
- AAD (SPEC §8.1, 2026-12-11): the 11-byte wire header is the GCM
  additional authenticated data.
- Keyed RX (SPEC §8.3, 2026-12-11): with a key set (or a key
  fault), plaintext CHAT/DM/ACK are dropped and counted
  (`plain dropped` in status, a log notice); plaintext HELLO/PING/
  PONG are still accepted. Only authenticated frames enter the
  dedup ring.

  *Audit note:* SPEC §8 does not explicitly say whether HELLO is
  encrypted. **D4, decided at approval (middle option):** HELLO
  payloads are encrypted whenever a group key is set, on *all*
  normal HELLO paths (Settings HELLO row, serial `hello`). A
  plaintext HELLO exists only as distinct, explicitly labelled
  actions — the Settings `HELLO (plain)` row and serial
  `hello plain` — for the deliberate case of introducing a
  key-less peer; both go through the same `gated_tx` funnel. On
  RX, plaintext HELLOs are learned normally; encrypted HELLOs are
  learned only when they decrypt.

## 10. Serial console

Kept from the monitor and extended to a line-based command set
(single-key `S` retained for compatibility):

| Command | Effect |
|---|---|
| `S` / `status` | clear screen + status summary (existing format + node/cfg/budget/DM state) |
| `id <1-254>` | set node ID (persisted) |
| `name <nick>` | set nickname, ASCII ≤ 12 (persisted) |
| `ch <0-7>` | set channel (persisted; retunes RX; selection only — no free frequency input exists anywhere) |
| `key <passphrase>` / `key off` | set/clear group key (§9) |
| `hello` | send HELLO now (manual; encrypted when a key is set; same as the Settings HELLO row) |
| `hello plain` | send a *plaintext* HELLO (explicit D4 action; same as the Settings `HELLO (plain)` row) |
| `send <text>` | broadcast CHAT from the console |
| `dm <id> <text>` | DM with ACK to a node |
| `ping <id>` / `ping all` | PING a node / broadcast |
| `peers` | print the address book |

Boot sequence (unchanged discipline): banner → 5 s wait → config
load → RF switch (halt if the PI4IOE is absent, as now) → display
init → keyboard init → SX1262 init (halt on failure, as now) →
budget restore → continuous RX. **Nothing is transmitted at boot.**

## 11. `tx-enabled` handling (AGENTS.md rule 5)

`firmware/adv/Cargo.toml` gains the same feature as Core2:

```toml
[features]
tx-enabled = []
```

- Without the feature: no TX code is compiled (the `gated_tx`
  funnel, DM/HELLO/PING send paths are `#[cfg]`-gated out; Enter
  and send commands answer `TX disabled in this build`). The app is
  then a UI-equipped RX monitor.
- With the feature: full behaviour above.
- The delivered verification image is built **with**
  `--features tx-enabled` deliberately, and `firmware/adv/README.md`
  will state that, mirroring the Core2 README. The boot log and the
  `S` status print the build's TX state (Core2 pattern).

## 12. Design audit (Phase 2) — checklist and verdicts

Checked 2026-12-10 against SPEC.md, the certification constraints,
AGENTS.md, and the verified hardware facts (§2). Verdicts:
**PASS** / **FIXED-IN-DESIGN** (gap found, closed by this design) /
**OPEN** (needs zin3, §13).

### SPEC Part 1 (protocol)

| Clause | Check | Verdict |
|---|---|---|
| §1.2 no automatic TX | Only user actions + ACK/PONG direct responses transmit; boot transmits nothing | PASS |
| §2 PHY table | All values from `jcp1_core::phy`; CH0–7 only; BW125/SF7/CR4/5/preamble 8/sync 0x12 | PASS |
| §2 frame ≤ 128 B | Input clamped to 117/109 payload → wire ≤ 128 B | PASS |
| §3 JP-CAP profile | 6 dBm fixed from `Profile::JpCap`; no user power setting anywhere in UI/serial | PASS |
| §4 frame format | Codec reused unchanged; **gap:** codec neither writes nor exposes the AuthTag → core API addition specified (§4 item 1) + encrypted test vector required in the implementation PR | FIXED-IN-DESIGN |
| §4.1 frame types | CHAT/DM/ACK/PING/PONG/HELLO all routed (§6.2); reserved types fail decode → dropped | PASS |
| §5 text rules | `sanitize_ascii` at input *and* at send; no fragmentation; limits enforced | PASS |
| §6.1 frequency check | Structural: frequency only via `channel_freq_hz` | PASS |
| §6.2 ToA < 350 ms | `check_toa` in the funnel; rejection shows `too long`, input kept | PASS |
| §6.3 LBT | RSSI energy detection at −80 dBm (CAD not used); backoff 20–80 ms × ≤5; two-set hardening changes measurement procedure only, never the threshold (§7) | PASS |
| §6.4 budget | 720 s total / 360 s per channel via core `Budget`; persisted (§8) | PASS |
| §6.5 min interval | 10 ms post-TX gap enforced in the funnel | PASS |
| §6.6 retries | DM ≤ 2 retries @ 800 ms + jitter, budget-counted; broadcast CHAT never retried; ACKs not retried | PASS |
| §7 nodes/book | Manual IDs 1–254 validated; book fields = id/nick/last-heard/last-RSSI; persisted; unknown sender shown as `ID:xx` | PASS |
| §8 encryption | **gap:** SPEC pins neither the KDF nor the nonce byte layout → both pinned in §9; SPEC amendment + test vector required in the implementation PR. Undecryptable → counter only; key never on air | FIXED-IN-DESIGN (D1 DECIDED at approval: PBKDF2, §13) |
| §8 HELLO encryption | SPEC silent → D4 middle option (encrypted by default; plaintext only via explicit labelled actions) | DECIDED at approval (§13) |
| §9 RX processing | Continuous RX; silent drop of bad frames; dedup 64; ACK via the funnel; name + RSSI/SNR display | PASS |
| §10 open items | LBT-vs-certification equivalence still officially unconfirmed (unchanged by this design); verification stays on the conducted link / shielded environment first | PASS (status unchanged) |

### SPEC Part 2 (ADV app)

| Clause | Check | Verdict |
|---|---|---|
| §2.1 chat screen | Status bar (CH, TX-hour total, RX state), log `name> text (rssi/snr)`, input line + remaining count, TX-failure reasons in the status area | PASS (battery % conditional on §2.4 verification) |
| §2.2 settings screen | Channel = selection only; HELLO buttons present and manual. Nickname/ID/passphrase editing moved on-device at approval (D2), so no deviation remains | DECIDED at approval (§13) |
| §2.3 peers screen | Book list with last-heard/RSSI; selection → DM target; `p` = PING | PASS |
| §3 keys | Enter/Backspace/Esc semantics as specified; Fn combos fixed in §5; 117-char clamp | PASS |
| §4 state/radio | No TX at boot; TX sequence = funnel; ACK wait 1.5 s; undelivered marking; drawing only in main loop | PASS |
| §5 persistence | Settings + Seq + book in NVS; history RAM-only | PASS |
| §6 error table | `busy, not sent` / `too long` / `tx budget exhausted` mapped; undecryptable → counter; Cap/init failure → halt with error (existing monitor behaviour) | PASS (budget row shows used/limit; exact "minutes until recovery" not shown — Budget has no such API; accepted simplification) |
| §7 non-goals | Nothing designed beyond scope | PASS |
| §8 milestones | This app merges M2+M3+M4 into one delivery (zin3's instruction); conducted-link verification first | PASS |

### Certification constraints (Cap LoRa-1262, 211-251216 basis)

Channels 922.0–923.4 (8) ✓ · BW125 ✓ · TX ≤ 5 mW cap → 6 dBm
(≈4 mW) setting ✓ · single TX < 0.4 s enforced at 350 ms gate ✓ ·
carrier sense −80 dBm ✓ · cumulative 720 s/h + 360 s/h/ch ✓ ·
no automatic transmissions ✓. Stock antenna only (unchanged
hardware assumption from SPEC §3).

### AGENTS.md rules

| Rule | Verdict |
|---|---|
| 1 frequencies only from core | PASS — no frequency literal exists in the app design |
| 2 all TX through gate + LBT | PASS — single `gated_tx` funnel, ACK/PONG included |
| 3 power only from Profile | PASS |
| 4 no automatic TX | PASS |
| 5 tx-enabled default OFF | PASS (§11) |
| Code: core no_std / dependency-free | PASS with recorded justification — `aes-gcm` + `sha2` are no_std and SPEC Part 2 §1 mandates shared RustCrypto crypto (§4 item 5) |
| Code: protocol changes update SPEC + vectors | Required of the implementation PR (§4 intro, §9) |
| Code: host tests pass before builds | Staging plan (§14) keeps `cargo test` green at every stage |

### Hardware-fact audit

Display pins/host/clock/geometry/invert and keyboard
controller/address/bus/INT/matrix/event protocol/key map are all
taken from primary sources (§2) — no value is carried over from the
original Cardputer except where the ADV sources themselves confirm
it (display pins are identical on ADV; the keyboard is *different*
and this design uses the ADV's TCA8418, not the 74HC138 matrix).
GPIO conflict sweep across radio/display/keyboard/battery/SD: no
overlaps. **No blocker found.**

## 13. Decision points — all decided by zin3 at approval (2026-12-10)

- **D1 — KDF: PBKDF2-HMAC-SHA256** (100 k iterations, salt
  `JCP-GROUP-KEY-v1`, 32 B output, key = first 16 B). The design
  recommendation was adopted; single SHA-256 was rejected.
- **D2 — Settings editing: full on-device editing.** Nickname,
  node ID, channel *and* passphrase set/clear are all editable on
  the device (Settings screen, §5); the passphrase editor is
  masked and the passphrase is never echoed to the serial log or
  shown after entry. Serial equivalents remain as a parallel
  path. (Broader than the design's v1 recommendation, per the
  standalone principle in §1.)
- **D3 — Design doc home: `spec/ADV-APP-DESIGN.md`** (as
  committed; `firmware/adv/README.md` links to it).
- **D4 — HELLO encryption: middle option.** HELLO payloads are
  encrypted whenever a group key is set, on all normal HELLO
  paths. A plaintext HELLO exists only as distinct explicit
  actions, clearly labelled: the Settings `HELLO (plain)` row
  and serial `hello plain`.

## 14. Implementation staging (for the follow-up, after approval)

Branch `adv-chat-app`, one PR, staged commits, `cargo test` green
and both feature variants compiling at every stage:

1. Core additions (§4): frame tag access, `lbt_decide`, `book.rs`,
   `text.rs`, `crypto.rs` + tests + SPEC §8 amendment + encrypted
   test vector.
2. Platform layer: `display.rs`, `font.rs`, `keyboard.rs`
   (display/keyboard smoke behaviour on the existing monitor main).
3. Chat core on serial: `radio.rs` funnel + routing + DM/ACK/PING
   state, serial commands; UI still serial-only at this stage.
4. UI wiring: screens, input editor, log model on the display.
5. Persistence: `store.rs` (cfg/seq/book; budget port from Core2).
6. Encryption wiring + `tx-enabled` feature + README; build the
   tx-enabled image to `~/workspace/jcp1-builds/chat-adv/`
   (the M1 monitor image path is left untouched).

Interop with the existing Core2 TX-check firmware (same PHY/frame
format) for the conducted-link test — ADV CHAT appears in Core2's RX
log; Core2 `T` appears on the ADV screen as a chat from ID 2; Core2
does not ACK, so an ADV DM to ID 2 correctly ends `!` (undelivered);
Core2 sends with Seq restarting at 1 per boot, so after a Core2
reboot the ADV dedup ring may swallow its first frames until the
ring turns over — restart the ADV app to reset the ring during
bench tests.
