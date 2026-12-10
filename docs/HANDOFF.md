# Handoff — JCP LoRa chat (frozen 2026-12-11)

Development is paused here and migrating to a different environment
(Claude Code). This document is the cold-start snapshot: what the
project is, what is verified, what is broken, and what to do next.
It is based on the repo documents (`spec/SPEC.md`,
`spec/ADV-APP-DESIGN.md`, `AGENTS.md`, firmware READMEs) and on
hardware acceptance logs through 2026-12-11 (JST). Anything not
re-verified while writing this is marked **unverified**.

## 1. Project overview

**JCP** is a raw-LoRa short-text chat protocol plus device apps,
designed to stay inside the Japanese radio certification （技適）
conditions of the M5Stack radio modules it runs on. Goal: short
messages between friends at event venues / indoors, short range.
Text is romaji/ASCII (keyboards exist; Japanese input is a v1
non-goal). No mesh relay, no beacons, no LoRaWAN.

Devices:

| Device | Radio | Role / status |
|---|---|---|
| Cardputer ADV | Cap LoRa-1262 | Primary chat app (`firmware/adv`) |
| Core2 | Module13.2 LoRa-1262 (M149, contains Stamp LoRa-1262) | Bench peer / TX-check + RX (`firmware/core2`) |
| Cardputer Zero | Cap LoRa-1262 | Future Linux daemon (`zero/`, not started) |
| Cardputer (original) | — | Excluded (Cap cannot attach) |

The owner (zin3) has exactly one ADV, which is why the Core2 is the
second endpoint for link tests. Language is Rust from the start;
Arduino/C++ vendor assets are documentation only, never
dependencies. Overarching UX principle (zin3): **standalone
on-device operation wherever feasible** — no user-facing function
may be serial-only; serial is debug/fallback + log.

Repo layout:

| Path | Contents |
|---|---|
| `spec/SPEC.md` | Protocol (Part 1) + ADV app spec (Part 2), Japanese |
| `spec/ADV-APP-DESIGN.md` | Approved ADV app design (English, D1–D4 decided 2026-12-10) |
| `spec/test-vectors/v1.json` | Wire/crypto test vectors |
| `crates/jcp1-core/` | `no_std` protocol core: frame codec, PHY/profiles/ToA, TX gate + airtime `Budget`, address `book`, `text`, `crypto` |
| `firmware/adv/` | ADV chat app (ESP32-S3, esp-idf-svc, lora-phy) |
| `firmware/core2/` | Core2 TX-check/RX (ESP32, vendored lora-phy — see quirks) |
| `zero/`, `tools/` | Placeholders (Zero daemon not started; host tools) |
| `docs/HANDOFF.md` | This file |

### Branch / PR state at freeze

| Branch | Head (pre-handoff) | Notes |
|---|---|---|
| `main` | `6e9c626` | PRs #1–#3 merged (ADV RX monitor, status UX, Core2 TX-check) |
| `adv-chat-app` | `ffcd4a5` (+ this doc commit) | **PR #4 open, unmerged, base `main`, mergeable** |
| `adv-chat-design` | `8a9b313` | Design-only commit; also cherry-picked into PR #4 |
| `adv-status-ux` | `a901141` | Merged via PR #2; worktree `~/projects/m5stack-jcp-lora-chat-advux` on muse-dev-1 |
| `m1-adv-rx-firmware` | `b8bb4cf` | Merged via PR #1 |
| `tx-check-firmware` | `ba510c1` | Merged via PR #3 |

PR #4: https://github.com/zinntikumugai/m5stack-jcp-lora-chat/pull/4
— "ADV chat app: full JCP chat for Cardputer ADV (design-approved,
D1-D4)", 21 commits at freeze. Contains: the approved design doc,
jcp1-core additions (auth-tag API, two-set LBT decision, book,
text, crypto), the full ADV chat app (display/keyboard/UI, DM/ACK,
PING/PONG, HELLO, NVS persistence, encryption, `tx-enabled`
feature), the Core2 DIO1-driven RX rewrite + watchdog fix, the
8×16 font change, and many Copilot-review fixes. Copilot
auto-review is enabled by ruleset (push → review). Several review
threads remain displayed unresolved although the code is fixed
(Copilot does not always flip them); see §7.

The last commit `ffcd4a5` ("Core2: replicate do_rx RX-entry steps
in arm path, fix DIO1 mask, add RX energy diagnostic") was made by
a diagnostic agent that was cancelled mid-investigation. It is
committed and pushed, the branch builds (Core2 tx-enabled
`cargo check` verified at freeze), host tests pass (35), but the
change is **not yet hardware-tested**. Treat it as a hypothesis
plus diagnostics, not a verified fix.

## 2. Certification constraints (non-negotiable)

These come from the modules' Japanese certifications and the Cap's
primary test report (read directly 2026-12-08). Software must stay
inside them; the stock/preset apps do **not** (vendor samples use
868 MHz / SF12 / 22 dBm; Meshtastic JP preset exceeds the certified
channels/power; the official Zero LoRa app v1.0.5 JP preset uses
SF11 frames of ~0.87–2.84 s, which the certification's test basis
does not clear).

- Cap LoRa-1262: certification **211-251216**. Stamp LoRa-1262
  (inside M149): **211-260117**.
- Frequencies: **922.0–923.4 MHz, 8 channels** (200 kHz spacing),
  default **CH4 = 922.8 MHz**. BW125 fixed, **SF7** fixed, CR 4/5,
  preamble 8, sync word 0x12, explicit header, hardware CRC,
  frame max 128 B.
- TX power fixed by profile, no user setting: **JP-CAP 6 dBm**
  (certified cap 5 mW at BW125), **JP-STAMP 8 dBm** (cap 8 mW).
- Test-report transmission-time basis: **ON < 0.4 s**, OFF > 2 ms,
  total < 720 s/hour, per channel < 360 s/hour. Carrier sense
  tested at **−80 dBm** at the antenna terminal (no CS duration in
  the report). There is no 4-second mode in the certification.
- Mandatory TX gate for every transmission: certified channel
  only; computed time-on-air **< 350 ms**; LBT (carrier sense at
  −80 dBm); rolling-hour budget **< 720 s total and < 360 s per
  channel**; post-TX gap; bounded retries (broadcast never
  auto-retried; DM retries bounded, each fully gated).
- **No automatic/periodic transmissions** (no beacons, no
  auto-HELLO, no auto-relay). TX is user-initiated or a direct
  ACK/PONG response only.
- OTA use: **stock certified antennas only**. (Antenna-gain
  consistency is unresolved: bundled antennas are specified 3 dBi
  vs certification reference dipoles 2.14 dBi Cap / 2.37 dBi Stamp.
  Do not fit higher-gain antennas.)
- Default builds have TX **disabled** (`tx-enabled` cargo feature
  off); enabling TX is a deliberate, reviewed step.

`AGENTS.md` radio-safety rules 1–5 (summary): (1) frequencies only
from `jcp1_core::phy::channel_freq_hz`, never hard-coded, never
copied from vendor samples; (2) every TX through the `jcp1-core`
gate + platform LBT, no direct radio TX elsewhere; (3) TX power
only from `jcp1_core::phy::Profile`, no user-facing power setting;
(4) no automatic/periodic TX; (5) default builds TX-disabled.

Open regulatory uncertainties (documented, not blocking the
current design): whether RSSI-based LBT is officially equivalent
to the certification carrier-sense test; Stamp test-report
conditions not read from its primary report; whether the finished
M149 product carries certification beyond the Stamp inside; the
antenna-gain item above.

## 3. Architecture

### jcp1-core (`crates/jcp1-core`, no_std)

Frame codec (11-byte header: magic `0x4A 0x43`, Ver/Type, Flags,
Src, Dst with broadcast 0xFF, Seq u32 LE, payload length; payload
max 117 B plain / 109 B encrypted), PHY profiles + ToA, TX gate
and rolling-hour `Budget` (snapshot/restore for NVS), two-set LBT
decision (`gate::lbt_decide`, pure + host-tested), address book,
text sanitizing, and group crypto. Host tests: **35 passed** at
freeze (`cargo test -p jcp1-core`).

Frame types: CHAT / DM / ACK / PING / PONG / HELLO. Node IDs are
manually assigned 1–254; the address book (≤32) is learned from
HELLO and persisted; dedup on recent (Src, Seq).

### Encryption

- KDF (decision D1): **PBKDF2-HMAC-SHA256**, salt ASCII
  `JCP-GROUP-KEY-v1`, 100,000 iterations, 32-byte output, key =
  first 16 bytes.
- **AES-128-GCM**, nonce = Src ‖ Seq(LE) ‖ 0×7, tag truncated to
  8 bytes. Keys are never transmitted; only the derived key is
  stored (passphrase never stored, never logged, masked on entry).
- HELLO policy (D4): HELLO is encrypted whenever a group key is
  set, on every normal path; plaintext HELLO exists only as
  distinct explicit actions (Settings `HELLO (plain)` row, serial
  `hello plain`). ACK/PING/PONG are always plaintext.
- Plaintext is the default with no key set; undecryptable frames
  are counted/noticed only, body never shown or logged.

### ADV app (`firmware/adv`)

Single async main loop; modules `display.rs` (ST7789V2, strip
rendering), `font.rs` (Spleen 8×16, BSD-2-Clause), `keyboard.rs`
(TCA8418), `ui.rs` (Chat/Peers/Settings, 30×8 grid), `radio.rs`
(single `gated_tx()` funnel for CHAT/DM/ACK/PONG/HELLO/PING),
`store.rs` (NVS), `chat.rs` (routing, DM/ACK/PING state). Serial
console in parallel (`S`, `send`, `dm`, `ping`, `hello`,
`hello plain`, `peers`, `id`, `name`, `ch`, `key`, `key off`,
`help`). UI is black/white only (status bar inverted), so panel
RGB/BGR order is currently irrelevant. Settings editing is fully
on-device including masked passphrase set/clear (D2).

LBT two-set hardening: a set is 5 RSSI samples 5 ms apart (raw
0x00 invalid; set value = max of valid). Set 1 < −80 dBm → clear;
set 1 ≥ −80 with spread < 10 dB → busy; set 1 ≥ −80 with spread
≥ 10 dB (self-contradictory, e.g. the known raw-0x80 outlier) →
settle, then set 2 decides at face value; set 2 all-invalid →
measurement failure, TX skipped (never cleared).

### Persistence (NVS namespace `jcp1`, event-driven writes)

Keys: `budget` (airtime ledger snapshot; saved by the funnel
after recording, **before** TX; corrupt/unreadable → exhausted
fail-safe; restore re-anchors usage into the restore-time minute,
over-restricting but never under-counting), `seq` (Seq high-water
mark saved before every TX attempt so a reboot can never rewind
into nonce reuse; corrupt → random jump-forward), `cfg`
(ID/channel/nickname/has_key), `gkey` (derived key only; written
before `cfg`), `book` (address book, rate-limited saves).
Fail-closed rules from review rounds: persistence failure blocks
TX; cfg/gkey mismatch latches a TX-blocking key fault (never
silent plaintext; clearable on-device); corrupt cfg latches the
fault rather than falling back to plaintext defaults; missing
budget NVS handle blocks TX. Defaults: ID 1, nickname `adv1`,
CH4, no key. Note: flashing a merged image overwrites NVS, so
budget/identity reset on every merged-image flash (observed).

### Core2 firmware (`firmware/core2`)

Bench peer: serial `T` (one gated frame, Src 2, payload
`JCP TEST 12345`), `C` (10-frame burst, 1 s intervals), `S`
status, `R` retry init. TX via gate + LBT at JP-STAMP 8 dBm,
completion detected by DIO1 level polling. RX is DIO1-driven with
raw packet reads (see quirks). Budget persists in NVS with the
same semantics as above. Screen stays dark (AXP192 display/touch
not initialized) — normal.

## 4. Verified on hardware

Conducted link = coax + 30 dB attenuator between the modules
(RP-SMA adapters; Cap/M149 ports are RP-SMA).

- **2026-12-09**: Core2+M149 → ADV+Cap JCP frames received;
  `C` burst **11/11 TX, 11/11 RX**, decode failures 0, ADV RSSI
  ≈ −21 dBm; oscilloscope burst ON ≈ **60 ms** (calc ToA 61 ms,
  ~15% of the 0.4 s yardstick), ~1 s spacing.
- **2026-12-10**: Core2 budget NVS persistence acceptance (send →
  reboot → "restored from NVS (61 ms used, re-anchored)").
- **2026-12-11**: ADV chat app boots and runs (after stack fix);
  Core2 `T` received and shown in the app (`#2> JCP TEST 12345`,
  −24 dBm / SNR 12 dB); ADV chat TX sent through the gate
  (app-level log, gate PASS); address book learned the peer;
  8×16 font UI; Core2 task-watchdog starvation fixed (idle log
  quiet); ADV main-task stack high-water ≈ 41 KB free.
- Host tests 35/35; both firmware variants (default /
  `tx-enabled`) build warning-free for ADV and Core2 (verified
  repeatedly through the review rounds; Core2 tx-enabled
  `cargo check` re-verified at freeze).

## 5. Broken / not yet verified

### Prime open bug: ADV → Core2 reception

ADV frames produce **zero** Core2 log lines. Core2 status after
ADV sends: `RX ok=0 decode_fail=0 radio_err=0 recoveries=0` —
DIO1 never asserts for ADV frames (live-confirmed 2026-12-11,
including after Core2's own TX, so post-TX re-arm is in scope).
Reverse direction works on the same chain. This direction was
never verified before the chat-app acceptance.

History: originally Core2 RX used lora-phy `rx()`, which depends
on GetIrqStatus flags that read as zero on this board, so packets
were dropped in recovery (`radio_err`/`recoveries` incremented).
Rewritten DIO1-driven (raw GetRxBufferStatus / GetPacketStatus /
ReadBuffer, DIO1 mask narrowed to end-of-packet events). Then a
watchdog starvation from sub-tick polling sleeps (fixed, §6).
After that: complete silence — no RX, no error, no recovery.

Candidates (unresolved):
1. ADV TX energy never reaches the chain: Cap RF switch state
   during TX (PI4IOE P0), PA config, or DIO2-as-RF-switch-control
   expectation mismatch. ADV RX works, so the RX path through the
   switch is fine; TX emission itself has never been received by
   anything or measured.
2. Core2 not actually in continuous RX with RxDone routed to
   DIO1: arm sequence, SetDioIrqParams bytes/order, SetRx timeout
   parameter (continuous = 0xFFFFFF), something overwriting radio
   state after arm (boot self-test, gated_tx restore, post-TX
   re-arm), RX gain/bypass (M5IOE1 IO3) state.

`ffcd4a5` (untested) addresses candidate 2 partially: replicates
lora-phy `do_rx` RX-entry steps in the arm path
(SetStopRxTimerOnPreamble, SetLoRaSymbTimeout(0), RxGain
register), corrects `RX_DIO1_IRQ_MASK` 0x0262 → 0x0242 (0x0262
wrongly included HeaderError 0x0020; intended set is
RxDone 0x0002 | CrcErr 0x0040 | RxTxTimeout 0x0200), and adds
diagnostics: an `RX armed: dio1=.. rssi_inst=..` line after every
arm and a rate-limited `RX energy:` line when instantaneous RSSI
exceeds −80 dBm during the DIO1 poll. **First acceptance run with
this build separates "energy arrives but no RxDone" from "no
energy arrives"** — do that before more code changes. A scope on
the conducted chain during ADV TX is the other discriminator.

Acceptance: ADV sends chat → Core2 logs `RX len=…` + `JCP ok …
payload="…"` and `S` shows RX ok incrementing, radio_err /
recoveries staying 0; back-to-back sends each logged once; Core2
`T` still received by ADV and ADV→Core2 still works after it;
idle log quiet for minutes.

### Remaining acceptance checklist (not yet run)

- DM + ACK end-to-end (needs a second chat-capable node or Core2
  ACK support; DM to ID 2 correctly ends `!` because Core2 does
  not ACK — that part is expected behaviour, **unverified** on
  device).
- On-device settings editing: nickname, node ID, channel, masked
  passphrase set/clear, key-fault clear flow.
- HELLO encrypted vs `HELLO (plain)` behaviour with a key set
  (keyless peer learns only the plain one).
- ADV app budget restore across reboot (send → reboot → status
  shows restored). Note merged-image flashing wipes NVS.
- Encrypted chat between two keyed nodes.
- OTA test with stock antennas (compliant settings only). Not yet
  started; conducted link first.
- Known bench caveat: Core2 resets its Seq every boot, so after a
  Core2 reboot the ADV dedup ring may swallow its first frames —
  restart the ADV app to reset the ring during bench tests.

## 6. Hardware quirks catalog

### Core2 + M149

- **GetIrqStatus / GetStatus data bytes read as zero** through
  every SPI framing tried (datasheet- and Semtech-driver-checked
  byte-for-byte; suspect is the ESP-IDF async SPI layer on this
  ESP32). The status byte itself tracks chip state (0xe0 in TX).
  Workarounds: TX completion and RX packet fetch are DIO1
  (G35) level-polling driven; `ClrIrqStatus(0xFFFF)` writes work
  and drop DIO1. Never base logic on GetStatus/GetIrqStatus data.
  Raw reads that DO return real data use the async multi-operation
  framing `[Write(op), Read(status), Read(data)]` (LBT RSSI:
  quiet link raw 0xc0 = −96 dBm). Blocking single-transfer reads
  regressed to zeros — do not reintroduce. Boot self-test reads
  GetRssiInst as −64 dBm consistently (known board quirk; the LBT
  path reads correctly in operation, with an occasional raw 0x80
  outlier that the two-set rule absorbs).
- **AXP192 M-Bus 5 V**: module is powered from BUS_5V, not driven
  by default. Init sequence (from M5Core2 `SetBusPowerMode`
  output mode): reg 0x91 ← (old&0x0F)|0xF0; reg 0x90 ←
  (old&0xF8)|0x02; reg 0x10 ← old|0x04.
- **M5IOE1** expander at **0x74** (UID 0xb7d8, REV 0x41): needs
  the official wake signal + wait before probing, and the ESP32
  legacy I2C SCL clock-stretch timeout set explicitly (~12.5 ms;
  esp-idf-hal only sets it when configured). RST/BYPASS/PWR_EN are
  M5IOE1 IO2/IO3/IO5, not GPIOs. DIP switches: SW1 pos 3 (NSS
  G27) + pos 7 (BUSY G19), SW3 pos 1 (IRQ/DIO1 G35); MOSI G23,
  MISO G38, SCK G18, I2C SDA G21/SCL G22. Stacking requires
  removing the battery bottom + small M-Bus expansion PCB; module
  seats shallowly.
- **Vendored lora-phy** (`firmware/core2/vendor/lora-phy`,
  `[patch.crates-io]` in core2's Cargo.toml only): stuck-IRQ guard
  in `LoRa::rx` (pacing + bounded rounds → `RadioError::Irq`).
  `rx()` is no longer called on Core2; guard kept as defence. See
  `vendor/lora-phy/PATCHES.md`. ADV build uses stock lora-phy —
  do not port Core2 zero-read workarounds to ADV (its IRQ reads
  work).
- CRC-error frames: flags unreadable and GetPacketStatus has no
  CRC flag, so payloads go through JCP decode; bit-flipped frames
  fail decode and count `decode_fail`. Spurious DIO1 events are
  detected by length validation + exact-bytes fingerprint of the
  previous packet, counted as `radio_err`, rate-limited recovery.

### ADV + Cap

- Pins: LoRa NSS G5, MOSI G14, MISO G39, SCK G40, DIO1 G4, RST G3,
  BUSY G6; internal I2C SDA G8/SCL G9 (PI4IOE 0x43 RF switch P0
  high = antenna switch enabled; TCA8418 keyboard 0x34, INT G11);
  display ST7789V2 240×135 on SPI3 @ 40 MHz (SCK G36, MOSI G35,
  CS G37, DC G34, RST G33, backlight G38 LEDC; offsets X=52/Y=40,
  inversion on); battery ADC G10 (divider ratio 2.0, verified
  from M5Unified). SPI2 shared with microSD (CS G12, unused).
- TCXO 3.0 V LDO assumption consistent with successful init on
  both boards (not directly proven).

### Cross-cutting lessons

- **Sub-tick sleep busy-wait trap**: `CONFIG_FREERTOS_HZ=100`
  (1 tick = 10 ms); ESP-IDF `usleep()` busy-waits for requests
  shorter than one tick and only calls `vTaskDelay` at ≥10 ms.
  A 2 ms poll loop starved IDLE0 → task watchdog every 5 s.
  Poll sleeps must span ≥1 tick (RX poll now 20 ms, TX poll
  10 ms). DIO1 is latched, so slower polling loses no frames.
- **Async future stack overflow**: the ADV app future (~12 KB
  state) passed by value into `block_on` overflowed the 32 KB
  main-task stack deterministically at boot (looked like an ADC
  crash; it was not). Fixed with `Box::pin` + 64 KB main stack +
  boot high-water logging. Keep large state off the stack.
- **espflash merged-image artifacts are benign**: boot log shows
  "ESP-IDF v6.1" (espflash's bundled bootloader; actual IDF is
  v5.2.3), "multiple DROM segments" warning, garbled app
  descriptor strings. The ELF descriptor is fine.
- `select` cancelling lora-phy `rx()` mid-processing is a known,
  previously accepted/documented potential (upstream warns it can
  lock up; mitigated, never observed on ADV). Still flagged by
  Copilot; see §7.

## 7. Open decisions awaiting zin3

1. **Header-as-AAD**: authenticate the encrypted frame header as
   AES-GCM additional data. Currently Dst/Type/Flags of an
   encrypted frame can be altered without breaking decryption
   (Src/Seq alteration breaks the nonce). Wire-crypto change:
   SPEC §8 + test vectors + both ends. Cheapest before anything
   is deployed to friends. (PR #4 review thread.)
2. **Reserved-flag rejection**: reject frames with nonzero
   reserved flag bits (strictness; future flags would come with a
   Ver bump). Cheap, no wire change for compliant senders.
   (PR #4 review thread.)
3. **ADV airtime timestamp**: budget recorded with the
   pre-backoff timestamp in `radio.rs` (small valid bug from
   review; needs ADV rebuild).
4. **PR #4 merge**: merge decision is zin3's. Before merging,
   ideally: ADV→Core2 RX resolved or explicitly accepted as a
   known issue, decisions 1–3 settled, stale Copilot threads
   resolved/closed (Seq persistence, Core2 lockfile, nickname
   validation, CRCError indistinguishability — code-fixed or
   answered, Copilot hasn't flipped them).
5. Longer-term: Zero daemon, second ADV-class node for real
   two-way chat/DM testing, store-and-forward, address-book
   onboarding flow for friends.

## 8. Build / flash / test

Toolchain: mise pins host Rust **1.100.1** (`mise.toml`); ESP
xtensa toolchain from espup (`~/export-esp.sh`), outside mise.
On muse-dev-1 (shared dev VM; check `~/logs/resources.log`, heavy
builds via `~/bin/heavy-build.sh` — machine-wide flock):

```sh
# Host tests (protocol core)
cargo test -p jcp1-core            # 35 tests at freeze

# Firmware (ADV shown; Core2 analogous in firmware/core2)
export PATH="$HOME/.cargo/bin:$PATH"
export RUSTUP_TOOLCHAIN=esp        # do NOT use mise rust here
export LD_LIBRARY_PATH="$HOME/local-libs"   # libxml2.so.2 symlink workaround
source ~/export-esp.sh
cd firmware/adv
~/bin/heavy-build.sh cargo build --release                    # TX disabled
~/bin/heavy-build.sh cargo build --release --features tx-enabled
```

Known workarounds (details in firmware READMEs): mise shim
shadowing the esp toolchain breaks xtensa builds;
`~/local-libs/libxml2.so.2` → system `libxml2.so.16` for
esp-idf-sys's esp-clang; `CONFIG_SPI_MASTER_ISR_IN_IRAM=n` in
sdkconfig.defaults (IRAM option compiles out the async SPI impl
lora-phy needs); esp-idf-svc 0.52.1 / esp-idf-hal 0.46.2 /
ESP-IDF v5.2.3 / lora-phy 3.0.1 pinned in Cargo.lock files.

Merged images + flashing (from the host PC; serial 115200):

```sh
# ADV (8 MB flash, ESP32-S3)
espflash save-image --chip esp32s3 --merge --flash-size 8mb \
  --flash-mode dio --flash-freq 80mhz jcp1-adv <out.bin>
esptool --chip esp32s3 --port /dev/cu.usbmodem* write-flash 0x0 <out.bin>

# Core2 (16 MB flash, ESP32) — do not mix images
espflash save-image --chip esp32 --merge --flash-size 16mb \
  --flash-mode dio --flash-freq 40mhz jcp1-core2 <out.bin>
esptool --chip esp32 --port /dev/cu.usbserial-* write-flash 0x0 <out.bin>
```

Last delivered bench images (tx-enabled, on the Muse VM, not in
git): ADV `jcp1-builds/chat-adv/jcp1-adv-chat-flash-8MB.bin`
(8,388,608 B; build of `3324844`), Core2
`jcp1-builds/tx-check-core2/jcp1-core2-flash-16MB.bin`
(16,777,216 B; build of `cdf0f33` — predates the untested
`ffcd4a5` diagnostic; rebuild before the next acceptance run).
**Unverified**: exact md5s are in the chat history, not recorded
here; rebuild from source rather than trusting old binaries.

## 9. Issue list (to file on GitHub)

The repo PAT used by the previous environment lacks Issues
permission (`Resource not accessible by personal access token
(repository.issues)`), so these could not be filed at freeze time.
File them when access allows; bodies should carry context,
evidence, acceptance criteria, and links to PR #4 + this file.

1. **ADV→Core2 reception broken: Core2 RX ok=0, DIO1 never
   asserts for ADV frames** — §5 above. First step: acceptance
   run with the `ffcd4a5` diagnostics; scope the conducted chain
   during ADV TX.
2. **Protocol decisions pending: header-as-AAD + reserved-flag
   rejection** — §7 items 1–2.
3. **ADV airtime budget recorded with pre-backoff timestamp** —
   §7 item 3.
4. **Hardware acceptance checklist remaining** — §5 checklist.
5. **PR #4 merge readiness / stale Copilot threads** — §7 item 4.

## 10. Suggested next steps (priority order)

1. Rebuild Core2 image from `ffcd4a5`, flash, run the diagnostic
   acceptance (ADV send while watching Core2 `RX armed` /
   `RX energy` lines). This splits the prime bug in half in one
   run. If no energy: investigate ADV TX emission (RF switch /
   DIO2 / PA) with a scope. If energy but no RxDone: Core2 arm /
   mask / SetRx state.
2. Fix ADV→Core2 reception; run the full two-way acceptance
   (chat both ways, back-to-back, post-TX re-arm, idle quiet).
3. Settle decisions §7.1–7.3 with zin3; implement in one batch
   (SPEC + test vectors if AAD is adopted).
4. Complete the §5 acceptance checklist (settings editing,
   passphrase, HELLO modes, budget restore, DM `!` path).
5. Resolve stale PR #4 threads; zin3 merges PR #4.
6. OTA antenna test (stock antennas, compliant settings), then a
   second chat node (Zero daemon or another ADV) for real
   two-way/DM/encrypted testing.
