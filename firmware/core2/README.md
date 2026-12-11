# firmware/core2 - M5Stack Core2 + Module13.2 LoRa-1262 (M149)

ESP32 (Xtensa LX6) + Module13.2 LoRa-1262 (Stamp LoRa-1262 / SX1262).
Rust on esp-idf-svc, SX1262 via lora-phy.

## Status: TX-check firmware (branch `tx-check-firmware`)

Companion transmitter for the M1 receiver (Cardputer ADV + Cap
LoRa-1262, `firmware/adv`, RX-only). zin3 owns exactly one ADV, so the
second JCP endpoint for the conducted (coax) link test lives here.

Behaviour:

- Boots, powers up the module through its M5IOE1 expander, initialises
  the SX1262 with the JCP PHY profile from `jcp1-core`, then receives
  continuously and logs decoded JCP frames exactly like M1.
- Serial commands on the USB-UART console (UART0, via the Core2's
  CP2104 bridge; 115200 8N1 as usual for ESP-IDF):
  - `T` - transmit ONE gated JCP CHAT frame: Src = node 2,
    Dst = broadcast (0xFF), payload `JCP TEST 12345`.
  - `C` - transmit a burst of 10 such frames at 1 s intervals (for
    oscilloscope burst-timing measurement of the 0.4 s rule).
- Every transmission passes the `jcp1-core` TX gate, in this order:
  1. time-on-air check (`gate::check_toa`, limit 350 ms),
  2. LBT: instantaneous RSSI (SX1262 GetRssiInst, max of 3 samples)
     must be below `gate::LBT_THRESHOLD_DBM` (-80 dBm). A busy channel
     skips the frame - it is never forced,
  3. rolling-hour airtime budget (`gate::Budget::check_and_record`).
  Each attempt logs Seq, ToA, measured RSSI (dBm and raw byte) and the
  gate decision. Seq increments only on successful transmission.
- TX power is fixed by the JP-STAMP profile: **8 dBm**
  (`Profile::JpStamp`, Stamp LoRa-1262 certification 211-260117).
  Frequency/PHY come only from `jcp1-core` (CH4 = 922.8 MHz, BW125,
  SF7, CR 4/5, preamble 8, private sync word 0x12). Nothing is
  user-adjustable. The vendor sample defaults (868 MHz, SF12, 22 dBm,
  sync 0x34) are not used anywhere.

### TX is a cargo feature (`tx-enabled`), OFF by default

Repository safety rule 5 (AGENTS.md): TX stays disabled in default
builds and is enabled only as a deliberate, reviewed step per
milestone. The `T`/`C` command handling and the entire TX path
(`gated_tx`, the LBT measurement, the raw SetTx issue and the DIO1
completion wait) are compiled only with `--features tx-enabled`.

- Default build (`cargo build --release`): receive-only. `T`/`C`
  just log `TX disabled in this build`; RX, `S` and `R` work as
  usual. The boot banner and the `S` status both print the build's
  TX state (`TX build state: ENABLED / DISABLED ...`).
- The image used for the 2026-12-09 conducted-link hardware
  verification (11/11 frames Core2 -> ADV, scope-measured burst)
  was built WITH `--features tx-enabled`, deliberately, because
  transmitting was the point of that milestone. That is the image
  delivered as `jcp1-core2-flash-16MB.bin`.

## SPI reads: LDO2 + 1 MHz required (2026-12-11)

Every SX1262 read on this board was corrupt until two changes were
made together: AXP192 **LDO2 enabled at 3.3 V** (LCD logic + TF
card, which share MISO G38) and the radio SPI clock lowered from
8 MHz to **1 MHz**. Either change alone still gave garbage. With
both, GetStatus / GetIrqStatus / GetRssiInst return real data, and
ADV -> Core2 reception works (it was dead before). Older notes in
this README about IRQ "flags read as zero" describe that
corruption, not the chip. Details: `docs/HANDOFF.md` section 5.

## Screen and touch buttons (2026-12-11)

- **PMIC:** Core2 boards ship with an AXP192 or (v1.1) an AXP2101 at
  0x34, told apart by reg 0x03 (0x03 / 0x4A, as M5Unified does). The
  M-Bus 5 V, LCD-logic/TF rail, backlight and LCD reset are written
  per variant (AXP192: GPIO0+EXTEN, LDO2, DCDC3, GPIO4; AXP2101:
  BLDO2, ALDO4, BLDO1, ALDO2 -- M5Unified / M5GFX register values).
  Verified on hardware: AXP192 only. The AXP2101 path is transcribed,
  not run.
- **LCD:** ILI9342 on its own SPI device (CS G5, DC G15, 20 MHz,
  write-only) next to the radio (CS G27, 1 MHz). Status row plus a
  scrolling log of received frames (encrypted bodies never shown) and
  own sends. Core2 panels are ILI9342C or ILI9342E with different
  init lists; the firmware runs M5GFX's soft-SPI read-back probe, but
  on the test board every read-back is 0x7F (no answer on MOSI or
  MISO), so it falls back to C, as M5GFX does. That board's C panel
  works. An E panel would stay black until the probe works --
  unverified, no E hardware here.
- **Buttons:** FT6336U at 0x38 polled over I2C every 50 ms (the INT
  line pulses per event by default and was missed). A = HELLO
  "core2", B = CHAT "hi", C = CHAT "core2", one frame per press,
  through the same gated TX as 'T' (tx-enabled builds only).
- **Build:** `defmt-end.x` (linked from build.rs) keeps defmt's
  `.defmt.end` marker out of the loaded image. Without it the marker
  split the DROM into two segments, the bootloader mapped only the
  last ("Image contains multiple DROM segments"), the app descriptor
  read garbage, and this build hung at startup.

## Pin mapping and its basis (primary sources)

The module product page gives the M-Bus positions of every signal;
NSS/BUSY/IRQ are routed by DIP switches. The official Module13.2
schematic (SCH_Module13.2_LoRa1262_V1.0) shows which M-Bus pin each
switch position selects, and the official Core2 product page gives
the M-Bus pin -> GPIO table. Combined:

| Signal | M-Bus pin | Core2 GPIO | Switch |
|---|---|---|---|
| MOSI | 7 | G23 | fixed net |
| MISO | 9 | G38 | fixed net |
| SCK | 11 | G18 | fixed net |
| NSS | 21 | **G27** | SW1 position 3 |
| BUSY | 22 | **G19** | SW1 position 7 |
| IRQ (DIO1) | 2 | **G35** | SW3 position 1 |
| I2C SDA | 17 | G21 | fixed net (Core2 internal bus) |
| I2C SCL | 18 | G22 | fixed net |

**Required DIP settings on the module** (exactly one position ON per
group; OFF = slider away from the "ON" marking):

- SW1: position **3** ON (NSS), position **7** ON (BUSY), all others OFF
- SW3: position **1** ON (IRQ)
- SW2: any position; the firmware probes all four M5IOE1 addresses
  (0x74/0x73/0x72/0x71) and uses the one that answers.

Derivation cross-check: the official Arduino tutorial's CoreS3 values
(NSS=G1, BUSY=G2, IRQ=G10) correspond, through the CoreS3 M-Bus
table, to SW1-1 / SW1-8 / SW3-1 - consistent with the schematic's
switch wiring and with the factory photo in M5Stack's pin-switch
diagram. No official Core2-specific example is published, so the
Core2 row above is a derivation from the two official tables, not a
quote. The chosen GPIOs are all free on the Core2 (the alternatives
would land on strapping pins G0/G2, the Port-A pins G32/G33, or the
I2S pin G34).

Other module wiring that shapes this firmware:

- The SX1262 **reset is not an ESP32 GPIO**: the M5IOE1 expander
  drives it (IO2), along with the Stamp's RF-switch **BYPASS** line
  (IO3, wired to the Stamp's SW pin) and the module 3.3 V rail
  **PWR_EN** (IO5, an ME6211 LDO fed from BUS_5V; the SPI lines pass
  through isolator FETs gated by that rail, so SPI only works after
  PWR_EN). lora-phy is given a dummy reset GPIO (G13, an M-Bus pin
  the module does not connect) because the real reset pulse happens
  over I2C first.
- Module control sequence and M5IOE1 register semantics follow
  M5Stack's official sources used as documentation (project rule:
  Arduino/C++ assets are reference only, never dependencies):
  the Module13.2 Arduino tutorial's `initModuleControl()`
  (RST low, BYPASS high, PWR_EN low -> 25 ms -> PWR_EN high ->
  120 ms -> RST high -> 120 ms) and the M5IOE1 library's register
  map (MODE 0x03 / OUT 0x05 / PU 0x09 / PD 0x0B / DRV 0x13, one bit
  per pin, pin index = IO number - 1; OUTPUT = MODE bit set, PU/PD
  cleared, DRV cleared = push-pull).
- TCXO/regulator follow the same tutorial: RadioLib
  `begin(..., tcxoVoltage = 3.0, useRegulatorLDO = true)`, hence
  `TcxoCtrlVoltage::Ctrl3V0`, `use_dcdc = false`. RadioLib's
  `setCurrentLimit(140 mA)` step has no lora-phy equivalent and is
  not replicated (lora-phy applies its own SX1262 PA/OCP defaults,
  same as in the M1 firmware).
- The SPI bus (G18/G23/G38) is shared with the Core2's LCD (CS=G5)
  and TF card (CS=G4); this firmware never initialises either, and
  holds both chip selects high.

## Design compromises (deliberate, keep in mind when extending)

- **RX/command interleave**: reception is DIO1-driven (see the
  2026-12-11 note below). The main loop polls the DIO1 GPIO level in
  slices of at most 200 ms (20 ms sleep between polls) and drains
  the command channel between slices. The poll sleep must span at
  least one FreeRTOS tick (10 ms at CONFIG_FREERTOS_HZ=100):
  ESP-IDF's `usleep()` busy-waits for sub-tick requests instead of
  blocking, and the original 2 ms interval starved IDLE0 into
  task-watchdog firings every 5 s (hardware acceptance
  2026-12-11). DIO1 is
  latched by the IRQ flags until they are cleared, so a packet that
  arrives during a gap is picked up by the next poll. During a TX
  (and its ~15 ms of LBT sampling) reception is paused, as with any
  half-duplex radio.
- **stdin** is read by a dedicated thread using the raw ESP-IDF UART
  driver (`uart_driver_install` / `uart_read_bytes` on UART0) instead
  of the VFS, so command input does not depend on VFS console
  configuration. Log output shares the same UART through ESP-IDF's
  console path, as in Arduino `Serial` setups.
- **LBT RSSI** uses a raw GetRssiInst command over a mutex-shared SPI
  device, because lora-phy 3.0.1 exposes packet RSSI only, not the
  instantaneous register. The raw byte is logged alongside dBm so a
  wiring/protocol mistake is visible immediately (a quiet conducted
  link should read roughly -100 dBm or lower).
- **TX completion is detected on the DIO1 GPIO level** (round 5;
  rounds 2-4 polled GetIrqStatus over SPI instead):
  `lora.prepare_for_tx()` loads the chip, then the firmware issues
  SetTx itself, waits for BUSY to drop without any SPI traffic,
  and then polls the DIO1 pin (G35) every 10 ms (one FreeRTOS
  tick, sleeping between polls, 2 s bound) until it rises. During TX the chip is not
  receiving and the SetTx timeout is disabled, so DIO1 has exactly
  one possible source: TxDone. On every exit the wait clears all
  IRQ flags (`ClrIrqStatus(0xFFFF)`, a write-only command that
  demonstrably works) before handing the radio back, and logs the
  DIO1 level after the clear, so reception cannot trip over a
  stale latched IRQ the way it did in round 1.
  Why not lora-phy's `LoRa::tx()`: its completion loop
  (`wait_for_irq` -> `process_irq_event`) has no yield point, and
  esp-idf-hal's level-triggered `wait_for_high` returned instantly
  on every iteration while the IRQ-status reads never showed
  TxDone - the main task spun inside the SPI read path and the
  task watchdog fired forever, even though the frame had been
  transmitted fine (2026-12-09). Why not the GetIrqStatus data
  bytes: the e50b7c4 run proved DIO1 itself (G35 rose 0 -> 1 at
  68 ms, ToA ~61 ms, and fell again after ClrIrqStatus) and the
  polls' status byte tracked the chip state (0xe0 = TX mode
  while transmitting), yet the IRQ data bytes read [0x00 0x00]
  in every single poll. One single-transfer GetIrqStatus is
  still issued after DIO1 rises, labelled diagnostic-only; its
  raw buffer is logged but nothing gates on it.
- **Raw radio reads: only the async multi-operation framing is
  proven on this board.** Empirical record (2026-12-09, zin3's
  Core2 + M149), read path vs what it returned:
  - b451043 / 0c841a5 - async `[Write(opcode), Read(status),
    Read(data)]` (lora-phy's `read_with_status` shape):
    GetRssiInst returned real data (raw 0xc0 = -96 dBm, stable
    across runs; the gate passed and a frame was transmitted and
    received by the ADV). GetStatus returned 0x00 (both the
    TransferInPlace form and a Write+Read form). GetIrqStatus
    polls returned 0x0000 while DIO1 was physically high, but
    those polls raced BUSY (see above), so they never actually
    read the flags during/after the transmission.
  - a64017f (round 3) - blocking single full-duplex
    TransferInPlace in one chip-select assertion: REGRESSED -
    even GetRssiInst returned 0x00 in all 5 LBT samples, so 'T'
    failed at the gate ("LBT sample invalid"). The blocking path
    is abandoned; do not reintroduce it for reads without new
    hardware evidence.
  - Round 4 restores the b451043 async framing for all raw reads
    and adds a boot-time self-test: right after continuous RX
    starts, GetStatus / GetIrqStatus / GetRssiInst are read 3
    times each with all raw bytes logged, establishing in a known
    state which reads return real data before any TX is judged.
    The TX wait also logs the raw bytes of every GetIrqStatus
    poll during the first 200 ms. GetStatus remains a
    diagnostic-only field (nothing depends on it) unless the
    self-test shows it returning real mode bits.
  - e50b7c4 (round 4) on hardware: LBT worked through the async
    framing (raw 0xc0, gate PASS, frame transmitted and received
    by the ADV for the third time), and the BUSY-disciplined
    GetIrqStatus polls returned a state-consistent status byte
    (0xe0 while transmitting, flipping to 0x80 at 68 ms, exactly
    when DIO1 rose) - but the IRQ data bytes were [0x00 0x00] in
    every poll. ClrIrqStatus(0xFFFF) dropped DIO1 back to 0,
    proving the flag register really held TxDone.
  - Round 5 therefore detects TX completion on the DIO1 GPIO
    level and keeps the reads as diagnostics: the self-test now
    also logs single-transfer (one async TransferInPlace)
    variants of GetStatus and GetIrqStatus next to the multi-op
    ones, and one single-transfer GetIrqStatus is logged after
    each DIO1 rise.
  - **Documentation check (2026-12-09)** - zin3 asked whether
    this is solvable by reading the documentation; it was, in
    the sense that the documentation clears the radio protocol
    and points below it:
    - Semtech datasheet DS.SX1261-2 (Rev 2.2, Dec 2024; Rev
      1.2, Jun 2019, section 13.3.3, Table 13-30): GetIrqStatus
      is a 4-byte wire transaction - MOSI [0x12, NOP, NOP,
      NOP], MISO [RFU, Status, IrqStatus(15:8),
      IrqStatus(7:0)]. The generic frame rule puts RFU, NOT
      the status, on MISO during byte 0 (the opcode byte);
      the status byte appears from byte 1. SPI is mode 0;
      NSS must stay low for the whole transaction and must
      not rise inside it; BUSY must be low before any command;
      read commands are handled directly by the chip and
      BUSY stays low after them; in TX, BUSY drops once the
      PA has ramped up and the preamble starts (it does not
      cover the whole frame). IRQ bits: TxDone = bit 0,
      Timeout = bit 9, MSB first. The workaround chapter
      (ch. 15) covers BW500 modulation quality, inverted-IQ
      optimisation and the implicit-header RX timeout - NO
      erratum concerns IRQ status reads.
    - Semtech's official driver (Lora-net/sx126x_driver,
      src/sx126x.c): there is no `sx126x_read_command`
      function; the read primitive is the HAL call
      `sx126x_hal_read`. `sx126x_get_irq_status` passes the
      2-byte command [0x12, NOP] (SX126X_SIZE_GET_IRQ_STATUS
      = 2) plus a 2-byte data phase - the same 4 wire bytes
      in one NSS-framed transfer - and assembles
      `(data[0] << 8) | data[1]`, exactly like this
      firmware's `sx1262_get_irq_status`. GetStatus is cmd
      length 1 + data length 1 (status = wire byte 1);
      GetRssiInst is [0x15, NOP] + 1 data byte. Status byte
      fields per sx126x.h: chip mode = bits 6:4, command
      status = bits 3:1 (so the observed 0xe0 decodes to
      chip mode 6 = TX, consistent with the poll timing).
    - Verdict: BOTH framings tried here match the documented
      wire format byte for byte. The multi-op async framing
      satisfies every documented requirement in layout; its
      only mechanical difference from the Semtech HAL shape
      is that ESP-IDF runs the three operations as separate
      queued transactions stitched by
      SPI_TRANS_CS_KEEP_ACTIVE. The single full-frame
      TransferInPlace is the closest possible match to the
      documented/HAL shape. Since a datasheet-conformant
      framing still returns zeroed IRQ data bytes while the
      chip demonstrably holds the flags (DIO1 + ClrIrqStatus
      behaviour), the remaining suspect is the ESP-IDF async
      SPI layer on this ESP32 (esp-idf-hal 0.46 op-splitting
      / async TransferInPlace handling), NOT the radio
      protocol. That is why round 5 stops depending on the
      IRQ data read instead of trying a sixth framing.
- **Idle RX can latch DIO1 and spin `LoRa::rx` (round 6)**:
  172fe37 (round 5) passed the full TX verification on hardware
  ('T' + 'C' burst, 11/11 sent and 11/11 received by the ADV),
  but several minutes AFTER the burst, with no command pressed,
  the task watchdog started firing repeatedly. addr2line on the
  172fe37 ELF resolves the backtrace to
  `main -> select -> LoRa::rx (poll_unpin) -> read_with_status ->
  SharedSpi::transaction`: the spin is inside a single poll of
  lora-phy's `rx()`, in the same wait/process loop that hung
  `tx()` in round 1. An RX-side event while idle (a CRC-error /
  noise event is enough: in continuous RX, sx126x maps it to
  `Ok(None)` and relies on having cleared the flags it read)
  latched DIO1; on this board the flags read as zero, so nothing
  was cleared, DIO1 stayed high, `wait_for_irq` completed
  instantly forever, and the main loop's 200 ms select bound was
  never reached because the timer future is only polled when
  `rx()` returns Pending. (The ADV does not hit this: it awaits
  `rx()` bare, with no select at all, but its direct, unshared
  SPI device reads real flags, so the loop always makes
  progress.) Fix, in two layers, both using mechanisms already
  proven on this board:
  - lora-phy is vendored (`vendor/lora-phy`, wired in via
    `[patch.crates-io]` in this crate's Cargo.toml only) with a
    stuck-IRQ guard in `LoRa::rx`: consecutive no-progress rounds
    are paced with a 2 ms delay (the firmware's delay sleeps the
    thread, yielding the CPU to the idle task) and bounded at
    250 rounds (~0.5 s), after which `rx()` returns
    `RadioError::Irq`. See `vendor/lora-phy/PATCHES.md`.
  - The main loop's RX-error arm now clears the latched flags
    with the raw `ClrIrqStatus(0xFFFF)` write (proven to drop
    DIO1 here) before `prepare_for_rx` re-arms continuous RX,
    logging `RX recovery #n: ClrIrqStatus(0xFFFF) done, dio1
    level = ...` rate-limited (first 3, then at most one per
    60 s); the cumulative count is in the 'S' status as
    `recoveries=`. The TX path is untouched.
- **Packet reception is DIO1-driven, not `LoRa::rx` (2026-12-11)**:
  hardware acceptance of the ADV chat app proved Core2 reception
  was broken: the ADV sent 4 gated frames over the conducted link
  and Core2 logged `RX ok=0` with repeated `radio RX error (Irq)`
  + recovery. Same root cause as rounds 1/5/6 -- `rx()` waits on
  GetIrqStatus flags that read as zero on this board, so it never
  saw RxDone, the vendored stuck-IRQ guard errored out, and the
  recovery cleared the latched IRQ, dropping the packet unread.
  (Core2 -> ADV reception worked all along; this direction had
  simply never been verified.) Reception now mirrors the TX
  workaround: the DIO1 mask is narrowed after every
  `prepare_for_rx` to the end-of-packet events (RxDone / CRCError /
  RxTxTimeout -- lora-phy routes ALL flags to DIO1, and
  PreambleDetected/HeaderValid assert at the START of a packet),
  the main loop polls the DIO1 level, and the packet is fetched
  with raw GetRxBufferStatus / GetPacketStatus / ReadBuffer in the
  async multi-operation framing proven for the LBT RSSI read.
  CRC-error payloads go through the same JCP decode (a bit-flipped
  frame fails decode and counts as `decode_fail`); a DIO1 event
  with no new packet in the buffer (invalid length, or the buffer
  still holding the previous frame, spotted by a
  length/offset/exact-bytes fingerprint) counts as a radio error and
  runs the rate-limited clear + re-arm recovery. The vendored
  lora-phy guard stays in place as defence, but `rx()` is no
  longer called. The TX path is untouched.
  Follow-up the same day: with the watchdog fixed, ADV frames
  still produced zero Core2 log lines -- DIO1 never asserted at
  all (no RX, no error, no recovery), while Core2 -> ADV kept
  working. The arm path now also replicates the RX-entry steps
  lora-phy's `do_rx` performs before SetRx (the proven ADV
  sequence: SetStopRxTimerOnPreamble, SetLoRaSymbTimeout(0),
  RxGain register), the DIO1 mask constant was corrected to
  0x0242 (0x0262 wrongly included HeaderError), and two
  diagnostics were added: an `RX armed: dio1=.. rssi_inst=..`
  line after every arm, and a rate-limited `RX energy:` line
  when instantaneous RSSI exceeds -80 dBm during the DIO1 poll.
  Together they separate "energy arrives but no RxDone" from
  "no energy arrives" in a single acceptance run.
- **Airtime budget persists across reboots (round 7)**: until
  round 6 the rolling-hour budget lived only in RAM, so every
  reboot -- including the `R` recovery path, which restarts the
  chip via `esp_restart` -- restored the full allowance, and
  repeated resets could have exceeded the cumulative budget even
  though every individual transmission passed `check_and_record`
  (PR #3 review). The ledger now persists in NVS (default
  partition, namespace `jcp1`, key `budget`):
  - jcp1-core gained a snapshot/restore API for `Budget`
    (`snapshot(now_ms, out)` / `restore(bytes, now_ms)`, plus
    `Budget::exhausted(now_ms)` and `used_total_ms`). The
    snapshot is a faithful copy of the 60 minute-buckets
    (magic `JCPB`, version 1, 2,646 bytes); buckets already
    outside the rolling hour at snapshot time are pruned.
  - Time representation: `Budget` keys buckets by absolute
    minute index of the caller's per-boot monotonic clock
    (`boot.elapsed()` here). That clock restarts every boot and
    there is no trusted wall clock, so `restore` cannot know the
    saved usage's real age. It therefore RE-ANCHORS: all restored
    usage is collapsed into the restore-time minute, as if just
    transmitted, and counts in full for a whole hour after the
    restore. Over-restricting is acceptable; under-counting is
    not.
  - Save point: `gated_tx` writes the snapshot to NVS
    immediately after `check_and_record` commits the record in
    RAM and before the frame is transmitted, so even a mid-TX
    reboot keeps the frame counted. One NVS write per recorded
    TX (transmissions are manual and rare); a failed save is
    logged and loses only persistence, never the in-RAM
    enforcement.
  - Restore point: at budget creation in the radio-running
    section, before the command loop can queue any transmission.
    Fail-safe rules: no saved blob = fresh budget (genuine first
    boot); a blob that cannot be read or parsed (corrupt, wrong
    length/magic/version) = `Budget::exhausted` -- the full
    allowance (720 s total / 360 s per channel) counts as
    consumed for one hour, because unrecoverable usage must
    never be assumed to be zero. If NVS itself is unavailable
    the firmware logs that the budget will not persist and runs
    in-RAM only. The 'S' status shows the provenance ("airtime
    budget: restored from NVS ..." / "fresh ..." / fail-safe /
    NVS-unavailable) and the usage currently counted in the
    window.
- **BUSY waits are checked (round 7)**: `wait_busy_low` used to
  give up silently after 20 ms and every caller issued its SPI
  command anyway; the SX1262 ignores commands sent while BUSY is
  high, so a stuck BUSY made SetTx / ClrIrqStatus / RSSI reads
  fail invisibly (PR #3 review). The helper now returns whether
  BUSY fell, and all 12 call sites handle the timeout:
  - Pre-command waits (9: the shared read framing, all GetStatus
    framings, SetRx-continuous, GetIrqStatus single-transfer,
    ClrIrqStatus, SetStandby, SetTx) go through
    `require_busy_low`: on timeout the operation aborts with
    `RawError::BusyTimeout` (logged as "BUSY still high after
    20 ms; command aborted (not issued)") and the command is
    never sent. Callers propagate it like an SPI error -- e.g.
    an LBT read that times out skips the transmission, the safe
    direction.
  - Post-command waits (3: after SetRx / ClrIrqStatus /
    SetStandby writes) use `wait_busy_low_trailing`: the command
    was already accepted, so a timeout is logged as a warning,
    not an error; the next operation's pre-command gate checks
    BUSY again anyway.
  - The raw helpers' error type is now `RawError`
    (`Spi` / `BusyTimeout`) instead of the bare `SpiError`.
  - Unchanged: the 20 ms bound itself, and the TX completion
    wait's separate BUSY phase (`TX_BUSY_WAIT_CAP`, 500 ms,
    GPIO-polled with no SPI issued) -- the normal path, where
    BUSY falls promptly, behaves exactly as in the
    hardware-verified builds.
- **AXP192: M-Bus power only, no display/touch init**: the module
  hangs off the M-Bus BUS_5V rail, which the Core2's AXP192 does not
  drive until told to. The firmware forces M-Bus 5 V OUTPUT mode at
  boot (register sequence from the M5Core2 library's
  `AXP192::SetBusPowerMode(kMBusModeOutput)`; the library's `begin()`
  would pick INPUT mode when USB is attached, leaving the module
  unpowered - that was the first on-device failure). (Superseded
  2026-12-11: the LCD and touch are now initialised, and both PMIC
  variants are handled; see "Screen and touch buttons".) If the
  M5IOE1 still does not answer, the firmware logs a full I2C scan of
  the internal bus before halting, which separates a dead bus
  (nothing, not even 0x34/0x38) from an unpowered module
  (0x34 + 0x38 only).

## Hardware-verification notes for the first on-device run

- Set the DIP switches as above **before** stacking the module.
- Attach the antenna (or the conducted-link coax + attenuator)
  before powering: M5Stack warns the hardware may be damaged by
  transmitting into an open port.
- Startup waits 5 s after printing `starting in 5s - open your
  terminal now`, so a terminal opened right after plugging in USB
  catches the whole sequence from the top.
- Expected boot log order: `starting in 5s` banner -> info banner ->
  `AXP192 status reg 0x00 ...` -> three `AXP192 reg 0x..: old -> new`
  lines -> `AXP192: M-Bus 5V OUTPUT mode enabled` -> `M5IOE1 found
  at 0x..` -> `module control OK` -> `SX1262 init OK` ->
  `continuous receive started` -> `radio read self-test` header ->
  fifteen `self-test #N ...` lines (per round: GetStatus
  multi-op, GetStatus single-transfer, GetIrqStatus multi-op,
  GetIrqStatus single-transfer, GetRssiInst) -> `radio read
  self-test done`.
- Nothing halts permanently. If module init fails, the firmware
  prints the failure plus a full I2C scan and waits for commands:
  `R` retries the whole init sequence (re-seat the module first),
  `S` clears the screen and prints a status summary (AXP192 result,
  last scan, M5IOE1 state, SX1262 state, TX counters). `S` also
  works while running, next to `T`/`C`. After a radio-stage failure
  (SX1262 init), `R` reboots the chip and retries from the top. If SX1262 init fails with an XOSC/oscillator error, the
  TCXO assumption (3.0 V) is the first suspect, exactly as in M1.
- The Core2 must be powered over USB-C for this test (the module's
  3.3 V rail is derived from BUS_5V).

## Build (on muse-dev-1)

```sh
export PATH="$HOME/.cargo/bin:$PATH"
export RUSTUP_TOOLCHAIN=esp   # espup toolchain; do NOT use the mise rust here
export LD_LIBRARY_PATH="$HOME/local-libs"  # see firmware/adv README, "Build environment notes"
source ~/export-esp.sh
cd firmware/core2
~/bin/heavy-build.sh cargo build --release                          # default: TX disabled
~/bin/heavy-build.sh cargo build --release --features tx-enabled    # deliberate TX build
```

Artifacts in `target/xtensa-esp32-espidf/release/`:

- `jcp1-core2` - ELF (can be flashed directly: `espflash flash --monitor jcp1-core2`)
- `jcp1-core2-flash-16MB.bin` - merged image (bootloader + partition
  table + app) for writing at offset 0x0, produced by
  `espflash save-image --chip esp32 --merge --flash-size 16mb --flash-mode dio --flash-freq 40mhz jcp1-core2 jcp1-core2-flash-16MB.bin`

The Core2 has 16 MB flash (the ADV has 8 MB - do not mix the images).

## Crates

- esp-idf-svc 0.52 (ESP-IDF v5.2.3; exact versions pinned in Cargo.lock)
- lora-phy 3.x (SX1262 driver)
- jcp1-core (path dependency, protocol source of truth)
- futures (block_on executor for lora-phy's async API)
