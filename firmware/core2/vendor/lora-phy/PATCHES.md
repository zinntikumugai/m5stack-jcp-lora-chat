# Local patches to lora-phy 3.0.1 (vendored for firmware/core2 only)

This is an unmodified copy of lora-phy 3.0.1 from crates.io, except for
the single patch below. It is wired into firmware/core2 through a
`[patch.crates-io]` table in `firmware/core2/Cargo.toml`. firmware/core2
is its own workspace root (excluded from the repository root workspace),
so the patch applies ONLY to the Core2 build; firmware/adv keeps using
the pristine crates.io release.

## Patch: stuck-IRQ guard in `LoRa::rx` (src/lib.rs)

Upstream `LoRa::rx` waits like this:

```rust
loop {
    self.wait_for_irq().await?;
    match self.radio_kind.process_irq_event(...) {
        Ok(Some(PreambleReceived)) => continue,
        Ok(Some(Done)) => return Ok(...),
        Ok(None) => continue,
        Err(e) => return Err(e),
    }
}
```

`wait_for_irq` is level-triggered (esp-idf-hal `wait_for_high`): it
completes immediately whenever DIO1 reads high. `process_irq_event`
returns `Ok(None)` when the IRQ flags it read are all zero, and in that
case it also clears nothing. So if DIO1 is asserted by a flag that the
host can never observe through the SPI read, the loop iterates at full
speed without the future ever returning `Pending` — an outer
`select`/timeout in the caller never gets polled, the executor task
spins at 100% CPU, and on ESP-IDF the idle task starves until the task
watchdog fires.

That is not hypothetical on the Core2 + Module13.2 (M149) board: the
GetIrqStatus data bytes read back as zero through the firmware's
SharedSpi device in every framing tried (see firmware/core2/README.md,
design notes rounds 2-5), while the chip provably sets, holds and
clears the flags itself (DIO1 rises on TX completion and on RX events,
and falls after a raw ClrIrqStatus write). The original TX hang
(round 1) was the same loop in `LoRa::tx`; the idle-RX hang (round 6,
watchdog first captured ~5 minutes after a completed burst, backtrace
`main -> select -> LoRa::rx -> read_with_status -> SharedSpi`) is this
one: some RX-side event (CRC error / noise) latched DIO1 while idle,
and `rx` never returned.

The patch counts consecutive no-progress rounds (`Ok(None)` and
`Ok(Some(PreambleReceived))`), paces each with
`delay.delay_ms(IRQ_STUCK_DELAY_MS)` (2 ms; the firmware's delay
implementation sleeps the thread, which yields the CPU to the idle
task), and returns `Err(RadioError::Irq)` after
`IRQ_STUCK_MAX_ROUNDS` (250, roughly 0.5 s) so the caller can clear the
flags with a raw ClrIrqStatus write and re-arm reception.

On a board where the flag read works (e.g. the Cardputer ADV),
`process_irq_event` clears the flags it consumed, DIO1 falls,
`wait_for_irq` parks instead of iterating, and the guard never engages;
behaviour is unchanged.

`LoRa::tx` contains the same upstream loop and is deliberately NOT
patched here: this firmware never calls it (TX is a raw SetTx plus a
DIO1-level poll, see firmware/core2/src/main.rs). If a future firmware
in this repo calls `LoRa::tx` on this board, apply the same guard
there first.

## Status since 2026-12-11: `LoRa::rx` no longer called

Hardware acceptance of the ADV chat app proved that even with the
guard, `rx()` could never deliver a packet on this board: it waits
on GetIrqStatus flags that read as zero, so RxDone was never
observed, the guard returned `RadioError::Irq`, and the caller's
recovery cleared the latched IRQ and dropped the packet unread
(ADV sent 4 frames over the conducted link; Core2 `RX ok` stayed
0). Core2 reception is now DIO1-driven with raw buffer reads (see
firmware/core2/src/main.rs, `sx1262_read_rx_packet` /
`arm_continuous_rx`, and the 2026-12-11 note in
firmware/core2/README.md), mirroring the TX completion workaround.
The guard patch is kept: the vendored copy remains linked for the
rest of lora-phy, and if `rx()` is ever reintroduced on this board
the guard is what stands between it and the round-6 watchdog spin.
