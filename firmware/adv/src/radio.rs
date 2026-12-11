//! Radio layer: SX1262 setup, continuous RX, and the single
//! `gated_tx` funnel every transmission goes through (design doc
//! sections 4 and 7).
//!
//! Radio parameters come ONLY from `jcp1_core::phy` (channel
//! frequencies, BW/SF/CR, preamble, sync word) and the TX power
//! ONLY from `jcp1_core::phy::Profile::JpCap` (6 dBm). Nothing in
//! this file hard-codes a frequency or a power.
//!
//! The SPI device is shared (the Core2 firmware's SharedSpi
//! pattern): lora-phy owns the SX1262 for RX/TX, but lora-phy
//! 3.0.1 exposes no instantaneous-RSSI API, so the LBT measurement
//! issues raw GetRssiInst commands through a second handle
//! between lora-phy operations. Raw reads use the async
//! multi-operation framing that was proven on the Core2 hardware;
//! the BUSY line (G6) is observed through the GPIO register
//! because the pin itself belongs to lora-phy's interface
//! variant. Unlike Core2, TX completion is awaited through
//! lora-phy's `tx()` -- the Core2 GetIrqStatus zero-read problem
//! does not exist on this board (the ADV monitor receives through
//! lora-phy normally), so none of its workarounds are ported.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use embedded_hal::spi::ErrorType as SpiErrorType;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice as AsyncSpiDevice};

use esp_idf_svc::hal::gpio::{Input, Output, PinDriver};
use esp_idf_svc::hal::spi::{SpiDeviceDriver, SpiDriver, SpiError};

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::mod_params::{Bandwidth, CodingRate, ModulationParams, PacketParams, SpreadingFactor};
use lora_phy::sx126x::{Sx1262, Sx126x};
use lora_phy::mod_params::RadioError;
use lora_phy::{LoRa, RxMode};

use esp_idf_svc::nvs::{EspNvs, NvsDefault};

use jcp1_core::frame::{Frame, MAX_FRAME_LEN};
use jcp1_core::gate::Budget;
#[cfg(feature = "tx-enabled")]
use jcp1_core::gate;
use jcp1_core::phy::{self as jcp_phy};
use jcp1_core::crypto;
#[cfg(feature = "tx-enabled")]
use jcp1_core::frame::{FLAG_ENCRYPTED, HEADER_LEN};
#[cfg(feature = "tx-enabled")]
use jcp1_core::gate::{GateError, LbtStep};
#[cfg(feature = "tx-enabled")]
use jcp1_core::phy::Profile;

/// Async delay backed by std::thread::sleep (the whole radio
/// future runs on one FreeRTOS task under block_on).
pub struct StdDelay;

impl DelayNs for StdDelay {
    async fn delay_ns(&mut self, ns: u32) {
        std::thread::sleep(Duration::from_nanos(u64::from(ns)));
    }
    async fn delay_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(u64::from(ms)));
    }
}

// ---- Shared SPI device (ported from the Core2 firmware) ----

#[derive(Clone)]
pub struct SharedSpi {
    inner: Arc<Mutex<SpiDeviceDriver<'static, SpiDriver<'static>>>>,
}

impl SharedSpi {
    pub fn new(dev: SpiDeviceDriver<'static, SpiDriver<'static>>) -> Self {
        Self {
            inner: Arc::new(Mutex::new(dev)),
        }
    }
}

impl SpiErrorType for SharedSpi {
    type Error = SpiError;
}

impl AsyncSpiDevice<u8> for SharedSpi {
    async fn transaction(
        &mut self,
        operations: &mut [Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        let mut dev = self.inner.lock().unwrap();
        AsyncSpiDevice::transaction(&mut *dev, operations).await
    }
}

// ---- Raw SX1262 helpers for the LBT measurement ----

/// BUSY line of the Cap's SX1262 (G6), read through the GPIO
/// register: the pin driver itself is owned by lora-phy's
/// interface variant, and this is a read-only observation.
#[cfg(feature = "tx-enabled")]
const BUSY_GPIO_NUM: i32 = 6;

#[cfg(feature = "tx-enabled")]
fn sx1262_busy() -> bool {
    (unsafe { esp_idf_svc::sys::gpio_get_level(BUSY_GPIO_NUM) }) != 0
}

#[cfg(feature = "tx-enabled")]
#[derive(Debug)]
enum RawError {
    Spi(SpiError),
    /// BUSY did not fall within the wait bound; the command was
    /// NOT issued (the SX1262 ignores commands while BUSY is high,
    /// so proceeding would make the failure invisible).
    BusyTimeout,
    /// An LBT sample's status byte did not decode as RX mode, so
    /// its RSSI is not a channel measurement (fail closed).
    NotRx(u8),
    /// An LBT sample set had no valid (nonzero) samples.
    NoValidSamples,
}

#[cfg(feature = "tx-enabled")]
impl From<SpiError> for RawError {
    fn from(e: SpiError) -> Self {
        RawError::Spi(e)
    }
}

/// Bound for the pre/post-command BUSY waits (200 x 100 us).
#[cfg(feature = "tx-enabled")]
const BUSY_WAIT_MAX_MS: u64 = 20;

#[cfg(feature = "tx-enabled")]
async fn wait_busy_low() -> bool {
    for _ in 0..200 {
        if !sx1262_busy() {
            return true;
        }
        std::thread::sleep(Duration::from_micros(100));
    }
    !sx1262_busy()
}

#[cfg(feature = "tx-enabled")]
async fn require_busy_low(what: &str) -> Result<(), RawError> {
    if wait_busy_low().await {
        Ok(())
    } else {
        log::error!("{what}: BUSY still high after {BUSY_WAIT_MAX_MS} ms; command not issued");
        Err(RawError::BusyTimeout)
    }
}

#[cfg(feature = "tx-enabled")]
async fn wait_busy_low_trailing(what: &str) {
    if !wait_busy_low().await {
        log::warn!("{what}: BUSY still high after {BUSY_WAIT_MAX_MS} ms (trailing wait)");
    }
}

/// SetRx (opcode 0x82) with the continuous timeout
/// (0xFFFFFF): listen until the mode is changed.
#[cfg(feature = "tx-enabled")]
async fn sx1262_set_rx_continuous(spi: &mut SharedSpi) -> Result<(), RawError> {
    require_busy_low("sx1262_set_rx_continuous").await?;
    let cmd = [0x82, 0xFF, 0xFF, 0xFF];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_set_rx_continuous").await;
    Ok(())
}

/// Read command framing proven on the Core2 hardware:
/// [Write(opcode), Read(status), Read(data)] in one transaction.
#[cfg(feature = "tx-enabled")]
async fn sx1262_read_command(
    spi: &mut SharedSpi,
    opcode: u8,
    data: &mut [u8],
) -> Result<u8, RawError> {
    require_busy_low("sx1262_read_command").await?;
    let mut status = [0u8; 1];
    let write = [opcode];
    let mut ops = [
        Operation::Write(&write),
        Operation::Read(&mut status),
        Operation::Read(data),
    ];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_read_command").await;
    Ok(status[0])
}

/// GetRssiInst (opcode 0x15): returns (rssi_dbm, raw_byte, status).
/// RSSI = -raw/2. A raw byte of 0x00 is NOT a 0 dBm measurement:
/// it is what the chip returns when it is not actually receiving,
/// and callers must treat it as an invalid sample.
#[cfg(feature = "tx-enabled")]
async fn get_rssi_inst(spi: &mut SharedSpi) -> Result<(i16, u8, u8), RawError> {
    let mut data = [0u8; 1];
    let status = sx1262_read_command(spi, 0x15, &mut data).await?;
    let raw = data[0];
    Ok((-(raw as i16) / 2, raw, status))
}

/// One LBT sample set: 5 samples, 5 ms apart; raw 0x00 samples
/// are discarded before the values reach the gate decision.
#[cfg(feature = "tx-enabled")]
async fn lbt_sample_set(spi: &mut SharedSpi) -> Result<Vec<i16>, RawError> {
    let mut valid = Vec::with_capacity(5);
    for i in 0..5 {
        if i > 0 {
            StdDelay.delay_ms(5).await;
        }
        let (dbm, raw, status) = get_rssi_inst(spi).await?;
        // Chip mode bits 6:4 must read RX (5).
        if (status >> 4) & 0x07 != 5 {
            return Err(RawError::NotRx(status));
        }
        if raw != 0x00 {
            valid.push(dbm);
        }
    }
    Ok(valid)
}

// ---- The radio ----

pub type AdvLoRa = LoRa<
    Sx126x<
        SharedSpi,
        GenericSx126xInterfaceVariant<PinDriver<'static, Output>, PinDriver<'static, Input>>,
        Sx1262,
    >,
    StdDelay,
>;

/// Why a transmission did not happen (or failed). Every variant
/// is a safe outcome: nothing was transmitted, or the failure was
/// contained. (In a build without the `tx-enabled` feature only
/// `Disabled` is ever constructed -- the cfg_attr allow covers
/// that configuration.)
#[cfg_attr(not(feature = "tx-enabled"), allow(dead_code))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TxOutcome {
    Sent { toa_ms: u32 },
    /// Frame exceeds the 0.4 s certification basis (gate ToA).
    TooLong { toa_ms: u32 },
    BudgetExceeded,
    /// The channel stayed busy through all LBT attempts.
    ChannelBusy,
    /// The LBT measurement itself failed (no valid samples, BUSY
    /// timeout, SPI error). Never treated as a clear channel.
    MeasurementFailed,
    /// lora-phy reported an error on the TX path.
    RadioError,
    /// A persistence write the TX depends on (the Seq
    /// high-water mark or the budget snapshot) failed: the
    /// transmission was blocked, fail-closed.
    PersistenceFailed,
    /// The persisted group-key state is inconsistent (cfg says
    /// a key is set, the key blob is unavailable): TX blocked
    /// until the key is re-set or cleared. Never falls back to
    /// silent plaintext.
    KeyFault,
    /// A new group key is still being derived: TX blocked so
    /// nothing goes out in plaintext or under the old key.
    KeyPending,
    /// This build has no transmission path (built without the
    /// `tx-enabled` feature; AGENTS.md rule 5). Constructed only
    /// in that configuration.
    #[allow(dead_code)]
    Disabled,
}

/// The radio handle. `raw_spi` / `last_tx_end_ms` /
/// `save_budget` serve the TX funnel, which exists only with
/// the `tx-enabled` feature.
#[cfg_attr(not(feature = "tx-enabled"), allow(dead_code))]
pub struct Radio {
    /// The caller's boot clock: `now_ms` arguments are
    /// milliseconds since this instant, and the TX-end timestamp
    /// is re-read from it after the radio operation completes.
    boot: std::time::Instant,
    lora: AdvLoRa,
    raw_spi: SharedSpi,
    mdltn_params: ModulationParams,
    rx_pkt_params: PacketParams,
    tx_pkt_params: PacketParams,
    channel: u8,
    budget: Budget,
    /// Monotonic ms timestamp of the end of the last TX (for the
    /// 10 ms minimum post-TX interval).
    last_tx_end_ms: u64,
    /// NVS handle for the budget ledger (attached by the caller
    /// after construction; the funnel saves the ledger right
    /// after recording, before the LBT/TX attempt).
    budget_nvs: Option<EspNvs<NvsDefault>>,
}

/// NVS key for the budget ledger in the "jcp1" namespace (the
/// same layout the Core2 firmware uses).
pub const BUDGET_NVS_KEY: &str = "budget";

impl Radio {
    /// Build the radio around an already-initialised LoRa (the
    /// caller runs LoRa::new so init failures can halt before the
    /// Radio exists), create the packet parameters for `channel`
    /// and enter continuous RX.
    pub async fn new(
        mut lora: AdvLoRa,
        raw_spi: SharedSpi,
        channel: u8,
        budget: Budget,
        boot: std::time::Instant,
    ) -> Result<Self, RadioError> {
        let mdltn_params = Self::modulation_params(&mut lora, channel)?;
        let rx_pkt_params = Self::rx_packet_params(&mut lora, &mdltn_params)?;
        let tx_pkt_params = Self::tx_packet_params(&mut lora, &mdltn_params)?;
        lora.prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
            .await?;
        Ok(Self {
            boot,
            lora,
            raw_spi,
            mdltn_params,
            rx_pkt_params,
            tx_pkt_params,
            channel,
            budget,
            last_tx_end_ms: 0,
            budget_nvs: None,
        })
    }

    fn modulation_params(lora: &mut AdvLoRa, channel: u8) -> Result<ModulationParams, RadioError> {
        let sf = match jcp_phy::SPREADING_FACTOR {
            7 => SpreadingFactor::_7,
            8 => SpreadingFactor::_8,
            other => panic!("jcp1-core SF{other} not supported by this firmware"),
        };
        let bw = match jcp_phy::BANDWIDTH_KHZ {
            125 => Bandwidth::_125KHz,
            other => panic!("jcp1-core BW{other} not supported by this firmware"),
        };
        let cr = match jcp_phy::CODING_RATE {
            1 => CodingRate::_4_5,
            2 => CodingRate::_4_6,
            3 => CodingRate::_4_7,
            4 => CodingRate::_4_8,
            other => panic!("jcp1-core CR index {other} not supported by this firmware"),
        };
        let freq_hz = jcp_phy::channel_freq_hz(channel)
            .expect("channel must be one of the certified channels");
        lora.create_modulation_params(sf, bw, cr, freq_hz)
    }

    fn rx_packet_params(
        lora: &mut AdvLoRa,
        mdltn_params: &ModulationParams,
    ) -> Result<PacketParams, RadioError> {
        lora.create_rx_packet_params(
            jcp_phy::PREAMBLE_SYMBOLS,
            false, // explicit header
            MAX_FRAME_LEN as u8,
            true, // hardware CRC on
            false,
            mdltn_params,
        )
    }

    fn tx_packet_params(
        lora: &mut AdvLoRa,
        mdltn_params: &ModulationParams,
    ) -> Result<PacketParams, RadioError> {
        lora.create_tx_packet_params(
            jcp_phy::PREAMBLE_SYMBOLS,
            false, // explicit header
            true,  // hardware CRC on
            false, // IQ not inverted
            mdltn_params,
        )
    }

    pub fn channel(&self) -> u8 {
        self.channel
    }

    /// Switch channel: rebuild the modulation/packet parameters
    /// from jcp1-core for the new frequency and re-enter RX.
    pub async fn set_channel(&mut self, channel: u8) -> Result<(), RadioError> {
        if jcp_phy::channel_freq_hz(channel).is_none() {
            return Err(RadioError::InvalidConfiguration);
        }
        // Build the new parameters in locals and commit them
        // only after the retune succeeds: on failure the stored
        // parameters, the reported channel and the radio's
        // actual configuration must not diverge.
        let mdltn_params = Self::modulation_params(&mut self.lora, channel)?;
        let rx_pkt_params = Self::rx_packet_params(&mut self.lora, &mdltn_params)?;
        let tx_pkt_params = Self::tx_packet_params(&mut self.lora, &mdltn_params)?;
        self.lora
            .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
            .await?;
        self.mdltn_params = mdltn_params;
        self.rx_pkt_params = rx_pkt_params;
        self.tx_pkt_params = tx_pkt_params;
        self.channel = channel;
        Ok(())
    }

    pub fn budget(&self) -> &Budget {
        &self.budget
    }

    /// Attach the NVS handle the funnel uses to persist the
    /// budget ledger (namespace already opened by the caller).
    pub fn attach_budget_nvs(&mut self, nvs: EspNvs<NvsDefault>) {
        self.budget_nvs = Some(nvs);
    }

    /// Persist the current budget ledger. Called by the funnel
    /// right after each recording; also callable by the owner
    /// when it restores or resets state.
    #[cfg(feature = "tx-enabled")]
    pub fn save_budget(&self, now_ms: u64) -> bool {
        let Some(nvs) = &self.budget_nvs else {
            // No ledger attached: persistence is impossible, so
            // fail closed for as long as the handle is missing.
            // The Budget::exhausted sentinel set at restore time
            // is not enough on its own -- its window rolls off
            // after an hour, which would silently unblock TX
            // with no durable airtime (or Seq) state.
            return false;
        };
        let mut buf = [0u8; gate::BUDGET_SNAPSHOT_LEN];
        match self.budget.snapshot(now_ms, &mut buf) {
            Some(n) => match nvs.set_blob(BUDGET_NVS_KEY, &buf[..n]) {
                Ok(()) => true,
                Err(e) => {
                    log::error!("budget NVS save failed: {e:?}");
                    false
                }
            },
            None => false,
        }
    }

    /// One RX poll round: race the packet wait against a 100 ms
    /// timeout so the caller can service keyboard/serial between
    /// rounds. Returns None on timeout. The radio stays in
    /// continuous RX throughout.
    pub async fn rx_poll(
        &mut self,
        buffer: &mut [u8; MAX_FRAME_LEN],
    ) -> Option<Result<(u8, lora_phy::mod_params::PacketStatus), RadioError>> {
        let rx_fut = self.lora.rx(&self.rx_pkt_params, buffer);
        let mut delay = StdDelay;
        let timeout_fut = delay.delay_ms(100);
        futures::pin_mut!(rx_fut);
        futures::pin_mut!(timeout_fut);
        match futures::future::select(rx_fut, timeout_fut).await {
            futures::future::Either::Left((result, _)) => Some(result),
            futures::future::Either::Right(_) => None,
        }
    }

    /// Re-arm continuous RX after an RX error (the monitor's
    /// behaviour, kept).
    pub async fn rearm_rx(&mut self) {
        if let Err(e) = self
            .lora
            .prepare_for_rx(RxMode::Continuous, &self.mdltn_params, &self.rx_pkt_params)
            .await
        {
            log::error!("prepare_for_rx retry failed: {e:?}");
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    /// THE transmission funnel (design doc section 7). Every frame
    /// this firmware ever transmits goes through here:
    /// ToA gate -> encode (+ encrypt) -> minimum interval ->
    /// budget check-and-record -> two-set LBT with backoff ->
    /// lora-phy TX -> re-arm RX.
    ///
    /// The budget is recorded BEFORE the LBT/TX attempt (the
    /// recorded design decision from the Core2 rounds): if the
    /// channel turns out busy, that airtime stays spent. The
    /// reverse order would let repeated busy attempts transmit
    /// later against an under-counted budget.
    ///
    /// `frame.payload` is the plaintext; when the ENCRYPTED flag
    /// is set the funnel encrypts it in place in the wire buffer
    /// under `key` (which the caller must supply in that case) and
    /// writes the auth tag. The caller's payload slice is never
    /// modified.
    #[cfg(not(feature = "tx-enabled"))]
    pub async fn gated_tx(
        &mut self,
        _now_ms: u64,
        _frame: &Frame<'_>,
        _key: Option<&[u8; crypto::KEY_LEN]>,
    ) -> TxOutcome {
        // AGENTS.md rule 5: TX is disabled by default. This build
        // contains no transmission path at all -- the real funnel
        // below is compiled only with --features tx-enabled.
        log::warn!("TX disabled in this build (rebuild with --features tx-enabled for bench TX)");
        TxOutcome::Disabled
    }

    #[cfg(feature = "tx-enabled")]
    pub async fn gated_tx(
        &mut self,
        now_ms: u64,
        frame: &Frame<'_>,
        key: Option<&[u8; crypto::KEY_LEN]>,
    ) -> TxOutcome {
        // (1) Time-on-air gate (the certification basis).
        let wire_len = frame.wire_len();
        let toa_ms = match gate::check_toa(wire_len) {
            Ok(t) => t,
            Err(_) => {
                let toa = jcp_phy::time_on_air_ms(
                    jcp_phy::SPREADING_FACTOR,
                    jcp_phy::BANDWIDTH_KHZ,
                    jcp_phy::CODING_RATE,
                    wire_len,
                );
                log::warn!("TX refused: ToA {toa} ms >= {} ms limit", gate::TOA_LIMIT_MS);
                return TxOutcome::TooLong { toa_ms: toa };
            }
        };
        // (2) Encode (+ encrypt).
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = match frame.encode(&mut buf) {
            Ok(n) => n,
            Err(e) => {
                log::error!("TX refused: frame encode failed: {e:?}");
                return TxOutcome::RadioError;
            }
        };
        debug_assert_eq!(n, wire_len);
        if frame.flags & FLAG_ENCRYPTED != 0 {
            let Some(key) = key else {
                log::error!("TX refused: encrypted frame without a group key");
                return TxOutcome::RadioError;
            };
            let paylen = frame.payload.len();
            // AAD = the encoded header (SPEC 8.1).
            let (header, rest) = buf.split_at_mut(HEADER_LEN);
            match crypto::encrypt(key, frame.src, frame.seq, header, &mut rest[..paylen]) {
                Ok(tag) => {
                    buf[HEADER_LEN + paylen..HEADER_LEN + paylen + jcp1_core::frame::AUTH_TAG_LEN]
                        .copy_from_slice(&tag);
                }
                Err(_) => {
                    log::error!("TX refused: encryption failed");
                    return TxOutcome::RadioError;
                }
            }
        }
        // (3) Minimum post-TX interval (10 ms).
        let earliest = self.last_tx_end_ms.saturating_add(10);
        if now_ms < earliest {
            StdDelay.delay_ms((earliest - now_ms) as u32).await;
        }
        // (4) Budget: check and record BEFORE attempting (see the
        // doc comment above). Re-read the clock: the entry
        // timestamp predates the encryption and the interval wait.
        // The LBT that follows can still delay the actual TX by up
        // to ~1 s; core's budget window keeps every recording for
        // over 61 minutes, which covers that.
        let now_ms = self.boot.elapsed().as_millis() as u64;
        if let Err(e) = self.budget.check_and_record(now_ms, self.channel, toa_ms) {
            log::warn!("TX refused by airtime budget: {e:?}");
            return match e {
                GateError::BudgetTotalExceeded | GateError::BudgetChannelExceeded => {
                    TxOutcome::BudgetExceeded
                }
                GateError::ToaExceeded => TxOutcome::TooLong { toa_ms },
            };
        }
        // Persist the ledger NOW, before the transmission
        // attempt: a reset during TX must not lose the recording
        // (design section 11, the Core2 round-7 behaviour).
        // Fail closed on a ledger write failure: the recorded
        // airtime must be durable before anything is emitted,
        // or a reboot would restore the older snapshot and the
        // rolling-hour limits could be exceeded.
        if !self.save_budget(now_ms) {
            return TxOutcome::PersistenceFailed;
        }
        // (5) LBT: two-set decision, backoff, up to 5 attempts.
        let mut attempt = 0u8;
        loop {
            attempt += 1;
            match self.lbt_once().await {
                Ok(true) => break,
                Ok(false) => {
                    if attempt >= 5 {
                        log::info!("TX skipped: channel busy after 5 LBT attempts");
                        return TxOutcome::ChannelBusy;
                    }
                    let backoff = 20 + (unsafe { esp_idf_svc::sys::esp_random() } % 61);
                    StdDelay.delay_ms(backoff).await;
                }
                Err(e) => {
                    match e {
                        RawError::Spi(se) => {
                            log::warn!("LBT measurement failed (SPI): {se:?}")
                        }
                        RawError::BusyTimeout => {
                            log::warn!("LBT measurement failed: BUSY timeout")
                        }
                        RawError::NoValidSamples => {
                            log::warn!("LBT measurement failed: no valid RSSI samples")
                        }
                        RawError::NotRx(st) => {
                            log::warn!("LBT measurement failed: chip status 0x{st:02x} is not RX mode")
                        }
                    }
                    return TxOutcome::MeasurementFailed;
                }
            }
        }
        // (6) Transmit through lora-phy.
        let power = Profile::JpCap.tx_power_dbm();
        let tx_result = self
            .lora
            .prepare_for_tx(&self.mdltn_params, &mut self.tx_pkt_params, i32::from(power), &buf[..n])
            .await;
        let tx_result = match tx_result {
            Ok(()) => self.lora.tx().await,
            Err(e) => Err(e),
        };
        // Whatever happened, return to continuous RX.
        let sent = tx_result.is_ok();
        if let Err(e) = &tx_result {
            log::error!("TX failed: {e:?}");
        }
        // The minimum post-TX interval for the NEXT send is
        // measured from the actual completion of this one: read
        // the clock again now (the entry timestamp predates the
        // interval wait, the LBT sampling and the radio
        // operation itself, so entry + ToA would understate the
        // end whenever those took time).
        self.last_tx_end_ms = self.boot.elapsed().as_millis() as u64;
        self.rearm_rx().await;
        if sent {
            TxOutcome::Sent { toa_ms }
        } else {
            TxOutcome::RadioError
        }
    }

    /// One LBT measurement round (the two-set procedure of design
    /// section 7, decided by jcp1-core): Ok(true) = clear,
    /// Ok(false) = busy, Err = measurement failure.
    #[cfg(feature = "tx-enabled")]
    async fn lbt_once(&mut self) -> Result<bool, RawError> {
        // GetRssiInst is only meaningful while the chip is in
        // RX (established during the Core2 bring-up): re-enter
        // continuous RX before sampling, in case a completed RX
        // operation or any standby excursion left it elsewhere.
        sx1262_set_rx_continuous(&mut self.raw_spi).await?;
        let set1 = lbt_sample_set(&mut self.raw_spi).await?;
        let step = gate::lbt_decide_first(&set1);
        log::info!("LBT set1 {set1:?} dBm -> {step:?}");
        match step {
            LbtStep::Clear => Ok(true),
            LbtStep::Busy => Ok(false),
            LbtStep::MeasurementFailed => {
                log::warn!("LBT: first set had no valid samples");
                Err(RawError::NoValidSamples)
            }
            LbtStep::Resample => {
                // Busy but self-contradictory: let the channel
                // settle, then take the deciding second set.
                StdDelay.delay_ms(30).await;
                let set2 = lbt_sample_set(&mut self.raw_spi).await?;
                let step2 = gate::lbt_decide_second(&set2);
                log::info!("LBT set2 {set2:?} dBm -> {step2:?}");
                match step2 {
                    LbtStep::Clear => Ok(true),
                    LbtStep::Busy => Ok(false),
                    _ => {
                        log::warn!("LBT: second set had no valid samples");
                        Err(RawError::NoValidSamples)
                    }
                }
            }
        }
    }
}
