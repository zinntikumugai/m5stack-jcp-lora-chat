//! Radio layer for the Zero: SX1262 setup through lora-phy and
//! continuous RX, with the same PHY construction as the ADV
//! (firmware/adv/src/radio.rs). Radio parameters come ONLY from
//! `jcp1_core::phy`; nothing here hard-codes a frequency or power.
//!
//! RX does not use lora-phy's rx(): that call re-issues SetRx on
//! every invocation, so cancelling and re-entering it for a polling
//! loop could restart a frame already on the air. lora-phy sets the
//! chip up (init, modulation/packet params, IRQ routing: every RX IRQ
//! on DIO1); RX itself is driven with raw commands (the approach the
//! Core2 firmware proved on its hardware): SetRx continuous once, then
//! on DIO1 read GetIrqStatus, and on RxDone read the buffer, the
//! packet status and clear the IRQs. The chip never leaves RX.
//!
//! `gated_tx` is THE transmission funnel (ADV design section 7):
//! ToA gate -> encode (+ encrypt) -> 10 ms minimum interval ->
//! budget check-and-record + durable save -> two-set LBT with
//! backoff -> lora-phy TX at Profile::JpCap power -> re-arm RX.
//! Without the `tx-enabled` feature it contains no TX code at all.

use std::time::Duration;

use lora_phy::iv::GenericSx126xInterfaceVariant;
use embedded_hal_async::spi::{Operation, SpiDevice};
use lora_phy::mod_params::{Bandwidth, CodingRate, ModulationParams, PacketParams, RadioError, SpreadingFactor};
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use std::time::Instant;

use jcp1_core::crypto;
use jcp1_core::frame::{Frame, MAX_FRAME_LEN};
#[cfg(feature = "tx-enabled")]
use jcp1_core::gate;
use jcp1_core::gate::Budget;
use jcp1_core::phy as jcp_phy;

use crate::hw::{Line, Spi, StdDelay};
#[cfg(feature = "tx-enabled")]
use crate::store::KEY_BUDGET;
use crate::store::Store;

/// Why a transmission did not happen (or failed); every variant is
/// a safe outcome (ADV TxOutcome).
#[cfg_attr(not(feature = "tx-enabled"), allow(dead_code))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TxOutcome {
    Sent { toa_ms: u32 },
    TooLong { toa_ms: u32 },
    BudgetExceeded,
    ChannelBusy,
    MeasurementFailed,
    RadioError,
    PersistenceFailed,
    KeyFault,
    KeyPending,
    #[cfg_attr(feature = "tx-enabled", allow(dead_code))]
    Disabled,
}

pub type ZeroLoRa = LoRa<Sx126x<Spi, GenericSx126xInterfaceVariant<Line, Line>, Sx1262>, StdDelay>;

#[cfg_attr(not(feature = "tx-enabled"), allow(dead_code))]
pub struct Radio {
    lora: ZeroLoRa,
    mdltn_params: ModulationParams,
    rx_pkt_params: PacketParams,
    tx_pkt_params: PacketParams,
    channel: u8,
    budget: Budget,
    store: Store,
    boot: Instant,
    last_tx_end_ms: u64,
    /// Second handles on the SX1262 for the raw RX and LBT
    /// commands (lora-phy 3.0.1 has no instantaneous-RSSI API).
    raw_spi: Spi,
    dio1_probe: Line,
    busy_probe: Line,
    /// SetRx issued since the last (re)configuration.
    armed: bool,
    /// Consecutive DIO1-high polls with no IRQ flag readable.
    stuck: u32,
}

/// SX1262 IRQ bits (datasheet table 13-29).
const IRQ_RX_DONE: u16 = 1 << 1;
const IRQ_HEADER_ERR: u16 = 1 << 5;
const IRQ_CRC_ERR: u16 = 1 << 6;
const IRQ_ALL: u16 = 0x03FF;
/// DIO1 high with no flag readable this many polls in a row: re-arm.
const STUCK_MAX: u32 = 50;

/// One received frame: length (in the caller's buffer), RSSI, SNR.
pub struct RxFrame {
    pub len: u8,
    pub rssi: i16,
    pub snr: i16,
}


impl Radio {
    /// Initialise the SX1262 (same config as the ADV: 3.0 V TCXO,
    /// LDO, private sync word) and enter continuous RX on `channel`.
    #[allow(clippy::too_many_arguments)]
    pub async fn new(
        spi: Spi,
        reset: Line,
        dio1: Line,
        busy: Line,
        busy_probe: Line,
        dio1_probe: Line,
        channel: u8,
        budget: Budget,
        store: Store,
        boot: Instant,
    ) -> Result<Self, RadioError> {
        let raw_spi = spi.clone();
        let iv = GenericSx126xInterfaceVariant::new(reset, dio1, busy, None, None)?;
        let config = sx126x::Config {
            chip: Sx1262,
            tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl3V0),
            use_dcdc: false,
            rx_boost: false,
        };
        // is_public_network = false -> private sync word 0x12.
        let mut lora = LoRa::new(Sx126x::new(spi, iv, config), false, StdDelay).await?;
        let mdltn_params = Self::modulation_params(&mut lora, channel)?;
        let rx_pkt_params = Self::rx_packet_params(&mut lora, &mdltn_params)?;
        let tx_pkt_params = Self::tx_packet_params(&mut lora, &mdltn_params)?;
        lora.prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params).await?;
        Ok(Self {
            lora,
            mdltn_params,
            rx_pkt_params,
            tx_pkt_params,
            channel,
            budget,
            store,
            boot,
            last_tx_end_ms: 0,
            raw_spi,
            busy_probe,
            dio1_probe,
            armed: false,
            stuck: 0,
        })
    }

    fn modulation_params(lora: &mut ZeroLoRa, channel: u8) -> Result<ModulationParams, RadioError> {
        let sf = match jcp_phy::SPREADING_FACTOR {
            7 => SpreadingFactor::_7,
            8 => SpreadingFactor::_8,
            other => panic!("jcp1-core SF{other} not supported"),
        };
        let bw = match jcp_phy::BANDWIDTH_KHZ {
            125 => Bandwidth::_125KHz,
            other => panic!("jcp1-core BW{other} not supported"),
        };
        let cr = match jcp_phy::CODING_RATE {
            1 => CodingRate::_4_5,
            2 => CodingRate::_4_6,
            3 => CodingRate::_4_7,
            4 => CodingRate::_4_8,
            other => panic!("jcp1-core CR index {other} not supported"),
        };
        let freq_hz = jcp_phy::channel_freq_hz(channel).ok_or(RadioError::InvalidConfiguration)?;
        lora.create_modulation_params(sf, bw, cr, freq_hz)
    }

    fn rx_packet_params(lora: &mut ZeroLoRa, m: &ModulationParams) -> Result<PacketParams, RadioError> {
        lora.create_rx_packet_params(
            jcp_phy::PREAMBLE_SYMBOLS,
            false, // explicit header
            MAX_FRAME_LEN as u8,
            true, // hardware CRC on
            false,
            m,
        )
    }

    fn tx_packet_params(lora: &mut ZeroLoRa, m: &ModulationParams) -> Result<PacketParams, RadioError> {
        lora.create_tx_packet_params(
            jcp_phy::PREAMBLE_SYMBOLS,
            false, // explicit header
            true,  // hardware CRC on
            false, // IQ not inverted
            m,
        )
    }

    pub fn budget(&self) -> &Budget {
        &self.budget
    }

    #[cfg(feature = "tx-enabled")]
    fn now_ms(&self) -> u64 {
        self.boot.elapsed().as_millis() as u64
    }

    pub fn channel(&self) -> u8 {
        self.channel
    }

    /// Retune; the stored parameters change only on success.
    pub async fn set_channel(&mut self, channel: u8) -> Result<(), RadioError> {
        let m = Self::modulation_params(&mut self.lora, channel)?;
        let p = Self::rx_packet_params(&mut self.lora, &m)?;
        let t = Self::tx_packet_params(&mut self.lora, &m)?;
        self.lora.prepare_for_rx(RxMode::Continuous, &m, &p).await?;
        (self.mdltn_params, self.rx_pkt_params, self.tx_pkt_params, self.channel) = (m, p, t, channel);
        self.armed = false;
        Ok(())
    }

    /// Wait up to 100 ms for a frame. Arms RX on first use; then
    /// only watches DIO1 and reads the chip when it rises.
    pub async fn rx_poll(&mut self, buf: &mut [u8; MAX_FRAME_LEN]) -> Option<Result<RxFrame, String>> {
        if !self.armed {
            if let Err(e) = self.start_rx().await {
                return Some(Err(e));
            }
            self.armed = true;
        }
        let until = Instant::now() + Duration::from_millis(100);
        loop {
            match self.dio1_probe.is_high() {
                Ok(true) => break,
                Ok(false) => {}
                // A failed GPIO read must reach the caller's recovery
                // path, not look like a quiet channel forever.
                Err(_) => return Some(Err("DIO1 read failed".into())),
            }
            if Instant::now() >= until {
                return None;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        match self.service_irq(buf).await {
            Ok(frame) => frame.map(Ok),
            Err(e) => Some(Err(e)),
        }
    }

    /// The setup lora-phy's do_rx() performs, then SetRx continuous.
    async fn start_rx(&mut self) -> Result<(), String> {
        self.cmd(&[0x9F, 0x01]).await?; // SetStopRxTimerOnPreamble(true)
        self.cmd(&[0xA0, 0x00]).await?; // SetLoRaSymbNumTimeout(0)
        self.cmd(&[0x0D, 0x08, 0xAC, 0x94]).await?; // RxGain = 0x94 (power saving, rx_boost off)
        self.cmd(&[0x02, 0xFF, 0xFF]).await?; // ClearIrqStatus(all)
        self.cmd(&[0x82, 0xFF, 0xFF, 0xFF]).await // SetRx(continuous)
    }

    /// Handle what raised DIO1. Ok(Some) = a frame; Ok(None) = an
    /// intermediate IRQ (preamble, header) or a bad frame, cleared.
    async fn service_irq(&mut self, buf: &mut [u8; MAX_FRAME_LEN]) -> Result<Option<RxFrame>, String> {
        let mut irq = [0u8; 2];
        self.read(0x12, &[], &mut irq).await?; // GetIrqStatus
        let irq = u16::from_be_bytes(irq);
        if irq == 0 {
            self.stuck += 1;
            if self.stuck >= STUCK_MAX {
                self.stuck = 0;
                self.cmd(&[0x02, 0xFF, 0xFF]).await?;
                self.armed = false;
                return Err("DIO1 high with no IRQ flag readable; RX re-armed".into());
            }
            std::thread::sleep(Duration::from_millis(2));
            return Ok(None);
        }
        self.stuck = 0;
        // Clear exactly what was read: a flag raised meanwhile stays.
        let clear = irq & IRQ_ALL;
        self.cmd(&[0x02, (clear >> 8) as u8, clear as u8]).await?;
        if irq & IRQ_RX_DONE == 0 {
            return Ok(None); // preamble / sync / header-valid: frame still arriving
        }
        if irq & (IRQ_CRC_ERR | IRQ_HEADER_ERR) != 0 {
            log::warn!("RX: frame with CRC/header error dropped (irq 0x{irq:04x})");
            return Ok(None);
        }
        let mut st = [0u8; 2];
        self.read(0x13, &[], &mut st).await?; // GetRxBufferStatus: len, start
        let (len, start) = (st[0], st[1]);
        if len == 0 || usize::from(len) > MAX_FRAME_LEN {
            return Err(format!("RX length {len} outside 1..={MAX_FRAME_LEN}"));
        }
        self.read(0x1E, &[start], &mut buf[..usize::from(len)]).await?; // ReadBuffer
        let mut ps = [0u8; 3];
        self.read(0x14, &[], &mut ps).await?; // GetPacketStatus: rssi, snr, signal rssi
        // Same conversion as lora-phy get_rx_packet_status (and the
        // Core2), so all nodes report identical values.
        Ok(Some(RxFrame {
            len,
            rssi: (-i32::from(ps[0]) >> 1) as i16,
            snr: ((i16::from(ps[1] as i8) + 2) >> 2),
        }))
    }

    async fn wait_busy_low(&self) -> Result<(), String> {
        for _ in 0..200 {
            if !self.busy_probe.is_high().map_err(|_| "BUSY read failed")? {
                return Ok(());
            }
            std::thread::sleep(Duration::from_micros(100));
        }
        Err("BUSY still high after 20 ms; command not issued".into())
    }

    /// Write-only command.
    async fn cmd(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.wait_busy_low().await?;
        self.raw_spi.transaction(&mut [Operation::Write(bytes)]).await.map_err(|e| format!("SPI {e:?}"))?;
        let _ = self.wait_busy_low().await; // trailing wait, best effort
        Ok(())
    }

    /// Read command: [opcode, args..] then status byte, then data
    /// (the framing proven on the Core2 and the ADV).
    async fn read(&mut self, opcode: u8, args: &[u8], data: &mut [u8]) -> Result<u8, String> {
        self.wait_busy_low().await?;
        let mut head = vec![opcode];
        head.extend_from_slice(args);
        let mut status = [0u8; 1];
        self.raw_spi
            .transaction(&mut [Operation::Write(&head), Operation::Read(&mut status), Operation::Read(data)])
            .await
            .map_err(|e| format!("SPI {e:?}"))?;
        let _ = self.wait_busy_low().await;
        Ok(status[0])
    }

    pub async fn rearm_rx(&mut self) {
        self.armed = false;
        if let Err(e) = self
            .lora
            .prepare_for_rx(RxMode::Continuous, &self.mdltn_params, &self.rx_pkt_params)
            .await
        {
            log::error!("prepare_for_rx retry failed: {e:?}");
            std::thread::sleep(Duration::from_millis(100));
        }
    }
}

// ---- the TX funnel ----

impl Radio {
    #[cfg(not(feature = "tx-enabled"))]
    pub async fn gated_tx(&mut self, _frame: &Frame<'_>, _key: Option<&[u8; crypto::KEY_LEN]>) -> TxOutcome {
        // AGENTS.md rule 5: no transmission path in this build.
        TxOutcome::Disabled
    }

    #[cfg(feature = "tx-enabled")]
    pub async fn gated_tx(&mut self, frame: &Frame<'_>, key: Option<&[u8; crypto::KEY_LEN]>) -> TxOutcome {
        use jcp1_core::gate::GateError;
        use jcp1_core::phy::Profile;
        // (1) Time-on-air gate.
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
                return TxOutcome::TooLong { toa_ms: toa };
            }
        };
        // (2) Encode (+ encrypt) with the shared encoder.
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = match jcp1_chat::encode_wire(frame, key, &mut buf) {
            Ok(n) => n,
            Err(e) => {
                log::error!("TX refused: wire encode failed: {e:?}");
                return TxOutcome::RadioError;
            }
        };
        // (3) Minimum post-TX interval (10 ms).
        let earliest = self.last_tx_end_ms.saturating_add(10);
        let now = self.now_ms();
        if now < earliest {
            std::thread::sleep(Duration::from_millis(earliest - now));
        }
        // (4) Budget: record BEFORE the attempt and make it durable
        // first (fail closed): a busy channel still spends it.
        let now = self.now_ms();
        if let Err(e) = self.budget.check_and_record(now, self.channel, toa_ms) {
            log::warn!("TX refused by airtime budget: {e:?}");
            return match e {
                GateError::ToaExceeded => TxOutcome::TooLong { toa_ms },
                _ => TxOutcome::BudgetExceeded,
            };
        }
        if !self.save_budget(now) {
            return TxOutcome::PersistenceFailed;
        }
        // (5) Two-set LBT, up to 5 attempts with 20..80 ms backoff.
        let mut attempt = 0u8;
        loop {
            attempt += 1;
            match self.lbt_once().await {
                Ok(true) => break,
                Ok(false) if attempt >= 5 => return TxOutcome::ChannelBusy,
                Ok(false) => std::thread::sleep(Duration::from_millis(20 + u64::from(crate::os_random() % 61))),
                Err(e) => {
                    log::warn!("LBT measurement failed: {e}");
                    return TxOutcome::MeasurementFailed;
                }
            }
        }
        // (6) Transmit through lora-phy at the profile power.
        let power = i32::from(Profile::JpCap.tx_power_dbm());
        let mut r = self
            .lora
            .prepare_for_tx(&self.mdltn_params, &mut self.tx_pkt_params, power, &buf[..n])
            .await;
        if r.is_ok() {
            r = self.lora.tx().await;
        }
        if let Err(e) = &r {
            log::error!("TX failed: {e:?}");
        }
        self.last_tx_end_ms = self.now_ms();
        self.rearm_rx().await;
        match r {
            Ok(()) => TxOutcome::Sent { toa_ms },
            Err(_) => TxOutcome::RadioError,
        }
    }

    #[cfg(feature = "tx-enabled")]
    fn save_budget(&self, now_ms: u64) -> bool {
        let mut buf = [0u8; gate::BUDGET_SNAPSHOT_LEN];
        match self.budget.snapshot(now_ms, &mut buf) {
            Some(n) => self
                .store
                .set(KEY_BUDGET, &buf[..n])
                .map_err(|e| log::error!("budget save failed: {e}"))
                .is_ok(),
            None => false,
        }
    }

    // ---- raw SX1262 commands for LBT (same framing as the ADV) ----

    /// One LBT round decided by jcp1-core: Ok(true) = clear.
    #[cfg(feature = "tx-enabled")]
    async fn lbt_once(&mut self) -> Result<bool, String> {
        use jcp1_core::gate::LbtStep;
        // GetRssiInst is only meaningful in RX: re-enter continuous RX.
        self.cmd(&[0x82, 0xFF, 0xFF, 0xFF]).await?;
        let set1 = self.lbt_sample_set().await?;
        let step = gate::lbt_decide_first(&set1);
        log::info!("LBT set1 {set1:?} dBm -> {step:?}");
        match step {
            LbtStep::Clear => Ok(true),
            LbtStep::Busy => Ok(false),
            LbtStep::MeasurementFailed => Err("no valid RSSI samples".into()),
            LbtStep::Resample => {
                std::thread::sleep(Duration::from_millis(30));
                let set2 = self.lbt_sample_set().await?;
                let step2 = gate::lbt_decide_second(&set2);
                log::info!("LBT set2 {set2:?} dBm -> {step2:?}");
                match step2 {
                    LbtStep::Clear => Ok(true),
                    LbtStep::Busy => Ok(false),
                    _ => Err("no valid RSSI samples (second set)".into()),
                }
            }
        }
    }

    /// 5 GetRssiInst samples 5 ms apart; raw 0x00 (not receiving)
    /// is discarded; a status not in RX mode fails the measurement.
    #[cfg(feature = "tx-enabled")]
    async fn lbt_sample_set(&mut self) -> Result<Vec<i16>, String> {
        let mut valid = Vec::with_capacity(5);
        for i in 0..5 {
            if i > 0 {
                std::thread::sleep(Duration::from_millis(5));
            }
            let mut data = [0u8; 1];
            let status = self.read(0x15, &[], &mut data).await?; // GetRssiInst
            if (status >> 4) & 0x07 != 5 {
                return Err(format!("chip status 0x{status:02x} is not RX mode"));
            }
            if data[0] != 0 {
                valid.push(-(i16::from(data[0])) / 2);
            }
        }
        Ok(valid)
    }
}
