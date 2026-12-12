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
//! This stage is receive-only: there is no transmission path in
//! this module (TX funnel arrives with the `tx-enabled` stage).

use std::time::{Duration, Instant};

use lora_phy::iv::GenericSx126xInterfaceVariant;
use embedded_hal_async::spi::{Operation, SpiDevice};
use lora_phy::mod_params::{Bandwidth, CodingRate, ModulationParams, PacketParams, RadioError, SpreadingFactor};
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use jcp1_core::frame::MAX_FRAME_LEN;
use jcp1_core::phy as jcp_phy;

use crate::hw::{Line, Spi, StdDelay};

pub type ZeroLoRa = LoRa<Sx126x<Spi, GenericSx126xInterfaceVariant<Line, Line>, Sx1262>, StdDelay>;

pub struct Radio {
    lora: ZeroLoRa,
    mdltn_params: ModulationParams,
    rx_pkt_params: PacketParams,
    channel: u8,
    /// Second handles for the raw RX commands.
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
    pub async fn new(
        spi: Spi,
        reset: Line,
        dio1: Line,
        busy: Line,
        dio1_probe: Line,
        busy_probe: Line,
        channel: u8,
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
        lora.prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params).await?;
        Ok(Self {
            lora,
            mdltn_params,
            rx_pkt_params,
            channel,
            raw_spi,
            dio1_probe,
            busy_probe,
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

    pub fn channel(&self) -> u8 {
        self.channel
    }

    /// Retune; the stored parameters change only on success.
    pub async fn set_channel(&mut self, channel: u8) -> Result<(), RadioError> {
        let m = Self::modulation_params(&mut self.lora, channel)?;
        let p = Self::rx_packet_params(&mut self.lora, &m)?;
        self.lora.prepare_for_rx(RxMode::Continuous, &m, &p).await?;
        (self.mdltn_params, self.rx_pkt_params, self.channel) = (m, p, channel);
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
