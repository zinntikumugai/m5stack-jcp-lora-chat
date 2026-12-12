//! Radio layer for the Zero: SX1262 setup through lora-phy and
//! continuous RX, with the same PHY construction as the ADV
//! (firmware/adv/src/radio.rs). Radio parameters come ONLY from
//! `jcp1_core::phy`; nothing here hard-codes a frequency or power.
//!
//! This stage is receive-only: there is no transmission path in
//! this module (TX funnel arrives with the `tx-enabled` stage).

use std::time::{Duration, Instant};

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::mod_params::{
    Bandwidth, CodingRate, ModulationParams, PacketParams, PacketStatus, RadioError, SpreadingFactor,
};
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use jcp1_core::frame::MAX_FRAME_LEN;
use jcp1_core::phy as jcp_phy;

use crate::hw::{Line, RxDeadline, Spi, StdDelay};

pub type ZeroLoRa = LoRa<Sx126x<Spi, GenericSx126xInterfaceVariant<Line, Line>, Sx1262>, StdDelay>;

pub struct Radio {
    lora: ZeroLoRa,
    mdltn_params: ModulationParams,
    rx_pkt_params: PacketParams,
    channel: u8,
    /// Read-only handle on DIO1: once RX is armed, rx() is entered
    /// only when DIO1 is high, so SetRx is never re-issued while a
    /// frame may be on the air.
    dio1_probe: Line,
    armed: bool,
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
        channel: u8,
    ) -> Result<Self, RadioError> {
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
        Ok(Self { lora, mdltn_params, rx_pkt_params, channel, dio1_probe, armed: false })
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

    /// Wait up to ~100 ms for a frame. The first call arms RX
    /// (lora-phy issues SetRx inside rx()); after that rx() runs only
    /// once DIO1 is high, and the radio keeps listening in between.
    pub async fn rx_poll(
        &mut self,
        buf: &mut [u8; MAX_FRAME_LEN],
    ) -> Option<Result<(u8, PacketStatus), RadioError>> {
        // Once armed, rx() (which re-issues SetRx) is entered only when
        // DIO1 is high. rx() is only cancelled at its DIO1 waits (SPI and
        // BUSY are synchronous), never inside IRQ processing.
        if self.armed {
            let until = Instant::now() + Duration::from_millis(100);
            while !self.dio1_probe.is_high().unwrap_or(true) {
                if Instant::now() >= until {
                    return None;
                }
                std::thread::sleep(Duration::from_millis(2));
            }
        }
        self.armed = true;
        crate::hw::DIO1_SEEN.store(false, std::sync::atomic::Ordering::Relaxed);
        let rx = self.lora.rx(&self.rx_pkt_params, buf);
        let timeout = RxDeadline {
            end: Instant::now() + Duration::from_millis(100),
            dio1: &self.dio1_probe,
            in_flight: Duration::from_millis(400), // > the 350 ms ToA gate
            extended: false,
        };
        futures::pin_mut!(rx);
        futures::pin_mut!(timeout);
        match futures::future::select(rx, timeout).await {
            futures::future::Either::Left((r, _)) => Some(r),
            futures::future::Either::Right(_) => None,
        }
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
