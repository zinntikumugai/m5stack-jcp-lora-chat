//! JCP M1 firmware: Cardputer ADV + Cap LoRa-1262 (U214), RX-only monitor.
//!
//! Behaviour (spec/SPEC.md Part 2, milestone M1):
//!   boot -> enable the Cap RF antenna switch -> init the SX1262 over SPI ->
//!   continuous receive with the JCP PHY profile from `jcp1-core` ->
//!   for every received packet, print to serial: raw bytes (hex), RSSI/SNR,
//!   and the JCP frame decoded by `jcp1-core` (type / Src / Dst / Seq /
//!   payload as ASCII). Decode failures are counted and reported.
//!
//! This firmware contains NO transmission code path at all: no TX API of
//! lora-phy is ever called, and no TX power is configured anywhere.
//!
//! Pin mapping (primary sources, see README.md for details):
//!   M5Stack official "Cap LoRa868 / LoRa-1262 Arduino Tutorial"
//!   (docs.m5stack.com) states for Cardputer-Adv + Cap:
//!     LoRa SPI: NSS=G5, MOSI=G14, MISO=G39, SCK=G40
//!     other IO: IRQ (DIO1)=G4, RST=G3, BUSY=G6
//!   The same tutorial enables the RF antenna switch of the Cap LoRa-1262
//!   by driving P0 of a PI4IOE5V6408 I/O expander (I2C 0x43, internal I2C
//!   bus I2C_NUM_0 SDA=G8 / SCL=G9) high. Register semantics below follow
//!   M5Unified's PI4IOE5V6408_Class (github.com/m5stack/M5Unified):
//!     0x01 device ID (read, nonzero = expander present)
//!     0x03 direction (bit=1 -> output), 0x07 high-impedance (bit=1 -> Hi-Z),
//!     0x05 output port.
//!   The LoRa SPI bus is shared with the microSD slot (SD CS=G12); this
//!   firmware never touches the SD card, so no bus arbitration is needed.
//!
//! Radio parameters come ONLY from `jcp1_core::phy` (922.8 MHz = CH4,
//! BW125, SF7, CR 4/5, preamble 8, private sync word 0x12 via
//! is_public_network=false). The vendor sample defaults (868 MHz, SF12,
//! 22 dBm, sync 0x34) are intentionally NOT used anywhere.
//! TCXO / regulator choices follow the M5Stack official sample, which calls
//! RadioLib `begin(..., tcxoVoltage = 3.0, useRegulatorLDO = true)`:
//! hence TcxoCtrlVoltage::Ctrl3V0 and use_dcdc = false.

use std::time::Duration;

use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::spi::{config::Config as SpiConfig, SpiDeviceDriver, SpiDriver};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::EspError;

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::mod_params::{Bandwidth, CodingRate, SpreadingFactor};
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use jcp1_core::frame::{Frame, MAX_FRAME_LEN};
use jcp1_core::phy as jcp_phy;

// ---- PI4IOE5V6408 (Cap LoRa-1262 RF antenna switch enable) ----

const PI4IOE_ADDR: u8 = 0x43;
const REG_DEVICE_ID: u8 = 0x01;
const REG_DIRECTION: u8 = 0x03;
const REG_HIGH_IMPEDANCE: u8 = 0x07;
const REG_OUTPUT: u8 = 0x05;
const RF_SWITCH_PIN: u8 = 0x01; // P0

/// I2C timeout in FreeRTOS ticks (tick rate is 1000 Hz in this build,
/// so 1000 ticks = 1 s; plenty for a local bus register access).
const I2C_TIMEOUT_TICKS: u32 = 1000;

fn pi4ioe_rmw(i2c: &mut I2cDriver, reg: u8, set: bool, mask: u8) -> Result<(), EspError> {
    let mut cur = [0u8; 1];
    i2c.write_read(PI4IOE_ADDR, &[reg], &mut cur, I2C_TIMEOUT_TICKS)?;
    let next = if set { cur[0] | mask } else { cur[0] & !mask };
    i2c.write(PI4IOE_ADDR, &[reg, next], I2C_TIMEOUT_TICKS)?;
    Ok(())
}

/// Detect the Cap LoRa-1262 (via its PI4IOE expander) and enable the RF
/// antenna switch (P0 = output, Hi-Z off, level high), mirroring the
/// M5Stack official receiver example. Returns Ok(true) if the expander
/// was found and the switch enabled.
fn enable_rf_switch(i2c: &mut I2cDriver) -> Result<bool, EspError> {
    let mut id = [0u8; 1];
    if i2c
        .write_read(PI4IOE_ADDR, &[REG_DEVICE_ID], &mut id, I2C_TIMEOUT_TICKS)
        .is_err()
    {
        return Ok(false); // no expander -> not a Cap LoRa-1262
    }
    if id[0] == 0 {
        return Ok(false);
    }
    pi4ioe_rmw(i2c, REG_DIRECTION, true, RF_SWITCH_PIN)?; // P0 as output
    pi4ioe_rmw(i2c, REG_HIGH_IMPEDANCE, false, RF_SWITCH_PIN)?; // P0 Hi-Z off
    pi4ioe_rmw(i2c, REG_OUTPUT, true, RF_SWITCH_PIN)?; // P0 high = RF path on
    Ok(true)
}

// ---- lora-phy glue ----

/// Async delay backed by std::thread::sleep (the whole radio future runs
/// on one FreeRTOS task under block_on, so blocking briefly is fine).
struct StdDelay;

impl embedded_hal_async::delay::DelayNs for StdDelay {
    async fn delay_ns(&mut self, ns: u32) {
        std::thread::sleep(Duration::from_nanos(u64::from(ns)));
    }
    async fn delay_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(u64::from(ms)));
    }
}

fn hex_dump(data: &[u8]) -> String {
    let mut s = String::with_capacity(data.len() * 3);
    for (i, b) in data.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{b:02x}"));
    }
    s
}

fn ascii_dump(data: &[u8]) -> String {
    data.iter()
        .map(|&b| {
            if (0x20..=0x7e).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

fn halt_forever() -> ! {
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    log::info!("jcp1-adv M1: RX-only monitor (no TX code path in this firmware)");
    log::info!(
        "JCP PHY: ch={} freq={} Hz BW={} kHz SF{} CR=4/{} preamble={} sync=0x{:02x}",
        jcp_phy::DEFAULT_CHANNEL,
        jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0),
        jcp_phy::BANDWIDTH_KHZ,
        jcp_phy::SPREADING_FACTOR,
        jcp_phy::CODING_RATE + 4,
        jcp_phy::PREAMBLE_SYMBOLS,
        jcp_phy::SYNC_WORD
    );

    let peripherals = Peripherals::take().expect("peripherals already taken");
    let pins = peripherals.pins;

    // Internal I2C bus (SDA=G8, SCL=G9) -> PI4IOE expander on the Cap.
    let mut i2c = I2cDriver::new(
        peripherals.i2c0,
        pins.gpio8,
        pins.gpio9,
        &I2cConfig::new().baudrate(Hertz(400_000)),
    )
    .expect("I2C init failed");
    match enable_rf_switch(&mut i2c) {
        Ok(true) => log::info!("Cap LoRa-1262 detected: RF antenna switch enabled (PI4IOE P0=H)"),
        Ok(false) => log::warn!(
            "PI4IOE expander not found at 0x{PI4IOE_ADDR:02x}: Cap LoRa-1262 may be absent; continuing"
        ),
        Err(e) => log::error!("PI4IOE access failed: {e:?}; continuing"),
    }
    drop(i2c);

    // SPI2 bus shared with microSD: SCK=G40, MOSI=G14, MISO=G39, NSS=G5.
    let spi_driver = SpiDriver::new(
        peripherals.spi2,
        pins.gpio40,
        pins.gpio14,
        Some(pins.gpio39),
        &esp_idf_svc::hal::spi::config::DriverConfig::new(),
    )
    .expect("SPI driver init failed");
    let spi_config = SpiConfig::new()
        .baudrate(Hertz(8_000_000))
        .data_mode(embedded_hal::spi::MODE_0);
    let spi_device =
        SpiDeviceDriver::new(spi_driver, Some(pins.gpio5), &spi_config).expect("SPI device init failed");

    let reset = PinDriver::output(pins.gpio3).expect("RST pin init failed");
    // DIO1 and BUSY must share one type for GenericSx126xInterfaceVariant
    // (its WAIT type parameter), so both are degraded to AnyInputPin.
    let dio1 =
        PinDriver::input(pins.gpio4.degrade_input(), Pull::Floating).expect("DIO1 pin init failed");
    let busy =
        PinDriver::input(pins.gpio6.degrade_input(), Pull::Floating).expect("BUSY pin init failed");

    futures::executor::block_on(async move {
        // RF-switch GPIOs are None: the Cap's RF switch is driven through
        // the PI4IOE I2C expander (done above), and the SX1262's DIO2 RF
        // switch control is enabled by lora-phy itself for the Sx1262.
        let iv = GenericSx126xInterfaceVariant::new(reset, dio1, busy, None, None)
            .expect("interface variant init failed");
        let radio_config = sx126x::Config {
            chip: Sx1262,
            // M5Stack official sample: RadioLib begin(..., tcxoVoltage=3.0,
            // useRegulatorLDO=true) -> TCXO 3.0 V on DIO3, LDO (not DC-DC).
            tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl3V0),
            use_dcdc: false,
            rx_boost: false,
        };
        // is_public_network = false -> private sync word 0x12 (jcp_phy::SYNC_WORD).
        let mut lora = match LoRa::new(Sx126x::new(spi_device, iv, radio_config), false, StdDelay).await {
            Ok(l) => l,
            Err(e) => {
                log::error!("SX1262 init failed: {e:?}. Halting (check Cap connection / TCXO setting).");
                halt_forever();
            }
        };
        log::info!("SX1262 init OK");

        // Modulation / packet parameters derived exclusively from jcp1-core.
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
        let freq_hz = jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL)
            .expect("default channel must be one of the certified channels");
        let mdltn_params = lora
            .create_modulation_params(sf, bw, cr, freq_hz)
            .expect("modulation params rejected");
        let rx_pkt_params = lora
            .create_rx_packet_params(
                jcp_phy::PREAMBLE_SYMBOLS,
                false, // explicit header
                MAX_FRAME_LEN as u8,
                true, // hardware CRC on
                false,
                &mdltn_params,
            )
            .expect("rx packet params rejected");

        if let Err(e) = lora
            .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
            .await
        {
            log::error!("prepare_for_rx failed: {e:?}. Halting.");
            halt_forever();
        }
        log::info!("continuous receive started; waiting for JCP frames...");

        let mut buffer = [0u8; MAX_FRAME_LEN];
        let mut rx_ok: u32 = 0;
        let mut rx_decode_fail: u32 = 0;
        let mut rx_radio_err: u32 = 0;
        loop {
            match lora.rx(&rx_pkt_params, &mut buffer).await {
                Ok((len, pkt_status)) => {
                    let data = &buffer[..len as usize];
                    log::info!(
                        "RX len={} rssi={} dBm snr={} dB raw=[{}]",
                        len,
                        pkt_status.rssi,
                        pkt_status.snr,
                        hex_dump(data)
                    );
                    match Frame::decode(data) {
                        Ok(f) => {
                            rx_ok += 1;
                            log::info!(
                                "JCP ok (#{rx_ok}) type={:?} src={} dst={} seq={} flags=0x{:02x} payload=\"{}\"",
                                f.frame_type,
                                f.src,
                                f.dst,
                                f.seq,
                                f.flags,
                                ascii_dump(f.payload)
                            );
                        }
                        Err(e) => {
                            rx_decode_fail += 1;
                            log::warn!(
                                "JCP decode FAILED (#{rx_decode_fail}) err={e:?} (not a JCP frame or corrupt)"
                            );
                        }
                    }
                }
                Err(e) => {
                    rx_radio_err += 1;
                    log::error!("radio RX error (#{rx_radio_err}): {e:?}");
                    // Re-arm continuous receive after an error (e.g. a CRC
                    // error reported by the chip) and keep going.
                    if let Err(e2) = lora
                        .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
                        .await
                    {
                        log::error!("prepare_for_rx retry failed: {e2:?}");
                        std::thread::sleep(Duration::from_millis(100));
                    }
                }
            }
        }
    });
}
