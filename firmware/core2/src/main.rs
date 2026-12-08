//! JCP TX-check firmware: M5Stack Core2 + Module13.2 LoRa-1262 (M149,
//! containing a Stamp LoRa-1262 / SX1262). Companion transmitter for the
//! M1 Cardputer ADV receiver (firmware/adv, RX-only).
//!
//! Behaviour:
//!   boot -> find the module's M5IOE1 expander on the Core2 internal I2C
//!   bus -> run the official power/reset sequence for the Stamp ->
//!   init the SX1262 with the JCP PHY profile from `jcp1-core` ->
//!   continuous receive (same logging as M1) with a serial command
//!   interface on the USB-UART console:
//!     'T' = transmit ONE gated JCP CHAT frame (Src = this node,
//!           Dst = broadcast, payload = fixed test string)
//!     'C' = transmit a burst of 10 such frames, 1 s apart (for
//!           oscilloscope burst-timing measurements)
//!   Every transmission passes the `jcp1-core` TX gate: time-on-air
//!   check (< 350 ms), LBT (instantaneous RSSI via the SX1262
//!   GetRssiInst command, threshold -80 dBm; busy channel = skip, never
//!   forced) and the rolling-hour airtime budget. TX power is fixed by
//!   the JP-STAMP profile (8 dBm); nothing about the radio is
//!   user-adjustable.
//!
//! Pin mapping (primary sources, see README.md for the full derivation):
//!   The module's M-Bus nets are fixed for SPI (MOSI pin 7, MISO pin 9,
//!   SCK pin 11) and I2C (SDA pin 17, SCL pin 18); NSS / BUSY / IRQ are
//!   routed by the module's DIP switches SW1 / SW3. Cross-referencing
//!   the official Module13.2 schematic (which M-Bus pin each switch
//!   position selects) with the official Core2 M-Bus table gives, for
//!   the DIP configuration this firmware expects:
//!     SCK  = G18 (M-Bus 11), MOSI = G23 (M-Bus 7), MISO = G38 (M-Bus 9)
//!     NSS  = G27 (M-Bus 21, SW1 position 3 ON)
//!     BUSY = G19 (M-Bus 22, SW1 position 7 ON)
//!     DIO1 = G35 (M-Bus 2,  SW3 position 1 ON)
//!     I2C  = SDA G21 / SCL G22 (Core2 internal bus, M-Bus 17/18)
//!   The SX1262 reset line is NOT an ESP32 GPIO on this module: it is
//!   driven by the onboard M5IOE1 expander (IO2), as are the RF bypass
//!   control (IO3) and the module 3.3 V power enable (IO5). lora-phy
//!   still wants a reset GPIO; it is given a dummy (G13, an M-Bus pin
//!   the module does not use) because the real reset pulse is issued
//!   over I2C before the radio is initialised.
//!
//! Radio parameters come ONLY from `jcp1_core::phy` (922.8 MHz = CH4,
//! BW125, SF7, CR 4/5, preamble 8, private sync word 0x12 via
//! is_public_network=false) and the TX power ONLY from
//! `jcp1_core::phy::Profile::JpStamp` (8 dBm). The vendor sample
//! defaults (868 MHz, SF12, 22 dBm, sync 0x34) are intentionally NOT
//! used anywhere. TCXO / regulator choices follow the M5Stack official
//! Module13.2 tutorial, which calls RadioLib
//! `begin(..., tcxoVoltage = 3.0, useRegulatorLDO = true)`: hence
//! TcxoCtrlVoltage::Ctrl3V0 and use_dcdc = false.

use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::spi::{config::Config as SpiConfig, SpiDeviceDriver, SpiDriver, SpiError};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::EspError;

use embedded_hal::spi::ErrorType as SpiErrorType;
use embedded_hal_async::delay::DelayNs as _;
use embedded_hal_async::spi::{Operation, SpiDevice as AsyncSpiDevice};

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::mod_params::{Bandwidth, CodingRate, ModulationParams, PacketParams, SpreadingFactor};
use lora_phy::mod_traits::RadioKind;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use jcp1_core::frame::{Frame, FrameType, BROADCAST, MAX_FRAME_LEN};
use jcp1_core::gate::{self, Budget};
use jcp1_core::phy::{self as jcp_phy, Profile};

/// This node's JCP id (the ADV receiver under test is node 1).
const NODE_ID: u8 = 2;
/// Fixed test payload for 'T' / 'C' transmissions.
const TEST_PAYLOAD: &[u8] = b"JCP TEST 12345";
/// 'C' burst length (frames) and spacing.
const BURST_FRAMES: u32 = 10;
const BURST_INTERVAL: Duration = Duration::from_secs(1);
/// How long one main-loop RX wait may block before commands are polled
/// again. DIO1 is level-triggered in esp-idf-hal, so a packet that
/// arrives during the gap is not lost: the next rx() call sees the
/// latched IRQ immediately.
const RX_POLL_SLICE: Duration = Duration::from_millis(200);

// ---- SX1262 SPI pins on Core2 (see header comment) ----
const BUSY_GPIO_NUM: i32 = 19;

// ---- M5IOE1 (module IO expander: RST / BYPASS / PWR_EN) ----
//
// Register map and semantics follow M5Stack's M5IOE1 library
// (github.com/m5stack/M5IOE1, src/M5IOE1.h / M5IOE1.cpp), used as
// documentation only: GPIO mode/output/pull/drive are 16-bit register
// pairs (low byte at the _L address) with one bit per pin; pin numbers
// in the library enum are 0-based (M5IOE1_PIN_n = index n-1).
// pinMode(OUTPUT) sets MODE bit = 1 and clears the PU/PD/DRV bits
// (DRV bit 0 = push-pull). All three module control pins are in the
// low byte, so single-byte read-modify-write on the _L registers is
// sufficient.

/// SW2 selects 0x74 (A=0,B=0) .. 0x71 (A=1,B=1); probe all four.
const IOE_ADDRS: [u8; 4] = [0x74, 0x73, 0x72, 0x71];
const REG_UID_L: u8 = 0x00;
const REG_REV: u8 = 0x02;
const REG_GPIO_MODE_L: u8 = 0x03;
const REG_GPIO_OUT_L: u8 = 0x05;
const REG_GPIO_PU_L: u8 = 0x09;
const REG_GPIO_PD_L: u8 = 0x0B;
const REG_GPIO_DRV_L: u8 = 0x13;
const IOE_LORA_RST: u8 = 1; // M5IOE1 IO2
const IOE_BYPASS: u8 = 2; //   M5IOE1 IO3
const IOE_PWR_EN: u8 = 4; //   M5IOE1 IO5

/// I2C timeout in FreeRTOS ticks (tick rate is 1000 Hz in this build).
const I2C_TIMEOUT_TICKS: u32 = 1000;

fn ioe_read(i2c: &mut I2cDriver, addr: u8, reg: u8, buf: &mut [u8]) -> Result<(), EspError> {
    i2c.write_read(addr, &[reg], buf, I2C_TIMEOUT_TICKS)
}

fn ioe_rmw(i2c: &mut I2cDriver, addr: u8, reg: u8, set: bool, mask: u8) -> Result<(), EspError> {
    let mut cur = [0u8; 1];
    ioe_read(i2c, addr, reg, &mut cur)?;
    let next = if set { cur[0] | mask } else { cur[0] & !mask };
    i2c.write(addr, &[reg, next], I2C_TIMEOUT_TICKS)
}

/// Configure one M5IOE1 pin as a push-pull output at the given level,
/// mirroring the official tutorial's setExpanderOutput()
/// (pinMode(OUTPUT) + setDriveMode(PUSHPULL) + digitalWrite).
fn ioe_set_output(i2c: &mut I2cDriver, addr: u8, pin: u8, level: bool) -> Result<(), EspError> {
    let mask = 1u8 << pin;
    ioe_rmw(i2c, addr, REG_GPIO_PU_L, false, mask)?;
    ioe_rmw(i2c, addr, REG_GPIO_PD_L, false, mask)?;
    ioe_rmw(i2c, addr, REG_GPIO_DRV_L, false, mask)?; // 0 = push-pull
    ioe_rmw(i2c, addr, REG_GPIO_MODE_L, true, mask)?; // 1 = output
    ioe_rmw(i2c, addr, REG_GPIO_OUT_L, level, mask)?;
    Ok(())
}

/// Find the M5IOE1 at whichever address SW2 selects; log its UID/REV.
fn ioe_probe(i2c: &mut I2cDriver) -> Option<u8> {
    for addr in IOE_ADDRS {
        let mut uid = [0u8; 2];
        if ioe_read(i2c, addr, REG_UID_L, &mut uid).is_ok() {
            let mut rev = [0u8; 1];
            let _ = ioe_read(i2c, addr, REG_REV, &mut rev);
            log::info!(
                "M5IOE1 found at 0x{addr:02x}: uid=0x{:02x}{:02x} rev=0x{:02x}",
                uid[1],
                uid[0],
                rev[0]
            );
            return Some(addr);
        }
    }
    None
}

/// Power/reset sequence for the Stamp LoRa-1262, taken register-for-
/// register (and delay-for-delay) from the official Module13.2 Arduino
/// tutorial's initModuleControl().
fn init_module_control(i2c: &mut I2cDriver, addr: u8) -> Result<(), EspError> {
    ioe_set_output(i2c, addr, IOE_LORA_RST, false)?; // hold reset
    ioe_set_output(i2c, addr, IOE_BYPASS, true)?; // bypass control = HIGH
    ioe_set_output(i2c, addr, IOE_PWR_EN, false)?; // module power off
    std::thread::sleep(Duration::from_millis(25));
    ioe_set_output(i2c, addr, IOE_PWR_EN, true)?; // module power on
    std::thread::sleep(Duration::from_millis(120));
    ioe_set_output(i2c, addr, IOE_LORA_RST, true)?; // release reset
    std::thread::sleep(Duration::from_millis(120));
    Ok(())
}

// ---- Shared SPI device ----
//
// lora-phy owns the SX1262's SPI device, but the LBT measurement needs
// one raw SX1262 command (GetRssiInst) that lora-phy 3.0.1 does not
// expose. The device is therefore shared behind a mutex: lora-phy gets
// a cloneable handle, and the LBT path uses a second handle between
// lora-phy operations (the executor is single-threaded, so the lock
// is never actually contended).

struct SharedSpi<'d> {
    inner: Arc<Mutex<SpiDeviceDriver<'d, SpiDriver<'d>>>>,
}

impl<'d> Clone for SharedSpi<'d> {
    fn clone(&self) -> Self {
        Self {
            inner: self.inner.clone(),
        }
    }
}

impl<'d> SpiErrorType for SharedSpi<'d> {
    type Error = SpiError;
}

impl<'d> AsyncSpiDevice<u8> for SharedSpi<'d> {
    async fn transaction(
        &mut self,
        operations: &mut [Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        let mut dev = self.inner.lock().unwrap();
        AsyncSpiDevice::transaction(&mut *dev, operations).await
    }
}

fn sx1262_busy() -> bool {
    (unsafe { esp_idf_svc::sys::gpio_get_level(BUSY_GPIO_NUM) }) != 0
}

/// SX1262 GetRssiInst (opcode 0x15): instantaneous RSSI while in RX.
/// Returns (rssi_dbm, raw_byte); RSSI = -raw/2 per the datasheet.
async fn get_rssi_inst(spi: &mut SharedSpi<'_>) -> Result<(i16, u8), SpiError> {
    // Every SX1262 command waits for BUSY to go low first.
    for _ in 0..200 {
        if !sx1262_busy() {
            break;
        }
        std::thread::sleep(Duration::from_micros(100));
    }
    // TransferInPlace: send [opcode, NOP]; the byte clocked in during
    // the NOP is the RssiInst value (Semtech datasheet, GetRssiInst).
    let mut buf = [0x15u8, 0x00];
    let mut ops = [Operation::TransferInPlace(&mut buf)];
    spi.transaction(&mut ops).await?;
    let raw = buf[1];
    Ok((-(raw as i16) / 2, raw))
}

/// LBT measurement: max of 3 instantaneous-RSSI samples, 5 ms apart.
/// Returns (rssi_dbm, raw_byte_of_max_sample).
async fn measure_lbt_rssi(spi: &mut SharedSpi<'_>) -> Result<(i16, u8), SpiError> {
    let mut best: (i16, u8) = (i16::MIN, 0);
    for i in 0..3 {
        if i > 0 {
            std::thread::sleep(Duration::from_millis(5));
        }
        let sample = get_rssi_inst(spi).await?;
        if sample.0 > best.0 {
            best = sample;
        }
    }
    Ok(best)
}

// ---- Serial command input ----
//
// Commands arrive on the USB-UART console (UART0). A dedicated thread
// reads raw bytes with the ESP-IDF UART driver (installed here if the
// VFS has not already done so) and forwards them to the main loop
// through a channel; the main loop polls the channel between bounded
// RX waits, so command latency stays under one RX_POLL_SLICE.

fn spawn_stdin_thread() -> Receiver<u8> {
    let (tx, rx) = std::sync::mpsc::channel::<u8>();
    std::thread::Builder::new()
        .name("stdin".to_string())
        .stack_size(4096)
        .spawn(move || unsafe {
            let rc = esp_idf_svc::sys::uart_driver_install(
                0,
                512,
                0,
                0,
                std::ptr::null_mut(),
                0,
            );
            if rc != esp_idf_svc::sys::ESP_OK && rc != esp_idf_svc::sys::ESP_ERR_INVALID_STATE {
                log::warn!(
                    "uart_driver_install(0) failed: 0x{rc:x}; serial commands may not work"
                );
            }
            let mut byte = [0u8; 1];
            loop {
                let n = esp_idf_svc::sys::uart_read_bytes(
                    0,
                    byte.as_mut_ptr() as *mut core::ffi::c_void,
                    1,
                    u32::MAX,
                );
                if n == 1 {
                    if tx.send(byte[0]).is_err() {
                        return;
                    }
                } else {
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        })
        .expect("stdin thread spawn failed");
    rx
}

// ---- Misc helpers (shared with the M1 firmware) ----

/// Async delay backed by std::thread::sleep (the whole radio future
/// runs on one FreeRTOS task under block_on, so blocking briefly is
/// fine).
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

/// One gated transmission attempt. The radio must be in continuous RX
/// on entry (the LBT measurement needs it) and is returned to
/// continuous RX on every exit path. `seq` is incremented only after
/// a successful transmission.
#[allow(clippy::too_many_arguments)]
async fn gated_tx<RK>(
    lora: &mut LoRa<RK, StdDelay>,
    mdltn_params: &ModulationParams,
    tx_pkt_params: &mut PacketParams,
    rx_pkt_params: &PacketParams,
    raw_spi: &mut SharedSpi<'_>,
    budget: &mut Budget,
    boot: Instant,
    seq: &mut u32,
) where
    RK: RadioKind,
{
    let frame = Frame {
        frame_type: FrameType::Chat,
        flags: 0,
        src: NODE_ID,
        dst: BROADCAST,
        seq: *seq,
        payload: TEST_PAYLOAD,
    };
    let mut buf = [0u8; MAX_FRAME_LEN];
    let len = match frame.encode(&mut buf) {
        Ok(n) => n,
        Err(e) => {
            log::error!("TX seq={seq}: frame encode failed: {e:?}");
            return;
        }
    };

    // Gate step 1: time-on-air (jcp1-core owns the limit).
    let toa_ms = match gate::check_toa(len) {
        Ok(t) => t,
        Err(e) => {
            log::warn!("TX GATE REJECT seq={seq}: {e:?} (frame len {len})");
            return;
        }
    };

    // Gate step 2: LBT. Busy channel = skip this frame, never force.
    let (rssi_dbm, rssi_raw) = match measure_lbt_rssi(raw_spi).await {
        Ok(v) => v,
        Err(e) => {
            log::error!("TX seq={seq}: LBT RSSI read failed: {e:?}; skipping");
            return;
        }
    };
    if rssi_dbm >= gate::LBT_THRESHOLD_DBM {
        log::warn!(
            "TX GATE SKIP seq={seq}: channel busy, lbt_rssi={rssi_dbm} dBm (raw 0x{rssi_raw:02x}) >= {} dBm",
            gate::LBT_THRESHOLD_DBM
        );
        return;
    }

    // Gate step 3: rolling-hour airtime budget, recorded immediately
    // before the transmission as gate.rs prescribes.
    let now_ms = boot.elapsed().as_millis() as u64;
    if let Err(e) = budget.check_and_record(now_ms, jcp_phy::DEFAULT_CHANNEL, toa_ms) {
        log::warn!("TX GATE REJECT seq={seq}: {e:?}");
        return;
    }

    log::info!(
        "TX seq={seq} len={len} toa={toa_ms} ms lbt_rssi={rssi_dbm} dBm (raw 0x{rssi_raw:02x}) power={} dBm gate=PASS",
        Profile::JpStamp.tx_power_dbm()
    );

    let tx_result = async {
        lora.prepare_for_tx(
            mdltn_params,
            tx_pkt_params,
            i32::from(Profile::JpStamp.tx_power_dbm()),
            &buf[..len],
        )
        .await?;
        lora.tx().await
    }
    .await;
    match tx_result {
        Ok(()) => {
            log::info!("TX done seq={seq}");
            *seq += 1;
        }
        Err(e) => log::error!("TX seq={seq} radio error: {e:?}"),
    }

    // Whatever happened, return to continuous receive.
    if let Err(e) = lora
        .prepare_for_rx(RxMode::Continuous, mdltn_params, rx_pkt_params)
        .await
    {
        log::error!("prepare_for_rx after TX failed: {e:?}");
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    log::info!("jcp1-core2 TX-check: Core2 + Module13.2 LoRa-1262 (M149 / Stamp LoRa-1262)");
    log::info!(
        "JCP PHY: ch={} freq={} Hz BW={} kHz SF{} CR=4/{} preamble={} sync=0x{:02x} tx_power={} dBm (JP-STAMP, fixed)",
        jcp_phy::DEFAULT_CHANNEL,
        jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0),
        jcp_phy::BANDWIDTH_KHZ,
        jcp_phy::SPREADING_FACTOR,
        jcp_phy::CODING_RATE + 4,
        jcp_phy::PREAMBLE_SYMBOLS,
        jcp_phy::SYNC_WORD,
        Profile::JpStamp.tx_power_dbm()
    );
    log::info!("commands: 'T' = one gated test frame, 'C' = burst of {BURST_FRAMES} at 1 s intervals");

    let cmd_rx = spawn_stdin_thread();

    let peripherals = Peripherals::take().expect("peripherals already taken");
    let pins = peripherals.pins;

    // Core2 internal I2C bus (SDA=G21, SCL=G22) -> M5IOE1 on the module.
    // The bus is shared with the Core2's own AXP192 / touch / IMU; this
    // firmware only ever addresses the M5IOE1.
    let mut i2c = I2cDriver::new(
        peripherals.i2c0,
        pins.gpio21,
        pins.gpio22,
        &I2cConfig::new().baudrate(Hertz(100_000)),
    )
    .expect("I2C init failed");
    let ioe_addr = match ioe_probe(&mut i2c) {
        Some(a) => a,
        None => {
            log::error!(
                "M5IOE1 not found at any SW2 address (0x71-0x74): is the module stacked and powered? Halting."
            );
            halt_forever();
        }
    };
    match init_module_control(&mut i2c, ioe_addr) {
        Ok(()) => log::info!("module control OK: Stamp powered, reset released, bypass set"),
        Err(e) => {
            log::error!("module control sequence failed: {e:?}. Halting.");
            halt_forever();
        }
    }
    drop(i2c);

    // The Core2's VSPI bus (SCK=G18, MOSI=G23, MISO=G38) is shared
    // with the LCD (CS=G5) and the TF card (CS=G4). Neither is used by
    // this firmware; hold both chip selects high so the LoRa traffic
    // cannot clock data into them.
    let mut lcd_cs = PinDriver::output(pins.gpio5).expect("LCD CS pin init failed");
    let _ = lcd_cs.set_high();
    let mut tf_cs = PinDriver::output(pins.gpio4).expect("TF CS pin init failed");
    let _ = tf_cs.set_high();

    // SPI2 (HSPI) host, routed to the M-Bus SPI pins via the GPIO
    // matrix. NSS=G27 is the device chip select.
    let spi_driver = SpiDriver::new(
        peripherals.spi2,
        pins.gpio18,
        pins.gpio23,
        Some(pins.gpio38),
        &esp_idf_svc::hal::spi::config::DriverConfig::new(),
    )
    .expect("SPI driver init failed");
    let spi_config = SpiConfig::new()
        .baudrate(Hertz(8_000_000))
        .data_mode(embedded_hal::spi::MODE_0);
    let spi_device = SpiDeviceDriver::new(spi_driver, Some(pins.gpio27), &spi_config)
        .expect("SPI device init failed");
    let shared_spi = SharedSpi {
        inner: Arc::new(Mutex::new(spi_device)),
    };
    let mut raw_spi = shared_spi.clone();

    // lora-phy wants a reset GPIO, but the SX1262's reset is behind
    // the M5IOE1 and was already pulsed over I2C above. G13 is an
    // M-Bus pin the module does not use; toggling it is harmless.
    let reset_dummy = PinDriver::output(pins.gpio13).expect("dummy RST pin init failed");
    // DIO1 and BUSY must share one type for GenericSx126xInterfaceVariant
    // (its WAIT type parameter), so both are degraded to AnyInputPin.
    let dio1 =
        PinDriver::input(pins.gpio35.degrade_input(), Pull::Floating).expect("DIO1 pin init failed");
    let busy =
        PinDriver::input(pins.gpio19.degrade_input(), Pull::Floating).expect("BUSY pin init failed");

    futures::executor::block_on(async move {
        // Keep the shared-bus chip selects alive for the whole run.
        let _lcd_cs = lcd_cs;
        let _tf_cs = tf_cs;

        // RF-switch GPIOs are None: the Stamp LoRa-1262's RF switch is
        // steered by its SW pin, driven from the M5IOE1 BYPASS line set
        // during module init, and the SX1262's DIO2 RF switch control
        // is enabled by lora-phy itself for the Sx1262.
        let iv = GenericSx126xInterfaceVariant::new(reset_dummy, dio1, busy, None, None)
            .expect("interface variant init failed");
        let radio_config = sx126x::Config {
            chip: Sx1262,
            // M5Stack official Module13.2 tutorial: RadioLib
            // begin(..., tcxoVoltage=3.0, useRegulatorLDO=true) ->
            // TCXO 3.0 V on DIO3, LDO (not DC-DC).
            tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl3V0),
            use_dcdc: false,
            rx_boost: false,
        };
        // is_public_network = false -> private sync word 0x12 (jcp_phy::SYNC_WORD).
        let mut lora = match LoRa::new(Sx126x::new(shared_spi, iv, radio_config), false, StdDelay).await {
            Ok(l) => l,
            Err(e) => {
                log::error!("SX1262 init failed: {e:?}. Halting (check module stacking / DIP switches / module power).");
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
        let mut tx_pkt_params = lora
            .create_tx_packet_params(
                jcp_phy::PREAMBLE_SYMBOLS,
                false, // explicit header
                true, // hardware CRC on
                false,
                &mdltn_params,
            )
            .expect("tx packet params rejected");

        if let Err(e) = lora
            .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
            .await
        {
            log::error!("prepare_for_rx failed: {e:?}. Halting.");
            halt_forever();
        }
        log::info!("continuous receive started; waiting for commands / JCP frames...");

        let boot = Instant::now();
        let mut budget = Budget::new();
        let mut seq: u32 = 1;
        let mut burst_left: u32 = 0;
        let mut next_tx_at = Instant::now();
        let mut buffer = [0u8; MAX_FRAME_LEN];
        let mut rx_ok: u32 = 0;
        let mut rx_decode_fail: u32 = 0;
        let mut rx_radio_err: u32 = 0;

        loop {
            // 1) Drain any pending serial commands.
            while let Ok(b) = cmd_rx.try_recv() {
                match b {
                    b'T' | b't' => {
                        burst_left = 1;
                        next_tx_at = Instant::now();
                        log::info!("cmd 'T': single gated TX queued");
                    }
                    b'C' | b'c' => {
                        burst_left = BURST_FRAMES;
                        next_tx_at = Instant::now();
                        log::info!(
                            "cmd 'C': burst of {BURST_FRAMES} gated TX queued (1 s interval)"
                        );
                    }
                    _ => {}
                }
            }

            // 2) Fire a due transmission (single frame or burst step).
            if burst_left > 0 && Instant::now() >= next_tx_at {
                gated_tx(
                    &mut lora,
                    &mdltn_params,
                    &mut tx_pkt_params,
                    &rx_pkt_params,
                    &mut raw_spi,
                    &mut budget,
                    boot,
                    &mut seq,
                )
                .await;
                burst_left -= 1;
                next_tx_at = Instant::now() + BURST_INTERVAL;
                continue;
            }

            // 3) Wait for a packet, but bound the wait so commands and
            //    burst timing stay responsive. The losing rx() future
            //    is dropped mid-await; the radio stays in continuous RX
            //    in hardware and DIO1 is level-triggered, so a packet
            //    that arrives in the gap is picked up by the next call.
            //    The race is scoped into a block so the pinned futures
            //    (and their borrows of `lora` / `buffer`) are dropped
            //    before the outcome is handled below.
            enum RxOutcome {
                Packet(u8, i16, i16),
                RadioError(String),
                Timeout,
            }
            let wait = if burst_left > 0 {
                next_tx_at
                    .saturating_duration_since(Instant::now())
                    .min(RX_POLL_SLICE)
            } else {
                RX_POLL_SLICE
            };
            let outcome = {
                let rx_fut = std::pin::pin!(lora.rx(&rx_pkt_params, &mut buffer));
                let timer_fut = std::pin::pin!(async {
                    let mut d = StdDelay;
                    d.delay_ms(wait.as_millis() as u32).await;
                });
                match futures::future::select(rx_fut, timer_fut).await {
                    futures::future::Either::Left((Ok((len, status)), _)) => {
                        RxOutcome::Packet(len, status.rssi, status.snr)
                    }
                    futures::future::Either::Left((Err(e), _)) => {
                        RxOutcome::RadioError(format!("{e:?}"))
                    }
                    futures::future::Either::Right(_) => RxOutcome::Timeout,
                }
            };
            match outcome {
                RxOutcome::Packet(len, rssi, snr) => {
                    let data = &buffer[..len as usize];
                    log::info!(
                        "RX len={} rssi={} dBm snr={} dB raw=[{}]",
                        len,
                        rssi,
                        snr,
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
                RxOutcome::RadioError(e) => {
                    rx_radio_err += 1;
                    log::error!("radio RX error (#{rx_radio_err}): {e}");
                    // Re-arm continuous receive after an error (e.g. a
                    // CRC error reported by the chip) and keep going.
                    if let Err(e2) = lora
                        .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
                        .await
                    {
                        log::error!("prepare_for_rx retry failed: {e2:?}");
                        std::thread::sleep(Duration::from_millis(100));
                    }
                }
                RxOutcome::Timeout => {}
            }
        }
    });
}
