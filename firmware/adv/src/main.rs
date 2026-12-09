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
//! Stage 2 of the chat app (design doc section 14) adds the platform
//! layer on top of the monitor: the ST7789V2 display (display.rs +
//! font.rs) shows a splash and a status line, and the TCA8418
//! keyboard (keyboard.rs) is polled in the RX loop; typed characters
//! echo on the bottom row. The chat UI itself arrives in stage 4.
//!
//! Terminal UX: boot prints a banner and waits 5 s before initialising
//! the radio, so a terminal opened right after plugging in USB catches
//! the init logs from the top. Sending 'S' over the serial console
//! clears the screen and prints a status summary (init state, PHY,
//! counters, last frame). Receiving continues while commands are
//! handled; see `spawn_stdin_thread` and the RX loop.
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

use std::sync::mpsc::Receiver;
use std::time::Duration;

use embedded_hal_async::delay::DelayNs;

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

use jcp1_core::frame::{Frame, FLAG_ENCRYPTED, HEADER_LEN, MAGIC, MAX_FRAME_LEN};
use jcp1_core::phy as jcp_phy;

mod display;
mod font;
mod keyboard;

use display::{Cell, Display, COLS};
use keyboard::{KeyEvent, Keyboard};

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

/// Draw one 40-cell text row on the display (stage-2 smoke UI;
/// replaced by ui.rs in stage 4).
fn draw_text_row(disp: &mut Display, row: usize, text: &str, fg: u16, bg: u16) {
    let mut cells = [Cell {
        ch: b' ',
        fg,
        bg,
    }; COLS];
    for (i, b) in text.bytes().take(COLS).enumerate() {
        cells[i].ch = if (0x20..=0x7E).contains(&b) { b } else { b' ' };
    }
    if let Err(e) = disp.draw_cells(row, &cells) {
        log::warn!("display draw failed: {e:?}");
    }
}

/// Battery percentage from the ADC1/GPIO10 divider reading.
/// M5Unified's Power_Class for Cardputer ADV: ADC channel on
/// GPIO10, divider ratio 2.0, percentage =
/// clamp((mV - 3300) * 100 / (4150 - 3350), 0, 100) over the
/// battery voltage (pin mV x 2).
fn battery_percent_from_pin_mv(pin_mv: u32) -> u8 {
    let vbat = pin_mv * 2;
    (vbat.saturating_sub(3300) * 100 / 800).min(100) as u8
}

fn halt_forever() -> ! {
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

// ---- Serial console commands (status display) ----

/// How often the RX loop wakes up to poll for serial commands while no
/// packet is arriving.
const RX_CMD_POLL_MS: u32 = 100;

/// Receiver state shown by the 'S' serial command.
struct RxStatus {
    sx1262_ok: bool,
    rx_ok: u32,
    rx_decode_fail: u32,
    rx_radio_err: u32,
    /// (rssi dBm, snr dB, summary) of the most recent received packet.
    last_frame: Option<(i32, i32, String)>,
}

/// Spawn a thread that forwards bytes typed on the USB serial console
/// (stdin) into a channel, one byte at a time. In ESP-IDF v5.2.3 the
/// USB Serial/JTAG VFS read is non-blocking (it returns EWOULDBLOCK
/// when no byte is pending; see components/vfs/vfs_usb_serial_jtag.c),
/// so the thread polls with a short sleep. It never touches the radio
/// or the console output path.
fn spawn_stdin_thread() -> Receiver<u8> {
    use std::io::Read;

    let (tx, rx) = std::sync::mpsc::channel::<u8>();
    std::thread::Builder::new()
        .name("stdin".to_string())
        .stack_size(4096)
        .spawn(move || {
            let mut stdin = std::io::stdin();
            let mut buf = [0u8; 1];
            loop {
                match stdin.read(&mut buf) {
                    Ok(1) => {
                        if tx.send(buf[0]).is_err() {
                            return; // main loop gone; let the thread end
                        }
                    }
                    _ => std::thread::sleep(Duration::from_millis(25)),
                }
            }
        })
        .expect("stdin thread spawn failed");
    rx
}

fn clear_screen() {
    use std::io::Write;

    let mut out = std::io::stdout();
    let _ = out.write_all(b"\x1b[2J\x1b[H");
    let _ = out.flush();
}

/// 'S' command handler: clear the terminal and print the status summary.
fn print_status(st: &RxStatus) {
    clear_screen();
    let freq_hz = jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0);
    log::info!("===== jcp1-adv status =====");
    log::info!(
        "SX1262 init: {}",
        if st.sx1262_ok {
            "OK (continuous RX)"
        } else {
            "FAILED / not initialised"
        }
    );
    log::info!(
        "PHY: {}.{} MHz (ch {}) BW{} kHz SF{} CR 4/{} preamble {} sync 0x{:02x}",
        freq_hz / 1_000_000,
        (freq_hz % 1_000_000) / 100_000,
        jcp_phy::DEFAULT_CHANNEL,
        jcp_phy::BANDWIDTH_KHZ,
        jcp_phy::SPREADING_FACTOR,
        jcp_phy::CODING_RATE + 4,
        jcp_phy::PREAMBLE_SYMBOLS,
        jcp_phy::SYNC_WORD
    );
    log::info!("frames received (JCP decode ok): {}", st.rx_ok);
    log::info!("decode failures: {}", st.rx_decode_fail);
    log::info!("radio RX errors: {}", st.rx_radio_err);
    match &st.last_frame {
        Some((rssi, snr, summary)) => {
            log::info!("last frame: rssi={rssi} dBm snr={snr} dB {summary}")
        }
        None => log::info!("last frame: (none yet)"),
    }
    log::info!("===========================");
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    // Print the banner first, then wait, so a terminal opened right
    // after plugging in USB catches the init logs from the top.
    log::info!("jcp1-adv rx: starting in 5s, open your terminal now");
    std::thread::sleep(Duration::from_secs(5));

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
        Ok(false) => {
            // Without the expander the RF antenna switch cannot be
            // enabled (P0 stays Hi-Z), so the receiver is deaf -- yet
            // the SX1262 itself would still init over SPI and this
            // monitor would report itself healthy while receiving
            // nothing. Treat it as a startup failure and halt, like
            // an SX1262 init failure (PR #1 review).
            log::error!(
                "PI4IOE expander not found at 0x{PI4IOE_ADDR:02x}: Cap LoRa-1262 absent or not answering; \
                 the RF switch cannot be enabled and the receiver would be deaf. Halting."
            );
            halt_forever();
        }
        Err(e) => {
            log::error!(
                "PI4IOE access failed: {e:?}; the RF switch state cannot be confirmed. Halting."
            );
            halt_forever();
        }
    }
    // The internal I2C bus is handed to the TCA8418 keyboard
    // driver (same bus as the PI4IOE above; the TCA8418 is at
    // 0x34).
    let mut keyboard = match Keyboard::new(i2c) {
        Ok(k) => {
            log::info!("TCA8418 keyboard init OK");
            Some(k)
        }
        Err(e) => {
            log::error!("TCA8418 keyboard init failed: {e:?} (continuing without keyboard)");
            None
        }
    };

    // Display: dedicated SPI3 bus at 40 MHz (SCK=G36, MOSI=G35,
    // CS=G37), DC=G34, RST=G33, backlight G38 via LEDC (timer0 /
    // channel7 at 256 Hz, 8-bit -- the M5GFX values).
    let disp_spi_driver = SpiDriver::new(
        peripherals.spi3,
        pins.gpio36,
        pins.gpio35,
        None::<esp_idf_svc::hal::gpio::AnyInputPin>,
        &esp_idf_svc::hal::spi::config::DriverConfig::new(),
    )
    .expect("display SPI driver init failed");
    let disp_spi_config = SpiConfig::new()
        .baudrate(Hertz(40_000_000))
        .data_mode(embedded_hal::spi::MODE_0);
    let disp_spi = SpiDeviceDriver::new(disp_spi_driver, Some(pins.gpio37), &disp_spi_config)
        .expect("display SPI device init failed");
    let disp_dc = PinDriver::output(pins.gpio34.degrade_output()).expect("display DC pin failed");
    let disp_rst = PinDriver::output(pins.gpio33.degrade_output()).expect("display RST pin failed");
    let ledc_timer = esp_idf_svc::hal::ledc::LedcTimerDriver::new(
        peripherals.ledc.timer0,
        &esp_idf_svc::hal::ledc::config::TimerConfig::new()
            .frequency(Hertz(256))
            .resolution(esp_idf_svc::hal::ledc::Resolution::Bits8),
    )
    .expect("LEDC timer init failed");
    let mut ledc = esp_idf_svc::hal::ledc::LedcDriver::new(
        peripherals.ledc.channel7,
        ledc_timer,
        pins.gpio38,
    )
    .expect("LEDC channel init failed");
    let _ = ledc.set_duty(255);
    let mut disp = match Display::new(disp_spi, disp_dc, disp_rst, ledc) {
        Ok(d) => {
            log::info!("ST7789V2 display init OK");
            Some(d)
        }
        Err(e) => {
            log::error!("display init failed: {e:?} (continuing without display)");
            None
        }
    };

    // Battery ADC: ADC1 channel on GPIO10, calibrated, DB_11
    // attenuation (M5Unified Power_Class for Cardputer ADV).
    let batt_adc = esp_idf_svc::hal::adc::oneshot::AdcDriver::new(peripherals.adc1)
        .expect("battery ADC init failed");
    let mut batt_channel = esp_idf_svc::hal::adc::oneshot::AdcChannelDriver::new(
        &batt_adc,
        pins.gpio10,
        &esp_idf_svc::hal::adc::oneshot::config::AdcChannelConfig {
            // DB_12 is the current name for the 11 dB-class
            // attenuation on this IDF version (esp-idf-hal maps
            // the two to the same value).
            attenuation: esp_idf_svc::hal::adc::attenuation::DB_12,
            calibration: esp_idf_svc::hal::adc::oneshot::config::Calibration::Curve,
            ..Default::default()
        },
    )
    .expect("battery ADC channel init failed");
    if let Some(d) = disp.as_mut() {
        let _ = d.clear(display::BLACK);
        draw_text_row(d, 0, "JCP1 ADV chat - platform smoke", display::GREEN, display::BAR_BG);
        let mv = batt_channel.read().unwrap_or(0) as u32;
        draw_text_row(
            d,
            1,
            &format!("display OK  batt {}%  radio: serial log", battery_percent_from_pin_mv(mv)),
            display::WHITE,
            display::BLACK,
        );
        draw_text_row(d, 15, "> ", display::CYAN, display::BLACK);
    }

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
    let spi_device = SpiDeviceDriver::new(spi_driver, Some(pins.gpio5), &spi_config)
        .expect("SPI device init failed");

    let reset = PinDriver::output(pins.gpio3).expect("RST pin init failed");
    // DIO1 and BUSY must share one type for GenericSx126xInterfaceVariant
    // (its WAIT type parameter), so both are degraded to AnyInputPin.
    let dio1 =
        PinDriver::input(pins.gpio4.degrade_input(), Pull::Floating).expect("DIO1 pin init failed");
    let busy =
        PinDriver::input(pins.gpio6.degrade_input(), Pull::Floating).expect("BUSY pin init failed");

    // Serial command input ('S' = status). The thread only reads stdin
    // and forwards bytes; all handling happens in the RX loop below.
    let cmd_rx = spawn_stdin_thread();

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
        let mut lora =
            match LoRa::new(Sx126x::new(spi_device, iv, radio_config), false, StdDelay).await {
                Ok(l) => l,
                Err(e) => {
                    log::error!(
                        "SX1262 init failed: {e:?}. Halting (check Cap connection / TCXO setting)."
                    );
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
        log::info!("serial commands: 'S' = status (clear screen + summary)");

        let mut buffer = [0u8; MAX_FRAME_LEN];
        // Stage-2 keyboard echo line (bottom row of the display).
        let mut echo = String::new();
        let mut status = RxStatus {
            sx1262_ok: true,
            rx_ok: 0,
            rx_decode_fail: 0,
            rx_radio_err: 0,
            last_frame: None,
        };
        loop {
            // Drain serial commands at the top of every iteration.
            // Handling them only in the select-timeout branch below
            // starves 'S' under continuous reception: if every rx()
            // completes before the poll timeout, the timeout branch
            // never runs and queued commands are never handled
            // (PR #2 review). The Core2 firmware's loop drains first
            // in the same way.
            while let Ok(b) = cmd_rx.try_recv() {
                if b == b'S' || b == b's' {
                    print_status(&status);
                }
            }
            // Poll the keyboard FIFO and echo typed characters on
            // the display's bottom row (stage-2 smoke behaviour).
            if let Some(kb) = keyboard.as_mut() {
                let mut events = Vec::new();
                if let Err(e) = kb.poll(&mut events) {
                    log::warn!("keyboard poll failed: {e:?}");
                }
                let mut echo_changed = false;
                for ev in events {
                    match ev {
                        KeyEvent::Char(c) => {
                            log::info!("key: '{}'", c as char);
                            if echo.len() < COLS - 2 {
                                echo.push(c as char);
                                echo_changed = true;
                            }
                        }
                        KeyEvent::Backspace => {
                            log::info!("key: backspace");
                            if echo.pop().is_some() {
                                echo_changed = true;
                            }
                        }
                        KeyEvent::Enter => {
                            log::info!("key: enter (echo line: \"{echo}\")");
                            echo.clear();
                            echo_changed = true;
                        }
                        other => log::info!("key: {other:?}"),
                    }
                }
                if echo_changed {
                    if let Some(d) = disp.as_mut() {
                        draw_text_row(d, 15, &format!("> {echo}"), display::CYAN, display::BLACK);
                    }
                }
            }
            // Race the packet wait against a short timeout so serial
            // commands are polled regularly instead of only after a
            // packet arrives. The radio stays in continuous RX the
            // whole time and DIO1 is level-triggered, so a packet that
            // arrives during a poll window is picked up by the next
            // rx() call, not lost.
            // The futures live inside this block so both are dropped
            // (releasing their borrows of `lora` and `buffer`) before
            // the result is handled below.
            let rx_result = {
                let rx_fut = lora.rx(&rx_pkt_params, &mut buffer);
                let mut delay = StdDelay;
                let timeout_fut = delay.delay_ms(RX_CMD_POLL_MS);
                futures::pin_mut!(rx_fut);
                futures::pin_mut!(timeout_fut);
                match futures::future::select(rx_fut, timeout_fut).await {
                    futures::future::Either::Left((result, _)) => Some(result),
                    futures::future::Either::Right(_) => None,
                }
            };
            match rx_result {
                Some(Ok((len, pkt_status))) => {
                    let data = &buffer[..len as usize];
                    // Spec section 8: the body of a frame this monitor
                    // cannot decrypt must not be displayed -- including
                    // as a raw hex dump. A JCP frame with the
                    // ENCRYPTED flag set is logged with its header
                    // only and the body redacted (PR #1 review,
                    // follow-up round).
                    let encrypted = data.len() >= HEADER_LEN
                        && data[0] == MAGIC[0]
                        && data[1] == MAGIC[1]
                        && data[3] & FLAG_ENCRYPTED != 0;
                    if encrypted {
                        log::info!(
                            "RX len={} rssi={} dBm snr={} dB raw=[{} <encrypted body redacted>]",
                            len,
                            pkt_status.rssi,
                            pkt_status.snr,
                            hex_dump(&data[..HEADER_LEN])
                        );
                    } else {
                        log::info!(
                            "RX len={} rssi={} dBm snr={} dB raw=[{}]",
                            len,
                            pkt_status.rssi,
                            pkt_status.snr,
                            hex_dump(data)
                        );
                    }
                    let mut summary = format!("len={len} (JCP decode failed)");
                    match Frame::decode(data) {
                        Ok(f) => {
                            status.rx_ok += 1;
                            if f.flags & FLAG_ENCRYPTED != 0 {
                                // Spec section 8: a frame that cannot
                                // be decrypted must not have its body
                                // displayed -- only the fact of the
                                // reception is reported. This M1
                                // monitor has no key and no decryption
                                // path (encryption is milestone M4),
                                // so every encrypted frame falls in
                                // that category; never run the
                                // ciphertext through the payload dump
                                // (PR #1 review).
                                summary = format!(
                                    "type={:?} src={} dst={} seq={} flags=0x{:02x} (encrypted frame; payload not displayed)",
                                    f.frame_type, f.src, f.dst, f.seq, f.flags
                                );
                                log::info!(
                                    "JCP encrypted frame (#{}) {summary} -- undecryptable in this monitor (no key; spec section 8)",
                                    status.rx_ok
                                );
                            } else {
                                summary = format!(
                                    "type={:?} src={} dst={} seq={} flags=0x{:02x} payload=\"{}\"",
                                    f.frame_type,
                                    f.src,
                                    f.dst,
                                    f.seq,
                                    f.flags,
                                    ascii_dump(f.payload)
                                );
                                log::info!("JCP ok (#{}) {summary}", status.rx_ok);
                            }
                        }
                        Err(e) => {
                            status.rx_decode_fail += 1;
                            log::warn!(
                                "JCP decode FAILED (#{}) err={e:?} (not a JCP frame or corrupt)",
                                status.rx_decode_fail
                            );
                        }
                    }
                    status.last_frame = Some((
                        i32::from(pkt_status.rssi),
                        i32::from(pkt_status.snr),
                        summary,
                    ));
                    if let Some(d) = disp.as_mut() {
                        let mv = batt_channel.read().unwrap_or(0) as u32;
                        draw_text_row(
                            d,
                            0,
                            &format!(
                                "RX ok {} fail {} batt {}%",
                                status.rx_ok,
                                status.rx_decode_fail,
                                battery_percent_from_pin_mv(mv)
                            ),
                            display::GREEN,
                            display::BAR_BG,
                        );
                    }
                }
                Some(Err(e)) => {
                    status.rx_radio_err += 1;
                    log::error!("radio RX error (#{}): {e:?}", status.rx_radio_err);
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
                None => {
                    // Timeout: commands were already drained at the
                    // top of this iteration; nothing else to do.
                }
            }
        }
    });
}
