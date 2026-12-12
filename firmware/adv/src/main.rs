//! JCP chat app for Cardputer ADV + Cap LoRa-1262 (design doc:
//! spec/ADV-APP-DESIGN.md).
//!
//! Single async loop: serial console (line commands + the
//! single-key 'S' status), TCA8418 keyboard, SX1262 continuous
//! RX, and the chat core in chat.rs. Every transmission goes
//! through radio::Radio::gated_tx -- there is no other TX call
//! site. Nothing is transmitted at boot.
//!
//! Radio parameters come ONLY from jcp1-core (see radio.rs).
//! Pin mapping and the PI4IOE RF-switch sequence are inherited
//! from the M1 monitor (M5Stack official tutorial + M5Unified):
//!   LoRa SPI2 (shared with microSD): NSS=G5, MOSI=G14, MISO=G39,
//!   SCK=G40; IRQ (DIO1)=G4, RST=G3, BUSY=G6. The Cap's RF
//!   antenna switch is PI4IOE P0 on the internal I2C bus
//!   (SDA=G8, SCL=G9, expander at 0x43); if the expander is
//!   absent the receiver would be deaf, so boot halts (PR #1
//!   review behaviour, kept).
//!   Display SPI3: SCK=G36, MOSI=G35, CS=G37, DC=G34, RST=G33,
//!   backlight=G38. Keyboard TCA8418 at I2C 0x34 (same bus).

use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::spi::{config::Config as SpiConfig, SpiDeviceDriver, SpiDriver};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::hal::ledc::{LedcDriver, LedcTimerDriver};
use esp_idf_svc::nvs::{EspNvs, NvsDefault};
use esp_idf_svc::sys::EspError;

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::LoRa;

use jcp1_core::frame::MAX_FRAME_LEN;
use jcp1_core::gate::{self, Budget};
use jcp1_core::phy as jcp_phy;

mod display;
mod font;
mod keyboard;
mod radio;
mod store;
mod ui;

use jcp1_chat::{Action, Chat, Outgoing};
use store::{LoadedState, Store};
use display::Display;
use keyboard::Keyboard;
use radio::{Radio, SharedSpi, StdDelay, TxOutcome};
use ui::{Ui, UiAction};

// ---- PI4IOE5V6408 (Cap LoRa-1262 RF antenna switch enable) ----

const PI4IOE_ADDR: u8 = 0x43;
const REG_DEVICE_ID: u8 = 0x01;
const REG_DIRECTION: u8 = 0x03;
const REG_HIGH_IMPEDANCE: u8 = 0x07;
const REG_OUTPUT: u8 = 0x05;
const RF_SWITCH_PIN: u8 = 0x01; // P0

/// I2C timeout in FreeRTOS ticks (1000 Hz tick in this build).
const I2C_TIMEOUT_TICKS: u32 = 1000;

fn pi4ioe_rmw(i2c: &mut I2cDriver, reg: u8, set: bool, mask: u8) -> Result<(), EspError> {
    let mut cur = [0u8; 1];
    i2c.write_read(PI4IOE_ADDR, &[reg], &mut cur, I2C_TIMEOUT_TICKS)?;
    let next = if set { cur[0] | mask } else { cur[0] & !mask };
    i2c.write(PI4IOE_ADDR, &[reg, next], I2C_TIMEOUT_TICKS)?;
    Ok(())
}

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
    pi4ioe_rmw(i2c, REG_DIRECTION, true, RF_SWITCH_PIN)?;
    pi4ioe_rmw(i2c, REG_HIGH_IMPEDANCE, false, RF_SWITCH_PIN)?;
    pi4ioe_rmw(i2c, REG_OUTPUT, true, RF_SWITCH_PIN)?;
    Ok(true)
}

// ---- Small helpers ----

fn halt_forever() -> ! {
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

fn now_ms(boot: Instant) -> u64 {
    boot.elapsed().as_millis() as u64
}

/// Battery percentage from the ADC1/GPIO10 divider reading
/// (M5Unified Power_Class for Cardputer ADV: ratio 2.0,
/// percent = clamp((mV - 3300) * 100 / (4150 - 3350), 0, 100)
/// over the battery voltage = pin mV x 2).
fn battery_percent_from_pin_mv(pin_mv: u32) -> u8 {
    let vbat = pin_mv * 2;
    (vbat.saturating_sub(3300) * 100 / 800).min(100) as u8
}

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
                            return;
                        }
                    }
                    _ => std::thread::sleep(Duration::from_millis(25)),
                }
            }
        })
        .map_err(|e| log::error!("stdin thread spawn failed: {e:?} (serial input disabled)"))
        .ok();
    rx
}

fn clear_screen() {
    use std::io::Write;

    let mut out = std::io::stdout();
    let _ = out.write_all(b"\x1b[2J\x1b[H");
    let _ = out.flush();
}

// ---- Airtime budget NVS (ported from the Core2 firmware) ----

/// Where the running budget came from at boot; shown by status.
#[derive(Clone, Copy)]
enum BudgetOrigin {
    Restored,
    Fresh,
    CorruptFallback,
    NvsUnavailable,
}

impl BudgetOrigin {
    fn describe(self) -> &'static str {
        match self {
            BudgetOrigin::Restored => "restored from NVS (re-anchored at boot)",
            BudgetOrigin::Fresh => "fresh (no saved state)",
            BudgetOrigin::CorruptFallback => {
                "saved state unreadable -- full allowance treated as consumed for 1 h (fail-safe)"
            }
            BudgetOrigin::NvsUnavailable => "NVS unavailable -- in-RAM only this boot",
        }
    }
}

/// Restore the budget before any transmission is possible.
/// Fail-safe: a saved blob that cannot be read or parsed counts
/// as fully consumed for one hour -- saved usage must never be
/// assumed to be zero.
fn restore_budget(nvs: Option<&EspNvs<NvsDefault>>, now: u64) -> (Budget, BudgetOrigin) {
    let Some(nvs) = nvs else {
        // Fail closed: without the persistent ledger, every
        // reboot would silently reset the certified cumulative
        // airtime accounting (720 s/h, 360 s/h/channel), and the
        // funnel could not save it either. TX stays blocked
        // (Budget::exhausted) while RX and the UI keep working --
        // the same fail-safe as a corrupt saved ledger.
        log::error!("airtime budget: NVS unavailable; fail-safe: TX blocked (budget treated as exhausted) until NVS works");
        return (Budget::exhausted(now), BudgetOrigin::NvsUnavailable);
    };
    let mut buf = [0u8; gate::BUDGET_SNAPSHOT_LEN];
    match nvs.get_blob(radio::BUDGET_NVS_KEY, &mut buf) {
        Ok(Some(bytes)) => match Budget::restore(bytes, now) {
            Ok(b) => {
                log::info!(
                    "airtime budget: restored from NVS ({} ms used in the current window, re-anchored at boot)",
                    b.used_total_ms(now)
                );
                (b, BudgetOrigin::Restored)
            }
            Err(e) => {
                log::error!("airtime budget: saved state unreadable ({e:?}); fail-safe: full allowance treated as consumed for one hour");
                (Budget::exhausted(now), BudgetOrigin::CorruptFallback)
            }
        },
        Ok(None) => {
            log::info!("airtime budget: no saved state (fresh budget)");
            (Budget::new(), BudgetOrigin::Fresh)
        }
        Err(e) => {
            log::error!("airtime budget: NVS read failed ({e:?}); fail-safe: full allowance treated as consumed for one hour");
            (Budget::exhausted(now), BudgetOrigin::CorruptFallback)
        }
    }
}

// ---- Status / TX plumbing ----

fn print_status(chat: &Chat, radio: &Radio, origin: BudgetOrigin, boot: Instant) {
    clear_screen();
    let now = now_ms(boot);
    log::info!("===== jcp1-adv chat status =====");
    for line in chat.status_lines(now) {
        log::info!("{line}");
    }
    log::info!(
        "airtime budget: {} -- {} ms used in the current rolling-hour window",
        origin.describe(),
        radio.budget().used_total_ms(now)
    );
    log::info!("================================");
}

/// Map a TX outcome to the status-bar notice text (design
/// section 5), if any.
fn outcome_notice(outcome: TxOutcome) -> Option<&'static str> {
    match outcome {
        TxOutcome::Sent { .. } => None,
        TxOutcome::TooLong { .. } => Some("too long"),
        TxOutcome::BudgetExceeded => Some("tx budget exhausted"),
        TxOutcome::ChannelBusy | TxOutcome::MeasurementFailed => Some("busy, not sent"),
        TxOutcome::RadioError => Some("tx error"),
        TxOutcome::Disabled => Some("TX disabled in this build"),
        TxOutcome::PersistenceFailed => Some("tx blocked: storage error"),
        TxOutcome::KeyFault => Some("key error: re-set the key"),
        TxOutcome::KeyPending => Some("key: wait, not sent"),
    }
}

/// Send one outgoing frame through the funnel and report the
/// outcome back to the chat core. The ONLY gated_tx call site.
async fn send_outgoing(
    radio: &mut Radio,
    chat: &mut Chat,
    out: &Outgoing,
    boot: Instant,
    store: Option<&Store>,
) -> TxOutcome {
    let frame = chat.stamp(out);
    // Key derivation in progress: fail closed until it finishes.
    // Checked first: re-entering a passphrase is also how a key
    // fault is repaired, and the user should see "wait" then.
    if chat.kdf_percent().is_some() {
        log::warn!("TX blocked: group key still being derived");
        return TxOutcome::KeyPending;
    }
    // Key fault (cfg claims a key, the blob is unavailable):
    // fail closed -- never fall back to silent plaintext.
    if chat.key_fault() {
        log::error!("TX blocked: group key state inconsistent (re-set or clear the key)");
        return TxOutcome::KeyFault;
    }
    // Seq discipline (design section 8): persist the high-water
    // mark BEFORE the attempt, and block the transmission if
    // the write fails -- a frame emitted without a durable
    // high-water mark could have its (Src, Seq)/nonce reused
    // after a reboot. Seq values are allocated at compose time
    // (a frame must carry its Seq to be encoded and encrypted);
    // persisting before any of them can reach the air means a
    // reboot can never rewind into reuse -- at worst there are
    // gaps, which are harmless.
    if let Some(st) = store {
        if !st.save_seq(chat.seq_counter()) {
            log::error!("TX blocked: Seq persistence failed (fail-closed)");
            return TxOutcome::PersistenceFailed;
        }
    }
    let outcome = radio.gated_tx(now_ms(boot), &frame, chat.key()).await;
    let sent = matches!(outcome, TxOutcome::Sent { .. });
    match outcome {
        TxOutcome::Sent { toa_ms } => log::info!(
            "TX {:?} -> {} seq={} ({} B, ToA {} ms)",
            out.frame_type,
            out.dst,
            out.seq,
            out.payload.len(),
            toa_ms
        ),
        TxOutcome::TooLong { toa_ms } => {
            log::warn!("TX refused: ToA {toa_ms} ms exceeds the limit")
        }
        TxOutcome::BudgetExceeded => log::warn!("TX refused: airtime budget exhausted"),
        TxOutcome::ChannelBusy => log::info!("TX skipped: channel busy"),
        TxOutcome::MeasurementFailed => log::warn!("TX skipped: LBT measurement failed"),
        TxOutcome::RadioError => log::error!("TX failed: radio error"),
        TxOutcome::Disabled => {
            log::warn!("TX disabled in this build (no tx-enabled feature)")
        }
        TxOutcome::PersistenceFailed => {
            log::error!("TX blocked: persistence failure (fail-closed)")
        }
        TxOutcome::KeyFault => {
            log::error!("TX blocked: group key fault (re-set or clear the key)")
        }
        TxOutcome::KeyPending => {}
    }
    chat.note_tx_result(out, sent, now_ms(boot));
    outcome
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let boot = Instant::now();

    log::info!("jcp1-adv chat: starting in 5s, open your terminal now");
    std::thread::sleep(Duration::from_secs(5));

    let freq_hz = jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0);
    log::info!(
        "jcp1-adv chat app (design: spec/ADV-APP-DESIGN.md); PHY ch={} freq={} Hz BW={} kHz SF{} CR=4/{} preamble={} sync=0x{:02x}",
        jcp_phy::DEFAULT_CHANNEL,
        freq_hz,
        jcp_phy::BANDWIDTH_KHZ,
        jcp_phy::SPREADING_FACTOR,
        jcp_phy::CODING_RATE + 4,
        jcp_phy::PREAMBLE_SYMBOLS,
        jcp_phy::SYNC_WORD
    );

    let peripherals = Peripherals::take().expect("peripherals already taken");
    let pins = peripherals.pins;

    // Internal I2C bus (SDA=G8, SCL=G9): PI4IOE on the Cap, then
    // the TCA8418 keyboard owns the driver.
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
            log::error!(
                "PI4IOE expander not found at 0x{PI4IOE_ADDR:02x}: Cap LoRa-1262 absent or not answering; \
                 the RF switch cannot be enabled and the receiver would be deaf. Halting."
            );
            halt_forever();
        }
        Err(e) => {
            log::error!("PI4IOE access failed: {e:?}; the RF switch state cannot be confirmed. Halting.");
            halt_forever();
        }
    }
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

    // Display (SPI3 @ 40 MHz) + backlight LEDC (256 Hz, 8-bit).
    // Optional hardware: any failure here logs and the app runs
    // headless on the serial console (design section 2.4 class).
    let mut disp = (|| -> Result<Display, EspError> {
        let disp_spi_driver = SpiDriver::new(
            peripherals.spi3,
            pins.gpio36,
            pins.gpio35,
            None::<esp_idf_svc::hal::gpio::AnyInputPin>,
            &esp_idf_svc::hal::spi::config::DriverConfig::new(),
        )?;
        let disp_spi_config = SpiConfig::new()
            .baudrate(Hertz(40_000_000))
            .data_mode(embedded_hal::spi::MODE_0);
        let disp_spi = SpiDeviceDriver::new(disp_spi_driver, Some(pins.gpio37), &disp_spi_config)?;
        let disp_dc = PinDriver::output(pins.gpio34.degrade_output())?;
        let disp_rst = PinDriver::output(pins.gpio33.degrade_output())?;
        let ledc_timer = LedcTimerDriver::new(
            peripherals.ledc.timer0,
            &esp_idf_svc::hal::ledc::config::TimerConfig::new()
                .frequency(Hertz(256))
                .resolution(esp_idf_svc::hal::ledc::Resolution::Bits8),
        )?;
        let mut ledc = LedcDriver::new(peripherals.ledc.channel7, ledc_timer, pins.gpio38)?;
        let _ = ledc.set_duty(255);
        Display::new(disp_spi, disp_dc, disp_rst, ledc)
    })()
    .map(|d| {
        log::info!("ST7789V2 display init OK");
        d
    })
    .map_err(|e| log::error!("display init failed: {e:?} (continuing without display)"))
    .ok();

    // Battery ADC (ADC1 / GPIO10, calibrated, DB_12 attenuation --
    // the current name for the 11 dB class on this IDF). Cosmetic
    // only (design section 2.4): failure logs and the status bar
    // shows B--% instead of crashing the app.
    let batt_adc = esp_idf_svc::hal::adc::oneshot::AdcDriver::new(peripherals.adc1);
    let mut batt_channel = match &batt_adc {
        Ok(adc) => esp_idf_svc::hal::adc::oneshot::AdcChannelDriver::new(
            adc,
            pins.gpio10,
            &esp_idf_svc::hal::adc::oneshot::config::AdcChannelConfig {
                attenuation: esp_idf_svc::hal::adc::attenuation::DB_12,
                calibration: esp_idf_svc::hal::adc::oneshot::config::Calibration::Curve,
                ..Default::default()
            },
        )
        .map(|ch| {
            log::info!("battery ADC init OK");
            ch
        })
        .map_err(|e| {
            log::error!("battery ADC channel init failed: {e:?} (continuing without battery %)")
        })
        .ok(),
        Err(e) => {
            log::error!("battery ADC init failed: {e:?} (continuing without battery %)");
            None
        }
    };
    if let Some(d) = disp.as_mut() {
        let _ = d.clear(display::BLACK);
    }

    // LoRa SPI2 bus shared with microSD: SCK=G40, MOSI=G14,
    // MISO=G39, NSS=G5. The device is shared between lora-phy and
    // the raw LBT path (radio::SharedSpi).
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
    let shared_spi = SharedSpi::new(spi_device);
    let raw_spi = shared_spi.clone();

    let reset = PinDriver::output(pins.gpio3).expect("RST pin init failed");
    // DIO1 and BUSY share one type in GenericSx126xInterfaceVariant.
    let dio1 =
        PinDriver::input(pins.gpio4.degrade_input(), Pull::Floating).expect("DIO1 pin init failed");
    let busy =
        PinDriver::input(pins.gpio6.degrade_input(), Pull::Floating).expect("BUSY pin init failed");

    let mut store = Store::open();

    let cmd_rx = spawn_stdin_thread();

    // Box::pin is load-bearing: the future carries ~12 KB of
    // state (Chat + Ui + Radio/Budget + book). Passed by value,
    // main (14 KB frame) + block_on (13.5 KB) + run_executor
    // (11.9 KB) nested frames overflowed the 32 KB main-task
    // stack deterministically at boot (InstrFetchProhibited,
    // PC=0x10; hardware acceptance 2026-12-11). On the heap the
    // executor frames shrink to a pointer. The main stack is
    // also raised to 64 KB in sdkconfig.defaults for margin.
    futures::executor::block_on(Box::pin(async move {
        let iv = GenericSx126xInterfaceVariant::new(reset, dio1, busy, None, None)
            .expect("interface variant init failed");
        let radio_config = sx126x::Config {
            chip: Sx1262,
            // M5Stack official sample: RadioLib begin(..., tcxoVoltage
            // = 3.0, useRegulatorLDO = true).
            tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl3V0),
            use_dcdc: false,
            rx_boost: false,
        };
        // is_public_network = false -> private sync word 0x12.
        let lora = match LoRa::new(Sx126x::new(shared_spi, iv, radio_config), false, StdDelay).await
        {
            Ok(l) => l,
            Err(e) => {
                log::error!("SX1262 init failed: {e:?}. Halting (check Cap connection / TCXO setting).");
                halt_forever();
            }
        };
        log::info!("SX1262 init OK");

        // Budget ledger: restore before any TX is possible.
        let budget_nvs = store.as_ref().and_then(|st| st.budget_nvs());
        let (budget, budget_origin) = restore_budget(budget_nvs.as_ref(), now_ms(boot));

        // Persisted identity/book/seq (design section 8), or the
        // section-8 defaults when there is no store.
        let loaded = match &store {
            Some(st) => st.load(jcp_phy::DEFAULT_CHANNEL),
            None => LoadedState::defaults(
                jcp_phy::DEFAULT_CHANNEL,
                unsafe { esp_idf_svc::sys::esp_random() },
            ),
        };
        if loaded.seq_random_fallback {
            log::info!("seq: saved state unreadable; starting from a random Seq (fail-safe)");
        }
        let mut radio = match Radio::new(lora, raw_spi, loaded.channel, budget, boot).await {
            Ok(r) => r,
            Err(e) => {
                log::error!("radio init failed: {e:?}. Halting.");
                halt_forever();
            }
        };
        if let Some(nvs) = budget_nvs {
            radio.attach_budget_nvs(nvs);
        }
        log::info!("continuous receive started on ch {}", radio.channel());
        // Boot-path stack evidence (see Box::pin note in main):
        // minimum free main-task stack so far, in bytes on this
        // port (StackType_t is u8).
        log::info!(
            "main task stack high-water free: {} bytes",
            unsafe { esp_idf_svc::sys::uxTaskGetStackHighWaterMark(core::ptr::null_mut()) }
        );

        let mut chat = Chat::new(loaded.id, loaded.channel, loaded.seq, hw_random);
        chat.restore_identity(
            loaded.id,
            loaded.nickname,
            loaded.channel,
            loaded.key,
            loaded.seq,
        );
        chat.restore_book(loaded.book);
        if loaded.key_unavailable {
            chat.set_key_fault();
            log::error!(
                "group key fault: config says a key is set but the key blob is unavailable; TX is blocked until the key is re-set or cleared"
            );
        }
        log::info!(
            "identity: #{} \"{}\" ch {} key {}",
            chat.id(),
            String::from_utf8_lossy(chat.nickname()),
            chat.channel(),
            if chat.key_set() { "set" } else { "not set" }
        );
        log::info!("serial commands: 'S' = status; lines: help for the command list");

        let mut ui = Ui::new();
        let mut batt_pct: Option<u8> = None;
        let mut batt_last_read = Instant::now() - Duration::from_secs(2);
        let mut rx_buf = [0u8; MAX_FRAME_LEN];
        let mut line_buf: Vec<u8> = Vec::new();
        loop {
            let now = now_ms(boot);
            // --- Serial input: bytes -> lines; 'S' alone is the
            // instant status key (kept from the M1 monitor).
            while let Ok(b) = cmd_rx.try_recv() {
                if b == b'S' && line_buf.is_empty() {
                    print_status(&chat, &radio, budget_origin, boot);
                } else if b == b'\n' || b == b'\r' {
                    if !line_buf.is_empty() {
                        let line = String::from_utf8_lossy(&line_buf).into_owned();
                        line_buf.clear();
                        let res = chat.handle_command(&line, now_ms(boot));
                        for reply in &res.replies {
                            log::info!("{reply}");
                        }
                        match res.action {
                            Some(Action::SetChannel(ch)) => {
                                match radio.set_channel(ch).await {
                                    Ok(()) => {
                                        chat.set_channel(ch);
                                        log::info!("radio now on ch {ch}");
                                        if let Some(st) = &store {
                                            st.save_config(&chat);
                                        }
                                    }
                                    Err(e) => log::error!("channel change failed: {e:?}"),
                                }
                            }
                            Some(Action::ShowStatus) => {
                                print_status(&chat, &radio, budget_origin, boot)
                            }
                            Some(Action::Persist) => {
                                if let Some(st) = &store {
                                    st.save_config(&chat);
                                }
                            }
                            None => {}
                        }
                        if let Some(out) = &res.send {
                            let outcome =
                                send_outgoing(&mut radio, &mut chat, out, boot, store.as_ref()).await;
                            if let Some(n) = outcome_notice(outcome) {
                                ui.set_notice(n, now_ms(boot));
                            }
                        }
                    }
                } else if b == 0x08 || b == 0x7F {
                    line_buf.pop();
                } else if (0x20..=0x7E).contains(&b) && line_buf.len() < 160 {
                    line_buf.push(b);
                }
            }
            // --- Keyboard -> UI.
            if let Some(kb) = keyboard.as_mut() {
                let mut events = Vec::new();
                if let Err(e) = kb.poll(&mut events) {
                    log::warn!("keyboard poll failed: {e:?}");
                }
                for ev in events {
                    match ui.handle_key(ev, &mut chat, now_ms(boot)) {
                        UiAction::Send(out) => {
                            let outcome =
                                send_outgoing(&mut radio, &mut chat, &out, boot, store.as_ref()).await;
                            if let Some(n) = outcome_notice(outcome) {
                                ui.set_notice(n, now_ms(boot));
                            }
                        }
                        UiAction::Chat(Action::SetChannel(ch)) => {
                            match radio.set_channel(ch).await {
                                Ok(()) => {
                                    chat.set_channel(ch);
                                    log::info!("radio now on ch {ch}");
                                    if let Some(st) = &store {
                                        st.save_config(&chat);
                                    }
                                }
                                Err(e) => log::error!("channel change failed: {e:?}"),
                            }
                        }
                        UiAction::Chat(Action::Persist) => {
                            if let Some(st) = &store {
                                st.save_config(&chat);
                            }
                        }
                        UiAction::Chat(Action::ShowStatus) | UiAction::None => {}
                    }
                }
            }
            // --- Group-key derivation, one slice per loop pass so
            // the idle task keeps running (task watchdog).
            if chat.kdf_step() {
                log::info!("group key set (derived; passphrase not stored)");
                ui.set_notice("key set", now_ms(boot));
                if let Some(st) = &store {
                    st.save_config(&chat);
                }
            }
            // --- Chat timers (DM retry / failure, PING timeout).
            let mut tick_lines = Vec::new();
            if let Some(out) = chat.tick(now, &mut tick_lines) {
                let outcome = send_outgoing(&mut radio, &mut chat, &out, boot, store.as_ref()).await;
                if let Some(n) = outcome_notice(outcome) {
                    ui.set_notice(n, now_ms(boot));
                }
            }
            for line in &tick_lines {
                log::info!("{line}");
            }
            if chat.take_dm_failure() {
                ui.set_notice("no ack", now_ms(boot));
            }
            // --- Radio RX.
            match radio.rx_poll(&mut rx_buf).await {
                Some(Ok((len, pkt_status))) => {
                    let data = &rx_buf[..len as usize];
                    let (lines, respond) =
                        chat.handle_rx(data, pkt_status.rssi, pkt_status.snr, now_ms(boot));
                    for line in &lines {
                        log::info!("{line}");
                    }
                    if let Some(out) = respond {
                        let outcome = send_outgoing(&mut radio, &mut chat, &out, boot, store.as_ref()).await;
                        if let Some(n) = outcome_notice(outcome) {
                            ui.set_notice(n, now_ms(boot));
                        }
                    }
                }
                Some(Err(e)) => {
                    log::error!("radio RX error: {e:?}");
                    radio.rearm_rx().await;
                }
                None => {}
            }
            // --- Address-book persistence (rate-limited).
            let (book_dirty, book_nick_changed) = chat.book_flags();
            if let Some(st) = store.as_mut() {
                if st.maybe_save_book(&chat, book_dirty, book_nick_changed, now_ms(boot)) {
                    chat.clear_book_flags();
                }
            }
            // --- UI render (dirty rows only) + battery at 1 Hz.
            if batt_last_read.elapsed() >= Duration::from_secs(1) {
                batt_last_read = Instant::now();
                batt_pct = batt_channel
                    .as_mut()
                    .and_then(|ch| ch.read().ok())
                    .map(|mv| battery_percent_from_pin_mv(mv as u32));
            }
            if let Some(d) = disp.as_mut() {
                ui.render(
                    d,
                    &chat,
                    radio.budget().used_total_ms(now_ms(boot)),
                    batt_pct,
                    now_ms(boot),
                );
            }
        }
    }));
}

/// ESP32-S3 hardware RNG, handed to the shared chat core.
fn hw_random() -> u32 {
    unsafe { esp_idf_svc::sys::esp_random() }
}
