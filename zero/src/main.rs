//! JCP chat for Cardputer Zero + Cap LoRa-1262 (stage 2:
//! receive-only, minimal screen).
//!
//! Started from the APPLaunch launcher (or over SSH for
//! development). Shows a status row and the chat log on the LCD;
//! Esc quits. Commands from stdin use the shared jcp1-chat set
//! (status / id / name / ch / key / peers ...) -- a debug
//! fallback only; the on-device editor comes in a later stage.

mod font;
mod hw;
mod radio;
mod screen;

use std::io::{BufRead, Write};
use std::sync::mpsc;
use std::time::Instant;

use jcp1_chat::{Action, Chat, Outgoing};
use jcp1_core::frame::MAX_FRAME_LEN;
use jcp1_core::phy as jcp_phy;

use screen::{Screen, BLACK, COLS, CYAN, ROWS, STATUS_BG, WHITE};

/// Default identity until the settings stage: ID 3 / "zero" keeps
/// clear of the ADV (1) and the Core2 bench peer (2).
const DEFAULT_ID: u8 = 3;
const DEFAULT_NICK: &str = "zero";

/// Logs to stderr and appends to `zero.log` next to the binary
/// (the launcher gives the app no console).
struct Logger(Instant, Option<std::sync::Mutex<std::fs::File>>);

impl log::Log for Logger {
    fn enabled(&self, m: &log::Metadata) -> bool {
        m.level() <= log::Level::Info
    }
    fn log(&self, r: &log::Record) {
        if self.enabled(r.metadata()) {
            let t = self.0.elapsed();
            let line = format!("[{:>6}.{:03}] {:<5} {}", t.as_secs(), t.subsec_millis(), r.level(), r.args());
            // Not eprintln!: it panics when stderr is closed (launcher start).
            let _ = writeln!(std::io::stderr(), "{line}");
            if let Some(f) = &self.1 {
                if let Ok(mut f) = f.lock() {
                    let _ = writeln!(f, "{line}");
                }
            }
        }
    }
    fn flush(&self) {}
}

/// OS randomness (initial Seq = GCM nonce half, DM jitter). Never
/// returns a partial or zero-filled value: a failure stops the app
/// (fail closed) rather than risk a predictable Seq.
fn os_random() -> u32 {
    let mut b = [0u8; 4];
    let mut got = 0;
    while got < b.len() {
        let r = unsafe { libc::getrandom(b[got..].as_mut_ptr().cast(), b.len() - got, 0) };
        if r < 0 {
            let e = std::io::Error::last_os_error();
            if e.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            panic!("getrandom failed ({e}); refusing to run without a random Seq");
        }
        got += r as usize;
    }
    u32::from_ne_bytes(b)
}

fn main() {
    let boot = Instant::now();
    let file = std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|d| d.join("zero.log")))
        .and_then(|p| std::fs::OpenOptions::new().create(true).append(true).open(p).ok())
        .map(std::sync::Mutex::new);
    log::set_boxed_logger(Box::new(Logger(boot, file))).ok();
    log::set_max_level(log::LevelFilter::Info);
    log::info!("jcp1-zero {} (RX only: no transmission path in this build)", env!("CARGO_PKG_VERSION"));
    if let Err(msg) = futures::executor::block_on(run(boot)) {
        log::error!("{msg}");
        // shortcut: keep the error row readable before the launcher redraws; an Esc-to-dismiss needs the keyboard thread up first.
        std::thread::sleep(std::time::Duration::from_secs(10));
        std::process::exit(1);
    }
}

async fn run(boot: Instant) -> Result<(), String> {
    let fb_path = std::env::var("APPLAUNCH_LINUX_FBDEV_DEVICE").unwrap_or_else(|_| "/dev/fb0".into());
    let mut scr = Screen::open(&fb_path).map_err(|e| format!("open {fb_path}: {e}"))?;
    scr.clear().map_err(|e| format!("screen: {e}"))?;
    scr.row(0, "JCP zero: starting radio...", WHITE, STATUS_BG).ok();

    let id = hw::cap_power_on().map_err(|e| fail(&mut scr, format!("Cap power / RF switch: {e}")))?;
    log::info!("Cap 5V on; PI4IOE id 0x{id:02x}, RF switch enabled");
    let lines = hw::request_lines().map_err(|e| fail(&mut scr, format!("GPIO: {e}")))?;
    let spi = hw::Spi::open().map_err(|e| fail(&mut scr, format!("SPI: {e}")))?;
    let channel = jcp_phy::DEFAULT_CHANNEL;
    let mut radio = radio::Radio::new(
        spi,
        hw::Line::new(&lines, hw::PIN_RESET),
        hw::Line::new(&lines, hw::PIN_DIO1),
        hw::Line::new(&lines, hw::PIN_BUSY),
        hw::Line::new(&lines, hw::PIN_DIO1),
        hw::Line::new(&lines, hw::PIN_BUSY),
        channel,
    )
    .await
    .map_err(|e| fail(&mut scr, format!("SX1262 init: {e:?}")))?;
    log::info!("SX1262 init OK; continuous RX on CH{channel}");

    let mut chat = Chat::new(DEFAULT_ID, channel, os_random(), os_random);
    chat.set_nickname(DEFAULT_NICK);

    let (key_tx, key_rx) = mpsc::channel();
    if let Err(e) = hw::spawn_keyboard(key_tx) {
        log::warn!("keyboard unavailable ({e}); quit with Ctrl-C");
    }
    let (cmd_tx, cmd_rx) = mpsc::channel::<String>();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if cmd_tx.send(line).is_err() {
                break;
            }
        }
    });

    let mut buf = [0u8; MAX_FRAME_LEN];
    loop {
        let now_ms = boot.elapsed().as_millis() as u64;
        if key_rx.try_iter().any(|k| k == hw::KEY_ESC) {
            log::info!("Esc: exiting");
            break;
        }
        for line in cmd_rx.try_iter() {
            let r = chat.handle_command(line.trim(), now_ms);
            r.replies.iter().for_each(|l| log::info!("{l}"));
            if let Some(out) = r.send {
                tx_disabled(&out);
            }
            match r.action {
                Some(Action::SetChannel(ch)) => match radio.set_channel(ch).await {
                    Ok(()) => {
                        chat.set_channel(ch);
                        log::info!("radio on CH{ch}");
                    }
                    Err(e) => log::error!("set channel failed: {e:?}"),
                },
                Some(Action::ShowStatus) => {
                    chat.status_lines(now_ms).iter().for_each(|l| log::info!("{l}"));
                    log::info!("radio: CH{} RX only", radio.channel());
                }
                Some(Action::Persist) => log::info!("(settings are not persisted yet in this stage)"),
                None => {}
            }
        }
        if chat.kdf_step() {
            log::info!("group key set");
        }
        let mut tick_lines = Vec::new();
        if let Some(out) = chat.tick(now_ms, &mut tick_lines) {
            tx_disabled(&out);
        }
        tick_lines.iter().for_each(|l| log::info!("{l}"));

        match radio.rx_poll(&mut buf).await {
            None => {}
            Some(Ok(f)) => {
                let raw = &buf[..usize::from(f.len)];
                log::info!("RX len={} rssi={} snr={}", f.len, f.rssi, f.snr);
                let (lines, resp) = chat.handle_rx(raw, f.rssi, f.snr, now_ms);
                lines.iter().for_each(|l| log::info!("{l}"));
                if let Some(out) = resp {
                    tx_disabled(&out);
                }
            }
            Some(Err(e)) => {
                log::warn!("RX error: {e}");
                radio.rearm_rx().await;
            }
        }
        draw(&mut scr, &chat, radio.channel());
    }
    scr.clear().ok();
    Ok(())
}

fn tx_disabled(out: &Outgoing) {
    log::warn!("TX disabled in this build: {:?} -> {} not sent", out.frame_type, out.dst);
}

/// Show a fatal error on the LCD too (the launcher has no console).
fn fail(scr: &mut Screen, msg: String) -> String {
    for (i, row) in screen::wrap(&msg).iter().take(ROWS - 1).enumerate() {
        scr.row(i + 1, row, WHITE, BLACK).ok();
    }
    scr.row(0, "JCP zero: ERROR (Esc/power to exit)", WHITE, 0xA000).ok();
    msg
}

fn draw(scr: &mut Screen, chat: &Chat, channel: u8) {
    let freq = jcp_phy::channel_freq_hz(channel).unwrap_or(0);
    let rssi = chat.last_rssi().map(|r| format!("{r}dBm")).unwrap_or_default();
    let status = format!(
        "#{} CH{} {}.{} rx{} {} RX-only",
        chat.id(),
        channel,
        freq / 1_000_000,
        (freq % 1_000_000) / 100_000,
        chat.rx_frames,
        rssi
    );
    let status: String = status.chars().take(COLS).collect();
    scr.row(0, &status, WHITE, STATUS_BG).ok();
    // Newest log lines at the bottom, wrapped to the 40-column grid.
    let mut rows: Vec<String> = Vec::new();
    for l in chat.log_lines().iter().rev() {
        let mut text = l.text.clone();
        if let Some((r, s)) = l.rssi_snr {
            let suffix = format!(" ({r}/{s})");
            if text.chars().count() + suffix.len() <= COLS {
                text.push_str(&suffix);
            }
        }
        for w in screen::wrap(&text).into_iter().rev() {
            rows.push(w);
        }
        if rows.len() >= ROWS - 1 {
            break;
        }
    }
    rows.truncate(ROWS - 1);
    rows.reverse();
    for i in 0..ROWS - 1 {
        let text = rows.get(i).map(String::as_str).unwrap_or("");
        let fg = if text.starts_with("me>") || text.starts_with("dm me>") { CYAN } else { WHITE };
        scr.row(i + 1, text, fg, BLACK).ok();
    }
}
