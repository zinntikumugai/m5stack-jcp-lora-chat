//! JCP chat for Cardputer Zero + Cap LoRa-1262.
//!
//! Started from the APPLaunch launcher (or over SSH for
//! development). LCD: status row, chat log, input row. Type and
//! press Enter to send to everyone; a line starting with `/` is a
//! command from the shared jcp1-chat set (`/dm 1 hi`, `/key pass`,
//! `/ch 4`, `/id 3`, `/name zero`, `/hello`, `/status` ...). Tab
//! (or `/set`) opens the settings screen. Esc clears the input, or
//! quits when it is empty. stdin takes the
//! same commands without the slash (debug fallback).
//!
//! Every transmission goes through `send_outgoing` ->
//! `Radio::gated_tx`; without the `tx-enabled` feature there is no
//! transmission path at all (AGENTS.md rule 5).

mod font;
mod hw;
mod radio;
mod screen;
mod settings;
mod store;

use std::io::{BufRead, Write};
use std::sync::mpsc;
use std::time::Instant;

use jcp1_chat::{Action, Chat, Outgoing};
use jcp1_core::frame::{MAX_FRAME_LEN, MAX_PAYLOAD_LEN};
use jcp1_core::gate::Budget;
use jcp1_core::phy as jcp_phy;

use radio::{Radio, TxOutcome};
use screen::{Screen, BLACK, COLS, CYAN, ROWS, STATUS_BG, WHITE};
use store::{Store, KEY_BUDGET};

const TX_MODE: &str = if cfg!(feature = "tx-enabled") { "TX" } else { "RX-only" };
const NOTICE_MS: u64 = 3000;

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

/// OS randomness (initial Seq = GCM nonce half, DM jitter, LBT
/// backoff). Never returns a partial or zero-filled value: a failure
/// stops the app (fail closed) rather than risk a predictable Seq.
pub fn os_random() -> u32 {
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
    log::info!("jcp1-zero {} ({TX_MODE} build)", env!("CARGO_PKG_VERSION"));
    if let Err(msg) = futures::executor::block_on(run(boot)) {
        log::error!("{msg}");
        // shortcut: keep the error row readable before the launcher redraws; an Esc-to-dismiss needs the keyboard thread up first.
        std::thread::sleep(std::time::Duration::from_secs(10));
        std::process::exit(1);
    }
}

/// Restore the airtime ledger before any TX is possible; any doubt
/// fails safe (full allowance treated as used for an hour).
fn restore_budget(store: &Store, now: u64) -> (Budget, &'static str) {
    match store.get(KEY_BUDGET) {
        Ok(Some(b)) => match Budget::restore(&b, now) {
            Ok(budget) => (budget, "restored (re-anchored at start)"),
            Err(e) => {
                log::error!("airtime budget unreadable ({e:?}); fail-safe: TX blocked for an hour");
                (Budget::exhausted(now), "corrupt -> exhausted for 1 h (fail-safe)")
            }
        },
        Ok(None) => (Budget::new(), "fresh"),
        Err(e) => {
            log::error!("airtime budget read failed ({e}); fail-safe: TX blocked for an hour");
            (Budget::exhausted(now), "unreadable -> exhausted for 1 h (fail-safe)")
        }
    }
}

struct Ui {
    input: String,
    notice: Option<(String, u64)>,
    settings: settings::Settings,
}

async fn run(boot: Instant) -> Result<(), String> {
    let now_ms = || boot.elapsed().as_millis() as u64;
    let fb_path = std::env::var("APPLAUNCH_LINUX_FBDEV_DEVICE").unwrap_or_else(|_| "/dev/fb0".into());
    let mut scr = Screen::open(&fb_path).map_err(|e| format!("open {fb_path}: {e}"))?;
    scr.clear().map_err(|e| format!("screen: {e}"))?;
    scr.row(0, "JCP zero: starting radio...", WHITE, STATUS_BG).ok();

    let mut store = Store::open().map_err(|e| fail(&mut scr, format!("state dir: {e}")))?;
    let loaded = store.load(jcp_phy::DEFAULT_CHANNEL, os_random());
    let (budget, budget_origin) = restore_budget(&store, now_ms());

    let id = hw::cap_power_on().map_err(|e| fail(&mut scr, format!("Cap power / RF switch: {e}")))?;
    log::info!("Cap 5V on; PI4IOE id 0x{id:02x}, RF switch enabled");
    let lines = hw::request_lines().map_err(|e| fail(&mut scr, format!("GPIO: {e}")))?;
    let spi = hw::Spi::open().map_err(|e| fail(&mut scr, format!("SPI: {e}")))?;
    let mut radio = Radio::new(
        spi,
        hw::Line::new(&lines, hw::PIN_RESET),
        hw::Line::new(&lines, hw::PIN_DIO1),
        hw::Line::new(&lines, hw::PIN_BUSY),
        hw::Line::new(&lines, hw::PIN_BUSY),
        hw::Line::new(&lines, hw::PIN_DIO1),
        loaded.channel,
        budget,
        store.clone(),
        boot,
    )
    .await
    .map_err(|e| fail(&mut scr, format!("SX1262 init: {e:?}")))?;
    log::info!("SX1262 init OK; continuous RX on CH{}; airtime budget {budget_origin}", loaded.channel);

    let mut chat = Chat::new(loaded.id, loaded.channel, loaded.seq, os_random);
    chat.restore_identity(loaded.id, loaded.nickname, loaded.channel, loaded.key, loaded.seq);
    chat.restore_book(loaded.book);
    if loaded.key_unavailable {
        chat.set_key_fault();
    }
    log::info!(
        "identity: #{} \"{}\" CH{} key {}",
        chat.id(),
        String::from_utf8_lossy(chat.nickname()),
        chat.channel(),
        if chat.key_set() { "set" } else if chat.key_fault() { "FAULT" } else { "not set" }
    );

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

    let mut keys = hw::KeyState::default();
    let mut ui = Ui { input: String::new(), notice: None, settings: Default::default() };
    let mut buf = [0u8; MAX_FRAME_LEN];
    loop {
        // ---- input: on-device keyboard, then stdin ----
        let mut quit = false;
        let mut commands: Vec<String> = cmd_rx.try_iter().collect();
        for (code, value) in key_rx.try_iter() {
            let typed = keys.feed(code, value); // every event: Shift tracking
            if value == 0 {
                continue;
            }
            if ui.settings.open {
                if value == 1 || code == hw::KEY_BACKSPACE {
                    match ui.settings.key(code, typed, &chat) {
                        settings::Outcome::Command(c) => commands.push(c),
                        settings::Outcome::Passphrase(p) => {
                            chat.set_key_from_passphrase(&p); // saved when the derivation completes
                            log::info!("deriving group key (passphrase not stored)...");
                            ui.notice = Some(("key: deriving ~11 s".into(), now_ms()));
                        }
                        settings::Outcome::Close | settings::Outcome::None => {}
                    }
                }
                continue;
            }
            match code {
                15 if value == 1 => ui.settings.open(), // Tab: settings
                hw::KEY_ESC if value == 1 => {
                    if ui.input.is_empty() {
                        quit = true; // after this pass's commands, so an Enter just before is not lost
                        break;
                    }
                    ui.input.clear();
                }
                hw::KEY_BACKSPACE => {
                    ui.input.pop();
                }
                hw::KEY_ENTER if value == 1 => {
                    let line = std::mem::take(&mut ui.input);
                    if line.trim() == "/set" {
                        ui.settings.open(); // same as Tab
                    } else if let Some(cmd) = line.strip_prefix('/') {
                        commands.push(cmd.to_string());
                    } else if !line.trim().is_empty() {
                        commands.push(format!("send {line}"));
                    }
                }
                _ => {
                    if let Some(c) = typed {
                        if ui.input.len() < MAX_PAYLOAD_LEN + 16 {
                            ui.input.push(c);
                        }
                    }
                }
            }
        }
        for line in commands {
            let r = chat.handle_command(line.trim(), now_ms());
            r.replies.iter().for_each(|l| log::info!("{l}"));
            if let Some(first) = r.replies.first() {
                ui.notice = Some((first.clone(), now_ms()));
            }
            if let Some(out) = r.send {
                send_outgoing(&mut radio, &mut chat, &out, &store, &mut ui, now_ms()).await;
            }
            match r.action {
                Some(Action::SetChannel(ch)) => match radio.set_channel(ch).await {
                    Ok(()) => {
                        chat.set_channel(ch);
                        store.save_config(&chat);
                        log::info!("radio on CH{ch}");
                    }
                    Err(e) => log::error!("set channel failed: {e:?}"),
                },
                Some(Action::ShowStatus) => {
                    chat.status_lines(now_ms()).iter().for_each(|l| log::info!("{l}"));
                    log::info!(
                        "radio: CH{} {TX_MODE}; airtime budget {budget_origin}, {} ms used in the rolling hour",
                        radio.channel(),
                        radio.budget().used_total_ms(now_ms())
                    );
                }
                Some(Action::Persist) => store.save_config(&chat),
                None => {}
            }
        }

        if quit {
            log::info!("Esc: exiting");
            break;
        }

        // ---- timers ----
        if chat.kdf_step() {
            log::info!("group key set (derived; passphrase not stored)");
            ui.notice = Some(("key set".into(), now_ms()));
            store.save_config(&chat);
        }
        let mut tick_lines = Vec::new();
        if let Some(out) = chat.tick(now_ms(), &mut tick_lines) {
            send_outgoing(&mut radio, &mut chat, &out, &store, &mut ui, now_ms()).await;
        }
        tick_lines.iter().for_each(|l| log::info!("{l}"));
        if chat.take_dm_failure() {
            ui.notice = Some(("no ack".into(), now_ms()));
        }

        // ---- radio ----
        match radio.rx_poll(&mut buf).await {
            None => {}
            Some(Ok(f)) => {
                let raw = &buf[..usize::from(f.len)];
                log::info!("RX len={} rssi={} snr={}", f.len, f.rssi, f.snr);
                let (lines, resp) = chat.handle_rx(raw, f.rssi, f.snr, now_ms());
                lines.iter().for_each(|l| log::info!("{l}"));
                if let Some(out) = resp {
                    send_outgoing(&mut radio, &mut chat, &out, &store, &mut ui, now_ms()).await;
                }
            }
            Some(Err(e)) => {
                log::warn!("RX error: {e}");
                radio.rearm_rx().await;
            }
        }
        if store.maybe_save_book(&chat, now_ms()) {
            chat.clear_book_flags();
        }
        draw(&mut scr, &chat, &radio, &ui, now_ms());
    }
    scr.clear().ok();
    Ok(())
}

/// Status-row text for a TX outcome (ADV design section 5).
fn outcome_notice(o: TxOutcome) -> Option<&'static str> {
    match o {
        TxOutcome::Sent { .. } => None,
        TxOutcome::TooLong { .. } => Some("too long"),
        TxOutcome::BudgetExceeded => Some("tx budget exhausted"),
        TxOutcome::ChannelBusy | TxOutcome::MeasurementFailed => Some("busy, not sent"),
        TxOutcome::RadioError => Some("tx error"),
        TxOutcome::PersistenceFailed => Some("tx blocked: storage error"),
        TxOutcome::KeyFault => Some("key error: re-set the key"),
        TxOutcome::KeyPending => Some("key: wait, not sent"),
        TxOutcome::Disabled => Some("TX disabled in this build"),
    }
}

/// The ONLY gated_tx call site: key-state and Seq checks first,
/// then the funnel, then report back to the chat core.
async fn send_outgoing(radio: &mut Radio, chat: &mut Chat, out: &Outgoing, store: &Store, ui: &mut Ui, now: u64) {
    let outcome = if chat.kdf_percent().is_some() {
        TxOutcome::KeyPending
    } else if chat.key_fault() {
        TxOutcome::KeyFault
    } else if !store.save_seq(chat.seq_counter()) {
        // A frame without a durable Seq high-water mark could reuse
        // its (Src, Seq) = GCM nonce after a restart: fail closed.
        TxOutcome::PersistenceFailed
    } else {
        radio.gated_tx(&chat.stamp(out), chat.key()).await
    };
    match outcome {
        TxOutcome::Sent { toa_ms } => log::info!(
            "TX {:?} -> {} seq={} ({} B, ToA {toa_ms} ms)",
            out.frame_type,
            out.dst,
            out.seq,
            out.payload.len()
        ),
        other => log::warn!("TX {:?} -> {} not sent: {other:?}", out.frame_type, out.dst),
    }
    if let Some(n) = outcome_notice(outcome) {
        ui.notice = Some((n.into(), now));
    }
    chat.note_tx_result(out, matches!(outcome, TxOutcome::Sent { .. }), now);
}

/// Show a fatal error on the LCD too (the launcher has no console).
fn fail(scr: &mut Screen, msg: String) -> String {
    for (i, row) in screen::wrap(&msg).iter().take(ROWS - 1).enumerate() {
        scr.row(i + 1, row, WHITE, BLACK).ok();
    }
    scr.row(0, "JCP zero: ERROR", WHITE, 0xA000).ok();
    msg
}

fn draw(scr: &mut Screen, chat: &Chat, radio: &Radio, ui: &Ui, now: u64) {
    // Row 0: a fresh notice, else the status.
    let status = match &ui.notice {
        Some((n, at)) if now.saturating_sub(*at) < NOTICE_MS => n.clone(),
        _ => {
            let freq = jcp_phy::channel_freq_hz(radio.channel()).unwrap_or(0);
            let rssi = chat.last_rssi().map(|r| format!(" {r}dBm")).unwrap_or_default();
            let key = match chat.kdf_percent() {
                Some(p) => format!(" key{p}%"),
                None if chat.key_set() => " key".into(),
                None if chat.key_fault() => " KEY!".into(),
                None => String::new(),
            };
            format!(
                "#{} CH{} {}.{}{key}{rssi} {TX_MODE}",
                chat.id(),
                radio.channel(),
                freq / 1_000_000,
                (freq % 1_000_000) / 100_000,
            )
        }
    };
    let status: String = status.chars().take(COLS).collect();
    scr.row(0, &status, WHITE, STATUS_BG).ok();

    if ui.settings.open {
        let blink = (now / 500) % 2 == 0;
        let items = ui.settings.rows(chat, blink);
        for i in 0..ROWS - 2 {
            let (text, sel) = items.get(i).cloned().unwrap_or_default();
            let (fg, bg) = if sel { (BLACK, WHITE) } else { (WHITE, BLACK) };
            scr.row(i + 1, &text, fg, bg).ok();
        }
        scr.row(ROWS - 1, ui.settings.hint(), CYAN, BLACK).ok();
        return;
    }

    // Rows 1..ROWS-1: log, newest at the bottom, wrapped.
    let log_rows = ROWS - 2;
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
        if rows.len() >= log_rows {
            break;
        }
    }
    rows.truncate(log_rows);
    rows.reverse();
    for i in 0..log_rows {
        let text = rows.get(i).map(String::as_str).unwrap_or("");
        let fg = if text.starts_with("me>") || text.starts_with("dm me>") { CYAN } else { WHITE };
        scr.row(i + 1, text, fg, BLACK).ok();
    }

    // Last row: the input line with a cursor; shows its tail. A
    // passphrase after `/key ` is masked (it is never logged either).
    let masked = match ui.input.strip_prefix("/key ") {
        Some(pass) if pass != "off" => format!("/key {}", "*".repeat(pass.chars().count())),
        _ => ui.input.clone(),
    };
    let shown: String = {
        let tail: Vec<char> = masked.chars().collect();
        let start = tail.len().saturating_sub(COLS - 3);
        tail[start..].iter().collect()
    };
    let cursor = if (now / 500) % 2 == 0 { "_" } else { " " };
    scr.row(ROWS - 1, &format!("> {shown}{cursor}"), CYAN, BLACK).ok();
}
