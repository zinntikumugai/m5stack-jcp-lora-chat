//! On-device UI: Chat / Peers / Settings screens over the
//! 30x8 cell grid (8x16 font; enlarged from 6x8 / 40x16 on
//! zin3's hardware-acceptance feedback, 2026-12-11; design
//! doc section 5, including the D2
//! approval amendment: full on-device settings editing with a
//! masked passphrase editor, and the dual HELLO / HELLO (plain)
//! rows of D4).
//!
//! The UI is state + rendering only: it composes frames through
//! chat.rs and returns actions; the caller (main) runs them
//! through the radio funnel and the store. No user-facing
//! function here needs the serial console -- serial is a
//! parallel fallback (the standalone principle).

use jcp1_core::frame::FrameType;
use jcp1_core::text;

use crate::chat::{Action as ChatAction, Chat, Outgoing};
use crate::display::{Cell, Display, COLS, ROWS};
use crate::keyboard::KeyEvent;

/// What a key press needs the caller to do.
pub enum UiAction {
    None,
    Send(Outgoing),
    /// Run a chat-level action (channel change / persist).
    Chat(ChatAction),
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Screen {
    Chat,
    Peers,
    Settings,
}

/// The settings editor state (rendered in place of the row).
enum Editor {
    NodeId(Vec<u8>),
    Nickname(Vec<u8>),
    Passphrase(Vec<u8>),
}

const SETTINGS_ROWS: usize = 6; // ID, nickname, channel, key, HELLO, HELLO (plain)
/// Bottom row: chat input / peers footer. Settings uses it for
/// the last settings row (header + 6 rows fill the 8-row grid).
const LAST_ROW: usize = ROWS - 1;

pub struct Ui {
    screen: Screen,
    input: Vec<u8>,
    dm_target: Option<u8>,
    scroll: usize,
    peers_sel: usize,
    peers_offset: usize,
    settings_sel: usize,
    editor: Option<Editor>,
    key_clear_armed: bool,
    notice: Option<(String, u64)>,
    // Render caches (per-row last content) for dirty-row redraws.
    rendered: [String; ROWS],
    cursor_on: bool,
    cursor_last_toggle: u64,
    /// Cell index of the block cursor on the input row (set by
    /// render_chat; the input shows its tail when longer than
    /// the row, so the cursor is always visible).
    cursor_pos: usize,
}

impl Ui {
    pub fn new() -> Self {
        Self {
            screen: Screen::Chat,
            input: Vec::new(),
            dm_target: None,
            scroll: 0,
            peers_sel: 0,
            peers_offset: 0,
            settings_sel: 0,
            editor: None,
            key_clear_armed: false,
            notice: None,
            rendered: Default::default(),
            cursor_on: true,
            cursor_last_toggle: 0,
            cursor_pos: 2,
        }
    }

    /// Show a transient status-bar notice (design section 5:
    /// gate rejections overwrite the right side for 3 s).
    pub fn set_notice(&mut self, text: &str, now_ms: u64) {
        self.notice = Some((text.to_string(), now_ms + 3000));
    }

    fn notice_active(&self, now_ms: u64) -> Option<&str> {
        match &self.notice {
            Some((text, until)) if now_ms < *until => Some(text),
            _ => None,
        }
    }

    // ---- Key handling ----

    pub fn handle_key(&mut self, ev: KeyEvent, chat: &mut Chat, now_ms: u64) -> UiAction {
        // An open settings editor captures all keys.
        if self.editor.is_some() {
            return self.editor_key(ev, chat, now_ms);
        }
        match self.screen {
            Screen::Chat => self.chat_key(ev, chat, now_ms),
            Screen::Peers => self.peers_key(ev, chat, now_ms),
            Screen::Settings => self.settings_key(ev, chat, now_ms),
        }
    }

    fn chat_key(&mut self, ev: KeyEvent, chat: &mut Chat, now_ms: u64) -> UiAction {
        match ev {
            KeyEvent::Tab => {
                self.screen = Screen::Peers;
                UiAction::None
            }
            KeyEvent::Char(c) => {
                let limit = text::max_text_len(chat.key_set());
                if self.input.len() < limit {
                    self.input.push(c);
                } else {
                    // Hard clamp with a status flash (design 5).
                    self.set_notice("input full", now_ms);
                }
                UiAction::None
            }
            KeyEvent::Backspace => {
                self.input.pop();
                UiAction::None
            }
            KeyEvent::Delete => {
                // Fn+Backspace: clear the input.
                self.input.clear();
                UiAction::None
            }
            KeyEvent::Esc => {
                if self.dm_target.take().is_none() {
                    self.input.clear();
                }
                UiAction::None
            }
            KeyEvent::Up => {
                self.scroll = self.scroll.saturating_add(1);
                UiAction::None
            }
            KeyEvent::Down => {
                self.scroll = self.scroll.saturating_sub(1);
                UiAction::None
            }
            KeyEvent::Enter => {
                if self.input.is_empty() {
                    return UiAction::None;
                }
                let text_str = String::from_utf8_lossy(&self.input).into_owned();
                let composed = match self.dm_target {
                    Some(dst) => {
                        if chat.dm_pending() {
                            self.set_notice("dm pending", now_ms);
                            return UiAction::None;
                        }
                        chat.compose_text(FrameType::Dm, dst, &text_str)
                    }
                    None => chat.compose_text(FrameType::Chat, jcp1_core::frame::BROADCAST, &text_str),
                };
                match composed {
                    Ok(out) => {
                        self.input.clear();
                        self.scroll = 0;
                        UiAction::Send(out)
                    }
                    Err(_) => {
                        self.set_notice("bad text", now_ms);
                        UiAction::None
                    }
                }
            }
            _ => UiAction::None,
        }
    }

    fn peers_key(&mut self, ev: KeyEvent, chat: &mut Chat, now_ms: u64) -> UiAction {
        let count = chat.book().len();
        match ev {
            KeyEvent::Tab => {
                self.screen = Screen::Settings;
                UiAction::None
            }
            KeyEvent::Esc => {
                self.screen = Screen::Chat;
                UiAction::None
            }
            KeyEvent::Up => {
                self.peers_sel = self.peers_sel.saturating_sub(1);
                UiAction::None
            }
            KeyEvent::Down => {
                if count > 0 {
                    self.peers_sel = (self.peers_sel + 1).min(count - 1);
                }
                UiAction::None
            }
            KeyEvent::Enter => {
                if let Some(id) = self.selected_peer(chat) {
                    self.dm_target = Some(id);
                    self.screen = Screen::Chat;
                }
                UiAction::None
            }
            KeyEvent::Char(b'p') | KeyEvent::Char(b'P') => {
                if let Some(id) = self.selected_peer(chat) {
                    let out = chat.compose_ping(id, now_ms);
                    return UiAction::Send(out);
                }
                UiAction::None
            }
            _ => UiAction::None,
        }
    }

    fn selected_peer(&self, chat: &Chat) -> Option<u8> {
        let mut entries: Vec<u8> = chat.book().iter().map(|e| e.id).collect();
        entries.sort_unstable();
        entries.get(self.peers_sel).copied()
    }

    fn settings_key(&mut self, ev: KeyEvent, chat: &mut Chat, now_ms: u64) -> UiAction {
        // Moving the selection disarms the key-clear confirmation.
        match ev {
            KeyEvent::Tab => {
                self.screen = Screen::Chat;
                self.key_clear_armed = false;
                UiAction::None
            }
            KeyEvent::Esc => {
                self.screen = Screen::Chat;
                self.key_clear_armed = false;
                UiAction::None
            }
            KeyEvent::Up => {
                self.settings_sel = self.settings_sel.saturating_sub(1);
                self.key_clear_armed = false;
                UiAction::None
            }
            KeyEvent::Down => {
                self.settings_sel = (self.settings_sel + 1).min(SETTINGS_ROWS - 1);
                self.key_clear_armed = false;
                UiAction::None
            }
            KeyEvent::Left | KeyEvent::Right => {
                // Channel row only: change immediately (CH0-CH7).
                if self.settings_sel == 2 {
                    let cur = chat.channel();
                    let next = if ev == KeyEvent::Right {
                        (cur + 1).min(7)
                    } else {
                        cur.saturating_sub(1)
                    };
                    if next != cur {
                        // Deferred: main retunes the radio first
                        // and applies the channel to Chat only on
                        // success, so the UI can never report a
                        // channel the hardware is not on.
                        return UiAction::Chat(ChatAction::SetChannel(next));
                    }
                }
                UiAction::None
            }
            KeyEvent::Enter => {
                match self.settings_sel {
                    0 => {
                        self.editor = Some(Editor::NodeId(chat.id().to_string().into_bytes()));
                        UiAction::None
                    }
                    1 => {
                        self.editor = Some(Editor::Nickname(chat.nickname().to_vec()));
                        UiAction::None
                    }
                    2 => UiAction::None, // channel uses Left/Right
                    3 => {
                        // A latched key fault counts as a configured
                        // key here: the Enter/Enter flow must be able
                        // to clear the broken state on-device (D2).
                        if chat.key_set() || chat.key_fault() {
                            if self.key_clear_armed {
                                chat.clear_key();
                                self.key_clear_armed = false;
                                self.set_notice("key cleared", now_ms);
                                return UiAction::Chat(ChatAction::Persist);
                            }
                            self.key_clear_armed = true;
                            self.set_notice("enter again to clear key", now_ms);
                            UiAction::None
                        } else {
                            self.editor = Some(Editor::Passphrase(Vec::new()));
                            UiAction::None
                        }
                    }
                    4 => UiAction::Send(chat.compose_hello(false)),
                    5 => UiAction::Send(chat.compose_hello(true)),
                    _ => UiAction::None,
                }
            }
            _ => UiAction::None,
        }
    }

    fn editor_key(&mut self, ev: KeyEvent, chat: &mut Chat, now_ms: u64) -> UiAction {
        let editor = self.editor.as_mut().unwrap();
        match ev {
            KeyEvent::Char(c) => {
                let (limit, digits_only) = match editor {
                    Editor::NodeId(_) => (3, true),
                    Editor::Nickname(_) => (jcp1_core::book::MAX_NICKNAME_LEN, false),
                    Editor::Passphrase(_) => (64, false),
                };
                // Node ID editor accepts digits only.
                if digits_only && !c.is_ascii_digit() {
                    return UiAction::None;
                }
                let buf = match editor {
                    Editor::NodeId(b) => b,
                    Editor::Nickname(b) => b,
                    Editor::Passphrase(b) => b,
                };
                if buf.len() < limit {
                    buf.push(c);
                }
                UiAction::None
            }
            KeyEvent::Backspace => {
                match editor {
                    Editor::NodeId(b) => b.pop(),
                    Editor::Nickname(b) => b.pop(),
                    Editor::Passphrase(b) => b.pop(),
                };
                UiAction::None
            }
            KeyEvent::Delete => {
                match editor {
                    Editor::NodeId(b) => b.clear(),
                    Editor::Nickname(b) => b.clear(),
                    Editor::Passphrase(b) => b.clear(),
                };
                UiAction::None
            }
            KeyEvent::Esc => {
                self.editor = None;
                UiAction::None
            }
            KeyEvent::Enter => {
                let editor = self.editor.take().unwrap();
                match editor {
                    Editor::NodeId(buf) => {
                        let text_str = String::from_utf8_lossy(&buf).into_owned();
                        match text_str.parse::<u8>() {
                            Ok(n) if (1..=254).contains(&n) => {
                                chat.set_id(n);
                                self.set_notice("saved", now_ms);
                                UiAction::Chat(ChatAction::Persist)
                            }
                            _ => {
                                // Invalid: editor closes, value unchanged.
                                self.set_notice("ID must be 1-254", now_ms);
                                UiAction::None
                            }
                        }
                    }
                    Editor::Nickname(buf) => {
                        chat.set_nickname(&String::from_utf8_lossy(&buf));
                        self.set_notice("saved", now_ms);
                        UiAction::Chat(ChatAction::Persist)
                    }
                    Editor::Passphrase(buf) => {
                        if buf.is_empty() {
                            return UiAction::None;
                        }
                        // The passphrase lives only in this buffer
                        // and in the derivation; never displayed
                        // again, never logged.
                        // Derivation runs in slices from the main
                        // loop (~20 s measured); main persists on completion.
                        chat.set_key_from_passphrase(&String::from_utf8_lossy(&buf));
                        self.set_notice("key: wait ~20s", now_ms);
                        UiAction::None
                    }
                }
            }
            _ => UiAction::None,
        }
    }

    // ---- Rendering ----

    /// Repaint whatever changed. `budget_used_ms` and `batt_pct`
    /// feed the status bar. Called every main-loop iteration;
    /// rows are only pushed to the panel when their content
    /// actually changed.
    pub fn render(
        &mut self,
        disp: &mut Display,
        chat: &Chat,
        budget_used_ms: u32,
        batt_pct: Option<u8>,
        now_ms: u64,
    ) {
        // Cursor blink at 2 Hz drives the input-row repaint.
        if now_ms.saturating_sub(self.cursor_last_toggle) >= 500 {
            self.cursor_on = !self.cursor_on;
            self.cursor_last_toggle = now_ms;
        }
        let mut rows: [String; ROWS] = Default::default();
        rows[0] = self.status_bar(chat, budget_used_ms, batt_pct, now_ms);
        match self.screen {
            Screen::Chat => self.render_chat(&mut rows, chat),
            Screen::Peers => self.render_peers(&mut rows, chat, now_ms),
            Screen::Settings => self.render_settings(&mut rows, chat),
        }
        for (i, content) in rows.iter().enumerate() {
            let blink_row = (i == LAST_ROW && self.screen == Screen::Chat)
                || (self.screen == Screen::Settings && self.editor_row().map(|r| r + 2) == Some(i));
            // Highlight state is part of what was drawn: a row that
            // gains or loses the selection must repaint.
            // Cursor visibility too: when an editor closes on a
            // frame where its cursor was drawn, the row must repaint
            // to erase it even if the text is unchanged.
            let key = format!(
                "{}{}{content}",
                if self.row_selected(i) { '\u{1}' } else { ' ' },
                if blink_row && self.cursor_on { '\u{2}' } else { ' ' }
            );
            if key != self.rendered[i] || blink_row {
                let (fg, bg) = self.row_colors(i);
                self.draw_row(disp, i, content, fg, bg);
                self.rendered[i] = key;
            }
        }
    }

    /// The selected Settings row is drawn inverted, so the current
    /// row (and an open editor) is obvious at a glance.
    fn row_selected(&self, row: usize) -> bool {
        self.screen == Screen::Settings && row == 2 + self.settings_sel
    }

    fn row_colors(&self, row: usize) -> (u16, u16) {
        if row == 0 || self.row_selected(row) {
            (crate::display::BLACK, crate::display::WHITE) // inverted status bar
        } else {
            (crate::display::WHITE, crate::display::BLACK)
        }
    }

    fn draw_row(&self, disp: &mut Display, row: usize, content: &str, fg: u16, bg: u16) {
        // The input row (chat screen) gets a block cursor rendered
        // as an inverted cell at the cursor position.
        let mut cells = [Cell { ch: b' ', fg, bg }; COLS];
        for (i, b) in content.bytes().take(COLS).enumerate() {
            cells[i].ch = if (0x20..=0x7E).contains(&b) { b } else { b' ' };
        }
        if row == LAST_ROW && self.screen == Screen::Chat && self.cursor_on {
            let pos = self.cursor_pos.min(COLS - 1);
            cells[pos].fg = bg;
            cells[pos].bg = fg;
        }
        // Settings editor: blinking block cursor after the text.
        if self.screen == Screen::Settings
            && self.editor_row().map(|r| r + 2) == Some(row)
            && self.cursor_on
        {
            let pos = content.len().min(COLS - 1);
            cells[pos].fg = bg;
            cells[pos].bg = fg;
        }
        if let Err(e) = disp.draw_cells(row, &cells) {
            log::warn!("display draw failed: {e:?}");
        }
    }

    fn status_bar(&self, chat: &Chat, budget_used_ms: u32, batt_pct: Option<u8>, now_ms: u64) -> String {
        // 30-column format, e.g. "1:adv1 4/922.8 ENC T12"
        // + right-aligned "-24 85%": id:nickname (nickname capped
        // at 6 chars here; full value on the Settings screen),
        // channel/freq MHz, DM target as ">id", ENC when a group
        // key is set (FAULT when the key state is latched broken),
        // T<secs> = rolling-hour TX total. The right side is the
        // last RSSI (dBm) and battery %; a transient notice
        // replaces it. In the worst case (long nickname + ENC +
        // RSSI) fit_line truncates the TX total first -- every
        // other field survives.
        let freq = jcp1_core::phy::channel_freq_hz(chat.channel()).unwrap_or(0);
        let nick: String = String::from_utf8_lossy(chat.nickname())
            .chars()
            .take(6)
            .collect();
        let mut left = format!(
            "{}:{} {}/{}.{}",
            chat.id(),
            nick,
            chat.channel(),
            freq / 1_000_000,
            (freq % 1_000_000) / 100_000
        );
        if let Some(dst) = self.dm_target {
            left.push_str(&format!(">{dst}"));
        }
        if chat.key_fault() {
            left.push_str(" FAULT");
        } else if chat.key_set() {
            // ENC marks encrypted operation (design section 9).
            left.push_str(" ENC");
        }
        left.push_str(&format!(" T{}", budget_used_ms / 1000));
        let right = match self.notice_active(now_ms) {
            Some(n) => n.to_string(),
            None => {
                let rssi = chat
                    .last_rssi()
                    .map(|r| format!("{r} "))
                    .unwrap_or_default();
                match batt_pct {
                    Some(p) => format!("{rssi}{p}%"),
                    // Battery ADC unavailable (non-fatal at boot).
                    None => format!("{rssi}B--%"),
                }
            }
        };
        fit_line(&left, &right)
    }

    fn render_chat(&mut self, rows: &mut [String; ROWS], chat: &Chat) {
        // Flatten the log model into display lines: wrap at
        // COLS with a two-space indent on continuation rows.
        // The RSSI/SNR suffix rides on the last wrapped row when
        // it fits there, else on its own continuation row, so it
        // is no longer dropped at 30 columns (full values are
        // always in the serial log regardless).
        let mut flat: Vec<String> = Vec::new();
        for line in chat.log_lines() {
            let suffix = line.rssi_snr.map(|(r, s)| format!("({r}/{s})"));
            let mut chunks: Vec<String> = Vec::new();
            let mut rest = line.text.as_str();
            loop {
                let width = if chunks.is_empty() { COLS } else { COLS - 2 };
                if rest.len() <= width {
                    chunks.push(rest.to_string());
                    break;
                }
                let cut = wrap_point(rest, width);
                chunks.push(rest[..cut].to_string());
                rest = rest[cut..].trim_start();
                if rest.is_empty() {
                    break;
                }
            }
            if let Some(suffix) = suffix {
                let indent = if chunks.len() > 1 { 2 } else { 0 };
                let last = chunks.last_mut().unwrap();
                if indent + last.len() + 1 + suffix.len() <= COLS {
                    last.push(' ');
                    last.push_str(&suffix);
                } else {
                    chunks.push(suffix);
                }
            }
            for (i, chunk) in chunks.into_iter().enumerate() {
                if i == 0 {
                    flat.push(chunk);
                } else {
                    flat.push(format!("  {chunk}"));
                }
            }
        }
        let avail = ROWS - 2; // rows 1..=6, between status and input
        let total = flat.len();
        let max_scroll = total.saturating_sub(avail);
        let scroll = self.scroll.min(max_scroll);
        let end = total - scroll;
        let start = end.saturating_sub(avail);
        for (i, line) in flat[start..end].iter().enumerate() {
            rows[1 + i] = line.clone();
        }
        // Input row: "> text" + remaining count at the right.
        // Inputs may exceed the row width (up to 117 chars): the
        // row shows the tail so the cursor stays visible.
        let limit = text::max_text_len(chat.key_set());
        let remaining = limit - self.input.len().min(limit);
        let count = remaining.to_string();
        let text_room = COLS - 2 - count.len() - 1; // "> " + tail + " " + count
        let input_str = String::from_utf8_lossy(&self.input);
        let tail: String = {
            let chars: Vec<char> = input_str.chars().collect();
            let start = chars.len().saturating_sub(text_room);
            chars[start..].iter().collect()
        };
        self.cursor_pos = 2 + tail.chars().count();
        let left = format!("> {tail}");
        rows[LAST_ROW] = fit_line(&left, &count);
    }

    fn render_peers(&mut self, rows: &mut [String; ROWS], chat: &Chat, now_ms: u64) {
        rows[1] = "Peers Enter=DM p=ping".to_string();
        let mut entries: Vec<_> = chat.book().iter().collect();
        entries.sort_by_key(|e| e.id);
        // The book holds up to 32 peers but only 5 rows are
        // visible (header + 5 + footer): keep the selection
        // inside a scrolling window (and clamp it when the book
        // shrinks).
        const WINDOW: usize = ROWS - 3;
        if entries.is_empty() {
            self.peers_sel = 0;
            self.peers_offset = 0;
            rows[2] = "(none heard - try HELLO)".to_string();
            rows[LAST_ROW] = "Tab:Settings Esc:Chat".to_string();
            return;
        }
        self.peers_sel = self.peers_sel.min(entries.len() - 1);
        if self.peers_sel < self.peers_offset {
            self.peers_offset = self.peers_sel;
        }
        if self.peers_sel >= self.peers_offset + WINDOW {
            self.peers_offset = self.peers_sel + 1 - WINDOW;
        }
        for (row, e) in entries
            .iter()
            .skip(self.peers_offset)
            .take(WINDOW)
            .enumerate()
        {
            let idx = self.peers_offset + row;
            let sel = if idx == self.peers_sel { ">" } else { " " };
            let age_s = now_ms.saturating_sub(e.last_heard_ms) / 1000;
            // 30-col entry: ">#2   adv1       -24 12s"
            // (nickname capped at 10 chars here).
            let nick: String = String::from_utf8_lossy(e.nickname())
                .chars()
                .take(10)
                .collect();
            rows[2 + row] = format!(
                "{sel}#{:<4}{:<10} {:>4} {}",
                e.id,
                nick,
                e.last_rssi,
                compact_age(age_s)
            );
        }
        rows[LAST_ROW] = "Tab:Settings Esc:Chat".to_string();
    }

    fn render_settings(&self, rows: &mut [String; ROWS], chat: &Chat) {
        // Header + 6 setting rows fill rows 1..=7 exactly, so
        // there is no footer row on this screen; the header
        // carries the key hints.
        rows[1] = "Settings Enter Tab Esc".to_string();
        let freq = jcp1_core::phy::channel_freq_hz(chat.channel()).unwrap_or(0);
        let deriving = chat.kdf_percent().map(|p| format!("deriving {p}%"));
        let key_row = if let Some(d) = deriving.as_deref() {
            d
        } else if chat.key_fault() {
            if self.key_clear_armed {
                "FAULT (Enter=CLEAR?)"
            } else {
                "FAULT"
            }
        } else if chat.key_set() {
            if self.key_clear_armed {
                "set (Enter=CLEAR?)"
            } else {
                "set"
            }
        } else {
            "not set"
        };
        let values = [
            format!("Node ID: {}", chat.id()),
            format!("Nickname: {}", String::from_utf8_lossy(chat.nickname())),
            format!(
                "Channel: CH{} {}.{}MHz (</>)",
                chat.channel(),
                freq / 1_000_000,
                (freq % 1_000_000) / 100_000
            ),
            format!("Key: {key_row}"),
            "HELLO".to_string(),
            "HELLO (plain)".to_string(),
        ];
        for (i, v) in values.iter().enumerate() {
            let sel = if i == self.settings_sel { ">" } else { " " };
            let content = if self.editor_row() == Some(i) {
                self.editor_content()
            } else {
                v.clone()
            };
            rows[2 + i] = format!("{sel}{content}");
        }
    }

    fn editor_row(&self) -> Option<usize> {
        match &self.editor {
            Some(Editor::NodeId(_)) => Some(0),
            Some(Editor::Nickname(_)) => Some(1),
            Some(Editor::Passphrase(_)) => Some(3),
            None => None,
        }
    }

    fn editor_content(&self) -> String {
        match &self.editor {
            Some(Editor::NodeId(buf)) => {
                format!("Node ID: {}", String::from_utf8_lossy(buf))
            }
            Some(Editor::Nickname(buf)) => {
                format!("Nickname: {}", String::from_utf8_lossy(buf))
            }
            Some(Editor::Passphrase(buf)) => {
                // Masked: one '*' per character, nothing else.
                // Long passphrases show a tail window (leading
                // '<' marker) so typing stays visible at 30 cols.
                const ROOM: usize = COLS - 13; // "Passphrase: " + sel
                if buf.len() <= ROOM {
                    format!("Passphrase: {}", "*".repeat(buf.len()))
                } else {
                    format!("Passphrase: <{}", "*".repeat(ROOM - 1))
                }
            }
            None => String::new(),
        }
    }
}

/// Compose a COLS-wide line from a left part and a right-aligned
/// part (truncating the left when needed).
fn fit_line(left: &str, right: &str) -> String {
    if right.is_empty() {
        return left.chars().take(COLS).collect();
    }
    let avail = COLS.saturating_sub(right.len() + 1);
    let left_t: String = left.chars().take(avail).collect();
    let pad = COLS - left_t.len() - right.len();
    format!("{left_t}{}{right}", " ".repeat(pad))
}

/// Wrap point for a long line: break at the last space within
/// the width when there is one in the second half, else hard-break.
fn wrap_point(s: &str, width: usize) -> usize {
    let limit = width.min(s.len());
    let mut cut = limit;
    for (i, b) in s.bytes().enumerate().take(limit) {
        if b == b' ' && i >= width / 2 {
            cut = i;
        }
    }
    // Never split a UTF-8 sequence (log text is ASCII by
    // construction, but stay safe).
    while cut > 0 && !s.is_char_boundary(cut) {
        cut -= 1;
    }
    if cut == 0 {
        limit
    } else {
        cut
    }
}

/// Compact peer age: "12s" / "5m" / "3h" (30-column peers rows).
fn compact_age(age_s: u64) -> String {
    if age_s < 60 {
        format!("{age_s}s")
    } else if age_s < 3600 {
        format!("{}m", age_s / 60)
    } else {
        format!("{}h", age_s / 3600)
    }
}
