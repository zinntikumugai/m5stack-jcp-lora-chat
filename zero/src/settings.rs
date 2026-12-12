//! On-device settings screen (the ADV's design, ADV-APP-DESIGN
//! section 5 "Settings screen rows"): Node ID, nickname, channel,
//! group key, HELLO, HELLO (plain).
//!
//! Every change except the passphrase is turned into the shared
//! jcp1-chat command (`id`, `name`, `ch`, `key off`, `hello`), so
//! validation, persistence and the TX funnel are the command line's.
//! The passphrase goes to `Chat::set_key_from_passphrase` verbatim,
//! as on the ADV: the command parser trims spaces and reads `off` as
//! "clear", which would derive a different key than the ADV.

use jcp1_chat::Chat;
use jcp1_core::phy as jcp_phy;

use crate::hw;

/// Arrow key codes (Linux input). The Zero's Fn arrows are not
/// verified yet, so `;` `.` `,` `/` (the Cardputer arrow legends)
/// also move outside the editor.
const KEY_TAB: u16 = 15;
const KEY_UP: u16 = 103;
const KEY_LEFT: u16 = 105;
const KEY_RIGHT: u16 = 106;
const KEY_DOWN: u16 = 108;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Row {
    Id,
    Name,
    Channel,
    Key,
    Hello,
    HelloPlain,
}

const ROWS: [Row; 6] = [Row::Id, Row::Name, Row::Channel, Row::Key, Row::Hello, Row::HelloPlain];

#[derive(Default)]
pub struct Settings {
    pub open: bool,
    sel: usize,
    /// Text being edited in the selected row.
    edit: Option<String>,
    /// Key row: first Enter on a set key arms "clear?".
    clear_armed: bool,
}

/// What a key press asks the main loop to do.
pub enum Outcome {
    None,
    Command(String),
    /// Raw passphrase for `Chat::set_key_from_passphrase` (never logged).
    Passphrase(String),
    Close,
}

impl Settings {
    pub fn open(&mut self) {
        *self = Settings { open: true, sel: self.sel, ..Default::default() };
    }

    /// Handle a key press (`ch` = the printable character it types).
    pub fn key(&mut self, code: u16, ch: Option<char>, chat: &Chat) -> Outcome {
        let row = ROWS[self.sel];
        if let Some(text) = &mut self.edit {
            match code {
                hw::KEY_ESC => self.edit = None,
                hw::KEY_BACKSPACE => {
                    text.pop();
                }
                hw::KEY_ENTER => {
                    let text = self.edit.take().unwrap_or_default();
                    return Outcome::Command(match row {
                        Row::Id => format!("id {}", text.trim()),
                        Row::Name => format!("name {text}"),
                        Row::Key if !text.is_empty() => return Outcome::Passphrase(text),
                        _ => return Outcome::None,
                    });
                }
                _ => {
                    let limit = match row {
                        Row::Id => 3,
                        Row::Name => jcp1_core::book::MAX_NICKNAME_LEN,
                        _ => 64,
                    };
                    if let Some(c) = ch {
                        if text.chars().count() < limit && (row != Row::Id || c.is_ascii_digit()) {
                            text.push(c);
                        }
                    }
                }
            }
            return Outcome::None;
        }
        let step = |d: i32| (i32::from(chat.channel()) + d).rem_euclid(8);
        match (code, ch) {
            (hw::KEY_ESC | KEY_TAB, _) => {
                self.open = false;
                return Outcome::Close;
            }
            (KEY_UP, _) | (_, Some(';')) => self.move_sel(-1),
            (KEY_DOWN, _) | (_, Some('.')) => self.move_sel(1),
            (KEY_LEFT, _) | (_, Some(',')) if row == Row::Channel => {
                return Outcome::Command(format!("ch {}", step(-1)));
            }
            (KEY_RIGHT, _) | (_, Some('/')) if row == Row::Channel => {
                return Outcome::Command(format!("ch {}", step(1)));
            }
            (hw::KEY_ENTER, _) => match row {
                Row::Id => self.edit = Some(chat.id().to_string()),
                Row::Name => self.edit = Some(String::from_utf8_lossy(chat.nickname()).into_owned()),
                Row::Channel => {}
                Row::Key if chat.kdf_percent().is_some() => {}
                Row::Key if chat.key_set() || chat.key_fault() => {
                    if self.clear_armed {
                        self.clear_armed = false;
                        return Outcome::Command("key off".into());
                    }
                    self.clear_armed = true;
                }
                Row::Key => self.edit = Some(String::new()),
                Row::Hello => return Outcome::Command("hello".into()),
                Row::HelloPlain => return Outcome::Command("hello plain".into()),
            },
            _ => {}
        }
        Outcome::None
    }

    fn move_sel(&mut self, d: i32) {
        self.sel = (self.sel as i32 + d).rem_euclid(ROWS.len() as i32) as usize;
        self.clear_armed = false;
    }

    /// Screen rows (text, selected) for the settings view.
    pub fn rows(&self, chat: &Chat, blink: bool) -> Vec<(String, bool)> {
        let cursor = if blink { "_" } else { " " };
        ROWS.iter()
            .enumerate()
            .map(|(i, row)| {
                let selected = i == self.sel;
                let editing = selected && self.edit.is_some();
                let shown = |t: &str| if editing { format!("{t}{cursor}") } else { t.to_string() };
                let text = match row {
                    Row::Id => format!("Node ID   : {}", shown(&self.edit_or(editing, chat.id().to_string()))),
                    Row::Name => format!(
                        "Nickname  : {}",
                        shown(&self.edit_or(editing, String::from_utf8_lossy(chat.nickname()).into_owned()))
                    ),
                    Row::Channel => {
                        let f = jcp_phy::channel_freq_hz(chat.channel()).unwrap_or(0);
                        format!(
                            "Channel   : < CH{} {}.{} >",
                            chat.channel(),
                            f / 1_000_000,
                            (f % 1_000_000) / 100_000
                        )
                    }
                    Row::Key => {
                        let state = if editing {
                            // The passphrase is never shown: one * per character.
                            shown(&"*".repeat(self.edit.as_deref().map_or(0, |t| t.chars().count())))
                        } else if let Some(p) = chat.kdf_percent() {
                            format!("deriving {p}%")
                        } else if selected && self.clear_armed {
                            "clear? (Enter)".into()
                        } else if chat.key_fault() {
                            "FAULT (re-set)".into()
                        } else if chat.key_set() {
                            "set".into()
                        } else {
                            "not set".into()
                        };
                        format!("Group key : {state}")
                    }
                    Row::Hello => "Send HELLO".into(),
                    Row::HelloPlain => "Send HELLO (plain)".into(),
                };
                (text, selected)
            })
            .collect()
    }

    fn edit_or(&self, editing: bool, current: String) -> String {
        if editing {
            self.edit.clone().unwrap_or_default()
        } else {
            current
        }
    }

    pub fn hint(&self) -> &'static str {
        if self.edit.is_some() {
            "Enter:save  Esc:cancel"
        } else {
            "Up/Dn(;.) Enter  CH:</>(,/)  Esc:back"
        }
    }
}
