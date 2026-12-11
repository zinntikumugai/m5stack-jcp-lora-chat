//! NVS persistence (design doc section 8).
//!
//! One namespace `jcp1` (the same name Core2 uses), opened
//! read/write at boot. Saves are event-driven, never periodic:
//! cfg/gkey on change, seq after every successful TX, book
//! rate-limited (at most once per 10 s, immediately when a
//! nickname mapping changes). The budget ledger has its own key
//! and is saved by the radio funnel; this module vends the
//! second NVS handle for it from the same partition.
//!
//! The passphrase is never stored -- only the derived key
//! (`gkey`), and only while a key is set.

use esp_idf_svc::nvs::{EspNvs, EspNvsPartition, NvsDefault};

use jcp1_core::book::{AddressBook, BOOK_BLOB_LEN};
use jcp1_core::crypto;

use crate::chat::Chat;

pub const NVS_NAMESPACE: &str = "jcp1";
const KEY_CFG: &str = "cfg";
const KEY_GKEY: &str = "gkey";
const KEY_SEQ: &str = "seq";
const KEY_BOOK: &str = "book";

/// cfg blob v1: magic(4) ver(1) node_id(1) channel(1)
/// nick_len(1) nickname(12) has_key(1) = 21 bytes.
const CFG_BLOB_LEN: usize = 21;
const CFG_MAGIC: [u8; 4] = *b"JCPC";
const CFG_VERSION: u8 = 1;

/// Book saves are rate-limited to at most one per 10 s (design
/// section 8), except nickname changes which save immediately.
const BOOK_SAVE_MIN_INTERVAL_MS: u64 = 10_000;

/// Everything restored at boot.
pub struct LoadedState {
    pub id: u8,
    pub nickname: Vec<u8>,
    pub channel: u8,
    pub key: Option<[u8; crypto::KEY_LEN]>,
    /// True when cfg said a group key is set but the derived-key
    /// blob was missing/unreadable. The boot continues keyless
    /// for RX, but TX must fail closed (the user believes
    /// encryption is on) until the key is re-set or cleared.
    pub key_unavailable: bool,
    pub seq: u32,
    /// True when the seq key existed but was unreadable and a
    /// random start was substituted (design section 8 fail-safe).
    pub seq_random_fallback: bool,
    pub book: AddressBook,
}

impl LoadedState {
    /// First-boot defaults (design section 8): ID 1, nickname
    /// `adv1`, CH4 (the caller substitutes the actual default
    /// channel constant), no group key.
    pub fn defaults(default_channel: u8, seq: u32) -> Self {
        Self {
            id: 1,
            nickname: b"adv1".to_vec(),
            channel: default_channel,
            key: None,
            key_unavailable: false,
            seq,
            seq_random_fallback: false,
            book: AddressBook::new(),
        }
    }
}

pub struct Store {
    nvs: EspNvs<NvsDefault>,
    partition: EspNvsPartition<NvsDefault>,
    last_book_save_ms: u64,
}

impl Store {
    /// Open the default NVS partition and the `jcp1` namespace.
    /// None (with the failure logged) when NVS is unavailable;
    /// the app then runs with in-RAM state only.
    pub fn open() -> Option<Self> {
        let partition = match EspNvsPartition::<NvsDefault>::take() {
            Ok(p) => p,
            Err(e) => {
                log::error!("store: NVS partition unavailable ({e:?}); state will not persist this boot");
                return None;
            }
        };
        match EspNvs::new(partition.clone(), NVS_NAMESPACE, true) {
            Ok(nvs) => Some(Self {
                nvs,
                partition,
                last_book_save_ms: 0,
            }),
            Err(e) => {
                log::error!("store: NVS open failed ({e:?}); state will not persist this boot");
                None
            }
        }
    }

    /// A second handle on the same namespace for the radio's
    /// budget ledger.
    pub fn budget_nvs(&self) -> Option<EspNvs<NvsDefault>> {
        match EspNvs::new(self.partition.clone(), NVS_NAMESPACE, true) {
            Ok(nvs) => Some(nvs),
            Err(e) => {
                log::error!("store: budget NVS open failed ({e:?})");
                None
            }
        }
    }

    /// Load all persisted state. Missing keys fall back to the
    /// section-8 defaults; corrupt keys fall back safely (and
    /// say so in the log).
    pub fn load(&self, default_channel: u8) -> LoadedState {
        let mut state = LoadedState::defaults(default_channel, random_u32());
        // --- cfg ---
        let mut cfg = [0u8; CFG_BLOB_LEN];
        match self.nvs.get_blob(KEY_CFG, &mut cfg) {
            Ok(Some(bytes)) if bytes.len() == CFG_BLOB_LEN => {
                if bytes[0..4] == CFG_MAGIC && bytes[4] == CFG_VERSION {
                    let id = bytes[5];
                    let channel = bytes[6];
                    let nick_len = (bytes[7] as usize).min(12);
                    let has_key = bytes[20] != 0;
                    if (1..=254).contains(&id) && channel <= 7 {
                        state.id = id;
                        state.channel = channel;
                        state.nickname = bytes[8..8 + nick_len].to_vec();
                        // --- gkey (only when cfg says a key is set) ---
                        if has_key {
                            let mut key = [0u8; crypto::KEY_LEN];
                            match self.nvs.get_blob(KEY_GKEY, &mut key) {
                                Ok(Some(kb)) if kb.len() == crypto::KEY_LEN => {
                                    state.key = Some(key);
                                }
                                _ => {
                                    log::error!(
                                        "store: cfg says a group key is set but gkey is missing/unreadable; TX will fail closed until the key is re-set or cleared"
                                    );
                                    state.key_unavailable = true;
                                }
                            }
                        }
                    } else {
                        log::error!("store: cfg values out of range; using defaults and failing closed on the key state");
                        state.key_unavailable = true;
                    }
                } else {
                    log::error!("store: cfg blob has bad magic/version; using defaults and failing closed on the key state");
                    state.key_unavailable = true;
                }
            }
            Ok(Some(_)) => {
                // A blob exists but has the wrong length: corrupt.
                // Fail closed on the key state instead of falling
                // back to plaintext defaults -- a previously valid
                // configuration may have had encryption enabled.
                log::error!("store: cfg blob has the wrong length; failing closed on the key state");
                state.key_unavailable = true;
            }
            Ok(None) => {} // no cfg yet: first boot, defaults apply
            Err(e) => {
                log::error!("store: cfg read failed ({e:?}); failing closed on the key state");
                state.key_unavailable = true;
            }
        }
        // --- seq ---
        let mut seq_buf = [0u8; 4];
        match self.nvs.get_blob(KEY_SEQ, &mut seq_buf) {
            Ok(Some(bytes)) if bytes.len() == 4 => {
                state.seq = u32::from_le_bytes(seq_buf);
            }
            Ok(Some(_)) => {
                log::error!(
                    "store: seq blob has the wrong length; starting from a random Seq (fail-safe against reuse)"
                );
                state.seq_random_fallback = true;
            }
            Ok(None) => {} // first boot: random start is fine
            Err(e) => {
                log::error!(
                    "store: seq read failed ({e:?}); starting from a random Seq (fail-safe against reuse)"
                );
                state.seq_random_fallback = true;
            }
        }
        // --- book ---
        let mut book_buf = [0u8; BOOK_BLOB_LEN];
        match self.nvs.get_blob(KEY_BOOK, &mut book_buf) {
            Ok(Some(bytes)) => match AddressBook::from_blob(bytes) {
                Ok(mut book) => {
                    // last_heard_ms is a monotonic timestamp
                    // from the previous boot; rebase before the
                    // ages / LRU eviction compare against this
                    // boot's clock.
                    book.reset_heard_timestamps();
                    state.book = book;
                }
                Err(e) => log::error!("store: book blob unreadable ({e:?}); starting with an empty book"),
            },
            Ok(None) => {}
            Err(e) => log::error!("store: book read failed ({e:?}); starting with an empty book"),
        }
        state
    }

    /// Persist cfg + gkey from the current chat state (called on
    /// every config change, serial or on-device).
    pub fn save_config(&self, chat: &Chat) {
        match chat.key() {
            Some(key) => {
                if let Err(e) = self.nvs.set_blob(KEY_GKEY, key) {
                    log::error!("store: gkey save failed: {e:?}");
                }
            }
            None if chat.key_fault() => {
                // Key fault latched: preserve the configured-key
                // state (the cfg bit below and any gkey blob)
                // untouched. Only the explicit clear path or a
                // re-set may change it -- an unrelated settings
                // save must not silently convert the fail-closed
                // fault into plaintext mode.
            }
            None => {
                if let Err(e) = self.nvs.remove(KEY_GKEY) {
                    log::error!("store: gkey remove failed: {e:?}");
                }
            }
        }
        let mut blob = [0u8; CFG_BLOB_LEN];
        blob[0..4].copy_from_slice(&CFG_MAGIC);
        blob[4] = CFG_VERSION;
        blob[5] = chat.id();
        blob[6] = chat.channel();
        let nick = chat.nickname();
        blob[7] = nick.len() as u8;
        blob[8..8 + nick.len()].copy_from_slice(nick);
        blob[20] = u8::from(chat.key_set() || chat.key_fault());
        if let Err(e) = self.nvs.set_blob(KEY_CFG, &blob) {
            log::error!("store: cfg save failed: {e:?}");
        }
    }

    /// Persist the Seq high-water mark (before every TX
    /// attempt, design section 8). Returns false on a write
    /// failure: the caller must then block the transmission --
    /// a frame emitted without a durable high-water mark could
    /// have its (Src, Seq)/nonce reused after a reboot.
    pub fn save_seq(&self, seq: u32) -> bool {
        match self.nvs.set_blob(KEY_SEQ, &seq.to_le_bytes()) {
            Ok(()) => true,
            Err(e) => {
                log::error!("store: seq save failed: {e:?}");
                false
            }
        }
    }

    /// Rate-limited book save: call every loop iteration with
    /// the chat's dirty flags. Returns true when the book state
    /// is persisted (saved now, or nothing was dirty) -- the
    /// caller clears the dirty flags only then, so a change
    /// inside the rate-limit window survives until the window
    /// opens instead of being dropped.
    pub fn maybe_save_book(
        &mut self,
        chat: &Chat,
        dirty: bool,
        nick_changed: bool,
        now_ms: u64,
    ) -> bool {
        if !dirty {
            return true;
        }
        if !nick_changed && now_ms.saturating_sub(self.last_book_save_ms) < BOOK_SAVE_MIN_INTERVAL_MS
        {
            return false;
        }
        let mut buf = [0u8; BOOK_BLOB_LEN];
        if let Some(n) = chat.book().to_blob(&mut buf) {
            match self.nvs.set_blob(KEY_BOOK, &buf[..n]) {
                Ok(()) => {
                    self.last_book_save_ms = now_ms;
                    return true;
                }
                Err(e) => log::error!("store: book save failed: {e:?}"),
            }
        }
        false
    }
}

fn random_u32() -> u32 {
    unsafe { esp_idf_svc::sys::esp_random() }
}
