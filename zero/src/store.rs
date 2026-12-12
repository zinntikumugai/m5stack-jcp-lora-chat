//! Persistence for the Zero: the ADV's NVS records (cfg / gkey /
//! seq / book / budget, same blob formats as firmware/adv/src/
//! store.rs) as files in `~/.local/state/jcp1-zero/`. Every write
//! is atomic and durable (temp file, fsync, rename, fsync dir), so
//! a power cut leaves either the old or the new record.
//!
//! Saves are event-driven: cfg/gkey on change, seq before every
//! TX attempt, book rate-limited, budget by the TX funnel. The
//! passphrase is never stored -- only the derived key.

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::PathBuf;

use jcp1_chat::Chat;
use jcp1_core::book::{AddressBook, BOOK_BLOB_LEN};
use jcp1_core::crypto;

const KEY_CFG: &str = "cfg";
const KEY_GKEY: &str = "gkey";
const KEY_SEQ: &str = "seq";
const KEY_BOOK: &str = "book";
pub const KEY_BUDGET: &str = "budget";

/// cfg v1: magic(4) ver(1) id(1) channel(1) nick_len(1) nick(12) has_key(1).
const CFG_BLOB_LEN: usize = 21;
const CFG_MAGIC: [u8; 4] = *b"JCPC";
const CFG_VERSION: u8 = 1;
const BOOK_SAVE_MIN_INTERVAL_MS: u64 = 10_000;

pub struct LoadedState {
    pub id: u8,
    pub nickname: Vec<u8>,
    pub channel: u8,
    pub key: Option<[u8; crypto::KEY_LEN]>,
    /// cfg says a key is set but the key record is unreadable: TX
    /// fails closed until the key is re-set or cleared.
    pub key_unavailable: bool,
    pub seq: u32,
    pub book: AddressBook,
}

#[derive(Clone)]
pub struct Store {
    dir: PathBuf,
    last_book_save_ms: u64,
}

impl Store {
    /// `~/.local/state/jcp1-zero` (created 0700). One fixed place
    /// whatever binary runs: a second copy elsewhere must not keep
    /// its own airtime ledger for the same radio.
    pub fn open() -> io::Result<Self> {
        let home = std::env::var_os("HOME").ok_or_else(|| io::Error::other("HOME not set"))?;
        let dir = PathBuf::from(home).join(".local/state/jcp1-zero");
        fs::DirBuilder::new().recursive(true).mode(0o700).create(&dir)?;
        Ok(Self { dir, last_book_save_ms: 0 })
    }

    pub fn get(&self, key: &str) -> io::Result<Option<Vec<u8>>> {
        match fs::read(self.dir.join(key)) {
            Ok(b) => Ok(Some(b)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e),
        }
    }

    pub fn set(&self, key: &str, data: &[u8]) -> io::Result<()> {
        let tmp = self.dir.join(format!(".{key}.tmp"));
        {
            let mut f = OpenOptions::new().write(true).create(true).truncate(true).mode(0o600).open(&tmp)?;
            f.write_all(data)?;
            f.sync_all()?;
        }
        fs::rename(&tmp, self.dir.join(key))?;
        File::open(&self.dir)?.sync_all()
    }

    fn remove(&self, key: &str) -> io::Result<()> {
        match fs::remove_file(self.dir.join(key)) {
            Err(e) if e.kind() != io::ErrorKind::NotFound => Err(e),
            _ => File::open(&self.dir)?.sync_all(),
        }
    }

    /// Defaults: ID 3 / "zero" / `default_channel` / no key / random Seq.
    pub fn load(&self, default_channel: u8, random_seq: u32) -> LoadedState {
        let mut st = LoadedState {
            id: 3,
            nickname: b"zero".to_vec(),
            channel: default_channel,
            key: None,
            key_unavailable: false,
            seq: random_seq,
            book: AddressBook::new(),
        };
        match self.get(KEY_CFG) {
            Ok(Some(b)) if b.len() == CFG_BLOB_LEN && b[0..4] == CFG_MAGIC && b[4] == CFG_VERSION => {
                let (id, channel, nick_len, has_key) = (b[5], b[6], usize::from(b[7]).min(12), b[20] != 0);
                if (1..=254).contains(&id) && channel <= 7 {
                    st.id = id;
                    st.channel = channel;
                    st.nickname = b[8..8 + nick_len].to_vec();
                    if has_key {
                        match self.get(KEY_GKEY) {
                            Ok(Some(k)) if k.len() == crypto::KEY_LEN => {
                                let mut key = [0u8; crypto::KEY_LEN];
                                key.copy_from_slice(&k);
                                st.key = Some(key);
                            }
                            _ => {
                                log::error!("store: cfg says a group key is set but gkey is unreadable; TX fails closed");
                                st.key_unavailable = true;
                            }
                        }
                    }
                } else {
                    log::error!("store: cfg values out of range; defaults, key state fails closed");
                    st.key_unavailable = true;
                }
            }
            Ok(None) => {}
            other => {
                // Corrupt or unreadable: a previous config may have
                // had encryption on -- never fall back to plaintext.
                log::error!("store: cfg unreadable ({:?}); defaults, key state fails closed", other.err());
                st.key_unavailable = true;
            }
        }
        // A key record the cfg does not claim (an interrupted save:
        // gkey written, cfg not; or a key clear whose gkey removal
        // failed) is inconsistent: fail closed, never plaintext.
        if st.key.is_none() && !st.key_unavailable && !matches!(self.get(KEY_GKEY), Ok(None)) {
            log::error!("store: a group key record exists but cfg says no key; TX fails closed until the key is re-set or cleared");
            st.key_unavailable = true;
        }
        match self.get(KEY_SEQ) {
            Ok(Some(b)) if b.len() == 4 => st.seq = u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            Ok(None) => {}
            _ => log::error!("store: seq unreadable; starting from a random Seq (fail-safe against reuse)"),
        }
        match self.get(KEY_BOOK) {
            Ok(Some(b)) if b.len() <= BOOK_BLOB_LEN => match AddressBook::from_blob(&b) {
                Ok(mut book) => {
                    book.reset_heard_timestamps();
                    st.book = book;
                }
                Err(e) => log::error!("store: book unreadable ({e:?}); empty book"),
            },
            Ok(None) => {}
            _ => log::error!("store: book unreadable; empty book"),
        }
        st
    }

    pub fn save_config(&self, chat: &Chat) {
        match chat.key() {
            Some(key) => {
                if let Err(e) = self.set(KEY_GKEY, key) {
                    log::error!("store: gkey save failed: {e}");
                }
            }
            None if chat.key_fault() => {} // keep the fail-closed state untouched
            None => {
                if let Err(e) = self.remove(KEY_GKEY) {
                    log::error!("store: gkey remove failed: {e}");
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
        if let Err(e) = self.set(KEY_CFG, &blob) {
            log::error!("store: cfg save failed: {e}");
        }
    }

    /// Seq high-water mark before every TX attempt; false = block TX.
    pub fn save_seq(&self, seq: u32) -> bool {
        self.set(KEY_SEQ, &seq.to_le_bytes())
            .map_err(|e| log::error!("store: seq save failed: {e}"))
            .is_ok()
    }

    /// Rate-limited book save; true when nothing is left unsaved.
    pub fn maybe_save_book(&mut self, chat: &Chat, now_ms: u64) -> bool {
        let (dirty, nick_changed) = chat.book_flags();
        if !dirty {
            return true;
        }
        if !nick_changed && now_ms.saturating_sub(self.last_book_save_ms) < BOOK_SAVE_MIN_INTERVAL_MS {
            return false;
        }
        let mut buf = [0u8; BOOK_BLOB_LEN];
        if let Some(n) = chat.book().to_blob(&mut buf) {
            match self.set(KEY_BOOK, &buf[..n]) {
                Ok(()) => {
                    self.last_book_save_ms = now_ms;
                    return true;
                }
                Err(e) => log::error!("store: book save failed: {e}"),
            }
        }
        false
    }
}
