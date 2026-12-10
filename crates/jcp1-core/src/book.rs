//! Address book and duplicate suppression (spec sections 7 and 9).
//!
//! The address book maps node IDs to nicknames learned from HELLO
//! frames, with the last-heard time and RSSI of every valid frame.
//! It is persisted by platform code as an opaque blob
//! ([`AddressBook::to_blob`] / [`AddressBook::from_blob`]).
//!
//! The dedup ring remembers the last [`DEDUP_LEN`] (Src, Seq) pairs
//! so retransmissions (and any future relay) are shown only once.

/// Maximum address-book entries held at once.
pub const MAX_BOOK_ENTRIES: usize = 32;
/// Nicknames are ASCII, at most 12 bytes (spec section 7).
pub const MAX_NICKNAME_LEN: usize = 12;
/// (Src, Seq) pairs kept for duplicate suppression (spec section 9).
pub const DEDUP_LEN: usize = 64;

/// Serialized length of an address-book blob:
/// 6-byte header + per entry (1 id + 1 nick len + 12 nick + 8
/// last-heard + 2 RSSI) = 6 + 32 * 24.
pub const BOOK_BLOB_LEN: usize = 6 + MAX_BOOK_ENTRIES * 24;

const BLOB_MAGIC: [u8; 4] = *b"JCPK";
const BLOB_VERSION: u8 = 1;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BookEntry {
    pub id: u8,
    /// Nickname bytes (ASCII); only the first `nickname_len` are used.
    pub nickname: [u8; MAX_NICKNAME_LEN],
    pub nickname_len: u8,
    /// Monotonic ms timestamp of the last frame heard from this node
    /// (the producing boot's clock; used for relative display and
    /// eviction only, never compared across boots).
    pub last_heard_ms: u64,
    pub last_rssi: i16,
}

impl BookEntry {
    pub fn nickname(&self) -> &[u8] {
        &self.nickname[..self.nickname_len as usize]
    }

    pub fn has_nickname(&self) -> bool {
        self.nickname_len > 0
    }
}

#[derive(Clone, PartialEq, Eq, Debug)]
pub struct AddressBook {
    entries: [Option<BookEntry>; MAX_BOOK_ENTRIES],
}

impl Default for AddressBook {
    fn default() -> Self {
        Self::new()
    }
}

impl AddressBook {
    pub const fn new() -> Self {
        Self {
            entries: [None; MAX_BOOK_ENTRIES],
        }
    }

    pub fn len(&self) -> usize {
        self.entries.iter().filter(|e| e.is_some()).count()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn lookup(&self, id: u8) -> Option<&BookEntry> {
        self.entries.iter().flatten().find(|e| e.id == id)
    }

    /// Nickname bytes for `id`, if a HELLO from it was ever learned.
    pub fn nickname_of(&self, id: u8) -> Option<&[u8]> {
        self.lookup(id)
            .filter(|e| e.has_nickname())
            .map(|e| e.nickname())
    }

    /// Iterate the known entries, in slot order.
    /// Reset every entry's last-heard timestamp to 0. Used when
    /// a persisted book is restored at boot: the timestamps are
    /// monotonic-clock values from the PREVIOUS boot and are not
    /// comparable with the new boot's clock -- left as-is they
    /// would corrupt both the displayed ages and the LRU
    /// eviction order (a stale large value looks "newest").
    /// IDs, nicknames and RSSI are preserved.
    pub fn reset_heard_timestamps(&mut self) {
        for e in self.entries.iter_mut().flatten() {
            e.last_heard_ms = 0;
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &BookEntry> {
        self.entries.iter().flatten()
    }

    /// Find the slot for `id`, creating an entry if needed. When the
    /// book is full the least-recently-heard entry is evicted.
    fn slot_for(&mut self, id: u8, now_ms: u64, rssi: i16) -> &mut BookEntry {
        if let Some(i) = self.entries.iter().position(|e| matches!(e, Some(en) if en.id == id)) {
            return self.entries[i].as_mut().unwrap();
        }
        let idx = match self.entries.iter().position(|e| e.is_none()) {
            Some(i) => i,
            None => {
                // Full: evict the entry heard longest ago.
                let mut oldest = 0usize;
                for i in 1..MAX_BOOK_ENTRIES {
                    if self.entries[i].unwrap().last_heard_ms
                        < self.entries[oldest].unwrap().last_heard_ms
                    {
                        oldest = i;
                    }
                }
                oldest
            }
        };
        self.entries[idx] = Some(BookEntry {
            id,
            nickname: [0; MAX_NICKNAME_LEN],
            nickname_len: 0,
            last_heard_ms: now_ms,
            last_rssi: rssi,
        });
        self.entries[idx].as_mut().unwrap()
    }

    /// Record any valid frame from `id` (spec section 7: the book is
    /// built from everything heard, not just HELLO).
    pub fn note_heard(&mut self, id: u8, now_ms: u64, rssi: i16) {
        let e = self.slot_for(id, now_ms, rssi);
        e.last_heard_ms = now_ms;
        e.last_rssi = rssi;
    }

    /// Learn (or refresh) the nickname carried by a HELLO from `id`.
    /// The nickname is sanitised by the caller to ASCII <= 12 bytes;
    /// a longer slice is truncated here as a final guard.
    pub fn learn_hello(&mut self, id: u8, nickname: &[u8], now_ms: u64, rssi: i16) {
        let e = self.slot_for(id, now_ms, rssi);
        let n = nickname.len().min(MAX_NICKNAME_LEN);
        e.nickname[..n].copy_from_slice(&nickname[..n]);
        e.nickname_len = n as u8;
        e.last_heard_ms = now_ms;
        e.last_rssi = rssi;
    }

    /// Serialize the book for NVS storage. Returns the byte count
    /// written, or `None` if `out` is smaller than [`BOOK_BLOB_LEN`].
    pub fn to_blob(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < BOOK_BLOB_LEN {
            return None;
        }
        out[0..4].copy_from_slice(&BLOB_MAGIC);
        out[4] = BLOB_VERSION;
        out[5] = self.len() as u8;
        let mut pos = 6;
        for e in self.iter() {
            out[pos] = e.id;
            out[pos + 1] = e.nickname_len;
            out[pos + 2..pos + 2 + MAX_NICKNAME_LEN].copy_from_slice(&e.nickname);
            out[pos + 14..pos + 22].copy_from_slice(&e.last_heard_ms.to_le_bytes());
            out[pos + 22..pos + 24].copy_from_slice(&e.last_rssi.to_le_bytes());
            pos += 24;
        }
        // Zero the tail so the blob is fully deterministic.
        for b in &mut out[pos..BOOK_BLOB_LEN] {
            *b = 0;
        }
        Some(BOOK_BLOB_LEN)
    }

    /// Rebuild a book from [`AddressBook::to_blob`] bytes.
    pub fn from_blob(data: &[u8]) -> Result<Self, BlobError> {
        if data.len() != BOOK_BLOB_LEN {
            return Err(BlobError::BadLength);
        }
        if data[0..4] != BLOB_MAGIC {
            return Err(BlobError::BadMagic);
        }
        if data[4] != BLOB_VERSION {
            return Err(BlobError::BadVersion);
        }
        let count = data[5] as usize;
        if count > MAX_BOOK_ENTRIES {
            return Err(BlobError::BadCount);
        }
        let mut book = Self::new();
        let mut pos = 6;
        for slot in book.entries.iter_mut().take(count) {
            let id = data[pos];
            let nickname_len = data[pos + 1];
            // Node IDs are 1..=254 (0 and 0xFF broadcast are not
            // nodes; a restored broadcast entry could be selected
            // on the Peers screen and turn a DM into a broadcast).
            // Nickname bytes must keep the ASCII invariant, or a
            // corrupt blob could inject terminal control bytes
            // into log lines via display_name().
            if nickname_len as usize > MAX_NICKNAME_LEN
                || !(1..=254).contains(&id)
                || !data[pos + 2..pos + 2 + nickname_len as usize]
                    .iter()
                    .all(|b| (0x20..=0x7E).contains(b))
            {
                return Err(BlobError::BadEntry);
            }
            let mut nickname = [0u8; MAX_NICKNAME_LEN];
            nickname.copy_from_slice(&data[pos + 2..pos + 2 + MAX_NICKNAME_LEN]);
            let last_heard_ms =
                u64::from_le_bytes(data[pos + 14..pos + 22].try_into().unwrap());
            let last_rssi = i16::from_le_bytes(data[pos + 22..pos + 24].try_into().unwrap());
            *slot = Some(BookEntry {
                id,
                nickname,
                nickname_len,
                last_heard_ms,
                last_rssi,
            });
            pos += 24;
        }
        Ok(book)
    }
}

/// Why an address-book blob could not be restored.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BlobError {
    BadLength,
    BadMagic,
    BadVersion,
    BadCount,
    BadEntry,
}

/// Duplicate suppression: the last [`DEDUP_LEN`] (Src, Seq) pairs.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct DedupRing {
    pairs: [(u8, u32); DEDUP_LEN],
    next: usize,
}

impl Default for DedupRing {
    fn default() -> Self {
        Self::new()
    }
}

impl DedupRing {
    pub const fn new() -> Self {
        // Src 0 is not a valid node id, so (0, 0) marks an empty slot.
        Self {
            pairs: [(0, 0); DEDUP_LEN],
            next: 0,
        }
    }

    /// Record a pair without checking. Split from `contains` so
    /// a receiver can authenticate an encrypted frame BEFORE
    /// committing its (src, seq) to the ring -- otherwise a
    /// forged frame could poison the slot and make the genuine
    /// retransmission be dropped as a duplicate.
    pub fn insert(&mut self, src: u8, seq: u32) {
        if self.pairs.contains(&(src, seq)) {
            return;
        }
        self.pairs[self.next] = (src, seq);
        self.next = (self.next + 1) % DEDUP_LEN;
    }

    /// Returns true if (src, seq) was already seen (and drops it);
    /// otherwise records the pair and returns false.
    pub fn check_and_insert(&mut self, src: u8, seq: u32) -> bool {
        if self.contains(src, seq) {
            return true;
        }
        self.insert(src, seq);
        false
    }

    pub fn contains(&self, src: u8, seq: u32) -> bool {
        self.pairs.contains(&(src, seq))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn reset_heard_timestamps_preserves_entries() {
        let mut book = AddressBook::new();
        book.learn_hello(7, b"peer7", 900_000, -40);
        book.note_heard(9, 950_000, -50);
        book.reset_heard_timestamps();
        let e7 = book.lookup(7).expect("entry kept");
        assert_eq!(e7.last_heard_ms, 0);
        assert_eq!(e7.nickname(), b"peer7");
        assert_eq!(book.lookup(9).expect("entry kept").last_heard_ms, 0);
    }

    #[test]
    fn dedup_peek_does_not_commit() {
        // The ADV receiver authenticates encrypted frames before
        // inserting them: a peek must not consume the slot.
        let mut ring = DedupRing::new();
        assert!(!ring.contains(7, 42));
        assert!(!ring.contains(7, 42), "peek must not insert");
        ring.insert(7, 42);
        assert!(ring.contains(7, 42));
        assert!(ring.check_and_insert(7, 42), "now a duplicate");
        ring.insert(7, 42); // idempotent
        assert!(ring.contains(7, 42));
    }

    use super::*;

    #[test]
    fn learn_and_lookup() {
        let mut b = AddressBook::new();
        b.learn_hello(2, b"taro", 1_000, -60);
        assert_eq!(b.nickname_of(2), Some(&b"taro"[..]));
        assert_eq!(b.lookup(2).unwrap().last_rssi, -60);
        // note_heard updates liveness without touching the nickname.
        b.note_heard(2, 2_000, -55);
        assert_eq!(b.lookup(2).unwrap().last_heard_ms, 2_000);
        assert_eq!(b.nickname_of(2), Some(&b"taro"[..]));
        // A heard-but-unknown node has an entry but no nickname.
        b.note_heard(9, 3_000, -70);
        assert!(b.lookup(9).is_some());
        assert_eq!(b.nickname_of(9), None);
    }

    #[test]
    fn eviction_drops_least_recently_heard() {
        let mut b = AddressBook::new();
        for i in 0..MAX_BOOK_ENTRIES as u8 {
            b.learn_hello(i + 1, b"x", i as u64 * 10, -50);
        }
        assert_eq!(b.len(), MAX_BOOK_ENTRIES);
        // Node 1 was heard longest ago; a new node evicts it.
        b.note_heard(200, 999_999, -40);
        assert!(b.lookup(1).is_none());
        assert!(b.lookup(200).is_some());
        assert_eq!(b.len(), MAX_BOOK_ENTRIES);
    }

    #[test]
    fn blob_round_trip() {
        let mut b = AddressBook::new();
        b.learn_hello(2, b"taro", 1_000, -60);
        b.note_heard(9, 2_000, -70);
        let mut buf = [0u8; BOOK_BLOB_LEN];
        assert_eq!(b.to_blob(&mut buf), Some(BOOK_BLOB_LEN));
        let r = AddressBook::from_blob(&buf).unwrap();
        assert_eq!(r, b);
        // Corrupt inputs are rejected, not panicked on.
        assert_eq!(AddressBook::from_blob(&buf[..10]), Err(BlobError::BadLength));
        let mut bad = buf;
        bad[0] = 0;
        assert_eq!(AddressBook::from_blob(&bad), Err(BlobError::BadMagic));
        let mut bad = buf;
        bad[4] = 99;
        assert_eq!(AddressBook::from_blob(&bad), Err(BlobError::BadVersion));
        let mut tiny = [0u8; 8];
        assert_eq!(b.to_blob(&mut tiny), None);
        // Broadcast is not a node ID; control bytes are not a
        // nickname. Both are rejected on restore.
        let mut bad = buf;
        bad[6] = 0xFF; // first entry's id
        assert_eq!(AddressBook::from_blob(&bad), Err(BlobError::BadEntry));
        let mut bad = buf;
        bad[8] = 0x1B; // first entry's first nickname byte (ESC)
        assert_eq!(AddressBook::from_blob(&bad), Err(BlobError::BadEntry));
    }

    #[test]
    fn dedup_ring_detects_repeats() {
        let mut d = DedupRing::new();
        assert!(!d.check_and_insert(2, 100));
        assert!(d.check_and_insert(2, 100));
        assert!(!d.check_and_insert(2, 101));
        assert!(!d.check_and_insert(3, 100));
        // After DEDUP_LEN other pairs, the oldest is forgotten.
        for i in 0..DEDUP_LEN as u32 {
            d.check_and_insert(5, 1_000 + i);
        }
        assert!(!d.check_and_insert(2, 100));
    }
}
