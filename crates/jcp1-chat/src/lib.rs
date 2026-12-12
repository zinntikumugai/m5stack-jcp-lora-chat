//! Chat core (shared by the ADV and Zero apps): identity, frame routing, the log model, DM/ACK and
//! PING/PONG state, and the serial command set (design doc
//! sections 3, 9 and 10).
//!
//! This module is pure state and rules: it never touches the
//! radio. It produces `Outgoing` frames; the caller passes them
//! to the platform's gated TX funnel (the only TX path) and reports the
//! outcome back. Text rules come from `jcp1_core::text`, the
//! address book and dedup from `jcp1_core::book`, encryption from
//! `jcp1_core::crypto` -- no rule is reimplemented here.

use std::collections::VecDeque;

use jcp1_core::book::{AddressBook, DedupRing};
use jcp1_core::crypto;
use jcp1_core::frame::{
    Frame, FrameType, AUTH_TAG_LEN, BROADCAST, FLAG_ACK_REQ, FLAG_ENCRYPTED, HEADER_LEN, MAX_PAYLOAD_LEN,
};
use jcp1_core::text;

/// A frame waiting to be transmitted through the gated_tx
/// funnel. `payload` is plaintext; the funnel encrypts when
/// `encrypt` is set (and the ENCRYPTED flag is then set on the
/// wire frame built by `frame()`).
#[derive(Clone)]
pub struct Outgoing {
    pub frame_type: FrameType,
    pub dst: u8,
    pub seq: u32,
    pub payload: Vec<u8>,
    pub encrypt: bool,
    /// Set FLAG_ACK_REQ (DM frames; SPEC Part 2 section 5: a DM
    /// in principle requests an ACK, and a receiver answers only
    /// when the bit is set).
    pub ack_req: bool,
}

impl Outgoing {
    pub fn frame(&self) -> Frame<'_> {
        Frame {
            frame_type: self.frame_type,
            flags: (if self.encrypt { FLAG_ENCRYPTED } else { 0 })
                | (if self.ack_req { FLAG_ACK_REQ } else { 0 }),
            src: 0, // filled in by Chat::stamp_src before TX
            dst: self.dst,
            seq: self.seq,
            payload: &self.payload,
        }
    }
}

/// Why a frame could not be turned into wire bytes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum WireError {
    Encode(jcp1_core::frame::Error),
    /// ENCRYPTED flag set but no group key supplied.
    NoKey,
    Encrypt,
}

/// Encode a stamped frame into `buf` and, when the ENCRYPTED flag
/// is set, encrypt the payload in place with the encoded header as
/// AAD and write the tag (SPEC 8.1). `frame.payload` is plaintext
/// and is never modified. Returns the wire length. This is the one
/// encoder every TX funnel (ADV, Zero) uses.
pub fn encode_wire(
    frame: &Frame<'_>,
    key: Option<&[u8; crypto::KEY_LEN]>,
    buf: &mut [u8],
) -> Result<usize, WireError> {
    let n = frame.encode(buf).map_err(WireError::Encode)?;
    if frame.flags & FLAG_ENCRYPTED != 0 {
        let key = key.ok_or(WireError::NoKey)?;
        let paylen = frame.payload.len();
        let (header, rest) = buf.split_at_mut(HEADER_LEN);
        let tag = crypto::encrypt(key, frame.src, frame.seq, header, &mut rest[..paylen])
            .map_err(|_| WireError::Encrypt)?;
        rest[paylen..paylen + AUTH_TAG_LEN].copy_from_slice(&tag);
    }
    Ok(n)
}

/// Things a command needs the caller (which owns the radio and
/// the NVS store) to do.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Action {
    /// Reconfigure the radio for a new channel.
    SetChannel(u8),
    /// Print the full status (chat state + radio budget).
    ShowStatus,
    /// Persist config / book / key state (stage 5 store).
    Persist,
}

#[derive(Default)]
pub struct CmdResult {
    pub replies: Vec<String>,
    pub send: Option<Outgoing>,
    pub action: Option<Action>,
}

struct DmState {
    outgoing: Outgoing,
    /// Attempts sent so far (1 = initial send, up to 3 total).
    attempts: u8,
    last_sent_ms: u64,
    /// When the ACK wait for the current attempt expires.
    ack_deadline_ms: u64,
    /// When the next retry may be sent (deadline + 800 ms +
    /// jitter, design section 6.3).
    retry_at_ms: u64,
    /// Log line carrying this DM's delivery mark.
    log_id: u64,
}

/// One line of the chat log model. The UI renders `text` and
/// appends the RSSI/SNR suffix only when it fits (design section
/// 5); the serial log always shows it.
pub struct LogLine {
    pub id: u64,
    pub text: String,
    pub rssi_snr: Option<(i16, i16)>,
}

struct PingState {
    dst: u8,
    sent_ms: u64,
}

pub struct Chat {
    id: u8,
    nickname: Vec<u8>,
    channel: u8,
    key: Option<[u8; crypto::KEY_LEN]>,
    book: AddressBook,
    dedup: DedupRing,
    log: VecDeque<LogLine>,
    log_next_id: u64,
    last_rssi: Option<i16>,
    dm_failed_flag: bool,
    book_dirty: bool,
    book_nick_changed: bool,
    /// Latched when the persisted config claims a group key is
    /// set but the key blob could not be loaded: TX fails closed
    /// until the key is re-set or cleared (never silently
    /// plaintext).
    key_fault: bool,
    /// Group-key derivation in progress (run in slices from the
    /// main loop so the ~10 s PBKDF2 never starves the task
    /// watchdog). While it runs, the node is keyed but the key is
    /// not available: TX is blocked (fail closed, no plaintext or
    /// old-key frames) and inbound plaintext CHAT/DM/ACK is dropped.
    kdf: Option<crypto::KeyDerivation>,
    seq: u32,
    dm: Option<DmState>,
    ping: Option<PingState>,
    pub rx_frames: u32,
    pub rx_decode_fail: u32,
    pub rx_undecryptable: u32,
    /// Plaintext CHAT/DM/ACK dropped because a group key is set
    /// (SPEC 8.3).
    pub rx_plain_rejected: u32,
    pub tx_sent: u32,
    pub tx_failed: u32,
    /// DMs ACKed recently: (src, seq, first-ACK ms, re-ACKs sent).
    reacks: VecDeque<(u8, u32, u64, u8)>,
    /// Platform random source (hardware RNG on the ESP32,
    /// the OS RNG on Linux): DM retry jitter and the Seq
    /// exhaustion fail-safe.
    rng: fn() -> u32,
}

const LOG_CAP: usize = 200;
/// ACK payload: the acknowledged frame's Seq, u32 LE (design
/// section 3).
const ACK_PAYLOAD_LEN: usize = 4;
/// PING/PONG payload: sender's ms timestamp, u32 LE.
const PING_PAYLOAD_LEN: usize = 4;
/// DM retry spacing: 800 ms + jitter (SPEC section 6).
const DM_RETRY_BASE_MS: u64 = 800;
/// After the last attempt, wait this long for the ACK before
/// declaring the DM undelivered (design section 9).
const DM_ACK_WAIT_MS: u64 = 1500;
const DM_MAX_ATTEMPTS: u8 = 3; // initial + 2 retries
/// ACKed DMs remembered for re-ACK (the dedup ring's size).
const REACK_MEMORY: usize = jcp1_core::book::DEDUP_LEN;
/// Re-ACK only this long after the first ACK: the sender's retry
/// sequence (3 x 1.5 s waits + 2 x up to 1 s spacing) is over by then.
const REACK_WINDOW_MS: u64 = 10_000;

/// Received text for display: run the payload through the
/// shared ASCII sanitiser so a crafted frame cannot inject
/// control bytes (terminal escapes) into the serial log or the
/// display (design section 6.2).
fn display_text(payload: &[u8]) -> String {
    let mut buf = [0u8; MAX_PAYLOAD_LEN];
    let n = text::sanitize_ascii(payload, &mut buf);
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

impl Chat {
    pub fn new(id: u8, channel: u8, seq_start: u32, rng: fn() -> u32) -> Self {
        Self {
            id,
            nickname: Vec::new(),
            channel,
            key: None,
            book: AddressBook::new(),
            dedup: DedupRing::new(),
            log: VecDeque::new(),
            log_next_id: 1,
            last_rssi: None,
            dm_failed_flag: false,
            book_dirty: false,
            book_nick_changed: false,
            key_fault: false,
            kdf: None,
            seq: seq_start,
            dm: None,
            ping: None,
            rx_frames: 0,
            rx_decode_fail: 0,
            rx_undecryptable: 0,
            rx_plain_rejected: 0,
            tx_sent: 0,
            tx_failed: 0,
            reacks: VecDeque::new(),
            rng,
        }
    }

    pub fn id(&self) -> u8 {
        self.id
    }

    pub fn channel(&self) -> u8 {
        self.channel
    }

    pub fn nickname(&self) -> &[u8] {
        &self.nickname
    }

    pub fn key_set(&self) -> bool {
        self.key.is_some()
    }

    pub fn key(&self) -> Option<&[u8; crypto::KEY_LEN]> {
        self.key.as_ref()
    }

    pub fn book(&self) -> &AddressBook {
        &self.book
    }

    pub fn log_lines(&self) -> &VecDeque<LogLine> {
        &self.log
    }

    /// RSSI of the most recent valid frame (status bar).
    pub fn last_rssi(&self) -> Option<i16> {
        self.last_rssi
    }

    /// Peek at the address-book dirty flags for the store's
    /// rate-limited save (design section 8): (any change,
    /// nickname mapping changed). The flags are cleared via
    /// `clear_book_flags` only after a save actually happened,
    /// so a change that lands inside the rate-limit window is
    /// not lost.
    pub fn book_flags(&self) -> (bool, bool) {
        (self.book_dirty, self.book_nick_changed)
    }

    /// Clear the book dirty flags (after a successful save).
    pub fn clear_book_flags(&mut self) {
        self.book_dirty = false;
        self.book_nick_changed = false;
    }

    /// True once after a DM exhausts its retries (the caller
    /// turns it into the status-bar "no ack" notice).
    pub fn take_dm_failure(&mut self) -> bool {
        let f = self.dm_failed_flag;
        self.dm_failed_flag = false;
        f
    }

    /// Allocate the next Seq. Wrapping is fine except that a
    /// rewind to an already-used (Src, Seq) pair would break both
    /// dedup and the GCM nonce uniqueness argument; persistence
    /// (stage 5) keeps the counter monotonic across reboots.
    fn next_seq(&mut self) -> u32 {
        self.seq = match self.seq.checked_add(1) {
            Some(n) => n,
            None => {
                // Exhaustion must never wrap back to old values:
                // (Src, Seq) is also the AES-GCM nonce, so reuse
                // would break both dedup and nonce uniqueness.
                // Jump to a random value -- the same fail-safe
                // as a corrupt persisted Seq (design section 8);
                // the pre-TX save persists it before any frame
                // can carry it.
                log::error!("seq exhausted; jumping to a random Seq (fail-safe)");
                (self.rng)()
            }
        };
        self.seq
    }

    pub fn seq_counter(&self) -> u32 {
        self.seq
    }

    /// Display name for a node: "name#id" when a nickname is
    /// known, "#id" otherwise (design section 9).
    fn display_name(&self, id: u8) -> String {
        match self.book.nickname_of(id) {
            Some(nick) if !nick.is_empty() => {
                format!("{}#{id}", String::from_utf8_lossy(nick))
            }
            _ => format!("#{id}"),
        }
    }

    fn push_log(&mut self, text: String, rssi_snr: Option<(i16, i16)>) -> u64 {
        if self.log.len() >= LOG_CAP {
            self.log.pop_front();
        }
        let id = self.log_next_id;
        self.log_next_id += 1;
        self.log.push_back(LogLine { id, text, rssi_snr });
        id
    }

    /// Append a delivery mark to an existing log line (the DM
    /// state machine resolves `...` into `ok` / `!` in place,
    /// design section 5).
    fn resolve_log_mark(&mut self, log_id: u64, mark: &str) {
        if let Some(line) = self.log.iter_mut().find(|l| l.id == log_id) {
            if let Some(stripped) = line.text.strip_suffix(" ...") {
                line.text = format!("{stripped} {mark}");
            }
        }
    }

    /// ACK for the DM (src, dm_seq): payload = the DM's Seq (LE),
    /// encrypted when a group key is set so a keyless node cannot
    /// forge delivery (SPEC 8.3).
    fn make_ack(&mut self, src: u8, dm_seq: u32) -> Outgoing {
        Outgoing {
            frame_type: FrameType::Ack,
            dst: src,
            seq: self.next_seq(),
            payload: dm_seq.to_le_bytes().to_vec(),
            encrypt: self.key.is_some(),
            ack_req: false,
        }
    }

    /// Remember a DM we just ACKed (first receipt) so its retries
    /// can be re-ACKed.
    fn note_acked(&mut self, src: u8, dm_seq: u32, now_ms: u64) {
        // One record per (src, seq): a DM accepted again after leaving
        // the dedup ring restarts its window instead of being shadowed
        // by a stale record.
        self.reacks.retain(|e| !(e.0 == src && e.1 == dm_seq));
        if self.reacks.len() >= REACK_MEMORY {
            self.reacks.pop_front();
        }
        self.reacks.push_back((src, dm_seq, now_ms, 0));
    }

    /// Re-ACK an authenticated retransmission of a DM already
    /// received. Fail closed against replays of captured frames:
    /// only a DM we ACKed within REACK_WINDOW_MS (longer than the
    /// sender's whole retry sequence), at most DM_MAX_ATTEMPTS - 1
    /// times; no record (never ACKed, or forgotten) = no re-ACK.
    fn reack(&mut self, src: u8, dm_seq: u32, now_ms: u64) -> Option<Outgoing> {
        let e = self.reacks.iter_mut().find(|e| e.0 == src && e.1 == dm_seq)?;
        if now_ms.saturating_sub(e.2) > REACK_WINDOW_MS || e.3 >= DM_MAX_ATTEMPTS - 1 {
            return None;
        }
        e.3 += 1;
        Some(self.make_ack(src, dm_seq))
    }

    /// Stamp our node ID onto an outgoing frame right before TX.
    pub fn stamp<'a>(&self, out: &'a Outgoing) -> Frame<'a> {
        let mut f = out.frame();
        f.src = self.id;
        f
    }

    // ---- RX routing (design section 9) ----

    /// Handle one received wire frame. Returns a frame to send in
    /// response (ACK / PONG), if any. Log lines are appended to
    /// the log model and also returned for serial mirroring.
    pub fn handle_rx(
        &mut self,
        raw: &[u8],
        rssi: i16,
        snr: i16,
        now_ms: u64,
    ) -> (Vec<String>, Option<Outgoing>) {
        let mut lines = Vec::new();
        let frame = match Frame::decode(raw) {
            Ok(f) => f,
            Err(_) => {
                self.rx_decode_fail += 1;
                return (lines, None);
            }
        };
        let (src, dst, seq, ftype) = (frame.src, frame.dst, frame.seq, frame.frame_type);
        // Node IDs are 1..=254 and the only other legal address
        // is the broadcast destination (SPEC Part 2 s4): a frame
        // with src 0 / src 0xFF / dst 0 is malformed for this
        // protocol and must not touch the counters, the dedup
        // ring, the address book, or the response path.
        if src == 0 || src == BROADCAST || dst == 0 {
            self.rx_decode_fail += 1;
            return (lines, None);
        }
        self.rx_frames += 1;
        self.last_rssi = Some(rssi);
        let encrypted = frame.flags & FLAG_ENCRYPTED != 0;
        // Keyed mode: a key is set, or one is configured but could
        // not be loaded (key_fault) -- either way the group expects
        // authenticated traffic.
        let keyed = self.key.is_some() || self.key_fault || self.kdf.is_some();
        let addressed = dst == self.id || dst == BROADCAST;
        // Frames for other nodes: liveness only. Decryption is
        // attempted only for frames addressed to me or broadcast
        // (design section 9); other nodes' frames never enter my
        // dedup ring, counters, or log.
        if !addressed {
            self.book.note_heard(src, now_ms, rssi);
            self.book_dirty = true;
            return (lines, None);
        }
        // Duplicate suppression: peek only at this point. An
        // encrypted frame is committed to the ring only AFTER
        // its tag verifies, so a forged frame cannot poison the
        // (src, seq) slot and make the genuine retransmission be
        // dropped as a duplicate.
        // A duplicate is never shown again. The one exception is an
        // ACK-requesting DM to me: the sender retries because our
        // ACK was lost, so it is authenticated below like any frame
        // and then answered with a fresh ACK only (SPEC 9, #19).
        let duplicate = self.dedup.contains(src, seq);
        if duplicate && !(ftype == FrameType::Dm && dst == self.id && frame.flags & FLAG_ACK_REQ != 0) {
            return (lines, None);
        }
        // Decrypt if needed. An undecryptable frame is counted
        // and never displayed (SPEC section 8); an undecryptable
        // HELLO is not learned either (SPEC 8.2 / decision D4).
        let mut plain_buf = [0u8; MAX_PAYLOAD_LEN];
        let payload: &[u8] = if encrypted {
            let tag = match Frame::auth_tag(raw) {
                Some(t) => t,
                None => {
                    self.note_undecryptable(&mut lines);
                    return (lines, None);
                }
            };
            let n = frame.payload.len();
            plain_buf[..n].copy_from_slice(frame.payload);
            // While a new key is being derived no key is usable:
            // the old one is being replaced, so its frames are not
            // accepted either (fail closed, like TX).
            let usable = if self.kdf.is_some() { None } else { self.key };
            match usable {
                Some(key) => match crypto::decrypt(
                    &key,
                    src,
                    seq,
                    &raw[..HEADER_LEN],
                    &mut plain_buf[..n],
                    &tag,
                ) {
                    Ok(()) => &plain_buf[..n],
                    Err(_) => {
                        self.note_undecryptable(&mut lines);
                        return (lines, None);
                    }
                },
                None => {
                    self.note_undecryptable(&mut lines);
                    return (lines, None);
                }
            }
        } else if keyed && matches!(ftype, FrameType::Chat | FrameType::Dm | FrameType::Ack) {
            // SPEC 8.3: with a group key set, anyone without the
            // key could forge these in plaintext under any Src.
            self.rx_plain_rejected += 1;
            let text = "(plaintext message dropped: group key set)".to_string();
            self.push_log(text.clone(), None);
            lines.push(text);
            return (lines, None);
        } else {
            frame.payload
        };
        if duplicate {
            return (lines, self.reack(src, seq, now_ms));
        }
        // Commit to the dedup ring only what is authenticated (or
        // everything when no key is set): an unauthenticated
        // plaintext frame must not occupy a (src, seq) slot and
        // make a later genuine encrypted frame look like a
        // duplicate (SPEC 8.3).
        if encrypted || !keyed {
            self.dedup.insert(src, seq);
        }
        self.book.note_heard(src, now_ms, rssi);
        self.book_dirty = true;
        let mut respond: Option<Outgoing> = None;
        match ftype {
            FrameType::Hello => {
                // Learn the nickname (payload may be empty =
                // presence only). Plaintext HELLOs are learned
                // normally; encrypted ones reach here only when
                // decryptable (decision D4).
                let mut nick = [0u8; jcp1_core::book::MAX_NICKNAME_LEN];
                let n = text::sanitize_ascii(payload, &mut nick);
                let before = self.book.nickname_of(src).map(|b| b.to_vec());
                self.book.learn_hello(src, &nick[..n], now_ms, rssi);
                if before.as_deref() != Some(&nick[..n]) {
                    self.book_nick_changed = true;
                }
                let text = format!("* {} is here", self.display_name(src));
                self.push_log(text.clone(), None);
                lines.push(text);
            }
            FrameType::Chat => {
                let text = format!(
                    "{}> {}",
                    self.display_name(src),
                    display_text(payload)
                );
                self.push_log(text.clone(), Some((rssi, snr)));
                lines.push(format!("{text} ({rssi} dBm / {snr} dB)"));
            }
            FrameType::Dm => {
                if dst == self.id {
                    let text = format!(
                        "dm {}> {}",
                        self.display_name(src),
                        display_text(payload)
                    );
                    self.push_log(text.clone(), Some((rssi, snr)));
                    lines.push(format!("{text} ({rssi} dBm / {snr} dB)"));
                    // ACK only when the sender asked for one
                    // (SPEC Part 2 sections 5/9: a DM in
                    // principle sets FLAG_ACK_REQ, and the ACK
                    // answers a set bit). Payload = the DM's Seq
                    // (LE), encrypted when a group key is set so
                    // a keyless node cannot forge delivery
                    // (SPEC 8.3).
                    if frame.flags & FLAG_ACK_REQ != 0 {
                        respond = Some(self.make_ack(src, seq));
                        self.note_acked(src, seq, now_ms);
                    }
                }
            }
            FrameType::Ack => {
                if dst == self.id {
                    let mut delivered: Option<(u8, u64)> = None;
                    if let Some(dm) = &self.dm {
                        if dm.outgoing.dst == src
                            && payload.len() == ACK_PAYLOAD_LEN
                            && u32::from_le_bytes(payload.try_into().unwrap()) == dm.outgoing.seq
                        {
                            delivered = Some((src, dm.log_id));
                        }
                    }
                    if let Some((from, log_id)) = delivered {
                        self.resolve_log_mark(log_id, "ok");
                        let text = format!("dm -> {} ok", self.display_name(from));
                        lines.push(text);
                        self.dm = None;
                    }
                }
            }
            FrameType::Ping => {
                // Directed and broadcast PINGs are answered
                // (design section 6.2); PONG payloads are
                // protocol values: always plaintext (section 9).
                // Only a well-formed PING (exactly the 4-byte
                // timestamp payload) earns a response -- a
                // malformed one must not spend airtime on a PONG
                // no peer would accept.
                if payload.len() == PING_PAYLOAD_LEN {
                    respond = Some(Outgoing {
                    frame_type: FrameType::Pong,
                    dst: src,
                    seq: self.next_seq(),
                        payload: payload.to_vec(),
                        encrypt: false,
                        ack_req: false,
                    });
                }
            }
            FrameType::Pong => {
                if dst == self.id {
                    if let Some(ping) = &self.ping {
                        // A broadcast ping (ping all) is answered
                        // by whoever heard it: accept any source.
                        // Directed pings keep the exact-source check.
                        if (ping.dst == src || ping.dst == BROADCAST)
                            && payload.len() == PING_PAYLOAD_LEN
                        {
                            let sent = u32::from_le_bytes(payload.try_into().unwrap());
                            let rtt = (now_ms as u32).wrapping_sub(sent);
                            let text = format!(
                                "PONG from {} rtt {} ms",
                                self.display_name(src),
                                rtt
                            );
                            self.push_log(text.clone(), Some((rssi, snr)));
                            lines.push(format!("{text} ({rssi} dBm / {snr} dB)"));
                            self.ping = None;
                        }
                    }
                }
            }
        }
        (lines, respond)
    }

    /// Count an undecryptable frame and log the design-section-5
    /// line (the body is never shown).
    fn note_undecryptable(&mut self, lines: &mut Vec<String>) {
        self.rx_undecryptable += 1;
        let text = "(encrypted frame, cannot decrypt)".to_string();
        self.push_log(text.clone(), None);
        lines.push(text);
    }

    // ---- DM / PING timers ----

    /// Called regularly by the main loop. Handles DM retries and
    /// the final no-ACK failure; returns a frame to (re)send.
    pub fn tick(&mut self, now_ms: u64, lines: &mut Vec<String>) -> Option<Outgoing> {
        // PING timeout: 3 s without a PONG is a loss (log only).
        if let Some(ping) = &self.ping {
            if now_ms.saturating_sub(ping.sent_ms) > 3000 {
                let text = format!("PING to {}: no reply", self.display_name(ping.dst));
                self.push_log(text.clone(), None);
                lines.push(text);
                self.ping = None;
            }
        }
        // DM state machine (design section 6.3): wait 1.5 s for
        // the ACK; on timeout, retry after 800 ms + jitter, up to
        // 2 retries; after the last timeout, mark `!`.
        let mut resend: Option<Outgoing> = None;
        let mut failed: Option<(u8, u64)> = None;
        if let Some(dm) = self.dm.as_mut() {
            if dm.attempts < DM_MAX_ATTEMPTS && now_ms >= dm.retry_at_ms {
                dm.attempts += 1;
                dm.last_sent_ms = now_ms;
                dm.ack_deadline_ms = now_ms + DM_ACK_WAIT_MS;
                dm.retry_at_ms = dm.ack_deadline_ms + DM_RETRY_BASE_MS + jitter_ms(self.rng);
                resend = Some(dm.outgoing.clone());
            } else if dm.attempts >= DM_MAX_ATTEMPTS && now_ms >= dm.ack_deadline_ms {
                failed = Some((dm.outgoing.dst, dm.log_id));
            }
        }
        if let Some((dst, log_id)) = failed {
            self.resolve_log_mark(log_id, "!");
            let text = format!("dm -> {} ! (no ACK)", self.display_name(dst));
            lines.push(text);
            self.dm_failed_flag = true;
            self.dm = None;
        }
        resend
    }

    /// Record that an outgoing frame was actually transmitted
    /// (the caller reports the gated_tx outcome). Starts the DM
    /// retry clock for DM frames and logs our own messages
    /// (design section 5: `me>` / `dm me>` lines).
    pub fn note_tx_result(&mut self, out: &Outgoing, sent: bool, now_ms: u64) {
        if sent {
            self.tx_sent += 1;
        } else {
            self.tx_failed += 1;
        }
        match out.frame_type {
            FrameType::Chat => {
                if sent {
                    let text = format!("me> {}", String::from_utf8_lossy(&out.payload));
                    self.push_log(text, None);
                }
            }
            FrameType::Dm => {
                if sent && self.dm.is_none() {
                    let text = format!(
                        "dm me> {}: {} ...",
                        self.display_name(out.dst),
                        String::from_utf8_lossy(&out.payload)
                    );
                    let log_id = self.push_log(text, None);
                    self.dm = Some(DmState {
                        outgoing: out.clone(),
                        attempts: 1,
                        last_sent_ms: now_ms,
                        ack_deadline_ms: now_ms + DM_ACK_WAIT_MS,
                        retry_at_ms: now_ms + DM_ACK_WAIT_MS + DM_RETRY_BASE_MS + jitter_ms(self.rng),
                        log_id,
                    });
                }
                // A failed initial send starts no retry clock (the
                // frame never went out); a failed retry leaves the
                // state machine to its deadline.
            }
            FrameType::Ping => {
                if sent {
                    self.ping = Some(PingState {
                        dst: out.dst,
                        sent_ms: now_ms,
                    });
                }
            }
            _ => {}
        }
    }

    // ---- Composition + settings (shared by serial and UI) ----

    /// Compose a CHAT (broadcast) or DM frame from user text.
    pub fn compose_text(
        &mut self,
        frame_type: FrameType,
        dst: u8,
        text: &str,
    ) -> Result<Outgoing, String> {
        let payload = self.make_text_payload(text)?;
        Ok(Outgoing {
            frame_type,
            dst,
            seq: self.next_seq(),
            payload,
            encrypt: self.key.is_some(),
            ack_req: frame_type == FrameType::Dm,
        })
    }

    /// Compose a HELLO. Encrypted whenever a key is set, unless
    /// `plain` selects the explicit plaintext action (D4).
    pub fn compose_hello(&mut self, plain: bool) -> Outgoing {
        Outgoing {
            frame_type: FrameType::Hello,
            dst: BROADCAST,
            seq: self.next_seq(),
            payload: self.nickname.clone(),
            encrypt: !plain && self.key.is_some(),
            ack_req: false,
        }
    }

    /// Compose a PING to `dst` (payload = our ms timestamp).
    /// PING/PONG/ACK payloads are protocol values and stay
    /// unencrypted so link checks work across key/no-key mixes
    /// (design section 9).
    pub fn compose_ping(&mut self, dst: u8, now_ms: u64) -> Outgoing {
        let mut payload = Vec::with_capacity(PING_PAYLOAD_LEN);
        payload.extend_from_slice(&(now_ms as u32).to_le_bytes());
        Outgoing {
            frame_type: FrameType::Ping,
            dst,
            seq: self.next_seq(),
            payload,
            encrypt: false,
            ack_req: false,
        }
    }

    pub fn dm_pending(&self) -> bool {
        self.dm.is_some()
    }

    pub fn set_id(&mut self, id: u8) {
        self.id = id;
    }

    /// Set the nickname from raw user text (sanitised, <= 12 B).
    pub fn set_nickname(&mut self, text: &str) {
        let mut buf = [0u8; jcp1_core::book::MAX_NICKNAME_LEN];
        let n = text::sanitize_ascii(text.as_bytes(), &mut buf);
        self.nickname = buf[..n].to_vec();
    }

    pub fn set_channel(&mut self, channel: u8) {
        self.channel = channel;
    }

    /// Start deriving the group key from a passphrase. The
    /// passphrase is consumed here (only the keyed HMAC state is
    /// kept); it is never stored or logged anywhere. The key takes
    /// effect when [`Chat::kdf_step`] reports completion.
    pub fn set_key_from_passphrase(&mut self, passphrase: &str) {
        self.kdf = Some(crypto::KeyDerivation::new(passphrase.as_bytes()));
    }

    /// Advance a pending key derivation by one slice. Returns true
    /// exactly once, when the new key has just taken effect (the
    /// caller then persists the config).
    pub fn kdf_step(&mut self) -> bool {
        // ~1000 iterations is about 100 ms on the ESP32-S3.
        const SLICE: u32 = 1_000;
        let Some(job) = self.kdf.as_mut() else {
            return false;
        };
        match job.step(SLICE) {
            Some(key) => {
                self.key = Some(key);
                self.key_fault = false;
                self.kdf = None;
                true
            }
            None => false,
        }
    }

    /// Key derivation progress in percent, while one is running.
    pub fn kdf_percent(&self) -> Option<u32> {
        self.kdf
            .as_ref()
            .map(|j| j.progress() * 100 / crypto::KDF_ITERATIONS)
    }

    pub fn clear_key(&mut self) {
        self.key = None;
        self.key_fault = false;
        self.kdf = None;
    }

    /// Latch the key fault (boot-time cfg/gkey mismatch).
    pub fn set_key_fault(&mut self) {
        self.key_fault = true;
    }

    pub fn key_fault(&self) -> bool {
        self.key_fault
    }

    /// Stage-5 store hook: replace the whole persisted identity
    /// state at boot.
    pub fn restore_identity(
        &mut self,
        id: u8,
        nickname: Vec<u8>,
        channel: u8,
        key: Option<[u8; crypto::KEY_LEN]>,
        seq: u32,
    ) {
        self.id = id;
        // The nickname reaches the UI verbatim; sanitise the
        // restored bytes so a corrupt-but-length-valid NVS blob
        // cannot smuggle non-ASCII/control bytes into the
        // display path.
        let mut nick = [0u8; jcp1_core::book::MAX_NICKNAME_LEN];
        let n = text::sanitize_ascii(&nickname, &mut nick);
        self.nickname = nick[..n].to_vec();
        self.channel = channel;
        self.key = key;
        self.seq = seq;
    }

    /// Stage-5 store hook: replace the address book at boot.
    pub fn restore_book(&mut self, book: AddressBook) {
        self.book = book;
    }

    // ---- Serial commands (design section 10) ----

    pub fn handle_command(&mut self, line: &str, now_ms: u64) -> CmdResult {
        let mut r = CmdResult::default();
        let line = line.trim();
        if line.is_empty() {
            return r;
        }
        let (cmd, rest) = match line.split_once(char::is_whitespace) {
            Some((c, rest)) => (c, rest.trim_start()),
            None => (line, ""),
        };
        match cmd {
            "status" => r.action = Some(Action::ShowStatus),
            "help" => {
                r.replies.push(
                    "commands: status | id <1-254> | name <text> | ch <0-7> | key <passphrase> | key off | hello | hello plain | send <text> | dm <id> <text> | ping <id> | ping all | peers"
                        .to_string(),
                );
            }
            "id" => match rest.parse::<u8>() {
                Ok(n) if (1..=254).contains(&n) => {
                    self.set_id(n);
                    r.replies.push(format!("node ID set to {n}"));
                    r.action = Some(Action::Persist);
                }
                _ => r.replies.push("id: expected 1..=254".to_string()),
            },
            "name" => {
                self.set_nickname(rest);
                r.replies.push(format!(
                    "nickname set to \"{}\"",
                    String::from_utf8_lossy(&self.nickname)
                ));
                r.action = Some(Action::Persist);
            }
            "ch" => match rest.parse::<u8>() {
                Ok(n) if n <= 7 => {
                    // The mutation is deferred: the caller retunes
                    // the radio first and applies the new channel
                    // to Chat only on success, so the reported /
                    // persisted channel can never diverge from
                    // the hardware.
                    r.action = Some(Action::SetChannel(n));
                }
                _ => r.replies.push("ch: expected 0..=7".to_string()),
            },
            "key" => {
                // Design section 10 syntax: `key <passphrase>`
                // sets, `key off` clears. The passphrase itself is
                // never echoed (the reply only states the fact).
                if rest == "off" {
                    self.clear_key();
                    r.replies.push("group key cleared".to_string());
                    r.action = Some(Action::Persist);
                } else if !rest.is_empty() {
                    self.set_key_from_passphrase(rest);
                    r.replies.push(
                        "deriving group key (about 20 s; passphrase not stored)...".to_string(),
                    );
                } else {
                    r.replies.push(
                        "key: expected \"key <passphrase>\" or \"key off\"".to_string(),
                    );
                }
            }
            "hello" => {
                let plain = rest == "plain";
                if !plain && !rest.is_empty() {
                    r.replies
                        .push("hello: expected no argument, or \"plain\"".to_string());
                } else {
                    r.send = Some(self.compose_hello(plain));
                }
            }
            "send" => {
                if rest.is_empty() {
                    r.replies.push("send: expected text".to_string());
                } else {
                    match self.compose_text(FrameType::Chat, BROADCAST, rest) {
                        Ok(out) => r.send = Some(out),
                        Err(msg) => r.replies.push(msg),
                    }
                }
            }
            "dm" => {
                if self.dm.is_some() {
                    r.replies.push("dm: a DM is already awaiting its ACK".to_string());
                } else {
                    match rest.split_once(char::is_whitespace) {
                        Some((id_str, text_str)) => match id_str.parse::<u8>() {
                            Ok(dst) if (1..=254).contains(&dst) => {
                                match self.compose_text(FrameType::Dm, dst, text_str) {
                                    Ok(out) => r.send = Some(out),
                                    Err(msg) => r.replies.push(msg),
                                }
                            }
                            _ => r.replies.push("dm: expected a node ID 1..=254".to_string()),
                        },
                        None => r
                            .replies
                            .push("dm: expected \"dm <id> <text>\"".to_string()),
                    }
                }
            }
            "ping" => {
                if rest == "all" {
                    // Broadcast link check (design section 10).
                    r.send = Some(self.compose_ping(BROADCAST, now_ms));
                } else {
                    match rest.parse::<u8>() {
                        Ok(dst) if (1..=254).contains(&dst) => {
                            r.send = Some(self.compose_ping(dst, now_ms));
                        }
                        _ => r.replies
                            .push("ping: expected a node ID 1..=254, or \"all\"".to_string()),
                    }
                }
            }
            "peers" => {
                if self.book.is_empty() {
                    r.replies.push("peers: (none heard yet)".to_string());
                } else {
                    let mut entries: Vec<_> = self.book.iter().collect();
                    entries.sort_by_key(|e| e.id);
                    for e in entries {
                        let age_s = now_ms.saturating_sub(e.last_heard_ms) / 1000;
                        r.replies.push(format!(
                            "#{:<3} {:<12} last {}s ago, rssi {} dBm",
                            e.id,
                            String::from_utf8_lossy(e.nickname()),
                            age_s,
                            e.last_rssi
                        ));
                    }
                }
            }
            _ => {
                r.replies.push(format!("unknown command \"{cmd}\" (try: help)"));
            }
        }
        r
    }

    /// Sanitise user text into a frame payload, applying the
    /// encrypted/unencrypted length budget (jcp1-core text rules).
    fn make_text_payload(&self, s: &str) -> Result<Vec<u8>, String> {
        let limit = text::max_text_len(self.key.is_some());
        // Sanitise uncapped first: a composed message is never
        // silently truncated (design section 10) -- over-limit
        // input is rejected and the caller keeps the text.
        let mut buf = vec![0u8; s.len()];
        let n = text::sanitize_ascii(s.as_bytes(), &mut buf);
        if n == 0 {
            return Err("text is empty after ASCII sanitising".to_string());
        }
        if n > limit {
            return Err(format!(
                "message too long: {n} bytes after sanitising (max {limit}); not sent"
            ));
        }
        buf.truncate(n);
        Ok(buf)
    }

    /// The chat-side status lines; the caller appends radio
    /// (budget/PHY) lines and prints everything.
    pub fn status_lines(&self, now_ms: u64) -> Vec<String> {
        let freq = jcp1_core::phy::channel_freq_hz(self.channel).unwrap_or(0);
        vec![
            format!(
                "node #{} \"{}\"  ch {} ({}.{} MHz)  seq {}",
                self.id,
                String::from_utf8_lossy(&self.nickname),
                self.channel,
                freq / 1_000_000,
                (freq % 1_000_000) / 100_000,
                self.seq
            ),
            format!(
                "group key: {}  peers known: {}",
                if self.key_fault {
                    "FAULT (cfg/key mismatch; TX blocked until re-set or cleared)"
                } else if self.key.is_some() {
                    "set"
                } else {
                    "not set"
                },
                self.book.len()
            ),
            format!(
                "rx: {} ok, {} decode fail, {} undecryptable, {} plain dropped | tx: {} sent, {} failed",
                self.rx_frames, self.rx_decode_fail, self.rx_undecryptable,
                self.rx_plain_rejected, self.tx_sent, self.tx_failed
            ),
            format!("uptime: {} s", now_ms / 1000),
        ]
    }
}

/// Small random jitter (0..=200 ms) for DM retry spacing.
fn jitter_ms(rng: fn() -> u32) -> u64 {
    u64::from(rng() % 201)
}

#[cfg(test)]
mod tests {
    use super::*;
    use jcp1_core::frame::MAX_FRAME_LEN;

    fn rng() -> u32 {
        7
    }

    fn keyed(id: u8) -> Chat {
        let mut c = Chat::new(id, 4, 100, rng);
        c.set_key_from_passphrase("correct horse battery staple");
        while !c.kdf_step() {}
        assert!(c.key_set());
        c
    }

    /// What the TX funnel puts on the air for `out` from `from`.
    fn wire(from: &Chat, out: &Outgoing) -> Vec<u8> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = encode_wire(&from.stamp(out), from.key(), &mut buf).unwrap();
        buf[..n].to_vec()
    }

    #[test]
    fn encrypted_dm_and_ack_round_trip() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        let dm = a.compose_text(FrameType::Dm, 2, "hi").unwrap();
        assert!(dm.encrypt && dm.ack_req);
        let raw = wire(&a, &dm);
        a.note_tx_result(&dm, true, 0);
        assert!(a.dm_pending());

        let (lines, ack) = b.handle_rx(&raw, -50, 10, 10);
        assert!(lines[0].starts_with("dm #1> hi"), "{lines:?}");
        let ack = ack.expect("DM with ACK_REQ is acknowledged");
        assert!(ack.frame_type == FrameType::Ack && ack.encrypt && ack.dst == 1);

        let (lines, none) = a.handle_rx(&wire(&b, &ack), -50, 10, 20);
        assert!(none.is_none());
        assert_eq!(lines, vec!["dm -> #2 ok".to_string()]);
        assert!(!a.dm_pending());
        assert!(a.log_lines().back().unwrap().text.ends_with(" ok"));
        assert_eq!((a.rx_undecryptable, b.rx_undecryptable), (0, 0));
    }

    #[test]
    fn wrong_key_is_undecryptable_and_not_acked() {
        let mut a = keyed(1);
        let mut b = Chat::new(2, 4, 100, rng);
        b.set_key_from_passphrase("another passphrase");
        while !b.kdf_step() {}
        let dm = a.compose_text(FrameType::Dm, 2, "hi").unwrap();
        let (_, ack) = b.handle_rx(&wire(&a, &dm), -50, 10, 0);
        assert!(ack.is_none());
        assert_eq!(b.rx_undecryptable, 1);
    }

    #[test]
    fn keyed_node_drops_plaintext_chat() {
        let mut plain = Chat::new(1, 4, 100, rng);
        let mut b = keyed(2);
        let out = plain.compose_text(FrameType::Chat, BROADCAST, "spoof").unwrap();
        assert!(!out.encrypt);
        let (_, resp) = b.handle_rx(&wire(&plain, &out), -50, 10, 0);
        assert!(resp.is_none());
        assert_eq!(b.rx_plain_rejected, 1);
    }

    #[test]
    fn unacked_dm_is_retried_twice_then_marked_failed() {
        let mut a = Chat::new(1, 4, 100, rng);
        let dm = a.compose_text(FrameType::Dm, 9, "anyone").unwrap();
        a.note_tx_result(&dm, true, 0);
        let mut lines = Vec::new();
        let mut resends = 0;
        let mut t = 0;
        while a.dm_pending() && t < 20_000 {
            if let Some(r) = a.tick(t, &mut lines) {
                assert_eq!(r.seq, dm.seq, "a retry reuses the Seq");
                resends += 1;
            }
            t += 10;
        }
        assert_eq!(resends, 2);
        assert!(a.take_dm_failure());
        assert!(a.log_lines().back().unwrap().text.ends_with(" !"));
    }

    #[test]
    fn tampered_header_fails_authentication() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        let out = a.compose_text(FrameType::Chat, BROADCAST, "aad").unwrap();
        let mut raw = wire(&a, &out);
        raw[5] = 2; // dst 0xFF -> 2: still addressed to b, header now differs
        let _ = b.handle_rx(&raw, -50, 10, 0);
        assert_eq!(b.rx_undecryptable, 1, "the header is authenticated (AAD)");
    }

    #[test]
    fn lost_ack_is_recovered_by_reacking_the_retry() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        let dm = a.compose_text(FrameType::Dm, 2, "again").unwrap();
        let raw = wire(&a, &dm);
        a.note_tx_result(&dm, true, 0);
        let (_, first_ack) = b.handle_rx(&raw, -50, 10, 0);
        assert!(first_ack.is_some()); // ...and suppose it is lost on air
        // The retry is the same frame: not shown again, but ACKed.
        let (lines, ack) = b.handle_rx(&raw, -50, 10, 2500);
        assert!(lines.is_empty(), "a duplicate is never displayed: {lines:?}");
        let ack = ack.expect("retry of an ACK-requesting DM is re-ACKed");
        assert_eq!(b.log_lines().len(), 1);
        let (lines, _) = a.handle_rx(&wire(&b, &ack), -50, 10, 2600);
        assert_eq!(lines, vec!["dm -> #2 ok".to_string()]);
    }

    #[test]
    fn replayed_dm_is_reacked_at_most_twice() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        let dm = a.compose_text(FrameType::Dm, 2, "replay").unwrap();
        let raw = wire(&a, &dm);
        assert!(b.handle_rx(&raw, -50, 10, 0).1.is_some());
        let reacks = (0..5).filter(|i| b.handle_rx(&raw, -50, 10, 100 * i).1.is_some()).count();
        assert_eq!(reacks, 2);
    }

    #[test]
    fn reacks_are_windowed_and_capped() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        // Replayed after the retry window: no ACK.
        let dm = a.compose_text(FrameType::Dm, 2, "old").unwrap();
        let raw = wire(&a, &dm);
        assert!(b.handle_rx(&raw, -50, 10, 0).1.is_some());
        assert!(b.handle_rx(&raw, -50, 10, REACK_WINDOW_MS + 1).1.is_none());
        // Within the window, a whole dedup ring of captured DMs
        // replayed in rotation draws at most 2 re-ACKs each.
        let raws: Vec<Vec<u8>> = (0..REACK_MEMORY - 1)
            .map(|i| {
                let dm = a.compose_text(FrameType::Dm, 2, &format!("m{i}")).unwrap();
                wire(&a, &dm)
            })
            .collect();
        for r in &raws {
            assert!(b.handle_rx(r, -50, 10, 20_000).1.is_some());
        }
        let total: usize = (0..5)
            .map(|_| raws.iter().filter(|r| b.handle_rx(r, -50, 10, 20_100).1.is_some()).count())
            .sum();
        assert_eq!(total, 2 * raws.len());
    }

    /// spec/test-vectors/v1.json, case "dm_ack_and_reack".
    #[test]
    fn dm_ack_and_reack_match_the_vector() {
        let v = include_str!("../../../spec/test-vectors/v1.json");
        let field = |key: &str| -> Vec<u8> {
            // The case object around its name (keys are sorted).
            let at = v.find("\"dm_ack_and_reack\"").expect("case present");
            let start = v[..at].rfind("\n  {").unwrap();
            let rest = &v[start..at + v[at..].find("\n  }").unwrap()];
            let i = rest.find(&format!("\"{key}\": \"")).expect(key) + key.len() + 5;
            let hex = &rest[i..i + rest[i..].find('"').unwrap()];
            (0..hex.len()).step_by(2).map(|k| u8::from_str_radix(&hex[k..k + 2], 16).unwrap()).collect()
        };
        let dm = field("wire_hex");
        let mut b = Chat::new(2, 4, 0x0F, rng);
        let ack_bytes = |b: &Chat, out: &Outgoing| {
            let mut buf = [0u8; MAX_FRAME_LEN];
            let n = encode_wire(&b.stamp(out), None, &mut buf).unwrap();
            buf[..n].to_vec()
        };
        let (lines, ack) = b.handle_rx(&dm, -50, 10, 0);
        assert_eq!(lines.len(), 1);
        assert_eq!(ack_bytes(&b, &ack.unwrap()), field("response_wire_hex"));
        let (lines, ack) = b.handle_rx(&dm, -50, 10, 2500);
        assert!(lines.is_empty());
        assert_eq!(ack_bytes(&b, &ack.unwrap()), field("duplicate_response_wire_hex"));
    }

    #[test]
    fn duplicate_chat_and_unauthenticated_dm_are_not_acked() {
        let (mut a, mut b) = (keyed(1), keyed(2));
        let chat = a.compose_text(FrameType::Chat, BROADCAST, "once").unwrap();
        let raw = wire(&a, &chat);
        b.handle_rx(&raw, -50, 10, 0);
        assert!(b.handle_rx(&raw, -50, 10, 10).1.is_none());
        // A tampered copy of a received DM fails authentication: no ACK.
        let dm = a.compose_text(FrameType::Dm, 2, "x").unwrap();
        let mut raw = wire(&a, &dm);
        assert!(b.handle_rx(&raw, -50, 10, 20).1.is_some());
        let last = raw.len() - 1;
        raw[last] ^= 1;
        assert!(b.handle_rx(&raw, -50, 10, 30).1.is_none());
        assert_eq!(b.rx_undecryptable, 1);
    }

    #[test]
    fn encrypted_frame_without_key_is_refused() {
        let mut a = keyed(1);
        let out = a.compose_text(FrameType::Chat, BROADCAST, "x").unwrap();
        let mut buf = [0u8; MAX_FRAME_LEN];
        assert_eq!(encode_wire(&a.stamp(&out), None, &mut buf), Err(WireError::NoKey));
    }
}
