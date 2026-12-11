//! Transmission gate (spec section 6).
//!
//! Every transmission must pass these checks. The carrier-sense (LBT)
//! measurement itself is platform code; this module owns the thresholds,
//! the time-on-air limit and the cumulative airtime budget.

use crate::phy;

/// Reject frames whose time-on-air is at or above this limit
/// (regulatory limit is 400 ms; margin included).
pub const TOA_LIMIT_MS: u32 = 350;
/// Carrier-sense threshold: at or above this RSSI the channel is busy.
pub const LBT_THRESHOLD_DBM: i16 = -80;
/// Cumulative TX budget per rolling hour, all channels combined.
pub const BUDGET_TOTAL_MS: u32 = 720_000;
/// Cumulative TX budget per rolling hour, per single channel.
pub const BUDGET_PER_CHANNEL_MS: u32 = 360_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GateError {
    ToaExceeded,
    BudgetTotalExceeded,
    BudgetChannelExceeded,
}

/// Check the time-on-air for a frame of `frame_len` bytes under the
/// default PHY profile. Returns the ToA in ms on success.
pub fn check_toa(frame_len: usize) -> Result<u32, GateError> {
    let toa = phy::time_on_air_ms(
        phy::SPREADING_FACTOR,
        phy::BANDWIDTH_KHZ,
        phy::CODING_RATE,
        frame_len,
    );
    if toa >= TOA_LIMIT_MS {
        Err(GateError::ToaExceeded)
    } else {
        Ok(toa)
    }
}

/// If the first sample set reads busy but its spread is at least
/// this wide (dB), the set contradicts itself -- it may be one
/// transient sample among quiet ones -- and a second set is taken
/// before deciding (design doc section 7). A narrower spread is
/// consistent energy: busy, no second set.
pub const LBT_OUTLIER_SPREAD_DB: i16 = 10;

/// Outcome of the two-set LBT decision procedure. Platform code
/// only samples RSSI; the decision itself lives here so every
/// platform applies exactly the same rule.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LbtStep {
    /// Channel is clear: proceed to transmit.
    Clear,
    /// Channel is busy: do not transmit.
    Busy,
    /// First set was busy but self-contradictory: wait for the
    /// channel to settle and take a second set, then call
    /// [`lbt_decide_second`].
    Resample,
    /// A set produced no valid samples at all: the measurement
    /// failed. Never treated as clear -- the transmission is
    /// skipped.
    MeasurementFailed,
}

/// Summarise one sample set: (max, spread) over the valid samples,
/// or `None` when the set has no valid samples. Platform code
/// discards invalid samples (on SX1262, raw 0x00) before calling.
fn set_summary(valid: &[i16]) -> Option<(i16, i16)> {
    let max = *valid.iter().max()?;
    let min = *valid.iter().min()?;
    Some((max, max - min))
}

/// Decide from the first LBT sample set (valid samples only).
///
/// - set max below the threshold -> [`LbtStep::Clear`]
/// - set max at/above the threshold with a narrow spread ->
///   [`LbtStep::Busy`] (consistent energy; no second set)
/// - set max at/above the threshold with a wide spread ->
///   [`LbtStep::Resample`] (possible single-sample transient)
/// - no valid samples -> [`LbtStep::MeasurementFailed`]
pub fn lbt_decide_first(valid: &[i16]) -> LbtStep {
    match set_summary(valid) {
        None => LbtStep::MeasurementFailed,
        Some((max, _)) if max < LBT_THRESHOLD_DBM => LbtStep::Clear,
        Some((_, spread)) if spread < LBT_OUTLIER_SPREAD_DB => LbtStep::Busy,
        Some(_) => LbtStep::Resample,
    }
}

/// Decide from the second LBT sample set, taken after a settle
/// delay when the first set was busy but self-contradictory. The
/// second set is taken at face value: a genuine signal at or above
/// the threshold persists into it and still blocks the
/// transmission. No third set is ever taken.
pub fn lbt_decide_second(valid: &[i16]) -> LbtStep {
    match set_summary(valid) {
        None => LbtStep::MeasurementFailed,
        Some((max, _)) if max < LBT_THRESHOLD_DBM => LbtStep::Clear,
        Some(_) => LbtStep::Busy,
    }
}

const MINUTE_MS: u64 = 60_000;
// One bucket per minute. A bucket is keyed by the minute its usage
// was recorded in, so with N buckets the newest usage of the oldest
// bucket stays counted for only N-1 minutes + 1 ms. 62 buckets keep
// every recording counted for more than 61 minutes: a full hour after
// the actual transmission, which can start up to about a second after
// the recording (LBT backoff). Over-restricts by at most 2 minutes.
const BUCKETS: usize = 62;
/// Bucket count of the original (v1, 60-bucket) snapshot layout;
/// restore still accepts it so an upgrade keeps the saved usage.
const LEGACY_BUCKETS: usize = 60;

#[derive(Clone, Copy)]
struct MinuteBucket {
    /// Minute index (now_ms / 60_000); u64::MAX marks an unused bucket.
    minute: u64,
    total_ms: u32,
    per_channel_ms: [u32; 8],
}

impl MinuteBucket {
    const fn empty() -> Self {
        Self {
            minute: u64::MAX,
            total_ms: 0,
            per_channel_ms: [0; 8],
        }
    }
}

/// Rolling one-hour airtime budget tracker, aggregated per minute.
pub struct Budget {
    buckets: [MinuteBucket; BUCKETS],
}

impl Default for Budget {
    fn default() -> Self {
        Self::new()
    }
}

impl Budget {
    pub const fn new() -> Self {
        Self {
            buckets: [MinuteBucket::empty(); BUCKETS],
        }
    }

    fn in_window(bucket_minute: u64, now_minute: u64) -> bool {
        bucket_minute != u64::MAX
            && now_minute >= bucket_minute
            && now_minute - bucket_minute < BUCKETS as u64
    }

    fn used_ms(&self, now_ms: u64, channel: Option<u8>) -> u32 {
        let now_minute = now_ms / MINUTE_MS;
        let mut total = 0u32;
        for b in &self.buckets {
            if Self::in_window(b.minute, now_minute) {
                total += match channel {
                    None => b.total_ms,
                    Some(ch) => b.per_channel_ms[ch as usize],
                };
            }
        }
        total
    }

    /// Check a prospective transmission against the budget and, if it
    /// fits, record it. Platform code calls this immediately before TX.
    pub fn check_and_record(
        &mut self,
        now_ms: u64,
        channel: u8,
        toa_ms: u32,
    ) -> Result<(), GateError> {
        if self.used_ms(now_ms, None) + toa_ms >= BUDGET_TOTAL_MS {
            return Err(GateError::BudgetTotalExceeded);
        }
        if self.used_ms(now_ms, Some(channel)) + toa_ms >= BUDGET_PER_CHANNEL_MS {
            return Err(GateError::BudgetChannelExceeded);
        }
        let minute = now_ms / MINUTE_MS;
        // Find this minute's bucket, else reuse an empty bucket, else the
        // oldest (smallest-minute) bucket.
        let mut idx = self.buckets.iter().position(|b| b.minute == minute);
        if idx.is_none() {
            idx = self.buckets.iter().position(|b| b.minute == u64::MAX);
        }
        if idx.is_none() {
            let mut oldest = 0usize;
            for i in 1..BUCKETS {
                if self.buckets[i].minute < self.buckets[oldest].minute {
                    oldest = i;
                }
            }
            idx = Some(oldest);
        }
        let b = &mut self.buckets[idx.unwrap()];
        if b.minute != minute {
            *b = MinuteBucket::empty();
            b.minute = minute;
        }
        b.total_ms += toa_ms;
        b.per_channel_ms[channel as usize] += toa_ms;
        Ok(())
    }

    /// Total airtime (ms) currently counted in the rolling hour,
    /// all channels combined.
    pub fn used_total_ms(&self, now_ms: u64) -> u32 {
        self.used_ms(now_ms, None)
    }

    /// A budget whose full allowance is already consumed at
    /// `now_ms`. Fail-safe state for "usage was saved but cannot be
    /// read back": every transmission is rejected for one hour,
    /// because unknown usage must never be assumed to be zero.
    pub fn exhausted(now_ms: u64) -> Self {
        let mut b = Self::new();
        let bucket = &mut b.buckets[0];
        bucket.minute = now_ms / MINUTE_MS;
        bucket.total_ms = BUDGET_TOTAL_MS;
        bucket.per_channel_ms = [BUDGET_PER_CHANNEL_MS; 8];
        b
    }

    /// Serialize the usage still inside the rolling hour at `now_ms`
    /// into `out` (needs [`BUDGET_SNAPSHOT_LEN`] bytes). Buckets that
    /// have aged out of the window are pruned (stored as unused).
    /// Returns the number of bytes written, or `None` if `out` is
    /// too small.
    pub fn snapshot(&self, now_ms: u64, out: &mut [u8]) -> Option<usize> {
        if out.len() < BUDGET_SNAPSHOT_LEN {
            return None;
        }
        out[0..4].copy_from_slice(&SNAPSHOT_MAGIC);
        out[4] = SNAPSHOT_VERSION;
        out[5] = BUCKETS as u8;
        let now_minute = now_ms / MINUTE_MS;
        let mut pos = 6;
        for b in &self.buckets {
            let (minute, total_ms, per_channel_ms) =
                if Self::in_window(b.minute, now_minute) {
                    (b.minute, b.total_ms, b.per_channel_ms)
                } else {
                    (u64::MAX, 0, [0; 8])
                };
            out[pos..pos + 8].copy_from_slice(&minute.to_le_bytes());
            pos += 8;
            out[pos..pos + 4].copy_from_slice(&total_ms.to_le_bytes());
            pos += 4;
            for v in per_channel_ms {
                out[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
                pos += 4;
            }
        }
        Some(pos)
    }

    /// Rebuild a budget from [`Budget::snapshot`] bytes.
    ///
    /// The caller's clock is a per-boot monotonic clock with no
    /// relation to the clock of the boot that produced the snapshot,
    /// and there is no trusted wall clock, so the age of the saved
    /// usage is unknowable. Restore therefore RE-ANCHORS: all saved
    /// usage is collapsed into the current minute at `now_ms`, as if
    /// it had just been transmitted, and counts in full for a whole
    /// hour after the restore. That can over-restrict (usage that
    /// was almost an hour old gets a fresh hour) but can never
    /// under-count, which is the only safe direction for a
    /// regulatory limit.
    pub fn restore(data: &[u8], now_ms: u64) -> Result<Self, SnapshotError> {
        if data.len() < 6 {
            return Err(SnapshotError::BadLength);
        }
        if data[0..4] != SNAPSHOT_MAGIC {
            return Err(SnapshotError::BadMagic);
        }
        let buckets = data[5] as usize;
        if data[4] != SNAPSHOT_VERSION || (buckets != BUCKETS && buckets != LEGACY_BUCKETS) {
            return Err(SnapshotError::BadVersion);
        }
        if data.len() != 6 + buckets * 44 {
            return Err(SnapshotError::BadLength);
        }
        let mut total_ms = 0u32;
        let mut per_channel_ms = [0u32; 8];
        let mut pos = 6;
        for _ in 0..buckets {
            let minute = u64::from_le_bytes(data[pos..pos + 8].try_into().unwrap());
            pos += 8;
            let bucket_total = u32::from_le_bytes(data[pos..pos + 4].try_into().unwrap());
            pos += 4;
            let mut bucket_per_channel = [0u32; 8];
            for v in &mut bucket_per_channel {
                *v = u32::from_le_bytes(data[pos..pos + 4].try_into().unwrap());
                pos += 4;
            }
            if minute != u64::MAX {
                total_ms = total_ms.saturating_add(bucket_total);
                for (acc, v) in per_channel_ms.iter_mut().zip(bucket_per_channel) {
                    *acc = acc.saturating_add(v);
                }
            }
        }
        let mut b = Self::new();
        if total_ms > 0 {
            let bucket = &mut b.buckets[0];
            bucket.minute = now_ms / MINUTE_MS;
            bucket.total_ms = total_ms;
            bucket.per_channel_ms = per_channel_ms;
        }
        Ok(b)
    }
}

// ---- Budget persistence ----
//
// Platform code persists the budget across reboots with
// Budget::snapshot / Budget::restore (the ESP32 firmware stores the
// blob in NVS, saving on every recorded transmission and restoring
// before the first transmission of the next boot). The snapshot
// format is deliberately a faithful copy of the live buckets
// (absolute minute keys of the producing boot); the conservative
// re-anchoring policy lives in restore(), not in the format.

/// Length in bytes of a serialized [`Budget`] snapshot:
/// 6-byte header + 62 buckets x (8 + 4 + 8 x 4) bytes.
pub const BUDGET_SNAPSHOT_LEN: usize = 6 + BUCKETS * 44;

const SNAPSHOT_MAGIC: [u8; 4] = *b"JCPB";
const SNAPSHOT_VERSION: u8 = 1;

/// Why a [`Budget`] snapshot could not be restored.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SnapshotError {
    /// Blob length does not match the format (truncated / foreign).
    BadLength,
    /// Magic bytes do not match (not a budget snapshot).
    BadMagic,
    /// Format version or bucket count does not match this build.
    BadVersion,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toa_gate() {
        assert_eq!(check_toa(128).unwrap(), 215);
    }

    #[test]
    fn budget_enforced_per_channel() {
        let mut b = Budget::new();
        // 1199 transmissions of 300 ms on channel 4, one per second:
        // 359_700 ms used, just under the 360_000 ms per-channel budget.
        for i in 0..1199u64 {
            b.check_and_record(i * 1000, 4, 300).unwrap();
        }
        assert_eq!(
            b.check_and_record(1_300_000, 4, 300),
            Err(GateError::BudgetChannelExceeded)
        );
        // A different channel still has room (total budget not yet hit).
        assert!(b.check_and_record(1_300_000, 5, 300).is_ok());
    }

    #[test]
    fn budget_window_expires() {
        let mut b = Budget::new();
        b.check_and_record(0, 4, 359_000).unwrap();
        // 61 minutes later the usage still counts (window margin)...
        assert_eq!(
            b.check_and_record(61 * 60_000, 4, 1_000),
            Err(GateError::BudgetChannelExceeded)
        );
        // ...and from minute 62 on it no longer does.
        assert!(b.check_and_record(62 * 60_000, 4, 300).is_ok());
    }

    #[test]
    fn snapshot_restore_round_trip() {
        let mut b = Budget::new();
        b.check_and_record(0, 4, 1_000).unwrap();
        b.check_and_record(61_000, 5, 2_000).unwrap();
        let mut buf = [0u8; BUDGET_SNAPSHOT_LEN];
        let n = b.snapshot(61_000, &mut buf).unwrap();
        assert_eq!(n, BUDGET_SNAPSHOT_LEN);
        // Restore under a different clock base (a new boot): totals
        // and per-channel enforcement survive.
        let mut r = Budget::restore(&buf, 5_000).unwrap();
        assert_eq!(r.used_total_ms(5_000), 3_000);
        // Channel 4 has 1_000 ms used: 358_999 more fits, 359_000
        // does not (the check rejects at >= the per-channel budget).
        assert!(r.check_and_record(5_000, 4, 358_999).is_ok());
        let mut r = Budget::restore(&buf, 5_000).unwrap();
        assert_eq!(
            r.check_and_record(5_000, 4, 359_000),
            Err(GateError::BudgetChannelExceeded)
        );
        // Channel 5 has 2_000 ms used.
        let mut r = Budget::restore(&buf, 5_000).unwrap();
        assert_eq!(
            r.check_and_record(5_000, 5, 358_000),
            Err(GateError::BudgetChannelExceeded)
        );
    }

    #[test]
    fn restore_reanchors_for_a_full_hour() {
        let mut b = Budget::new();
        b.check_and_record(0, 4, 359_000).unwrap();
        let mut buf = [0u8; BUDGET_SNAPSHOT_LEN];
        b.snapshot(0, &mut buf).unwrap();
        // New boot, new clock: the saved usage counts as if it had
        // just been transmitted, for a whole hour after the restore.
        let mut r = Budget::restore(&buf, 0).unwrap();
        assert_eq!(
            r.check_and_record(59 * 60_000, 4, 1_000),
            Err(GateError::BudgetChannelExceeded)
        );
        // Only after the full window has it expired.
        assert!(r.check_and_record(62 * 60_000, 4, 300).is_ok());
    }

    #[test]
    fn snapshot_prunes_expired_usage() {
        let mut b = Budget::new();
        b.check_and_record(0, 4, 359_000).unwrap();
        let mut buf = [0u8; BUDGET_SNAPSHOT_LEN];
        // Snapshot taken after the usage aged out of the window:
        // nothing is carried over.
        b.snapshot(62 * 60_000, &mut buf).unwrap();
        let r = Budget::restore(&buf, 0).unwrap();
        assert_eq!(r.used_total_ms(0), 0);
    }

    #[test]
    fn restore_rejects_corrupt_data() {
        let mut b = Budget::new();
        b.check_and_record(0, 4, 1_000).unwrap();
        let mut buf = [0u8; BUDGET_SNAPSHOT_LEN];
        b.snapshot(0, &mut buf).unwrap();
        assert!(matches!(
            Budget::restore(&buf[..100], 0),
            Err(SnapshotError::BadLength)
        ));
        let mut bad = buf;
        bad[0] = 0;
        assert!(matches!(
            Budget::restore(&bad, 0),
            Err(SnapshotError::BadMagic)
        ));
        let mut bad = buf;
        bad[4] = 99;
        assert!(matches!(
            Budget::restore(&bad, 0),
            Err(SnapshotError::BadVersion)
        ));
        // A too-small output buffer is reported, not panicked on.
        let mut tiny = [0u8; 8];
        assert_eq!(b.snapshot(0, &mut tiny), None);
    }

    #[test]
    fn lbt_first_set_clear() {
        assert_eq!(lbt_decide_first(&[-96, -97, -95, -96, -98]), LbtStep::Clear);
        // A single sample below the threshold is clear too.
        assert_eq!(lbt_decide_first(&[-81]), LbtStep::Clear);
    }

    #[test]
    fn lbt_first_set_busy_when_consistent() {
        // All samples near -70 dBm: consistent energy, spread < 10 dB.
        assert_eq!(lbt_decide_first(&[-70, -72, -71, -70, -73]), LbtStep::Busy);
        // Exactly at the threshold is busy (SPEC: >= -80 dBm blocks).
        assert_eq!(lbt_decide_first(&[-80, -82, -81]), LbtStep::Busy);
    }

    #[test]
    fn lbt_first_set_outlier_resamples() {
        // The conducted-link case from the Core2 rounds: one raw
        // -64 dBm sample among -96 dBm samples -> spread 32 dB.
        assert_eq!(
            lbt_decide_first(&[-96, -96, -64, -96, -95]),
            LbtStep::Resample
        );
    }

    #[test]
    fn lbt_second_set_decides_at_face_value() {
        // Transient gone: clear.
        assert_eq!(lbt_decide_second(&[-96, -95, -97]), LbtStep::Clear);
        // Genuine signal persists into the second set: busy, even
        // with a wide spread this time (no third set).
        assert_eq!(lbt_decide_second(&[-96, -64, -96]), LbtStep::Busy);
        assert_eq!(lbt_decide_second(&[-70, -71]), LbtStep::Busy);
    }

    #[test]
    fn lbt_invalid_set_is_measurement_failure() {
        assert_eq!(lbt_decide_first(&[]), LbtStep::MeasurementFailed);
        assert_eq!(lbt_decide_second(&[]), LbtStep::MeasurementFailed);
    }

    #[test]
    fn usage_counts_for_a_full_hour_after_any_transmission() {
        // Recorded in the last millisecond of minute 0; the real
        // transmission may start up to ~1 s later.
        let mut b = Budget::new();
        b.check_and_record(59_999, 4, 359_000).unwrap();
        let tx_start = 59_999 + 1_000;
        assert_eq!(
            b.check_and_record(tx_start + 3_600_000 - 1, 4, 1_000),
            Err(GateError::BudgetChannelExceeded)
        );
    }

    #[test]
    fn restore_accepts_legacy_60_bucket_snapshot() {
        let mut legacy = [0u8; 6 + LEGACY_BUCKETS * 44];
        legacy[0..4].copy_from_slice(&SNAPSHOT_MAGIC);
        legacy[4] = SNAPSHOT_VERSION;
        legacy[5] = LEGACY_BUCKETS as u8;
        for i in 0..LEGACY_BUCKETS {
            let pos = 6 + i * 44;
            let minute = if i == 0 { 7u64 } else { u64::MAX };
            legacy[pos..pos + 8].copy_from_slice(&minute.to_le_bytes());
        }
        let pos = 6;
        legacy[pos + 8..pos + 12].copy_from_slice(&1_234u32.to_le_bytes());
        legacy[pos + 12 + 4 * 4..pos + 12 + 5 * 4].copy_from_slice(&1_234u32.to_le_bytes());
        let r = Budget::restore(&legacy, 0).unwrap();
        assert_eq!(r.used_total_ms(0), 1_234);
        assert!(matches!(
            Budget::restore(&legacy[..legacy.len() - 1], 0),
            Err(SnapshotError::BadLength)
        ));
    }

    #[test]
    fn exhausted_budget_blocks_then_expires() {
        let mut b = Budget::exhausted(0);
        assert_eq!(
            b.check_and_record(0, 4, 1),
            Err(GateError::BudgetTotalExceeded)
        );
        // The fail-safe state is itself windowed: an hour later the
        // budget is usable again.
        assert!(b.check_and_record(62 * 60_000, 4, 300).is_ok());
    }
}
