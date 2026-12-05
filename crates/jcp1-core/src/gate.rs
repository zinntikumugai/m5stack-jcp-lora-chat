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

const MINUTE_MS: u64 = 60_000;
const BUCKETS: usize = 60; // one per minute, covering the rolling hour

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
        // More than an hour later the old usage no longer counts.
        assert!(b.check_and_record(3_700_000, 4, 300).is_ok());
    }
}
