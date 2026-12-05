//! JP PHY profile (spec sections 2-3).
//!
//! The only frequencies a JCP transmitter may use are the 8 certified
//! channels below. There is intentionally no API to set an arbitrary
//! frequency.

/// Certified centre frequencies, Hz: 922.0 + 0.2*n MHz for n in 0..8.
pub fn channel_freq_hz(channel: u8) -> Option<u32> {
    if channel < 8 {
        Some(922_000_000 + channel as u32 * 200_000)
    } else {
        None
    }
}

pub const DEFAULT_CHANNEL: u8 = 4; // 922.8 MHz
pub const BANDWIDTH_KHZ: u32 = 125;
pub const SPREADING_FACTOR: u8 = 7;
pub const CODING_RATE: u8 = 1; // 4/5, in RadioLib notation (1 = 4/5)
pub const PREAMBLE_SYMBOLS: u16 = 8;
pub const SYNC_WORD: u8 = 0x12; // private-network sync word

/// Per-module TX power profiles. The only difference between certified
/// modules is the TX cap; everything else is shared.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Profile {
    /// Cap LoRa-1262 (U214): certified max 5 mW (~6.99 dBm).
    JpCap,
    /// Stamp LoRa-1262 (Module13.2 M149): certified max 8 mW (~9.03 dBm).
    JpStamp,
}

impl Profile {
    /// TX power setting in dBm, with ~1 dB margin below the certified cap.
    pub fn tx_power_dbm(self) -> i8 {
        match self {
            Profile::JpCap => 6,
            Profile::JpStamp => 8,
        }
    }
}

/// LoRa time-on-air in milliseconds (Semtech formula, explicit header,
/// CRC on). Integer arithmetic only; quarter-symbol resolution.
pub fn time_on_air_ms(sf: u8, bw_khz: u32, coding_rate: u8, frame_len: usize) -> u32 {
    let bw_hz = bw_khz * 1000;
    // Symbol time in microseconds: 2^SF / BW. Exact for the profiles we use.
    let tsym_us = (1u64 << sf) * 1_000_000 / bw_hz as u64;
    let de: i64 = if sf >= 11 { 1 } else { 0 };
    let numerator: i64 = 8 * frame_len as i64 - 4 * sf as i64 + 28 + 16;
    let denominator: i64 = 4 * (sf as i64 - 2 * de);
    let payload_steps = if numerator <= 0 {
        0i64
    } else {
        (numerator + denominator - 1) / denominator
    };
    let payload_symbols = 8 + payload_steps * (coding_rate as i64 + 4);
    // Total symbols = (preamble + 4.25) + payload_symbols, in quarters.
    let total_quarters = (PREAMBLE_SYMBOLS as i64 * 4 + 17) + payload_symbols * 4;
    ((total_quarters as u64 * tsym_us) / 4 / 1000) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels_are_the_certified_eight() {
        assert_eq!(channel_freq_hz(0), Some(922_000_000));
        assert_eq!(channel_freq_hz(4), Some(922_800_000));
        assert_eq!(channel_freq_hz(7), Some(923_400_000));
        assert_eq!(channel_freq_hz(8), None);
    }

    #[test]
    fn toa_matches_reference_values() {
        // SF7 / BW125 / CR4:5 reference values (spec section 2).
        assert_eq!(time_on_air_ms(7, 125, 1, 128), 215);
        assert_eq!(time_on_air_ms(7, 125, 1, 16), 51);
        // SF8 with the same 128-byte cap stays under the 400 ms limit.
        assert_eq!(time_on_air_ms(8, 125, 1, 128), 379);
    }

    #[test]
    fn profile_caps() {
        assert_eq!(Profile::JpCap.tx_power_dbm(), 6);
        assert_eq!(Profile::JpStamp.tx_power_dbm(), 8);
    }
}
