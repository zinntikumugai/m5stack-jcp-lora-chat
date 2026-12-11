//! Core2 touch buttons A/B/C (FT6336U on the internal I2C bus).
//!
//! From the M5Core2 library (github.com/m5stack/M5Core2, master,
//! fetched 2026-12-11): M5Touch.h -- I2C address 0x38, INT on G39
//! (low while touched), touch area 320x280 of which y 240..279 lies
//! below the screen; M5Touch.cpp read() -- registers from 0x02:
//! touch count, then P1 XH, XL, YH, YL (12-bit coordinates);
//! M5Core2.h -- BtnA (10,240,110x40), BtnB (130,240,70x40),
//! BtnC (230,240,80x40). Polled over I2C, not via the INT line: the
//! FT6336 pulses INT per event by default, and polling needs no
//! mode write.

use esp_idf_svc::hal::i2c::I2cDriver;

const FT6336_ADDR: u8 = 0x38;
/// 2 ticks (20 ms at 100 Hz): a stuck touch transaction must not stall
/// the radio loop.
const I2C_TIMEOUT_TICKS: u32 = 2;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Button {
    A,
    B,
    C,
}

/// The button under a touch point, if any.
pub fn button_at(x: u16, y: u16) -> Option<Button> {
    if !(240..280).contains(&y) {
        return None;
    }
    match x {
        10..=119 => Some(Button::A),
        130..=199 => Some(Button::B),
        230..=309 => Some(Button::C),
        _ => None,
    }
}

/// Read the first touch point; `None` if nothing is touched or the
/// read fails.
pub fn read_point(i2c: &mut I2cDriver) -> Option<(u16, u16)> {
    let mut d = [0u8; 5];
    static FAILING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    use std::sync::atomic::Ordering::Relaxed;
    if let Err(e) = i2c.write_read(FT6336_ADDR, &[0x02], &mut d, I2C_TIMEOUT_TICKS) {
        // Logged once per failure streak, not every 50 ms.
        if !FAILING.swap(true, Relaxed) {
            log::warn!("touch read failed: {e:?} (further failures not logged until it recovers)");
        }
        return None;
    }
    if FAILING.swap(false, Relaxed) {
        log::info!("touch read recovered");
    }
    let count = d[0] & 0x0F;
    if count == 0 || count > 2 {
        return None;
    }
    let x = u16::from_be_bytes([d[1], d[2]]) & 0x0FFF;
    let y = u16::from_be_bytes([d[3], d[4]]) & 0x0FFF;
    (x < 320 && y < 280).then_some((x, y))
}

