//! Core2 LCD (ILI9342C, 320x240) text console.
//!
//! Transcribed from the M5Core2 library (github.com/m5stack/M5Core2,
//! master, fetched 2026-12-11):
//! - pins: In_eSPI_Setup.h -- MOSI G23, SCLK G18, MISO G38, CS G5,
//!   DC G15, no reset pin (reset is AXP192 GPIO4, done in main);
//! - init: utility/ILI9341_Init.h with M5STACK defined, then
//!   INVON (In_eSPI.cpp begin()), then setRotation(1) (M5Display
//!   begin()) whose M5STACK MADCTL value is just the colour order
//!   (BGR, ILI9341_Defines.h) -- 320 wide, 240 high.
//!
//! The SPI bus is shared with the SX1262; this device has its own
//! chip select and clock and is only ever written (MISO unused).

use std::thread::sleep;
use std::time::Duration;

use esp_idf_svc::hal::gpio::{Output, PinDriver};
use esp_idf_svc::hal::spi::{SpiDeviceDriver, SpiDriver};
use esp_idf_svc::sys::EspError;

use crate::font;

pub const WIDTH: u16 = 320;
pub const COLS: usize = 40;
pub const ROWS: usize = 15;
const CELL_W: usize = 8;
const CELL_H: usize = 16;

pub const WHITE: u16 = 0xFFFF;
pub const BLACK: u16 = 0x0000;

type SpiDev = SpiDeviceDriver<'static, &'static SpiDriver<'static>>;

pub struct Lcd {
    spi: SpiDev,
    dc: PinDriver<'static, Output>,
}

impl Lcd {
    /// The caller has already powered the panel (AXP192 LDO2 + DCDC3)
    /// and pulsed its reset (AXP192 GPIO4).
    pub fn new(
        spi: SpiDev,
        dc: PinDriver<'static, Output>,
    ) -> Result<Self, EspError> {
        let mut d = Self { spi, dc };
        d.init_panel()?;
        Ok(d)
    }

    fn cmd(&mut self, cmd: u8, data: &[u8]) -> Result<(), EspError> {
        self.dc.set_low()?;
        self.spi.write(&[cmd])?;
        if !data.is_empty() {
            self.dc.set_high()?;
            self.spi.write(data)?;
        }
        Ok(())
    }

    fn init_panel(&mut self) -> Result<(), EspError> {
        // utility/ILI9341_Init.h (M5STACK branch), in order.
        self.cmd(0xC8, &[0xFF, 0x93, 0x42])?;
        self.cmd(0xC0, &[0x12, 0x12])?; // PWCTR1
        self.cmd(0xC1, &[0x03])?; // PWCTR2
        self.cmd(0xB0, &[0xE0])?;
        self.cmd(0xF6, &[0x00, 0x01, 0x01])?;
        self.cmd(0x36, &[0x80 | 0x20 | 0x08])?; // MADCTL MY|MV|BGR (rotation 0)
        self.cmd(0x3A, &[0x55])?; // PIXFMT 16 bpp
        self.cmd(0xB6, &[0x08, 0x82, 0x27])?; // DFUNCTR
        self.cmd(
            0xE0,
            &[0x00, 0x0C, 0x11, 0x04, 0x11, 0x08, 0x37, 0x89, 0x4C, 0x06, 0x0C, 0x0A, 0x2E, 0x34, 0x0F],
        )?; // GMCTRP1
        self.cmd(
            0xE1,
            &[0x00, 0x0B, 0x11, 0x05, 0x13, 0x09, 0x33, 0x67, 0x48, 0x07, 0x0E, 0x0B, 0x2E, 0x33, 0x0F],
        )?; // GMCTRN1
        self.cmd(0x11, &[])?; // SLPOUT
        sleep(Duration::from_millis(120));
        self.cmd(0x29, &[])?; // DISPON
        self.cmd(0x21, &[])?; // INVON (In_eSPI begin)
        self.cmd(0x36, &[0x08])?; // setRotation(1): BGR only -> 320x240
        for row in 0..ROWS {
            self.draw_row(row, "", WHITE, BLACK)?;
        }
        Ok(())
    }

    /// Draw one 40-column text row (16 px high) at `row`.
    pub fn draw_row(&mut self, row: usize, text: &str, fg: u16, bg: u16) -> Result<(), EspError> {
        if row >= ROWS {
            return Ok(());
        }
        let mut strip = [0u8; WIDTH as usize * CELL_H * 2];
        let bytes = text.as_bytes();
        let (f, b) = (fg.to_be_bytes(), bg.to_be_bytes());
        for col in 0..COLS {
            let ch = bytes.get(col).copied().unwrap_or(b' ');
            let glyph = font::glyph(if (0x20..=0x7E).contains(&ch) { ch } else { b'?' });
            for (r, bits) in glyph.iter().enumerate() {
                for c in 0..CELL_W {
                    let px = if bits & (1 << c) != 0 { f } else { b };
                    let off = (r * WIDTH as usize + col * CELL_W + c) * 2;
                    strip[off..off + 2].copy_from_slice(&px);
                }
            }
        }
        let y0 = (row * CELL_H) as u16;
        let y1 = y0 + CELL_H as u16 - 1;
        let x1 = WIDTH - 1;
        self.cmd(0x2A, &[0, 0, (x1 >> 8) as u8, x1 as u8])?; // CASET
        self.cmd(0x2B, &[(y0 >> 8) as u8, y0 as u8, (y1 >> 8) as u8, y1 as u8])?; // PASET
        self.cmd(0x2C, &strip) // RAMWR
    }
}

/// Status row + scrolling log of received / sent frames.
pub struct Console {
    lines: std::collections::VecDeque<String>,
    status: String,
    dirty: bool,
}

impl Console {
    pub fn new() -> Self {
        Self {
            lines: std::collections::VecDeque::new(),
            status: String::new(),
            dirty: true,
        }
    }

    /// Append a log line, wrapped at 40 columns (continuations
    /// indented two spaces), keeping only what fits on screen.
    pub fn push(&mut self, text: &str) {
        let mut rest: String = text.chars().filter(|c| c.is_ascii() && !c.is_ascii_control()).collect();
        let mut first = true;
        loop {
            let width = if first { COLS } else { COLS - 2 };
            let take = rest.len().min(width);
            let (head, tail) = rest.split_at(take);
            self.lines
                .push_back(if first { head.to_string() } else { format!("  {head}") });
            rest = tail.to_string();
            first = false;
            if rest.is_empty() {
                break;
            }
        }
        while self.lines.len() > ROWS - 1 {
            self.lines.pop_front();
        }
        self.dirty = true;
    }

    pub fn set_status(&mut self, status: String) {
        if status != self.status {
            self.status = status;
            self.dirty = true;
        }
    }

    /// Redraw everything if anything changed (at most 15 rows,
    /// only on events, never in a tight loop).
    pub fn render(&mut self, lcd: &mut Lcd) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let mut res = lcd.draw_row(0, &self.status, BLACK, WHITE);
        for i in 0..ROWS - 1 {
            let text = self.lines.get(i).map(String::as_str).unwrap_or("");
            res = res.and(lcd.draw_row(i + 1, text, WHITE, BLACK));
        }
        if let Err(e) = res {
            log::warn!("LCD draw failed: {e:?}");
        }
    }
}
