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
//! The Core2 has shipped with an ILI9342C and, later, an ILI9342E,
//! which need different init lists (M5GFX Panel_ILI9342.hpp; sending
//! the C list to an E leaves the IPS panel black). [`probe_variant`]
//! tells them apart before the SPI driver exists, transcribing M5GFX
//! board_detect (board_registry.inl probe_panel_variant: 3-wire soft
//! SPI on MOSI, DDh/CBh read back through D9h -> E; C8h key read back
//! through D3h -> C; neither -> C assumed, as M5GFX does).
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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Variant {
    C,
    E,
}

/// Bit-banged 3-wire SPI on raw GPIOs (mode 0, MSB first), used only
/// before the hardware SPI driver takes the pins.
struct SoftSpi {
    sclk: i32,
    sda: i32,
    miso: i32,
    dc: i32,
    cs: i32,
}

impl SoftSpi {
    fn out(pin: i32, level: bool) {
        unsafe { esp_idf_svc::sys::gpio_set_level(pin, u32::from(level)) };
    }
    fn half() {
        unsafe { esp_idf_svc::sys::esp_rom_delay_us(1) };
    }
    fn sda_output(&self, output: bool) {
        use esp_idf_svc::sys::*;
        let mode = if output { gpio_mode_t_GPIO_MODE_OUTPUT } else { gpio_mode_t_GPIO_MODE_INPUT };
        unsafe { gpio_set_direction(self.sda, mode) };
    }
    fn shift_out(&self, v: u8) {
        for i in (0..8).rev() {
            Self::out(self.sda, v & (1 << i) != 0);
            Self::half();
            Self::out(self.sclk, true);
            Self::half();
            Self::out(self.sclk, false);
        }
    }
    /// Clock `bits` in, sampling both the 3-wire SDA (MOSI) and MISO;
    /// returns (sda, miso).
    fn clock_in(&self, bits: u32) -> (u32, u32) {
        let (mut v, mut m) = (0u32, 0u32);
        for _ in 0..bits {
            Self::out(self.sclk, true);
            Self::half();
            v = (v << 1) | unsafe { esp_idf_svc::sys::gpio_get_level(self.sda) } as u32 & 1;
            m = (m << 1) | unsafe { esp_idf_svc::sys::gpio_get_level(self.miso) } as u32 & 1;
            Self::out(self.sclk, false);
            Self::half();
        }
        (v, m)
    }
    fn write8(&self, cmd: u8, data: &[u8]) {
        Self::out(self.cs, false);
        Self::out(self.dc, false);
        self.shift_out(cmd);
        Self::out(self.dc, true);
        for d in data {
            self.shift_out(*d);
        }
        // M5GFX write8: a closing NOP command while CS is still low.
        Self::out(self.dc, false);
        self.shift_out(0x00);
        Self::out(self.cs, true);
    }
    /// M5GFX read_byte(): command, 1 dummy clock, 8 data clocks,
    /// value = (raw >> 1) & 0x7F (D6..D0 as M5GFX compares them).
    fn read_byte(&self, cmd: u8) -> (u8, u8) {
        Self::out(self.cs, false);
        Self::out(self.dc, false);
        self.shift_out(cmd);
        self.sda_output(false);
        let (raw, miso) = self.clock_in(1 + 8);
        Self::out(self.cs, true);
        self.sda_output(true);
        // closing NOP clocked with CS high, as M5GFX does
        Self::out(self.dc, false);
        self.shift_out(0x00);
        (((raw & 0xFF) >> 1) as u8 & 0x7F, ((miso & 0xFF) >> 1) as u8 & 0x7F)
    }
    fn read_parameter(&self, cmd: u8, index: u8) -> (u8, u8) {
        self.write8(0xD9, &[0x10 | index]);
        self.read_byte(cmd)
    }
}

/// Identify the panel (call after the PMIC reset pulse, before the
/// SPI driver is created on these pins). Returns the variant and the
/// raw keys for the log.
pub fn probe_variant(sclk: i32, mosi: i32, miso: i32, dc: i32, cs: i32) -> (Variant, [u8; 8]) {
    use esp_idf_svc::sys::*;
    for pin in [sclk, mosi, dc, cs] {
        unsafe {
            gpio_reset_pin(pin);
            gpio_set_direction(pin, gpio_mode_t_GPIO_MODE_OUTPUT);
        }
    }
    SoftSpi::out(cs, true);
    SoftSpi::out(sclk, false);
    unsafe {
        gpio_reset_pin(miso);
        gpio_set_direction(miso, gpio_mode_t_GPIO_MODE_INPUT);
    }
    let bus = SoftSpi { sclk, sda: mosi, miso, dc, cs };
    // keys[0..4] read on SDA (MOSI, M5GFX's 3-wire), keys[4..8] on MISO.
    let mut keys = [0u8; 8];
    let started = std::time::Instant::now();
    loop {
        bus.write8(0xD9, &[0x00]);
        bus.write8(0xDD, &[0x01]);
        bus.write8(0xCB, &[0x1C]);
        (keys[0], keys[4]) = bus.read_parameter(0xDD, 1);
        (keys[1], keys[5]) = bus.read_parameter(0xCB, 1);
        bus.write8(0xD9, &[0x00]);
        let is_e = |a: u8, b: u8| a == 0x01 && b == 0x1C;
        if is_e(keys[0], keys[1]) || is_e(keys[4], keys[5]) {
            return (Variant::E, keys);
        }
        bus.write8(0xC8, &[0xFF, 0x93, 0x42]);
        (keys[2], keys[6]) = bus.read_parameter(0xD3, 2);
        (keys[3], keys[7]) = bus.read_parameter(0xD3, 3);
        bus.write8(0xD9, &[0x00]);
        let is_c = |a: u8, b: u8| a == (0x93 & 0x7F) && b == 0x42;
        if is_c(keys[2], keys[3]) || is_c(keys[6], keys[7]) {
            return (Variant::C, keys);
        }
        if started.elapsed() >= Duration::from_millis(120) {
            return (Variant::C, keys); // neither answered: C assumed (M5GFX)
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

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
        variant: Variant,
    ) -> Result<Self, EspError> {
        let mut d = Self { spi, dc };
        match variant {
            Variant::C => d.init_c()?,
            Variant::E => d.init_e()?,
        }
        d.init_common()?;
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

    /// ILI9342C: M5Core2 utility/ILI9341_Init.h (M5STACK branch).
    fn init_c(&mut self) -> Result<(), EspError> {
        self.cmd(0xC8, &[0xFF, 0x93, 0x42])?;
        self.cmd(0xC0, &[0x12, 0x12])?; // PWCTR1
        self.cmd(0xC1, &[0x03])?; // PWCTR2
        self.cmd(0xB0, &[0xE0])?;
        self.cmd(0xF6, &[0x00, 0x01, 0x01])?;
        self.cmd(0x36, &[0x80 | 0x20 | 0x08])?; // MADCTL MY|MV|BGR (rotation 0)
        self.cmd(0xB6, &[0x08, 0x82, 0x27])?; // DFUNCTR
        self.cmd(
            0xE0,
            &[0x00, 0x0C, 0x11, 0x04, 0x11, 0x08, 0x37, 0x89, 0x4C, 0x06, 0x0C, 0x0A, 0x2E, 0x34, 0x0F],
        )?; // GMCTRP1
        self.cmd(
            0xE1,
            &[0x00, 0x0B, 0x11, 0x05, 0x13, 0x09, 0x33, 0x67, 0x48, 0x07, 0x0E, 0x0B, 0x2E, 0x33, 0x0F],
        )?; // GMCTRN1
        Ok(())
    }

    /// ILI9342E: M5GFX Panel_ILI9342E list0 (before IDMOFF/DISPON/SLPOUT).
    fn init_e(&mut self) -> Result<(), EspError> {
        self.cmd(0xDD, &[0x01])?; // Set EXTC
        self.cmd(0xD5, &[0x00])?;
        self.cmd(0xB1, &[0x22])?;
        self.cmd(0xC8, &[0x38])?; // Power Control 3 (VCOM)
        self.cmd(0xCB, &[0x1C])?;
        self.cmd(0xC9, &[0x1A])?;
        self.cmd(0xCA, &[0x1A])?;
        self.cmd(0xB7, &[0x5A, 0x41, 0x11, 0x19])?;
        self.cmd(
            0xE4,
            &[0x04, 0x08, 0x11, 0x06, 0x12, 0x07, 0x3A, 0x76, 0x47, 0x07, 0x0F, 0x0A, 0x11, 0x19, 0x05],
        )?;
        self.cmd(
            0xE5,
            &[0x02, 0x03, 0x07, 0x06, 0x12, 0x07, 0x36, 0x5F, 0x48, 0x06, 0x10, 0x0C, 0x16, 0x14, 0x09],
        )?;
        Ok(())
    }

    /// Shared tail: 16 bpp, sleep out, display on, invert (both panels
    /// are IPS, M5GFX cfg.invert = true), landscape 320x240.
    fn init_common(&mut self) -> Result<(), EspError> {
        self.cmd(0x3A, &[0x55])?; // PIXFMT 16 bpp
        self.cmd(0x38, &[])?; // IDMOFF
        self.cmd(0x11, &[])?; // SLPOUT
        sleep(Duration::from_millis(120));
        self.cmd(0x29, &[])?; // DISPON
        self.cmd(0x21, &[])?; // INVON
        self.cmd(0x36, &[0x08])?; // landscape, BGR -> 320x240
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
    /// What each screen row currently shows (None = unknown).
    shown: [Option<String>; ROWS],
}

impl Console {
    pub fn new() -> Self {
        Self {
            lines: std::collections::VecDeque::new(),
            status: String::new(),
            dirty: true,
            shown: Default::default(),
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

    /// Draw rows that changed, at most `RENDER_ROWS_PER_CALL` per call
    /// (~4 ms each at 20 MHz), so the main loop returns to the radio
    /// quickly; the rest follow on the next passes.
    pub fn render(&mut self, lcd: &mut Lcd) {
        const RENDER_ROWS_PER_CALL: usize = 3;
        if !self.dirty {
            return;
        }
        let mut drawn = 0;
        for row in 0..ROWS {
            let want = if row == 0 {
                self.status.clone()
            } else {
                self.lines.get(row - 1).cloned().unwrap_or_default()
            };
            if self.shown[row].as_deref() == Some(want.as_str()) {
                continue;
            }
            if drawn == RENDER_ROWS_PER_CALL {
                return; // still dirty: continue next call
            }
            let (fg, bg) = if row == 0 { (BLACK, WHITE) } else { (WHITE, BLACK) };
            let mut failed = false;
            match lcd.draw_row(row, &want, fg, bg) {
                Ok(()) => self.shown[row] = Some(want),
                Err(e) => {
                    log::warn!("LCD draw failed: {e:?}");
                    failed = true;
                }
            }
            drawn += 1;
            if failed {
                return; // stays dirty: the row is retried next call
            }
        }
        self.dirty = false;
    }
}
