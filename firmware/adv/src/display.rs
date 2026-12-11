//! ST7789V2 display driver and strip renderer (design doc
//! section 5).
//!
//! The panel is the Cardputer ADV's 240x135 landscape ST7789V2
//! on a dedicated SPI3 bus at 40 MHz (SCK G36, MOSI G35, CS G37,
//! DC G34, RST G33, backlight G38 on an LEDC PWM channel at
//! 256 Hz -- the M5GFX board values; backlight "offset 16" in
//! M5GFX is a duty offset, full brightness here is duty 239 of
//! 255, close enough that plain 255 is used).
//!
//! The init list is transcribed from LovyanGFX `Panel_ST7789.hpp`
//! (current master; PORCTRL/FRCTR2 are commented out there and are
//! therefore not sent). Orientation follows LovyanGFX Panel_LCD
//! for M5GFX's Cardputer ADV panel config (native 135x240,
//! offset_x 52, offset_y 40, rotation_offset 1, invert on):
//! internal rotation 1 gives MADCTL = MV|MX|MH = 0x64 (RGB
//! order), and the LovyanGFX setRotation offset computation gives
//! colstart 40 / rowstart 53 in landscape coordinates.
//!
//! Rendering is strip-based (the ADV has no PSRAM): the screen
//! is a 30x8 grid of 8x16 cells (enlarged from 6x8 / 40x16 on
//! zin3's hardware-acceptance feedback, 2026-12-11), and the
//! caller repaints rows of cells; each row is rendered into a
//! small stack buffer and pushed with one RAMWR transfer. The
//! 8 rows cover 128 of the 135 panel lines; the bottom 7 lines
//! stay black.

use std::thread::sleep;
use std::time::Duration;


use esp_idf_svc::hal::gpio::PinDriver;
use esp_idf_svc::hal::ledc::LedcDriver;
use esp_idf_svc::hal::spi::SpiDeviceDriver;
use esp_idf_svc::sys::EspError;

use crate::font;

pub const WIDTH: u16 = 240;
pub const HEIGHT: u16 = 135;
pub const COLS: usize = 30;
pub const ROWS: usize = 8;
pub const CELL_W: u16 = 8;
pub const CELL_H: u16 = 16;

const COLSTART: u16 = 40;
const ROWSTART: u16 = 53;
const MADCTL_LANDSCAPE: u8 = 0x64; // MV | MX | MH, RGB order

// RGB565 palette. The UI is monochrome by design (section 5):
// white text on black, with the status bar inverted.
pub const BLACK: u16 = 0x0000;
pub const WHITE: u16 = 0xFFFF;

const CMD_SWRESET: u8 = 0x01;
const CMD_SLPOUT: u8 = 0x11;
const CMD_INVON: u8 = 0x21;
const CMD_DISPON: u8 = 0x29;
const CMD_CASET: u8 = 0x2A;
const CMD_RASET: u8 = 0x2B;
const CMD_RAMWR: u8 = 0x2C;
const CMD_MADCTL: u8 = 0x36;
const CMD_COLMOD: u8 = 0x3A;
const CMD_IDMOFF: u8 = 0x38;

/// One text cell: a character plus its foreground/background.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Cell {
    pub ch: u8,
    pub fg: u16,
    pub bg: u16,
}

impl Default for Cell {
    fn default() -> Self {
        Self {
            ch: b' ',
            fg: WHITE,
            bg: BLACK,
        }
    }
}

type SpiDev = SpiDeviceDriver<'static, esp_idf_svc::hal::spi::SpiDriver<'static>>;
type OutPin = PinDriver<'static, esp_idf_svc::hal::gpio::Output>;

pub struct Display {
    spi: SpiDev,
    dc: OutPin,
    #[allow(dead_code)]
    rst: OutPin,
    #[allow(dead_code)]
    backlight: LedcDriver<'static>,
}

impl Display {
    /// Initialise the panel. The caller owns SPI bus creation
    /// (SPI3, 40 MHz, mode 0) and the LEDC channel (256 Hz, 8-bit)
    /// so pin/peripheral assignment stays in main.
    pub fn new(
        spi: SpiDev,
        dc: OutPin,
        mut rst: OutPin,
        backlight: LedcDriver<'static>,
    ) -> Result<Self, EspError> {
        // Hardware reset pulse (LovyanGFX Panel_Device init does
        // the same when a reset pin is configured).
        rst.set_high()?;
        sleep(Duration::from_millis(10));
        rst.set_low()?;
        sleep(Duration::from_millis(10));
        rst.set_high()?;
        sleep(Duration::from_millis(120));
        let mut d = Self {
            spi,
            dc,
            rst,
            backlight,
        };
        d.init_panel()?;
        Ok(d)
    }

    fn cmd(&mut self, cmd: u8) -> Result<(), EspError> {
        self.dc.set_low()?;
        self.spi.write(&[cmd])?;
        Ok(())
    }

    fn data(&mut self, data: &[u8]) -> Result<(), EspError> {
        self.dc.set_high()?;
        self.spi.write(data)?;
        Ok(())
    }

    fn cmd_data(&mut self, cmd: u8, data: &[u8]) -> Result<(), EspError> {
        self.cmd(cmd)?;
        if !data.is_empty() {
            self.data(data)?;
        }
        Ok(())
    }

    fn init_panel(&mut self) -> Result<(), EspError> {
        self.cmd(CMD_SWRESET)?;
        sleep(Duration::from_millis(120));
        // LovyanGFX Panel_ST7789 init list (current master).
        self.cmd_data(0xB7, &[0x35])?; // GCTRL
        self.cmd_data(0xBB, &[0x28])?; // VCOMS (JLX240 datasheet value)
        self.cmd_data(0xC0, &[0x0C])?; // LCMCTRL
        self.cmd_data(0xC2, &[0x01, 0xFF])?; // VDVVRHEN
        self.cmd_data(0xC3, &[0x10])?; // VRHS
        self.cmd_data(0xC4, &[0x20])?; // VDVSET
        self.cmd_data(0xD0, &[0xA4, 0xA1])?; // PWCTRL1
        self.cmd_data(0xB0, &[0x00, 0xC0])?; // RAMCTRL
        self.cmd_data(
            0xE0, // PVGAMCTRL
            &[
                0xD0, 0x00, 0x02, 0x07, 0x0A, 0x28, 0x32, 0x44, 0x42, 0x06, 0x0E, 0x12, 0x14, 0x17,
            ],
        )?;
        self.cmd_data(
            0xE1, // NVGAMCTRL
            &[
                0xD0, 0x00, 0x02, 0x07, 0x0A, 0x28, 0x31, 0x54, 0x47, 0x0E, 0x1C, 0x17, 0x1B, 0x1E,
            ],
        )?;
        self.cmd(CMD_SLPOUT)?;
        sleep(Duration::from_millis(130));
        self.cmd(CMD_IDMOFF)?;
        // Orientation + pixel format (LovyanGFX update_madctl writes
        // COLMOD then MADCTL; invert comes from the panel config).
        self.cmd_data(CMD_COLMOD, &[0x55])?; // 16-bit RGB565
        self.cmd_data(CMD_MADCTL, &[MADCTL_LANDSCAPE])?;
        self.cmd(CMD_INVON)?; // panel config: invert = 1
        self.cmd(CMD_DISPON)?;
        Ok(())
    }

    /// Set the address window in landscape coordinates and start
    /// a RAMWR transfer; subsequent data writes stream pixels.
    fn set_window(&mut self, x: u16, y: u16, w: u16, h: u16) -> Result<(), EspError> {
        let xs = COLSTART + x;
        let xe = xs + w - 1;
        let ys = ROWSTART + y;
        let ye = ys + h - 1;
        self.cmd_data(
            CMD_CASET,
            &[(xs >> 8) as u8, xs as u8, (xe >> 8) as u8, xe as u8],
        )?;
        self.cmd_data(
            CMD_RASET,
            &[(ys >> 8) as u8, ys as u8, (ye >> 8) as u8, ye as u8],
        )?;
        self.cmd(CMD_RAMWR)?;
        Ok(())
    }

    /// Fill a pixel rectangle with one colour.
    pub fn fill_rect(&mut self, x: u16, y: u16, w: u16, h: u16, color: u16) -> Result<(), EspError> {
        if w == 0 || h == 0 {
            return Ok(());
        }
        self.set_window(x, y, w, h)?;
        let px = [(color >> 8) as u8, color as u8];
        let mut chunk = [0u8; 480];
        for i in (0..chunk.len()).step_by(2) {
            chunk[i] = px[0];
            chunk[i + 1] = px[1];
        }
        let total = w as usize * h as usize * 2;
        let mut sent = 0usize;
        while sent < total {
            let n = (total - sent).min(chunk.len());
            self.data(&chunk[..n])?;
            sent += n;
        }
        Ok(())
    }

    pub fn clear(&mut self, color: u16) -> Result<(), EspError> {
        self.fill_rect(0, 0, WIDTH, HEIGHT, color)
    }

    /// Paint one grid row (16 px tall, full width) from 30 cells.
    /// The row is rendered into a stack strip buffer and pushed
    /// with a single window + stream, per the design's strip
    /// rendering. The 240x16x2 = 7,680 B strip lives on the main
    /// task's 64 KB stack (the async future is heap-pinned since
    /// the boot-crash fix, and the boot log prints the stack
    /// high-water mark), so a single strip is comfortable; no
    /// need to split it into halves.
    pub fn draw_cells(&mut self, row: usize, cells: &[Cell; COLS]) -> Result<(), EspError> {
        if row >= ROWS {
            return Ok(());
        }
        let mut strip = [0u8; (WIDTH as usize) * (CELL_H as usize) * 2];
        for cell_x in 0..COLS {
            let cell = cells[cell_x];
            let glyph = font::glyph(cell.ch);
            let fg = [(cell.fg >> 8) as u8, cell.fg as u8];
            let bg = [(cell.bg >> 8) as u8, cell.bg as u8];
            for r in 0..CELL_H as usize {
                let bits = glyph[r];
                for c in 0..CELL_W as usize {
                    let on = bits & (1 << c) != 0;
                    let px = if on { fg } else { bg };
                    let off = ((r * WIDTH as usize) + cell_x * CELL_W as usize + c) * 2;
                    strip[off] = px[0];
                    strip[off + 1] = px[1];
                }
            }
        }
        self.set_window(0, (row * CELL_H as usize) as u16, WIDTH, CELL_H)?;
        self.data(&strip)
    }
}
