//! Minimal LCD output: the 320x170 RGB565 framebuffer as a 40x10
//! text grid (8x16 font): row 0 = status, rows 1..10 = log.

use std::fs::{File, OpenOptions};
use std::io::{self, Seek, SeekFrom, Write};

use crate::font;

pub const WIDTH: usize = 320;
pub const HEIGHT: usize = 170;
const CELL_W: usize = 8;
const CELL_H: usize = 16;
pub const COLS: usize = WIDTH / CELL_W; // 40
pub const ROWS: usize = HEIGHT / CELL_H; // 10

pub const WHITE: u16 = 0xFFFF;
pub const BLACK: u16 = 0x0000;
pub const CYAN: u16 = 0x07FF;
pub const STATUS_BG: u16 = 0x0010; // dark blue

pub struct Screen {
    fb: File,
    /// Bytes per framebuffer line (from sysfs; 640 when unpadded).
    stride: usize,
    shown: [Option<(String, u16, u16)>; ROWS],
}

impl Screen {
    /// `path` comes from the launcher (APPLAUNCH_LINUX_FBDEV_DEVICE)
    /// or defaults to /dev/fb0.
    pub fn open(path: &str) -> io::Result<Self> {
        let fb = OpenOptions::new().write(true).open(path)?;
        let name = path.rsplit('/').next().unwrap_or("fb0");
        let stride = std::fs::read_to_string(format!("/sys/class/graphics/{name}/stride"))
            .ok()
            .and_then(|s| s.trim().parse().ok())
            .unwrap_or(WIDTH * 2);
        Ok(Self { fb, stride, shown: Default::default() })
    }

    /// Draw `text` in `row` unless it already shows exactly that.
    pub fn row(&mut self, row: usize, text: &str, fg: u16, bg: u16) -> io::Result<()> {
        if row >= ROWS {
            return Ok(());
        }
        let want = (text.to_string(), fg, bg);
        if self.shown[row].as_ref() == Some(&want) {
            return Ok(());
        }
        let bytes = text.as_bytes();
        let (f, b) = (fg.to_le_bytes(), bg.to_le_bytes());
        let mut line = vec![0u8; WIDTH * 2];
        for r in 0..CELL_H {
            for col in 0..COLS {
                let ch = bytes.get(col).copied().unwrap_or(b' ');
                let bits = font::glyph(ch)[r];
                for c in 0..CELL_W {
                    let off = (col * CELL_W + c) * 2;
                    line[off..off + 2].copy_from_slice(if bits & (1 << c) != 0 { &f } else { &b });
                }
            }
            let y = row * CELL_H + r;
            self.fb.seek(SeekFrom::Start((y * self.stride) as u64))?;
            self.fb.write_all(&line)?;
        }
        self.shown[row] = Some(want);
        Ok(())
    }

    pub fn clear(&mut self) -> io::Result<()> {
        let blank = vec![0u8; self.stride];
        self.fb.seek(SeekFrom::Start(0))?;
        for _ in 0..HEIGHT {
            self.fb.write_all(&blank)?;
        }
        self.shown = Default::default();
        Ok(())
    }
}

/// Wrap `text` into rows of at most COLS characters.
pub fn wrap(text: &str) -> Vec<String> {
    let chars: Vec<char> = text.chars().collect();
    if chars.is_empty() {
        return vec![String::new()];
    }
    chars.chunks(COLS).map(|c| c.iter().collect()).collect()
}

