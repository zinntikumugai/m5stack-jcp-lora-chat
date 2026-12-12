//! Minimal LCD output: the 320x170 RGB565 framebuffer as a 40x10
//! text grid (8x16 font): row 0 = status, rows 1..10 = log.

use std::fs::OpenOptions;
use std::io;
use std::os::fd::AsRawFd;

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

/// The framebuffer is written through a shared mapping, never
/// write(2): this panel (DRM fbdev, deferred I/O) only pushes
/// pages dirtied through mmap to the LCD (verified 2026-12-12 --
/// write() output never appeared; the preinstalled apps mmap too).
pub struct Screen {
    map: *mut u8,
    len: usize,
    /// Bytes per framebuffer line (from sysfs; 640 when unpadded).
    stride: usize,
    shown: [Option<(String, u16, u16)>; ROWS],
}

impl Drop for Screen {
    fn drop(&mut self) {
        unsafe { libc::munmap(self.map.cast(), self.len) };
    }
}

impl Screen {
    /// `path` comes from the launcher (APPLAUNCH_LINUX_FBDEV_DEVICE)
    /// or defaults to /dev/fb0.
    pub fn open(path: &str) -> io::Result<Self> {
        let fb = OpenOptions::new().read(true).write(true).open(path)?;
        // /dev/fb_lcd is a symlink: resolve it for the sysfs name.
        let real = std::fs::canonicalize(path)?;
        let name = real.file_name().and_then(|n| n.to_str()).unwrap_or("fb0").to_string();
        let stride: usize = std::fs::read_to_string(format!("/sys/class/graphics/{name}/stride"))
            .ok()
            .and_then(|s| s.trim().parse().ok())
            .unwrap_or(WIDTH * 2);
        if stride < WIDTH * 2 {
            return Err(io::Error::other(format!("{name}: stride {stride} < {}", WIDTH * 2)));
        }
        let len = stride * HEIGHT;
        let map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fb.as_raw_fd(),
                0,
            )
        };
        if map == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        // The mapping stays valid after the File closes.
        Ok(Self { map: map.cast(), len, stride, shown: Default::default() })
    }

    fn put(&mut self, offset: usize, data: &[u8]) {
        assert!(offset + data.len() <= self.len);
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.map.add(offset), data.len()) };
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
            self.put(y * self.stride, &line);
        }
        self.shown[row] = Some(want);
        Ok(())
    }

    pub fn clear(&mut self) -> io::Result<()> {
        let blank = vec![0u8; self.len];
        self.put(0, &blank);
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

