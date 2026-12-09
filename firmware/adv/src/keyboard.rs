//! Cardputer ADV keyboard: TCA8418 keypad scanner on the internal
//! I2C bus (design doc section 5).
//!
//! The TCA8418 is configured exactly as in the M5Stack stack
//! (M5Cardputer's TCA8418KeyboardReader over the Adafruit driver):
//! begin() register defaults, matrix(7, 8), FIFO flush, key+GPI
//! interrupts enabled. The INT pin (G11) is not used; the main
//! loop polls the FIFO, which is equivalent for a single-threaded
//! UI (the FIFO holds up to 10 events).
//!
//! Event decode and the row/col remap are transcribed from
//! M5Cardputer (TCA8418.cpp get_key_event_raw / remap):
//!   state = raw & 0x80 (set = pressed), code = (raw & 0x7F) - 1,
//!   row = code / 10, col = code % 10,
//!   x = row * 2 + (col > 3 ? 1 : 0), y = (col + 4) % 4,
//! and the key map below is _key_value_map from M5Cardputer's
//! Keyboard.h, transcribed mechanically (special keys are encoded
//! as the CODE_* constants here instead of the HID-style codes).

use esp_idf_svc::hal::i2c::I2cDriver;
use esp_idf_svc::sys::EspError;

pub const TCA8418_ADDR: u8 = 0x34;

const REG_CFG: u8 = 0x01;
const REG_INT_STAT: u8 = 0x02;
const REG_KEY_LCK_EC: u8 = 0x03;
const REG_KEY_EVENT_A: u8 = 0x04;
const REG_GPIO_INT_STAT_1: u8 = 0x11;
const REG_KP_GPIO_1: u8 = 0x1D;
const REG_KP_GPIO_2: u8 = 0x1E;
const REG_GPI_EM_1: u8 = 0x20;
const REG_GPIO_DIR_1: u8 = 0x23;
const REG_GPIO_INT_EN_1: u8 = 0x1A;
const REG_GPIO_INT_LVL_1: u8 = 0x26;

const CFG_KE_IEN: u8 = 0x01;
const CFG_GPI_IEN: u8 = 0x02;

/// I2C timeout in FreeRTOS ticks (1000 Hz tick in this build).
const I2C_TIMEOUT_TICKS: u32 = 1000;

// Special-key codes used in KEYMAP (printable keys are their
// ASCII byte).
const CODE_NONE: u8 = 0x00;
const CODE_BACKSPACE: u8 = 0x80;
const CODE_TAB: u8 = 0x81;
const CODE_ENTER: u8 = 0x82;
const CODE_ESCAPE: u8 = 0x83;
const CODE_DELETE: u8 = 0x84;
const CODE_UP: u8 = 0x85;
const CODE_DOWN: u8 = 0x86;
const CODE_LEFT: u8 = 0x87;
const CODE_RIGHT: u8 = 0x88;
const CODE_FN: u8 = 0x89;
const CODE_SHIFT: u8 = 0x8A;
const CODE_CTRL: u8 = 0x8B;
const CODE_ALT: u8 = 0x8C;
const CODE_OPT: u8 = 0x8D;
// F1..F12 occupy 0x90..=0x9B; the UI does not use them.

/// (plain, shifted, fn) per key, [row y][column x], transcribed
/// from M5Cardputer Keyboard.h `_key_value_map`.
const KEYMAP: [[(u8, u8, u8); 14]; 4] = [
    [(b'`', b'~', CODE_ESCAPE), (b'1', b'!', 0x90), (b'2', b'@', 0x91), (b'3', b'#', 0x92), (b'4', b'$', 0x93), (b'5', b'%', 0x94), (b'6', b'^', 0x95), (b'7', b'&', 0x96), (b'8', b'*', 0x97), (b'9', b'(', 0x98), (b'0', b')', 0x99), (b'-', b'_', 0x9A), (b'=', b'+', 0x9B), (CODE_BACKSPACE, CODE_BACKSPACE, CODE_DELETE)],
    [(CODE_TAB, CODE_TAB, CODE_NONE), (b'q', b'Q', CODE_NONE), (b'w', b'W', CODE_NONE), (b'e', b'E', CODE_NONE), (b'r', b'R', CODE_NONE), (b't', b'T', CODE_NONE), (b'y', b'Y', CODE_NONE), (b'u', b'U', CODE_NONE), (b'i', b'I', CODE_NONE), (b'o', b'O', CODE_NONE), (b'p', b'P', CODE_NONE), (b'[', b'{', CODE_NONE), (b']', b'}', CODE_NONE), (b'\\', b'|', CODE_NONE)],
    [(CODE_FN, CODE_FN, CODE_FN), (CODE_SHIFT, CODE_SHIFT, CODE_NONE), (b'a', b'A', CODE_NONE), (b's', b'S', CODE_NONE), (b'd', b'D', CODE_NONE), (b'f', b'F', CODE_NONE), (b'g', b'G', CODE_NONE), (b'h', b'H', CODE_NONE), (b'j', b'J', CODE_NONE), (b'k', b'K', CODE_NONE), (b'l', b'L', CODE_NONE), (b';', b':', CODE_UP), (b'\'', b'"', CODE_NONE), (CODE_ENTER, CODE_ENTER, CODE_NONE)],
    [(CODE_CTRL, CODE_CTRL, CODE_NONE), (CODE_OPT, CODE_OPT, CODE_NONE), (CODE_ALT, CODE_ALT, CODE_NONE), (b'z', b'Z', CODE_NONE), (b'x', b'X', CODE_NONE), (b'c', b'C', CODE_NONE), (b'v', b'V', CODE_NONE), (b'b', b'B', CODE_NONE), (b'n', b'N', CODE_NONE), (b'm', b'M', CODE_NONE), (b',', b'<', CODE_LEFT), (b'.', b'>', CODE_DOWN), (b'/', b'?', CODE_RIGHT), (b' ', b' ', CODE_NONE)],
];

/// A user-level key event. Modifier keys (Fn, Shift, Ctrl, Alt,
/// Opt) never produce events; they are tracked inside the driver
/// and applied to the keys pressed while held, exactly as the
/// M5Cardputer library resolves them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum KeyEvent {
    Char(u8),
    Enter,
    Backspace,
    Delete,
    Tab,
    Esc,
    Up,
    Down,
    Left,
    Right,
}

pub struct Keyboard {
    i2c: I2cDriver<'static>,
    fn_held: bool,
    shift_held: bool,
    ctrl_held: bool,
    alt_held: bool,
}

impl Keyboard {
    /// Initialise the TCA8418 on the given internal-bus I2C driver
    /// (which this driver then owns). Follows M5Cardputer's
    /// TCA8418KeyboardReader setup sequence.
    pub fn new(mut i2c: I2cDriver<'static>) -> Result<Self, EspError> {
        // Adafruit_TCA8418::begin(): all pins input, all pins in
        // the event/gpio interrupt sets, falling-edge interrupts.
        for reg in [REG_GPIO_DIR_1, REG_GPIO_DIR_1 + 1, REG_GPIO_DIR_1 + 2] {
            Self::write(&mut i2c, reg, 0x00)?;
        }
        for reg in [REG_GPI_EM_1, REG_GPI_EM_1 + 1, REG_GPI_EM_1 + 2] {
            Self::write(&mut i2c, reg, 0xFF)?;
        }
        for reg in [REG_GPIO_INT_LVL_1, REG_GPIO_INT_LVL_1 + 1, REG_GPIO_INT_LVL_1 + 2] {
            Self::write(&mut i2c, reg, 0x00)?;
        }
        for reg in [REG_GPIO_INT_EN_1, REG_GPIO_INT_EN_1 + 1, REG_GPIO_INT_EN_1 + 2] {
            Self::write(&mut i2c, reg, 0xFF)?;
        }
        // matrix(7, 8): 7 rows on KP_GPIO_1, 8 columns on KP_GPIO_2.
        Self::write(&mut i2c, REG_KP_GPIO_1, 0x7F)?;
        Self::write(&mut i2c, REG_KP_GPIO_2, 0xFF)?;
        // flush(): drain stale events, read the GPIO int status
        // registers, clear INT_STAT.
        while Self::read(&mut i2c, REG_KEY_EVENT_A)? != 0 {}
        for reg in [REG_GPIO_INT_STAT_1, REG_GPIO_INT_STAT_1 + 1, REG_GPIO_INT_STAT_1 + 2] {
            let _ = Self::read(&mut i2c, reg)?;
        }
        Self::write(&mut i2c, REG_INT_STAT, 0x03)?;
        // enableInterrupts(): KE_IEN | GPI_IEN.
        let cfg = Self::read(&mut i2c, REG_CFG)?;
        Self::write(&mut i2c, REG_CFG, cfg | CFG_KE_IEN | CFG_GPI_IEN)?;
        Ok(Self {
            i2c,
            fn_held: false,
            shift_held: false,
            ctrl_held: false,
            alt_held: false,
        })
    }

    fn write(i2c: &mut I2cDriver, reg: u8, value: u8) -> Result<(), EspError> {
        i2c.write(TCA8418_ADDR, &[reg, value], I2C_TIMEOUT_TICKS)
    }

    fn read(i2c: &mut I2cDriver, reg: u8) -> Result<u8, EspError> {
        let mut buf = [0u8; 1];
        i2c.write_read(TCA8418_ADDR, &[reg], &mut buf, I2C_TIMEOUT_TICKS)?;
        Ok(buf[0])
    }

    /// Number of key events waiting in the FIFO (KEY_LCK_EC low
    /// nibble).
    pub fn pending(&mut self) -> Result<u8, EspError> {
        Ok(Self::read(&mut self.i2c, REG_KEY_LCK_EC)? & 0x0F)
    }

    /// Drain all pending key events, resolving modifiers, and
    /// append the resulting user events to `out`. Call regularly
    /// from the main loop (the FIFO holds 10 events).
    pub fn poll(&mut self, out: &mut Vec<KeyEvent>) -> Result<(), EspError> {
        loop {
            let raw = Self::read(&mut self.i2c, REG_KEY_EVENT_A)?;
            if raw == 0 {
                return Ok(());
            }
            if let Some(ev) = self.decode(raw) {
                out.push(ev);
            }
        }
    }

    fn decode(&mut self, raw: u8) -> Option<KeyEvent> {
        let pressed = raw & 0x80 != 0;
        let code = (raw & 0x7F).checked_sub(1)?;
        let row = code / 10;
        let col = code % 10;
        // M5Cardputer remap from scanner coordinates to the
        // physical 4x14 layout.
        let x = (row * 2 + if col > 3 { 1 } else { 0 }) as usize;
        let y = ((col + 4) % 4) as usize;
        if x >= 14 || y >= 4 {
            return None;
        }
        let (plain, shifted, fn_code) = KEYMAP[y][x];
        // Modifiers update state on both press and release and
        // never emit events themselves.
        match plain {
            CODE_FN => {
                self.fn_held = pressed;
                return None;
            }
            CODE_SHIFT => {
                self.shift_held = pressed;
                return None;
            }
            CODE_CTRL => {
                self.ctrl_held = pressed;
                return None;
            }
            CODE_ALT | CODE_OPT => {
                self.alt_held = pressed;
                return None;
            }
            _ => {}
        }
        if !pressed {
            return None; // the UI acts on presses only
        }
        let code = if self.fn_held {
            fn_code
        } else if self.shift_held {
            shifted
        } else {
            plain
        };
        match code {
            CODE_NONE => None,
            CODE_ENTER => Some(KeyEvent::Enter),
            CODE_BACKSPACE => Some(KeyEvent::Backspace),
            CODE_DELETE => Some(KeyEvent::Delete),
            CODE_TAB => Some(KeyEvent::Tab),
            CODE_ESCAPE => Some(KeyEvent::Esc),
            CODE_UP => Some(KeyEvent::Up),
            CODE_DOWN => Some(KeyEvent::Down),
            CODE_LEFT => Some(KeyEvent::Left),
            CODE_RIGHT => Some(KeyEvent::Right),
            0x20..=0x7E => Some(KeyEvent::Char(code)),
            _ => None, // F1..F12 and anything unmapped
        }
    }

    /// True while the Fn key is physically held (the status bar
    /// shows an Fn indicator).
    pub fn fn_held(&self) -> bool {
        self.fn_held
    }
}

