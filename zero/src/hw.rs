//! Cardputer Zero hardware glue for the Cap LoRa-1262 (verified on
//! the device 2026-12-12): SX1262 on /dev/spidev0.1 (kernel-owned
//! CS1 = GPIO7), RESET GPIO26, BUSY GPIO22, DIO1 GPIO23 on
//! /dev/gpiochip0; Cap 5 V via the ext_5v_out LED class device;
//! RF switch enable = PI4IOE5V6408 @ I2C1 0x43 pin P0 (ID reg 0x01
//! reads 0xA2).
//!
//! lora-phy is async (embedded-hal-async). Everything here is a
//! blocking Linux call wrapped in an async fn, driven by
//! `futures::executor::block_on` on one thread, like the ADV.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::sync::Arc;
use std::time::{Duration, Instant};

use embedded_hal::digital::{ErrorType as PinErrorType, OutputPin};
use embedded_hal::spi::ErrorType as SpiErrorType;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;
use embedded_hal_async::spi::{Operation, SpiDevice};
use gpiocdev::line::Value;
use gpiocdev::Request;
use spidev::{SpiModeFlags, Spidev, SpidevOptions, SpidevTransfer};

pub const SPI_DEV: &str = "/dev/spidev0.1";
pub const GPIO_CHIP: &str = "/dev/gpiochip0";
pub const PIN_BUSY: u32 = 22;
pub const PIN_DIO1: u32 = 23;
pub const PIN_RESET: u32 = 26;
/// Same clock as M5's Cap-LoRa app / Meshtastic on this board.
const SPI_HZ: u32 = 1_000_000;
const EXT5V: &str = "/sys/class/leds/ext_5v_out/brightness";
const I2C_BUS: &str = "/dev/i2c-1";
const PI4IO_ADDR: u16 = 0x43;
const I2C_SLAVE: libc::c_ulong = 0x0703;

// ---- delay ----

/// Async delay backed by thread::sleep (one-thread block_on).
pub struct StdDelay;

impl DelayNs for StdDelay {
    async fn delay_ns(&mut self, ns: u32) {
        std::thread::sleep(Duration::from_nanos(u64::from(ns)));
    }
    async fn delay_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(u64::from(ms)));
    }
}

// ---- Cap power + RF switch ----

/// Turn the Cap's 5 V rail on and enable the antenna switch
/// (PI4IOE P0 = output high). Returns the expander ID byte.
pub fn cap_power_on() -> io::Result<u8> {
    std::fs::write(EXT5V, b"1")?;
    std::thread::sleep(Duration::from_millis(50));
    let mut i2c = OpenOptions::new().read(true).write(true).open(I2C_BUS)?;
    if unsafe { libc::ioctl(i2c.as_raw_fd(), I2C_SLAVE as _, libc::c_ulong::from(PI4IO_ADDR)) } < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut reg = |r: u8| -> io::Result<u8> {
        i2c.write_all(&[r])?;
        let mut b = [0u8; 1];
        i2c.read_exact(&mut b)?;
        Ok(b[0])
    };
    let id = reg(0x01)?;
    let (dir, out, hiz) = (reg(0x03)?, reg(0x05)?, reg(0x07)?);
    // Output value first, then direction, then release high-Z.
    i2c.write_all(&[0x05, out | 0x01])?;
    i2c.write_all(&[0x03, dir | 0x01])?;
    i2c.write_all(&[0x07, hiz & !0x01])?;
    Ok(id)
}

// ---- GPIO ----

/// One request owns RESET (output), BUSY and DIO1 (inputs).
pub fn request_lines() -> gpiocdev::Result<Arc<Request>> {
    Ok(Arc::new(
        Request::builder()
            .on_chip(GPIO_CHIP)
            .with_consumer("jcp1-zero")
            .with_line(PIN_BUSY)
            .as_input()
            .with_line(PIN_DIO1)
            .as_input()
            .with_line(PIN_RESET)
            .as_output(Value::Active)
            .request()?,
    ))
}

#[derive(Debug)]
pub struct PinError;

impl embedded_hal::digital::Error for PinError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

pub struct Line {
    req: Arc<Request>,
    offset: u32,
}

impl Line {
    pub fn new(req: &Arc<Request>, offset: u32) -> Self {
        Self { req: req.clone(), offset }
    }

    pub fn is_high(&self) -> Result<bool, PinError> {
        self.req
            .value(self.offset)
            .map(|v| v == Value::Active)
            .map_err(|_| PinError)
    }
}

impl PinErrorType for Line {
    type Error = PinError;
}

impl OutputPin for Line {
    fn set_low(&mut self) -> Result<(), PinError> {
        self.req.set_value(self.offset, Value::Inactive).map_err(|_| PinError)
    }
    fn set_high(&mut self) -> Result<(), PinError> {
        self.req.set_value(self.offset, Value::Active).map_err(|_| PinError)
    }
}

/// Resolves on the next poll after waking itself: lets a
/// `select` with a timeout get control while DIO1 is low.
struct YieldOnce(bool);

impl std::future::Future for YieldOnce {
    type Output = ();
    fn poll(mut self: std::pin::Pin<&mut Self>, cx: &mut std::task::Context<'_>) -> std::task::Poll<()> {
        if self.0 {
            std::task::Poll::Ready(())
        } else {
            self.0 = true;
            cx.waker().wake_by_ref();
            std::task::Poll::Pending
        }
    }
}

/// lora-phy waits on these during init and TX (RX is raw, see
/// radio.rs). BUSY waits are short (us..ms) and poll synchronously;
/// DIO1 waits yield between checks so they never spin the thread.
impl Wait for Line {
    async fn wait_for_high(&mut self) -> Result<(), PinError> {
        loop {
            let high = self.is_high()?;
            if self.offset == PIN_DIO1 {
                if !high {
                    std::thread::sleep(Duration::from_millis(1));
                }
                YieldOnce(false).await;
            } else if !high {
                std::thread::sleep(Duration::from_micros(50));
            }
            if high {
                return Ok(());
            }
        }
    }
    async fn wait_for_low(&mut self) -> Result<(), PinError> {
        let start = Instant::now();
        while self.is_high()? {
            if start.elapsed() > Duration::from_millis(1000) {
                return Err(PinError);
            }
            std::thread::sleep(Duration::from_micros(50));
        }
        Ok(())
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), PinError> {
        self.wait_for_high().await
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), PinError> {
        self.wait_for_low().await
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), PinError> {
        Err(PinError) // not used by lora-phy
    }
}

// ---- SPI ----

#[derive(Debug)]
pub struct SpiError(#[allow(dead_code)] pub io::Error);

impl embedded_hal::spi::Error for SpiError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

/// spidev with the kernel driving CS: all operations of one
/// transaction go into a single SPI_IOC_MESSAGE, so CS stays
/// asserted across them (cs_change = 0).
#[derive(Clone)]
pub struct Spi(Arc<Spidev>);

impl Spi {
    pub fn open() -> io::Result<Self> {
        let mut dev = Spidev::open(SPI_DEV)?;
        dev.configure(
            &SpidevOptions::new()
                .bits_per_word(8)
                .max_speed_hz(SPI_HZ)
                .mode(SpiModeFlags::SPI_MODE_0)
                .build(),
        )?;
        Ok(Self(Arc::new(dev)))
    }
}

impl SpiErrorType for Spi {
    type Error = SpiError;
}

impl SpiDevice<u8> for Spi {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), SpiError> {
        // TransferInPlace needs a separate TX copy for the ioctl.
        let copies: Vec<Vec<u8>> = operations
            .iter()
            .map(|op| match op {
                Operation::TransferInPlace(b) => b.to_vec(),
                _ => Vec::new(),
            })
            .collect();
        let mut xfers: Vec<SpidevTransfer<'_, '_>> = Vec::with_capacity(operations.len());
        for (op, copy) in operations.iter_mut().zip(copies.iter()) {
            xfers.push(match op {
                Operation::Read(b) => SpidevTransfer::read(b),
                Operation::Write(b) => SpidevTransfer::write(b),
                Operation::Transfer(r, w) => {
                    // embedded-hal allows unequal lengths; spidev does not.
                    if r.len() != w.len() {
                        return Err(SpiError(io::Error::from(io::ErrorKind::InvalidInput)));
                    }
                    SpidevTransfer::read_write(w, r)
                }
                Operation::TransferInPlace(b) => SpidevTransfer::read_write(copy, b),
                Operation::DelayNs(ns) => SpidevTransfer::delay((*ns / 1000).min(u32::from(u16::MAX)) as u16),
            });
        }
        self.0.transfer_multiple(&mut xfers).map_err(SpiError)
    }
}

// ---- keyboard ----

/// Linux input_event on aarch64: timeval(16) type(2) code(2) value(4).
const EVENT_SIZE: usize = 24;
const EV_KEY: u16 = 1;
pub const KEY_ESC: u16 = 1;
pub const KEYBOARD: &str = "/dev/input/by-path/platform-3f804000.i2c-event";

/// Read key events on a thread; sends (code, value) for press
/// (1), auto-repeat (2) and release (0).
pub fn spawn_keyboard(tx: std::sync::mpsc::Sender<(u16, i32)>) -> io::Result<()> {
    let mut f = File::open(KEYBOARD)?;
    std::thread::spawn(move || {
        let mut ev = [0u8; EVENT_SIZE];
        while f.read_exact(&mut ev).is_ok() {
            let ty = u16::from_ne_bytes([ev[16], ev[17]]);
            let code = u16::from_ne_bytes([ev[18], ev[19]]);
            let value = i32::from_ne_bytes([ev[20], ev[21], ev[22], ev[23]]);
            if ty == EV_KEY && tx.send((code, value)).is_err() {
                break;
            }
        }
    });
    Ok(())
}

pub const KEY_BACKSPACE: u16 = 14;
pub const KEY_ENTER: u16 = 28;
const KEY_LEFTSHIFT: u16 = 42;
const KEY_RIGHTSHIFT: u16 = 54;

/// US layout for the Linux key codes 2..=57 (unshifted, shifted);
/// '\0' = no character.
const KEYMAP: [(u8, u8); 56] = {
    let plain = b"\0\x1b1234567890-=\0\0qwertyuiop[]\0\0asdfghjkl;'`\0\\zxcvbnm,./\0\0\0 ";
    let shift = b"\0\x1b!@#$%^&*()_+\0\0QWERTYUIOP{}\0\0ASDFGHJKL:\"~\0|ZXCVBNM<>?\0\0\0 ";
    let mut t = [(0u8, 0u8); 56];
    let mut i = 0;
    while i < 56 {
        t[i] = (plain[i + 2], shift[i + 2]);
        i += 1;
    }
    t
};

/// The Zero's Sym layer: the keypad driver emits these codes for the
/// symbols, whatever the US layout says (from the device's
/// /usr/share/keymaps/tca8418_keypad_m5stack_keymap.map, 2026-12-12).
/// Checked before the US table and independent of Shift.
const SYM_CODES: [(u16, u8); 32] = [
    (26, b'!'), (27, b'@'), (39, b'#'), (40, b'$'), (41, b'%'), (43, b'^'),
    (51, b'&'), (52, b'*'), (53, b'('), (94, b')'),
    (55, b'~'), (69, b'`'), (70, b'_'), (71, b'-'), (72, b'+'), (73, b'='),
    (74, b'['), (75, b']'), (76, b'{'), (77, b'}'),
    (79, b';'), (80, b':'), (81, b'\''), (82, b'"'), (83, b'<'), (85, b'>'),
    (86, b'\\'), (89, b'|'),
    (90, b','), (91, b'.'), (92, b'/'), (93, b'?'),
];

/// Shift tracking + key code -> printable ASCII.
#[derive(Default)]
pub struct KeyState {
    shift: bool,
}

impl KeyState {
    /// Feed one event; returns the printable character it types.
    pub fn feed(&mut self, code: u16, value: i32) -> Option<char> {
        if code == KEY_LEFTSHIFT || code == KEY_RIGHTSHIFT {
            self.shift = value != 0;
            return None;
        }
        if value == 0 {
            return None;
        }
        if let Some(&(_, c)) = SYM_CODES.iter().find(|(k, _)| *k == code) {
            return Some(c as char);
        }
        if !(2..=57).contains(&code) {
            return None;
        }
        let (p, s) = KEYMAP[usize::from(code) - 2];
        let c = if self.shift { s } else { p };
        (0x20..=0x7E).contains(&c).then_some(c as char)
    }
}
