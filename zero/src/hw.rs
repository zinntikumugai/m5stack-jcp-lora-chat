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
use std::sync::atomic::{AtomicBool, Ordering};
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

/// Set whenever lora-phy's DIO1 wait observes an IRQ (lora-phy maps
/// every RX IRQ to DIO1, the preamble included). lora-phy clears the
/// IRQ before the deadline is polled again, so the deadline reads
/// this latch instead of the (already low) line.
pub static DIO1_SEEN: AtomicBool = AtomicBool::new(false);

/// The RX deadline. Never blocks the executor thread (Pending and
/// self-woken until it passes). Once an IRQ has been seen it extends
/// once to `in_flight` (longer than the longest gated frame), so a
/// frame already on the air completes inside the same rx() call.
pub struct RxDeadline<'a> {
    pub end: Instant,
    pub dio1: &'a Line,
    pub in_flight: Duration,
    pub extended: bool,
}

impl std::future::Future for RxDeadline<'_> {
    type Output = ();
    fn poll(mut self: std::pin::Pin<&mut Self>, cx: &mut std::task::Context<'_>) -> std::task::Poll<()> {
        if !self.extended && (DIO1_SEEN.load(Ordering::Relaxed) || self.dio1.is_high().unwrap_or(false)) {
            self.end = Instant::now() + self.in_flight;
            self.extended = true;
        }
        if Instant::now() >= self.end {
            std::task::Poll::Ready(())
        } else {
            cx.waker().wake_by_ref();
            std::task::Poll::Pending
        }
    }
}

/// BUSY waits are short (us..ms): poll synchronously so a radio
/// operation never yields half-way. DIO1 (the IRQ) yields on EVERY
/// check, high or low: lora-phy's rx() loops on a level-triggered
/// DIO1, so a DIO1 stuck high with no readable IRQ flags (seen on
/// the Core2) must not starve the caller's RX deadline.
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
                if self.offset == PIN_DIO1 {
                    DIO1_SEEN.store(true, Ordering::Relaxed);
                }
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

/// Read key presses on a thread; sends the key code of each press.
pub fn spawn_keyboard(tx: std::sync::mpsc::Sender<u16>) -> io::Result<()> {
    let mut f = File::open(KEYBOARD)?;
    std::thread::spawn(move || {
        let mut ev = [0u8; EVENT_SIZE];
        while f.read_exact(&mut ev).is_ok() {
            let ty = u16::from_ne_bytes([ev[16], ev[17]]);
            let code = u16::from_ne_bytes([ev[18], ev[19]]);
            let value = i32::from_ne_bytes([ev[20], ev[21], ev[22], ev[23]]);
            if ty == EV_KEY && value == 1 && tx.send(code).is_err() {
                break;
            }
        }
    });
    Ok(())
}
