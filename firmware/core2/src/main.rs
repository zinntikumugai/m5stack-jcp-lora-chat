//! JCP TX-check firmware: M5Stack Core2 + Module13.2 LoRa-1262 (M149,
//! containing a Stamp LoRa-1262 / SX1262). Companion transmitter for the
//! M1 Cardputer ADV receiver (firmware/adv, RX-only).
//!
//! Behaviour:
//!   boot -> initialise the Core2's AXP192 PMIC to drive 5 V onto the
//!   M-Bus (without this the stacked module is simply unpowered: the
//!   AXP192's power-on state does not feed BUS_5V, and the Arduino
//!   M5Core2 library's begin() even selects M-Bus *input* mode when
//!   USB VBUS is present) -> find the module's M5IOE1 expander on the
//!   Core2 internal I2C bus -> run the official power/reset sequence
//!   for the Stamp ->
//!   init the SX1262 with the JCP PHY profile from `jcp1-core` ->
//!   continuous receive (same logging as M1) with a serial command
//!   interface on the USB-UART console:
//!     'T' = transmit ONE gated JCP CHAT frame (Src = this node,
//!           Dst = broadcast, payload = fixed test string)
//!     'C' = transmit a burst of 10 such frames, 1 s apart (for
//!           oscilloscope burst-timing measurements)
//!   Every transmission passes the `jcp1-core` TX gate: time-on-air
//!   check (< 350 ms), LBT (instantaneous RSSI via the SX1262
//!   GetRssiInst command, threshold -80 dBm; busy channel = skip, never
//!   forced) and the rolling-hour airtime budget. TX power is fixed by
//!   the JP-STAMP profile (8 dBm); nothing about the radio is
//!   user-adjustable.
//!
//!   The airtime budget ledger is persisted in NVS (round 7): it is
//!   saved on every recorded transmission and restored at boot --
//!   conservatively re-anchored, see `jcp1_core::gate` -- before any
//!   transmission is possible, so a reboot (including the `R`
//!   recovery restart) does not reset the rolling-hour allowance.
//!
//! Pin mapping (primary sources, see README.md for the full derivation):
//!   The module's M-Bus nets are fixed for SPI (MOSI pin 7, MISO pin 9,
//!   SCK pin 11) and I2C (SDA pin 17, SCL pin 18); NSS / BUSY / IRQ are
//!   routed by the module's DIP switches SW1 / SW3. Cross-referencing
//!   the official Module13.2 schematic (which M-Bus pin each switch
//!   position selects) with the official Core2 M-Bus table gives, for
//!   the DIP configuration this firmware expects:
//!     SCK  = G18 (M-Bus 11), MOSI = G23 (M-Bus 7), MISO = G38 (M-Bus 9)
//!     NSS  = G27 (M-Bus 21, SW1 position 3 ON)
//!     BUSY = G19 (M-Bus 22, SW1 position 7 ON)
//!     DIO1 = G35 (M-Bus 2,  SW3 position 1 ON)
//!     I2C  = SDA G21 / SCL G22 (Core2 internal bus, M-Bus 17/18)
//!   The SX1262 reset line is NOT an ESP32 GPIO on this module: it is
//!   driven by the onboard M5IOE1 expander (IO2), as are the RF bypass
//!   control (IO3) and the module 3.3 V power enable (IO5). lora-phy
//!   still wants a reset GPIO; it is given a dummy (G13, an M-Bus pin
//!   the module does not use) because the real reset pulse is issued
//!   over I2C before the radio is initialised.
//!
//! Radio parameters come ONLY from `jcp1_core::phy` (922.8 MHz = CH4,
//! BW125, SF7, CR 4/5, preamble 8, private sync word 0x12 via
//! is_public_network=false) and the TX power ONLY from
//! `jcp1_core::phy::Profile::JpStamp` (8 dBm). The vendor sample
//! defaults (868 MHz, SF12, 22 dBm, sync 0x34) are intentionally NOT
//! used anywhere. TCXO / regulator choices follow the M5Stack official
//! Module13.2 tutorial, which calls RadioLib
//! `begin(..., tcxoVoltage = 3.0, useRegulatorLDO = true)`: hence
//! TcxoCtrlVoltage::Ctrl3V0 and use_dcdc = false.

mod font;
mod lcd;
mod touch;

use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::i2c::{APBTickType, I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::spi::{config::Config as SpiConfig, SpiDeviceDriver, SpiDriver, SpiError};
use esp_idf_svc::hal::units::Hertz;
#[cfg(feature = "tx-enabled")]
use esp_idf_svc::nvs::{EspNvs, EspNvsPartition, NvsDefault};
use esp_idf_svc::sys::EspError;

use embedded_hal::spi::ErrorType as SpiErrorType;
use embedded_hal_async::spi::{Operation, SpiDevice as AsyncSpiDevice};

use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::mod_params::{
    Bandwidth, CodingRate, ModulationParams, PacketParams, SpreadingFactor,
};
use lora_phy::mod_traits::RadioKind;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use lora_phy::{LoRa, RxMode};

use jcp1_core::frame::{Frame, FLAG_ENCRYPTED, HEADER_LEN, MAGIC, MAX_FRAME_LEN};
use jcp1_core::frame::FrameType;
#[cfg(feature = "tx-enabled")]
use jcp1_core::frame::BROADCAST;
#[cfg(feature = "tx-enabled")]
use jcp1_core::gate::{self, Budget};
use jcp1_core::phy::{self as jcp_phy, Profile};

/// Whether this build includes the gated TX path ('T' / 'C'
/// commands). Repository rule (AGENTS.md rule 5): TX is compiled in
/// only through the deliberate `tx-enabled` cargo feature; default
/// builds are receive-only.
const TX_ENABLED: bool = cfg!(feature = "tx-enabled");
/// This node's JCP id (the ADV receiver under test is node 1).
const NODE_ID: u8 = 2;
/// Fixed test payload for 'T' / 'C' transmissions.
#[cfg(feature = "tx-enabled")]
const TEST_PAYLOAD: &[u8] = b"JCP TEST 12345";
/// 'C' burst length (frames) and spacing.
#[cfg(feature = "tx-enabled")]
const BURST_FRAMES: u32 = 10;
#[cfg(feature = "tx-enabled")]
const BURST_INTERVAL: Duration = Duration::from_secs(1);
/// How long one main-loop RX wait may block before commands are polled
/// again. DIO1 is a latched level (the IRQ flags hold until cleared),
/// so a packet that arrives during the gap is not lost: the next poll
/// sees DIO1 still high.
/// Touch-button poll period (FT6336 over I2C; ~1 ms per read).
const TOUCH_POLL: Duration = Duration::from_millis(50);
const RX_POLL_SLICE: Duration = Duration::from_millis(200);
/// DIO1 GPIO polling interval while waiting for a packet.
///
/// This MUST be at least one FreeRTOS tick, and is set to two:
/// CONFIG_FREERTOS_HZ=100 here, so one tick is 10 ms, and
/// std::thread::sleep goes through ESP-IDF's usleep(), which
/// busy-waits with esp_rom_delay_us() for any request shorter than
/// one tick instead of blocking (components/newlib/time.c). The
/// original 2 ms interval therefore never yielded: the main task
/// spun in esp_rom_delay_us, IDLE0 never ran, and the task
/// watchdog fired every 5 s in hardware acceptance 2026-12-11
/// (backtrace: main closure -> std::thread::sleep -> usleep).
/// 20 ms takes usleep's vTaskDelay(2) path and blocks 10-20 ms,
/// so the idle task runs on every poll. DIO1 is latched until
/// cleared, so the coarser cadence cannot miss a packet; it only
/// adds at most 20 ms of RX latency, well inside the 200 ms
/// command slice.
const RX_DIO1_POLL_INTERVAL: Duration = Duration::from_millis(20);

// ---- SX1262 SPI pins on Core2 (see header comment) ----
const BUSY_GPIO_NUM: i32 = 19;
const DIO1_GPIO_NUM: i32 = 35;

// ---- M5IOE1 (module IO expander: RST / BYPASS / PWR_EN) ----
//
// Register map and semantics follow M5Stack's M5IOE1 library
// (github.com/m5stack/M5IOE1, src/M5IOE1.h / M5IOE1.cpp), used as
// documentation only: GPIO mode/output/pull/drive are 16-bit register
// pairs (low byte at the _L address) with one bit per pin; pin numbers
// in the library enum are 0-based (M5IOE1_PIN_n = index n-1).
// pinMode(OUTPUT) sets MODE bit = 1 and clears the PU/PD/DRV bits
// (DRV bit 0 = push-pull). All three module control pins are in the
// low byte, so single-byte read-modify-write on the _L registers is
// sufficient.

/// SW2 selects 0x74 (A=0,B=0) .. 0x71 (A=1,B=1); probe all four.
const IOE_ADDRS: [u8; 4] = [0x74, 0x73, 0x72, 0x71];
const REG_UID_L: u8 = 0x00;
const REG_REV: u8 = 0x02;
const REG_GPIO_MODE_L: u8 = 0x03;
const REG_GPIO_OUT_L: u8 = 0x05;
const REG_GPIO_PU_L: u8 = 0x09;
const REG_GPIO_PD_L: u8 = 0x0B;
const REG_GPIO_DRV_L: u8 = 0x13;
const IOE_LORA_RST: u8 = 1; // M5IOE1 IO2
const IOE_BYPASS: u8 = 2; //   M5IOE1 IO3
const IOE_PWR_EN: u8 = 4; //   M5IOE1 IO5

/// Transaction timeout for I2C transfers, in FreeRTOS ticks. The
/// generated sdkconfig for this build has CONFIG_FREERTOS_HZ=100, so
/// 1000 ticks = 10 s -- a hundred times the official M5IOE1 library's
/// legacy-driver timeout of 100 ms (M5IOE1_I2C_LEGACY_TIMEOUT_MS,
/// M5IOE1_i2c_compat.h:496). This is NOT the timeout that fired on
/// zin3's hardware: in his log the UID write_read returned
/// ESP_ERR_TIMEOUT in under a millisecond despite this 10 s budget,
/// i.e. the abort came from the I2C controller's SCL (clock-stretch)
/// timeout, not from ticks_to_wait expiring. See I2C_SCL_TIMEOUT.
const I2C_TIMEOUT_TICKS: u32 = 1000;

/// SCL (clock-stretch / bus) timeout handed to i2c_set_timeout() via
/// I2cConfig::timeout. On ESP32 this is a 20-bit count of APB cycles
/// (components/soc/esp32/include/soc/i2c_struct.h: tout:20), so the
/// maximum is 0xFFFFF = 1,048,575 cycles ~= 13.1 ms at the 80 MHz APB
/// clock. Round 2 of debugging never set it at all: esp-idf-hal only
/// calls i2c_set_timeout when the config carries a timeout
/// (esp-idf-hal 0.46.2 src/i2c.rs:285), and the IDF 5.2.3 legacy
/// driver does not set tout in master mode (i2c_ll_master_init in
/// components/hal/esp32/include/hal/i2c_ll.h leaves the register at
/// its reset value; only slave mode gets I2C_SLAVE_TIMEOUT_DEFAULT).
/// The M5IOE1 is an MCU that stretches SCL while it services a read,
/// so every register read tripped the controller timeout while the
/// bare address ACK still succeeded -- exactly zin3's symptom.
/// esp-idf-hal converts the Duration with a 12 ns tick (1e9/80 MHz
/// truncated), so 12.5 ms becomes 1,041,667 cycles, just under the
/// 20-bit field maximum.
const I2C_SCL_TIMEOUT: Duration = Duration::from_micros(12_500);

fn ioe_read(i2c: &mut I2cDriver, addr: u8, reg: u8, buf: &mut [u8]) -> Result<(), EspError> {
    i2c.write_read(addr, &[reg], buf, I2C_TIMEOUT_TICKS)
}

fn ioe_rmw(i2c: &mut I2cDriver, addr: u8, reg: u8, set: bool, mask: u8) -> Result<(), EspError> {
    let mut cur = [0u8; 1];
    ioe_read(i2c, addr, reg, &mut cur)?;
    let next = if set { cur[0] | mask } else { cur[0] & !mask };
    i2c.write(addr, &[reg, next], I2C_TIMEOUT_TICKS)
}

/// Configure one M5IOE1 pin as a push-pull output at the given level,
/// mirroring the official tutorial's setExpanderOutput()
/// (pinMode(OUTPUT) + setDriveMode(PUSHPULL) + digitalWrite).
fn ioe_set_output(i2c: &mut I2cDriver, addr: u8, pin: u8, level: bool) -> Result<(), EspError> {
    let mask = 1u8 << pin;
    ioe_rmw(i2c, addr, REG_GPIO_PU_L, false, mask)?;
    ioe_rmw(i2c, addr, REG_GPIO_PD_L, false, mask)?;
    ioe_rmw(i2c, addr, REG_GPIO_DRV_L, false, mask)?; // 0 = push-pull
    ioe_rmw(i2c, addr, REG_GPIO_MODE_L, true, mask)?; // 1 = output
    ioe_rmw(i2c, addr, REG_GPIO_OUT_L, level, mask)?;
    Ok(())
}

/// Read a register with a STOP-separated transaction (write the
/// register pointer, STOP, then a plain read) instead of the combined
/// repeated-start `write_read`. Some MCU-based expanders answer one
/// style but not the other right after power-up; the probe tries both
/// and logs which one worked.
fn ioe_read_split(i2c: &mut I2cDriver, addr: u8, reg: u8, buf: &mut [u8]) -> Result<(), EspError> {
    i2c.write(addr, &[reg], I2C_TIMEOUT_TICKS)?;
    std::thread::sleep(Duration::from_millis(1));
    i2c.read(addr, buf, I2C_TIMEOUT_TICKS)
}

/// The official library's wake signal, mirrored from
/// M5IOE1_I2C_LEGACY_SEND_WAKE (M5IOE1_i2c_compat.h:581-591): one
/// write_read of register 0x00 with a 10 ms timeout, result
/// deliberately ignored -- the IOE1 wakes on an SDA falling-edge
/// interrupt and may not answer properly while it is waking, so the
/// transfer itself is the signal, not the data. begin() sends this
/// before every identification attempt and waits 10 ms afterwards
/// (M5IOE1.cpp _tryInitCandidate, lines 4521-4549; on failure it
/// waits 800 ms and wakes again). Our tick rate is 100 Hz, so
/// 2 ticks (= 20 ms) is the shortest timeout that covers 10 ms.
fn ioe_wake(i2c: &mut I2cDriver, addr: u8) -> Result<(), EspError> {
    let mut dummy = [0u8; 1];
    i2c.write_read(addr, &[REG_UID_L], &mut dummy, 2)
}

/// Classic 9-clock I2C bus recovery, done once with raw GPIO before
/// the I2C driver takes over the pins (the IDF 5.2.3 legacy driver
/// has no i2c_master_bus_reset equivalent). If a slave was left
/// mid-transfer holding SDA low, up to 9 SCL pulses let it finish
/// and release the bus; a STOP condition follows. The result is
/// logged so the next hardware log shows whether SDA was stuck.
fn i2c_bus_recovery() {
    use esp_idf_svc::sys::*;
    const SDA: gpio_num_t = gpio_num_t_GPIO_NUM_21;
    const SCL: gpio_num_t = gpio_num_t_GPIO_NUM_22;
    unsafe {
        for pin in [SDA, SCL] {
            gpio_set_pull_mode(pin, gpio_pull_mode_t_GPIO_PULLUP_ONLY);
            gpio_set_direction(pin, gpio_mode_t_GPIO_MODE_INPUT_OUTPUT_OD);
            gpio_set_level(pin, 1);
        }
        std::thread::sleep(Duration::from_millis(1));
        let sda_stuck = gpio_get_level(SDA) == 0;
        let mut clocks = 0u32;
        if sda_stuck {
            for _ in 0..9 {
                gpio_set_level(SCL, 0);
                std::thread::sleep(Duration::from_micros(10));
                gpio_set_level(SCL, 1);
                std::thread::sleep(Duration::from_micros(10));
                clocks += 1;
                if gpio_get_level(SDA) != 0 {
                    break;
                }
            }
        }
        // STOP: SDA low -> high while SCL is high.
        gpio_set_level(SDA, 0);
        std::thread::sleep(Duration::from_micros(10));
        gpio_set_level(SCL, 1);
        std::thread::sleep(Duration::from_micros(10));
        gpio_set_level(SDA, 1);
        log::info!(
            "I2C bus recovery before driver init: SDA was {}, {clocks} SCL clock(s) + STOP issued",
            if sda_stuck { "STUCK LOW" } else { "released" }
        );
    }
}

/// Find the M5IOE1 at whichever address SW2 selects.
///
/// The first firmware version did exactly one combined write_read of
/// the UID register per address, immediately after the AXP192 turned
/// the M-Bus rail on, and swallowed the error. On real hardware the
/// chip ACKed its address in the bus scan yet every identification
/// read failed: the expander is an MCU that needs a moment to boot
/// once BUS_5V comes up, and a single fast-failing attempt per address
/// exhausts all four candidates before it is ready. The official
/// M5IOE1 library never does that: begin() waits 50 ms + 100 ms
/// around bus init and every register read is retried (2 attempts,
/// 50 ms apart). This probe therefore retries all candidates for a
/// few seconds, tries both transaction styles, and logs the raw
/// UID/REV bytes (or the exact esp error) for every address that
/// ACKs, so a failing run is conclusive from the log alone.
///
/// Identification criterion (same as the official library's
/// _initDevice): the UID read (reg 0x00, 2 bytes) and the REV read
/// (reg 0x02, 1 byte) both succeed. The official library has no fixed
/// expected UID; its REV check is a per-address switch-encoding rule
/// with "no rule -> allow", so the raw values are logged, not gated.
///
/// Round 3 (zin3's log of the round-2 build, commit e47a059) killed
/// the boot-timing theory: even 'R' pressed ~15 s after power-up
/// failed identically, and every UID write_read returned
/// ESP_ERR_TIMEOUT in under a millisecond against a 10 s transaction
/// timeout -- the controller's SCL timeout was firing while the
/// M5IOE1 stretched the clock (see I2C_SCL_TIMEOUT; the driver now
/// sets it to the ESP32 maximum). The chip also never got the wake
/// signal the official begin() sends before identification. This
/// probe therefore wakes each ACKing address at the start of every
/// round (ioe_wake + 10 ms, mirroring _tryInitCandidate) and logs
/// the first wake result per address; the 6 rounds x 200 ms cadence
/// also covers the official 800 ms second-chance wait.
fn ioe_probe(i2c: &mut I2cDriver) -> Option<u8> {
    const ROUNDS: u32 = 6;
    const ROUND_DELAY: Duration = Duration::from_millis(200);
    let mut acked = [false; 4];
    let mut woke = [false; 4];
    for round in 0..ROUNDS {
        for (i, addr) in IOE_ADDRS.iter().enumerate() {
            let addr = *addr;
            // Zero-byte write: the same ACK test the bus scan uses.
            if i2c.write(addr, &[], 100).is_err() {
                continue;
            }
            if !acked[i] {
                acked[i] = true;
                log::info!(
                    "M5IOE1 probe: 0x{addr:02x} ACKs its address -- running identification reads"
                );
            }
            // Official begin() wakes the chip before identifying it
            // (sendWakeSignal + 10 ms; see ioe_wake). Log the first
            // wake result per address distinctly; later rounds just
            // re-send it.
            let wake_result = ioe_wake(i2c, addr);
            if !woke[i] {
                woke[i] = true;
                log::info!(
                    "M5IOE1 probe: 0x{addr:02x} wake signal sent (official SEND_WAKE: write_read reg 0x00, result ignored by design): {wake_result:?}"
                );
            }
            std::thread::sleep(Duration::from_millis(10));
            // Style 1: combined write_read (repeated start).
            let mut uid = [0u8; 2];
            match ioe_read(i2c, addr, REG_UID_L, &mut uid) {
                Ok(()) => {
                    let mut rev = [0u8; 1];
                    let rev_str = match ioe_read(i2c, addr, REG_REV, &mut rev) {
                        Ok(()) => format!("0x{:02x}", rev[0]),
                        Err(e) => format!("<read failed: {e:?} code=0x{:x}>", e.code()),
                    };
                    log::info!(
                        "M5IOE1 found at 0x{addr:02x} (round {round}, write_read): uid raw bytes = [{:02x} {:02x}] (uid=0x{:02x}{:02x}), rev raw = {rev_str}",
                        uid[0], uid[1], uid[1], uid[0]
                    );
                    return Some(addr);
                }
                Err(e) => log::warn!(
                    "M5IOE1 probe: 0x{addr:02x} round {round}: UID write_read failed: {e:?} (esp_err code=0x{:x}) -- trying stop-separated read",
                    e.code()
                ),
            }
            // Style 2: STOP-separated write + read.
            let mut uid2 = [0u8; 2];
            match ioe_read_split(i2c, addr, REG_UID_L, &mut uid2) {
                Ok(()) => {
                    let mut rev = [0u8; 1];
                    let rev_str = match ioe_read_split(i2c, addr, REG_REV, &mut rev) {
                        Ok(()) => format!("0x{:02x}", rev[0]),
                        Err(e) => format!("<read failed: {e:?} code=0x{:x}>", e.code()),
                    };
                    log::info!(
                        "M5IOE1 found at 0x{addr:02x} (round {round}, stop-separated): uid raw bytes = [{:02x} {:02x}] (uid=0x{:02x}{:02x}), rev raw = {rev_str}",
                        uid2[0], uid2[1], uid2[1], uid2[0]
                    );
                    return Some(addr);
                }
                Err(e) => log::warn!(
                    "M5IOE1 probe: 0x{addr:02x} round {round}: UID stop-separated read failed: {e:?} (esp_err code=0x{:x})",
                    e.code()
                ),
            }
        }
        if round + 1 < ROUNDS {
            std::thread::sleep(ROUND_DELAY);
        }
    }
    for (i, addr) in IOE_ADDRS.iter().enumerate() {
        if !acked[i] {
            log::warn!("M5IOE1 probe: 0x{addr:02x}: no address ACK in any round");
        } else {
            log::warn!(
                "M5IOE1 probe: 0x{addr:02x}: ACKs but identification reads never succeeded (see per-attempt errors above)"
            );
        }
    }
    None
}

/// Power/reset sequence for the Stamp LoRa-1262, taken register-for-
/// register (and delay-for-delay) from the official Module13.2 Arduino
/// tutorial's initModuleControl().
fn init_module_control(i2c: &mut I2cDriver, addr: u8) -> Result<(), EspError> {
    ioe_set_output(i2c, addr, IOE_LORA_RST, false)?; // hold reset
    ioe_set_output(i2c, addr, IOE_BYPASS, true)?; // bypass control = HIGH
    ioe_set_output(i2c, addr, IOE_PWR_EN, false)?; // module power off
    std::thread::sleep(Duration::from_millis(25));
    ioe_set_output(i2c, addr, IOE_PWR_EN, true)?; // module power on
    std::thread::sleep(Duration::from_millis(120));
    ioe_set_output(i2c, addr, IOE_LORA_RST, true)?; // release reset
    std::thread::sleep(Duration::from_millis(120));
    Ok(())
}

// ---- AXP192 (Core2 PMIC: gates the M-Bus 5 V rail) ----
//
// The M149 module is powered from the M-Bus BUS_5V rail, which the
// Core2's AXP192 (I2C 0x34 on the internal bus) only drives after an
// explicit mode selection. The register sequence below is copied from
// the M5Stack M5Core2 Arduino library, src/AXP192.cpp,
// AXP192::SetBusPowerMode(kMBusModeOutput) with kMBusModeOutput = 0
// (src/AXP.h). M5Core2::begin() calls it only when USB VBUS is absent;
// with VBUS present it selects kMBusModeInput instead, which leaves a
// stacked module unpowered -- exactly the failure this fixes -- so
// this firmware forces OUTPUT mode unconditionally:
//   reg 0x91 <- (old & 0x0F) | 0xF0   GPIO0 voltage = 3.3 V (LDO mode)
//   reg 0x90 <- (old & 0xF8) | 0x02   GPIO0 function = LDO output
//                                     (pulls N_VBUSEN high, disabling
//                                     VBUS supply *from* BUS_5V)
//   reg 0x10 <- old | 0x04            EXTEN on = 5 V boost enable,
//                                     BUS_5V is now driven by the Core2

const AXP192_ADDR: u8 = 0x34;
const AXP_REG_STATUS: u8 = 0x00; // bit 0x08 = VBUS present
const AXP_REG_EXTEN: u8 = 0x10;
const AXP_REG_GPIO0_FUNC: u8 = 0x90;
const AXP_REG_GPIO0_VOLT: u8 = 0x91;

/// One AXP192 read-modify-write: new = (old & keep_mask) | set_bits.
fn axp_write_masked(
    i2c: &mut I2cDriver,
    reg: u8,
    keep_mask: u8,
    set_bits: u8,
    what: &str,
) -> Result<(), EspError> {
    let mut cur = [0u8; 1];
    ioe_read(i2c, AXP192_ADDR, reg, &mut cur)?;
    let next = (cur[0] & keep_mask) | set_bits;
    i2c.write(AXP192_ADDR, &[reg, next], I2C_TIMEOUT_TICKS)?;
    log::info!("AXP192 reg 0x{reg:02x}: 0x{:02x} -> 0x{next:02x} ({what})", cur[0]);
    Ok(())
}

/// The Core2's PMIC at 0x34: AXP192 on the original board, AXP2101 on
/// Core2 v1.1. Identified by reg 0x03 (0x03 / 0x4A), as M5Unified's
/// Power_Class does; the register maps differ, so every PMIC write
/// below is per variant (zin3, 2026-12-11: support both).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Pmic {
    Axp192,
    Axp2101,
}

fn pmic_identify(i2c: &mut I2cDriver) -> Result<Pmic, EspError> {
    let mut id = [0u8; 1];
    ioe_read(i2c, AXP192_ADDR, 0x03, &mut id)?;
    match id[0] {
        0x03 => Ok(Pmic::Axp192),
        0x4A => Ok(Pmic::Axp2101),
        other => {
            log::error!("PMIC id reg 0x03 = 0x{other:02x}: neither AXP192 nor AXP2101");
            Err(EspError::from_infallible::<{ esp_idf_svc::sys::ESP_ERR_NOT_SUPPORTED }>())
        }
    }
}

/// Drive the M-Bus 5 V rail (the LoRa module sits behind it). Logs the
/// status register and every register's old -> new value.
/// AXP192: GPIO0 LDO 3.3 V + EXTEN (M5Core2 AXP192.cpp / M5Unified).
/// AXP2101: BLDO2 at 3.3 V, which enables the 5 V boost on Core2 v1.1
/// (M5Unified Power_Class::setExtOutput -> Axp2101.setBLDO2(3300):
/// reg 0x97 = (3300 - 500) / 100, reg 0x90 bit 5).
fn pmic_enable_bus_output(i2c: &mut I2cDriver, pmic: Pmic) -> Result<u8, EspError> {
    let mut status = [0u8; 1];
    ioe_read(i2c, AXP192_ADDR, AXP_REG_STATUS, &mut status)?;
    log::info!("{pmic:?} status reg 0x00 = 0x{:02x}", status[0]);
    match pmic {
        Pmic::Axp192 => {
            // reg 0x91: (old & 0x0F) | 0xF0
            axp_write_masked(i2c, AXP_REG_GPIO0_VOLT, 0x0F, 0xF0, "GPIO0 voltage 3.3V")?;
            // reg 0x90: (old & 0xF8) | 0x02
            axp_write_masked(i2c, AXP_REG_GPIO0_FUNC, 0xF8, 0x02, "GPIO0 = LDO output")?;
            // reg 0x10: old | 0x04 (EXTEN on)
            axp_write_masked(i2c, AXP_REG_EXTEN, 0xFF, 0x04, "EXTEN on (5V boost)")?;
        }
        Pmic::Axp2101 => {
            // Before switching the 5 V bus: a DCDC dip during the switch
            // would otherwise power the AXP2101 off (M5Unified begin()).
            axp_write_masked(i2c, 0x23, 0xE0, 0x00, "DCDC UV power-off disable")?;
            axp_write_masked(i2c, 0x97, 0xE0, 28, "BLDO2 3.3V")?;
            axp_write_masked(i2c, 0x90, 0xFF, 0x20, "BLDO2 on (M-Bus 5V boost)")?;
        }
    }
    log::info!("{pmic:?}: M-Bus 5V OUTPUT mode enabled (BUS_5V driven by Core2)");
    Ok(status[0])
}

/// Turn on the LCD-logic + TF rail and read it back; Ok(true) only when
/// it reads back as written. It also feeds the SPI MISO (G38) side:
/// with it off, SX1262 reads were corrupt at both 8 MHz and 1 MHz; clean
/// reads also need the 1 MHz clock set where the SPI device is created.
/// TX is refused unless this returned Ok(true).
/// AXP192: LDO2 at 3.3 V (M5Core2 AXP192::begin: SetLDOVoltage(2, 3300)
/// + SetLDOEnable(2, true)).
/// AXP2101: M5GFX pmic_ops power2101 (reg 0x23 &= ~0x1F, ALDO4 on
/// reg 0x90 bit 3, reg 0x80 |= 0x05, reg 0x82 = 0x12, reg 0x84 = 0x6A);
/// ALDO4 is its "LCD power" bit (core_pmic_variants).
fn pmic_enable_lcd_logic(i2c: &mut I2cDriver, pmic: Pmic) -> Result<bool, EspError> {
    match pmic {
        Pmic::Axp192 => {
            axp_write_masked(i2c, 0x28, 0x0F, 0xF0, "LDO2 voltage 3.3V")?;
            axp_write_masked(i2c, 0x12, 0xFF, 0x04, "LDO2 on (LCD logic + TF)")?;
            let (mut volt, mut en) = ([0u8; 1], [0u8; 1]);
            ioe_read(i2c, AXP192_ADDR, 0x28, &mut volt)?;
            ioe_read(i2c, AXP192_ADDR, 0x12, &mut en)?;
            Ok(volt[0] >> 4 == 0x0F && en[0] & 0x04 != 0)
        }
        Pmic::Axp2101 => {
            axp_write_masked(i2c, 0x90, 0xFF, 0x08, "ALDO4 on (LCD logic + TF)")?;
            axp_write_masked(i2c, 0x80, 0xFF, 0x05, "DCDC1/DCDC3 on")?;
            axp_write_masked(i2c, 0x82, 0x00, 0x12, "DCDC1 voltage")?;
            axp_write_masked(i2c, 0x84, 0x00, 0x6A, "DCDC3 voltage")?;
            let mut en = [0u8; 1];
            ioe_read(i2c, AXP192_ADDR, 0x90, &mut en)?;
            Ok(en[0] & 0x08 != 0)
        }
    }
}

/// LCD backlight + panel (and touch) reset, for the on-screen log.
/// Display only: a failure is logged and the radio carries on.
/// AXP192 (M5Core2 AXP192.cpp begin(), M5GFX power192/reset192):
/// DCDC3 2.8 V on, GPIO4 output, GPIO1 output; reset = reg 0x96 bit 1
/// (LCD) and reg 0x94 bit 1 (touch) low, then high.
/// AXP2101 (M5GFX Light_M5StackCore2_AXP2101, reset2101/release2101):
/// BLDO1 3.3 V on (reg 0x96 voltage, reg 0x90 bit 4); reset = ALDO2
/// (reg 0x90 bit 1) off, then on.
fn pmic_lcd_power_and_reset(i2c: &mut I2cDriver, pmic: Pmic) -> Result<(), EspError> {
    match pmic {
        Pmic::Axp192 => {
            // DCDC3 voltage: (2800 - 700) / 25 = 84 in bits 6..0 of 0x27.
            axp_write_masked(i2c, 0x27, 0x80, 84, "DCDC3 2.8V (LCD backlight)")?;
            axp_write_masked(i2c, 0x12, 0xFF, 0x02, "DCDC3 on")?;
            // GPIO4 output: (0x95 & 0x72) | 0x84, as AXP192.cpp writes it.
            axp_write_masked(i2c, 0x95, 0x72, 0x84, "GPIO4 output (LCD reset)")?;
            axp_write_masked(i2c, 0x92, 0xF8, 0x00, "GPIO1 output (touch reset)")?;
            axp_write_masked(i2c, 0x96, 0xFD, 0x00, "LCD reset low")?;
            axp_write_masked(i2c, 0x94, 0xFD, 0x00, "touch reset low")?;
            std::thread::sleep(Duration::from_millis(100));
            axp_write_masked(i2c, 0x96, 0xFF, 0x02, "LCD reset high")?;
            axp_write_masked(i2c, 0x94, 0xFF, 0x02, "touch reset high")?;
        }
        Pmic::Axp2101 => {
            axp_write_masked(i2c, 0x96, 0x00, 28, "BLDO1 3.3V (LCD backlight)")?;
            axp_write_masked(i2c, 0x90, 0xFF, 0x10, "BLDO1 on")?;
            axp_write_masked(i2c, 0x90, 0xFD, 0x00, "LCD reset (ALDO2 off)")?;
            std::thread::sleep(Duration::from_millis(100));
            axp_write_masked(i2c, 0x90, 0xFF, 0x02, "LCD reset release (ALDO2 on)")?;
        }
    }
    // ILI9342 needs up to 120 ms after reset before commands.
    std::thread::sleep(Duration::from_millis(120));
    Ok(())
}

/// Diagnostic: probe every 7-bit address on the internal bus and log
/// what ACKs. Distinguishes a dead internal bus (nothing at all, not
/// even the AXP192 at 0x34 / touch at 0x38) from a live bus with an
/// unpowered/absent module (0x34 + 0x38 only, no 0x71-0x74).
fn i2c_scan(i2c: &mut I2cDriver) -> Vec<u8> {
    log::info!("I2C scan of internal bus (0x08-0x77)...");
    let mut found: Vec<u8> = Vec::new();
    for addr in 0x08u8..=0x77 {
        if i2c.write(addr, &[], 100).is_ok() {
            found.push(addr);
        }
    }
    if found.is_empty() {
        log::error!("I2C scan: NO device ACKed -- internal bus itself looks broken");
        return found;
    }
    for addr in &found {
        let note = match *addr {
            0x34 => "AXP192 PMIC",
            0x38 => "FT6336 touch",
            0x68 => "MPU6886 IMU (bottom board)",
            0x71..=0x74 => "M5IOE1 on the module",
            _ => "unknown",
        };
        log::info!("I2C scan: 0x{addr:02x} ACK ({note})");
    }
    log::info!(
        "I2C scan done: {} device(s). Expected on a healthy Core2: 0x34 AXP192, \
         0x38 touch, 0x71-0x74 M5IOE1 if the module is alive \
         (0x68 IMU only with the bottom board attached)",
        found.len()
    );
    found
}

// ---- Shared SPI device ----
//
// lora-phy owns the SX1262's SPI device, but the LBT measurement needs
// raw SX1262 commands (SetRx / GetStatus / GetRssiInst) that lora-phy
// 3.0.1 does not expose. The device is therefore shared behind a mutex: lora-phy gets
// a cloneable handle, and the LBT path uses a second handle between
// lora-phy operations (the executor is single-threaded, so the lock
// is never actually contended).

struct SharedSpi<'d> {
    inner: Arc<Mutex<SpiDeviceDriver<'d, &'d SpiDriver<'d>>>>,
}

impl<'d> Clone for SharedSpi<'d> {
    fn clone(&self) -> Self {
        Self {
            inner: self.inner.clone(),
        }
    }
}

// NOTE: build a64017f (round 3) moved the raw SX1262 reads to a
// blocking single-transfer path (BlockingSpiDevice::transaction with
// one TransferInPlace operation). On zin3's hardware that path
// returned 0x00 even for GetRssiInst, which the async path below had
// been reading correctly -- the LBT regressed to "all samples
// invalid". Round 4 removed the blocking path again: all raw reads
// use the async multi-operation framing of sx1262_read_command, the
// only form empirically proven to return real data on this board.
// Do not reintroduce the blocking read path without new hardware
// evidence.

impl<'d> SpiErrorType for SharedSpi<'d> {
    type Error = SpiError;
}

impl<'d> AsyncSpiDevice<u8> for SharedSpi<'d> {
    async fn transaction(
        &mut self,
        operations: &mut [Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        let mut dev = self.inner.lock().unwrap();
        AsyncSpiDevice::transaction(&mut *dev, operations).await
    }
}

fn sx1262_busy() -> bool {
    (unsafe { esp_idf_svc::sys::gpio_get_level(BUSY_GPIO_NUM) }) != 0
}

/// Why a raw SX1262 helper did not complete (round 7). The raw
/// helpers used to return the bare SPI error while `wait_busy_low`
/// failed silently; a BUSY timeout is now a distinct, propagated
/// outcome (PR #3 review): the SX1262 ignores commands issued while
/// BUSY is high, so proceeding after a timed-out wait made command
/// failures invisible.
#[derive(Debug)]
#[allow(dead_code)] // the Spi payload is carried for the call sites' {:?} logs
enum RawError {
    Spi(SpiError),
    /// BUSY did not fall within [`BUSY_WAIT_MAX`]; the command was
    /// NOT issued.
    BusyTimeout,
}

impl From<SpiError> for RawError {
    fn from(e: SpiError) -> Self {
        RawError::Spi(e)
    }
}

/// Bound for the pre/post-command BUSY waits (200 x 100 us). The TX
/// completion wait has its own, longer BUSY phase -- see
/// TX_BUSY_WAIT_CAP.
const BUSY_WAIT_MAX: Duration = Duration::from_millis(20);

/// Wait until the SX1262 BUSY line goes low (bounded by
/// BUSY_WAIT_MAX). Returns true if BUSY fell in time, false if it is
/// still high -- the caller must then NOT issue its command.
async fn wait_busy_low() -> bool {
    for _ in 0..200 {
        if !sx1262_busy() {
            return true;
        }
        std::thread::sleep(Duration::from_micros(100));
    }
    !sx1262_busy()
}

/// Pre-command BUSY gate shared by every raw helper: Ok(()) means
/// BUSY is low and the command may be issued; on timeout the failure
/// is logged and Err(RawError::BusyTimeout) returned, and the caller
/// aborts without touching the SPI bus.
async fn require_busy_low(what: &str) -> Result<(), RawError> {
    if wait_busy_low().await {
        Ok(())
    } else {
        log::error!(
            "{what}: BUSY still high after {} ms; command aborted (not issued)",
            BUSY_WAIT_MAX.as_millis()
        );
        Err(RawError::BusyTimeout)
    }
}

/// Post-command BUSY wait: the command has already been accepted by
/// the chip, so a timeout here is logged but is NOT an error -- the
/// next operation's pre-command gate checks BUSY again before
/// anything else is issued.
async fn wait_busy_low_trailing(what: &str) {
    if !wait_busy_low().await {
        log::warn!(
            "{what}: BUSY still high {} ms after the command (command was accepted; the next operation re-checks BUSY)",
            BUSY_WAIT_MAX.as_millis()
        );
    }
}

/// One framed SX1262 read-command transaction, mirroring lora-phy's
/// `SpiInterface::read_with_status` and Semtech's reference driver:
/// clock out the opcode, then one status byte, then the data bytes.
/// The framing matters: for GetRssiInst the RSSI value is the THIRD
/// byte on the wire -- the second byte is the chip status. (An
/// earlier version of this code clocked only two bytes and read the
/// status slot as if it were the RSSI; on zin3's hardware that slot
/// came back 0x00, which the gate then reported as a busy channel at
/// 0 dBm.) Returns the status byte.
///
/// This multi-operation ASYNC form is, empirically, the only raw
/// read framing that returns real data on zin3's Core2 + M149
/// (2026-12-09): GetRssiInst read a stable raw 0xc0 (-96 dBm)
/// through it in builds b451043 and 0c841a5, the gate passed, and a
/// frame was transmitted and received by the ADV. Build a64017f
/// replaced it with a blocking single-transfer form and even
/// GetRssiInst regressed to 0x00 in every sample, so round 4
/// restored this form for ALL raw reads (GetRssiInst, GetIrqStatus,
/// GetStatus). Two caveats from the 0c841a5 run, both still open:
/// GetStatus returned 0x00 through the async path too (it is kept
/// as a diagnostic-only field; see sx1262_get_status), and the
/// GetIrqStatus polls read 0x0000 while DIO1 was physically high --
/// but those polls raced BUSY, which the round-3+ TX wait no longer
/// does. The boot-time self-test (radio_read_self_test) and the TX
/// poll byte logs establish what each read returns now.
async fn sx1262_read_command(
    spi: &mut SharedSpi<'_>,
    opcode: u8,
    data: &mut [u8],
) -> Result<u8, RawError> {
    require_busy_low("sx1262_read_command").await?;
    let mut status = [0u8; 1];
    let write = [opcode];
    let mut ops = [
        Operation::Write(&write),
        Operation::Read(&mut status),
        Operation::Read(data),
    ];
    spi.transaction(&mut ops).await?;
    Ok(status[0])
}

/// SX1262 GetStatus (opcode 0xC0): the raw status byte. For this
/// command the status itself is the payload (Semtech's driver sends
/// the lone opcode and reads one byte = the second wire byte).
/// Chip mode is bits 6:4 (2 = STDBY_RC, 3 = STDBY_XOSC, 4 = FS,
/// 5 = RX, 6 = TX, 7 = SLEEP).
///
/// DIAGNOSTIC ONLY. Every form tried so far returned 0x00 on
/// zin3's hardware while the chip was in RX (mode bits should read
/// 0x5x): this b451043 form (a lone TransferInPlace through the
/// async driver), the Write+Read form of 0c841a5, and the blocking
/// single-transfer form of a64017f. Round 4 restores the b451043
/// form to keep exactly one read path in the firmware, and the
/// boot-time self-test logs what it returns next to the RSSI reads
/// in the same session -- but nothing in the gate or the TX wait
/// depends on this value, and the read path must not be changed
/// again for its sake.
#[cfg(feature = "tx-enabled")]
async fn sx1262_get_status(spi: &mut SharedSpi<'_>) -> Result<u8, RawError> {
    require_busy_low("sx1262_get_status").await?;
    let mut buf = [0xC0u8, 0x00];
    let mut ops = [Operation::TransferInPlace(&mut buf)];
    spi.transaction(&mut ops).await?;
    Ok(buf[1])
}

/// DIAGNOSTIC ONLY: GetStatus (opcode 0xC0) in the multi-operation
/// framing, [Write(opcode), Read(1)]: the byte read back is wire
/// byte 1, the status byte. Exists so the boot self-test can compare
/// framings in the same session; nothing depends on it.
async fn sx1262_get_status_multi_op(spi: &mut SharedSpi<'_>) -> Result<u8, RawError> {
    require_busy_low("sx1262_get_status_multi_op").await?;
    let write = [0xC0u8];
    let mut status = [0u8; 1];
    let mut ops = [Operation::Write(&write), Operation::Read(&mut status)];
    spi.transaction(&mut ops).await?;
    Ok(status[0])
}

/// DIAGNOSTIC ONLY: GetStatus as ONE async full-frame
/// TransferInPlace over the buffer [0xC0, 0x00], returning the
/// whole raw buffer (buf[0] = the RFU byte clocked out during the
/// opcode, buf[1] = the status byte). This is the same wire shape
/// sx1262_get_status already uses; the self-test logs the full
/// buffer so the RFU slot is visible too.
async fn sx1262_get_status_single_transfer(
    spi: &mut SharedSpi<'_>,
) -> Result<[u8; 2], RawError> {
    require_busy_low("sx1262_get_status_single_transfer").await?;
    let mut buf = [0xC0u8, 0x00];
    let mut ops = [Operation::TransferInPlace(&mut buf)];
    spi.transaction(&mut ops).await?;
    Ok(buf)
}

fn sx1262_mode_name(status: u8) -> &'static str {
    match (status >> 4) & 0x07 {
        2 => "STDBY_RC",
        3 => "STDBY_XOSC",
        4 => "FS",
        5 => "RX",
        6 => "TX",
        7 => "SLEEP",
        _ => "?",
    }
}

/// SX1262 SetRx (opcode 0x82) with timeout 0xFFFFFF = continuous RX.
/// Issued raw because reception is driven by the DIO1 GPIO level plus
/// raw buffer reads (see sx1262_read_rx_packet), not by lora-phy's
/// rx(): lora-phy 3.0.1 has no API that enters RX without then
/// blocking on a packet through GetIrqStatus, whose data bytes read
/// as zero on this board. This stays consistent with lora-phy's
/// state tracking: prepare_for_rx has already set its tracked mode to
/// Receive(Continuous), and prepare_for_tx() forces standby by
/// itself before a transmission.
async fn sx1262_set_rx_continuous(spi: &mut SharedSpi<'_>) -> Result<(), RawError> {
    require_busy_low("sx1262_set_rx_continuous").await?;
    let cmd = [0x82u8, 0xFF, 0xFF, 0xFF];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_set_rx_continuous").await;
    Ok(())
}

// ---- Raw TX start + completion wait ----
//
// TX completion is NOT awaited through lora-phy's `LoRa::tx()`.
// That future loops `wait_for_irq()` -> `process_irq_event()` until
// the IRQ status shows TxDone, with no yield point in the loop, and
// esp-idf-hal's `wait_for_high` is level-triggered: it returns Ok
// immediately whenever the DIO1 pin reads high. On zin3's hardware
// (2026-12-09) that loop spun at 100% CPU inside the SPI read path
// (addr2line on the watchdog backtraces: SpiDeviceDriver::run_async
// under lora_phy's read_with_status, i.e. the GetIrqStatus read),
// starving IDLE0 and tripping the task watchdog forever -- after
// the frame itself had been transmitted successfully.
//
// Round 2 (build 0c841a5) replaced that wait with our own
// GetIrqStatus polling (10 ms sleeps, 2 s bound) and produced the
// decisive evidence:
//   * DIO1 (G35) physically rose 0 -> 1 after SetTx: the derived
//     SW3-1 routing is real, and a TxDone-class event occurred.
//   * Yet every GetIrqStatus poll read 0x0000, and GetStatus read
//     0x00 while the chip was in RX. Both reads used the
//     multi-operation async transaction (separate ESP-IDF
//     transactions stitched by SPI_TRANS_CS_KEEP_ACTIVE), the same
//     framing lora-phy uses successfully on the ADV (ESP32-S3) --
//     and lora-phy's own process_irq_event never observed flags on
//     this board either.
//   * The polls also ran SPI transactions while BUSY was still
//     high: the busy-wait helper caps at 20 ms, the transmission
//     takes ~61 ms, and the SX1262 ignores commands sent while
//     BUSY is high.
//   * Because the timeout path never cleared the IRQ flags, DIO1
//     stayed high when control returned to the main loop, and
//     lora-phy's rx() then spun exactly like tx() had (addr2line:
//     main -> select -> LoRa::rx -> read_with_status ->
//     SpiDeviceDriver::run_async).
//
// So the wait below is disciplined on all three points:
//   * prepare_for_tx (lora-phy) loads everything (modulation,
//     packet params, channel, payload, TX power, IRQ params); the
//     SetTx command is then issued raw over the shared SPI device.
//   * The wait issues NO SPI transaction while BUSY is high: it
//     waits for BUSY to drop first, then (rounds 2-4) polled
//     GetIrqStatus with a sleep between polls inside a hard 2 s
//     bound. Round 5 replaces that poll with DIO1 GPIO level
//     polling -- see the round-5 note at the end of this comment.
//   * On EVERY exit (done, radio timeout, deadline, SPI error) all
//     IRQ flags are cleared with ClrIrqStatus(0xFFFF) before
//     returning, so DIO1 is de-asserted before lora-phy gets the
//     radio back and its level-triggered wait can park instead of
//     spinning.
//   * All raw reads go through sx1262_read_command (see its
//     comment for the per-build empirical record).
//
// Round 3 (build a64017f) additionally moved the raw reads to a
// blocking single-transfer framing, on the theory that the async
// multi-operation stitching was what zeroed GetStatus /
// GetIrqStatus. On hardware that REGRESSED the one read that had
// always worked: GetRssiInst returned 0x00 in all 5 LBT samples,
// so 'T' failed at the gate with "LBT sample invalid". Round 4
// therefore reverted every raw read to the b451043 async framing
// (the blocking path is abandoned, not debugged further) and kept
// the round-3 wait discipline above. To pin down what each read
// returns in a known state, the boot sequence now runs
// radio_read_self_test (GetStatus / GetIrqStatus / GetRssiInst x3,
// all raw bytes logged) right after continuous RX starts, and the
// TX wait logs the raw bytes of every poll during the first
// 200 ms.
//
// Round 5 (this build) stops depending on the IRQ data read
// entirely. The e50b7c4 run was decisive: with BUSY discipline in
// place, the GetIrqStatus polls returned a state-consistent
// status byte (0xe0, chip mode TX, while transmitting; flipping
// to 0x80 at 68 ms, exactly when DIO1 rose; ToA ~61 ms) and
// ClrIrqStatus(0xFFFF) then dropped DIO1 back to 0 -- so the chip
// sets, holds and clears the flags correctly, and only the read's
// DATA bytes came back [0x00 0x00], in every poll and in every
// framing tried (multi-op async, blocking single transfer).
// TX completion is therefore detected on the DIO1 GPIO level
// (tx_wait_poll phase 2), with one single-transfer GetIrqStatus
// kept as a labelled diagnostic after DIO1 rises.
//
// A byte-for-byte documentation check (2026-12-09) backs the
// conclusion that the radio protocol is NOT the problem:
//   * Semtech datasheet DS.SX1261-2 (Rev 2.2, Dec 2024; Rev 1.2,
//     Jun 2019, section 13.3.3, Table 13-30): GetIrqStatus is a
//     4-byte wire transaction -- MOSI [0x12, NOP, NOP, NOP],
//     MISO [RFU, Status, IrqStatus(15:8), IrqStatus(7:0)]. The
//     generic frame rule (datasheet SPI section) puts RFU, NOT
//     the status, on MISO during byte 0; the status byte appears
//     from byte 1. NSS must stay low for the whole transaction,
//     BUSY must be low before any command, and read commands are
//     handled directly (BUSY stays low after them). The
//     workaround chapter (ch. 15: BW500 modulation quality,
//     inverted-IQ optimisation, implicit-header RX timeout)
//     contains NO erratum concerning IRQ status reads.
//   * Semtech's official driver (Lora-net/sx126x_driver,
//     src/sx126x.c): sx126x_get_irq_status issues
//     sx126x_hal_read with the 2-byte command [0x12, NOP]
//     (SX126X_SIZE_GET_IRQ_STATUS = 2) plus 2 data bytes -- the
//     same 4 wire bytes -- and assembles (data[0] << 8) |
//     data[1], exactly like sx1262_get_irq_status here.
//   * Both framings tried on this board match that documented
//     layout byte for byte; neither violates a documented
//     requirement (byte order, RFU/status positions, MSB-first
//     IRQ, BUSY-low precondition, NSS framing, SPI mode 0). The
//     remaining suspect for the zeroed data bytes is therefore
//     the ESP-IDF async SPI layer on this ESP32 (esp-idf-hal
//     0.46's per-operation transaction splitting with
//     SPI_TRANS_CS_KEEP_ACTIVE, and its async TransferInPlace
//     handling) -- below the protocol layer, not in it. See the
//     README design notes for the full comparison table.

/// Bounded wait for TX completion (the test frame's ToA is ~61 ms).
#[cfg(feature = "tx-enabled")]
const TX_WAIT_TIMEOUT: Duration = Duration::from_millis(2000);
/// Cap for the no-SPI BUSY-drop phase of the TX wait. Per the
/// datasheet, BUSY in TX drops once the PA has ramped up and the
/// preamble starts -- it does NOT stay high for the whole frame --
/// so this phase is normally a few ms at most; 500 ms is generous.
#[cfg(feature = "tx-enabled")]
const TX_BUSY_WAIT_CAP: Duration = Duration::from_millis(500);
/// DIO1 GPIO polling interval during the TX completion wait.
/// 10 ms is exactly one FreeRTOS tick at CONFIG_FREERTOS_HZ=100:
/// anything shorter makes ESP-IDF's usleep() busy-wait instead of
/// blocking (see RX_DIO1_POLL_INTERVAL), so the original 2 ms
/// interval spun the main task for the whole wait. At 10 ms the
/// sleep takes the vTaskDelay(1) path and IDLE runs between
/// polls; DIO1 is latched, so TX completion is still detected,
/// at most one tick late.
#[cfg(feature = "tx-enabled")]
const TX_DIO1_POLL_INTERVAL: Duration = Duration::from_millis(10);

fn sx1262_dio1_level() -> i32 {
    unsafe { esp_idf_svc::sys::gpio_get_level(DIO1_GPIO_NUM) }
}

/// SX1262 GetIrqStatus (opcode 0x12): the 16-bit IRQ flag register
/// (data byte 0 = high byte, data byte 1 = low byte; TxDone is
/// 0x0001, i.e. bit 0 of the SECOND data byte). Returns
/// (flags, status_byte, raw_data_bytes) so the TX wait can log
/// exactly what came back on the wire.
async fn sx1262_get_irq_status(
    spi: &mut SharedSpi<'_>,
) -> Result<(u16, u8, [u8; 2]), RawError> {
    let mut data = [0u8; 2];
    let status = sx1262_read_command(spi, 0x12, &mut data).await?;
    Ok(((u16::from(data[0]) << 8) | u16::from(data[1]), status, data))
}

/// DIAGNOSTIC ONLY: GetIrqStatus (opcode 0x12) as ONE async
/// full-frame TransferInPlace over the buffer [0x12, 0x00, 0x00,
/// 0x00] -- the single-transfer shape of Semtech's reference driver
/// (sx126x_get_irq_status: sx126x_hal_read with the 2-byte command
/// [opcode, NOP] plus 2 data bytes) and of datasheet Table 13-30:
/// buf[0] = RFU (clocked out during the opcode), buf[1] = status,
/// buf[2..3] = IrqStatus(15:0), MSB first. Returns the whole raw
/// buffer. NOTHING gates on this read: on this board the IRQ data
/// bytes have come back zeroed through every ESP-IDF async framing
/// tried (see the round-5 design note), so TX completion is
/// detected on the DIO1 GPIO level instead; this read keeps the
/// byte stream observable in case that picture ever changes.
async fn sx1262_get_irq_status_single_transfer(
    spi: &mut SharedSpi<'_>,
) -> Result<[u8; 4], RawError> {
    require_busy_low("sx1262_get_irq_status_single_transfer").await?;
    let mut buf = [0x12u8, 0x00, 0x00, 0x00];
    let mut ops = [Operation::TransferInPlace(&mut buf)];
    spi.transaction(&mut ops).await?;
    Ok(buf)
}

/// SX1262 ClrIrqStatus (opcode 0x02): clear the given IRQ flags.
async fn sx1262_clear_irq_status(spi: &mut SharedSpi<'_>, flags: u16) -> Result<(), RawError> {
    require_busy_low("sx1262_clear_irq_status").await?;
    let cmd = [0x02u8, (flags >> 8) as u8, flags as u8];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_clear_irq_status").await;
    Ok(())
}

// ---- Raw RX packet read (DIO1-driven) ----
//
// Reception mirrors the TX completion workaround: DIO1 (G35) is the
// event signal, and the packet is fetched with raw SX1262 commands
// in the async multi-operation framing proven to return real data on
// this board (sx1262_read_command). lora-phy's rx() is NOT used: it
// waits on GetIrqStatus flags that read as zero here, so it never
// saw RxDone -- hardware acceptance on 2026-12-11 proved the result:
// the ADV chat app sent 4 gated frames over the conducted link and
// Core2 logged RX ok=0 with repeated radio RX error (Irq) +
// recovery, each recovery clearing the latched IRQ and dropping the
// packet unread. (Core2 -> ADV reception worked all along; this
// direction had simply never been verified.)
//
// DIO1 routing matters: lora-phy's prepare_for_rx routes ALL IRQ
// flags to DIO1, including PreambleDetected / HeaderValid, which
// assert at the START of a packet -- reading the buffer then would
// fetch a half-received frame. arm_continuous_rx therefore narrows
// the DIO1 mask to the end-of-packet events (RxDone, CRCError,
// RxTxTimeout) after every prepare_for_rx. HeaderError is
// deliberately not routed: it carries no payload, and in continuous
// RX the chip keeps searching after it, so waking for it would only
// add noise handling. The IRQ mask itself stays 0xFFFF so flags
// latch exactly as before; they are cleared wholesale before each
// packet read (and on recovery) because they cannot be read on
// this board anyway.
//
// CRC-error frames: RxDone (and CRCError) assert with the payload in
// the buffer. Without readable flags the two cannot be told apart
// here, so the payload goes through the same JCP decode as any
// other frame -- a bit-flipped frame fails decode and is counted
// (decode_fail), the same observable behaviour lora-phy's rx() had
// (it debug-logged CRCError but still returned the payload on
// RxDone).

/// DIO1 mask for reception: RxDone (0x0002) | CRCError (0x0040) |
/// RxTxTimeout (0x0200). See the section comment above.
const RX_DIO1_IRQ_MASK: u16 = 0x0242;

/// SX1262 SetDioIrqParams (opcode 0x08): IRQ mask + DIO1/2/3 masks.
/// DIO2/DIO3 are left unrouted (0), matching lora-phy's own setup.
async fn sx1262_set_dio_irq_params(
    spi: &mut SharedSpi<'_>,
    irq_mask: u16,
    dio1_mask: u16,
) -> Result<(), RawError> {
    require_busy_low("sx1262_set_dio_irq_params").await?;
    let cmd = [
        0x08u8,
        (irq_mask >> 8) as u8,
        irq_mask as u8,
        (dio1_mask >> 8) as u8,
        dio1_mask as u8,
        0x00,
        0x00,
        0x00,
        0x00,
    ];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_set_dio_irq_params").await;
    Ok(())
}

/// Exact copy of the last packet read from the RX buffer, used to
/// tell a spurious DIO1 assertion apart from a real packet: the
/// buffer-status registers keep the previous packet's length/offset
/// until the next packet lands, so a DIO1 event with no new packet
/// (e.g. a lone CRCError/timeout latch) would otherwise re-read and
/// re-log the previous frame. The comparison is over the full
/// payload bytes plus length and offset -- no checksum, so no
/// collision can discard a different valid frame. A genuinely
/// repeated frame lands at a different buffer offset (the start
/// pointer advances by the previous length, and lengths here are
/// 1..=128, never a full 256-byte wrap), so (len, offset, bytes)
/// repeating exactly against the immediately previous packet means
/// "no new packet".
#[derive(Clone, Copy)]
struct RxFingerprint {
    len: u8,
    offset: u8,
    data: [u8; MAX_FRAME_LEN],
}

impl RxFingerprint {
    fn matches(&self, len: u8, offset: u8, data: &[u8]) -> bool {
        self.len == len && self.offset == offset && self.data[..usize::from(len)] == *data
    }
}

fn rx_fingerprint(len: u8, offset: u8, data: &[u8]) -> RxFingerprint {
    let mut stored = [0u8; MAX_FRAME_LEN];
    stored[..data.len()].copy_from_slice(data);
    RxFingerprint {
        len,
        offset,
        data: stored,
    }
}

/// Outcome of one DIO1-driven packet read attempt.
enum RxReadOutcome {
    /// A packet was read into the caller's buffer:
    /// (length, RSSI dBm, SNR dB).
    Packet(u8, i16, i16),
    /// DIO1 asserted but no new valid packet is in the buffer
    /// (length outside 1..=MAX_FRAME_LEN, or the buffer still holds
    /// the previously read packet). Carries a short reason for the
    /// log. The caller clears the IRQ flags and re-arms.
    Spurious(&'static str),
}

/// Read one received packet with raw SX1262 commands after DIO1
/// asserted: GetRxBufferStatus (0x13) for length + start offset,
/// GetPacketStatus (0x14) for RSSI/SNR, ReadBuffer (0x1E) for the
/// payload. All reads use the async multi-operation framing of
/// sx1262_read_command (opcode, status byte, data...); ReadBuffer
/// adds its offset parameter before the status slot, mirroring
/// lora-phy's own get_rx_payload wire shape. RSSI/SNR conversion
/// also mirrors lora-phy so the log values are comparable with the
/// ADV monitor's.
///
/// Does NOT clear the IRQ flags: the caller clears them BEFORE
/// calling this (see the main loop), so a packet that completes
/// during the read latches a fresh RxDone and DIO1 re-asserts for
/// the next poll instead of being erased by a wholesale clear
/// after the read. On a real packet, `last` is updated to this
/// packet's fingerprint; on Spurious it is left unchanged.
async fn sx1262_read_rx_packet(
    spi: &mut SharedSpi<'_>,
    buffer: &mut [u8; MAX_FRAME_LEN],
    last: &mut Option<RxFingerprint>,
) -> Result<RxReadOutcome, RawError> {
    let mut buf_status = [0u8; 2];
    sx1262_read_command(spi, 0x13, &mut buf_status).await?;
    let (len, offset) = (buf_status[0], buf_status[1]);
    if len == 0 || usize::from(len) > MAX_FRAME_LEN {
        return Ok(RxReadOutcome::Spurious("invalid buffer length"));
    }
    let mut pkt_status = [0u8; 3];
    sx1262_read_command(spi, 0x14, &mut pkt_status).await?;
    // Same conversion as lora-phy get_rx_packet_status.
    let rssi = ((-(i32::from(pkt_status[0]))) >> 1) as i16;
    let snr = (((pkt_status[1] as i8) + 2) >> 2) as i16;
    require_busy_low("sx1262_read_rx_packet").await?;
    // ReadBuffer wire shape copied byte-for-byte from lora-phy's
    // get_rx_payload (proven on the ADV): write [opcode, offset,
    // 0x00] -- the third byte is the NOP slot during which the chip
    // returns its status -- then read the payload directly. There
    // is no additional status byte to consume after that.
    let cmd = [0x1Eu8, offset, 0x00];
    let mut ops = [
        Operation::Write(&cmd),
        Operation::Read(&mut buffer[..usize::from(len)]),
    ];
    spi.transaction(&mut ops).await?;
    if last.is_some_and(|f| f.matches(len, offset, &buffer[..usize::from(len)])) {
        return Ok(RxReadOutcome::Spurious(
            "buffer unchanged since last packet",
        ));
    }
    *last = Some(rx_fingerprint(len, offset, &buffer[..usize::from(len)]));
    Ok(RxReadOutcome::Packet(len, rssi, snr))
}

/// Raw equivalent of the RX-entry steps lora-phy's do_rx performs
/// before SetRx (the ADV receiver, which receives through lora-phy,
/// gets all of these on every poll): SetStopRxTimerOnPreamble(1),
/// SetLoRaSymbTimeout(0), and the RxGain register (0x08AC) set to
/// the power-saving value 0x94 (rx_boost is false in this
/// firmware's radio config). arm_continuous_rx originally issued
/// only the raw SetRx after prepare_for_rx, skipping these; each
/// is individually close to a reset default, but reception on this
/// board has never been observed working, so the arm path now
/// replicates the proven ADV sequence byte-for-byte instead of
/// assuming the defaults are equivalent.
async fn sx1262_rx_entry_params(spi: &mut SharedSpi<'_>) -> Result<(), RawError> {
    for cmd in [
        [0x9Fu8, 0x01, 0x00, 0x00], // SetStopRxTimerOnPreamble(true)
        [0xA0u8, 0x00, 0x00, 0x00], // SetLoRaSymbTimeout(0)
        [0x0Du8, 0x08, 0xAC, 0x94], // WriteRegister RxGain = 0x94
    ] {
        // The first two commands are 2 bytes on the wire; the
        // register write is 4. Slice to the real length so no
        // padding byte is clocked into the chip.
        let len = if cmd[0] == 0x0D { 4 } else { 2 };
        require_busy_low("sx1262_rx_entry_params").await?;
        let mut ops = [Operation::Write(&cmd[..len])];
        spi.transaction(&mut ops).await?;
        wait_busy_low_trailing("sx1262_rx_entry_params").await;
    }
    Ok(())
}

/// Arm continuous reception the DIO1-driven way: lora-phy
/// prepare_for_rx (modem/packet/channel parameters and its tracked
/// mode), then narrow the DIO1 mask to end-of-packet events (see
/// RX_DIO1_IRQ_MASK), clear latched flags, and issue the raw SetRx
/// continuous that prepare_for_rx itself does not send.
///
/// Needed at boot, after every transmission attempt (gated_tx ends
/// in prepare_for_rx, which restores the all-flags DIO1 mask and
/// does not issue SetRx; a gate-skipped attempt leaves the radio in
/// the LBT step's continuous RX), and after a radio error. NOT
/// needed after a successfully read packet: continuous RX keeps
/// running and only the IRQ flags need clearing.
///
/// With `force_clear` false (boot / post-TX arm), flags are cleared
/// only if DIO1 is low once the narrowed mask is in place: DIO1
/// still high then means an end-of-packet event is already latched
/// (e.g. a frame that completed during the LBT sampling window),
/// and clearing would drop that packet unread -- leaving the flags
/// lets the main loop's DIO1 poll pick it up immediately. The
/// recovery path passes `force_clear` true: it runs precisely
/// because DIO1 asserted without a readable new packet, and not
/// clearing would loop on the same stale event forever.
async fn arm_continuous_rx<RK>(
    lora: &mut LoRa<RK, StdDelay>,
    mdltn_params: &ModulationParams,
    rx_pkt_params: &PacketParams,
    raw_spi: &mut SharedSpi<'_>,
    force_clear: bool,
) -> Result<(), String>
where
    RK: RadioKind,
{
    lora.prepare_for_rx(RxMode::Continuous, mdltn_params, rx_pkt_params)
        .await
        .map_err(|e| format!("prepare_for_rx failed: {e:?}"))?;
    sx1262_set_dio_irq_params(raw_spi, 0xFFFF, RX_DIO1_IRQ_MASK)
        .await
        .map_err(|e| format!("SetDioIrqParams failed: {e:?}"))?;
    if force_clear || sx1262_dio1_level() == 0 {
        sx1262_clear_irq_status(raw_spi, 0xFFFF)
            .await
            .map_err(|e| format!("ClrIrqStatus failed: {e:?}"))?;
    }
    sx1262_rx_entry_params(raw_spi)
        .await
        .map_err(|e| format!("RX entry params failed: {e:?}"))?;
    sx1262_set_rx_continuous(raw_spi)
        .await
        .map_err(|e| format!("SetRx continuous failed: {e:?}"))?;
    // Arm confirmation for hardware acceptance: DIO1 level plus an
    // instantaneous RSSI sample taken in the armed state. A quiet
    // conducted link reads about -96 dBm here; the boot self-test
    // (standby) reads raw 0x80 / -64 dBm on this board, so the pair
    // distinguishes "in RX" from "still in standby" in the log.
    std::thread::sleep(Duration::from_millis(10));
    match get_rssi_inst(raw_spi).await {
        Ok((status, dbm, raw)) => log::info!(
            "RX armed: dio1={} rssi_inst={dbm} dBm (raw 0x{raw:02x}, status 0x{status:02x})",
            sx1262_dio1_level()
        ),
        Err(e) => log::warn!("RX armed: dio1={} rssi_inst read failed: {e:?}", sx1262_dio1_level()),
    }
    Ok(())
}

/// SX1262 SetStandby (opcode 0x80) with STDBY_RC: abort whatever
/// the radio is doing and park it in standby. Used to recover from
/// a TX wait timeout before prepare_for_rx takes over again.
#[cfg(feature = "tx-enabled")]
async fn sx1262_set_standby_rc(spi: &mut SharedSpi<'_>) -> Result<(), RawError> {
    require_busy_low("sx1262_set_standby_rc").await?;
    let cmd = [0x80u8, 0x00];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    wait_busy_low_trailing("sx1262_set_standby_rc").await;
    Ok(())
}

/// Outcome of one raw transmission + completion wait.
#[cfg(feature = "tx-enabled")]
enum TxWaitOutcome {
    /// DIO1 rose: the TX event completed. Carries the time from
    /// SetTx to the DIO1 rise, in milliseconds. (While the chip
    /// transmits it is not receiving, and the SetTx timeout is
    /// disabled, so the only DIO1 source in this window is TxDone.)
    Done { elapsed_ms: u128 },
    /// DIO1 never rose within TX_WAIT_TIMEOUT.
    Timeout,
}

/// Issue SetTx (opcode 0x83, timeout disabled -- the same command
/// lora-phy's do_tx sends after prepare_for_tx) and wait for
/// completion via tx_wait_poll (DIO1 GPIO level; round 5). Whatever
/// the wait produces -- including an SPI error -- all IRQ flags are
/// cleared with ClrIrqStatus(0xFFFF) before returning, so DIO1 is
/// de-asserted before the radio is handed back to lora-phy (the
/// 0c841a5 timeout path skipped the clear because its polls read
/// 0x0000, left DIO1 high, and lora-phy's rx() spun on the
/// level-triggered wait).
#[cfg(feature = "tx-enabled")]
async fn sx1262_transmit_and_wait(spi: &mut SharedSpi<'_>) -> Result<TxWaitOutcome, RawError> {
    require_busy_low("sx1262_transmit_and_wait (SetTx)").await?;
    let tx_start = Instant::now();
    let cmd = [0x83u8, 0x00, 0x00, 0x00];
    let mut ops = [Operation::Write(&cmd)];
    spi.transaction(&mut ops).await?;
    log::info!(
        "TX started (SetTx issued); waiting for BUSY to drop, then polling DIO1 (G35) for TX completion (dio1 level = {})",
        sx1262_dio1_level()
    );
    let deadline = tx_start + TX_WAIT_TIMEOUT;
    let result = tx_wait_poll(spi, tx_start, deadline).await;
    match sx1262_clear_irq_status(spi, 0xFFFF).await {
        Ok(()) => log::info!(
            "TX wait cleanup: ClrIrqStatus(0xFFFF) done, dio1 level = {}",
            sx1262_dio1_level()
        ),
        Err(e) => log::error!("TX wait cleanup: ClrIrqStatus(0xFFFF) failed: {e:?}"),
    }
    result
}

/// The waiting half of the TX completion wait, split out so the
/// caller can run the unconditional IRQ clear on every path.
///
/// Round 5: completion is detected on the DIO1 GPIO level, not on
/// the GetIrqStatus data bytes. The e50b7c4 hardware run settled
/// the question: the polls' status byte tracked the chip state
/// (0xe0 = TX while transmitting, flipping to 0x80 at 68 ms --
/// exactly when DIO1 rose, ToA ~61 ms), and ClrIrqStatus(0xFFFF)
/// dropped DIO1 back to 0, proving the IRQ flag register really
/// held the TxDone bit and the write path works; only the data
/// bytes of the read itself came back [0x00 0x00] in every poll
/// and every framing. DIO1 needs no SPI at all, and during TX it
/// has exactly one possible source (TxDone; the SetTx timeout is
/// disabled and the chip is not receiving), so the pin level IS
/// the completion signal.
///
/// Phase 1 keeps the BUSY discipline: no SPI transaction while
/// BUSY is high (cap TX_BUSY_WAIT_CAP). BUSY only covers the
/// mode-entry window (per the datasheet it drops once the PA has
/// ramped up and the preamble starts), so this phase is short.
/// Phase 2 polls the DIO1 GPIO every TX_DIO1_POLL_INTERVAL,
/// sleeping between polls, until the deadline. When DIO1 rises,
/// ONE single-transfer GetIrqStatus is issued as a labelled
/// diagnostic (its raw buffer is logged; nothing gates on it),
/// and the outcome is Done with the elapsed time since SetTx.
#[cfg(feature = "tx-enabled")]
async fn tx_wait_poll(
    spi: &mut SharedSpi<'_>,
    tx_start: Instant,
    deadline: Instant,
) -> Result<TxWaitOutcome, RawError> {
    // Give the chip a moment to actually enter TX (BUSY rises a
    // little after the SetTx command lands), then wait for BUSY to
    // drop without issuing any SPI transaction.
    std::thread::sleep(TX_DIO1_POLL_INTERVAL);
    let busy_deadline = Instant::now() + TX_BUSY_WAIT_CAP;
    while sx1262_busy() {
        if Instant::now() >= busy_deadline {
            log::error!(
                "TX wait: BUSY still high {} ms after SetTx; giving up",
                TX_BUSY_WAIT_CAP.as_millis()
            );
            return Ok(TxWaitOutcome::Timeout);
        }
        std::thread::sleep(TX_DIO1_POLL_INTERVAL);
    }
    loop {
        if sx1262_dio1_level() != 0 {
            let elapsed_ms = tx_start.elapsed().as_millis();
            // Diagnostic only -- NOT the completion criterion (the
            // DIO1 rise above is). One single-transfer GetIrqStatus
            // while the flags are still set, logged raw.
            match sx1262_get_irq_status_single_transfer(spi).await {
                Ok(raw) => {
                    let flags = (u16::from(raw[2]) << 8) | u16::from(raw[3]);
                    log::info!(
                        "TX wait: DIO1 rose {elapsed_ms} ms after SetTx; diagnostic single-transfer GetIrqStatus raw=[0x{:02x} 0x{:02x} 0x{:02x} 0x{:02x}] (status=0x{:02x}, flags=0x{flags:04x}) -- diagnostic only",
                        raw[0], raw[1], raw[2], raw[3], raw[1]
                    );
                }
                Err(e) => log::error!(
                    "TX wait: DIO1 rose {elapsed_ms} ms after SetTx; diagnostic single-transfer GetIrqStatus failed: {e:?}"
                ),
            }
            return Ok(TxWaitOutcome::Done { elapsed_ms });
        }
        if Instant::now() >= deadline {
            log::error!(
                "TX wait: DIO1 still low at the {} ms deadline (dio1 level = {})",
                TX_WAIT_TIMEOUT.as_millis(),
                sx1262_dio1_level()
            );
            return Ok(TxWaitOutcome::Timeout);
        }
        // Block (not busy-poll): the executor thread sleeps, the
        // IDLE task runs, and the task watchdog stays silent.
        std::thread::sleep(TX_DIO1_POLL_INTERVAL);
    }
}

/// SX1262 GetRssiInst (opcode 0x15): instantaneous RSSI, meaningful
/// only while the chip is in RX. Returns (status_byte, rssi_dbm,
/// raw_byte); RSSI = -raw/2 per the datasheet. A raw byte of 0x00 is
/// NOT a 0 dBm measurement: it is what the chip returns when it is not
/// actually receiving, and callers must treat it as invalid.
async fn get_rssi_inst(spi: &mut SharedSpi<'_>) -> Result<(u8, i16, u8), RawError> {
    let mut data = [0u8; 1];
    let status = sx1262_read_command(spi, 0x15, &mut data).await?;
    let raw = data[0];
    Ok((status, -(raw as i16) / 2, raw))
}

/// Outcome of an LBT measurement.
#[cfg(feature = "tx-enabled")]
enum LbtOutcome {
    /// At least one valid sample; carries the conservative (max)
    /// aggregate across the valid samples.
    Measured {
        rssi_dbm: i16,
        raw: u8,
        valid_samples: usize,
        chip_status: u8,
    },
    /// Every sample came back with raw 0x00: the radio produced no
    /// RSSI data at all. A measurement failure -- NOT a busy channel
    /// and NOT a clear one.
    Invalid { chip_status: u8 },
    /// The chip status (before or during sampling) did not decode as
    /// RX mode: the RSSI is not a channel measurement. Fail closed.
    NotRx { chip_status: u8 },
}

/// LBT measurement: explicitly (re)enter continuous RX, let the
/// receiver settle, capture the chip status, then take 5
/// instantaneous-RSSI samples 5 ms apart and keep the maximum of the
/// valid ones (raw 0x00 samples are invalid and are discarded).
#[cfg(feature = "tx-enabled")]
async fn measure_lbt_rssi(spi: &mut SharedSpi<'_>) -> Result<LbtOutcome, RawError> {
    sx1262_set_rx_continuous(spi).await?;
    std::thread::sleep(Duration::from_millis(10));
    let chip_status = sx1262_get_status(spi).await?;
    if (chip_status >> 4) & 0x07 != 5 {
        return Ok(LbtOutcome::NotRx { chip_status });
    }
    let mut best: Option<(i16, u8)> = None;
    let mut valid_samples = 0usize;
    for i in 0..5 {
        if i > 0 {
            std::thread::sleep(Duration::from_millis(5));
        }
        let (sample_status, dbm, raw) = get_rssi_inst(spi).await?;
        // Every sample must come from RX mode, not just the pre-check.
        if (sample_status >> 4) & 0x07 != 5 {
            return Ok(LbtOutcome::NotRx { chip_status: sample_status });
        }
        if raw == 0x00 {
            continue;
        }
        valid_samples += 1;
        if best.map_or(true, |(b, _)| dbm > b) {
            best = Some((dbm, raw));
        }
    }
    Ok(match best {
        Some((rssi_dbm, raw)) => LbtOutcome::Measured {
            rssi_dbm,
            raw,
            valid_samples,
            chip_status,
        },
        None => LbtOutcome::Invalid { chip_status },
    })
}

// ---- Boot-time radio read self-test ----
//
// Runs once at boot, right after continuous RX starts, in a known
// radio state and before any TX: reads GetStatus, GetIrqStatus and
// GetRssiInst 3 times each through the async raw-read path and logs
// ALL raw bytes (status byte + data bytes) of every read. The point
// is an empirical baseline for this board: across builds the raw
// reads behaved inconsistently (GetRssiInst returned real data via
// the async framing but 0x00 via the blocking one; GetStatus
// returned 0x00 via every framing so far; GetIrqStatus returned
// 0x0000 in polls that raced BUSY). Whatever this prints next to
// the RSSI reads in the same session is the ground truth the TX
// wait is then judged against.

async fn radio_read_self_test(spi: &mut SharedSpi<'_>) {
    log::info!(
        "radio read self-test: GetStatus / GetIrqStatus / GetRssiInst x3, multi-op and single-transfer framings side by side (radio in continuous RX)"
    );
    for round in 1..=3 {
        match sx1262_get_status_multi_op(spi).await {
            Ok(status) => log::info!(
                "self-test #{round} GetStatus (multi-op): status=0x{status:02x} mode={}",
                sx1262_mode_name(status)
            ),
            Err(e) => log::error!("self-test #{round} GetStatus (multi-op): failed: {e:?}"),
        }
        std::thread::sleep(Duration::from_millis(3));
        match sx1262_get_status_single_transfer(spi).await {
            Ok(raw) => log::info!(
                "self-test #{round} GetStatus (single-transfer): raw=[0x{:02x} 0x{:02x}] status=0x{:02x} mode={}",
                raw[0],
                raw[1],
                raw[1],
                sx1262_mode_name(raw[1])
            ),
            Err(e) => log::error!(
                "self-test #{round} GetStatus (single-transfer): failed: {e:?}"
            ),
        }
        std::thread::sleep(Duration::from_millis(3));
        match sx1262_get_irq_status(spi).await {
            Ok((flags, status, raw)) => log::info!(
                "self-test #{round} GetIrqStatus (multi-op): status=0x{status:02x} raw=[0x{:02x} 0x{:02x}] flags=0x{flags:04x} dio1={}",
                raw[0],
                raw[1],
                sx1262_dio1_level()
            ),
            Err(e) => log::error!("self-test #{round} GetIrqStatus (multi-op): failed: {e:?}"),
        }
        std::thread::sleep(Duration::from_millis(3));
        match sx1262_get_irq_status_single_transfer(spi).await {
            Ok(raw) => {
                let flags = (u16::from(raw[2]) << 8) | u16::from(raw[3]);
                log::info!(
                    "self-test #{round} GetIrqStatus (single-transfer): raw=[0x{:02x} 0x{:02x} 0x{:02x} 0x{:02x}] status=0x{:02x} flags=0x{flags:04x} dio1={}",
                    raw[0],
                    raw[1],
                    raw[2],
                    raw[3],
                    raw[1],
                    sx1262_dio1_level()
                );
            }
            Err(e) => log::error!(
                "self-test #{round} GetIrqStatus (single-transfer): failed: {e:?}"
            ),
        }
        std::thread::sleep(Duration::from_millis(3));
        match get_rssi_inst(spi).await {
            Ok((status, dbm, raw)) => log::info!(
                "self-test #{round} GetRssiInst (multi-op): status=0x{status:02x} raw=0x{raw:02x} rssi={dbm} dBm"
            ),
            Err(e) => log::error!("self-test #{round} GetRssiInst (multi-op): failed: {e:?}"),
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    log::info!("radio read self-test done");
}

// ---- Serial command input ----
//
// Commands arrive on the USB-UART console (UART0). A dedicated thread
// reads raw bytes with the ESP-IDF UART driver (installed here if the
// VFS has not already done so) and forwards them to the main loop
// through a channel; the main loop polls the channel between bounded
// RX waits, so command latency stays under one RX_POLL_SLICE.

fn spawn_stdin_thread() -> Receiver<u8> {
    let (tx, rx) = std::sync::mpsc::channel::<u8>();
    std::thread::Builder::new()
        .name("stdin".to_string())
        .stack_size(4096)
        .spawn(move || unsafe {
            let rc = esp_idf_svc::sys::uart_driver_install(
                0,
                512,
                0,
                0,
                std::ptr::null_mut(),
                0,
            );
            if rc != esp_idf_svc::sys::ESP_OK && rc != esp_idf_svc::sys::ESP_ERR_INVALID_STATE {
                log::warn!(
                    "uart_driver_install(0) failed: 0x{rc:x}; serial commands may not work"
                );
            }
            let mut byte = [0u8; 1];
            loop {
                let n = esp_idf_svc::sys::uart_read_bytes(
                    0,
                    byte.as_mut_ptr() as *mut core::ffi::c_void,
                    1,
                    u32::MAX,
                );
                if n == 1 {
                    if tx.send(byte[0]).is_err() {
                        return;
                    }
                } else {
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        })
        .expect("stdin thread spawn failed");
    rx
}

// ---- Misc helpers (shared with the M1 firmware) ----

/// Async delay backed by std::thread::sleep (the whole radio future
/// runs on one FreeRTOS task under block_on, so blocking briefly is
/// fine).
struct StdDelay;

impl embedded_hal_async::delay::DelayNs for StdDelay {
    async fn delay_ns(&mut self, ns: u32) {
        std::thread::sleep(Duration::from_nanos(u64::from(ns)));
    }
    async fn delay_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(u64::from(ms)));
    }
}

/// Short frame-type label for the on-screen log.
fn type_label(t: FrameType) -> &'static str {
    match t {
        FrameType::Chat => "chat",
        FrameType::Dm => "dm",
        FrameType::Ack => "ack",
        FrameType::Ping => "ping",
        FrameType::Pong => "pong",
        FrameType::Hello => "HELLO",
    }
}

/// Destination suffix for the on-screen log: nothing for broadcast,
/// ">me" for this node, ">#n" otherwise.
fn dst_label(dst: u8) -> String {
    match dst {
        0xFF => String::new(),
        NODE_ID => ">me".to_string(),
        d => format!(">#{d}"),
    }
}

fn hex_dump(data: &[u8]) -> String {
    let mut s = String::with_capacity(data.len() * 3);
    for (i, b) in data.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{b:02x}"));
    }
    s
}

fn ascii_dump(data: &[u8]) -> String {
    data.iter()
        .map(|&b| {
            if (0x20..=0x7e).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

// ---- Diagnostics status (for the 'S' command and the wait states) ----

/// Snapshot of the boot/init diagnostics, shown by the 'S' command.
#[derive(Clone, Default)]
struct DiagStatus {
    axp_attempted: bool,
    axp_ok: bool,
    axp_status_reg: Option<u8>,
    /// LDO2 confirmed on by read-back (required for clean SPI reads,
    /// hence for a trustworthy LBT; TX is refused without it).
    ldo2_ok: bool,
    last_scan: Option<Vec<u8>>,
    ioe_addr: Option<u8>,
    module_control_ok: bool,
    sx1262: &'static str,
}

/// Counters from the running radio loop, shown by 'S' when running.
struct RunStats {
    seq_next: u32,
    tx_sent: u32,
    tx_airtime_ms: u64,
    rx_ok: u32,
    rx_decode_fail: u32,
    rx_radio_err: u32,
    rx_recoveries: u32,
    /// Airtime-budget provenance at boot (round 7) and the usage
    /// currently counted in the rolling-hour window.
    budget_origin: &'static str,
    budget_used_ms: u32,
}

/// 'S' command: clear the terminal (ANSI) and print a status summary.
fn print_status(st: &DiagStatus, run: Option<&RunStats>) {
    log::info!("\u{1b}[2J\u{1b}[H===== jcp1-core2 status =====");
    if !st.axp_attempted {
        log::info!("AXP192 (M-Bus 5V): not attempted yet");
    } else if st.axp_ok {
        log::info!(
            "AXP192 (M-Bus 5V): init OK, OUTPUT mode (status reg 0x00 = 0x{:02x})",
            st.axp_status_reg.unwrap_or(0)
        );
    } else {
        log::info!("AXP192 (M-Bus 5V): init FAILED (no answer at 0x34)");
    }
    if st.axp_attempted {
        log::info!(
            "AXP192 LDO2 (LCD/TF, needed for SPI reads): {}",
            if st.ldo2_ok { "on, read-back OK" } else { "NOT confirmed -- TX refused" }
        );
    }
    match &st.last_scan {
        Some(list) => {
            let addrs: Vec<String> = list.iter().map(|a| format!("0x{a:02x}")).collect();
            log::info!(
                "last I2C scan: {} device(s) ACKed: {}",
                list.len(),
                addrs.join(" ")
            );
        }
        None => log::info!("last I2C scan: none recorded"),
    }
    match st.ioe_addr {
        Some(a) => log::info!(
            "M5IOE1: found at 0x{a:02x}, module control {}",
            if st.module_control_ok { "OK" } else { "not completed" }
        ),
        None => log::info!("M5IOE1: not found"),
    }
    log::info!("SX1262: {}", st.sx1262);
    log::info!(
        "TX build state: {}",
        if TX_ENABLED {
            "ENABLED (tx-enabled feature)"
        } else {
            "DISABLED (default build)"
        }
    );
    match run {
        Some(r) => {
            log::info!(
                "TX: {} frame(s) sent, next seq={}, airtime this boot={} ms              (rolling-hour budget enforced by jcp1-core);              RX ok={} decode_fail={} radio_err={} recoveries={}",
                r.tx_sent,
                r.seq_next,
                r.tx_airtime_ms,
                r.rx_ok,
                r.rx_decode_fail,
                r.rx_radio_err,
                r.rx_recoveries
            );
            log::info!(
                "airtime budget: {} -- {} ms used in the current rolling-hour window",
                r.budget_origin, r.budget_used_ms
            );
        }
        None => log::info!("TX/RX: radio not running yet"),
    }
    log::info!("commands: 'T' one TX, 'C' burst x10, 'S' status, 'R' retry init (in wait states)");
}

/// Wait state after a failed module init (before the radio exists):
/// 'R' returns so the caller retries the whole init sequence, 'S'
/// prints the status. Never halts.
fn wait_for_retry(cmd_rx: &Receiver<u8>, status: &DiagStatus) {
    log::error!(
        "module init FAILED -- waiting for commands instead of halting:          'R' = re-seat the module then retry init, 'S' = status"
    );
    loop {
        match cmd_rx.recv_timeout(Duration::from_millis(200)) {
            Ok(b'R') | Ok(b'r') => {
                log::info!("cmd 'R': retrying the whole module init sequence");
                return;
            }
            Ok(b'S') | Ok(b's') => print_status(status, None),
            _ => {}
        }
    }
}

/// Wait state after a radio-stage failure (SX1262 init / first RX
/// arm): the radio objects are consumed by then, so 'R' reboots the
/// chip and re-runs the full init from the top (still no reflash or
/// power-cycle). 'S' prints the status. Never returns.
fn wait_for_restart(cmd_rx: &Receiver<u8>, status: &DiagStatus) -> ! {
    log::error!(
        "radio init FAILED -- waiting for commands instead of halting:          'R' = restart and retry the full init, 'S' = status"
    );
    loop {
        if let Ok(b) = cmd_rx.try_recv() {
            match b {
                b'R' | b'r' => {
                    log::info!("cmd 'R': restarting to retry the full init sequence");
                    unsafe { esp_idf_svc::sys::esp_restart() };
                }
                b'S' | b's' => print_status(status, None),
                _ => {}
            }
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// NVS namespace / key for the persisted airtime budget (round 7).
#[cfg(feature = "tx-enabled")]
const BUDGET_NVS_NAMESPACE: &str = "jcp1";
#[cfg(feature = "tx-enabled")]
const BUDGET_NVS_KEY: &str = "budget";

/// Where the running budget came from at boot; shown by 'S'.
#[cfg(feature = "tx-enabled")]
#[derive(Clone, Copy)]
enum BudgetOrigin {
    /// A saved ledger was restored from NVS (re-anchored at boot).
    Restored,
    /// No saved ledger existed (genuine first boot).
    Fresh,
    /// A saved ledger existed but could not be read or parsed; the
    /// full allowance is treated as consumed for one hour.
    CorruptFallback,
    /// NVS itself was unavailable; the budget is in-RAM only and
    /// does not persist across reboots this boot.
    NvsUnavailable,
}

#[cfg(feature = "tx-enabled")]
impl BudgetOrigin {
    fn describe(self) -> &'static str {
        match self {
            BudgetOrigin::Restored => "restored from NVS (re-anchored at boot)",
            BudgetOrigin::Fresh => "fresh (no saved state)",
            BudgetOrigin::CorruptFallback => {
                "saved state unreadable -- full allowance treated as consumed for 1 h (fail-safe)"
            }
            BudgetOrigin::NvsUnavailable => {
                "NVS unavailable -- in-RAM only, not persisted this boot"
            }
        }
    }
}

/// Open the default NVS partition for the airtime-budget ledger.
/// Returns None (with the failure logged) if NVS is unavailable;
/// the caller then runs with an in-RAM budget only.
#[cfg(feature = "tx-enabled")]
fn open_budget_nvs() -> Option<EspNvs<NvsDefault>> {
    let partition = match EspNvsPartition::<NvsDefault>::take() {
        Ok(p) => p,
        Err(e) => {
            log::error!(
                "airtime budget: NVS partition unavailable ({e:?}); the budget will NOT persist across reboots this boot"
            );
            return None;
        }
    };
    match EspNvs::new(partition, BUDGET_NVS_NAMESPACE, true) {
        Ok(nvs) => Some(nvs),
        Err(e) => {
            log::error!(
                "airtime budget: NVS open failed ({e:?}); the budget will NOT persist across reboots this boot"
            );
            None
        }
    }
}

/// Restore the airtime budget from NVS at boot, before any
/// transmission is possible (round 7). Fail-safe rules: no saved
/// blob = fresh budget (genuine first boot); a blob that cannot be
/// read or parsed = [`Budget::exhausted`] -- the full allowance
/// counts as consumed for one hour, because saved usage that cannot
/// be recovered must never be assumed to be zero.
#[cfg(feature = "tx-enabled")]
fn restore_budget(nvs: Option<&EspNvs<NvsDefault>>, now_ms: u64) -> (Budget, BudgetOrigin) {
    let Some(nvs) = nvs else {
        return (Budget::new(), BudgetOrigin::NvsUnavailable);
    };
    let mut buf = [0u8; gate::BUDGET_SNAPSHOT_LEN];
    match nvs.get_blob(BUDGET_NVS_KEY, &mut buf) {
        Ok(Some(bytes)) => match Budget::restore(bytes, now_ms) {
            Ok(b) => {
                log::info!(
                    "airtime budget: restored from NVS ({} ms used in the current window, re-anchored at boot)",
                    b.used_total_ms(now_ms)
                );
                (b, BudgetOrigin::Restored)
            }
            Err(e) => {
                log::error!(
                    "airtime budget: saved state unreadable ({e:?}); fail-safe: treating the full allowance as consumed for one hour"
                );
                (Budget::exhausted(now_ms), BudgetOrigin::CorruptFallback)
            }
        },
        Ok(None) => {
            log::info!("airtime budget: no saved state (fresh budget)");
            (Budget::new(), BudgetOrigin::Fresh)
        }
        Err(e) => {
            log::error!(
                "airtime budget: NVS read failed ({e:?}); fail-safe: treating the full allowance as consumed for one hour"
            );
            (Budget::exhausted(now_ms), BudgetOrigin::CorruptFallback)
        }
    }
}

/// One gated transmission attempt. The LBT step explicitly (re)enters
/// continuous RX before sampling, and the radio is returned to
/// continuous RX on every exit path. `seq` is incremented only after
/// a successful transmission.
///
/// The whole TX path exists only in `tx-enabled` builds (repository
/// rule 5 in AGENTS.md); default builds are receive-only.
#[cfg(feature = "tx-enabled")]
#[allow(clippy::too_many_arguments)]
async fn gated_tx<RK>(
    lora: &mut LoRa<RK, StdDelay>,
    mdltn_params: &ModulationParams,
    tx_pkt_params: &mut PacketParams,
    rx_pkt_params: &PacketParams,
    raw_spi: &mut SharedSpi<'_>,
    budget: &mut Budget,
    budget_nvs: Option<&EspNvs<NvsDefault>>,
    boot: Instant,
    seq: &mut u32,
    tx_sent: &mut u32,
    tx_airtime_ms: &mut u64,
    frame_type: FrameType,
    payload: &[u8],
) where
    RK: RadioKind,
{
    let frame = Frame {
        frame_type,
        flags: 0,
        src: NODE_ID,
        dst: BROADCAST,
        seq: *seq,
        payload,
    };
    let mut buf = [0u8; MAX_FRAME_LEN];
    let len = match frame.encode(&mut buf) {
        Ok(n) => n,
        Err(e) => {
            log::error!("TX seq={seq}: frame encode failed: {e:?}");
            return;
        }
    };

    // Gate step 1: time-on-air (jcp1-core owns the limit).
    let toa_ms = match gate::check_toa(len) {
        Ok(t) => t,
        Err(e) => {
            log::warn!("TX GATE REJECT seq={seq}: {e:?} (frame len {len})");
            return;
        }
    };

    // Gate step 2: LBT. Busy channel = skip this frame, never force.
    // An all-invalid sample set is a measurement failure, not a busy
    // channel: skip as well, but log it distinctly and never report it
    // as a 0 dBm busy reading.
    let (rssi_dbm, rssi_raw, valid_samples, chip_status) = match measure_lbt_rssi(raw_spi).await {
        Ok(LbtOutcome::Measured {
            rssi_dbm,
            raw,
            valid_samples,
            chip_status,
        }) => (rssi_dbm, raw, valid_samples, chip_status),
        Ok(LbtOutcome::Invalid { chip_status }) => {
            log::warn!(
                "TX GATE SKIP seq={seq}: LBT sample invalid (rssi raw 0x00 in all 5 samples; sx_status=0x{chip_status:02x} mode={}) - not a busy channel, not transmitting",
                sx1262_mode_name(chip_status)
            );
            return;
        }
        // RSSI is only meaningful in RX. A non-RX status means the chip
        // is elsewhere or the read is corrupt (0xC0 decoded as FS before
        // the 2026-12-11 SPI fix): fail closed.
        Ok(LbtOutcome::NotRx { chip_status }) => {
            log::warn!(
                "TX GATE SKIP seq={seq}: LBT chip status 0x{chip_status:02x} mode={} is not RX - measurement not trusted, not transmitting",
                sx1262_mode_name(chip_status)
            );
            return;
        }
        Err(e) => {
            log::error!("TX seq={seq}: LBT RSSI read failed: {e:?}; skipping");
            return;
        }
    };
    if rssi_dbm >= gate::LBT_THRESHOLD_DBM {
        log::warn!(
            "TX GATE SKIP seq={seq}: channel busy, lbt_rssi={rssi_dbm} dBm (raw 0x{rssi_raw:02x}) >= {} dBm (sx_status=0x{chip_status:02x} mode={})",
            gate::LBT_THRESHOLD_DBM,
            sx1262_mode_name(chip_status)
        );
        return;
    }

    // Gate step 3: rolling-hour airtime budget, recorded immediately
    // before the transmission as gate.rs prescribes.
    let now_ms = boot.elapsed().as_millis() as u64;
    if let Err(e) = budget.check_and_record(now_ms, jcp_phy::DEFAULT_CHANNEL, toa_ms) {
        log::warn!("TX GATE REJECT seq={seq}: {e:?}");
        return;
    }

    // Persist the ledger immediately (round 7): the record above is
    // already committed in RAM, and the NVS copy must exist before
    // the frame goes out -- if the chip reboots mid-TX, or the 'R'
    // recovery path restarts it later, the restored budget still
    // counts this frame. A failed save loses only persistence, never
    // the in-RAM enforcement, so it is logged, not fatal. (One NVS
    // write per recorded TX; transmissions are manual and rare.)
    if let Some(nvs) = budget_nvs {
        let mut snap = [0u8; gate::BUDGET_SNAPSHOT_LEN];
        match budget.snapshot(now_ms, &mut snap) {
            Some(n) => {
                if let Err(e) = nvs.set_blob(BUDGET_NVS_KEY, &snap[..n]) {
                    log::error!("TX seq={seq}: airtime budget NVS save failed: {e:?}");
                }
            }
            None => log::error!("TX seq={seq}: airtime budget snapshot failed (buffer size)"),
        }
    }

    log::info!(
        "TX seq={seq} len={len} toa={toa_ms} ms lbt_rssi={rssi_dbm} dBm (raw 0x{rssi_raw:02x}, {valid_samples}/5 samples, sx_status=0x{chip_status:02x} mode={}) power={} dBm gate=PASS",
        sx1262_mode_name(chip_status),
        Profile::JpStamp.tx_power_dbm()
    );

    // prepare_for_tx loads modulation / packet params / channel /
    // payload / TX power / IRQ params into the chip. The SetTx
    // command and the completion wait are then done raw over the
    // shared SPI device (see sx1262_transmit_and_wait for why
    // lora-phy's tx() is not used on this hardware).
    match lora
        .prepare_for_tx(
            mdltn_params,
            tx_pkt_params,
            i32::from(Profile::JpStamp.tx_power_dbm()),
            &buf[..len],
        )
        .await
    {
        Err(e) => log::error!("TX seq={seq} radio error: {e:?}"),
        Ok(()) => match sx1262_transmit_and_wait(raw_spi).await {
            Ok(TxWaitOutcome::Done { elapsed_ms }) => {
                log::info!(
                    "TX done seq={seq} (dio1 rose {elapsed_ms} ms after SetTx, dio1 level after clear = {})",
                    sx1262_dio1_level()
                );
                *seq += 1;
                *tx_sent += 1;
                *tx_airtime_ms += u64::from(toa_ms);
            }
            Ok(TxWaitOutcome::Timeout) => {
                log::error!(
                    "TX seq={seq} TIMEOUT: DIO1 did not rise within {} ms (dio1 level = {}); forcing standby",
                    TX_WAIT_TIMEOUT.as_millis(),
                    sx1262_dio1_level()
                );
                if let Err(e) = sx1262_set_standby_rc(raw_spi).await {
                    log::error!("TX seq={seq}: SetStandby after timeout failed: {e:?}");
                }
            }
            Err(e) => log::error!("TX seq={seq}: TX wait failed: {e:?}"),
        },
    }

    // Whatever happened, return to continuous receive.
    if let Err(e) = lora
        .prepare_for_rx(RxMode::Continuous, mdltn_params, rx_pkt_params)
        .await
    {
        log::error!("prepare_for_rx after TX failed: {e:?}");
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    // Give zin3 time to open the terminal after plugging in USB:
    // the whole diagnostic sequence below is only useful if it is
    // seen from the top.
    log::info!("jcp1-core2 tx-check: starting in 5s - open your terminal now");
    std::thread::sleep(Duration::from_secs(5));

    log::info!("jcp1-core2 TX-check: Core2 + Module13.2 LoRa-1262 (M149 / Stamp LoRa-1262)");
    log::info!(
        "JCP PHY: ch={} freq={} Hz BW={} kHz SF{} CR=4/{} preamble={} sync=0x{:02x} tx_power={} dBm (JP-STAMP, fixed)",
        jcp_phy::DEFAULT_CHANNEL,
        jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0),
        jcp_phy::BANDWIDTH_KHZ,
        jcp_phy::SPREADING_FACTOR,
        jcp_phy::CODING_RATE + 4,
        jcp_phy::PREAMBLE_SYMBOLS,
        jcp_phy::SYNC_WORD,
        Profile::JpStamp.tx_power_dbm()
    );
    #[cfg(feature = "tx-enabled")]
    log::info!("commands: 'T' = one gated test frame, 'C' = burst of {BURST_FRAMES} at 1 s intervals, 'S' = status, 'R' = retry init (wait states)");
    #[cfg(not(feature = "tx-enabled"))]
    log::info!("commands: 'S' = status, 'R' = retry init (wait states); 'T'/'C' only report that TX is disabled");
    log::info!(
        "TX build state: {}",
        if TX_ENABLED {
            "ENABLED (tx-enabled feature; deliberate build for this TX verification milestone)"
        } else {
            "DISABLED (default build; rebuild with --features tx-enabled to enable TX)"
        }
    );

    let cmd_rx = spawn_stdin_thread();

    let peripherals = Peripherals::take().expect("peripherals already taken");
    let pins = peripherals.pins;

    // Core2 internal I2C bus (SDA=G21, SCL=G22) -> M5IOE1 on the module.
    // The bus is shared with the Core2's own AXP192 / touch / IMU; this
    // firmware only ever addresses the M5IOE1.
    i2c_bus_recovery();
    let mut i2c = I2cDriver::new(
        peripherals.i2c0,
        pins.gpio21,
        pins.gpio22,
        &I2cConfig::new()
            .baudrate(Hertz(100_000))
            .timeout(APBTickType::from(I2C_SCL_TIMEOUT)),
    )
    .expect("I2C init failed");
    {
        // Read the SCL timeout back so the log states the configuration
        // actually in effect, not just the one requested.
        let mut tout: i32 = -1;
        let rc = unsafe { esp_idf_svc::sys::i2c_get_timeout(0, &mut tout) };
        log::info!(
            "I2C config in effect: legacy driver, 100 kHz, transaction timeout {I2C_TIMEOUT_TICKS} ticks (= 10 s at CONFIG_FREERTOS_HZ=100), SCL (clock-stretch) timeout readback = {tout} APB cycles (rc={rc}), requested ~1041667 (ESP32 max 0xFFFFF = 1048575 ~= 13.1 ms)"
        );
    }
    // Power the M-Bus BEFORE probing for the module: the M5IOE1 sits
    // behind the AXP192-gated BUS_5V rail (see the AXP192 section).
    // A failed attempt does NOT halt: it scans the bus, reports, and
    // waits for 'R' (retry) / 'S' (status) so the module can be
    // re-seated without reflashing or power-cycling.
    let mut status = DiagStatus {
        sx1262: "not started",
        ..Default::default()
    };
    // None until reg 0x03 identified the PMIC on this attempt: an
    // unidentified PMIC gets no writes at all (the register maps differ).
    let mut pmic: Option<Pmic>;
    let _ioe_addr = 'attempt: loop {
        pmic = None;
        status.axp_attempted = true;
        // Re-confirmed on every attempt ('R' retry): never carry a
        // stale "on" over a failed attempt (fail closed).
        status.ldo2_ok = false;
        match pmic_identify(&mut i2c).and_then(|p| {
            pmic = Some(p);
            log::info!("PMIC: {p:?}");
            pmic_enable_bus_output(&mut i2c, p)
        }) {
            Ok(reg) => {
                status.axp_ok = true;
                status.axp_status_reg = Some(reg);
                let p = pmic.expect("identified above");
                status.ldo2_ok = match pmic_enable_lcd_logic(&mut i2c, p) {
                    Ok(true) => true,
                    Ok(false) => {
                        log::error!("{p:?} LCD-logic rail read-back mismatch: SX1262 reads unreliable, TX will be refused");
                        false
                    }
                    Err(e) => {
                        log::error!("{p:?} LCD-logic rail setup failed: {e:?}; SX1262 reads unreliable, TX will be refused");
                        false
                    }
                };
            }
            Err(e) => {
                status.axp_ok = false;
                log::error!(
                    "AXP192 init failed: {e:?} -- the PMIC did not answer at 0x34"
                );
            }
        }
        // Give the module a moment to come up on the freshly driven rail.
        std::thread::sleep(Duration::from_millis(100));
        let mut attempt_ok = false;
        if let Some(a) = ioe_probe(&mut i2c) {
            status.ioe_addr = Some(a);
            match init_module_control(&mut i2c, a) {
                Ok(()) => {
                    status.module_control_ok = true;
                    log::info!("module control OK: Stamp powered, reset released, bypass set");
                    attempt_ok = true;
                }
                Err(e) => log::error!("module control sequence failed: {e:?}"),
            }
            if attempt_ok {
                break 'attempt a;
            }
        } else {
            status.ioe_addr = None;
            log::error!(
                "M5IOE1 not found at any SW2 address (0x71-0x74): is the module stacked and powered?"
            );
        }
        status.last_scan = Some(i2c_scan(&mut i2c));
        wait_for_retry(&cmd_rx, &status);
    };
    // Screen for the on-screen log (display only; the radio works
    // without it). The I2C driver stays alive for the touch buttons.
    let lcd_power_ok = match pmic {
        None => {
            log::error!("PMIC not identified: screen left off (no PMIC writes)");
            false
        }
        Some(p) => match pmic_lcd_power_and_reset(&mut i2c, p) {
            Ok(()) => true,
            Err(e) => {
                log::error!("LCD power/reset via {p:?} failed: {e:?}; continuing without the screen");
                false
            }
        },
    };

    // The Core2's VSPI bus (SCK=G18, MOSI=G23, MISO=G38) is shared
    // with the LCD (CS=G5, its own SPI device below) and the TF card
    // (CS=G4, unused: held high so LoRa traffic cannot clock data
    // into it).
    let mut tf_cs = PinDriver::output(pins.gpio4).expect("TF CS pin init failed");
    let _ = tf_cs.set_high();

    // SPI2 (HSPI) host, routed to the M-Bus SPI pins via the GPIO
    // matrix. NSS=G27 is the device chip select.
    // Panel type (ILI9342C / E) must be read before the SPI driver owns
    // these pins (SCLK G18, MOSI G23, DC G15, CS G5).
    let lcd_variant = if lcd_power_ok {
        // Radio NSS (G27) held high so the bit-banged bytes cannot
        // reach the SX1262 (the SPI driver takes G27 over afterwards).
        unsafe {
            esp_idf_svc::sys::gpio_reset_pin(27);
            esp_idf_svc::sys::gpio_set_direction(27, esp_idf_svc::sys::gpio_mode_t_GPIO_MODE_OUTPUT);
            esp_idf_svc::sys::gpio_set_level(27, 1);
        }
        let (v, keys) = lcd::probe_variant(18, 23, 38, 15, 5);
        log::info!("LCD panel: ILI9342{v:?} (read-back keys {keys:02x?})");
        Some(v)
    } else {
        None
    };
    // Leaked so the radio and the LCD can each hold a device on it
    // for the whole run ('static borrow; main never returns).
    let spi_driver: &'static SpiDriver<'static> = Box::leak(Box::new(SpiDriver::new(
        peripherals.spi2,
        pins.gpio18,
        pins.gpio23,
        Some(pins.gpio38),
        &esp_idf_svc::hal::spi::config::DriverConfig::new(),
    )
    .expect("SPI driver init failed")));
    let spi_config = SpiConfig::new()
        // 1 MHz, not 8: at 8 MHz every SX1262 read came back as
        // 0x80/0xC0/0xE0/0xFF (pattern of a MISO line that cannot
        // rise in time) and reception never worked -- presumably via
        // lora-phy's register read-modify-writes (IQPolarity) on the
        // RX path. Clean reads AND working RX need this plus LDO2 on
        // (hardware acceptance 2026-12-11; 250 kHz reads identical).
        .baudrate(Hertz(1_000_000))
        .data_mode(embedded_hal::spi::MODE_0);
    let spi_device = SpiDeviceDriver::new(spi_driver, Some(pins.gpio27), &spi_config)
        .expect("SPI device init failed");
    // LCD: write-only (MISO never sampled), so the 1 MHz read limit
    // does not apply; 20 MHz keeps a full 15-row redraw short.
    let lcd = if let Some(variant) = lcd_variant {
        let lcd_cfg = SpiConfig::new()
            .baudrate(Hertz(20_000_000))
            .data_mode(embedded_hal::spi::MODE_0);
        let dev = SpiDeviceDriver::new(spi_driver, Some(pins.gpio5), &lcd_cfg)
            .expect("LCD SPI device init failed");
        let dc = PinDriver::output(pins.gpio15).expect("LCD DC pin init failed");
        match lcd::Lcd::new(dev, dc, variant) {
            Ok(l) => Some(l),
            Err(e) => {
                log::error!("LCD init failed: {e:?}; continuing without the screen");
                None
            }
        }
    } else {
        None
    };
    let shared_spi = SharedSpi {
        inner: Arc::new(Mutex::new(spi_device)),
    };
    let mut raw_spi = shared_spi.clone();

    // lora-phy wants a reset GPIO, but the SX1262's reset is behind
    // the M5IOE1 and was already pulsed over I2C above. G13 is an
    // M-Bus pin the module does not use; toggling it is harmless.
    let reset_dummy = PinDriver::output(pins.gpio13).expect("dummy RST pin init failed");
    // DIO1 and BUSY must share one type for GenericSx126xInterfaceVariant
    // (its WAIT type parameter), so both are degraded to AnyInputPin.
    let dio1 =
        PinDriver::input(pins.gpio35.degrade_input(), Pull::Floating).expect("DIO1 pin init failed");
    let busy =
        PinDriver::input(pins.gpio19.degrade_input(), Pull::Floating).expect("BUSY pin init failed");

    futures::executor::block_on(async move {
        // Keep the shared-bus chip select alive for the whole run.
        let _tf_cs = tf_cs;
        let mut i2c = i2c;
        let mut lcd = lcd;
        // Touch is its own I2C device: usable whenever the PMIC power/
        // reset sequence ran, even if the panel itself failed to init.
        let touch_ready = lcd_power_ok;
        let mut console = lcd::Console::new();
        let mut touch_was_down = false;
        let mut last_touch_poll = Instant::now();

        // RF-switch GPIOs are None: the Stamp LoRa-1262's RF switch is
        // steered by its SW pin, driven from the M5IOE1 BYPASS line set
        // during module init, and the SX1262's DIO2 RF switch control
        // is enabled by lora-phy itself for the Sx1262.
        let iv = GenericSx126xInterfaceVariant::new(reset_dummy, dio1, busy, None, None)
            .expect("interface variant init failed");
        let radio_config = sx126x::Config {
            chip: Sx1262,
            // M5Stack official Module13.2 tutorial: RadioLib
            // begin(..., tcxoVoltage=3.0, useRegulatorLDO=true) ->
            // TCXO 3.0 V on DIO3, LDO (not DC-DC).
            tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl3V0),
            use_dcdc: false,
            rx_boost: false,
        };
        // is_public_network = false -> private sync word 0x12 (jcp_phy::SYNC_WORD).
        let mut lora = match LoRa::new(Sx126x::new(shared_spi, iv, radio_config), false, StdDelay).await {
            Ok(l) => l,
            Err(e) => {
                status.sx1262 = "init FAILED";
                log::error!("SX1262 init failed: {e:?} (check module stacking / DIP switches / module power).");
                wait_for_restart(&cmd_rx, &status);
            }
        };
        status.sx1262 = "init OK";
        log::info!("SX1262 init OK");

        // Modulation / packet parameters derived exclusively from jcp1-core.
        let sf = match jcp_phy::SPREADING_FACTOR {
            7 => SpreadingFactor::_7,
            8 => SpreadingFactor::_8,
            other => panic!("jcp1-core SF{other} not supported by this firmware"),
        };
        let bw = match jcp_phy::BANDWIDTH_KHZ {
            125 => Bandwidth::_125KHz,
            other => panic!("jcp1-core BW{other} not supported by this firmware"),
        };
        let cr = match jcp_phy::CODING_RATE {
            1 => CodingRate::_4_5,
            2 => CodingRate::_4_6,
            3 => CodingRate::_4_7,
            4 => CodingRate::_4_8,
            other => panic!("jcp1-core CR index {other} not supported by this firmware"),
        };
        let freq_hz = jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL)
            .expect("default channel must be one of the certified channels");
        let mdltn_params = lora
            .create_modulation_params(sf, bw, cr, freq_hz)
            .expect("modulation params rejected");
        let rx_pkt_params = lora
            .create_rx_packet_params(
                jcp_phy::PREAMBLE_SYMBOLS,
                false, // explicit header
                MAX_FRAME_LEN as u8,
                true, // hardware CRC on
                false,
                &mdltn_params,
            )
            .expect("rx packet params rejected");
        #[cfg(feature = "tx-enabled")]
        let mut tx_pkt_params = lora
            .create_tx_packet_params(
                jcp_phy::PREAMBLE_SYMBOLS,
                false, // explicit header
                true, // hardware CRC on
                false,
                &mdltn_params,
            )
            .expect("tx packet params rejected");

        if let Err(e) = lora
            .prepare_for_rx(RxMode::Continuous, &mdltn_params, &rx_pkt_params)
            .await
        {
            log::error!("prepare_for_rx failed: {e:?}.");
            wait_for_restart(&cmd_rx, &status);
        }
        log::info!("continuous receive started; waiting for commands / JCP frames...");

        // Baseline for the raw radio reads in a known state (radio
        // in continuous RX, nothing transmitted yet): see
        // radio_read_self_test.
        radio_read_self_test(&mut raw_spi).await;

        // `boot` / `budget` exist only for the TX gate; the counters
        // below are mutated only by gated_tx, so without the feature
        // they stay at their initial values (shown by 'S') and the
        // mutability is unused. The budget is restored from NVS here
        // (round 7), before the command loop below can queue any
        // transmission.
        #[cfg(feature = "tx-enabled")]
        let boot = Instant::now();
        #[cfg(feature = "tx-enabled")]
        let budget_nvs = open_budget_nvs();
        #[cfg(feature = "tx-enabled")]
        let (mut budget, budget_origin) =
            restore_budget(budget_nvs.as_ref(), boot.elapsed().as_millis() as u64);
        #[cfg_attr(not(feature = "tx-enabled"), allow(unused_mut))]
        let mut seq: u32 = 1;
        #[cfg_attr(not(feature = "tx-enabled"), allow(unused_mut))]
        let mut tx_sent: u32 = 0;
        #[cfg_attr(not(feature = "tx-enabled"), allow(unused_mut))]
        let mut tx_airtime_ms: u64 = 0;
        #[cfg_attr(not(feature = "tx-enabled"), allow(unused_mut))]
        let mut burst_left: u32 = 0;
        // What the queued transmission carries: the serial 'T'/'C'
        // test payload, or a touch-button frame (zin3, 2026-12-11).
        #[cfg(feature = "tx-enabled")]
        let mut tx_kind: (FrameType, &'static [u8]) = (FrameType::Chat, TEST_PAYLOAD);
        #[cfg_attr(not(feature = "tx-enabled"), allow(unused_mut))]
        let mut next_tx_at = Instant::now();
        let mut buffer = [0u8; MAX_FRAME_LEN];
        let mut rx_ok: u32 = 0;
        let mut rx_decode_fail: u32 = 0;
        let mut rx_radio_err: u32 = 0;
        let mut rx_recoveries: u32 = 0;
        let mut last_recovery_log: Option<Instant> = None;
        // DIO1-driven reception state (see arm_continuous_rx):
        // `rx_armed` is false at boot and after every transmission
        // attempt, true once continuous RX is armed with the
        // narrowed DIO1 mask; `last_rx_fingerprint` spots spurious
        // DIO1 events that carry no new packet.
        let mut rx_armed = false;
        let mut last_rx_fingerprint: Option<RxFingerprint> = None;
        // Rate limit for the RX-energy diagnostic log in the DIO1
        // poll loop (see below).
        let mut last_energy_log: Option<Instant> = None;

        let mut last_rx: Option<(i16, i16)> = None;
        loop {
            // 0) Screen: status row + any new log lines (event-driven;
            //    nothing is drawn when nothing changed).
            if let Some(l) = lcd.as_mut() {
                let freq = jcp_phy::channel_freq_hz(jcp_phy::DEFAULT_CHANNEL).unwrap_or(0);
                let last = last_rx.map(|(r, s)| format!("  {r}/{s}")).unwrap_or_default();
                console.set_status(format!(
                    "Core2 #{NODE_ID} CH{} {}.{}  RX {rx_ok}{last}",
                    jcp_phy::DEFAULT_CHANNEL,
                    freq / 1_000_000,
                    (freq % 1_000_000) / 100_000
                ));
                console.render(l);
            }
            // 0b) Touch buttons: one frame per press (edge on touch
            //     start; INT G39 is low while touched). User-initiated
            //     only, and through the same gated TX as 'T'.
            // Polled over I2C (not the INT line): read at most every
            // TOUCH_POLL; a press is the edge from no touch to a touch.
            let pt = if touch_ready && last_touch_poll.elapsed() >= TOUCH_POLL {
                last_touch_poll = Instant::now();
                Some(touch::read_point(&mut i2c))
            } else {
                None
            };
            let touch_down = pt.map(|p| p.is_some()).unwrap_or(touch_was_down);
            if touch_down && !touch_was_down {
                let pt = pt.flatten();
                log::info!("touch at {pt:?} -> {:?}", pt.and_then(|(x, y)| touch::button_at(x, y)));
                if let Some(btn) = pt.and_then(|(x, y)| touch::button_at(x, y)) {
                    let kind: (FrameType, &'static [u8]) = match btn {
                        touch::Button::A => (FrameType::Hello, b"core2"),
                        touch::Button::B => (FrameType::Chat, b"hi"),
                        touch::Button::C => (FrameType::Chat, b"core2"),
                    };
                    #[cfg(feature = "tx-enabled")]
                    if burst_left == 0 {
                        tx_kind = kind;
                        burst_left = 1;
                        next_tx_at = Instant::now();
                        log::info!("button {btn:?}: {} \"{}\" queued", type_label(kind.0), ascii_dump(kind.1));
                    }
                    #[cfg(not(feature = "tx-enabled"))]
                    {
                        let _ = kind;
                        console.push("TX disabled in this build");
                    }
                }
            }
            touch_was_down = touch_down;
            // 1) Drain any pending serial commands.
            while let Ok(b) = cmd_rx.try_recv() {
                match b {
                    b'T' | b't' => {
                        #[cfg(feature = "tx-enabled")]
                        {
                            burst_left = 1;
                            tx_kind = (FrameType::Chat, TEST_PAYLOAD);
                            next_tx_at = Instant::now();
                            log::info!("cmd 'T': single gated TX queued");
                        }
                        #[cfg(not(feature = "tx-enabled"))]
                        log::warn!(
                            "cmd 'T': TX disabled in this build (default build; rebuild with --features tx-enabled)"
                        );
                    }
                    b'C' | b'c' => {
                        #[cfg(feature = "tx-enabled")]
                        {
                            burst_left = BURST_FRAMES;
                            tx_kind = (FrameType::Chat, TEST_PAYLOAD);
                            next_tx_at = Instant::now();
                            log::info!(
                                "cmd 'C': burst of {BURST_FRAMES} gated TX queued (1 s interval)"
                            );
                        }
                        #[cfg(not(feature = "tx-enabled"))]
                        log::warn!(
                            "cmd 'C': TX disabled in this build (default build; rebuild with --features tx-enabled)"
                        );
                    }
                    b'S' | b's' => {
                        #[cfg(feature = "tx-enabled")]
                        let (budget_origin_desc, budget_used_ms) = (
                            budget_origin.describe(),
                            budget.used_total_ms(boot.elapsed().as_millis() as u64),
                        );
                        #[cfg(not(feature = "tx-enabled"))]
                        let (budget_origin_desc, budget_used_ms) =
                            ("n/a (TX disabled in this build)", 0);
                        let stats = RunStats {
                            seq_next: seq,
                            tx_sent,
                            tx_airtime_ms,
                            rx_ok,
                            rx_decode_fail,
                            rx_radio_err,
                            rx_recoveries,
                            budget_origin: budget_origin_desc,
                            budget_used_ms,
                        };
                        print_status(&status, Some(&stats));
                    }
                    _ => {}
                }
            }

            // 2) Fire a due transmission (single frame or burst step).
            //    Only compiled in tx-enabled builds; in default builds
            //    burst_left can never become nonzero ('T'/'C' only log
            //    that TX is disabled), so there is nothing to fire.
            #[cfg(feature = "tx-enabled")]
            if burst_left > 0 && Instant::now() >= next_tx_at && !status.ldo2_ok {
                log::warn!("TX refused: AXP192 LDO2 not confirmed on, so LBT reads cannot be trusted");
                burst_left = 0;
            }
            #[cfg(feature = "tx-enabled")]
            if burst_left > 0 && Instant::now() >= next_tx_at {
                let sent_before = tx_sent;
                let seq_before = seq;
                gated_tx(
                    &mut lora,
                    &mdltn_params,
                    &mut tx_pkt_params,
                    &rx_pkt_params,
                    &mut raw_spi,
                    &mut budget,
                    budget_nvs.as_ref(),
                    boot,
                    &mut seq,
                    &mut tx_sent,
                    &mut tx_airtime_ms,
                    tx_kind.0,
                    tx_kind.1,
                )
                .await;
                console.push(&if tx_sent > sent_before {
                    format!("me {}: {}", type_label(tx_kind.0), ascii_dump(tx_kind.1))
                } else {
                    format!("me {}: not sent (seq {seq_before}, see log)", type_label(tx_kind.0))
                });
                burst_left -= 1;
                next_tx_at = Instant::now() + BURST_INTERVAL;
                // gated_tx leaves the radio prepared for RX with
                // lora-phy's all-flags DIO1 mask and no SetRx issued
                // (or, on a gate skip, in the LBT step's continuous
                // RX): reception must be re-armed the DIO1-driven
                // way before the next poll.
                rx_armed = false;
                continue;
            }

            // 3) Wait for a packet on the DIO1 GPIO level, bounded
            //    so commands and burst timing stay responsive.
            //    Reception is DIO1-driven with raw buffer reads
            //    (sx1262_read_rx_packet): lora-phy's rx() waits on
            //    GetIrqStatus flags that read as zero on this board,
            //    so it never saw RxDone and every received packet
            //    was dropped by the round-6 recovery (proven in
            //    hardware acceptance 2026-12-11: the ADV chat app
            //    sent 4 frames, Core2 RX ok stayed 0). DIO1 is
            //    latched by the IRQ flags until they are cleared,
            //    so polling the level at RX_DIO1_POLL_INTERVAL
            //    cannot miss a packet. The interval is two
            //    FreeRTOS ticks so the sleep genuinely blocks and
            //    IDLE runs (a sub-tick sleep busy-waits in
            //    usleep() and starved IDLE0 into task-watchdog
            //    firings in acceptance -- see the constant's
            //    comment).
            if !rx_armed {
                match arm_continuous_rx(
                    &mut lora,
                    &mdltn_params,
                    &rx_pkt_params,
                    &mut raw_spi,
                    false,
                )
                .await
                {
                    Ok(()) => rx_armed = true,
                    Err(e) => {
                        rx_radio_err += 1;
                        log::error!("radio RX error (#{rx_radio_err}): arm failed: {e}");
                        std::thread::sleep(Duration::from_millis(100));
                        continue;
                    }
                }
            }
            let wait = if burst_left > 0 {
                next_tx_at
                    .saturating_duration_since(Instant::now())
                    .min(RX_POLL_SLICE)
            } else {
                RX_POLL_SLICE
            };
            let deadline = Instant::now() + wait;
            // The wait ends at TOUCH_POLL so touches are polled often.
            let deadline = if touch_ready {
                deadline.min(last_touch_poll + TOUCH_POLL)
            } else {
                deadline
            };
            while sx1262_dio1_level() == 0 && Instant::now() < deadline {
                // RX-energy diagnostic: sample instantaneous RSSI
                // once per poll interval and log strong energy
                // even when DIO1 never asserts. Hardware
                // acceptance (2026-12-11) showed ADV frames
                // producing zero Core2 log lines; this separates
                // "energy reaches the receiver but no RxDone"
                // (RSSI jumps to about -26 dBm on the conducted
                // link during the 51 ms frame) from "no energy
                // arrives at all" (RSSI stays at the quiet
                // floor), which indict opposite ends of the link.
                // GetRssiInst is a read command designed for use
                // during RX (the LBT path uses it the same way);
                // the log is rate-limited to 1/s.
                if let Ok((_status, dbm, raw)) = get_rssi_inst(&mut raw_spi).await {
                    if raw != 0x00 && dbm > -80 {
                        let now = Instant::now();
                        let due = match last_energy_log {
                            None => true,
                            Some(t) => now.duration_since(t) >= Duration::from_secs(1),
                        };
                        if due {
                            last_energy_log = Some(now);
                            log::info!(
                                "RX energy: rssi_inst={dbm} dBm (raw 0x{raw:02x}) dio1={}",
                                sx1262_dio1_level()
                            );
                        }
                    }
                }
                std::thread::sleep(RX_DIO1_POLL_INTERVAL);
            }
            if sx1262_dio1_level() == 0 {
                continue;
            }
            // DIO1 asserted: an end-of-packet event (the DIO1 mask
            // is narrowed to RxDone/CRCError/RxTxTimeout, see
            // RX_DIO1_IRQ_MASK). Clear the latched flags BEFORE
            // reading the packet (the Semtech reference flow):
            // continuous RX keeps running during the read, and a
            // back-to-back packet completing in that window then
            // latches a fresh RxDone that re-asserts DIO1 for the
            // next poll, instead of being erased by a wholesale
            // clear after the read. The residual race -- a second
            // packet completing between the DIO1 poll and this
            // clear, merging into the same flag -- is sub-ms and
            // cannot be closed without readable IRQ flags; the
            // buffer then holds the newer packet, which is the one
            // read and logged. If the clear itself fails, DIO1
            // stays high and the next poll re-reads the same
            // buffer, which the fingerprint check reports as
            // spurious and the recovery path re-arms -- so log it
            // and still read the packet.
            if let Err(e) = sx1262_clear_irq_status(&mut raw_spi, 0xFFFF).await {
                log::error!("RX: ClrIrqStatus before packet read failed: {e:?}");
            }
            enum RxOutcome {
                Packet(u8, i16, i16),
                RadioError(String),
            }
            let outcome = match sx1262_read_rx_packet(
                &mut raw_spi,
                &mut buffer,
                &mut last_rx_fingerprint,
            )
            .await
            {
                Ok(RxReadOutcome::Packet(len, rssi, snr)) => {
                    RxOutcome::Packet(len, rssi, snr)
                }
                Ok(RxReadOutcome::Spurious(reason)) => {
                    RxOutcome::RadioError(format!("spurious DIO1 event: {reason}"))
                }
                Err(e) => RxOutcome::RadioError(format!("raw RX read failed: {e:?}")),
            };
            match outcome {
                RxOutcome::Packet(len, rssi, snr) => {
                    let data = &buffer[..len as usize];
                    // Spec section 8: the body of a frame this
                    // firmware cannot decrypt must not be displayed --
                    // including as a raw hex dump. A JCP frame with
                    // the ENCRYPTED flag set is logged with its
                    // header only and the body redacted (same rule
                    // the PR #1 review applied to the ADV monitor).
                    let encrypted = data.len() >= HEADER_LEN
                        && data[0] == MAGIC[0]
                        && data[1] == MAGIC[1]
                        && data[3] & FLAG_ENCRYPTED != 0;
                    if encrypted {
                        log::info!(
                            "RX len={} rssi={} dBm snr={} dB raw=[{} <encrypted body redacted>]",
                            len,
                            rssi,
                            snr,
                            hex_dump(&data[..HEADER_LEN])
                        );
                    } else {
                        log::info!(
                            "RX len={} rssi={} dBm snr={} dB raw=[{}]",
                            len,
                            rssi,
                            snr,
                            hex_dump(data)
                        );
                    }
                    match Frame::decode(data) {
                        Ok(f) => {
                            rx_ok += 1;
                            if f.flags & FLAG_ENCRYPTED != 0 {
                                log::info!(
                                    "JCP encrypted frame (#{rx_ok}) type={:?} src={} dst={} seq={} flags=0x{:02x} -- undecryptable here (no key; spec section 8), payload not displayed",
                                    f.frame_type, f.src, f.dst, f.seq, f.flags
                                );
                                // SPEC 8: never the body, not even here.
                                console.push(&format!(
                                    "#{} {}{} [encrypted] ({rssi}/{snr})",
                                    f.src,
                                    type_label(f.frame_type),
                                    dst_label(f.dst)
                                ));
                            } else {
                                log::info!(
                                    "JCP ok (#{rx_ok}) type={:?} src={} dst={} seq={} flags=0x{:02x} payload=\"{}\"",
                                    f.frame_type,
                                    f.src,
                                    f.dst,
                                    f.seq,
                                    f.flags,
                                    ascii_dump(f.payload)
                                );
                                let body = match f.frame_type {
                                    FrameType::Chat | FrameType::Dm | FrameType::Hello => {
                                        format!(": {}", ascii_dump(f.payload))
                                    }
                                    _ => String::new(),
                                };
                                console.push(&format!(
                                    "#{} {}{}{body} ({rssi}/{snr})",
                                    f.src,
                                    type_label(f.frame_type),
                                    dst_label(f.dst)
                                ));
                            }
                            last_rx = Some((rssi, snr));
                        }
                        Err(e) => {
                            console.push(&format!("(not a JCP frame, {len} B, {rssi}/{snr})"));
                            rx_decode_fail += 1;
                            log::warn!(
                                "JCP decode FAILED (#{rx_decode_fail}) err={e:?} (not a JCP frame or corrupt)"
                            );
                        }
                    }
                }
                RxOutcome::RadioError(e) => {
                    rx_radio_err += 1;
                    log::error!("radio RX error (#{rx_radio_err}): {e}");
                    // Recovery backstop (spurious DIO1 event or a
                    // failed raw read): force-clear the latched IRQ
                    // flags -- proven to drop DIO1 on this board --
                    // and fully re-arm continuous reception. The
                    // recovery line is rate-limited (first 3, then
                    // at most one per 60 s); the count is always
                    // visible in the 'S' status.
                    match arm_continuous_rx(
                        &mut lora,
                        &mdltn_params,
                        &rx_pkt_params,
                        &mut raw_spi,
                        true,
                    )
                    .await
                    {
                        Ok(()) => {
                            rx_armed = true;
                            rx_recoveries += 1;
                            let now = Instant::now();
                            let due = match last_recovery_log {
                                None => true,
                                Some(t) => {
                                    now.duration_since(t) >= Duration::from_secs(60)
                                }
                            };
                            if rx_recoveries <= 3 || due {
                                last_recovery_log = Some(now);
                                log::warn!(
                                    "RX recovery #{rx_recoveries}: re-armed continuous RX, dio1 level = {}",
                                    sx1262_dio1_level()
                                );
                            }
                            // Pace the pathological case (DIO1
                            // stuck high despite the force-clear):
                            // without a blocking sleep here the
                            // loop would re-enter the DIO1 poll,
                            // read, and recover back-to-back with
                            // no yield. One poll interval is
                            // invisible on the normal path, where
                            // recoveries are rare.
                            std::thread::sleep(RX_DIO1_POLL_INTERVAL);
                        }
                        Err(e2) => {
                            rx_armed = false;
                            log::error!("RX recovery: re-arm failed: {e2}");
                            std::thread::sleep(Duration::from_millis(100));
                        }
                    }
                }
            }
        }
    });
}
