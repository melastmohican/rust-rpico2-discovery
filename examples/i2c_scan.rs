//! # I2C Bus Scanner
//!
//! Scans both I2C buses for connected devices and prints their addresses via RTT.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//!
//! ## Wiring
//!
//! ### I2C0
//! - **SDA:** GPIO4 (Pin 6)
//! - **SCL:** GPIO5 (Pin 7)
//!
//! ### I2C1
//! - **SDA:** GPIO2 (Pin 4)
//! - **SCL:** GPIO3 (Pin 5)
//!
//! ## Run
//!
//! ```bash
//! cargo run --example i2c_scan
//! ```
//!
//! ## Known limitation: devices that NAK a read are not listed
//!
//! The probe is a 1-byte read. Some sensors NAK a read when no result is
//! pending, so they work fine in their own example but do not appear here. The
//! Adafruit SHT41 (product 5776, 0x44) is one: `sht41_i2c` reads its serial
//! number and measurements, while this scan reports 0 devices. The SHT31 ACKs
//! the read and is found.
//!
//! Arduino scanners (`Adafruit_TestBed::printI2CBusScan`) avoid this by probing
//! with a zero-length write, which any listening device ACKs. That is not
//! possible here with `rp235x-hal` 0.3.0 and 0.4.0 (checked in the source, not on
//! the bus):
//!
//! - `write` rejects an empty buffer with `InvalidWriteBufferLength` before
//!   touching the bus.
//! - A short write never reports a NAK. `write_internal` only reads
//!   `ic_tx_abrt_source` when `abort_reason.is_err()`, and that only becomes
//!   `Err` if the TX FIFO fills mid-write. A write to an empty address returns
//!   `Ok(())`.
//!
//! If a sensor is missing from the scan, run its own example before assuming a
//! wiring fault. A possible workaround, untested: write one byte, then read
//! `ic_tx_abrt_source` through the PAC and clear it with `ic_clr_tx_abrt`. The
//! Embassy `i2c_scan` is not affected, because `embassy-rp` reports NAKs.

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::i2c::I2c;
use hal::I2C;
use hal::Sio;
use hal::Watchdog;
use hal::clocks::init_clocks_and_plls;
use hal::fugit::RateExtU32;
use hal::gpio::{FunctionI2C, Pin};
use hal::pac;
use rp235x_hal as hal;

use hal::block::ImageDef;

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// More hits than this on one bus means it is floating, not populated.
const MAX_PLAUSIBLE_DEVICES: u32 = 16;

/// Probe the non-reserved 7-bit addresses (0x08..=0x77) and log the ones that ACK.
///
/// Only a 1-byte read is used: `rp235x-hal`'s blocking write does not report
/// NAKs, so a write probe ACKs every address. Devices that NAK reads (e.g. at
/// 0x45 on a Modulino chain, or an SHT41 at 0x44) are therefore not detected
/// here; the Embassy `i2c_scan` example probes writes too. See the module
/// docs for the cause. Hits are collected in a bitmask first so a floating bus
/// is reported as one line instead of dozens.
fn scan<I: I2c>(i2c: &mut I, name: &str) {
    let mut hits = 0u128;
    for addr in 0x08..=0x77u8 {
        let mut buf = [0u8; 1];
        if i2c.read(addr, &mut buf).is_ok() {
            hits |= 1u128 << addr;
        }
    }

    let count = hits.count_ones();
    if count > MAX_PLAUSIBLE_DEVICES {
        warn!(
            "{}: {} addresses ACKed, bus looks floating (nothing connected or no pull-ups). Ignoring.",
            name, count
        );
        return;
    }
    for addr in 0x08..=0x77u8 {
        if hits & (1u128 << addr) != 0 {
            info!("{}: Device found at address 0x{=u8:02X}", name, addr);
        }
    }
    info!("Finished scanning {}: {} device(s) found.", name, count);
}

#[hal::entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let sio = Sio::new(pac.SIO);

    // External high-speed crystal on the pico board is 12Mhz
    let external_xtal_freq_hz = 12_000_000u32;
    let clocks = init_clocks_and_plls(
        external_xtal_freq_hz,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // --- Scan I2C1 ---
    info!("Scanning I2C1 on GPIO2 (SDA) and GPIO3 (SCL)...");
    let sda_pin_1: Pin<_, FunctionI2C, _> = pins.gpio2.reconfigure();
    let scl_pin_1: Pin<_, FunctionI2C, _> = pins.gpio3.reconfigure();

    let mut i2c1 = I2C::i2c1(
        pac.I2C1,
        sda_pin_1,
        scl_pin_1,
        400.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    scan(&mut i2c1, "I2C1");

    // --- Scan I2C0 ---
    info!("Scanning I2C0 on GPIO4 (SDA) and GPIO5 (SCL)...");

    // Configure as input with pull-ups to check line levels
    let mut sda_raw = pins.gpio4.into_pull_up_input();
    let mut scl_raw = pins.gpio5.into_pull_up_input();

    let is_sda_high = sda_raw.is_high().unwrap_or(true);
    let is_scl_high = scl_raw.is_high().unwrap_or(true);
    info!(
        "I2C0 initial state: SDA={}, SCL={}",
        is_sda_high, is_scl_high
    );

    if !is_sda_high {
        info!("SDA is stuck low! Attempting 9-pulse SCL clocking to free the bus...");
        let mut scl_out = scl_raw.into_push_pull_output();
        for _ in 0..9 {
            let _ = scl_out.set_low();
            for _ in 0..100 {
                cortex_m::asm::nop();
            }
            let _ = scl_out.set_high();
            for _ in 0..100 {
                cortex_m::asm::nop();
            }
        }
        scl_raw = scl_out.into_pull_up_input();
    }

    // Generate manual STOP condition
    let mut scl_out = scl_raw.into_push_pull_output();
    let mut sda_out = sda_raw.into_push_pull_output();

    let _ = scl_out.set_low();
    for _ in 0..50 {
        cortex_m::asm::nop();
    }
    let _ = sda_out.set_low();
    for _ in 0..50 {
        cortex_m::asm::nop();
    }

    let _ = scl_out.set_high();
    for _ in 0..50 {
        cortex_m::asm::nop();
    }
    let _ = sda_out.set_high();
    for _ in 0..50 {
        cortex_m::asm::nop();
    }

    // Reconfigure to FunctionI2C
    let sda_pin_0: Pin<_, FunctionI2C, _> = sda_out.into_pull_up_input().reconfigure();
    let scl_pin_0: Pin<_, FunctionI2C, _> = scl_out.into_pull_up_input().reconfigure();

    let mut i2c0 = I2C::i2c0(
        pac.I2C0,
        sda_pin_0,
        scl_pin_0,
        400.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    scan(&mut i2c0, "I2C0");

    info!("Finished all scans.");
    loop {
        cortex_m::asm::wfi();
    }
}

// End of file
