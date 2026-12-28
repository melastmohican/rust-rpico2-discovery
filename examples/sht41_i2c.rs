//! # SHT41 Temperature/Humidity Sensor Example
//!
//! Reads temperature, relative humidity and dew point from an Adafruit SHT41
//! (product 5776) over I2C0 using its STEMMA QT / Qwiic connector.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Sensor:** [Adafruit Sensirion SHT41 Temperature & Humidity Sensor](https://www.adafruit.com/product/5776)
//! - **I2C Address:** 0x44
//!
//! ## Wiring with Qwiic/STEMMA QT
//!
//! ```text
//!        Sensor -> RPi Pico 2
//! (black)  GND  -> GND
//! (red)    VCC  -> 3.3V
//! (yellow) SCL  -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA  -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! ## Run
//!
//! ```bash
//! cargo run --example sht41_i2c
//! ```
//!
//! ## About SHT41
//!
//! - Temperature: up to ±0.2°C typical (0 to 75°C)
//! - Humidity: ±1.8 %RH typical (25 to 75 %RH)
//! - Single-shot measurement at low, medium or high precision, CRC-checked.
//! - Unlike the SHT31, it has no clock stretching and no status register;
//!   the driver reads a 32-bit serial number instead.

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use hal::I2C;
use hal::Sio;
use hal::Timer;
use hal::Watchdog;
use hal::block::ImageDef;
use hal::clocks::init_clocks_and_plls;
use hal::fugit::RateExtU32;
use hal::gpio::{FunctionI2C, Pin};
use hal::pac;
use rp235x_hal as hal;
use rust_rpico2_discovery::Fmt;
use sht4x::{Precision, Sht4x};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// Dew point in °C from temperature (°C) and relative humidity (%), Magnus formula.
fn dew_point(t: f32, rh: f32) -> f32 {
    const A: f32 = 17.62;
    const B: f32 = 243.12;
    let gamma = libm::logf((rh / 100.0).max(0.001)) + (A * t) / (B + t);
    (B * gamma) / (A - gamma)
}

#[hal::entry]
fn main() -> ! {
    info!("SHT41 Sensor Example for RP2350");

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

    let mut timer = Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // Configure I2C0 pins
    let sda_pin: Pin<_, FunctionI2C, _> = pins.gpio4.reconfigure();
    let scl_pin: Pin<_, FunctionI2C, _> = pins.gpio5.reconfigure();

    let i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        100.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    let mut sensor = Sht4x::new(i2c);

    match sensor.serial_number(&mut timer) {
        Ok(serial) => info!("SHT41 serial number: 0x{:08x}", serial),
        Err(e) => {
            error!("Failed to read SHT41 serial number: {:?}", Debug2Format(&e));
            loop {
                cortex_m::asm::wfi();
            }
        }
    }

    loop {
        match sensor.measure(Precision::High, &mut timer) {
            Ok(m) => {
                let t: f32 = m.temperature_celsius().to_num();
                let rh: f32 = m.humidity_percent().to_num();
                info!(
                    "Temperature: {} °C, Humidity: {} %, Dew point: {} °C",
                    Fmt(t),
                    Fmt(rh),
                    Fmt(dew_point(t, rh))
                );
            }
            Err(e) => {
                error!("Error reading SHT41: {:?}", Debug2Format(&e));
            }
        }

        timer.delay_ms(2000);
    }
}
