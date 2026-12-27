//! # SHT31 Temperature/Humidity Sensor Example
//!
//! Reads temperature, relative humidity and dew point from a Seeed Studio
//! Grove SHT31 sensor over I2C0 using a Qwiic adapter.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Sensor:** Grove - Temperature & Humidity Sensor (SHT31)
//! - **I2C Address:** 0x44 (fixed on the Grove board)
//!
//! ## Wiring with Qwiic adapter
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
//! cargo run --example sht31_i2c
//! ```
//!
//! ## About SHT31
//!
//! - Temperature: -40°C to +125°C (±0.3°C typical)
//! - Humidity: 0% to 100% RH (±2% typical)
//! - Single-shot measurement with clock stretching and CRC-checked results.

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use embedded_sht3x::{DEFAULT_I2C_ADDRESS, Repeatability, Sht3x, Temperature};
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

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

#[hal::entry]
fn main() -> ! {
    info!("SHT31 Sensor Example for RP2350");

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

    // The driver takes its own delay; the timer is Copy so we keep one for the loop.
    let mut sensor = match Sht3x::new(i2c, DEFAULT_I2C_ADDRESS, timer) {
        Ok(sensor) => {
            info!("SHT31 initialized at 0x44");
            sensor
        }
        Err(e) => {
            error!("Failed to initialize SHT31: {:?}", Debug2Format(&e));
            loop {
                cortex_m::asm::wfi();
            }
        }
    };
    sensor.repeatability = Repeatability::High;

    loop {
        match sensor.single_measurement() {
            Ok(m) => {
                info!(
                    "Temperature: {} °C, Humidity: {} %, Dew point: {} °C",
                    Fmt(m.temperature.celsius().value()),
                    Fmt(m.relative_humidity.value()),
                    Fmt(m.dew_point().celsius().value())
                );
            }
            Err(e) => {
                error!("Error reading SHT31: {:?}", Debug2Format(&e));
            }
        }

        timer.delay_ms(2000);
    }
}
