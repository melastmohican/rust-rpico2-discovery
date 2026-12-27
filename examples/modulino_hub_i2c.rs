//! # Arduino Modulino Hub Example
//!
//! Reads distance from the Arduino Modulino Hub module (VL53L4CD) over I2C.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** Arduino Modulino Hub (VL53L4CD)
//!
//! ## Wiring with Qwiic/STEMMA QT
//!
//! Simply connect the Qwiic/STEMMA QT cable between the board and the Modulino Hub.
//! The cable provides:
//! ```
//!      Modulino Hub -> RPi Pico 2
//! (black)  GND -> GND
//! (red)    VCC -> 3.3V
//! (yellow) SCL -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! ## Run
//!
//! ```bash
//! cargo run --example modulino_hub_i2c
//! ```

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use hal::I2C;
use hal::Sio;
use hal::Timer;
use hal::Watchdog;
use hal::clocks::init_clocks_and_plls;
use hal::fugit::RateExtU32;
use hal::gpio::{FunctionI2C, Pin};
use hal::pac;
use rp235x_hal as hal;

use embedded_hal::delay::DelayNs;
use hal::block::ImageDef;

// Import from modulino library
use modulino::{Hub, Knob};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

#[hal::entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let sio = Sio::new(pac.SIO);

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
    // Use TIMER1 for application delays so we don't block the sensor timer logic if it was shared (though init takes &mut)
    let mut delay_timer = Timer::new_timer1(pac.TIMER1, &mut pac.RESETS, &clocks);

    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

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

    let mut i2c = i2c;
    let mut found_on: Option<u8> = None;
    let mut errors = 0u32;
    for port in 0..8u8 {
        let mut hub = Hub::new(i2c);
        errors += hub.select(port).is_err() as u32;
        i2c = hub.release();
        let seen = Knob::discover(&mut i2c).is_ok();
        info!("port {}: knob visible {}", port, seen);
        if seen {
            found_on = Some(port);
        }
        let mut hub = Hub::new(i2c);
        errors += hub.clear().is_err() as u32;
        i2c = hub.release();
    }
    let hidden = Knob::discover(&mut i2c).is_err();
    info!("after clear: knob hidden {}", hidden);
    info!(
        "HUB DONE, knob on port {}, hidden after clear {}, hub errors {}",
        found_on, hidden, errors
    );
    let _ = &mut timer;
    loop {
        delay_timer.delay_ms(1000);
    }
}
