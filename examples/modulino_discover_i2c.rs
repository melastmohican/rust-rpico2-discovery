//! # Arduino Modulino discover() Bench
//!
//! Runs every `discover()` against the Qwiic chain and logs which modules answer.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** Arduino Modulino Knob (Rotary Encoder)
//!
//! ## Wiring with Qwiic/STEMMA QT
//!
//! Simply connect the Qwiic/STEMMA QT cable between the board and the Modulino Knob.
//! The cable provides:
//! ```
//!      Modulino Knob -> RPi Pico 2
//! (black)  GND -> GND
//! (red)    VCC -> 3.3V
//! (yellow) SCL -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! ## Run
//!
//! ```bash
//! cargo run --example modulino_discover_i2c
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
use modulino::{
    Buttons, Buzzer, Distance, Joystick, Knob, LatchRelay, LedMatrix, Light, Motors, Movement,
    OptoRelay, Pixels, Pressure, Thermo, Vibro,
};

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

    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let sda_pin: Pin<_, FunctionI2C, _> = pins.gpio4.reconfigure();
    let scl_pin: Pin<_, FunctionI2C, _> = pins.gpio5.reconfigure();

    let mut i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        100.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    info!("Running discover() for every module...");

    macro_rules! probe {
        ($name:literal, $ty:ident) => {
            match $ty::discover(&mut i2c) {
                Ok(a) => info!("{}: FOUND at 0x{:02X}", $name, a),
                Err(e) => info!("{}: none ({:?})", $name, Debug2Format(&e)),
            }
        };
    }
    probe!("Buttons", Buttons);
    probe!("Buzzer", Buzzer);
    probe!("Distance", Distance);
    probe!("Joystick", Joystick);
    probe!("Knob", Knob);
    probe!("LatchRelay", LatchRelay);
    probe!("LedMatrix", LedMatrix);
    probe!("Light", Light);
    probe!("Motors", Motors);
    probe!("Movement", Movement);
    probe!("OptoRelay", OptoRelay);
    probe!("Pixels", Pixels);
    probe!("Pressure", Pressure);
    probe!("Thermo", Thermo);
    probe!("Vibro", Vibro);
    info!("Done.");

    loop {
        timer.delay_ms(1000);
    }
}
