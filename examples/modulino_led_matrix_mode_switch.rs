//! # LED matrix mode switch with the driver's own pause
//!
//! Bench for modulino-rs `led-matrix-set-mode-delay`: 20 rounds of
//! `set_mode(Grayscale)` + gradient frame, then `set_mode(Mono)` + checker frame, with the frame
//! sent right after `set_mode` returns (the driver waits 5 ms itself). Counts bus errors. A
//! freeze shows up as the last log line.
//!
//! Wiring as in `modulino_led_matrix_i2c` (Qwiic, I2C0). Only the LED matrix on the bus.
//!
//! ```bash
//! cargo run --release --example modulino_led_matrix_mode_switch -- --probe 2e8a:000c
//! ```

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use hal::block::ImageDef;
use hal::fugit::RateExtU32;
use hal::{
    I2C, Sio, Timer, Watchdog,
    clocks::init_clocks_and_plls,
    gpio::{FunctionI2C, Pin},
    pac,
};
use rp235x_hal as hal;

use modulino::{DisplayMode, LedMatrix};

#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// Official gradient from the Arduino library example (6 bytes per row, 8 rows).
const GRADIENT: [u8; 48] = [
    0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0x01, 0x23, 0x45, 0x67,
    0x89, 0xAB, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0x01, 0x23,
    0x45, 0x67, 0x89, 0xAB, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB,
];
const CHECKER: [u8; 12] = [
    0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55,
];

const ROUNDS: u32 = 20;

#[hal::entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let sio = Sio::new(pac.SIO);
    let clocks = init_clocks_and_plls(
        12_000_000u32,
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
    let i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        100_u32.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    let mut m = LedMatrix::new(i2c);
    if m.init(&mut timer).is_err() {
        error!("MAT init failed");
        loop {
            timer.delay_ms(1000);
        }
    }

    let mut errors = 0u32;
    info!(
        "MAT START {} rounds, frame sent right after set_mode returns",
        ROUNDS
    );
    for round in 0..ROUNDS {
        info!("MAT round {} set_mode(Grayscale)", round);
        errors += m.set_mode(DisplayMode::Grayscale, &mut timer).is_err() as u32;
        info!("MAT round {} set_frame(GRADIENT)", round);
        errors += m.set_frame(&GRADIENT).is_err() as u32;
        timer.delay_ms(400);
        info!("MAT round {} set_mode(Mono)", round);
        errors += m
            .set_mode(DisplayMode::MonochromaticVertical, &mut timer)
            .is_err() as u32;
        info!("MAT round {} set_frame(CHECKER)", round);
        errors += m.set_frame(&CHECKER).is_err() as u32;
        timer.delay_ms(400);
    }
    info!("MAT DONE {} rounds, bus errors {}", ROUNDS, errors);
    loop {
        timer.delay_ms(1000);
    }
}
