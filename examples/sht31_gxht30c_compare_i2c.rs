//! # SHT31: `embedded-sht3x` vs `gxht30c` Comparison
//!
//! Checks whether the `gxht30c` driver (written for the GXHT30C on the Arduino
//! Modulino Thermo) is a drop-in replacement for `embedded-sht3x` on a plain
//! Grove SHT31. Both drivers share one I2C0 bus, and each loop reads the same
//! sensor three ways:
//!
//! 1. `embedded-sht3x`: `single_measurement` (`0x2C06`, clock stretching, high repeatability)
//! 2. `gxht30c`: `read` (`0x2400`, no clock stretching, high repeatability, 15 ms wait)
//! 3. `gxht30c`: `read_fast` (`0x2416`, low repeatability, 4 ms wait)
//!
//! It also reads the status register through both drivers and logs the deltas.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Sensor:** Grove SHT31 (0x44) through a Qwiic adapter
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
//! cargo run --example sht31_gxht30c_compare_i2c
//! ```

#![no_std]
#![no_main]

use core::cell::RefCell;

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use embedded_hal_bus::i2c::RefCellDevice;
use embedded_sht3x::{DEFAULT_I2C_ADDRESS, Repeatability, Sht3x, Temperature};
use gxht30c::Gxht30c;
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
    info!("SHT31: embedded-sht3x vs gxht30c comparison");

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
        100.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    // Both drivers take ownership of an I2C handle, so share the bus.
    let bus = RefCell::new(i2c);

    // embedded-sht3x soft-resets the sensor in `new`; gxht30c does not touch it.
    let mut sht3x = match Sht3x::new(RefCellDevice::new(&bus), DEFAULT_I2C_ADDRESS, timer) {
        Ok(s) => s,
        Err(e) => {
            error!("embedded-sht3x init failed: {:?}", Debug2Format(&e));
            loop {
                cortex_m::asm::wfi();
            }
        }
    };
    sht3x.repeatability = Repeatability::High;

    let mut gx = Gxht30c::new(RefCellDevice::new(&bus));

    // Status register through both drivers (same command, 0xF32D).
    match (sht3x.get_status(), gx.status()) {
        (Ok(a), Ok(b)) => {
            info!(
                "Status: embedded-sht3x=0x{:04x} gxht30c=0x{:04x} {}",
                a.bits(),
                b,
                if a.bits() == b { "MATCH" } else { "DIFFERENT" }
            );
        }
        (a, b) => {
            error!(
                "Status read failed: sht3x={:?} gxht30c={:?}",
                Debug2Format(&a),
                Debug2Format(&b)
            );
        }
    }

    loop {
        let a = sht3x.single_measurement();
        let b = gx.read(&mut timer);
        let c = gx.read_fast(&mut timer);

        match (a, b, c) {
            (Ok(a), Ok(b), Ok(c)) => {
                let a_t = a.temperature.celsius().value();
                let a_h = a.relative_humidity.value();
                info!("sht3x   : {} °C {} %RH", Fmt(a_t), Fmt(a_h));
                info!(
                    "gx read : {} °C {} %RH  (delta {} °C {} %RH)",
                    Fmt(b.temperature),
                    Fmt(b.humidity),
                    Fmt(b.temperature - a_t),
                    Fmt(b.humidity - a_h)
                );
                info!(
                    "gx fast : {} °C {} %RH  (delta {} °C {} %RH)",
                    Fmt(c.temperature),
                    Fmt(c.humidity),
                    Fmt(c.temperature - a_t),
                    Fmt(c.humidity - a_h)
                );
            }
            (a, b, c) => {
                error!(
                    "Read failed: sht3x={:?} gx read={:?} gx fast={:?}",
                    Debug2Format(&a.is_ok()),
                    Debug2Format(&b),
                    Debug2Format(&c)
                );
            }
        }

        timer.delay_ms(2000);
    }
}
