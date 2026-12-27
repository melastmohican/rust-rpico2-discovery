//! # Movement init diagnostic (write after read)
//!
//! Reads distance from the Arduino Modulino Distance module (VL53L4CD) over I2C.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** Arduino Modulino Distance (VL53L4CD)
//!
//! ## Wiring with Qwiic/STEMMA QT
//!
//! Simply connect the Qwiic/STEMMA QT cable between the board and the Modulino Distance.
//! The cable provides:
//! ```
//!      Modulino Distance -> RPi Pico 2
//! (black)  GND -> GND
//! (red)    VCC -> 3.3V
//! (yellow) SCL -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! ## Run
//!
//! ```bash
//! cargo run --example modulino_movement_diag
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
use embedded_hal::i2c::I2c;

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
    let addr = 0x6Au8;
    let mut b = [0u8; 1];
    let regs: [(u8, u8); 4] = [(0x11, 0x4C), (0x10, 0x4A), (0x16, 0x01), (0x17, 0x09)];
    // CTRL7_G target is 0x00 in the driver; use 0x01 here only so a lost write is visible after clearing to 0.
    const N: usize = 30;
    let mut ok = [0u32; 3];
    for _ in 0..N {
        for (variant, landed) in ok.iter_mut().enumerate() {
            // Clear slowly.
            for (reg, _) in regs {
                delay_timer.delay_ms(1);
                let _ = i2c.write(addr, &[reg, 0x00]);
            }
            delay_timer.delay_ms(5);
            let _ = i2c.write_read(addr, &[0x0F], &mut b); // WHO_AM_I read, like the driver
            match variant {
                0 => {
                    // driver today: write, read back, per register (3 attempts)
                    for (reg, val) in regs {
                        for _ in 0..3 {
                            let _ = i2c.write(addr, &[reg, val]);
                            let _ = i2c.write_read(addr, &[reg], &mut b);
                            if b[0] == val {
                                break;
                            }
                        }
                    }
                }
                1 => {
                    // all four writes back to back, then read back all four
                    for (reg, val) in regs {
                        let _ = i2c.write(addr, &[reg, val]);
                    }
                }
                _ => {
                    // every register written twice back to back, then read back
                    for (reg, val) in regs {
                        let _ = i2c.write(addr, &[reg, val]);
                        let _ = i2c.write(addr, &[reg, val]);
                    }
                }
            }
            // Check all four (slowly, so the check itself cannot disturb anything).
            let mut all = true;
            for (reg, val) in regs {
                delay_timer.delay_ms(1);
                let _ = i2c.write_read(addr, &[reg], &mut b);
                if b[0] != val {
                    all = false;
                }
            }
            if all {
                *landed += 1;
            }
        }
    }
    info!(
        "of {} runs, all four registers landed: driver-today {}, back-to-back {}, double-write {}",
        N, ok[0], ok[1], ok[2]
    );
    loop {
        delay_timer.delay_ms(1000);
    }
}
