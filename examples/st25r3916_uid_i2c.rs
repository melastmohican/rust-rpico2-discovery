//! # ST25R3916 NFC Reader: Card UID over I2C
//!
//! Checks the chip identity, then polls an ISO14443A card/tag (NTAG, Mifare, DESFire, ...)
//! and prints its UID, ATQA and SAK, using the `st25r3916` driver crate.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** M5Stack NFC Universal Unit (ST25R3916) on its Qwiic/Grove cable
//! - **I2C Address:** 0x50
//!
//! ## Wiring with Qwiic
//!
//! ```text
//!        Module -> RPi Pico 2
//! (black)  GND  -> GND
//! (red)    VCC  -> 3.3V
//! (yellow) SCL  -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA  -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! The unit has no IRQ line connected; the driver polls the chip's interrupt registers.
//! Hold the card flat against the antenna.
//!
//! ## Run
//!
//! ```bash
//! cargo run --example st25r3916_uid_i2c
//! ```

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use hal::I2C;
use hal::Sio;
use hal::Timer;
use hal::Watchdog;
use hal::clocks::init_clocks_and_plls;
use hal::fugit::RateExtU32;
use hal::gpio::{FunctionI2C, Pin};
use hal::pac;
use rp235x_hal as hal;

use hal::block::ImageDef;
use st25r3916::{DEFAULT_I2C_ADDRESS, Error, I2cInterface, St25r3916};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

#[hal::entry]
fn main() -> ! {
    info!("ST25R3916 UID Example for RP2350");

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

    let mut delay = Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // Bus recovery. The chip can be left holding SDA low (for example after the Pico was reset
    // in the middle of a transfer), and the first I2C transfer then blocks forever. Clock SCL
    // up to 9 times until the chip releases SDA, then send a manual STOP.
    let mut sda_raw = pins.gpio4.into_pull_up_input();
    let mut scl_raw = pins.gpio5.into_pull_up_input();
    if !sda_raw.is_high().unwrap_or(true) {
        warn!("SDA stuck low, clocking SCL to free the bus");
        let mut scl_out = scl_raw.into_push_pull_output();
        for _ in 0..9 {
            let _ = scl_out.set_low();
            delay.delay_us(5);
            let _ = scl_out.set_high();
            delay.delay_us(5);
        }
        scl_raw = scl_out.into_pull_up_input();
    }
    let mut scl_out = scl_raw.into_push_pull_output();
    let mut sda_out = sda_raw.into_push_pull_output();
    let _ = scl_out.set_low();
    delay.delay_us(5);
    let _ = sda_out.set_low();
    delay.delay_us(5);
    let _ = scl_out.set_high();
    delay.delay_us(5);
    let _ = sda_out.set_high();
    delay.delay_us(5);

    // Configure I2C0 pins
    let sda_pin: Pin<_, FunctionI2C, _> = sda_out.into_pull_up_input().reconfigure();
    let scl_pin: Pin<_, FunctionI2C, _> = scl_out.into_pull_up_input().reconfigure();

    let i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        400.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    let mut nfc = St25r3916::new(I2cInterface::new(i2c, DEFAULT_I2C_ADDRESS), delay);

    // Let the module finish its power-up before the first command
    delay.delay_ms(100);

    // The chip can still be busy right after the Pico was reset in the middle of a transfer
    // and NACK its address once or twice, so try a few times before giving up
    let mut result = nfc.init();
    for _ in 0..4 {
        if result.is_ok() {
            break;
        }
        delay.delay_ms(200);
        result = nfc.init();
    }
    match result {
        Ok(id) => info!(
            "ST25R3916 present: type=0x{=u8:02x} revision={}",
            id.ic_type, id.revision
        ),
        Err(e) => {
            error!(
                "No ST25R3916 found (check the Qwiic cable): {}",
                defmt::Debug2Format(&e)
            );
            loop {
                cortex_m::asm::wfi();
            }
        }
    }

    info!("Waiting for a card... hold it against the antenna");

    let mut last_uid = [0u8; 10];
    let mut last_len = 0usize;

    loop {
        // One session per poll: the field is on for the select and off again afterwards, which
        // power-cycles the card, so a card that was put back on the antenna is seen again
        match nfc.session(|n| n.select_card()) {
            Ok(card) => {
                let uid = card.uid();
                // Report each card once, not on every poll while it stays in the field
                if uid.len() != last_len || uid != &last_uid[..last_len] {
                    info!(
                        "Card: UID {=[u8]:02x} ({} bytes), ATQA 0x{=u16:04x}, SAK 0x{=u8:02x}",
                        uid,
                        uid.len() as u32,
                        card.atqa_u16(),
                        card.sak
                    );
                    last_uid[..uid.len()].copy_from_slice(uid);
                    last_len = uid.len();
                }
            }
            // No card in the field is the normal case, not an error
            Err(Error::Timeout) => {
                if last_len != 0 {
                    info!("Card removed");
                }
                last_len = 0;
            }
            Err(e) => {
                warn!("Select failed: {}", defmt::Debug2Format(&e));
                last_len = 0;
            }
        }

        delay.delay_ms(250);
    }
}
