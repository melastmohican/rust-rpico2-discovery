//! # ST25R3916 NFC Tag Emulation over I2C
//!
//! The ST25R3916 pretends to be an NFC Forum Type 4 tag holding one NDEF URI record. A phone
//! that reads it opens `https://www.rust-lang.org`, and a phone can also write a new NDEF
//! message to it. The chip answers REQA and anticollision by itself; the firmware answers
//! everything after that within about 5 ms. Uses the `st25r3916` driver crate.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** M5Stack NFC Universal Unit (ST25R3916) on its Qwiic/Grove cable
//! - **Reader:** an NFC phone with an NDEF reader app (for example NFC Tools on iPhone)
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
//! ## Run
//!
//! ```bash
//! cargo run --example st25r3916_emulate_ndef_i2c --release
//! ```
//!
//! Open the reader app first, then hold the phone against the antenna. On an iPhone the
//! Wallet prompt can open instead of the app when a reader field is on, so start the scan
//! from NFC Tools (Read) or the Control Center NFC tag reader before you bring the phone
//! close. Every 30 s the example stops, prints what the reader did, and starts again.
//!
//! Position matters: the unit's antenna is small and an iPhone can need several seconds of
//! slow wiggling (reader antenna near the top back of the phone) before it is sensed.
//!
//! Nothing is logged while a reader is talking, because a reader gives a tag about 5 ms to
//! answer; events go into the listener's ring buffer and are printed after each round.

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
use heapless::String;
use st25r3916::emu::apps::{NDEF_FILE_SIZE, Type4NdefApp};
use st25r3916::emu::chip::Clock;
use st25r3916::emu::isodep::IsoDepTarget;
use st25r3916::emu::listener::Listener;
use st25r3916::{DEFAULT_I2C_ADDRESS, I2cInterface, St25r3916};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// UID the emulated tag presents (7 bytes, NXP-style first byte 0x04)
const UID: [u8; 7] = [0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
/// ATQA 0x0044 (7-byte UID) and SAK 0x20 (ISO 14443-4: the reader sends RATS)
const ATQA: u16 = 0x0044;
const SAK: u8 = 0x20;

/// How long each emulation round lasts
const ROUND_SECONDS: u32 = 30;

/// NDEF message served to readers: one URI record, `https://www.` + `rust-lang.org`
const NDEF_MESSAGE: [u8; 18] = [
    0xD1, 0x01, 0x0E, b'U', 0x02, b'r', b'u', b's', b't', b'-', b'l', b'a', b'n', b'g', b'.', b'o',
    b'r', b'g',
];

/// Microsecond clock for the listener's event log
struct HalClock(Timer<hal::timer::CopyableTimer0>);

impl Clock for HalClock {
    fn now_us(&mut self) -> u32 {
        self.0.get_counter().ticks() as u32
    }
}

/// Logs a short NDEF message (one short well-known record) as text.
fn log_message(msg: &[u8]) {
    if msg.len() >= 5 && msg[0] & 0x10 != 0 && msg[1] == 1 {
        let plen = msg[2] as usize;
        if let Some(payload) = msg.get(4..4 + plen)
            && msg[3] == b'U'
            && !payload.is_empty()
        {
            let prefix = match payload[0] {
                0x01 => "http://www.",
                0x02 => "https://www.",
                0x03 => "http://",
                0x04 => "https://",
                _ => "",
            };
            info!(
                "NDEF URI: {}{}",
                prefix,
                core::str::from_utf8(&payload[1..]).unwrap_or("?")
            );
            return;
        }
        if let Some(payload) = msg.get(4..4 + plen)
            && msg[3] == b'T'
            && !payload.is_empty()
        {
            let lang = (payload[0] & 0x3F) as usize;
            if let Some(text) = payload.get(1 + lang..) {
                info!("NDEF text: {}", core::str::from_utf8(text).unwrap_or("?"));
                return;
            }
        }
    }
    info!("NDEF message: {=[u8]:02x}", msg);
}

#[hal::entry]
fn main() -> ! {
    info!("ST25R3916 NDEF tag emulation for RP2350");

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
    let clock_timer = delay;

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

    let mut clock = HalClock(clock_timer);
    let mut listener = Listener::new();
    let mut app = Type4NdefApp::new();
    app.set_message(&NDEF_MESSAGE);
    let mut target = IsoDepTarget::new(app);

    loop {
        info!(
            "Emulating a Type 4 tag, UID 04112233445566, for {} s: hold the phone to the unit",
            ROUND_SECONDS
        );
        match nfc.listen_start(&mut listener, &mut target, &mut clock, &UID, ATQA, SAK) {
            Ok(true) => {}
            _ => {
                warn!("Chip error, trying again");
                let _ = nfc.listen_stop(&mut clock);
                delay.delay_ms(1000);
                continue;
            }
        }
        // Poll back to back: no logging and no sleeping while a reader is talking
        let t0 = clock.now_us();
        while clock.now_us().wrapping_sub(t0) < ROUND_SECONDS * 1_000_000 {
            nfc.listen_poll(&mut listener, &mut target, &mut clock);
        }
        if nfc.listen_stop(&mut clock).is_err() {
            warn!("Chip error while stopping");
        }

        // Print the event log, then the totals
        if listener.log_dropped() > 0 {
            info!("({} older events dropped)", listener.log_dropped() as u32);
        }
        for i in 0..listener.log_len() {
            let mut line: String<128> = String::new();
            listener.log_line(i, &mut line);
            info!("{}", line.as_str());
        }
        info!(
            "fields seen: {}, frames answered: {}, NDEF file updates: {}",
            listener.field_count(),
            listener.frame_count(),
            target.app.update_count() as u32
        );

        // What the NDEF file holds now (a phone may have written to it)
        let f = target.app.ndef_file();
        let nlen = (f[0] as usize) << 8 | f[1] as usize;
        if nlen == 0 || nlen > NDEF_FILE_SIZE - 2 {
            info!("no NDEF message");
        } else {
            log_message(&f[2..2 + nlen]);
        }
    }
}
