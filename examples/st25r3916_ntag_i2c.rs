//! # ST25R3916 NFC Reader: NTAG over I2C
//!
//! Identifies an NTAG21x, dumps its memory, decodes the NDEF records and can write a URI
//! record. Also runs the read-only NTAG identification commands `GET_VERSION`, `READ_SIG`
//! and `READ_CNT`. Uses the `st25r3916` driver crate.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** M5Stack NFC Universal Unit (ST25R3916) on its Qwiic/Grove cable
//! - **Tag:** NTAG213, NTAG215 or NTAG216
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
//! Hold the tag flat against the antenna. Set `WRITE_URI` to `true` to write a URI record
//! (this overwrites the NDEF message on the tag). Writes go through the crate's page guard,
//! which refuses the UID, lock and configuration pages, and are read back to verify.
//!
//! ## Run
//!
//! ```bash
//! cargo run --example st25r3916_ntag_i2c --release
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

use core::fmt::Write;
use hal::block::ImageDef;
use st25r3916::ndef;
use st25r3916::type2::ntag215;
use st25r3916::{DEFAULT_I2C_ADDRESS, Error, I2cInterface, Interface, St25r3916};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// Set to `true` to write a URI record to the tag. Overwrites the existing NDEF message.
const WRITE_URI: bool = false;

/// URI written when `WRITE_URI` is set
const URI: &str = "https://www.rust-lang.org";

/// First user-memory page of an NTAG
const FIRST_USER_PAGE: u8 = ntag215::USER_FIRST;

/// Small text buffer for the NDEF record description
struct Buf {
    bytes: [u8; 160],
    len: usize,
}

impl Write for Buf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len + s.len();
        if end > self.bytes.len() {
            return Err(core::fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// Tag name from the capability container size byte (page 3, byte 2 = size / 8).
fn ntag_name(cc_size: u8) -> &'static str {
    match cc_size {
        0x12 => "NTAG213 (144 bytes)",
        0x3E => "NTAG215 (496 bytes)",
        0x6D => "NTAG216 (872 bytes)",
        _ => "unknown NTAG size",
    }
}

/// Writes the URI record, then dumps memory and decodes NDEF. Runs inside the select session.
fn handle_ntag<I: Interface, D: embedded_hal::delay::DelayNs>(n: &mut St25r3916<I, D>) {
    // Page 3 is the capability container: E1 <version> <size/8> <access>
    let Ok(first) = n.t2_read(0) else {
        warn!("Could not read the tag header");
        return;
    };
    let cc = &first[12..16];
    if cc[0] != 0xE1 {
        warn!(
            "Capability container 0x{=u8:02x} is not 0xE1: tag is blank or not NDEF-formatted",
            cc[0]
        );
    }
    info!("Type: {}", ntag_name(cc[2]));
    let user_pages = (cc[2] as u16 * 8 / 4) as u8;

    if WRITE_URI {
        let Ok(rec) = ndef::uri_record(URI) else {
            warn!("URI too long");
            return;
        };
        let Ok(msg) = ndef::encode_message::<96>(&[rec]) else {
            warn!("NDEF message too long");
            return;
        };
        let Ok(tlv) = ndef::wrap_tlv::<112>(&msg) else {
            warn!("NDEF TLV too long");
            return;
        };
        info!("Writing URI {}", URI);
        for (i, chunk) in tlv.chunks(4).enumerate() {
            let mut page = [0u8; 4];
            page[..chunk.len()].copy_from_slice(chunk);
            let p = FIRST_USER_PAGE + i as u8;
            if let Err(e) = n.t2_write_checked(p, page, false, true) {
                warn!("Write of page {=u8} failed: {}", p, defmt::Debug2Format(&e));
                warn!("Giving up, the NDEF message on the tag is incomplete");
                return;
            }
        }
        info!("Write done, reading back");
    }

    // Dump header pages 0-3, then the user area. NTAG reads return 4 pages at a time.
    let mut user = [0u8; 128];
    let last_page = FIRST_USER_PAGE + user_pages;
    let mut page = 0u8;
    while page < last_page {
        let Ok(data) = n.t2_read(page) else {
            warn!("Read of page {=u8} failed", page);
            return;
        };
        for (i, p) in data.chunks(4).enumerate() {
            let num = page + i as u8;
            if num < last_page {
                info!("page {=u8:02}: {=[u8]:02x}", num, p);
            }
        }
        if page >= FIRST_USER_PAGE {
            let off = ((page - FIRST_USER_PAGE) as usize) * 4;
            if off < user.len() {
                let len = (user.len() - off).min(16);
                user[off..off + len].copy_from_slice(&data[..len]);
            }
        }
        page += 4;
    }

    match ndef::find_message(&user).map(ndef::decode_message) {
        None => info!("NDEF: no message on the tag"),
        Some(Err(_)) => info!("NDEF: message could not be decoded"),
        Some(Ok(records)) => {
            for r in records.iter() {
                let mut buf = Buf {
                    bytes: [0; 160],
                    len: 0,
                };
                r.describe(&mut buf);
                info!(
                    "NDEF {}",
                    core::str::from_utf8(&buf.bytes[..buf.len]).unwrap_or("?")
                );
            }
        }
    }
}

/// `GET_VERSION`, `READ_SIG` and `READ_CNT`, each in a session of its own because a tag that
/// refuses one command (4-bit NAK) is left unresponsive until the field is cycled.
fn identify<I: Interface, D: embedded_hal::delay::DelayNs>(nfc: &mut St25r3916<I, D>) {
    match nfc.session(|n| {
        n.select_card()?;
        n.ntag_version()
    }) {
        Ok(v) => info!(
            "Version: {=[u8]:02x} ({})",
            v,
            st25r3916::type2::ntag_type(&v)
        ),
        Err(e) => warn!("GET_VERSION: {}", defmt::Debug2Format(&e)),
    }
    match nfc.session(|n| {
        n.select_card()?;
        n.ntag_signature()
    }) {
        Ok(s) => info!("Signature: {=[u8]:02x}", s),
        Err(e) => warn!("READ_SIG: {}", defmt::Debug2Format(&e)),
    }
    match nfc.session(|n| {
        n.select_card()?;
        n.ntag_counter()
    }) {
        Ok(c) => info!("Counter: {}", c),
        Err(Error::Timeout) | Err(Error::Frame) => info!("Counter: not readable (NAK)"),
        Err(e) => warn!("READ_CNT: {}", defmt::Debug2Format(&e)),
    }
}

#[hal::entry]
fn main() -> ! {
    info!("ST25R3916 NTAG Example for RP2350");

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

    info!("Waiting for an NTAG... hold it against the antenna");

    let mut last_uid = [0u8; 10];
    let mut last_len = 0usize;

    loop {
        // One session per poll; the dump runs in the same session as the select
        let result = nfc.session(|n| {
            let card = n.select_card()?;
            let new = card.uid() != &last_uid[..last_len];
            if new {
                info!(
                    "Card: UID {=[u8]:02x} ({} bytes), ATQA 0x{=u16:04x}, SAK 0x{=u8:02x}",
                    card.uid(),
                    card.uid().len() as u32,
                    card.atqa_u16(),
                    card.sak
                );
                if card.sak == 0x00 {
                    handle_ntag(n);
                } else {
                    info!("Not a Type 2 tag (SAK 0x{=u8:02x}), skipping", card.sak);
                }
            }
            Ok((card, new))
        });
        match result {
            Ok((card, new)) => {
                let uid = card.uid();
                last_uid[..uid.len()].copy_from_slice(uid);
                last_len = uid.len();
                if new && card.sak == 0x00 {
                    identify(&mut nfc);
                }
            }
            // No tag in the field is the normal case, not an error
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

        delay.delay_ms(400);
    }
}
