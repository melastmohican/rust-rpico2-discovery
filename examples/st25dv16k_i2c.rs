//! # ST25DV16K Dynamic NFC Tag Example
//!
//! Talks to an Adafruit ST25DV16K I2C RFID EEPROM breakout over I2C0. There is no
//! driver crate for this chip, so the example carries a few lines of its own.
//! It does four things:
//!
//! 1. Reads the identity registers (IC reference, UID, memory size, IC revision)
//!    and the Area 1 protection settings from the system configuration area.
//! 2. Dumps the first 64 bytes of user memory and decodes the Type 5 capability
//!    container (CC) and any NDEF URI record found there.
//! 3. Optionally replaces the NDEF record from the I2C side (set `WRITE_NDEF`
//!    to `true`), so a phone tapped on the tag reads a URI of your choice.
//! 4. Watches `EH_CTRL_Dyn` and logs when an RF field (a phone or reader) appears
//!    or goes away.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Tag:** [Adafruit ST25DV16K I2C RFID EEPROM Breakout](https://www.adafruit.com/product/4701)
//!   (STEMMA QT / Qwiic, 16 kbit = 2048 bytes of user memory)
//!
//! ## I2C addresses
//!
//! - `0x53`: user memory, dynamic registers and the fast-transfer mailbox (E2 = 0)
//! - `0x57`: system configuration area (E2 = 1)
//! - `0x2D` also ACKs on the bus and the product page lists it, but the datasheet
//!   does not describe it, so this example does not use it.
//!
//! ## Wiring with Qwiic/STEMMA QT
//!
//! ```text
//!        Tag    -> RPi Pico 2
//! (black)  GND  -> GND
//! (red)    VCC  -> 3.3V
//! (yellow) SCL  -> GPIO5 (Pin 7) (I2C0 SCL)
//! (blue)   SDA  -> GPIO4 (Pin 6) (I2C0 SDA)
//! ```
//!
//! ## Run
//!
//! ```bash
//! cargo run --example st25dv16k_i2c
//! ```
//!
//! ## Notes
//!
//! - Register addresses and defaults come from the ST25DV04K/16K/64K datasheet
//!   (DS10925): factory user memory is all zero, Area 1 covers all of it, and
//!   I2C read and write are open (`I2CSS` = 0) without a password.
//! - A write takes about 5 ms per byte block inside the tag, during which it does not
//!   ACK. `rp235x-hal`'s blocking write does not report NAKs (see the `i2c_scan`
//!   docs) but reads do, so the example polls with a read until the tag answers.
//! - The tag ships with a valid capability container (`E1 40 40 05`) and ST's
//!   default NDEF URI record (`http://www.st.com/st25`). Writing only replaces the
//!   NDEF record at offset 4 and keeps the container. If the first byte is not
//!   `E1`/`E2` (a wiped tag), the example writes ST's shipped container bytes first.
//! - Tap a phone on the tag after a write to confirm it reads the new record.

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

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// Set to `true` to write an NDEF URI record (and the CC file) into user memory.
const WRITE_NDEF: bool = false;
/// URI identifier code for `URI`: `0x01` = `http://www.`, `0x02` = `https://www.`,
/// `0x03` = `http://`, `0x04` = `https://`. ST ships the tag with `0x01` and `st.com/st25`.
const URI_PREFIX: u8 = 0x02;
/// URI written when `WRITE_NDEF` is set, without the prefix selected by `URI_PREFIX`.
const URI: &str = "adafruit.com/product/4701";

/// User memory, dynamic registers and mailbox (E2 = 0).
const ADDR_USER: u8 = 0x53;
/// System configuration area (E2 = 1).
const ADDR_SYSTEM: u8 = 0x57;

// System configuration registers (E2 = 1).
const REG_ENDA1: u16 = 0x0005;
const REG_I2CSS: u16 = 0x000B;
const REG_MEM_SIZE: u16 = 0x0014; // 2 bytes, number of blocks - 1
const REG_BLK_SIZE: u16 = 0x0016;
const REG_IC_REF: u16 = 0x0017;
const REG_UID: u16 = 0x0018; // 8 bytes
const REG_IC_REV: u16 = 0x0020;

// Dynamic registers (E2 = 0).
const REG_EH_CTRL_DYN: u16 = 0x2002;
const EH_FIELD_ON: u8 = 1 << 2;
const EH_VCC_ON: u8 = 1 << 3;

/// Reads `buf.len()` bytes starting at the 16-bit address `reg`.
fn read<I: embedded_hal::i2c::I2c>(
    i2c: &mut I,
    dev: u8,
    reg: u16,
    buf: &mut [u8],
) -> Result<(), I::Error> {
    i2c.write_read(dev, &reg.to_be_bytes(), buf)
}

/// Reads one byte.
fn read_u8<I: embedded_hal::i2c::I2c>(i2c: &mut I, dev: u8, reg: u16) -> Result<u8, I::Error> {
    let mut b = [0u8; 1];
    read(i2c, dev, reg, &mut b)?;
    Ok(b[0])
}

/// Writes `data` (at most 60 bytes) starting at `reg`, then waits for the EEPROM write.
///
/// While the tag programs its EEPROM it does not ACK its address (about 5 ms per byte
/// block, so a 30-byte write takes tens of milliseconds). `rp235x-hal` reads report
/// the NAK, so the example polls with a read until the tag answers.
fn write<I: embedded_hal::i2c::I2c, D: DelayNs>(
    i2c: &mut I,
    delay: &mut D,
    dev: u8,
    reg: u16,
    data: &[u8],
) -> Result<(), I::Error> {
    let mut buf = [0u8; 62];
    buf[..2].copy_from_slice(&reg.to_be_bytes());
    buf[2..2 + data.len()].copy_from_slice(data);
    i2c.write(dev, &buf[..2 + data.len()])?;

    let mut probe = [0u8; 1];
    let mut result = Ok(());
    for _ in 0..200 {
        delay.delay_ms(1);
        result = read(i2c, dev, reg, &mut probe);
        if result.is_ok() {
            break;
        }
    }
    result
}

/// Capability container as shipped by ST: one-byte addressing, version 1.0 read/write, 512 bytes.
const CC_FILE: [u8; 4] = [0xE1, 0x40, 0x40, 0x05];
/// Offset of the NDEF message TLV, right after the 4-byte container.
const NDEF_OFFSET: u16 = 4;

/// Builds an NDEF message TLV holding one URI record. Returns the length used.
fn build_ndef(buf: &mut [u8; 60]) -> usize {
    let uri = URI.as_bytes();
    let payload_len = 1 + uri.len(); // URI identifier code + URI
    let record_len = 4 + payload_len; // flags, type length, payload length, type + payload

    buf[0] = 0x03; // NDEF message TLV
    buf[1] = record_len as u8;
    buf[2] = 0xD1; // MB | ME | SR | TNF = well-known
    buf[3] = 0x01; // type length
    buf[4] = payload_len as u8;
    buf[5] = b'U'; // URI record
    buf[6] = URI_PREFIX;
    buf[7..7 + uri.len()].copy_from_slice(uri);
    buf[7 + uri.len()] = 0xFE; // terminator TLV
    8 + uri.len()
}

/// Logs the CC file and, if present, the first NDEF TLV of `mem`.
fn decode(mem: &[u8]) {
    if mem[0] != 0xE1 && mem[0] != 0xE2 {
        info!(
            "No capability container (first byte 0x{=u8:02x}): tag is blank or not NDEF formatted",
            mem[0]
        );
        return;
    }
    info!(
        "CC file: magic 0x{=u8:02x}, version/access 0x{=u8:02x}, size {} bytes, features 0x{=u8:02x}",
        mem[0],
        mem[1],
        mem[2] as u32 * 8,
        mem[3]
    );
    if mem[4] != 0x03 {
        info!(
            "No NDEF message TLV at offset 4 (found 0x{=u8:02x})",
            mem[4]
        );
        return;
    }
    let len = mem[5] as usize;
    info!("NDEF message: {} bytes", len);
    // Short URI record: flags, type length, payload length, type 'U', code, URI.
    if len >= 5 && 6 + len <= mem.len() && mem[9] == b'U' && 10 + mem[8] as usize <= mem.len() {
        let payload_len = mem[8] as usize; // URI identifier code + URI
        let prefix = match mem[10] {
            0x01 => "http://www.",
            0x02 => "https://www.",
            0x03 => "http://",
            0x04 => "https://",
            _ => "",
        };
        if let Ok(rest) = core::str::from_utf8(&mem[11..10 + payload_len]) {
            info!("URI record: {}{}", prefix, rest);
        }
    }
}

#[hal::entry]
fn main() -> ! {
    info!("ST25DV16K Example for RP2350");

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

    let mut i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        100.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    // 1. Identity and protection settings (system area).
    let mut uid = [0u8; 8];
    let mut mem_size = [0u8; 2];
    let ident = (|| {
        let ic_ref = read_u8(&mut i2c, ADDR_SYSTEM, REG_IC_REF)?;
        read(&mut i2c, ADDR_SYSTEM, REG_UID, &mut uid)?;
        read(&mut i2c, ADDR_SYSTEM, REG_MEM_SIZE, &mut mem_size)?;
        let blk_size = read_u8(&mut i2c, ADDR_SYSTEM, REG_BLK_SIZE)?;
        let ic_rev = read_u8(&mut i2c, ADDR_SYSTEM, REG_IC_REV)?;
        let enda1 = read_u8(&mut i2c, ADDR_SYSTEM, REG_ENDA1)?;
        let i2css = read_u8(&mut i2c, ADDR_SYSTEM, REG_I2CSS)?;
        Ok::<_, hal::i2c::Error>((ic_ref, blk_size, ic_rev, enda1, i2css))
    })();
    match ident {
        Ok((ic_ref, blk_size, ic_rev, enda1, i2css)) => {
            // MEM_SIZE holds (number of blocks - 1); block size is also stored minus one.
            let blocks = u16::from_le_bytes(mem_size) as u32 + 1;
            let block_bytes = blk_size as u32 + 1;
            info!(
                "IC_REF: 0x{=u8:02x} (0x26 = ST25DV16K/64K, 0x24 = ST25DV04K)",
                ic_ref
            );
            info!("IC_REV: 0x{=u8:02x}", ic_rev);
            info!("UID: {=[u8]:02x}", uid);
            info!(
                "User memory: {} blocks x {} bytes = {} bytes",
                blocks,
                block_bytes,
                blocks * block_bytes
            );
            info!(
                "Area 1 end: block 0x{=u8:02x}, I2C protection: 0x{=u8:02x} (0 = read/write open)",
                enda1, i2css
            );
        }
        Err(e) => {
            error!(
                "Failed to read the system area at 0x57: {:?}",
                Debug2Format(&e)
            );
            loop {
                cortex_m::asm::wfi();
            }
        }
    }

    // 2. Optional NDEF write from the I2C side.
    if WRITE_NDEF {
        let mut first = [0u8; 1];
        if read(&mut i2c, ADDR_USER, 0x0000, &mut first).is_ok()
            && first[0] != 0xE1
            && first[0] != 0xE2
        {
            match write(&mut i2c, &mut timer, ADDR_USER, 0x0000, &CC_FILE) {
                Ok(()) => info!("No capability container found, wrote ST's default one"),
                Err(e) => error!("CC write failed: {:?}", Debug2Format(&e)),
            }
        }
        let mut buf = [0u8; 60];
        let n = build_ndef(&mut buf);
        match write(&mut i2c, &mut timer, ADDR_USER, NDEF_OFFSET, &buf[..n]) {
            Ok(()) => info!("Wrote {} bytes of NDEF to user memory offset 4", n),
            Err(e) => error!("NDEF write failed: {:?}", Debug2Format(&e)),
        }
    }

    // 3. Dump and decode the start of user memory.
    let mut mem = [0u8; 64];
    match read(&mut i2c, ADDR_USER, 0x0000, &mut mem) {
        Ok(()) => {
            info!("User memory 0x0000..0x003F: {=[u8]:02x}", mem);
            decode(&mem);
        }
        Err(e) => error!("Failed to read user memory: {:?}", Debug2Format(&e)),
    }

    // 4. Watch for an RF field (tap a phone on the tag).
    info!("Watching for an RF field. Tap a phone or reader on the tag.");
    let mut last: Option<u8> = None;
    let mut busy = false;
    loop {
        match read_u8(&mut i2c, ADDR_USER, REG_EH_CTRL_DYN) {
            Ok(eh) => {
                busy = false;
                let state = eh & (EH_FIELD_ON | EH_VCC_ON);
                if last != Some(state) {
                    info!(
                        "RF field: {}, VCC: {}",
                        if state & EH_FIELD_ON != 0 {
                            "present"
                        } else {
                            "none"
                        },
                        if state & EH_VCC_ON != 0 { "on" } else { "off" }
                    );
                    last = Some(state);
                }
            }
            Err(e) => {
                // The tag stops ACKing I2C while it is busy, for example during an RF access.
                if !busy {
                    warn!("Tag did not ACK (busy?): {:?}", Debug2Format(&e));
                    busy = true;
                }
            }
        }
        timer.delay_ms(10);
    }
}
