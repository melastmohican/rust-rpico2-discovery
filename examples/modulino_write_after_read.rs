//! # Write after read bench
//!
//! For each Modulino with a read-back (Knob, LatchRelay, LED matrix, Motors) this does
//! read, write, wait, read back, 40 times, and counts how many writes landed. Three variants per
//! module: the write follows the read at once, after a 300 us pause, and as three writes in a
//! row (the fix `distance.rs` and `light.rs` use). Also runs `Knob::new` and `set_value(50)` to
//! see whether `bug_on_set` was set wrongly. Wiring as in `modulino_knob_i2c` (Qwiic, I2C0).
//!
//! ```bash
//! cargo run --release --example modulino_write_after_read
//! ```

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use defmt::*;
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use hal::block::ImageDef;
use hal::fugit::RateExtU32;
use hal::{
    I2C, Sio, Timer, Watchdog,
    clocks::init_clocks_and_plls,
    gpio::{FunctionI2C, Pin},
    pac,
};
use rp235x_hal as hal;

use modulino::{Knob, LatchRelay, LedMatrix, Motors};

#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

const N: usize = 40;

/// One module under test.
struct Case {
    name: &'static str,
    addr: u8,
    read_len: usize,
    settle_ms: u32,
    /// Payload for trial `i`, given the bytes just read; returns (bytes, length).
    payload: fn(usize, &[u8]) -> ([u8; 48], usize),
    /// Did the write of trial `i` land, judging by the bytes read afterwards?
    landed: fn(usize, &[u8]) -> bool,
}

fn knob_payload(i: usize, _r: &[u8]) -> ([u8; 48], usize) {
    let v = (200 + i as i16).to_le_bytes();
    let mut p = [0u8; 48];
    p[0] = v[0];
    p[1] = v[1];
    (p, 4)
}
fn knob_landed(i: usize, r: &[u8]) -> bool {
    let v = i16::from_le_bytes([r[1], r[2]]);
    let t = 200 + i as i16;
    v == t || v == -t
}

fn relay_payload(i: usize, _r: &[u8]) -> ([u8; 48], usize) {
    let mut p = [0u8; 48];
    p[0] = (i % 2) as u8;
    (p, 3)
}
fn relay_landed(i: usize, r: &[u8]) -> bool {
    if r[1] == 0 && r[2] == 0 {
        return false; // unknown state
    }
    let on = r[1] != 1;
    on == (i % 2 == 1)
}

fn matrix_payload(i: usize, r: &[u8]) -> ([u8; 48], usize) {
    let mut p = [0u8; 48];
    let len = if &r[1..4] == b"GS4" { 48 } else { 12 };
    p[0..3].copy_from_slice(if i.is_multiple_of(2) { b"GS4" } else { b"MON" });
    (p, len)
}
fn matrix_landed(i: usize, r: &[u8]) -> bool {
    let want: &[u8; 3] = if i.is_multiple_of(2) { b"GS4" } else { b"MON" };
    &r[1..4] == want
}

fn motors_payload(i: usize, _r: &[u8]) -> ([u8; 48], usize) {
    let mut p = [0u8; 48];
    p[0] = b'X';
    p[1] = (i % 2) as u8;
    (p, 8)
}
fn motors_landed(i: usize, r: &[u8]) -> bool {
    ((r[5] & 0x08) != 0) == (i % 2 == 1)
}

fn run<I: I2c, D: DelayNs>(i2c: &mut I, delay: &mut D, c: &Case, gap_us: u32, repeats: usize) {
    let mut buf = [0u8; 8];
    let mut ok = 0usize;
    let mut errors = 0usize;
    for i in 0..=N {
        if i2c.read(c.addr, &mut buf[..c.read_len]).is_err() {
            errors += 1;
        }
        if i > 0 && (c.landed)(i - 1, &buf[..c.read_len]) {
            ok += 1;
        }
        if i == N {
            break;
        }
        delay.delay_us(gap_us);
        let (p, len) = (c.payload)(i, &buf[..c.read_len]);
        for _ in 0..repeats {
            if i2c.write(c.addr, &p[..len]).is_err() {
                errors += 1;
            }
        }
        delay.delay_ms(c.settle_ms);
    }
    info!(
        "WAR {} gap={}us writes={} landed {}/{} bus_errors={}",
        c.name, gap_us, repeats, ok, N, errors
    );
}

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
    let mut i2c = I2C::i2c0(
        pac.I2C0,
        sda_pin,
        scl_pin,
        100_u32.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    let knob = Knob::discover(&mut i2c).ok();
    let relay = LatchRelay::discover(&mut i2c).ok();
    let matrix = LedMatrix::discover(&mut i2c).ok();
    let motors = Motors::discover(&mut i2c).ok();
    info!(
        "WAR found knob={} relay={} matrix={} motors={}",
        knob, relay, matrix, motors
    );

    // Does Knob::new set `bug_on_set` wrongly? Driver set_value(50), then read the raw value:
    // 50 means the driver wrote 50 (no bug detected), -50 means it negated (bug_on_set true).
    if let Some(addr) = knob {
        match Knob::new_with_address(i2c, addr) {
            Ok(mut k) => {
                let _ = k.set_value(50);
                timer.delay_ms(20);
                i2c = k.release();
                let mut b = [0u8; 4];
                let _ = i2c.read(addr, &mut b);
                info!(
                    "WAR knob driver: new + set_value(50), device holds {}",
                    i16::from_le_bytes([b[1], b[2]])
                );
            }
            Err(_) => {
                error!("WAR Knob::new failed");
                loop {
                    timer.delay_ms(1000);
                }
            }
        }
    }

    let mut cases: [Option<Case>; 4] = [None, None, None, None];
    if let Some(addr) = knob {
        cases[0] = Some(Case {
            name: "knob",
            addr,
            read_len: 4,
            settle_ms: 10,
            payload: knob_payload,
            landed: knob_landed,
        });
    }
    if let Some(addr) = relay {
        cases[1] = Some(Case {
            name: "latch_relay",
            addr,
            read_len: 4,
            settle_ms: 500,
            payload: relay_payload,
            landed: relay_landed,
        });
    }
    if let Some(addr) = matrix {
        cases[2] = Some(Case {
            name: "led_matrix",
            addr,
            read_len: 4,
            settle_ms: 20,
            payload: matrix_payload,
            landed: matrix_landed,
        });
    }
    if let Some(addr) = motors {
        cases[3] = Some(Case {
            name: "motors",
            addr,
            read_len: 6,
            settle_ms: 20,
            payload: motors_payload,
            landed: motors_landed,
        });
    }

    for c in cases.iter().flatten() {
        run(&mut i2c, &mut timer, c, 0, 1);
        run(&mut i2c, &mut timer, c, 300, 1);
        // A repeated mode-switch write wedges the LED matrix (the second 12-byte write reaches a
        // device that already switched to 48-byte frames; bench 24 Dec 2026), so it only gets
        // the two single-write variants.
        if c.name != "led_matrix" {
            run(&mut i2c, &mut timer, c, 0, 3);
        }
    }
    // Leave things quiet: relay off, motors HFS off.
    if let Some(a) = relay {
        let _ = i2c.write(a, &[0, 0, 0]);
    }
    if let Some(a) = motors {
        let _ = i2c.write(a, &[b'X', 0, 0, 0, 0, 0, 0, 0]);
    }
    info!("WAR DONE");
    loop {
        timer.delay_ms(1000);
    }
}
