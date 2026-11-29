//! # ST25R3916 NFC Reader: Mifare Classic Dump over I2C
//!
//! Detects a Mifare Classic card, finds a working key for every sector from a list of
//! well-known default keys, and dumps the readable blocks. Read-only: nothing is written.
//!
//! ## Hardware
//!
//! - **Board:** Raspberry Pi Pico 2
//! - **Module:** M5Stack NFC Universal Unit (ST25R3916) on its Qwiic/Grove cable
//! - **Card:** Mifare Classic 1K (SAK 0x08) or Mini (SAK 0x09). 4K cards (SAK 0x18) are
//!   dumped up to sector 15 only.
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
//! Hold the card flat against the antenna. The unit has no IRQ line connected; the driver
//! polls the chip's interrupt registers.
//!
//! ## Run
//!
//! ```bash
//! cargo run --example st25r3916_mifare_classic_i2c --release
//! ```
//!
//! ## How it works
//!
//! The ST25R3916 has no Crypto1 engine: the datasheet's "low level modes to implement
//! MIFARE Classic compliant protocols" are a raw bit framer, and the cipher has to run on
//! the host. The `st25r3916` crate has no Mifare Classic API either, so this example
//! carries a small Crypto1 implementation, builds the `0x60` authenticate and `0x30` read
//! frames by hand, and drives the chip's send/receive itself.
//!
//! - **Authentication:** the frame on the air is `0x60, block` plus CRC_A, not the 12-byte
//!   `command, block, key, UID` form of the PN532/RC522 host APIs. Those chips keep the key
//!   and run Crypto1 themselves; the card has its own key and knows its UID. Sending the
//!   12-byte form makes the card ignore the frame.
//! - **Encrypted frames:** Mifare Classic encrypts the parity bits as well as the data, so
//!   every frame after the plain authentication command carries reader-supplied parity:
//!   each byte and its keystream-encrypted parity bit are packed into the chip's 9-bit
//!   FIFO stream with `no_tx_par` set. Reception stays in the chip's normal 8-bit framing,
//!   where the parity bits are checked and stripped; the parity (and CRC) errors an
//!   encrypted frame produces are expected and ignored, and the decrypted CRC decides.
//! - **Retries:** this board's receiver misses an occasional response, so a block that does
//!   not answer is retried once after cycling the field and authenticating again.
//!
//! The reader nonce is a constant, which is fine for a normal (non-nested) authentication.
//!
//! The sector trailer (last block of each sector) is shown as read from the card: key A
//! always reads back as zeros, and key B is readable only if the access bits allow it.
//!
//! ## Troubleshooting
//!
//! - **The module keeps its state across Pico resets.** After an interrupted run, power-cycle
//!   the module (unplug the Qwiic cable) before judging a result.
//! - **First I2C read hangs.** The chip is holding SDA low. The example clocks SCL up to
//!   9 times at startup to release it and logs `SDA stuck low` when it had to.
//! - **`no default key`.** The sector uses a custom key. Add it to `KEYS`.
//! - **`Card lost` mid-dump.** The card was moved out of the field; present it again.
//! - **`<read failed>` for every block.** The card is at the edge of the field. Hold it flat
//!   against the antenna; the receiver of this crate is less forgiving than ST's RFAL.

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
use st25r3916::{Card, DEFAULT_I2C_ADDRESS, Error, I2cInterface, Interface, St25r3916, crc_a};

/// Tell the Boot ROM about our application
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = hal::block::ImageDef::secure_exe();

/// Well-known default keys, tried in order for every sector.
const KEYS: [[u8; 6]; 8] = [
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF], // factory default
    [0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5], // MAD key A
    [0xD3, 0xF7, 0xD3, 0xF7, 0xD3, 0xF7], // NDEF key A
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    [0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5],
    [0x4D, 0x3A, 0x99, 0xC3, 0x51, 0xDD],
    [0x1A, 0x98, 0x2C, 0x7E, 0x45, 0x9A],
    [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF],
];

/// Mifare Classic command bytes
const MF_AUTH_KEY_A: u8 = 0x60;
const MF_READ: u8 = 0x30;

/// Reader nonce. Any value works for a normal (non-nested) authentication.
const NR: [u8; 4] = [0x12, 0x34, 0x56, 0x78];

// Direct commands and registers the raw path writes itself.
const CMD_STOP: u8 = 0xC2;
const CMD_TX_WITHOUT_CRC: u8 = 0xC5;
const CMD_RESET_RX_GAIN: u8 = 0xD5;
const CMD_STOP_NRT: u8 = 0xE8;
const REG_AUX: u8 = 0x0A;
const REG_ISO14443A: u8 = 0x05;
const REG_TIMER_EMV: u8 = 0x12;
const REG_NRT1: u8 = 0x10;
const REG_NRT2: u8 = 0x11;
const REG_NUM_TX1: u8 = 0x22;
const REG_NUM_TX2: u8 = 0x23;
const REG_FIFO_STATUS1: u8 = 0x1E;
const REG_RX_CONF2: u8 = 0x0C;
const REG_CORR_CONF1: u8 = 0x40 + 0x0C;

/// `AUX` bit 7: the received CRC is not checked (and left in the FIFO).
const AUX_NO_CRC_RX: u8 = 0x80;

// Interrupts, packed as main | timer << 8 | error << 16 by the driver.
const IRQ_RXE: u32 = 1 << 4;
const IRQ_NRE: u32 = 1 << (8 + 6);
const IRQ_ERR1: u32 = 1 << (16 + 4);

// ---- Crypto1 ---------------------------------------------------------------------------

/// Crypto1 feedback taps of the odd and even halves of the 48-bit LFSR.
const LF_POLY_ODD: u32 = 0x29CE5C;
const LF_POLY_EVEN: u32 = 0x870804;

/// The 20-bit output filter of Crypto1, from Nohl and Plötz,
/// "Reverse-Engineering a Cryptographic RFID Tag" (USENIX Security 2008).
fn filter(x: u32) -> u8 {
    let f = ((0xf22c0u32 >> (x & 0xf)) & 16)
        | ((0x6c9c0u32 >> ((x >> 4) & 0xf)) & 8)
        | ((0x3c8b0u32 >> ((x >> 8) & 0xf)) & 4)
        | ((0x1e458u32 >> ((x >> 12) & 0xf)) & 2)
        | ((0x0d938u32 >> ((x >> 16) & 0xf)) & 1);
    ((0xec57e80au32 >> f) & 1) as u8
}

/// The Crypto1 stream cipher of Mifare Classic, as sent with every authenticated frame.
///
/// One clock produces one keystream bit. Mifare Classic clocks the cipher 8 times per
/// byte and takes the next filter output as the byte's parity keystream bit, without
/// clocking for the parity bit itself (see the authentication in `mf1.c` and the
/// Proxmark3 tag emulation), hence `parity` does not advance the state.
struct Crypto1 {
    odd: u32,
    even: u32,
}

impl Crypto1 {
    /// Loads a 6-byte key into the LFSR.
    fn new(key: &[u8; 6]) -> Self {
        let mut k = 0u64;
        for &b in key {
            k = (k << 8) | b as u64;
        }
        let mut cs = Self { odd: 0, even: 0 };
        for i in (1u32..48).rev().step_by(2) {
            cs.odd = (cs.odd << 1) | ((k >> ((i - 1) ^ 7)) & 1) as u32;
            cs.even = (cs.even << 1) | ((k >> (i ^ 7)) & 1) as u32;
        }
        cs
    }

    /// Clocks one bit and returns the keystream bit. With `encrypt` the bit fed back is
    /// the ciphertext bit, otherwise it is plaintext being loaded into the cipher.
    fn bit(&mut self, input: u8, encrypt: bool) -> u8 {
        let ret = filter(self.odd);
        let mut feedin = (ret & encrypt as u8) as u32;
        feedin ^= (input & 1) as u32;
        feedin ^= LF_POLY_ODD & self.odd;
        feedin ^= LF_POLY_EVEN & self.even;
        self.even = (self.even << 1) | (feedin.count_ones() & 1);
        core::mem::swap(&mut self.odd, &mut self.even);
        ret
    }

    /// Clocks eight times, least significant bit first, and returns the keystream byte.
    fn byte(&mut self, input: u8, encrypt: bool) -> u8 {
        let mut ret = 0u8;
        for i in 0..8 {
            ret |= self.bit((input >> i) & 1, encrypt) << i;
        }
        ret
    }

    /// Clocks 32 times, most significant byte first, and returns the keystream word.
    fn word(&mut self, input: u32, encrypt: bool) -> u32 {
        let mut ret = 0u32;
        for n in 0..32 {
            let p = n ^ 24;
            ret |= (self.bit(((input >> p) & 1) as u8, encrypt) as u32) << p;
        }
        ret
    }

    /// The keystream bit for the parity of the byte just processed. Does not clock.
    fn parity(&self) -> u8 {
        filter(self.odd)
    }
}

/// The Mifare Classic PRNG, advanced by `n` bits.
fn prng_successor(x: u32, mut n: u32) -> u32 {
    let mut x = x.swap_bytes();
    while n > 0 {
        x = (x >> 1) | (((x >> 16) ^ (x >> 18) ^ (x >> 19) ^ (x >> 21)) << 31);
        n -= 1;
    }
    x.swap_bytes()
}

/// Odd parity bit of `b`: 1 when the byte has an even number of set bits.
fn odd_parity(b: u8) -> u8 {
    (b.count_ones() as u8 & 1) ^ 1
}

// ---- Raw framing -----------------------------------------------------------------------

/// `ISO14443A` bit 7: the chip sends no parity bits, the FIFO stream already carries them.
const ISO_NO_TX_PAR: u8 = 0x80;

/// Packs `data` with one parity bit after each byte into the chip's FIFO bitstream
/// (data bit 0 first, then the parity bit). Returns the number of bits.
fn encode_parity(data: &[u8], parity: &[u8], out: &mut [u8]) -> usize {
    let bits = 9 * data.len();
    out[..bits.div_ceil(8)].fill(0);
    for (i, (&d, &p)) in data.iter().zip(parity.iter()).enumerate() {
        let base = i * 9;
        for j in 0..8 {
            out[(base + j) / 8] |= ((d >> j) & 1) << ((base + j) % 8);
        }
        out[(base + 8) / 8] |= (p & 1) << ((base + 8) % 8);
    }
    bits
}

/// Sends `data` with reader-supplied parity bits (9-bit FIFO stream, no CRC) and returns the
/// reply byte count in `rx`.
///
/// The chip keeps checking the received parity, but for a Mifare frame after the plain
/// authentication command the parity bits are encrypted as well, so the parity and CRC error
/// interrupts are expected and ignored; the decrypted CRC is what decides. Reception stays in
/// the chip's normal 8-bit framing: parity is stripped, not put in the FIFO.
fn transceive_parity<I: Interface, D: DelayNs>(
    n: &mut St25r3916<I, D>,
    data: &[u8],
    parity: &[u8],
    rx: &mut [u8],
    fwt_ms: u32,
) -> Result<usize, Error<I::Error>> {
    if data.is_empty() || data.len() != parity.len() || data.len() > 20 {
        return Err(Error::Param);
    }
    let bits = 9 * data.len();
    let tx_bytes = bits.div_ceil(8);
    let mut tx = [0u8; 24];
    encode_parity(data, parity, &mut tx[..tx_bytes]);
    let count = bits >> 3;

    // No-response timer in 64/fc steps, as the driver's framed path programs it
    let steps = (fwt_ms * 13_560 / 64).min(0xFFFF) as u16;
    n.write_reg(REG_TIMER_EMV, 0)?;
    n.write_reg(REG_NRT1, (steps >> 8) as u8)?;
    n.write_reg(REG_NRT2, steps as u8)?;

    n.command(CMD_STOP)?;
    n.command(CMD_RESET_RX_GAIN)?;
    n.write_reg(REG_ISO14443A, ISO_NO_TX_PAR)?;
    n.write_reg(REG_AUX, AUX_NO_CRC_RX)?;
    n.write_reg(REG_RX_CONF2, 0x2D)?;
    n.write_reg(REG_CORR_CONF1, 0x51)?;
    n.write_reg(REG_NUM_TX1, (count >> 5) as u8)?;
    n.write_reg(REG_NUM_TX2, (((count & 0x1F) << 3) | (bits & 0x07)) as u8)?;
    n.clear_fifo()?;
    n.read_irqs()?; // clear stale flags
    n.interface().write_fifo(&tx[..tx_bytes])?;
    n.command(CMD_TX_WITHOUT_CRC)?;

    // Host-side limit in case the chip's own no-response timer never fires: each pass
    // costs at least 250 us.
    let mut passes = (fwt_ms + 50) * 4;
    let mut irq = 0u32;
    loop {
        irq |= n.read_irqs()?;
        if irq & (IRQ_RXE | IRQ_NRE | IRQ_ERR1) != 0 || passes == 0 {
            break;
        }
        passes -= 1;
        n.delay().delay_us(250);
    }
    let _ = n.command(CMD_STOP_NRT);
    if irq & IRQ_RXE == 0 {
        return Err(Error::Timeout);
    }
    if irq & IRQ_ERR1 != 0 {
        return Err(Error::Frame);
    }

    // Every answer this example expects is a whole number of bytes; the chip did not strip
    // anything here (no CRC check), so the byte count is the reply length.
    let mut st = [0u8; 2];
    n.interface().read_regs(REG_FIFO_STATUS1, &mut st)?;
    let rx_bytes = st[0] as usize | ((st[1] as usize & 0xC0) << 2);
    let last_bits = ((st[1] >> 1) & 0x07) as usize;
    if rx_bytes == 0 || last_bits != 0 {
        return Err(Error::BadResponse);
    }
    if rx_bytes > rx.len() {
        return Err(Error::Param);
    }
    n.interface().read_fifo(&mut rx[..rx_bytes])?;
    Ok(rx_bytes)
}

// ---- Mifare Classic --------------------------------------------------------------------

/// The four UID bytes a Mifare Classic authenticates against: the last four of the UID.
fn auth_uid(uid: &[u8]) -> Option<[u8; 4]> {
    if uid.len() < 4 {
        return None;
    }
    let s = uid.len() - 4;
    Some([uid[s], uid[s + 1], uid[s + 2], uid[s + 3]])
}

/// Authenticates `block` with key A and returns the cipher state of the session.
///
/// Frame 1 is the plain `0x60, block` command (four bytes with CRC_A), answered with the
/// 4-byte tag nonce. Frame 2 is the Crypto1 challenge `{nr, ar}`, answered with `{at}`. Both
/// of the later frames carry reader-supplied, encrypted parity bits.
///
/// Only the command and the block go on the air: the PN532 and RC522 APIs take the key and
/// UID because those chips run Crypto1 themselves, but the card already has its own key and
/// knows its UID. Sending the 12-byte host form makes the card ignore the frame.
fn mifare_auth<I: Interface, D: DelayNs>(
    n: &mut St25r3916<I, D>,
    block: u8,
    key: &[u8; 6],
    uid: &[u8],
) -> Option<Crypto1> {
    let uid4 = auth_uid(uid)?;

    let mut frame = [0u8; 4];
    frame[0] = MF_AUTH_KEY_A;
    frame[1] = block;
    let crc = crc_a(&frame[..2]);
    frame[2] = crc as u8;
    frame[3] = (crc >> 8) as u8;
    let mut frame_par = [0u8; 4];
    for i in 0..4 {
        frame_par[i] = odd_parity(frame[i]);
    }

    let mut rx = [0u8; 24];
    if transceive_parity(n, &frame, &frame_par, &mut rx, 5).ok()? < 4 {
        return None;
    }
    let nonce = u32::from_be_bytes([rx[0], rx[1], rx[2], rx[3]]);

    let mut cs = Crypto1::new(key);
    cs.word(nonce ^ u32::from_be_bytes(uid4), false);

    let mut ab = [0u8; 8];
    let mut ab_par = [0u8; 8];
    for i in 0..4 {
        ab[i] = cs.byte(NR[i], false) ^ NR[i];
        ab_par[i] = cs.parity() ^ odd_parity(NR[i]);
    }
    // The card advances its PRNG 32 bits after the nonce; `ar` is the next four bytes and
    // `at` the four after that.
    let mut prng = prng_successor(nonce, 32);
    for i in 4..8 {
        prng = prng_successor(prng, 8);
        let plain = (prng & 0xFF) as u8;
        ab[i] = cs.byte(0, false) ^ plain;
        ab_par[i] = cs.parity() ^ odd_parity(plain);
    }
    let at_expected = prng_successor(prng, 32) ^ cs.word(0, false);

    if transceive_parity(n, &ab, &ab_par, &mut rx, 10).ok()? != 4 {
        return None;
    }
    let at = u32::from_be_bytes([rx[0], rx[1], rx[2], rx[3]]);
    if at != at_expected {
        return None;
    }
    Some(cs)
}

/// Reads one 16-byte block. Requires a prior successful authentication of its sector.
///
/// The `0x30` command, its CRC and the 18-byte reply (16 data bytes plus CRC) are all
/// encrypted, parity included.
fn mifare_read_block<I: Interface, D: DelayNs>(
    n: &mut St25r3916<I, D>,
    block: u8,
    cs: &mut Crypto1,
) -> Option<[u8; 16]> {
    let mut cmd = [0u8; 4];
    cmd[0] = MF_READ;
    cmd[1] = block;
    let crc = crc_a(&cmd[..2]);
    cmd[2] = crc as u8;
    cmd[3] = (crc >> 8) as u8;

    let mut enc = [0u8; 4];
    let mut enc_par = [0u8; 4];
    for i in 0..4 {
        enc[i] = cs.byte(0, false) ^ cmd[i];
        enc_par[i] = cs.parity() ^ odd_parity(cmd[i]);
    }

    let mut rx = [0u8; 24];
    if transceive_parity(n, &enc, &enc_par, &mut rx, 10).ok()? < 18 {
        return None;
    }
    let mut plain = [0u8; 18];
    for i in 0..18 {
        plain[i] = cs.byte(0, false) ^ rx[i];
    }
    if crc_a(&plain) != 0 {
        warn!("Block {=u8:02}: CRC error", block);
        return None;
    }

    let mut out = [0u8; 16];
    out.copy_from_slice(&plain[..16]);
    Some(out)
}

/// Number of sectors for the card's SAK. 4K cards are dumped up to sector 15 only.
fn sector_count(sak: u8) -> Option<u8> {
    match sak {
        0x09 => Some(5),         // Mini
        0x08 | 0x18 => Some(16), // 1K, and the first 16 sectors of a 4K
        _ => None,
    }
}

/// Result of bringing the card back after a failed frame.
enum Selected {
    Ok,
    Other,
    Lost,
}

/// Cycles the field and selects the card again.
///
/// A frame the card did not answer leaves it ignoring further commands, so every retry
/// starts from a fresh field. WUPA is tried a few times before the card is called gone.
fn reselect<I: Interface, D: DelayNs>(n: &mut St25r3916<I, D>, uid: &[u8]) -> Selected {
    for _ in 0..3 {
        let _ = n.field_reset(2);
        match n.select_card() {
            Ok(c) if c.uid() == uid => return Selected::Ok,
            Ok(_) => return Selected::Other,
            Err(_) => {}
        }
    }
    Selected::Lost
}

/// Finds a working key for each sector and logs its four blocks.
///
/// Each sector gets a second pass over the keys: a missed frame is indistinguishable from a
/// wrong key at the authentication step, and this receiver does miss one now and then.
fn dump_card<I: Interface, D: DelayNs>(n: &mut St25r3916<I, D>, card: &Card, sectors: u8) {
    let uid = card.uid();
    let mut readable = 0u8;
    for sector in 0..sectors {
        let first_block = sector * 4;
        let mut opened = false;
        'sector: for _pass in 0..2 {
            for key in KEYS.iter() {
                match reselect(n, uid) {
                    Selected::Ok => {}
                    Selected::Other => {
                        warn!("A different card appeared, stopping the dump");
                        return;
                    }
                    Selected::Lost => {
                        warn!("Card lost, remove and present it again");
                        return;
                    }
                }
                let Some(mut cs) = mifare_auth(n, first_block, key, uid) else {
                    continue;
                };
                info!("Sector {=u8:02}: key A {=[u8]:02x}", sector, &key[..]);
                for block in first_block..first_block + 4 {
                    let mut data = mifare_read_block(n, block, &mut cs);
                    if data.is_none() {
                        // Recycle the field, authenticate again and retry the block.
                        if !matches!(reselect(n, uid), Selected::Ok) {
                            break;
                        }
                        match mifare_auth(n, first_block, key, uid) {
                            Some(c) => {
                                cs = c;
                                data = mifare_read_block(n, block, &mut cs);
                            }
                            None => break,
                        }
                    }
                    match data {
                        Some(data) => info!("  block {=u8:02}: {=[u8]:02x}", block, data),
                        None => {
                            info!("  block {=u8:02}: <read failed>", block);
                            break;
                        }
                    }
                }
                opened = true;
                readable += 1;
                break 'sector;
            }
        }
        if !opened {
            info!("Sector {=u8:02}: no default key", sector);
        }
    }
    info!("Dump done: {} of {} sectors readable", readable, sectors);
}

#[hal::entry]
fn main() -> ! {
    info!("ST25R3916 Mifare Classic Example for RP2350");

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

    info!("Waiting for a Mifare Classic card... hold it against the antenna");

    let mut last_uid = [0u8; 10];
    let mut last_len = 0usize;

    loop {
        // Start every poll from a clean field: an aborted run can leave the chip (and a card
        // it was talking to) mid-transaction, and the field-on sequence then does not bring
        // the card back.
        let _ = nfc.field_off();
        // One session per poll: the field is on for the select and the dump and off again
        // afterwards, which power-cycles the card, so one put back on the antenna is seen
        let result = nfc.session(|n| {
            let card = n.select_card()?;
            if card.uid() != &last_uid[..last_len] {
                info!(
                    "Card: UID {=[u8]:02x} ({} bytes), ATQA 0x{=u16:04x}, SAK 0x{=u8:02x}",
                    card.uid(),
                    card.uid().len() as u32,
                    card.atqa_u16(),
                    card.sak
                );
                match sector_count(card.sak) {
                    Some(sectors) => dump_card(n, &card, sectors),
                    None => warn!(
                        "SAK 0x{=u8:02x} is not a Mifare Classic (0x08, 0x09 or 0x18), skipping",
                        card.sak
                    ),
                }
            }
            Ok(card)
        });
        match result {
            Ok(card) => {
                let uid = card.uid();
                last_uid[..uid.len()].copy_from_slice(uid);
                last_len = uid.len();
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

        delay.delay_ms(400);
    }
}
