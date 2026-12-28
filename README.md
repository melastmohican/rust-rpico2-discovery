# Rust RPico2 Discovery

This repository contains examples for the Raspberry Pi Pico 2 board, written in Rust.

## Project generated

```shell
cargo generate --git https://github.com/ImplFerris/pico2-template.git --name rust-rpico2-discovery
```

## Hardware

**Board:** Raspberry Pi Pico 2

- **MCU:** RP2350 (Dual-core Arm Cortex-M33 and RISC-V cores)
- **On-board peripherals:**
  - LED on GPIO25

### Pinout

![Raspberry Pi Pico 2 Pinout](https://www.raspberrypi.com/documentation/microcontrollers/images/pico-2-r4-pinout.svg)

### Common Pin Assignments

- **I2C pins:**
  - **I2C0 SDA:** GPIO4
  - **I2C0 SCL:** GPIO5
  - **I2C1 SDA:** GPIO2
  - **I2C1 SCL:** GPIO3
- **UART pins:**
  - **UART0 TX:** GPIO0, **UART0 RX:** GPIO1
  - **UART1 TX:** GPIO8, **UART1 RX:** GPIO9

## Examples

### Camera Examples

#### ov5640_ili9341_stream

Streams live video from an OV5640 camera to an ILI9341 SPI display.

**Note on Performance:** This example must be compiled with optimizations (e.g. `--release`) to keep up with the 16MHz camera clock.

```bash
cargo run --example ov5640_ili9341_stream --release
```

**Wiring (Adafruit PiCowbell Camera + ILI9341 Display Breakout):**

| Component | Function | GPIO | Pico Pin |
|-----------|----------|------|----------|
| **OV5640**| VSync    | 0    | 1        |
|           | Power DN | 1    | 2        |
|           | HRef     | 2    | 4        |
|           | PCLK     | 3    | 5        |
|           | I2C SDA  | 4    | 6        |
|           | I2C SCL  | 5    | 7        |
|           | D0-D7    | 6-13 | 9-17     |
|           | Reset    | 14   | 19       |
|           | XCLK     | NC   | -        |
| **ILI9341**| SCK     | 18   | 24       |
|           | MOSI     | 19   | 25       |
|           | MISO     | 16   | 21       |
|           | CS       | 17   | 22       |
|           | Reset    | 21   | 27       |
|           | DC       | 20   | 26       |

> [!NOTE]
> The Adafruit PiCowbell Camera Breakout uses its own onboard 16MHz oscillator. Do not connect Pico GPIOs to the XCLK pin unless you have cut the XCLK jumper on the breakout.

### Basic Examples

#### blinky

Blinks the on-board LED on GPIO25 to verify your setup is working.

```bash
cargo run --example blinky
```

#### blinky_pico2w (Pico 2 W)

Blinks the onboard LED of the Raspberry Pi Pico 2 W. Unlike the standard Pico 2, the onboard LED on the Pico 2 W is connected to the CYW43439 wireless chip.

1. Run `./download_firmware.sh` to get the required blobs from the official Embassy repo.
2. Run the example: `cargo run --example blinky_pico2w`

#### wifi_scan_pico2w (Pico 2 W)

Scans for nearby WiFi networks using the CYW43439 wireless chip.

1. Run `./download_firmware.sh` to get firmware.
2. Run: `cargo run --example wifi_scan_pico2w`

#### ble_scan_pico2w (Pico 2 W)

Scans for nearby Bluetooth Low Energy (BLE) devices.

1. Run `./download_firmware.sh` to get firmware.
2. Run: `cargo run --example ble_scan_pico2w`

### Why Embassy for Pico 2 W?

The Pico 2 W features the CYW43439 wireless chip, which is complex and requires specialized communication. Embassy is used because:

- **Async/Await**: The `cyw43` driver is non-blocking, allowing concurrent WiFi, Bluetooth, and application logic.
- **DMA & PIO**: Embassy leverages the RP2350's PIO and DMA for the custom SPI interface needed for wireless.
- **Power Savings**: The executor automatically sleeps the chip during idle periods.
- **Modern Stacks**: Provides direct integration with `embassy-net` (TCP/IP) and `trouble` (BLE).

### ADC Examples

#### grove_light_sensor_adc

Reads an analog value from a Grove Light Sensor v1.2.

```bash
cargo run --example grove_light_sensor_adc
```

**Wiring:**

The Grove Light Sensor is an analog sensor and must be connected to an ADC pin.
On the Raspberry Pi Pico 2, ADC pins are GPIO26, GPIO27, and GPIO28.

```
          Raspberry Pi Pico 2
        +--------------------------+
        |                          |
        | [ ] 1   40 [ ] USB       |
        | [ ] 2   39 [ ]           |
        | [ ] 3   38 [G]ND --------+ (black)
        | [ ] 4   37 [ ]           |
        | [ ] 5   36 [3]V3(OUT) ---+ (red)
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        | [ ] 30  31 [A]GPIO26 ----+ (yellow)
        | [ ] 29  32 [ ]           |
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        +--------------------------+
               |   |   |
               |   |   |
        +------|---|---|------------+
        |      G   V   S           |
        |      N   C   I           |
        |      D   C   G           |
        |                          |
        |  Grove Light Sensor v1.2 |
        +--------------------------+
```

**Connections:**

- **GND (black wire):** Connects to any `GND` pin on the Pico 2 (Pin 38 is a convenient choice).
- **VCC (red wire):** Connects to the `3V3(OUT)` pin on the Pico 2 (Pin 36).
- **SIG (yellow wire):** Connects to an ADC-capable pin. In the example code, this is `GPIO26` (Pin 31).

#### grove_moisture_sensor_adc

Reads an analog moisture sensor value and prints it to the console with an interpretation.

```bash
cargo run --example grove_moisture_sensor_adc
```

**Wiring:**

The Grove Moisture Sensor is an analog sensor and must be connected to an ADC pin.
On the Raspberry Pi Pico 2, ADC pins are GPIO26, GPIO27, and GPIO28.

```
          Raspberry Pi Pico 2
        +--------------------------+
        |                          |
        | [ ] 1   40 [ ] USB       |
        | [ ] 2   39 [ ]           |
        | [ ] 3   38 [G]ND --------+ (black)
        | [ ] 4   37 [ ]           |
        | [ ] 5   36 [3]V3(OUT) ---+ (red)
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        | [ ] 30  31 [ ]           |
        | [ ] 29  32 [A]GPIO27 ----+ (yellow)
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        +--------------------------+
               |   |   |
               |   |   |
        +------|---|---|------------+
        |      G   V   S           |
        |      N   C   I           |
        |      D   C   G           |
        |                          |
        |   Grove Moisture Sensor  |
        +--------------------------+
```

**Connections:**

- **GND (black wire):** Connects to any `GND` pin on the Pico 2 (Pin 38 is a convenient choice).
- **VCC (red wire):** Connects to the `3V3(OUT)` pin on the Pico 2 (Pin 36).
- **SIG (yellow wire):** Connects to an ADC-capable pin. In this example, this is `GPIO27` (Pin 32, ADC1).

### I2C Examples

#### i2c_scan

Scans both I2C buses (`I2C0` and `I2C1`) for connected devices and prints their addresses. This is useful for debugging I2C connections and discovering device addresses.

```bash
cargo run --example i2c_scan
```

**Wiring:**

You can connect I2C devices to either or both of the default I2C ports.

- **I2C0:**
  - SDA: GPIO4 (Pin 6)
  - SCL: GPIO5 (Pin 7)
- **I2C1:**
  - SDA: GPIO2 (Pin 4)
  - SCL: GPIO3 (Pin 5)

#### bme280_i2c

Reads temperature, humidity, and atmospheric pressure from an external BME280 sensor. This example is configured for devices on `I2C0` with an address of `0x77`.

```bash
cargo run --example bme280_i2c
```

**Wiring:**

```
BME280 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

**I2C Address:**

- **0x77**: Used by default in this example (`BME280::new_secondary()`). Common on Adafruit BME280 boards.
- **0x76**: Can be used by changing the code to `BME280::new_primary()`.

#### bmp280_i2c

Reads temperature and atmospheric pressure from an external BMP280 sensor. This example is configured for devices on `I2C0` with an address of `0x77`.

```bash
cargo run --example bmp280_i2c
```

**Wiring:**

```
BMP280 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

**I2C Address:**

- **0x77**: Used by default in this example (`BMP280::new_secondary()`). Common on Adafruit BMP280 boards.
- **0x76**: Can be used by changing the code to `BMP280::new_primary()`.

#### hs3003_i2c

Reads temperature and humidity from an HS3003 sensor using a custom driver on the Raspberry Pi Pico 2. This example is configured for devices on `I2C0` with a fixed address of `0x44`.

```bash
cargo run --example hs3003_i2c
```

**Wiring:**

```
HS3003 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)  -> GPIO4 (Pin 6) (I2C0 SDA)
```

#### bh1750_i2c

Reads ambient light levels in lux from an external BH1750 sensor. This example is configured for devices on `I2C0` with an address of `0x23`.

```bash
cargo run --example bh1750_i2c
```

**Wiring:**

```
BH1750 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

**I2C Address:**

- **0x23**: (ADDR pin to GND) - Used by default in this example.
- **0x5C**: (ADDR pin to VCC) - Can be used by changing `Address::Low` to `Address::High` in the code.

#### modulino_pixels_i2c

Controls the 8 RGB LEDs on an Arduino Modulino Pixels module, demonstrating various color animations. This example is configured for devices on `I2C0` with an address of `0x36`.

```bash
cargo run --example modulino_pixels_i2c
```

**Wiring:**

```
Modulino Pin -> RPi Pico 2
------------    --------------
GND (black)  -> GND
VCC (red)    -> 3.3V
SCL (yellow) -> GPIO5 (Pin 7)
SDA (blue)   -> GPIO4 (Pin 6)
```

#### vl53l4cd_i2c

Reads distance from a VL53L4CD Time-of-Flight Distance Sensor using a blocking driver. This example is configured for devices on `I2C0` with a fixed address of `0x29`.

```bash
cargo run --example vl53l4cd_i2c
```

**Wiring:**

```
VL53L4CD Sensor -> RPi Pico 2
---------------    --------------
GND (black)     -> GND
VCC (red)       -> 3.3V
SCL (yellow)    -> GPIO5 (Pin 7)
SDA (blue)      -> GPIO4 (Pin 6)
```

**Resources:**

- [Arduino Modulino Distance documentation](https://docs.arduino.cc/hardware/modulino-distance/)

#### dht20_i2c

Reads temperature and humidity from a DHT20 sensor. This example is configured for devices on `I2C0` with an address of `0x38`.

```bash
cargo run --example dht20_i2c
```

**Wiring:**

```
DHT20 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

#### aht30_i2c

Reads temperature and humidity from an AHT30 sensor over I2C0 using the Qwiic connector. This example is configured for devices on `I2C0` with a default address of `0x38`.

```bash
cargo run --example aht30_i2c
```

**Wiring with Qwiic/STEMMA QT:**

```
   Sensor Pin -> RPi Pico 2
-------------    --------------
GND (black)   -> GND
VCC (red)     -> 3.3V
SCL (yellow)  -> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)    -> GPIO4 (Pin 6) (I2C0 SDA)
```


#### sht31_i2c

Reads temperature, relative humidity and dew point from a Seeed Studio [Grove SHT31](https://www.seeedstudio.com/Grove-Temperature-Humidity-Sensor-SHT31.html) sensor over I2C0 using a Qwiic adapter. The address is fixed at `0x44`. Uses the `embedded-sht3x` driver in high-repeatability single-shot mode.

```bash
cargo run --example sht31_i2c
```

**Wiring with Qwiic adapter:**

```
   Sensor Pin -> RPi Pico 2
-------------    --------------
GND (black)   -> GND
VCC (red)     -> 3.3V
SCL (yellow)  -> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)    -> GPIO4 (Pin 6) (I2C0 SDA)
```


#### sht31_gxht30c_compare_i2c

Checks that the `gxht30c` driver (written for the GXHT30C on the Modulino Thermo) is a drop-in replacement for `embedded-sht3x` on a Grove SHT31. Both drivers share I2C0 through `embedded-hal-bus`, and each loop logs `embedded-sht3x` `single_measurement`, `gxht30c` `read` and `gxht30c` `read_fast` with the deltas. Same wiring and address (`0x44`) as `sht31_i2c`.

```bash
cargo run --example sht31_gxht30c_compare_i2c
```


#### sht41_i2c

Reads temperature, relative humidity and dew point from an [Adafruit SHT41](https://www.adafruit.com/product/5776) (STEMMA QT / Qwiic) sensor over I2C0 using the `sht4x` driver. The address is `0x44`. It logs the sensor's serial number once at start-up.

```bash
cargo run --example sht41_i2c
```

**Wiring with Qwiic/STEMMA QT:**

```
   Sensor Pin -> RPi Pico 2
-------------    --------------
GND (black)   -> GND
VCC (red)     -> 3.3V
SCL (yellow)  -> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)    -> GPIO4 (Pin 6) (I2C0 SDA)
```

**Note:** the SHT41 NAKs a read when no result is pending, so the blocking `i2c_scan` in this repo does not list it (the SHT31 is found). The cause is in `rp235x-hal`; see the `i2c_scan` module docs.


#### st25dv16k_i2c

Talks to an [Adafruit ST25DV16K I2C RFID EEPROM](https://www.adafruit.com/product/4701) breakout (dynamic NFC tag, STEMMA QT / Qwiic) over I2C0. There is no driver crate for the chip, so the example carries a few register helpers. It reads the identity registers (IC reference, UID, memory size), dumps and decodes the capability container and NDEF URI record in user memory, and watches `EH_CTRL_Dyn` to log when an RF field (a phone) appears. Set `WRITE_NDEF` to `true` to replace the NDEF record with `URI` from the I2C side; the tag ships with `http://www.st.com/st25`.

```bash
cargo run --example st25dv16k_i2c
```

**Addresses:** `0x53` user memory and dynamic registers, `0x57` system configuration. The product page also lists `0x2D`, which ACKs but is not described in the datasheet.

**Wiring with Qwiic/STEMMA QT:**

```
   Tag Pin    -> RPi Pico 2
-------------    --------------
GND (black)   -> GND
VCC (red)     -> 3.3V
SCL (yellow)  -> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)    -> GPIO4 (Pin 6) (I2C0 SDA)
```


#### pn532_uid_i2c

Reads the UID of an ISO14443A card or tag (Mifare Classic, NTAG, ...) with a PN532 NFC module over I2C0 using the Qwiic connector. This example is configured for devices on `I2C0` with an address of `0x24`. Set the module's mode switches to I2C (channel 1 ON, channel 2 OFF) and power-cycle it.

```bash
cargo run --example pn532_uid_i2c
```

**Wiring with Qwiic:**

```
 Module Pin -> RPi Pico 2
-----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)  -> GPIO4 (Pin 6) (I2C0 SDA)
```

Hold the card flat against the antenna loop at one end of the module.

**Troubleshooting:**

- The PN532 keeps its state across Pico resets. After an interrupted run, power-cycle the module (unplug the Qwiic cable) before judging a result.
- If the first I2C read hangs, the module is holding SDA low. The example frees it with 9 SCL clocks at startup and logs `SDA stuck low`.
- `BadAck` means the two-read status/frame split of the stock `pn532` I2C interface. The example uses its own single-read interface.
- No firmware version: check the mode switches (ch1 ON, ch2 OFF) and power-cycle.

#### pn532_ntag_i2c

Detects an NTAG213/215/216 tag with a PN532 NFC module over I2C0, dumps its pages and decodes the NDEF records (URI and text). This example is configured for devices on `I2C0` with an address of `0x24`. Set `WRITE_URI` to `true` in the source to write a URI record, which overwrites the tag's NDEF message.

```bash
cargo run --example pn532_ntag_i2c
```

**Wiring with Qwiic:** same as `pn532_uid_i2c`.

Mifare Classic cards are not supported by this example. See `pn532_uid_i2c` for the troubleshooting notes (latched module, stuck SDA, `BadAck`).

#### pn532_mifare_classic_i2c

Dumps a Mifare Classic 1K card (or fob) with a PN532 NFC module over I2C0. For each sector it tries a list of well-known default keys and logs the four blocks of every sector it can open. Read-only. This example is configured for devices on `I2C0` with an address of `0x24`.

```bash
cargo run --example pn532_mifare_classic_i2c
```

**Wiring with Qwiic:** same as `pn532_uid_i2c`.

The `pn532` crate has no Mifare Classic API, so the example builds the `InDataExchange` authenticate (`0x60`) and read (`0x30`) requests by hand. A sector that uses a custom key logs `no default key`; add its key to `KEYS` in the source. See `pn532_uid_i2c` for the troubleshooting notes.

#### pn532_emulate_ndef_i2c

**Experimental.** Makes a PN532 NFC module act as an NFC Forum Type 4 tag holding one NDEF URI record (`https://www.rust-lang.org`) over I2C0. This example is configured for devices on `I2C0` with an address of `0x24`.

```bash
cargo run --example pn532_emulate_ndef_i2c
```

**Wiring with Qwiic:** same as `pn532_uid_i2c`.

Open NFC Tools on the phone, tap Read and hold the phone against the antenna. The module activates as a tag and the phone's SELECT arrives, but the I2C bus is unreliable while the reader's field is close, so a full read is not guaranteed. The example recovers the bus after errors. Stopping a run leaves the module hanging the next first transfer, so power-cycle it (unplug the Qwiic cable) between runs. Over HSU or SPI emulation should be more reliable.

#### st25r3916_uid_i2c

Reads the UID of an ISO14443A card or tag with the M5Stack NFC Universal Unit (ST25R3916) over I2C0 using the Qwiic connector, through the [`st25r3916`](https://github.com/melastmohican/st25r3916-rs) crate. This example is configured for devices on `I2C0` with an address of `0x50`. The unit has no IRQ line, so the driver polls the chip over I2C.

```bash
cargo run --example st25r3916_uid_i2c --release
```

**Wiring with Qwiic:**

```
 Module Pin -> RPi Pico 2
-----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)  -> GPIO4 (Pin 6) (I2C0 SDA)
```

Each poll runs in its own field-on session, so a card that is removed and put back is reported again (`Card removed` is logged in between).

**Troubleshooting:**

- If the first I2C read hangs or the chip does not answer, the bus is stuck. The example frees SDA with 9 SCL clocks at startup (logs `SDA stuck low`) and retries `init` a few times.

#### st25r3916_ntag_i2c

Identifies an NTAG21x with the M5Stack NFC Universal Unit (ST25R3916) over I2C0, dumps its memory, decodes the NDEF records and runs the `GET_VERSION`, `READ_SIG` and `READ_CNT` identification commands, through the [`st25r3916`](https://github.com/melastmohican/st25r3916-rs) crate. Configured for `I2C0`, address `0x50`.

```bash
cargo run --example st25r3916_ntag_i2c --release
```

**Wiring with Qwiic:** same as `st25r3916_uid_i2c`.

Set `WRITE_URI` to `true` in the source to write a URI record (this overwrites the NDEF message). Writes go through the crate's page guard, which refuses the UID, lock and configuration pages, and are read back to verify. A tag that is already in the field when the example starts is read once; remove it and put it back to read it again. See `st25r3916_uid_i2c` for the troubleshooting notes.

#### st25r3916_mifare_classic_i2c

Detects a Mifare Classic card with the M5Stack NFC Universal Unit (ST25R3916) over I2C0, finds a working key for every sector from a list of well-known default keys, and dumps the readable blocks, through the [`st25r3916`](https://github.com/melastmohican/st25r3916-rs) crate. Configured for `I2C0`, address `0x50`. Read-only: nothing is written to the card. 4K cards (SAK `0x18`) are dumped up to sector 15 only.

```bash
cargo run --example st25r3916_mifare_classic_i2c --release
```

**Wiring with Qwiic:** same as `st25r3916_uid_i2c`.

The ST25R3916 has no Crypto1 engine, so the example carries a small Crypto1 implementation, sends the `0x60` authenticate and `0x30` read frames by hand, and drives the chip's raw bit framing itself: Mifare Classic encrypts the parity bits too, which the chip's normal framed transfer cannot do. A sector that uses a custom key logs `no default key`; add its key to `KEYS` in the source. A card that is already in the field when the example starts is dumped once; remove it and put it back to dump it again. See `st25r3916_uid_i2c` for the troubleshooting notes.

#### st25r3916_emulate_ndef_i2c

Makes the M5Stack NFC Universal Unit (ST25R3916) act as an NFC Forum Type 4 tag holding one NDEF URI record (`https://www.rust-lang.org`) over I2C0, through the [`st25r3916`](https://github.com/melastmohican/st25r3916-rs) crate. A phone that reads it opens the URI, and a phone can write a new NDEF message to it. Configured for `I2C0`, address `0x50`.

```bash
cargo run --example st25r3916_emulate_ndef_i2c --release
```

**Wiring with Qwiic:** same as `st25r3916_uid_i2c`.

Start the scan in an NDEF reader app (for example NFC Tools, Read) first, then hold the phone against the antenna: on an iPhone the Wallet prompt can open instead when a reader field is on. The unit's antenna is small, so the phone can need several seconds of slow wiggling before it is sensed. Every 30 s the example stops, prints what the reader did (events, frames answered, NDEF file updates) and starts again. Nothing is logged while a reader is talking, because a reader gives a tag about 5 ms to answer.

#### lis3dh_i2c

Reads accelerometer data from a LIS3DH sensor. This example is configured for devices on `I2C0` with an address of `0x19`.

```bash
cargo run --example lis3dh_i2c
```

**Wiring:**

```
LIS3DH Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

#### adxl345_i2c

Reads accelerometer data from an ADXL345 sensor over I2C. This example is configured for devices on `I2C0` with an address of `0x53`.

```bash
cargo run --example adxl345_i2c
```

**Wiring:**

```
ADXL345 Pin -> RPi Pico 2
-----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

#### bmp580_i2c

Reads atmospheric pressure and temperature from an Adafruit BMP580 sensor over I2C. This example is configured for devices on `I2C0` with an address of `0x47`.

```bash
cargo run --example bmp580_i2c
```

**Wiring:**

```
BMP580 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

#### bme680_i2c

Reads temperature, humidity, atmospheric pressure, and gas resistance (VOCs) from a BME680/BME688 sensor over I2C. This example is configured for devices on `I2C0` with an address of `0x77`.

```bash
cargo run --example bme680_i2c
```

**Wiring:**

```
BME680 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

#### sgp30_i2c

Reads eCO2 (equivalent CO2) and TVOC (Total Volatile Organic Compounds) from an SGP30 air quality sensor over I2C. This example is configured for devices on `I2C0` with a fixed address of `0x58`.

```bash
cargo run --example sgp30_i2c
```

**Wiring:**

```
SGP30 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (blue)  -> GPIO4 (Pin 6)
```

**Note:** The measure() function must be called every 1 second for proper baseline compensation.

#### scd40_i2c

Reads CO2 concentration, temperature, and humidity from an SCD40 sensor over I2C. This example is configured for devices on `I2C0` with a fixed address of `0x62`.

```bash
cargo run --example scd40_i2c
```

**Wiring:**

```
SCD40 Pin -> RPi Pico 2
----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7) (I2C0 SCL)
SDA (blue)  -> GPIO4 (Pin 6) (I2C0 SDA)
```

#### sths34pf80_i2c

Reads presence, motion, and raw infrared intensity from an STHS34PF80 sensor over I2C0.

```bash
cargo run --example sths34pf80_i2c
```

**Wiring:**

``` text
     STHS34PF80 -> RPi Pico 2
(black)  GND    -> GND
(red)    VCC    -> 3.3V
(yellow) SCL    -> GPIO5 (Pin 7)
(blue)   SDA    -> GPIO4 (Pin 6)
```

#### sths34pf80_full

Full feature version of the STHS34PF80 driver that performs manual register reads to match official Arduino driver output, including Ambient Temperature and Compensated Object data.

```bash
cargo run --example sths34pf80_full
```

**Wiring:** Same as `sths34pf80_i2c`.

#### modulino_buttons_i2c

Reads button states from the Arduino Modulino Buttons module and controls the LEDs.

```bash
cargo run --example modulino_buttons_i2c
```

**Wiring:**

```
Modulino Pin -> RPi Pico 2
------------    --------------
GND (black)  -> GND
VCC (red)    -> 3.3V
SCL (yellow) -> GPIO5 (Pin 7)
SDA (blue)   -> GPIO4 (Pin 6)
```

#### modulino_buzzer_i2c

Plays a simple melody on the Arduino Modulino Buzzer module.

```bash
cargo run --example modulino_buzzer_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_distance_i2c

Reads distance from the Arduino Modulino Distance module (VL53L4CD).

```bash
cargo run --example modulino_distance_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_knob_i2c

Reads rotary encoder value and button state from the Arduino Modulino Knob module.

```bash
cargo run --example modulino_knob_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_thermo_i2c

Reads temperature and humidity from the Arduino Modulino Thermo module (HS3003).

```bash
cargo run --example modulino_thermo_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_vibro_i2c

Demonstrates various vibration patterns on the Arduino Modulino Vibro module, including gentle pulses, medium vibrations, and power level sweeps.

```bash
cargo run --example modulino_vibro_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_latch_relay_i2c

Demonstrates how to control the Arduino Modulino Latch Relay module, including turning it on/off, checking the current state, and toggling.

```bash
cargo run --example modulino_latch_relay_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_movement_i2c

Reads accelerometer and gyroscope data from the Arduino Modulino Movement module (LSM6DSOX).

```bash
cargo run --example modulino_movement_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_joystick_i2c

Reads joystick position (X and Y coordinates) and button state from the Arduino Modulino Joystick module over I2C. Handles deadzone logic and computes joystick angle and magnitude.

```bash
cargo run --example modulino_joystick_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_light_i2c

Reads RGB color, infrared intensity, and ambient light (Lux) from the Arduino Modulino Light module (LTR-381RGB) over I2C.

```bash
cargo run --example modulino_light_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`.

#### modulino_motors_i2c

Controls DC and stepper motors using the Arduino Modulino Motors module over I2C. Demonstrates DC motor direction and speed ramping, PWM frequency sweeps, RPM-based stepper positioning in full and half step modes, and real-time current telemetry.

```bash
cargo run --example modulino_motors_i2c
```

**Wiring:** Same as `modulino_buttons_i2c`. Connect external motor power to the board's VIN/GND screw terminals when driving physical motors.

#### modulino_hub_multi_oled

Demonstrates how to use multiple SSD1306 OLED displays connected to the Arduino Modulino Hub (TCA9548A I2C multiplexer).

```bash
cargo run --example modulino_hub_multi_oled
```

**Wiring:**

```
     Raspberry Pi Pico 2              Modulino Hub
   +----------------------+      +----------------------+
   |                      |      |                      |
   |  3V3 (Pin 36) -------+------+-> VCC                |
   |  GND (Pin 38) -------+------+-> GND                |
   |  GPIO4 (Pin 6) ------+------+-> SDA                |
   |  GPIO5 (Pin 7) ------+------+-> SCL                |
   |                      |      |                      |
   +----------------------+      +----------+-----------+
                                            |
                                    +-------+-------+
                                    |               |
                                 Port 0          Port 1
                                    |               |
                                    v               v
                             +------------+  +------------+
                             | OLED Disp A|  | OLED Disp B|
                             +------------+  +------------+
```

### ADC Sensor Examples

#### gp2y1010au0f_dust

Reads dust density (PM2.5/PM10) from a Sharp GP2Y1010AU0F optical dust sensor using the Waveshare Dust Sensor breakout board.

```bash
cargo run --example gp2y1010au0f_dust
```

**Wiring:**

```
Waveshare Dust Sensor -> RPi Pico 2
---------------------    --------------
VCC (red)             -> 3V3(OUT) (Pin 36)
GND (black)           -> GND (Pin 38)
AOUT (yellow)         -> GPIO26 (Pin 31, ADC0)
ILED (blue)           -> GPIO22 (Pin 29)
```

**Note:** All pins are on the bottom right side of the Pico 2 for convenient wiring.

### Digital Sensor Examples

#### ttp223_basic

Detects touches using a TTP223 capacitive touch sensor and prints when the pad is touched or released.

```bash
cargo run --example ttp223_basic
```

**Wiring:**

```
TTP223 Sensor -> RPi Pico 2
-------------    --------------
VCC (red)     -> 3V3 (Pin 36)
GND (black)   -> GND (Pin 38)
SIG (yellow)  -> GPIO16 (Pin 21)
```

#### ttp223_touch

Advanced TTP223 capacitive touch sensor example that implements asymmetric debouncing (fast trigger, resilient hold) and detects taps versus long presses. Lights up the onboard LED while held.

```bash
cargo run --example ttp223_touch
```

**Wiring:** Same as `ttp223_basic`.

> [!NOTE]
> On the **Raspberry Pi Pico 2 W**, the onboard LED is not connected to a standard GPIO and won't light up with this example as written. Connect an external LED to GPIO25 or another pin for visual feedback.

#### hc_sr501

Detects motion using an HC-SR501 PIR (Passive Infrared) sensor. The on-board LED (GPIO25) reflects the sensor state, and transitions are logged to the console.

```bash
cargo run --example hc_sr501
```

**Wiring:**

```
HC-SR501 Sensor -> RPi Pico 2
---------------    --------------
VCC (red)       -> VBUS (Pin 40)
GND (black)     -> GND (Pin 38)
OUT (yellow)    -> GPIO16 (Pin 21)
```

> [!IMPORTANT]
> The HC-SR501 requires 5V power (VBUS) for reliable operation. Its output signal is 3.3V logic compatible, so it can be safely connected to the Pico 2's GPIO pins.

#### ld2410

Detects human presence (both moving and stationary) using an HLK-LD2410C 24GHz mmWave radar sensor. The sensor provides distance measurements and energy levels for detected targets via UART communication.

```bash
cargo run --example ld2410
```

**Wiring:**

```
HLK-LD2410C Sensor -> RPi Pico 2
------------------    --------------
VCC (red)          -> VBUS (Pin 40)
GND (black)        -> GND (Pin 38)
TX (yellow)        -> GPIO9 (Pin 12)
RX (green)         -> GPIO8 (Pin 11)
```

> [!IMPORTANT]
> The HLK-LD2410C requires 5V power (VBUS) for reliable operation. Its UART communication uses 3.3V logic levels, making it compatible with the Pico 2's GPIO pins. The sensor operates at 256000 baud by default.

#### pms5003

A robust implementation using the `pmsx003` driver crate. Uses a "Drain & Hunt" strategy to handle the sensor's high-speed data stream without UART buffer overruns.

```bash
cargo run --example pms5003
```

#### pms5003_pio

A low-level, manual implementation of the PMS5003 protocol. Uses non-blocking hardware UART (split RX/TX) and a custom 32-byte frame parser. Originally designed for PIO, now demonstrates raw `nb::Read` techniques.

```bash
cargo run --example pms5003_pio
```

**Wiring for PMS5003:**

```
PMS5003 Sensor -> RPi Pico 2
------------------    --------------
VCC (red)          -> VBUS (Pin 40)
GND (black)        -> GND (Pin 38)
TXD (yellow)       -> GPIO9 (Pin 12)
RXD (green)        -> GPIO8 (Pin 11)
```

> [!IMPORTANT]
> The PMS5003 requires 5V power (VBUS) for its internal fan and laser. Its UART communication uses 3.3V logic levels, making it compatible with the Pico 2's GPIO pins. The sensor operates at 9600 baud by default.

#### ds18b20

Reads temperature from a DS18B20 Waterproof Temperature Sensor Probe over 1-Wire. Since the RP2350 lacks native open-drain output GPIO configuration in hardware, the example emulates open-drain by dynamically reconfiguring the GPIO direction between a low output and a pull-up input.

![DS18B20 Breadboard Wiring Layout](pico-DS18B20_bb.png)

```bash
cargo run --example ds18b20
```

**Wiring Schematic:**

```
                               Raspberry Pi Pico 2
                            +-----------------------+
                            |                       |
                            | [ ] 1      40 [ ] USB |
                            | [ ] 2      39 [ ]     |
                            | [ ] 3      38 [G]ND --+-------+ (black)
                            | [ ] 4      37 [ ]     |       |
                            | [ ] 5      36 [3]V3 --+---+   |
                            |  ...        ...       |   |   |
                            | [ ] 20     21 [ ] ----+---+---|---+ (white, GPIO16)
                            +-----------------------+   |   |   |
                                                        |   |   |
                                                        |   |   |
                    +-----------------------------+     |   |   |
                    |     DS18B20 Sensor / Probe  |     |   |   |
                    |      (Bottom/Flat Side)     |     |   |   |
                    |                             |     |   |   |
                    |     [GND]   [DAT]   [VCC]   |     |   |   |
                    +-------|-------|-------|-----+     |   |   |
                            |       |       |           |   |   |
                            |       +-------+--[5K1]----+   | (Pull-Up Resistor
                            |       |       |   Resistor    |  between DAT & VCC)
                            |       |       +---------------+ (red)
                            +-------|-----------------------+ (black)
                                    |
                                    +--------------------------- (white)
```

**Breadboard Layout Diagram:**

```
                         Breadboard Columns (e.g. Columns 14-16)
                         
             Column 16 (GND)    Column 15 (VCC)    Column 14 (DAT)
             +-------------+    +-------------+    +-------------+
             |             |    |             |    |             |
             | [GND Pin]   |    | [VCC Pin]   |    | [DAT Pin]   |  <-- Sensor Breakout Pins
             |             |    |             |    |             |
             | [GND Wire]  |    | [VCC Wire]  |    | [DAT Wire]  |  <-- To Pico (GND, 3V3, GPIO16)
             |   (black)   |    |    (red)    |    |   (white)   |
             |             |    |             |    |             |
             |             |    |             |    | [Resistor]  |  <-- Pull-Up Resistor connected
             +-------------+    +-------------+    +------|------+      between Column 14 (DAT)
                                                          |             and the Red (+) Power Rail
                                                          |
                                                    [Red (+) Rail]
```

> [!IMPORTANT]
> **Pull-up Resistor Required:**
> You MUST connect a **4.7kΩ to 5.1kΩ pull-up resistor** between the Data (yellow) line and VCC (red) line. Without it, the 1-Wire bus will not function.

> [!CAUTION]
> **Verify Your Sensor's Pinout Layout!**
> - A standalone TO-92 package sensor typically uses: **[GND] [DAT] [VCC]** (flat side facing you).
> - However, many pluggable breakout adapter boards use: **[GND] [VCC] [DAT]** (like the one in this example).
> Always check your specific hardware's markings! Wiring it incorrectly can cause the sensor to reverse-bias, heat up rapidly, and potentially damage the device.

#### dht11

Reads temperature and humidity from a DHT11 sensor using a single GPIO pin (GPIO16).

```bash
cargo run --example dht11 --release
```

**Wiring Schematic:**

```text
                     Raspberry Pi Pico 2             DHT11 Module
                   +---------------------+      +---------------------+
                   |                     |      |                     |
                   | GND (Pin 38) -------+----->| GND                 |
                   | 3V3 (Pin 36) -------+----->| VCC                 |
                   | GPIO16 (Pin 21) ----+----->| DAT (Data)          |
                   |                     |      |                     |
                   +---------------------+      +---------------------+
```

> [!IMPORTANT]
> **Pull-up Resistor:**
> - **If using a DHT11 module board:** It likely already has a built-in pull-up resistor. No extra component is needed.
> - **If using a bare 4-pin DHT11 sensor:** You must add an external 4.7kΩ to 10kΩ pull-up resistor between the DAT (Data) and VCC lines.
>
> **Release Mode Required:** Due to microsecond-level timing sensitivity of the DHT11 protocol, you must run this example in **release** mode.

### Display Examples

#### ssd1306

Displays a Rust logo image on a 128x64 SSD1306 OLED screen. This example is configured to use `I2C0`.

```bash
cargo run --example ssd1306
```

#### ssd1306_text

Demonstrates text rendering and drawing shapes on the OLED display.

```bash
cargo run --example ssd1306_text
```

**Wiring for SSD1306 Display:**

```
Display Pin -> RPi Pico 2
-----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (green) -> GPIO4 (Pin 6)
```

#### ssd1315

Displays a Rust logo image on a 128x64 SSD1315 OLED screen. This example is configured to use `I2C0`.

```bash
cargo run --example ssd1315
```

#### ssd1315_text

Demonstrates text rendering and drawing shapes on the OLED display.

```bash
cargo run --example ssd1315_text
```

**Wiring for SSD1315 Display:**

```
Display Pin -> RPi Pico 2
-----------    --------------
GND (black) -> GND
VCC (red)   -> 3.3V
SCL (yellow)-> GPIO5 (Pin 7)
SDA (green) -> GPIO4 (Pin 6)
```

#### gc9a01_spi

Displays images (Ferris and Rust logo) on a 240x240 round GC9A01 LCD display over SPI.

```bash
cargo run --example gc9a01_spi
```

#### gc9a01_spi_text

Demonstrates text rendering and drawing shapes on the GC9A01 round LCD display.

```bash
cargo run --example gc9a01_spi_text
```

**Wiring for GC9A01 Display (7-pin modules):**

```
          Raspberry Pi Pico 2
        +--------------------------+
        |                          |
        | [ ] 1   40 [ ] USB       |
        | [ ] 2   39 [ ]           |
        | [ ] 3   38 [G]ND --------+ (GND - black)
        | [ ] 4   37 [ ]           |
        | [ ] 5   36 [3]V3(OUT) ---+ (VCC - red)
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        | [ ]... 27 [G]PIO21 ------+ (RST - purple)
        | [ ]... 26 [G]PIO20 ------+ (DC - gray)
        | [ ]... 25 [G]PIO19 ------+ (SDA/MOSI - yellow)
        | [ ]... 24 [G]PIO18 ------+ (SCL/SCK - orange)
        | [ ]...  ...[ ]           |
        | [ ]... 22 [G]PIO17 ------+ (CS - green)
        | [ ]...  ...[ ]           |
        +--------------------------+
               |   |   |   |   |   |   |
               |   |   |   |   |   |   |
        +------|---|---|---|---|---|---|-------+
        |      G   V   S   S   D   C   R      |
        |      N   C   C   D   C   S   S      |
        |      D   C   L   A           T      |
        |                                     |
        |  GC9A01 240x240 Round LCD Display   |
        +------------------------------------- +
```

**Connections:**

- **GND (black wire):** Connects to any `GND` pin on the Pico 2 (Pin 38).
- **VCC (red wire):** Connects to the `3V3(OUT)` pin on the Pico 2 (Pin 36).
- **SCL (orange wire):** Connects to `GPIO18` (Pin 24) - SPI0 Clock.
- **SDA (yellow wire):** Connects to `GPIO19` (Pin 25) - SPI0 TX (MOSI).
- **DC (gray wire):** Connects to `GPIO20` (Pin 26) - Data/Command select.
- **CS (green wire):** Connects to `GPIO17` (Pin 22) - Chip Select.
- **RST (purple wire):** Connects to `GPIO21` (Pin 27) - Reset.

**Note:** Despite having pins labeled SCL/SDA, this is an SPI display (not I2C). The DC and CS pins confirm it's SPI - SCL=clock, SDA=MOSI.

#### st7735s_spi

Displays images (Ferris and Rust logo) on an 80x160 ST7735S LCD display (Waveshare 0.96 inch module) over SPI.

```bash
cargo run --example st7735s_spi
```

#### st7735s_spi_text

Demonstrates text rendering and drawing shapes on the ST7735S LCD display.

```bash
cargo run --example st7735s_spi_text
```

#### dino_game

The classic Chrome Dino Game ported to the Pico 2. Uses the ST7735S display and an external push button for controls.

![Dino Game Demo](dino_game_demo.gif)

```bash
cargo run --example dino_game
```

**Wiring for Dino Game:**

This example uses the **Waveshare 0.96" ST7735S LCD** and an **External Push Button** (e.g., Adafruit #4431).

| Component | Pin Label | Pico Pin | GPIO |
|-----------|-----------|----------|------|
| **Display**| VCC      | Pin 36   | 3.3V |
|           | GND       | Pin 38   | GND  |
|           | DIN (MOSI)| Pin 25   | 19   |
|           | CLK (SCK) | Pin 24   | 18   |
|           | CS        | Pin 22   | 17   |
|           | DC        | Pin 26   | 20   |
|           | RST       | Pin 27   | 21   |
|           | BL        | Pin 19   | 14   |
| **Button** | Signal    | Pin 20   | 15   |
|           | VCC       | Pin 36   | 3.3V |
|           | GND       | Pin 38   | GND  |

**Wiring for ST7735S Display (Waveshare 0.96 inch):**

```
          Raspberry Pi Pico 2
        +--------------------------+
        |                          |
        | [ ] 1   40 [ ] USB       |
        | [ ] 2   39 [ ]           |
        | [ ] 3   38 [G]ND --------+ (GND - black)
        | [ ] 4   37 [ ]           |
        | [ ] 5   36 [3]V3(OUT) ---+ (VCC - red)
        | [ ]...  ...[ ]           |
        | [ ]...  ...[ ]           |
        | [ ]... 27 [G]PIO21 ------+ (RST - purple)
        | [ ]... 26 [G]PIO20 ------+ (DC - gray)
        | [ ]... 25 [G]PIO19 ------+ (DIN/MOSI - yellow)
        | [ ]... 24 [G]PIO18 ------+ (CLK/SCK - orange)
        | [ ]...  ...[ ]           |
        | [ ]... 22 [G]PIO17 ------+ (CS - green)
        | [ ]...  ...[ ]           |
        | [ ]... 19 [G]PIO14 ------+ (BL - white, optional)
        | [ ]...  ...[ ]           |
        +--------------------------+
               |   |   |   |   |   |   |   |
               |   |   |   |   |   |   |   |
        +------|---|---|---|---|---|---|---|------+
        |      G   V   C   D   D   R   B         |
        |      N   C   L   I   C   S   L         |
        |      D   C   K   N       T             |
        |                                        |
        |  Waveshare 0.96" ST7735S LCD (80x160)  |
        +----------------------------------------+
```

**Connections:**

- **GND (black wire):** Connects to any `GND` pin on the Pico 2 (Pin 38).
- **VCC (red wire):** Connects to the `3V3(OUT)` pin on the Pico 2 (Pin 36).
- **CLK (orange wire):** Connects to `GPIO18` (Pin 24) - SPI0 Clock.
- **DIN (yellow wire):** Connects to `GPIO19` (Pin 25) - SPI0 TX (MOSI).
- **DC (gray wire):** Connects to `GPIO20` (Pin 26) - Data/Command select.
- **CS (green wire):** Connects to `GPIO17` (Pin 22) - Chip Select.
- **RST (purple wire):** Connects to `GPIO21` (Pin 27) - Reset.
- **BL (white wire):** Connects to `GPIO14` (Pin 19) - Backlight (optional, can connect to 3.3V).

#### newxie_thermometer

Displays a graphical thermometer and live sensor data on an Adafruit 1.14" 240x135 Color Newxie TFT Display using data from a BMP580 pressure and temperature sensor.

```bash
cargo run --example newxie_thermometer
```

**Wiring for Newxie Thermometer (BMP580 + ST7789 TFT):**

| Component | Pin | Pico Pin | GPIO |
|-----------|-----|----------|------|
| **BMP580**| SDA | Pin 6    | 4    |
|           | SCL | Pin 7    | 5    |
| **ST7789**| SCK | Pin 24   | 18   |
|           | MOSI| Pin 25   | 19   |
|           | CS  | Pin 22   | 17   |
|           | DC  | Pin 26   | 20   |
|           | RST | Pin 27   | 21 (Optional) |
|           | BL  | Pin 19   | 14 (Optional) |

#### max7219_8x8_matrix

Cycles through **20 different animations** (Pong, Bouncing Ball, Game of Life, etc.) on an 8x8 LED matrix over SPI.

```bash
cargo run --example max7219_8x8_matrix --release
```

**Wiring for MAX7219 8x8 Matrix:**

| Matrix Pin | Pico Pin         | Function / GPIO |
|------------|------------------|-----------------|
| **VCC**    | 5V (Pin 40)      | 5V Power (VBUS) |
| **GND**    | GND (Pin 38)     | Ground          |
| **DIN**    | GPIO3 (Pin 5)    | SPI0 TX (MOSI)  |
| **CS**     | GPIO5 (Pin 7)    | Chip Select     |
| **CLK**    | GPIO2 (Pin 4)    | SPI0 SCK (Clock)|

#### epdk

 Displays images (Ferris and Rust), text, and shapes on a Pervasive Displays E-Paper Display Pico Kit (EPDK) using the EXT3-1 board.

![EXT3-1 Breadboard Wiring Layout](ext3_1_pico2_bb.png)

 ```bash
 cargo run --example epdk
 ```

 **Wiring for EPDK (EXT3-1) with 10-way rainbow cable:**

 | Pico Pin       | Cable Color | EXT3 Pin / Function |
 |----------------|-------------|---------------------|
 | 3V3 (Pin 36)   | **Black**   | 1 / VCC             |
 | GPIO18 (Pin 24)| **Brown**   | 2 / SCK (SPI Clock) |
 | GPIO13 (Pin 17)| **Red**     | 3 / BUSY            |
 | GPIO12 (Pin 16)| **Orange**  | 4 / DC (Data/Cmd)   |
 | GPIO11 (Pin 15)| **Yellow**  | 5 / RST (Reset)     |
 | GPIO16 (Pin 21)| **Green**   | 6 / MISO            |
 | GPIO19 (Pin 25)| **Blue**    | 7 / MOSI            |
 | NC             | **Violet**  | 8 / FCSM (Flash CS) |
 | GPIO17 (Pin 22)| **Grey**    | 9 / ECSM (Display CS)|
 | GND (Pin 38)   | **White**   | 10 / GND            |

 **Note:** On the EXT3-1 board, Pin 9 (ECSM) is the Chip Select for the E-Paper Display. Pin 8 (FCSM) connects to the onboard Flash and is left unconnected in this example.

#### pdi_e2266ks0c1

Displays images (Ferris and Rust logos), shapes, and text on a Pervasive Displays E2266KS0C1 2.66" Monochrome E-Paper Display using the [`epdsi`](https://github.com/melastmohican/epdsi) driver library. Demonstrates both **Normal Full Refresh** and **Fast Differential Refresh** modes.

```bash
cargo run --example pdi_e2266ks0c1
```

**Wiring for E2266KS0C1 / EPDK:** Same as `epdk`.

> [!IMPORTANT]
> **EXT3-1 J3 Jumper Configuration:**
> Ensure the **J3 jumper** on the EXT3-1 board is **OPEN** (selecting the 10 µH inductor path for panels $\le 3.7"$, e.g. 2.66" `E2266KS0C1`). If J3 is closed (47 µH path for large screens), the onboard DC-DC booster chokes during current bursts, causing voltage sags and busy-wait hangs.

#### pdi_e2290ks0f1

Displays images (Ferris and Rust logos), shapes, and text on a Pervasive Displays E2290KS0F1 2.90" Monochrome E-Paper Display (Driver F COG) using the [`epdsi`](https://github.com/melastmohican/epdsi) driver library. Demonstrates both **Normal Full Refresh** and **Fast Differential Refresh** modes.

```bash
cargo run --example pdi_e2290ks0f1
```

**Wiring for E2290KS0F1 / EPDK:** Same as `epdk`.

> [!IMPORTANT]
> **EXT3-1 J3 Jumper Configuration:**
> Ensure the **J3 jumper** on the EXT3-1 board is **OPEN** (selecting the 10 µH inductor path for panels $\le 3.7"$, e.g. 2.9" `E2290KS0F1`). If J3 is closed (47 µH path for large screens), the onboard DC-DC booster chokes during current bursts, causing voltage sags and busy-wait hangs.

#### pdi_e2154qs0f1

Displays images (Ferris and Rust logos), shapes, and text with Red and Yellow color accents on a Pervasive Displays E2154QS0F1 1.54" Quad-Color (BWRY / Spectra-4 Driver F COG, 152×152) E-Paper Display using the [`epdsi`](https://github.com/melastmohican/epdsi) driver library. Handles bit-banged 3-wire OTP register data read and 2bpp packed BWRY frame buffers (5,776 bytes).

```bash
cargo run --example pdi_e2154qs0f1
```

**Wiring for E2154QS0F1 / EPDK:** Same as `epdk`.

> [!IMPORTANT]
> **EXT3-1 J3 Jumper Configuration:**
> Ensure the **J3 jumper** on the EXT3-1 board is **OPEN** (selecting the 10 µH inductor path for small panels $\le 3.7"$, e.g. 1.54" `E2154QS0F1`). If J3 is closed (47 µH path for large screens), the onboard DC-DC booster chokes during current bursts, causing voltage sags and busy-wait hangs.

#### pdi_e2417qs0a3

Displays images (Ferris and Rust logos), shapes, and text with Red and Yellow color accents on a Pervasive Displays E2417QS0A3 4.20" Quad-Color (BWRY / Spectra-4 Driver A COG, 400×300) E-Paper Display using the [`epdsi`](https://github.com/melastmohican/epdsi) driver library. Handles bit-banged 3-wire OTP register data read and 2bpp packed BWRY frame buffers (30,000 bytes).

```bash
cargo run --example pdi_e2417qs0a3
```

**Wiring for E2417QS0A3 / EPDK:** Same as `epdk`.

> [!IMPORTANT]
> **EXT3-1 J3 Jumper Configuration:**
> Ensure the **J3 jumper** on the EXT3-1 board is **CLOSED** (selecting the 47 µH inductor path required for large panels $> 3.7"$, e.g. 4.2" `E2417QS0A3`). If J3 is left open (10 µH path for small screens), the onboard DC-DC booster chokes during current bursts, causing voltage sags and busy-wait hangs.

#### jd79661_zjy122250_epd

Displays images (Ferris logo), shapes, and text with Red and Yellow color accents on a Good Display ZJY122250-0213AJH-E5 2.13" 4-Color (Black/White/Yellow/Red, 122×250) E-Paper Display using the `Jd79661Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html). Before the refresh it reads the panel's `R70H` revision register and logs which unit it is (`09 01 01` on the Adafruit `ZJY122250` unit; an F52 unit reads `09 02 01` or `89 02 01` and the log says to use `jd79676_gdey0213f52_epd`). It needs `epdsi` 0.8.1 or later for the read. Verified on a Pico 2 (RP2350) with an Adafruit unit on 12 Oct 2026: `R70H` read `09 01 01`.

![DESPI-C02 Breadboard Wiring Layout](despi_c02_154_pico2_bb.png)

```bash
cargo run --example jd79661_zjy122250_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### jd79661_gdey029f52_epd

Draws two pages on a Good Display GDEY029F52 2.9" 4-Color (Black/White/Yellow/Red, 128×296) E-Paper Display using the `Jd79661Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html). Page 1 is a geometry check (border, red corner square, black, yellow and red bands). Page 2 is the usual demo page with a colour bar, Ferris and Rust logos. There is a 20 s rest between the two full refreshes, and each takes about 16 s, so don't loop it. Before the refresh it reads the panel's `R70H` revision register and logs which unit it is (`83 02 01` on the `029SW-F52-B2` unit).

> **Note:** Check the rear sticker. A `GDEY029F51H` (JD79667, 168×384) is a different product and won't draw correctly with this example. A unit ordered as an F51H arrived here with the F52 sticker. This example needs the `GDEY029F52` panel type, which is newer than `epdsi` 0.10.1. Verified on a Pico 2 (RP2350) on 5 Nov 2026: `R70H` read `83 02 01` and both pages drew cleanly.

```bash
cargo run --example jd79661_gdey029f52_epd
```

Wiring is identical to `jd79661_zjy122250_epd` above.

#### jd79667_gdey029f51h_epd

Draws two pages on a Good Display GDEY029F51H 2.9" 4-Color (Black/White/Yellow/Red, 168×384) E-Paper Display using the `Jd79667Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver. Page 1 is a geometry check (border, red corner square, black, yellow and red bands), page 2 is the usual demo page. Each full refresh takes about 16 s, so don't loop it. Before the refresh it reads the panel's `R70H` revision register and logs which unit it is (`85 02 01` on the `029SW-F51H-B2` unit).

> **Note:** Check the rear sticker. A `GDEY029F52` (JD79661, 128×296) is a different product and won't draw correctly with this example. The F51H flex tail has its contacts on the rear face, so a top-contact-only 24-pin socket needs a Type-D (opposite-side) FFC cable. Needs `epdsi` 0.10.5 or later.

```bash
cargo run --example jd79667_gdey029f51h_epd
```

Wiring is identical to `jd79661_gdey029f52_epd` above.

#### uc8179_gdey075t7_epd

Drives a 7.5" 800x480 monochrome panel (Good Display `GDEY075T7`, here a SeekInk `HINK-T075A04-A0` module from Seeed, SKU 104990861) with `Uc8179Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver. Ten screens in one run, each labelled `step N of 10` in a bottom band whose bar fills the full width: a full refresh, a fast refresh, a base map, a whole-frame partial update, then six windowed partial updates in which the two logos swap places so there is something large to redraw. Measured on a Pico 2: about 3.8 s for a full refresh and 850 ms for a partial one. Check which face of the flex carries the contacts against your adapter's socket. Needs `epdsi` 0.10.6 or later.

```bash
cargo run --example uc8179_gdey075t7_epd
```

Wiring is identical to `jd79667_gdey029f51h_epd` above.

#### uc8179_gdey075t7_gray4_epd

The same panel in 4-level grayscale (`Uc8179RefreshMode::Gray4`): a swatch screen and a concentric-rectangle screen in Black, Dark, Light and White. The mode uses the chip's built-in waveform, with no LUT upload, and takes the two planes with `Gray4Polarity::ADAFRUIT_SSD1677`. Each refresh takes about 4 s. Needs `epdsi` 0.10.6 or later.

```bash
cargo run --example uc8179_gdey075t7_gray4_epd
```

#### uc8179_gdey075t7_macpaint

Port of upiir's "hello" handwriting animation to the same 7.5" panel, like `ssd1677_gdeq0426t82_macpaint` for the 4.26". It shows the MacPaint canvas, switches to the partial profile and draws the 361-point stroke with windowed partial updates. A UC8179 partial refresh takes about 850 ms whatever the window size, so the example groups 5 points per update (73 updates, about a minute). Set `POINTS_PER_UPDATE` to 1 for the original one-point behaviour, which takes about five minutes. Needs `epdsi` 0.10.6 or later.

```bash
cargo run --release --example uc8179_gdey075t7_macpaint
```



#### jd79676_gdey0213f52_epd

Displays images (Ferris logo), shapes, and text with Red and Yellow color accents on a Good Display GDEY0213F52 2.13" 4-Color (Black/White/Yellow/Red, 122×250) E-Paper Display using the `Jd79676Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The GDEY0213F52 (JD79676A) carries the same `FPC-J002` ribbon stamp as the GDEY0213F51 (JD79661). Check the rear sticker (`0213SW-F52-B2`) to pick between this example and `jd79661_zjy122250_epd`. A full refresh takes about 11 s per the datasheet (15.9 s measured on an RP2040). This example needs `epdsi` 0.7 or newer. Verified on a Pico 2 (RP2350). Before the refresh it reads the panel's `R70H` revision register and logs which unit it is. A second phase refreshes again with `Jd7966xRefreshMode::Fast` and prints both times; that phase needs `epdsi` 0.8.1 or later. Verified on a Pico 2 (RP2350) with a Good Display unit on 12 Oct 2026: `R70H` read `89 02 01`, Full 15927 ms, Fast 10950 ms.

```bash
cargo run --example jd79676_gdey0213f52_epd
```

Wiring is identical to `jd79661_zjy122250_epd` above.

#### ist7163_gdem037f51_epd

Displays shapes, color swatches, the Ferris and Rust logos, and text on a Good Display GDEM037F51 3.7" 4-Color (Black/White/Yellow/Red, 240×416) E-Paper Display, sold by Waveshare as the *3.7inch e-Paper (G)*, using the `Ist7163Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The IST7163 is not the JD79661 family: PWR and BTST differ in length and the init runs two test-mode register banks, so `Jd79661Controller` does not drive this panel. Full refresh only, about 20 s. This example needs the `epdsi` release that adds `Ist7163Controller` (0.7.1). Verified on a Pico 2 (RP2350).

```bash
cargo run --example ist7163_gdem037f51_epd
```

Wiring is identical to `jd79661_zjy122250_epd` above.

#### ssd2681_gdem0154f61h_epd

Displays a frame on a Good Display GDEM0154F61H 1.54" 4-Color (Black/White/Yellow/Red, 200×200, rear marking `0154SW-F61H-B2`) E-Paper Display using `Ssd2681Controller` from the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html). Not the same panel as `GDEM0154F51H`: different IC and init. Phase 1 refreshes with `Ssd2681RefreshMode::Full`, phase 2 relabels the footer and refreshes with `Fast`, and both are timed in the log. Needs `epdsi` 0.9.2 or later. Measured on 17 Oct 2026: Full 20588 ms and Fast 12338 ms with the blocking API on an XIAO ESP32-C3, and 20597 ms and 12343 ms with the async API on a Pico 2, with clean colours. This blocking Pico 2 example, run on 17 Oct 2026, measured 20601 ms and 12346 ms.

```bash
cargo run --example ssd2681_gdem0154f61h_epd
```

Wiring is identical to `jd79660_gdem0154f51h_epd` below.

#### jd79660_gdem0154f51h_epd

Displays a static frame on a Good Display GDEM0154F51H 1.54" 4-Color (Black/White/Yellow/Red, 200×200) E-Paper Display, sold by Waveshare as the *1.54inch e-Paper (G)* module, using the `Jd79660Controller` from the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** `Jd79660Controller` shares its SPI register table with `Jd79661Controller` (both wrap `Jd7966xController`), differing only in which registers `init_sequence` writes.

```bash
cargo run --example jd79660_gdem0154f51h_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1681_gdem0154z90_epd

Displays full Tri-Color (Black/White/Red) shapes, text, and logos (Ferris & Rust), followed by a multi-step partial *window* refresh loop that repaints only the bottom status band with a Black/Red progress bar, on a Dalian Good Display GDEM0154Z90 1.54" Tri-Color (200×200) E-Paper Display using the `Ssd1681Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** Tri-Color panels have no fast/differential waveform — the red pigment requires the long OTP waveform, so every update takes ~14 s. The SSD1681 fast-LUT trigger (`0x22 = 0xFC`) that gives sub-second updates on monochrome panels is not usable here. For genuine fast partial refresh see `pdi_e2266ks0c1` / `pdi_e2290ks0f1`, which drive monochrome Pervasive Displays panels in differential mode.

```bash
cargo run --example ssd1681_gdem0154z90_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1681_gdem0154z90_tri_epd

Full-parity companion to `ssd1681_gdem0154z90_epd` — same two phases, same content, same timing, same hardware — but drawn entirely through `PageBufferPair`/`TriColor` instead of two separate `PageBuffer`s and panel-specific `BinaryColor::On`/`Off` polarity choices. Exists to prove the draw-target API can do everything the manual approach does.

```bash
cargo run --example ssd1681_gdem0154z90_tri_epd
```

Same wiring as `ssd1681_gdem0154z90_epd` above.


#### ssd1680_gdem0213b74_epd

Displays a full monochrome frame (Ferris and Rust logos, header, and text labels) followed by a fast *differential* partial-window refresh loop that swaps the Ferris and Rust logos on every pass and advances a progress bar, repainting only the content band while the header above it stays untouched, and a final full-waveform cleanup pass, on a Dalian Good Display GDEM0213B74 2.13" Monochrome (122×250) E-Paper Display using the `Ssd1680Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The panel is 122 pixels wide, which is not a byte multiple. The SSD1680 addresses RAM in whole bytes and expects 16 bytes per row, so the frame buffer is sized `WIDTH.div_ceil(8) * HEIGHT`; pixels at x = 122..127 fall in the off-panel padding and are clipped. Because the panel is monochrome, the built-in fast LUT gives a genuine sub-second partial update — unlike the tri-color `ssd1681_gdem0154z90_epd`. The shortened differential waveform leaves the ink lighter than a full refresh does, so Phase 3 runs a full-waveform cleanup pass over the same band to restore even density.

```bash
cargo run --example ssd1680_gdem0213b74_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1680_gdem0213b74_gray4_epd

Companion to `ssd1680_gdem0213b74_epd`. Same board, panel and wiring, but drives the panel's **4-level grayscale** mode (White/Light/Dark/Black) instead of plain 1-bit monochrome. Two static screens: a title/subtitle banner over a 4-band swatch (single-letter labels sized for this panel's narrower 122px width), then three concentric rounded rectangles.

> **Note:** `GDEM0213B74::GRAY4` is **not** Adafruit's own product-page default mode for this breakout. It is transcribed verbatim from Adafruit_EPD's `ThinkInk_213_Grayscale4_MFGN` reference driver, and is byte-identical to the already-shipped `GDEY0266T90::GRAY4` bundle (confirmed by direct byte comparison, not assumed). Confirmed rendering four distinct gray levels on this board.

```bash
cargo run --example ssd1680_gdem0213b74_gray4_epd
```

Same wiring as `ssd1680_gdem0213b74_epd` above.


#### ssd1680_gdey0213b74_epd

Same three-phase content as `ssd1680_gdem0213b74_epd` (full frame, differential partial-window loop with the logos swapping, full-waveform cleanup pass), on the newer Good Display GDEY0213B74 2.13" Monochrome (122×250, flex `FPC-A002`) using the `Ssd1680Controller`. Needs `epdsi` 0.10.4 or later. Verified on this board on 3 Dec 2026: all four border sides intact and no RAM shift.

```bash
cargo run --example ssd1680_gdey0213b74_epd
```

Wiring: same as `ssd1680_gdem0213b74_epd` above.


#### ssd1680_gdey0213b74_gray4_epd

Companion to `ssd1680_gdey0213b74_epd`: the 4-level grayscale mode (White/Light/Dark/Black) on the GDEY0213B74, with the same two screens as `ssd1680_gdem0213b74_gray4_epd`. The `GRAY4` bundle is the Adafruit_EPD one shared with `GDEM0213B74`. Four distinct tones confirmed on this board, 3 Dec 2026.

```bash
cargo run --example ssd1680_gdey0213b74_gray4_epd
```

Wiring: same as `ssd1680_gdem0213b74_epd` above.


#### uc8253_gdey037t03_epd

Displays a full monochrome frame (Ferris and Rust logos side by side, header, and text labels), then a partial-window refresh loop that swaps the two logos on every pass and advances a progress bar while the header above the band stays untouched, and finally a full-waveform cleanup pass, on a Dalian Good Display GDEY037T03 3.7" Monochrome (240×416) E-Paper Display using the `Uc8253Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The UC8253 differs from the SSD16xx family used by the other `epdsi` examples. Its two RAM banks are *old/new planes* rather than colors — `ColorChannel::BlackWhite` is `WRITE_NEW_DATA` (`0x13`) and `ColorChannel::RedYellow` is `WRITE_OLD_DATA` (`0x10`) — and the partial window must be re-opened around every RAM write and again around the refresh. BUSY is active-**LOW** on this panel, so the GPIO takes a pull-up rather than a pull-down. Buffer coordinates map directly to the panel with the FPC ribbon at the bottom; no rotation or mirroring is applied.

> **Note:** The partial waveform leaves faint ghosting behind, which the Phase 3 full-waveform pass clears.

```bash
cargo run --example uc8253_gdey037t03_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### uc8151d_gdew0215t12_epd

Runs the `Uc8151dController` on a Good Display GDEW0215T12 2.15" Monochrome (112×208) E-Paper Display, via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html). Draws a header, the Rust and Ferris logos and two text labels with a full refresh on the OTP waveform, re-initialises with the `Partial` profile, repaints a 32-row counter band with a whole-frame partial and then two windowed partials (four held screens, 10 s each, so each can be photographed), and finally enters deep sleep.

> **Note:** Bench verified with the blocking API on an XIAO ESP32-C3 with the Seeed ePaper Driver Board (see `xiao-esp32c3-blinky`). Also ran to completion on this Pico 2 and DESPI-C02 rig. Needs `epdsi` 0.9.1 or later. BUSY is active-**LOW**, so the GPIO takes a pull-up. The SPI clock is 4 MHz, not the 16 MHz of the other examples: this chip's serial write cycle is at least 100 ns, so 10 MHz is the ceiling.

```bash
cargo run --example uc8151d_gdew0215t12_epd
```

Wiring is the same as `uc8253_gdey037t03_epd` above.


#### uc8175_gdew0102i4fc_epd

Runs the `Uc8175Controller` on a Good Display GDEW0102I4FC 1.02" Monochrome (80×128) E-Paper Display, via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on a Good Display `DESPI-C102` adapter board (30-pin FPC). Clears the panel to white, then draws a header with the Rust and Ferris logos, using two full refreshes, and enters deep sleep.

> **Note:** Bench verified with the blocking API on this Pico 2 and on an XIAO ESP32-C3 (see `xiao-esp32c3-blinky`), 2 Nov 2026. Needs `epdsi` 0.9.5 or later. BUSY is active-**LOW**, so the GPIO takes a pull-up. The SPI clock is 4 MHz. This panel has no partial refresh. If the panel shows only noise, reseat the 30-pin FPC.

```bash
cargo run --example uc8175_gdew0102i4fc_epd
```

Wiring is the same as `uc8253_gdey037t03_epd` above, minus MISO, on the `DESPI-C102`.


#### uc8253_se0352n14_epd

Displays a white | black | red panel test, then a full Tri-Color frame (Rust logo in black, Ferris logo in red, header, text labels, and a red accent bar), on a Waveshare 3.52" e-Paper (B) SE0352N14-TNG-A0 Tri-Color (240×360) E-Paper Display using the `Uc8253Controller` in its `Uc8253Variant::Se0352n14` profile via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The variant is not optional. This panel shares the UC8253 with the `GDEY037T03` above but disagrees with it on almost everything: the Black/White plane is `WRITE_OLD_DATA` (`0x10`) and red is `WRITE_NEW_DATA` (`0x13`) — **swapped** — and ink is a *set* bit with `0x00` meaning white in **both** planes, the opposite of the monochrome panel's `0xFF`. `PageBuffer` treats a cleared bit as ink, so both buffers start at `0x00` and everything is drawn with `BinaryColor::Off`. Picking the default `Gdey037t03` profile renders inverted or blank rather than erroring.

> **Note:** Full refresh only, roughly 16–20 s per frame — the red pigment has no differential waveform, so `Uc8253RefreshMode` is ignored and no `set_window` call is made. Waveshare specify **at least 180 s between refreshes** and at least one refresh every 24 h; do not loop this panel. The panel test runs first so the display is left showing the picture, matching the other examples here.

> **Note:** This panel's native `(0,0)` is top-left with the FPC ribbon at the **top**, the opposite of the other panels here, so the example applies `DisplayRotation::Rotate180` and renders with the ribbon at the bottom like everything else.

```bash
cargo run --example uc8253_se0352n14_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### uc8253_se0352n14_tri_epd

Full-parity companion to `uc8253_se0352n14_epd` — same two phases, same content, same hardware — but drawn entirely through `PageBufferPair`/`TriColor` instead of two separate `PageBuffer`s and the panel-specific `INK = BinaryColor::Off` alias.

> **Note:** `PlanePolarity::UC8253` replaces the panel-specific ink constants: this is the one panel `epdsi` ships where *both* planes are inverted, unlike SSD168x where only the accent plane is.

```bash
cargo run --example uc8253_se0352n14_tri_epd
```

Same wiring as `uc8253_se0352n14_epd` above.


#### ssd1680_gdey0266z90_epd

Demonstrates every refresh mode the SSD1680 exposes for a Tri-Color panel, on a Good Display GDEY0266Z90 2.66" Tri-Color (Black/White/Red, 152×296) E-Paper Display using the `Ssd1680Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html): `Full`, a partial *window* loop, `FastFull` (timed against `Full`), and `BaseMap`/`Partial` at their real (non-differential, on colour glass) cost.

> **Note:** Tri-color (BWR) panels have **no fast/differential waveform** — the red pigment needs the long OTP waveform, so every full update takes ~18-20 s. Measured here (DKE glass): `Full` 20.0 s, `FastFull` 16.2 s (~19% faster), `BaseMap`/`Partial` ~19.9 s (not differential on this panel — do not port the monochrome differential idiom here). Waveshare recommend at least 180 s between refreshes; this example ignores that deliberately to demonstrate every mode back to back — do not loop it or model production pacing on it.

```bash
cargo run --example ssd1680_gdey0266z90_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1680_gdey0266z90_tri_epd

Full-parity companion to `ssd1680_gdey0266z90_epd` — same four phases, same content, same timing measurements, same hardware — but drawn entirely through `PageBufferPair`/`TriColor` instead of two separate `PageBuffer`s and panel-specific ink polarity choices.

```bash
cargo run --example ssd1680_gdey0266z90_tri_epd
```

Same wiring as `ssd1680_gdey0266z90_epd` above.


#### ssd1677_gdeq0426t82_epd

Displays a full monochrome frame (4×-scaled Ferris and Rust logos stacked vertically, a header bar, and text labels), then a differential refresh loop that swaps the two logos on every pass and advances a progress bar, and finally a full-waveform cleanup pass, on a Dalian Good Display GDEQ0426T82 4.26" Monochrome (800×480) E-Paper Display using the `Ssd1677Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** The panel's native RAM layout is 800×480 landscape with the origin at the end away from the FPC ribbon. The example renders **portrait, 480×800, ribbon at the bottom** — matching the other `epdsi` examples here — by applying `DisplayRotation::Rotate270` to the `PageBuffer`, so logical `(x, y)` maps to RAM `(y, 479 - x)`. Because a 90° rotation turns a logical horizontal band into a *vertical* strip of controller RAM, the banded sub-buffer trick used by the smaller examples does not apply; Phase 2 re-sends the whole frame instead, exactly as GxEPD2's `refresh(true)` does. The differential waveform still only moves pixels that actually changed, so the header stays rock steady.

> **Note:** Separately, this panel's gates are wired in reverse and the SSD1677 has no gate-scan-direction bit, so `Ssd1677Controller` flips the Y axis in software using Y-decrement data entry mode. That is transparent to callers.

> **Note:** 800 px is byte-aligned, so the full frame is exactly 48,000 bytes and lives on the stack. `trigger_refresh` busy-spins with no delay, so the Phase 1 full update blocks for several seconds; the Phase 2 differential updates (`0x22 = 0xFC`) are much quicker.

```bash
cargo run --example ssd1677_gdeq0426t82_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1680_gdey0266t90_epd

Displays a full monochrome frame (header, side-by-side Ferris/Rust logos, footer labels, status line), then a fast *differential* partial-window refresh loop over the content band that swaps the two logos and advances a progress bar, and finally a full-waveform cleanup pass, on a Good Display GDEY0266T90 / Waveshare 2.66" e-Paper (152×296) Monochrome Display using the `Ssd1680Controller` via the [`epdsi`](https://github.com/melastmohican/epdsi) driver library on the [Good Display DESPI-C02 adapter board](https://www.good-display.com/product/516.html).

> **Note:** A different, monochrome-only panel from the Tri-Color `GDEY0266Z90` this repo's `ssd1680_gdey0266z90_epd` example drives — same nominal size and controller, not a config of the color one. Genuinely fast: real Full and Partial (differential) refresh, unlike the Tri-Color sibling.

```bash
cargo run --example ssd1680_gdey0266t90_epd
```

| Pico 2 Pin       | DESPI-C02 Pin / Function |
|------------------|--------------------------|
| 3V3 (Pin 36)     | VCC                      |
| GND (Pin 38)     | GND                      |
| GPIO11 (Pin 15)  | RST                      |
| GPIO12 (Pin 16)  | DC                       |
| GPIO13 (Pin 17)  | BUSY                     |
| GPIO16 (Pin 21)  | MISO                     |
| GPIO17 (Pin 22)  | CS                       |
| GPIO18 (Pin 24)  | SCK                      |
| GPIO19 (Pin 25)  | MOSI                     |


#### ssd1680_gdey0266t90_gray4_epd

Companion to `ssd1680_gdey0266t90_epd` — same board, panel and wiring, but drives the panel's **4-level grayscale** mode (White/Light/Dark/Black) instead of plain 1-bit monochrome. Two static screens: a title/subtitle banner over a 4-band swatch, then four concentric rounded rectangles alternating gray levels.

> **Note:** `GDEY0266T90::GRAY4` is **not** Good Display/Waveshare material — Waveshare's own spec lists 2 grayscale levels. It is transcribed verbatim from Adafruit_EPD's `ThinkInk_266_Grayscale4_MFGN` reference driver. Confirmed rendering four distinct gray levels on this board via `epdsi`'s own from-scratch, init-once port.

```bash
cargo run --example ssd1680_gdey0266t90_gray4_epd
```

Same wiring as `ssd1680_gdey0266t90_epd` above.


#### ssd1685_gdey0266t90h_epd

Drives the Good Display GDEY0266T90H, a 2.66" 184x360 monochrome panel behind an **SSD1685**, through `Ssd168xController` with `Ssd168xVariant::Ssd1685`. Same three-phase shape as `ssd1680_gdey0266t90_epd`: a full frame, a differential partial-window loop that swaps the Ferris and Rust logos, then a full-waveform cleanup pass.

> **Note:** A different glass from `GDEY0266T90` (SSD1685, not SSD1680), so it needs the `Ssd1685` variant; the wrong variant renders badly rather than erroring. Needs `epdsi` 0.8.0 or later, so this repo carries a temporary `[patch.crates-io]` path override until that release. Hardware-verified on the Pico 2 (RP2350), 11 Oct 2026, for Phases 1 to 3. A Phase 4 `FastFull` pass on a full-frame redraw measured **1678 ms against 1191 ms for Full** on this board, so on this panel at room temperature it is slower, not faster.

```bash
cargo run --example ssd1685_gdey0266t90h_epd
```

Same wiring as `ssd1680_gdey0266t90_epd` above.


#### ssd1683_gdey042t81_epd

Drives the Good Display GDEY042T81, a 4.2" 400x300 monochrome panel behind an **SSD1683**, through `Ssd168xController` with `Ssd168xVariant::Ssd1683`. Four phases: a full frame, a differential partial-window loop that swaps the Ferris and Rust logos, a full-waveform cleanup pass, then a `FastFull` redraw timed against Phase 1.

> **Note:** Not the `GDEY042T81-FL02` front-light variant. Needs `epdsi` 0.10.1 or later. Hardware-verified on the Pico 2 (RP2350), 4 Nov 2026: **Full 1585 ms, Partial 411 ms, FastFull 1666 ms**, so `FastFull` is slower than `Full` on this panel at room temperature.

```bash
cargo run --example ssd1683_gdey042t81_epd
```

Same wiring as `ssd1680_gdey0266t90_epd` above.


#### ssd1683_gdey042t81_gray4_epd

Companion to `ssd1683_gdey042t81_epd`: same board, panel and wiring, but 4-level grayscale through `Ssd168xRefreshMode::Gray4Otp`, the SSD1683's built-in waveform with no LUT upload. Same two screens as the other Gray4 examples (banner and swatch, then concentric rings), in the panel's native 400x300 landscape.

> **Note:** Unlike the Adafruit-sourced Gray4 examples, this sequence comes from Good Display's own demo (`EPD_HW_Init_4G`, `EPD_Update_4G`). Hardware-verified on the Pico 2 (RP2350), 4 Nov 2026: both screens render correctly with the swatches in order.

```bash
cargo run --example ssd1683_gdey042t81_gray4_epd
```

Same wiring as `ssd1683_gdey042t81_epd` above.


#### ssd1677_gdeq0426t82_gray4_epd

Companion to `ssd1677_gdeq0426t82_epd` — same board, panel and wiring, but drives the panel's **4-level grayscale** mode instead of plain monochrome. Same two-screen content as `ssd1680_gdey0266t90_gray4_epd` above (banner/swatch, then concentric rings), adapted to this panel's 480×800 portrait rotation.

> **Note:** `GDEQ0426T82::GRAY4` is **not** Good Display/Seeed material — transcribed verbatim from Adafruit_EPD's `ThinkInk_426_Grayscale4_GDEQ` reference driver. Unlike `GDEY0266T90`'s single-pass Gray4 mode above, `Adafruit_SSD1677::update()`'s grayscale branch is **two-pass**: a full refresh with the OTP LUT sets a known monochrome baseline, the custom LUT and voltage registers are reloaded, then a second refresh drives the real image. Confirmed rendering four distinct gray levels on this board.

```bash
cargo run --example ssd1677_gdeq0426t82_gray4_epd
```

Same wiring as `ssd1677_gdeq0426t82_epd` above.

#### ssd1677_gdeq0426t82_autofill_plane_test

Bench test that answers one question about the SSD1677 on a GDEQ0426T82: which RAM plane do the two auto-fill commands `0x46` and `0x47` write? The datasheet contradicts itself (command table: `0x46` is RED and `0x47` is B/W; initialization procedure: the reverse), and `epdsi` follows the command table. The example seeds both planes white by streaming, fires one auto-fill command with the all-black pattern, and does a full refresh, which shows the B/W RAM only. Three screens, 8 s each: a streamed-black sanity screen, then `0x46`, then `0x47`.

> **Note:** Black after `0x46` means `0x46` fills the B/W RAM; white means it fills the RED RAM. Screens 2 and 3 should come out opposite. If both match, the test's assumption fails and the result should be treated as a separate finding. **Result (15 Oct 2026, RP2350):** screen 1 black, screen 2 white, screen 3 black, so `0x46` writes the RED RAM and `0x47` writes the B/W RAM. That matches the command table and `epdsi`; the datasheet's initialization text has them swapped.

```bash
cargo run --example ssd1677_gdeq0426t82_autofill_plane_test
```

Same wiring as `ssd1677_gdeq0426t82_epd` above.


#### ssd1677_gdeq0426t82_macpaint

Port of upiir's ePaper partial update "hello" handwriting animation (from the `xiao-esp32c3-blinky` example of the same name) on the GDEQ0426T82 4.26" Monochrome (800×480) panel. Draws a 640×480 MacPaint canvas centered at x=80 with one fast full refresh, then replays 361 handwriting points as windowed `0xFC` partial updates (a byte-aligned bounding box of about 18 bytes each, 20 ms apart), keeping the differential baseline RAM (`0x26`) in sync after every step.

> **Note:** Unlike `ssd1677_gdeq0426t82_epd`, this example uses the panel's native 800×480 **landscape** orientation with no rotation, because the MacPaint canvas is landscape. **Confirmed on hardware** (Pico 2, 17 Oct 2026).

```bash
cargo run --release --example ssd1677_gdeq0426t82_macpaint
```

Same wiring as `ssd1677_gdeq0426t82_epd` above.


#### gdem0154z90

Displays a tri-color image (`rust.bmp`) on the Dalian Good Display 1.54" E-Ink Display.

```bash
cargo run --example gdem0154z90
```

#### gdem0154z90_text

Displays text, shapes, and rotation demos on the Dalian Good Display 1.54" E-Ink Display.

```bash
cargo run --example gdem0154z90_text
```

**Wiring for DESPI-C02 Adapter (8-pin):**

| DESPI-C02 Pin | Pico Pin       | Function     |
|---------------|----------------|--------------|
| **BUSY**      | GPIO13 (Pin 17)| Busy Signal  |
| **RES**       | GPIO11 (Pin 15)| Reset        |
| **D/C**       | GPIO12 (Pin 16)| Data/Command |
| **CS**        | GPIO17 (Pin 22)| Chip Select  |
| **SCK**       | GPIO18 (Pin 24)| SPI Clock    |
| **SDI**       | GPIO19 (Pin 25)| SPI MOSI     |
| **GND**       | GND (Pin 38)   | Ground       |
| **3.3V**      | 3V3 (Pin 36)   | Power        |

#### zermatt

Displays a 320x240 image of Zermatt on a generic ILI9341 2.8" TFT LCD Display over SPI.

```bash
cargo run --example zermatt
```

#### zermatt_snow

Displays the Zermatt image with a physics-based animated falling snow effect on the generic ILI9341 display.

```bash
cargo run --release --example zermatt_snow
```

**Wiring for generic ILI9341 2.8" TFT:**

| ILI9341 Pin | Pico 2 Pin | GPIO |
|-------------|------------|------|
| **VCC**     | Pin 36     | 3.3V |
| **GND**     | Pin 38     | GND  |
| **CS**      | Pin 22     | 17   |
| **RESET**   | Pin 27     | 21   |
| **DC**      | Pin 26     | 20   |
| **SDI(MOSI)**| Pin 25    | 19   |
| **SCK**     | Pin 24     | 18   |
| **LED**     | Pin 36     | 3.3V |
| **SDO(MISO)**| Pin 21    | 16   |

#### zermattb

Displays the 320x240 image of Zermatt adapted for the Adafruit 2.2" 18-bit color TFT LCD display (Product 1480) using the Eye-SPI breakout.

```bash
cargo run --example zermattb
```

#### zermattb_snow

Displays the Zermatt image with animated falling snow, optimized for the Adafruit 2.2" TFT LCD display.

```bash
cargo run --release --example zermattb_snow
```

**Wiring for Adafruit Eye-SPI Breakout:**

| Eye-SPI Pin | Pico 2 Pin | GPIO | Note |
|-------------|------------|------|------|
| **VIN** (Red) | Pin 36   | 3.3V | |
| **GND** (Black)| Pin 38  | GND  | |
| **SCK** (Blue)| Pin 24   | 18   | |
| **MOSI** (Green)| Pin 25 | 19   | |
| **MISO** (Yellow)| Pin 21| 16   | Optional (SD Card) |
| **DC** (White)| Pin 26   | 20   | |
| **RST** (Orange)| Pin 27 | 21   | |
| **TCS** (Blue)| Pin 22   | 17   | |

## Resources

- [Official Raspberry Pi Pico Series Documentation](https://www.raspberrypi.com/documentation/microcontrollers/pico-series.html)
- [Raspberry Pi Pico 2 Pinout](https://pico2.pinout.xyz/)

## Building and Flashing

To build and flash any example, ensure your board is connected and run:

```bash
# Build only
cargo build --example <example_name>

# Build, flash, and view logs
cargo run --example <example_name>
```

The `.cargo/config.toml` is configured to use `probe-rs` as the default runner, which will handle flashing and starting the application. For examples with `defmt` logging, the output will appear in your terminal.
