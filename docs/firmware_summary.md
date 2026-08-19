# DexUMI Firmware and Electronics Summary

Source inspected: `external/DexUMI/embedded_system` and `external/DexUMI/dexumi/encoder`.

## Firmware Variants

The official repository includes prebuilt firmware images:

- Inspire Hand: `external/DexUMI/embedded_system/assets/DexUMI_Inspire.hex`
- XHand: `external/DexUMI/embedded_system/assets/DexUMI_XHand.hex`

The checked-out `main.c` currently has `BUILD_FOR_XHAND` defined, so the source build path is configured for XHand unless that macro is removed or changed.

## Local Nucleo Test Firmware

A local STM32CubeIDE test project was generated for `NUCLEO-F042K6`:

```text
C:\Users\puyan\STM32CubeIDE\workspace_2.2.0\nucleo_uart_test
```

It is not stock DexUMI firmware. It is a bring-up diagnostic that:

- Uses `USART2` at `115200` baud.
- Maps `PA2` to `USART2_TX` / `VCP_TX`.
- Maps `PA15` to `USART2_RX` / `VCP_RX`.
- Prints `STM32 UART test + LED blink`.
- Toggles the Nucleo user LED path using `PB3`.

The local ADS1256 diagnostic firmware uses the same project and currently assumes:

- `SPI1`: `PA5=SCK`, `PA6=MISO/DOUT`, `PA7=MOSI/DIN`.
- `PA11`: ADS1256 chip select.
- `PB1`: active ADS1256 DRDY for the currently installed single ADC module.
- `PB0`: monitored as diagnostic only.

Confirmed test result:

```text
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 115200
```

receives repeated `STM32 UART test + LED blink` lines.

## UART Packet Format

UART is configured on `USART1` at `921600` baud, 8 data bits, no parity, 1 stop bit.

Host-side parser defaults:

- Header: `AA 55 00 00`
- Inspire packet size: 40 bytes
- XHand packet size: 64 bytes

Firmware packet layout:

| Version | Header word | ADC payload | Footer word | Total |
| --- | --- | --- | --- | --- |
| Inspire | `0x55AA` as little-endian `AA 55 00 00` | 8 signed 32-bit values | checksum/timestamp packed into one 32-bit word | 40 bytes |
| XHand | `0x55AA` as little-endian `AA 55 00 00` | 14 signed 32-bit values | checksum/timestamp packed into one 32-bit word | 64 bytes |

Footer format:

- Upper 16 bits: checksum, computed as the low 16 bits of the sum of payload values.
- Lower 16 bits: firmware timestamp from `dbh_GetTimestamp()`.

The Python host parser converts each raw ADC value to voltage using:

```text
voltage = raw * 5.0 / 0x7FFFFF
```

It then uses the second-to-last voltage as the reference voltage and computes:

```text
joint_angle = channel_voltage / reference_voltage * 360
```

The last two voltages are treated as reference/non-joint values and are excluded from `joint_angles`.

## ADS1256 Read Sequence

The firmware initializes two ADS1256 devices:

```text
dbh_ADS1256_Init(0)
dbh_ADS1256_Init(1)
```

Each ADS1256 is configured with:

- STATUS register `0x06`: MSB first, auto-calibration enabled, input buffer enabled.
- ADCON: gain 1.
- DRATE: `ADS1256_DRATE_30000SPS`.
- Self-calibration.
- Initial channel: AIN0 relative to AINCOM.

Per channel read:

1. Wait for `DRDY` low.
2. Write ADS1256 MUX register for `AINx` versus `AINCOM`.
3. Send `SYNC`.
4. Send `WAKEUP`.
5. Wait for `DRDY` low.
6. Send `RDATA`.
7. Read 3 bytes.
8. Convert 24-bit two's-complement result to signed 32-bit.

## Expected Channels

Inspire source path:

- Reads 8 ADC payload values.
- Host parser returns 6 joint angles after dropping the last two reference/non-joint values.
- Channel loop reads ADS1256 channels 0 through 5 from device 0, then channels 6 and 7 from device 1.

XHand source path:

- Reads 14 ADC payload values.
- Host parser returns 12 joint angles after dropping the last two reference/non-joint values.
- Channel loop reads 12 channels from device 0/device 1 mapping, then two additional reference/non-joint channels.

## Pin/Peripheral Mapping Confirmed in Firmware

| Function | STM32 pin |
| --- | --- |
| SPI1 SCK | PA5 |
| SPI1 MISO | PA6 |
| SPI1 MOSI | PA7 |
| ADS1256 DRDY 1 | PB0 |
| ADS1256 DRDY 2 | PB1 |
| ADS1256 CS 1 | PA11 |
| ADS1256 CS 2 | PA12 |
| USART1 TX | PB6 |
| USART1 RX | PB7 |

SPI settings:

- Master mode.
- 8-bit data.
- CPOL low.
- CPHA second edge.
- Software chip select.
- Prescaler 32, shown in the `.ioc` as about 1.5 Mbit/s.

## Isolated Arduino ADS1256 Test

The single ADS1256 module was tested directly with an Arduino Uno using:

```text
joint_encoder/arduino/ads1256_uno_spi_test/ads1256_uno_spi_test.ino
python joint_encoder\scripts\monitor_ads1256_uno.py --port COM3
```

The simplified Uno test uses SPI mode 1 only. The module produced stable register reads:

```text
STATUS=0x30/0x31
MUX=0x01
ADCON=0x20
DRATE=0xF0
RAW near zero, with occasional small spikes
```

Conclusion: the ADS1256 board, power, DRDY, CS, SCLK, DIN/MOSI, and DOUT/MISO can work correctly when isolated from the STM32/DexUMI wiring. Remaining STM32-side failures are therefore more likely caused by Nucleo-to-DexUMI pin mapping, chip-select routing, wire contact, or STM32 SPI firmware configuration rather than a dead ADS1256 module.

## Local ADS1256 8-Channel Scanner

A new Nucleo diagnostic HEX was built to scan one ADS1256 across `AIN0` through `AIN7`:

```text
joint_encoder\stm32\prebuilt_hex\nucleo_f042k6_ads1256_ain0_ain7_scanner_pa12_pb1.hex
```

The recommended faster refresh-rate variant is:

```text
joint_encoder\stm32\prebuilt_hex\nucleo_f042k6_ads1256_ain0_ain7_fast_scanner_pa12_pb1_230400.hex
```

Fast scanner settings:

- `USART2` virtual COM port at `230400` baud.
- ADS1256 SPI mode 1, SPI prescaler `/8`.
- 5 ms scan-loop delay after each full `AIN0`-through-`AIN7` print.
- Same Nucleo-side wiring as the slower scanner: `PA12` chip select and `PB1` DRDY.

An experimental `921600` baud build is also available, but if it shows only `waiting for serial data...`, use the `230400` baud build instead:

```text
joint_encoder\stm32\prebuilt_hex\nucleo_f042k6_ads1256_ain0_ain7_fast_scanner_pa12_pb1_921600.hex
```

It prints one line per scan:

```text
DRDY_PB0=<0/1> DRDY_PB1=<0/1> ACTIVE=PB1 STATUS=0x.. CH0_raw=... CH1_raw=... ... CH7_raw=...
```

Experimental `921600` text monitor command:

```text
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 921600
```

Experimental `921600` live monitor command:

```text
python joint_encoder\scripts\live_ads1256_histogram.py --port COM7 --baud 921600 --plot-interval 0.02
```

Recommended fast text monitor command:

```text
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 230400
```

Recommended fast live monitor command:

```text
python joint_encoder\scripts\live_ads1256_histogram.py --port COM7 --baud 230400 --plot-interval 0.02
```

If the fast firmware becomes unstable, reflash the slower `115200` baud scanner above and monitor with `--baud 115200`.

The firmware still drives/reads the Nucleo pins `PA12` for CS and `PB1` for DRDY. If testing the DexUMI ADS #1 / encoder `0-7` socket group without changing Nucleo-side wiring, physically remap:

```text
PA12 / CN3 pin 5 -> U2 pin 12
PB1  / CN3 pin 9 -> U1 pin 14
```

The shared SPI and rails remain:

```text
PA5 / CN4 pin 8 -> U1 pin 11
PA6 / CN4 pin 7 -> U1 pin 12
PA7 / CN4 pin 6 -> U1 pin 13
+3V3 / CN4 pin 14 -> U1 pin 16 or U2 pin 16
```

## Calibration Flow

The embedded firmware does not appear to store per-joint calibration constants. It streams raw ADC-derived values plus reference channels. The host parser converts these to voltages and ratio-based angles.

Practical bring-up calibration should therefore be recorded externally:

- Raw min.
- Raw max.
- Rest/neutral raw value.
- Direction sign.
- Channel-to-joint mapping.
- Any mechanical angle conversion needed after the voltage ratio step.

## Local 0-1000 Encoder Scaling

Because the current CH6 reference channel is not behaving like the original DexUMI stable reference, the practical local decoder uses direct per-channel min/max scaling:

```text
scaled = (raw - raw_min) / (raw_max - raw_min) * 1000
```

The current calibration file is:

```text
joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Default channel directions in that file:

- Inverted: `CH0`, `CH2`, `CH3`, `CH4`, `CH5`
- Not inverted: `CH1`

It was generated from:

```text
joint_encoder\calibration\stm32_encoder_calibration_log.txt
```

Generate or refresh calibration:

```text
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration-log joint_encoder\calibration\stm32_encoder_calibration_log.txt --write-calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --summary-only
```

Decode live serial as `CH0_scaled` through `CH5_scaled`:

```text
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --port COM7 --baud 230400
```

Display the same `0-1000` values in a live bar monitor:

```text
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

If a channel needs a temporary direction override, add it to `--invert`, for example:

```text
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --port COM7 --baud 230400 --invert 2,4
```

The scaled live monitor also supports the same inversion option:

```text
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --invert 2,4
```
