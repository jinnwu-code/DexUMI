# Paxini Protocol Notes

These notes are extracted from the local vendor examples in:

```text
C:\Users\puyan\Downloads\paxini\GEN3标准多维触觉传感器产品资料包_20251202
```

The package contains several communication paths. For first bring-up, prefer the vendor communication board and Python examples before attempting direct MCU communication.

## Confirmed Communication Paths

| Path | Local source | Expected use |
| --- | --- | --- |
| I2C direct | `【02】Code Example 通信例程\I2C Example.c` | Direct MCU-to-sensor testing. Software I2C example, max SCL noted as 200 kHz. |
| SPI direct | `【02】Code Example 通信例程\SPI Example.c` | Direct MCU-to-sensor testing. Requires platform SPI transmit/receive, chip select, and microsecond delays. |
| UART direct | `【02】Code Example 通信例程\UART Example.c` | Direct MCU UART/DMA implementation. Uses device ID style framing. |
| Serial converter board | `【05】...\【02】Serial Converter Board...\Read_Single_Sensor_Usb.py` | Easiest host-side USB serial bring-up for one sensor. |
| High-speed board | `【05】...\【03】High-Speed Communication Board...\Read_Single_Sensor_Hand.py` | Higher-speed host-side streaming and auto-push mode. |
| 10-channel SPI hub | `【05】...\【01】10-Channel SPI Hub...\Read_Single_Sensor_Spi.py` | Multi-sensor SPI hub path. |

## Host Serial Settings

The vendor Python examples use:

```text
baudrate = 921600
8 data bits
no parity
1 stop bit
timeout around 1 second
```

This is separate from the DexUMI encoder STM32 serial stream.

## Known Command Frames From Serial Converter Example

The single-sensor USB example defines these working command frames:

| Command | Hex frame |
| --- | --- |
| Sensor calibration | `55 AA 0A 00 01 00 79 03 00 00 00 01 00 01 78` |
| Get distributed force data | `55 AA 09 00 01 00 FB 0E 04 00 00 E7 00 03` |
| Get resultant force data | `55 AA 09 00 01 00 FB F0 03 00 00 03 00 06` |

The example expects:

- distributed force data length: `231` bytes
- resultant force data length: `3` bytes
- response frame head: `AA 55`
- data extraction start offset: byte `13`
- LRC checksum over the response frame

## High-Speed Communication Board Notes

The high-speed-board example defines a register-style protocol:

| Item | Value |
| --- | --- |
| Request head | `55 AA` |
| General response head | `AA 55` |
| Auto-push response head | `AA 56` |
| Read function | `0x03` |
| Write function | `0x10` |
| Version register | `0x0000` |
| Version length | `0x000F` |
| Data type register | `0x0016` |
| Auto-push control register | `0x0017` |
| Enable auto-push | write `0x01` to `0x0017` |
| Disable auto-push | write `0x00` to `0x0017` |

The high-speed example builds request frames as:

```text
55 AA
reserved byte
function byte
register address, little-endian uint16
data length, little-endian uint16
optional write data
LRC byte
```

## Direct SPI Example Notes

The direct SPI example uses a 5-byte request header:

```text
func_code
addr, uint16
len, uint16
```

For reads, it sets bit 7 of the function code. For writes, it clears bit 7.

Timing assumptions from the example:

- chip select low
- wait at least about `8 us`
- transmit header
- wait about `25 us`
- receive data plus status/checksum
- wait about `25 us`
- chip select high

The example reads a force grid area with:

```text
function code: 0x7B
start address: 1038
length: 27 bytes
```

and triggers recalibration with:

```text
function code: 0x79
address: 3
length: 1
data: 1
```

## Direct I2C Example Notes

The I2C example is a software-I2C reference. The comments state:

- update the GPIO pins for the target MCU
- implement timing with SCL no faster than 200 kHz
- STM32 and GD32 macro examples are included

The example reads device/version-like data using:

```text
I2C address: 0x03
read length: 80 bytes
```

## First Project Integration Decision

For our DexUMI workbench, the least risky path is:

1. Use the vendor communication board and Python serial example first.
2. Confirm one sensor can calibrate, read resultant force, and read distributed force.
3. Save raw frames plus parsed force arrays in `tactile_sensor/logs`.
4. Only after that, decide whether to integrate directly through STM32/I2C/SPI or keep the vendor communication box as the acquisition device.
