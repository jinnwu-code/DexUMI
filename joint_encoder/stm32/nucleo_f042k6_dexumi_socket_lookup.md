# NUCLEO-F042K6 to DexUMI STM32 Socket Lookup

Use STM32 pin names and Nucleo CN3/CN4 pin numbers as the wiring reference. Arduino-style labels such as `A4` are aliases only.

## ADS1256 #2 minimum wiring

| ADS1256 #2 signal | DexUMI socket | STM32 pin / rail | NUCLEO-F042K6 header index | Nucleo label / note |
| --- | --- | --- | --- | --- |
| `5V` | U1 pin 1 | `VCC_5V` | CN4 pin 4 | `+5V` |
| `GND` | U1 pin 2 or U2 pin 1 | `GND` | CN3 pin 4 or CN4 pin 2 | `GND` |
| `SCLK` | U1 pin 11 | `PA5` | CN4 pin 8 | `A4` / `PA5` |
| `DOUT` / `MISO` | U1 pin 12 | `PA6` | CN4 pin 7 | `A5` / `PA6` |
| `DIN` / `MOSI` | U1 pin 13 | `PA7` | CN4 pin 6 | `A6` / `PA7` |
| `DRDY_2` | U1 pin 15 | `PB1` | CN3 pin 9 | `PB1` |
| `CS_2` | U2 pin 11 | `PA12` | CN3 pin 5 | `PA12` |

## Current Recommended Jumper LUT: ADS #1 / Encoder Slots 0-7

Use this table when you want the scanner firmware to read the DexUMI encoder slots `0-7`, while keeping the Nucleo-side pins used by the current diagnostic firmware:

```text
joint_encoder\stm32\prebuilt_hex\nucleo_f042k6_ads1256_ain0_ain7_scanner_pa12_pb1.hex
```

The firmware still uses `PA12` for chip-select and `PB1` for data-ready. The jumper remap below routes those Nucleo pins to the ADS #1 socket signals on the DexUMI PCB.

| Function | Nucleo STM32 pin / rail | Nucleo label | NUCLEO-F042K6 header index | DexUMI socket index | Notes |
| --- | --- | --- | --- | --- | --- |
| `5V` | `VCC_5V` | `+5V` | CN4 pin 4 | U1 pin 1 | Powers ADS/PCB 5V rail if using Nucleo power |
| `GND` | `GND` | `GND` | CN3 pin 4 or CN4 pin 2 | U1 pin 2 or U2 pin 1 | Required common ground |
| `3.3V encoder rail` | `VCC_3.3V` | `+3V3` | CN4 pin 14 | U1 pin 16 or U2 pin 16 | Required for encoder power/reference |
| `SPI SCLK` | `PA5` | `A4` / `PA5` | CN4 pin 8 | U1 pin 11 | Shared by ADS #1/#2 |
| `SPI MISO / DOUT` | `PA6` | `A5` / `PA6` | CN4 pin 7 | U1 pin 12 | ADS DOUT to STM32 MISO |
| `SPI MOSI / DIN` | `PA7` | `A6` / `PA7` | CN4 pin 6 | U1 pin 13 | STM32 MOSI to ADS DIN |
| `ADS #1 DRDY` | `PB1` | `PB1` | CN3 pin 9 | U1 pin 14 | Remap current firmware `PB1` to ADS #1 DRDY |
| `ADS #1 CS` | `PA12` | `PA12` | CN3 pin 5 | U2 pin 12 | Remap current firmware `PA12` to ADS #1 CS |

Critical pairs to double-check:

```text
PA6 / A5 / CN4 pin 7 -> U1 pin 12 -> ADS DOUT / MISO
PA7 / A6 / CN4 pin 6 -> U1 pin 13 -> ADS DIN / MOSI
PA12 / CN3 pin 5     -> U2 pin 12 -> ADS #1 CS
PB1 / CN3 pin 9      -> U1 pin 14 -> ADS #1 DRDY
+3V3 / CN4 pin 14    -> U1 pin 16 or U2 pin 16 -> encoder 3.3V rail
```

Do not connect `5V` to `VCC_3.3V`. If the PCB is powered from another supply, do not tie two separate `5V` sources together; keep `GND` common.

## Previous Working Jumper LUT: ADS #2 / Encoder Slots 8-11

This was the earlier working path that reached the second ADS group. It is useful for comparison or rollback.

| Function | Nucleo STM32 pin / rail | Nucleo label | NUCLEO-F042K6 header index | DexUMI socket index |
| --- | --- | --- | --- | --- |
| `5V` | `VCC_5V` | `+5V` | CN4 pin 4 | U1 pin 1 |
| `GND` | `GND` | `GND` | CN3 pin 4 or CN4 pin 2 | U1 pin 2 or U2 pin 1 |
| `3.3V encoder rail` | `VCC_3.3V` | `+3V3` | CN4 pin 14 | U1 pin 16 or U2 pin 16 |
| `SPI SCLK` | `PA5` | `A4` / `PA5` | CN4 pin 8 | U1 pin 11 |
| `SPI MISO / DOUT` | `PA6` | `A5` / `PA6` | CN4 pin 7 | U1 pin 12 |
| `SPI MOSI / DIN` | `PA7` | `A6` / `PA7` | CN4 pin 6 | U1 pin 13 |
| `ADS #2 DRDY` | `PB1` | `PB1` | CN3 pin 9 | U1 pin 15 |
| `ADS #2 CS` | `PA12` | `PA12` | CN3 pin 5 | U2 pin 11 |

## Full STM32 socket to Nucleo header index

| DexUMI socket | Signal | NUCLEO-F042K6 header index | Nucleo label / note |
| --- | --- | --- | --- |
| U1 pin 1 | `VCC_5V` | CN4 pin 4 | `+5V` |
| U1 pin 2 | `GND` | CN3 pin 4 or CN4 pin 2 | `GND` |
| U1 pin 6 | `PA0` | CN4 pin 12 | `PA0` |
| U1 pin 7 | `PA1` | CN4 pin 11 | `PA1` |
| U1 pin 8 | `PA2` | CN4 pin 5 | `PA2` |
| U1 pin 9 | `PA3` | CN4 pin 10 | `PA3` |
| U1 pin 10 | `PA4` | CN4 pin 9 | `PA4` |
| U1 pin 11 | `PA5` | CN4 pin 8 | `A4` / SPI1 SCK |
| U1 pin 12 | `PA6` | CN4 pin 7 | `A5` / SPI1 MISO |
| U1 pin 13 | `PA7` | CN4 pin 6 | `A6` / SPI1 MOSI |
| U1 pin 14 | `PB0` | CN3 pin 6 | ADS1256 #1 DRDY |
| U1 pin 15 | `PB1` | CN3 pin 9 | ADS1256 #2 DRDY |
| U1 pin 16 | `VCC_3.3V` | CN4 pin 14 | `+3V3` |
| U2 pin 1 | `GND` | CN3 pin 4 or CN4 pin 2 | `GND` |
| U2 pin 3 | `PB7` | CN3 pin 7 | `PB7` |
| U2 pin 4 | `PB6` | CN3 pin 8 | `PB6` |
| U2 pin 5 | `PB5` | CN3 pin 14 | `PB5` |
| U2 pin 6 | `PB4` | CN3 pin 15 | `PB4` |
| U2 pin 11 | `PA12` | CN3 pin 5 | ADS1256 #2 CS |
| U2 pin 12 | `PA11` | CN3 pin 13 | ADS1256 #1 CS |
| U2 pin 16 | `VCC_3.3V` | CN4 pin 14 | `+3V3` |

## Warning

Do not wire DRDY to `A4`. On the NUCLEO-F042K6, `A4` is `PA5`, which is ADS1256 SPI clock (`SCLK`).
