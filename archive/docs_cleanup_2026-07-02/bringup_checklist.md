# DexUMI Electronics Bring-Up Checklist

## Current Notes

- Arduino one-off tests are archived under `joint_encoder\arduino\`.
- Encoder readings have been observed through the Nucleo + ADS1256 path and appear correct.
- Use `joint_encoder\arduino\multi_encoder_csv\multi_encoder_csv.ino` only for the older Uno encoder setup.
- Use `python joint_encoder\scripts\log_arduino_serial.py --port COM15 --baud 115200 --output joint_encoder\logs\uno_encoder_log.csv` for logging.
- Nucleo board is `NUCLEO-F042K6` and appears as `STMicroelectronics STLink Virtual COM Port (COM17)`.
- Nucleo USB/ST-LINK programming and USART2 virtual COM path passed with the UART/LED test.
- Current raw text test command: `python joint_encoder\scripts\read_serial_text.py --port COM17 --baud 230400`
- Current scaled monitor command: `python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM17 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json`
- Observed expected output: `STM32 UART test + LED blink`.
- Isolated Arduino Uno ADS1256 SPI test passed on `COM3` using SPI mode 1. Stable registers were observed:
  `STATUS=0x30/0x31`, `MUX=0x01`, `ADCON=0x20`, `DRATE=0xF0`.

## 1. Pre-Power Visual and Continuity Check

- [ ] Inspect the PCB for solder bridges, damaged pads, reversed headers, and unpopulated required parts.
- [ ] Confirm the STM32 module socket orientation before installing the module.
- [ ] Confirm both ADS1256 header orientations before installing ADC modules.
- [ ] Check resistance from `5V` to `GND`; confirm there is no short.
- [ ] Check resistance from `3.3V` to `GND`; confirm there is no short.
- [ ] Confirm module power pins connect to the expected rails.
- [ ] Confirm ground continuity across STM32, ADS1256, encoder, and programmer headers.

## 2. Encoder One-by-One Arduino Test

- [ ] Identify the two end terminals and wiper/signal terminal for each encoder.
- [ ] Wire one encoder at a time: end terminal to `5V`, wiper to `A0`, other end terminal to `GND`.
- [ ] Upload `joint_encoder\arduino\one_encoder_test\one_encoder_test.ino`.
- [ ] Open Serial Monitor at `115200` baud.
- [ ] Rotate the joint slowly through its usable travel.
- [x] Confirm raw values change smoothly with no dropouts, dead zones, or sudden jumps.
- [ ] Record min, max, center/rest value, and whether the direction is increasing or decreasing.
- [ ] Label the physical cable/channel after testing.

| Joint | Raw min | Raw max | Rest raw | Direction | Smooth? | Notes |
| --- | ---: | ---: | ---: | --- | --- | --- |
| Joint 1 | | | | | | |
| Joint 2 | | | | | | |
| Joint 3 | | | | | | |
| Joint 4 | | | | | | |
| Joint 5 | | | | | | |
| Joint 6 | | | | | | |
| Joint 7 | | | | | | |
| Joint 8 | | | | | | |
| Joint 9 | | | | | | |
| Joint 10 | | | | | | |
| Joint 11 | | | | | | |
| Joint 12 | | | | | | |

## 3. STM32 Bring-Up

- [x] Confirm the installed MCU target is STM32F042K6T6 / `NUCLEO-F042K6`.
- [x] Power the board from USB through the onboard Nucleo ST-LINK.
- [x] Confirm the STM32 is detectable by STM32CubeProgrammer through onboard ST-LINK.
- [x] Confirm `STMicroelectronics STLink Virtual COM Port (COM17)` appears in Windows Device Manager.
- [x] Flash a minimal USART2 UART + LED blink test.
- [x] Confirm UART text is received on COM17 at `115200` baud.
- [x] Keep note that the Nucleo is still connected to the DexUMI board during this test.
- [ ] Do not flash the stock DexUMI firmware until the one-ADS1256 six-channel path is fully documented.

## 4. ADS1256 Bring-Up

- [ ] Confirm the ADS1256 module pinout before plugging it into the DexUMI PCB.
- [ ] Use the currently installed single ADS1256 module first.
- [ ] Confirm `5V` and `GND` on the module before enabling SPI communication.
- [x] Confirm ADS1256 module health with isolated Arduino Uno SPI mode-1 test.
- [x] Confirm SPI mode 1 is the correct ADS1256 mode for this module.
- [x] Confirm SPI signal mapping can work outside the DexUMI/Nucleo wiring: ADS1256 responds with plausible `STATUS=0x30/0x31`.
- [x] Confirm the installed single ADS1256 DRDY line is connected to `PB1`, not `PB0`.
- [x] Confirm `DRDY_PB1` goes low and `WAIT=OK` with PB1 diagnostic firmware.
- [x] Use one-ADS1256 test firmware instead of flashing stock DexUMI firmware.
- [x] Test SPI communication with one module by reading ADS1256 status/registers.
- [x] Confirm one known voltage channel can be read.
- [x] Confirm one analog encoder channel can be read.
- [x] Expand to all 6 encoder channels.

## 5. Full-Channel Validation

- [x] Connect the current 6 encoder channels.
- [x] Read raw values from channels `CH0` through `CH5`.
- [x] Move joints and confirm the expected channel response.
- [x] Record calibration min/max and direction in `joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json`.
- [x] Display scaled values from `0..1000`.
- [ ] Confirm final physical joint names for `CH0` through `CH5`.
- [ ] Add synchronized camera capture once the wrist camera path is stable.
