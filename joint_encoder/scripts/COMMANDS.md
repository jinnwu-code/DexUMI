# Joint Encoder Script Commands

Run these from the repository root after activating the environment:

```powershell
conda activate jinn-dexumi
```

## STM32 / Nucleo Serial Text

Raw text monitor for the active Nucleo COM port:

```powershell
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 230400
```

UART-only hello test, if the old 115200 baud firmware is flashed:

```powershell
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 115200
```

Save serial output to a text log:

```powershell
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 230400 --output joint_encoder\logs\stm32_raw_log.txt
```

## Live Encoder Monitors

Current six-channel scaled monitor:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Raw histogram monitor:

```powershell
python joint_encoder\scripts\live_ads1256_histogram.py --port COM7 --baud 230400 --plot-interval 0.02
```

## Calibration Decode

Show the current calibration summary:

```powershell
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --summary-only
```

Regenerate the `0..1000` calibration JSON from the saved movement log:

```powershell
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration-log joint_encoder\calibration\stm32_encoder_calibration_log.txt --write-calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --summary-only
```

Decode a live serial stream as scaled text:

```powershell
python joint_encoder\scripts\decode_ads1256_scaled.py --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json --port COM7 --baud 230400
```

## Arduino / Uno Legacy Tests

Log Arduino encoder CSV data:

```powershell
python joint_encoder\scripts\log_arduino_serial.py --port COM15 --baud 115200 --output joint_encoder\logs\uno_encoder_log.csv
```

Monitor the isolated ADS1256 Uno SPI test:

```powershell
python joint_encoder\scripts\monitor_ads1256_uno.py --port COM3
```

## Analysis Helpers

Analyze calibration logs:

```powershell
python joint_encoder\scripts\analyze_ads1256_calibration.py --help
```

## Notes

- Active STM32/Nucleo port: `COM7`.
- Older Arduino Uno ADS1256 test port: usually `COM3`.
- Older Arduino encoder test port: previously `COM15`.
- Active firmware baud: `230400`.
- Use the `115200` commands only when the older UART or slow diagnostic firmware is flashed.
