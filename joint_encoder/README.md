# Joint Encoder

This folder contains the active encoder bring-up and monitoring work:

- ADS1256 + STM32/Nucleo firmware and HEX files.
- Arduino-era encoder tests kept for reference.
- Calibration logs and `0..1000` scaling configuration.
- Live raw and scaled monitor scripts.

Confirmed channel mapping:

```text
CH0 = thumb_index_spread
CH1 = thumb_palm_swing
CH2 = index_flexion
CH3 = middle_flexion
CH4 = ring_flexion
CH5 = pinky_flexion
```

The active calibration follows the validated custom mechanism directions. Higher values mean CH0 is farther from the index, CH1 is closer to the palm, and CH2 through CH5 are more closed.

## Main Command

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

More commands are listed in `scripts\COMMANDS.md`.

## Key Files

- `calibration/ads1256_encoder_calibration_0_1000.json`
- `scripts/live_ads1256_scaled_monitor.py`
- `scripts/decode_ads1256_scaled.py`
- `scripts/COMMANDS.md`
- `stm32/nucleo_f042k6_dexumi_socket_lookup.md`
- `stm32/prebuilt_hex/`
