# Hardware Status

This file records the current hardware assumptions at handoff time. Detailed wiring tables remain in subsystem documents and are linked here to avoid duplication.

## Joint Encoder Hardware

Current active encoder path:

- Controller: NUCLEO-F042K6 over USB.
- ADC: one ADS1256 module through the DexUMI PCB/socket wiring.
- Active channels: six encoder channels streamed as `CH0_raw` through `CH5_raw`.
- Active serial port assumption: `COM7`.
- Active firmware baud: `230400`.
- Active scaled calibration: [joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json](../joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json).

Confirmed physical mapping:

| Channel | Motion | Higher scaled value means |
| --- | --- | --- |
| CH0 | Thumb-index spread | Thumb farther from index finger |
| CH1 | Thumb-palm swing | Thumb closer to palm |
| CH2 | Index flexion | Finger more closed |
| CH3 | Middle flexion | Finger more closed |
| CH4 | Ring flexion | Finger more closed |
| CH5 | Pinky flexion | Finger more closed |

Source-of-truth wiring document:

- [joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md](../joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md)

Important wiring reminders:

- Do not wire `DRDY` to `A4`; on the NUCLEO-F042K6, `A4` is `PA5`, the SPI clock.
- Confirm `PA6/A5` goes to ADS `DOUT/MISO`.
- Confirm `PA7/A6` goes to ADS `DIN/MOSI`.
- Confirm the encoder `3.3V` rail is actually powered.
- Keep grounds common.
- Do not tie two independent `5V` supplies together.

## Encoder Software/Firmware

Known current command:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Firmware and flashing summary:

- [docs/firmware_summary.md](firmware_summary.md)
- [joint_encoder/stm32/README.md](../joint_encoder/stm32/README.md)

## Wrist Camera Hardware

Current camera path:

- Camera: Intel RealSense D405.
- Primary role: wrist-mounted RGB observation replacing DexUMI's OAK-1 W `camera_0` stream for demonstration recording and future policy input.
- Auxiliary role: aligned close-range depth and camera intrinsics.
- Provides: RGB, depth, intrinsics, timestamps.
- Does not replace: the iPhone/Record3D ARKit-style 6-DoF wrist pose stream.

Current camera design notes:

- [wrist_camera/notes.md](../wrist_camera/notes.md)

Current recording validation:

- [wrist_camera/recording_validation.md](../wrist_camera/recording_validation.md)

Pose tracking limitations and future work:

- [wrist_camera/pose_tracking_future_work.md](../wrist_camera/pose_tracking_future_work.md)

## Dataset/Training Hardware Assumption

The current data collection assumption is:

```text
six scaled encoder channels + wrist D405 RGB/depth + timestamps
```

Dataset packaging notes:

- [dataset_packaging/README.md](../dataset_packaging/README.md)
- [dataset_packaging/lerobot_dataset_research.md](../dataset_packaging/lerobot_dataset_research.md)

## What To Reconfirm After Rewiring

If any physical wiring is changed, reconfirm in this order:

1. STM32/Nucleo USB serial appears as the expected COM port.
2. ADS1256 serial text shows plausible `STATUS` and `CH*_raw` values.
3. Scaled monitor moves in the expected direction for all six channels.
4. D405 is detected by serial number.
5. One short synchronized recording replays offline.

The commands for these checks are indexed in [../COMMANDS.md](../COMMANDS.md).
