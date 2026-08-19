# Command Cheat Sheets

This is the index for runnable commands in the reorganized workspace.

## Joint Encoder

Primary command sheet:

- `joint_encoder\scripts\COMMANDS.md`

Most-used command:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM17 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

## Wrist Camera

Primary command sheet:

- `wrist_camera\scripts\COMMANDS.md`

Most-used first command:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
```

## Dataset Packaging

Primary command sheet:

- `dataset_packaging\export_scripts\COMMANDS.md`

This section is still planning-only until the recording/export pipeline is implemented.
