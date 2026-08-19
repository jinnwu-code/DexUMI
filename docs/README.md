# Docs

Project-level notes and references:

- `hardware_status.md`: current hardware assumptions with links to detailed subsystem wiring and validation docs.
- `known_good_state.md`: current verified baseline for environment, encoder, camera, and pose tracking.
- `firmware_summary.md`: firmware variants, active HEX files, ADS1256 notes, and calibration commands.
- `project_roadmap.md`: current project state, next milestones, and remaining hardware checks.
- `setup_environment.md`: Python environment, dependency, Arduino, STM32, and camera setup.

Top-level handoff documents:

- `..\HANDOFF.md`: start here for project handoff.
- `..\COMMANDS.md`: high-level command index.

## Command Sheets

Runnable commands live beside the scripts they operate:

- Joint encoder: `joint_encoder\scripts\COMMANDS.md`
- Wrist camera: `wrist_camera\scripts\COMMANDS.md`
- Dataset packaging: `dataset_packaging\export_scripts\COMMANDS.md`

Most-used current encoder command:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

First wrist-camera command:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
```

## Where Notes Belong

- Keep project-level plans and setup notes in `docs\`.
- Keep encoder, ADS1256, STM32/Nucleo, Arduino legacy tests, calibration, and logs in `joint_encoder\`.
- Keep RealSense D405 wrist-camera work in `wrist_camera\`.
- Keep dataset research and future exporters in `dataset_packaging\`.
- Keep upstream reference code in `external\`.
- Keep retired notes or superseded experiments in `archive\`.
