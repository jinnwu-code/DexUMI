# Jinn DexUMI Handoff

This is the starting point for someone taking over the project. It points to the source-of-truth documents instead of repeating their full contents.

## What This Workspace Is

This repository is the active bring-up workspace for a DexUMI-style hand/exoskeleton system:

- `joint_encoder\`: STM32/Nucleo + ADS1256 + encoder bring-up.
- `wrist_camera\`: RealSense D405 primary wrist RGB observation (the OAK-1 W `camera_0` role), with auxiliary depth. It does not replace the iPhone/Record3D 6-DoF pose stream.
- `dataset_packaging\`: LeRobot-style dataset export research and conversion tools.
- `tactile_sensor\`: Paxini PX-6AX GEN3 tactile sensor bring-up notes, commands, and future scripts.
- `docs\`: project-level setup, roadmap, hardware status, and known-good state.
- `external\`: upstream DexUMI reference code.
- `archive\`: retired notes and earlier cleanup artifacts.

## Start Here

1. Read the project overview: [README.md](README.md).
2. Set up/check the environment: [docs/setup_environment.md](docs/setup_environment.md).
3. Run the top-level command index: [COMMANDS.md](COMMANDS.md).
4. Check current hardware assumptions: [docs/hardware_status.md](docs/hardware_status.md).
5. Check what is known-good before changing anything: [docs/known_good_state.md](docs/known_good_state.md).
6. Check remaining milestones: [docs/project_roadmap.md](docs/project_roadmap.md).

## Current Working State

- Python environment name: `jinn-dexumi`.
- Dependency health check passes with:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
```

- Joint encoder path is working with NUCLEO-F042K6, one ADS1256 module, and six active encoder channels.
- Scaled encoder decoding maps active channels to `0..1000` using [joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json](joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json).
- Current wrist-camera recording path saves RealSense D405 RGB/depth/intrinsics/timestamps and optional encoder data.
- Basic offline pose tracking and a first RGB-D SLAM-style baseline exist, but pose tracking is not final.

## Most Important Commands

The minimal command list is in [COMMANDS.md](COMMANDS.md).

Subsystem-specific command sheets live beside their scripts:

- Joint encoder commands: [joint_encoder/scripts/COMMANDS.md](joint_encoder/scripts/COMMANDS.md)
- Wrist camera commands: [wrist_camera/scripts/COMMANDS.md](wrist_camera/scripts/COMMANDS.md)
- Dataset packaging commands: [dataset_packaging/export_scripts/COMMANDS.md](dataset_packaging/export_scripts/COMMANDS.md)
- Tactile sensor commands: [tactile_sensor/scripts/COMMANDS.md](tactile_sensor/scripts/COMMANDS.md)

## Current Pause Point

Pose tracking has a documented pause point here:

- [wrist_camera/pose_tracking_future_work.md](wrist_camera/pose_tracking_future_work.md)

The project is ready to shift attention to Paxini/tactile sensor work while preserving the current wrist-camera and encoder state.

Paxini/tactile work should start in [tactile_sensor/README.md](tactile_sensor/README.md).

## What Not To Duplicate

To keep handoff documentation maintainable:

- Do not copy the Nucleo/DexUMI wiring table into new docs. Link to [joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md](joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md).
- Do not copy all camera commands into new docs. Link to [wrist_camera/scripts/COMMANDS.md](wrist_camera/scripts/COMMANDS.md).
- Do not copy all encoder commands into new docs. Link to [joint_encoder/scripts/COMMANDS.md](joint_encoder/scripts/COMMANDS.md).
- Do not copy the full SLAM concern list. Link to [wrist_camera/pose_tracking_future_work.md](wrist_camera/pose_tracking_future_work.md).
- Do not copy the full Paxini package inventory into new docs. Link to [tactile_sensor/docs/paxini_package_inventory.md](tactile_sensor/docs/paxini_package_inventory.md).

## Suggested Next Owner Workflow

1. Verify the environment.
2. Verify encoder serial output.
3. Verify D405 detection.
4. Open the latest replay/pose visualizations if needed.
5. Continue with the next subsystem task, currently likely Paxini/tactile sensing.

Commands for steps 1-3 are in [COMMANDS.md](COMMANDS.md).
