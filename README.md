# Jinn DexUMI Workbench

This repository is the active workspace for reproducing and adapting DexUMI hardware, sensing, and dataset tooling.

## Layout

```text
docs/               Project notes, bring-up checklist, firmware summary, roadmap
joint_encoder/      ADS1256, STM32/Nucleo, Arduino tests, encoder calibration and monitors
wrist_camera/       RealSense D405 primary wrist-observation recording and optional depth/pose experiments
dataset_packaging/  LeRobot dataset research and future export tools
tactile_sensor/     Paxini tactile sensor bring-up notes, commands, and future scripts
external/           Upstream/open-source reference code
archive/            Retired notes or experiments kept for traceability
```

## Handoff Entry Points

- [HANDOFF.md](HANDOFF.md): start here if you are taking over the project.
- [COMMANDS.md](COMMANDS.md): top-level command index for environment, encoder, camera, SLAM, and dataset tasks.
- [docs/hardware_status.md](docs/hardware_status.md): current hardware assumptions and where detailed wiring lives.
- [docs/known_good_state.md](docs/known_good_state.md): dependency, encoder, camera, and pose-tracking baseline to compare against before changing things.

## Current Encoder Monitor

The active six-channel scaled encoder monitor is:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

The active calibration maps CH0 through CH5 to `0..1000`, with the validated open/closed convention for the custom mechanism. CH0 and CH2 through CH5 are not inverted; CH1 is inverted. The confirmed mapping is CH0 thumb-index spread, CH1 thumb-palm swing, then index, middle, ring, and pinky flexion on CH2 through CH5.

## Key References

- Handoff guide: `HANDOFF.md`
- Top-level command index: `COMMANDS.md`
- Known-good state: `docs/known_good_state.md`
- Hardware status: `docs/hardware_status.md`
- Encoder firmware and commands: `docs/firmware_summary.md`
- Command and documentation index: `docs/README.md`
- Nucleo/DexUMI wiring lookup: `joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md`
- Camera replacement notes: `wrist_camera/notes.md`
- Wrist camera recording validation: `wrist_camera/recording_validation.md`
- LeRobot dataset packaging notes: `dataset_packaging/lerobot_dataset_research.md`
- Paxini tactile sensor bring-up: `tactile_sensor/README.md`
