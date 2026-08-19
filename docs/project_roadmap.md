# DexUMI Project Roadmap

This roadmap reflects the reorganized workspace and the current hardware state as of 2026-07-02.

For handoff, current hardware assumptions, and baseline commands, use:

- [../HANDOFF.md](../HANDOFF.md)
- [../COMMANDS.md](../COMMANDS.md)
- [hardware_status.md](hardware_status.md)
- [known_good_state.md](known_good_state.md)

## Current State

- The workspace is organized into `joint_encoder\`, `wrist_camera\`, `dataset_packaging\`, `docs\`, `external\`, and `archive\`.
- The active joint encoder path is NUCLEO-F042K6 + one ADS1256 module + six encoder channels.
- The ADS1256 path has produced stable `CH0_raw` through `CH5_raw` readings.
- Scaled `0..1000` decoding is implemented with calibration in `joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json`.
- The active scaled monitor is `joint_encoder\scripts\live_ads1256_scaled_monitor.py`.
- The wrist camera path uses a RealSense D405 for the OAK-1 W primary wrist RGB observation role and auxiliary depth. A separate replacement for the original iPhone/Record3D pose stream is still unresolved.
- The raw D405 + encoder recorder has passed a three-run 30 s stability check with no RealSense frame gaps and matching RGB/depth/video/frame-table counts.
- Dataset packaging research is staged under `dataset_packaging\` with LeRobot-style export as the likely target.

## Phase 1: Lock Down Joint Encoder Mapping

Goal: make the six-channel encoder path repeatable and documented.

- [x] Confirm Nucleo USB programming and COM7 serial output.
- [x] Confirm ADS1256 SPI communication through the PCB path.
- [x] Confirm six channels can stream through `CH0` through `CH5`.
- [x] Create `0..1000` calibration and scaled monitor.
- [x] Assign final physical joint names to `CH0` through `CH5`.
- [x] Save one clean final calibration session with each joint moved one at a time.
- [ ] Update `joint_encoder\stm32\nucleo_f042k6_dexumi_socket_lookup.md` if any jumper mapping changes.

Exit criteria:

- Each physical joint has a known channel, direction, min, max, and rest value.
- The scaled monitor shows all six joints in the expected direction.
- The wiring table is reliable enough to rebuild the setup from scratch.

## Phase 2: Stabilize Encoder Data Logging

Goal: move from live debugging to reusable data capture.

- [ ] Add a timestamped encoder logger for scaled values.
- [ ] Save logs under `joint_encoder\logs\` with date/session names.
- [ ] Include calibration file path or hash in each session metadata file.
- [ ] Decide the target sample rate for training data.

Exit criteria:

- A single command can record scaled six-channel encoder data with timestamps.
- Logs can be replayed or converted without needing the live hardware.

## Phase 3: Bring Up Wrist Camera

Goal: use the RealSense D405 as the primary wide-angle wrist RGB observation camera while retaining depth as an auxiliary stream.

- [x] Confirm the D405 is detected by serial number.
- [x] Capture RGB, depth, intrinsics, and timestamps.
- [x] Save short synchronized camera + encoder recordings.
- [ ] Save a short wrist-mounted movement recording.
- [ ] Test ArUco marker pose if a marker can be mounted.
- [ ] Test RGB-D visual odometry as a marker-free pose experiment.

Exit criteria:

- Camera frames are saved consistently under `wrist_camera\captures\`.
- Intrinsics and depth scale are recorded with each capture session.
- The project has a decision on pose source: marker, RGB-D odometry, SLAM, or external tracker.

## Phase 4: Synchronize Encoder and Camera

Goal: collect episodes that combine hand pose and wrist-camera observations.

- [x] Define one local raw session folder format.
- [x] Record encoder stream and camera stream at the same time.
- [x] Store timestamps from both sources.
- [x] Add a simple session metadata file.
- [x] Validate three 30 s runs for frame continuity and encoder-camera timestamp alignment.
- [ ] Verify one replay script can align encoder and camera timestamps.
- [ ] Record one real manipulation episode with wrist-mounted D405 and moving encoders.

Exit criteria:

- One raw session contains encoder data, camera data, calibration references, and metadata.
- The session can be inspected offline.

## Phase 5: Dataset Packaging

Goal: prepare data for training with a LeRobot-style structure.

- [ ] Finalize raw session fields.
- [ ] Add exporter scripts under `dataset_packaging\export_scripts\`.
- [ ] Map encoder values to `observation.state`.
- [ ] Map wrist RGB frames to `observation.images.wrist`.
- [ ] Keep depth as sidecar data at first unless a training pipeline needs it.

Exit criteria:

- A raw session can be converted into a repeatable dataset package.
- Dataset fields match the conventions documented in `dataset_packaging\lerobot_dataset_research.md`.

## Immediate Next Move

Run a real short manipulation recording using the validated synchronized recorder:

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "short wrist camera manipulation test"
```

The purpose is to confirm that the stable recording pipeline still behaves well when the wrist camera, hand, encoders, and object scene are moving.
