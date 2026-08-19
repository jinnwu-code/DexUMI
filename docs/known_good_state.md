# Known-Good State

This document captures the current working baseline. Use it before changing firmware, wiring, dependencies, calibration, or recording scripts.

## Environment

Environment name:

```text
jinn-dexumi
```

Pinned dependency files:

- [environment.yml](../environment.yml)
- [requirements.txt](../requirements.txt)

Current verified dependency versions:

```text
numpy: 1.26.4
matplotlib: 3.8.4
pandas: 2.3.3
opencv-contrib-python: 4.10.0.84
open3d: 0.19.0
pyrealsense2: 2.58.2
BLAS: OpenBLAS
```

Verification command:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
```

Why the pins matter:

- The previous NumPy/MKL stack caused native Windows `0xc06d007f` crashes in NumPy linalg and Matplotlib rendering.
- The current environment uses OpenBLAS and conservative package versions.

## Encoder Known-Good State

Active command:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Calibration:

- [joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json](../joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json)

Wiring:

- [joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md](../joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md)

Known assumptions:

- Active STM32/Nucleo port: `COM7`.
- Active baud: `230400`.
- Active data fields: `CH0_raw` through `CH5_raw`.
- Scaled display range: `0..1000`.
- Confirmed mapping: CH0 thumb-index spread, CH1 thumb-palm swing, CH2 index, CH3 middle, CH4 ring, and CH5 pinky.
- Direction convention: validated against the custom mechanism. Higher scaled values mean CH0 is farther from the index, CH1 is closer to the palm, and CH2 through CH5 are more closed.
- Final calibration source: `joint_encoder/logs/final_joint_calibration.txt` (5,781 samples).

## Camera Recording Known-Good State

The synchronized D405 + encoder recorder passed a three-run stability check.

Validation log:

- [wrist_camera/recording_validation.md](../wrist_camera/recording_validation.md)

Main recording command:

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "short wrist camera manipulation test"
```

Replay command:

```powershell
python wrist_camera\scripts\replay_recording_gui.py --session wrist_camera\recordings\session_20260703_104414
```

## Pose Tracking Known-Good State

Current basic SLAM baseline command:

```powershell
python wrist_camera\scripts\offline_rgbd_basic_slam_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --max-frames 90 --odom-width 320 --odom-height 240 --status-every 10
```

Smoke-test result on `session_20260703_104414`:

```text
processed_frames: 90
success_rate_excluding_first: 1.0
keyframes: 6
loop_candidates: 3
sparse_map_points: 471
failure_count: 0
```

Visualization command:

```powershell
python wrist_camera\scripts\visualize_offline_pose_3d_animation.py --input wrist_camera\captures\basic_slam_outputs\session_20260703_104414 --title "Basic RGB-D SLAM Baseline"
```

Pose tracking is not final. Concerns and future upgrades are tracked in:

- [wrist_camera/pose_tracking_future_work.md](../wrist_camera/pose_tracking_future_work.md)

## Before Changing Anything

Run:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 230400
python wrist_camera\scripts\realsense_d405_camera.py --list
```

Then compare behavior against this file and [docs/hardware_status.md](hardware_status.md).
