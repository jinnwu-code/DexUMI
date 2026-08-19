# Top-Level Commands

Run commands from the repository root unless a command says otherwise.

## Environment

Activate the environment:

```powershell
conda activate jinn-dexumi
```

Check dependencies:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
```

Repair/update dependencies from pinned project files:

```powershell
conda env update -f environment.yml --prune
```

Details: [docs/setup_environment.md](docs/setup_environment.md)

## Joint Encoder

Run the current scaled six-channel monitor:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --port COM7 --baud 230400 --calibration joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Read raw STM32 serial text:

```powershell
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 230400
```

More encoder commands: [joint_encoder/scripts/COMMANDS.md](joint_encoder/scripts/COMMANDS.md)

Wiring reference: [joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md](joint_encoder/stm32/nucleo_f042k6_dexumi_socket_lookup.md)

## Wrist Camera

List RealSense devices:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
```

Record synchronized D405 + encoder data:

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "short wrist camera manipulation test"
```

Replay a saved recording:

```powershell
python wrist_camera\scripts\replay_recording_gui.py --session wrist_camera\recordings\session_20260703_104414
```

Run basic offline RGB-D SLAM baseline:

```powershell
python wrist_camera\scripts\offline_rgbd_basic_slam_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --max-frames 90 --odom-width 320 --odom-height 240 --status-every 10
```

Visualize the basic SLAM trajectory:

```powershell
python wrist_camera\scripts\visualize_offline_pose_3d_animation.py --input wrist_camera\captures\basic_slam_outputs\session_20260703_104414 --title "Basic RGB-D SLAM Baseline"
```

More camera commands: [wrist_camera/scripts/COMMANDS.md](wrist_camera/scripts/COMMANDS.md)

Pose-tracking future work: [wrist_camera/pose_tracking_future_work.md](wrist_camera/pose_tracking_future_work.md)

## Dataset Packaging

Export a recorded session to the LeRobot-style package when needed:

```powershell
python dataset_packaging\export_scripts\export_session_to_lerobot.py --help
```

More dataset commands: [dataset_packaging/export_scripts/COMMANDS.md](dataset_packaging/export_scripts/COMMANDS.md)

Dataset research: [dataset_packaging/lerobot_dataset_research.md](dataset_packaging/lerobot_dataset_research.md)

## Tactile Sensor

List serial ports before connecting to the Paxini communication board:

```powershell
python -m serial.tools.list_ports
```

Run the vendor single-sensor serial converter example:

```powershell
Set-Location -LiteralPath 'C:\Users\puyan\Downloads\paxini\GEN3标准多维触觉传感器产品资料包_20251202\【05】Communication Board 通信板\【02】Serial Converter Board 单路串口转接板'
python .\Read_Single_Sensor_Usb.py
```

More tactile commands: [tactile_sensor/scripts/COMMANDS.md](tactile_sensor/scripts/COMMANDS.md)

Paxini package inventory: [tactile_sensor/docs/paxini_package_inventory.md](tactile_sensor/docs/paxini_package_inventory.md)

## Documentation

- Handoff entry point: [HANDOFF.md](HANDOFF.md)
- Hardware status: [docs/hardware_status.md](docs/hardware_status.md)
- Known-good state: [docs/known_good_state.md](docs/known_good_state.md)
- Project roadmap: [docs/project_roadmap.md](docs/project_roadmap.md)
