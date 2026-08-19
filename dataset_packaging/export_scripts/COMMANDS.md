# Dataset Packaging Command Sheet

This folder contains dataset conversion scripts.

## Current Status

The first local LeRobot-style exporter is implemented:

- `export_session_to_lerobot.py`: converts one `wrist_camera\recordings\session_*` folder into a cleaner dataset package under `dataset_packaging\lerobot_exports\`.

## Export One Session

Export the current validated manipulation recording:

```powershell
python dataset_packaging\export_scripts\export_session_to_lerobot.py --session wrist_camera\recordings\session_20260703_104414
```

Export to a specific output folder:

```powershell
python dataset_packaging\export_scripts\export_session_to_lerobot.py --session wrist_camera\recordings\session_20260703_104414 --output dataset_packaging\lerobot_exports\session_20260703_104414
```

If you intentionally want to replace an existing export:

```powershell
python dataset_packaging\export_scripts\export_session_to_lerobot.py --session wrist_camera\recordings\session_20260703_104414 --overwrite
```

By default, the exporter recomputes `observation.state` from raw encoder values using:

```text
joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json
```

Use `--use-stored-scaled` only if you want the original scaled values stored at recording time.

## Exported Layout

```text
dataset_packaging\lerobot_exports\SESSION_NAME\
  data\chunk-000\file-000.parquet
  videos\observation.images.wrist\chunk-000\file-000.mp4
  meta\info.json
  meta\stats.json
  meta\validation_report.json
  meta\tasks.parquet
  meta\episodes\chunk-000\file-000.parquet
  sidecars\camera\depth_chunks\depth_chunk_*.npz
  sidecars\camera\intrinsics.json
  sidecars\encoder\encoder.parquet
```

## Reference

See `dataset_packaging\lerobot_dataset_research.md` for the current dataset format notes.
