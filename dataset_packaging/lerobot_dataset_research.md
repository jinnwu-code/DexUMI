# LeRobot Dataset Packaging Research

Research date: 2026-07-02

## Main Takeaway

LeRobot's current dataset direction is `LeRobotDataset v3.0`: a standardized robot-learning dataset format built around:

- Apache Parquet for low-dimensional time-series data.
- MP4 video shards for camera observations.
- Metadata files that describe schema, tasks, statistics, and episode boundaries.

For DexUMI, this means we should avoid inventing a folder-per-trial pile of CSVs and loose videos as the final training format. The current recorder now writes a LeRobot-inspired local session immediately, with MP4 under `videos/`, frame tables under `data/`, and schema/episode metadata under `meta/`.

## Storage Layout

The documented v3 layout is approximately:

```text
dataset_root/
  data/
    chunk-000/
      file-000.parquet
      file-001.parquet
  videos/
    observation.images.<camera_name>/
      chunk-000/
        file-000.mp4
        file-001.mp4
  meta/
    info.json
    stats.json
    tasks.parquet
    episodes/
      chunk-000/
        file-000.parquet
```

Important shift from older formats: v3 stores many episodes per Parquet/MP4 file. Episode boundaries are recovered from metadata rather than from one file per episode.

## Typical Feature Names

Common LeRobot keys look like:

```text
observation.state
action
observation.images.<camera_name>
timestamp
task
episode_index
frame_index
index
```

For larger converted datasets, docs also show more specific feature names such as:

```text
observation.state.joint_position
observation.state.cartesian_position
observation.images.wrist_left
action.joint_position
```

## Dataset Creation API

The source code exposes:

```python
dataset = LeRobotDataset.create(
    repo_id="user/dataset_name",
    fps=30,
    features=features,
    root="...",
    robot_type="...",
    use_videos=True,
    streaming_encoding=True,
)

dataset.add_frame(frame)
dataset.save_episode()
dataset.finalize()
```

`finalize()` is important. The docs warn that it closes Parquet writers and writes metadata footers; without it, Parquet files can be incomplete or invalid.

## What DexUMI Should Store

For our current DexUMI hand bring-up, the minimum useful frame should be:

```text
timestamp
observation.state              float32[6]   # scaled encoders 0..1000, CH0..CH5
observation.state.raw_encoder  float32[6]   # optional raw ADS counts for debugging
observation.images.wrist       image/video  # RealSense D405 RGB frame
task                           string       # natural language instruction
```

Later, if the robot hand has commanded target positions, add:

```text
action                         float32[6]
```

If using the D405 depth stream, there are two options:

1. Keep depth outside LeRobot at first for debugging.
2. Add a depth feature once RGB/state packaging is stable.

## Current Local DexUMI Plan

1. Record synchronized LeRobot-inspired raw sessions:

```text
wrist_camera/recordings/session_YYYYMMDD_HHMMSS/
  meta/
    info.json
    recording_args.json
    tasks.parquet or tasks.csv
    episodes/chunk-000/file-000.parquet or file-000.csv
  data/chunk-000/file-000.parquet or file-000.csv
  videos/observation.images.wrist/chunk-000/file-000.mp4
  sidecars/
    camera/intrinsics.json
    camera/frames.parquet or frames.csv
    camera/depth_chunks/depth_chunk_*.npz
    encoder/encoder.parquet or encoder.csv
```

2. Use `data/chunk-000/file-000.*` as the training-facing frame table:

```text
observation.state = [CH0_scaled, ..., CH5_scaled]
observation.images.wrist = RGB video frames
timestamp = synchronized frame timestamp
task = text task label
```

3. After the recorder format is stable, write a final exporter that turns this local session into a fully finalized `LeRobotDataset` using `LeRobotDataset.create()`, `add_frame()`, `save_episode()`, and `finalize()`.

4. Only after validation, push datasets to the Hugging Face Hub if sharing/training infrastructure needs it.

## Practical Notes

- LeRobot supports loading datasets locally or from the Hub.
- It supports temporal windows using `delta_timestamps`, useful for policies that need previous camera frames.
- Images are stored raw during recording; image augmentation is intended at training time.
- Tooling exists for deleting episodes, splitting, merging, adding/removing features, converting image datasets to video, and visualizing datasets.
- For large datasets, v3 reduces file count and improves loading by sharding many episodes into fewer larger files.

## Source Links

- LeRobot GitHub README: https://github.com/huggingface/lerobot
- LeRobotDataset v3.0 docs: https://huggingface.co/docs/lerobot/lerobot-dataset-v3
- Dataset tools docs: https://huggingface.co/docs/lerobot/using_dataset_tools
- Porting datasets docs: https://huggingface.co/docs/lerobot/porting_datasets_v3
- LeRobotDataset source: https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/lerobot_dataset.py
