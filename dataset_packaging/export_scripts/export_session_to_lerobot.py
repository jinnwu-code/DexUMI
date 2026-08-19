#!/usr/bin/env python3
"""Export one Jinn DexUMI raw recording into a LeRobot-style dataset folder.

The recorder already stores a LeRobot-inspired session. This script turns that
session into a cleaner training-facing dataset package by:

- copying the RGB MP4 into the standard video path,
- copying depth and debug sidecars,
- rebuilding observation.state from raw encoder values and the active calibration,
- writing data/meta Parquet tables,
- writing info/stats/validation metadata.

This is intentionally a local/exportable layout, not a Hugging Face Hub upload.
"""

from __future__ import annotations

import argparse
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CALIBRATION = (
    REPO_ROOT / "joint_encoder" / "calibration" / "ads1256_encoder_calibration_0_1000.json"
)
DEFAULT_OUTPUT_ROOT = REPO_ROOT / "dataset_packaging" / "lerobot_exports"

VIDEO_KEY = "observation.images.wrist"
DEPTH_KEY = "observation.depth.wrist"
STATE_KEY = "observation.state"
RAW_STATE_KEY = "observation.state.raw_encoder"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--session",
        type=Path,
        required=True,
        help="Raw recording session folder, e.g. wrist_camera/recordings/session_...",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Output dataset folder. Default: dataset_packaging/lerobot_exports/<session_name>",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=DEFAULT_OUTPUT_ROOT,
        help="Output root used when --output is omitted.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=DEFAULT_CALIBRATION,
        help="Calibration JSON used to recompute 0..1000 encoder state from raw values.",
    )
    parser.add_argument(
        "--channels",
        default="0,1,2,3,4,5",
        help="Comma-separated encoder channels for observation.state.",
    )
    parser.add_argument(
        "--use-stored-scaled",
        action="store_true",
        help="Use scaled values already stored in the session instead of recomputing from raw.",
    )
    parser.add_argument(
        "--copy-depth",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Copy uint16 depth chunks as sidecars. Enabled by default.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Replace output folder if it already exists.",
    )
    return parser.parse_args()


def parse_channel_list(text: str) -> list[int]:
    channels: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        value = int(part)
        if value < 0 or value > 7:
            raise ValueError(f"Channel out of range 0..7: {value}")
        channels.append(value)
    return channels


def read_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str), encoding="utf-8")


def read_table(stem: Path) -> pd.DataFrame:
    parquet_path = stem.with_suffix(".parquet")
    csv_path = stem.with_suffix(".csv")
    if parquet_path.exists():
        return pd.read_parquet(parquet_path)
    if csv_path.exists():
        return pd.read_csv(csv_path)
    raise FileNotFoundError(f"Missing table: {parquet_path} or {csv_path}")


def write_table(df: pd.DataFrame, stem: Path) -> Path:
    stem.parent.mkdir(parents=True, exist_ok=True)
    path = stem.with_suffix(".parquet")
    df.to_parquet(path, index=False)
    return path


def scale_raw(raw: float, entry: dict[str, Any]) -> float:
    raw_min = float(entry["raw_min"])
    raw_max = float(entry["raw_max"])
    span = raw_max - raw_min
    scaled = 0.0 if span == 0 else (float(raw) - raw_min) / span * 1000.0
    if bool(entry.get("invert", False)):
        scaled = 1000.0 - scaled
    return max(0.0, min(1000.0, scaled))


def state_from_row(
    row: pd.Series,
    channels: list[int],
    calibration: dict[str, Any] | None,
    use_stored_scaled: bool,
) -> tuple[list[float], list[float]]:
    state: list[float] = []
    raw_state: list[float] = []
    entries = (calibration or {}).get("channels", {})
    for channel in channels:
        raw_key = f"encoder.ch{channel}.raw"
        scaled_key = f"encoder.ch{channel}.scaled"
        raw = float(row[raw_key])
        raw_state.append(raw)
        if use_stored_scaled:
            state.append(float(row[scaled_key]))
        else:
            entry = entries.get(str(channel))
            if entry is None:
                raise KeyError(f"CH{channel} missing from calibration JSON.")
            state.append(float(scale_raw(raw, entry)))
    return state, raw_state


def video_frame_count(path: Path) -> tuple[int, float, bool]:
    cap = cv2.VideoCapture(str(path))
    opened = cap.isOpened()
    frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) if opened else 0
    fps = float(cap.get(cv2.CAP_PROP_FPS)) if opened else 0.0
    cap.release()
    return frames, fps, opened


def count_depth_frames(depth_dir: Path) -> tuple[int, int]:
    if not depth_dir.exists():
        return 0, 0
    frame_count = 0
    chunk_count = 0
    for path in sorted(depth_dir.glob("depth_chunk_*.npz")):
        with np.load(path) as z:
            if "depth" not in z.files:
                continue
            depth = z["depth"]
            frame_count += int(depth.shape[0]) if depth.ndim == 3 else 1
            chunk_count += 1
    return frame_count, chunk_count


def prepare_output(output: Path, overwrite: bool) -> None:
    if output.exists():
        if not overwrite:
            raise FileExistsError(f"Output already exists: {output}. Use --overwrite to replace it.")
        shutil.rmtree(output)
    (output / "data" / "chunk-000").mkdir(parents=True)
    (output / "videos" / VIDEO_KEY / "chunk-000").mkdir(parents=True)
    (output / "meta" / "episodes" / "chunk-000").mkdir(parents=True)
    (output / "sidecars" / "camera").mkdir(parents=True)
    (output / "sidecars" / "encoder").mkdir(parents=True)


def copy_if_exists(src: Path, dst: Path) -> bool:
    if not src.exists():
        return False
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    return True


def copy_depth_sidecars(session: Path, output: Path) -> tuple[int, int]:
    src = session / "sidecars" / "camera" / "depth_chunks"
    dst = output / "sidecars" / "camera" / "depth_chunks"
    if not src.exists():
        return 0, 0
    shutil.copytree(src, dst)
    return count_depth_frames(dst)


def build_export_frame_table(
    source_df: pd.DataFrame,
    channels: list[int],
    calibration: dict[str, Any] | None,
    use_stored_scaled: bool,
) -> pd.DataFrame:
    rows: list[dict[str, Any]] = []
    for _, row in source_df.iterrows():
        state, raw_state = state_from_row(row, channels, calibration, use_stored_scaled)
        out: dict[str, Any] = {
            "index": int(row["index"]),
            "episode_index": int(row["episode_index"]),
            "frame_index": int(row["frame_index"]),
            "timestamp": float(row["timestamp"]),
            "task_index": int(row.get("task_index", 0)),
            "task": str(row.get("task", "")),
            STATE_KEY: state,
            RAW_STATE_KEY: raw_state,
            f"{VIDEO_KEY}.frame_index": int(row.get("rgb_video_frame_index", row["frame_index"])),
            "encoder_sample_index": int(row["encoder_sample_index"]) if pd.notna(row.get("encoder_sample_index")) else None,
            "encoder_camera_delta_ns": int(row["encoder_camera_delta_ns"]) if pd.notna(row.get("encoder_camera_delta_ns")) else None,
            "camera_color_frame_number": int(row["camera_color_frame_number"]),
            "camera_depth_frame_number": int(row["camera_depth_frame_number"]),
            "camera_color_timestamp_ms": float(row["camera_color_timestamp_ms"]),
            "camera_depth_timestamp_ms": float(row["camera_depth_timestamp_ms"]),
        }
        for channel, value in zip(channels, state):
            out[f"encoder.ch{channel}.scaled"] = value
        for channel, value in zip(channels, raw_state):
            out[f"encoder.ch{channel}.raw"] = value
        rows.append(out)
    return pd.DataFrame(rows)


def compute_stats(df: pd.DataFrame, channels: list[int]) -> dict[str, Any]:
    state = np.asarray(df[STATE_KEY].to_list(), dtype=np.float32)
    raw_state = np.asarray(df[RAW_STATE_KEY].to_list(), dtype=np.float32)
    stats = {
        STATE_KEY: {
            "min": state.min(axis=0).round(3).tolist(),
            "max": state.max(axis=0).round(3).tolist(),
            "mean": state.mean(axis=0).round(3).tolist(),
            "std": state.std(axis=0).round(3).tolist(),
            "names": [f"ch{channel}_scaled" for channel in channels],
        },
        RAW_STATE_KEY: {
            "min": raw_state.min(axis=0).round(3).tolist(),
            "max": raw_state.max(axis=0).round(3).tolist(),
            "mean": raw_state.mean(axis=0).round(3).tolist(),
            "std": raw_state.std(axis=0).round(3).tolist(),
            "names": [f"ch{channel}_raw" for channel in channels],
        },
        "timestamp": {
            "min": float(df["timestamp"].min()),
            "max": float(df["timestamp"].max()),
            "mean_dt": float(df["timestamp"].diff().dropna().mean()) if len(df) > 1 else 0.0,
        },
    }
    return stats


def validate_export(output: Path, copy_depth: bool) -> dict[str, Any]:
    data = pd.read_parquet(output / "data" / "chunk-000" / "file-000.parquet")
    video_path = output / "videos" / VIDEO_KEY / "chunk-000" / "file-000.mp4"
    video_frames, video_fps, video_opened = video_frame_count(video_path)
    depth_frames, depth_chunks = count_depth_frames(output / "sidecars" / "camera" / "depth_chunks")
    timestamps = data["timestamp"]
    deltas = data["encoder_camera_delta_ns"].dropna().abs() / 1e6

    checks = {
        "data_rows": int(len(data)),
        "video_opened": bool(video_opened),
        "video_frames": int(video_frames),
        "video_fps": float(video_fps),
        "depth_frames": int(depth_frames),
        "depth_chunks": int(depth_chunks),
        "timestamps_monotonic": bool(timestamps.is_monotonic_increasing),
        "state_length_ok": bool(all(len(v) == 6 for v in data[STATE_KEY])),
        "video_frame_count_matches": bool(video_frames == len(data)),
        "depth_frame_count_matches": bool((not copy_depth) or depth_frames == len(data)),
        "encoder_camera_abs_delta_ms_mean": float(deltas.mean()) if len(deltas) else None,
        "encoder_camera_abs_delta_ms_p95": float(deltas.quantile(0.95)) if len(deltas) else None,
        "encoder_camera_abs_delta_ms_max": float(deltas.max()) if len(deltas) else None,
    }
    checks["passed"] = bool(
        checks["video_opened"]
        and checks["video_frame_count_matches"]
        and checks["depth_frame_count_matches"]
        and checks["timestamps_monotonic"]
        and checks["state_length_ok"]
    )
    return checks


def main() -> int:
    args = parse_args()
    channels = parse_channel_list(args.channels)
    session = args.session
    output = args.output or (args.output_root / session.name)

    if not session.exists():
        raise SystemExit(f"Session does not exist: {session}")

    calibration = None if args.use_stored_scaled else read_json(args.calibration)
    source_info = read_json(session / "meta" / "info.json")
    source_args = read_json(session / "meta" / "recording_args.json")
    source_df = read_table(session / "data" / "chunk-000" / "file-000")

    prepare_output(output, args.overwrite)

    export_df = build_export_frame_table(
        source_df=source_df,
        channels=channels,
        calibration=calibration,
        use_stored_scaled=args.use_stored_scaled,
    )
    data_path = write_table(export_df, output / "data" / "chunk-000" / "file-000")

    src_video = session / "videos" / VIDEO_KEY / "chunk-000" / "file-000.mp4"
    dst_video = output / "videos" / VIDEO_KEY / "chunk-000" / "file-000.mp4"
    if not copy_if_exists(src_video, dst_video):
        raise FileNotFoundError(f"Missing source RGB video: {src_video}")

    copy_if_exists(
        session / "sidecars" / "camera" / "intrinsics.json",
        output / "sidecars" / "camera" / "intrinsics.json",
    )
    copy_if_exists(
        session / "sidecars" / "camera" / "frames.parquet",
        output / "sidecars" / "camera" / "frames.parquet",
    )
    copy_if_exists(
        session / "sidecars" / "camera" / "timing.parquet",
        output / "sidecars" / "camera" / "timing.parquet",
    )
    copy_if_exists(
        session / "sidecars" / "encoder" / "encoder.parquet",
        output / "sidecars" / "encoder" / "encoder.parquet",
    )
    depth_frames = 0
    depth_chunks = 0
    if args.copy_depth:
        depth_frames, depth_chunks = copy_depth_sidecars(session, output)

    task = str(export_df["task"].iloc[0]) if len(export_df) else ""
    tasks_df = pd.DataFrame([{"task_index": 0, "task": task}])
    tasks_path = write_table(tasks_df, output / "meta" / "tasks")

    episodes_df = pd.DataFrame(
        [
            {
                "episode_index": 0,
                "task_index": 0,
                "length": int(len(export_df)),
                "from_index": 0,
                "to_index": int(max(0, len(export_df) - 1)),
                "from_timestamp": float(export_df["timestamp"].min()) if len(export_df) else 0.0,
                "to_timestamp": float(export_df["timestamp"].max()) if len(export_df) else 0.0,
            }
        ]
    )
    episodes_path = write_table(episodes_df, output / "meta" / "episodes" / "chunk-000" / "file-000")

    fps = int(source_info.get("fps", source_args.get("requested_camera", {}).get("fps", 30)))
    height = int(source_info.get("features", {}).get(VIDEO_KEY, {}).get("shape", [480, 640, 3])[0])
    width = int(source_info.get("features", {}).get(VIDEO_KEY, {}).get("shape", [480, 640, 3])[1])

    info = {
        "codebase_version": "jinn-dexumi-lerobot-export-v0",
        "exported_at": datetime.now(timezone.utc).isoformat(),
        "source_session": str(session),
        "fps": fps,
        "robot_type": "dexumi_jinn_hand",
        "total_episodes": 1,
        "total_frames": int(len(export_df)),
        "total_tasks": 1,
        "data_path": "data/chunk-000/file-000.parquet",
        "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
        "features": {
            "timestamp": {"dtype": "float32", "shape": [1]},
            STATE_KEY: {
                "dtype": "float32",
                "shape": [len(channels)],
                "names": [f"ch{channel}_scaled" for channel in channels],
            },
            RAW_STATE_KEY: {
                "dtype": "float32",
                "shape": [len(channels)],
                "names": [f"ch{channel}_raw" for channel in channels],
            },
            VIDEO_KEY: {
                "dtype": "video",
                "shape": [height, width, 3],
                "names": ["height", "width", "channel"],
                "info": {
                    "video.fps": fps,
                    "video.codec": "mp4v",
                    "video.path": f"videos/{VIDEO_KEY}/chunk-000/file-000.mp4",
                },
            },
            DEPTH_KEY: {
                "dtype": "uint16",
                "shape": [height, width],
                "sidecar": "sidecars/camera/depth_chunks/depth_chunk_*.npz"
                if args.copy_depth
                else None,
                "note": "Depth is copied as lossless uint16 sidecar chunks; RGB/state are training-facing fields.",
            },
            "task": {"dtype": "string", "shape": [1]},
        },
        "actual_files": {
            "data": str(data_path.relative_to(output)),
            "video": str(dst_video.relative_to(output)),
            "tasks": str(tasks_path.relative_to(output)),
            "episodes": str(episodes_path.relative_to(output)),
            "stats": "meta/stats.json",
            "validation": "meta/validation_report.json",
        },
        "calibration": {
            "path": None if args.use_stored_scaled else str(args.calibration),
            "mode": "stored_scaled" if args.use_stored_scaled else "recomputed_from_raw",
        },
    }
    write_json(output / "meta" / "info.json", info)
    write_json(output / "meta" / "stats.json", compute_stats(export_df, channels))

    validation = validate_export(output, args.copy_depth)
    validation.update(
        {
            "source_session": str(session),
            "output": str(output),
            "depth_copied": bool(args.copy_depth),
            "depth_frames_copied": int(depth_frames),
            "depth_chunks_copied": int(depth_chunks),
        }
    )
    write_json(output / "meta" / "validation_report.json", validation)

    print(f"Exported session: {session}")
    print(f"Output dataset:  {output}")
    print(f"Data table:      {data_path}")
    print(f"RGB video:       {dst_video}")
    print(f"Validation:      {'PASS' if validation['passed'] else 'FAIL'}")
    print(
        "Frames data/video/depth: "
        f"{validation['data_rows']}/{validation['video_frames']}/{validation['depth_frames']}"
    )
    if validation["encoder_camera_abs_delta_ms_p95"] is not None:
        print(
            "Encoder-camera dt p95: "
            f"{validation['encoder_camera_abs_delta_ms_p95']:.2f} ms"
        )

    return 0 if validation["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
