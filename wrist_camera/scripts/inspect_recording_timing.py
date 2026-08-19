#!/usr/bin/env python3
"""Inspect timing and dropped-frame indicators for a recorded session."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import pandas as pd


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Summarize timing quality for a LeRobot-style raw session."
    )
    parser.add_argument("session", type=Path, help="Session folder under wrist_camera/recordings.")
    return parser.parse_args()


def read_table(path_without_suffix: Path) -> pd.DataFrame:
    parquet = path_without_suffix.with_suffix(".parquet")
    csv = path_without_suffix.with_suffix(".csv")
    if parquet.exists():
        return pd.read_parquet(parquet)
    if csv.exists():
        return pd.read_csv(csv)
    raise FileNotFoundError(f"Could not find {parquet} or {csv}")


def describe_ms(series: pd.Series) -> str:
    if series.empty:
        return "n/a"
    return (
        f"mean={series.mean():.2f} "
        f"p95={series.quantile(0.95):.2f} "
        f"max={series.max():.2f}"
    )


def main() -> int:
    args = parse_args()
    root = args.session
    frames = read_table(root / "sidecars" / "camera" / "frames")
    data = read_table(root / "data" / "chunk-000" / "file-000")
    timing_path = root / "sidecars" / "camera" / "timing"
    timing = None
    try:
        timing = read_table(timing_path)
    except FileNotFoundError:
        pass

    print(f"Session: {root}")
    print(f"Data rows: {len(data)}")
    print(f"Camera rows: {len(frames)}")

    rgb_path = root / "videos" / "observation.images.wrist" / "chunk-000" / "file-000.mp4"
    cap = cv2.VideoCapture(str(rgb_path))
    print(
        "Video: "
        f"opened={cap.isOpened()} "
        f"frames={int(cap.get(cv2.CAP_PROP_FRAME_COUNT))} "
        f"fps={cap.get(cv2.CAP_PROP_FPS):.2f}"
    )
    cap.release()

    if len(frames) > 1:
        frame_gaps = frames["color_frame_number"].diff().dropna()
        dropped_like = int((frame_gaps > 1).sum())
        loop_dt_ms = frames["monotonic_time_ns"].diff().dropna() / 1e6
        rs_dt_ms = frames["color_timestamp_ms"].diff().dropna()
        print(f"RealSense frame-number gap events: {dropped_like}")
        print("Frame-number gap counts:")
        print(frame_gaps.value_counts().sort_index().to_string())
        print(f"Host loop dt ms: {describe_ms(loop_dt_ms)}")
        print(f"RealSense timestamp dt ms: {describe_ms(rs_dt_ms)}")

    if "encoder_camera_delta_ns" in data.columns:
        delta_ms = data["encoder_camera_delta_ns"].dropna().abs() / 1e6
        if not delta_ms.empty:
            print(f"Encoder-camera nearest-sample abs delta ms: {describe_ms(delta_ms)}")

    if timing is not None and not timing.empty:
        print("Capture-loop timing ms:")
        for column in [
            "camera_wait_ms",
            "video_write_ms",
            "depth_enqueue_ms",
            "preview_ms",
            "loop_ms",
        ]:
            if column in timing:
                print(f"  {column}: {describe_ms(timing[column])}")

    meta_path = root / "meta" / "recording_args.json"
    if meta_path.exists():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        dropped_depth = meta.get("depth_writer_dropped")
        if dropped_depth is not None:
            print(f"Depth writer dropped frames: {dropped_depth}")
        depth_writer = meta.get("depth_writer")
        if depth_writer is not None:
            print(
                "Depth writer: "
                f"mode={depth_writer.get('mode')} "
                f"workers={depth_writer.get('worker_count')} "
                f"queue_size={depth_writer.get('queue_size')} "
                f"chunk_size={depth_writer.get('chunk_size')} "
                f"dropped={depth_writer.get('dropped')}"
            )
        video_writer = meta.get("video_writer")
        if video_writer is not None:
            print(
                "Video writer: "
                f"mode={video_writer.get('mode')} "
                f"enqueued={video_writer.get('enqueued')} "
                f"written={video_writer.get('written')} "
                f"blocked_puts={video_writer.get('blocked_puts')} "
                f"max_queue_depth={video_writer.get('max_queue_depth')}"
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
