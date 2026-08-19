#!/usr/bin/env python3
"""Estimate the camera-to-wrist pivot offset from a pure-rotation trajectory."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input",
        required=True,
        type=Path,
        help="Pose output folder containing trajectory.csv, or a trajectory.csv path.",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("wrist_camera/calibration/d405_to_hand_extrinsic.json"),
        help="Calibration JSON to update when --write-config is used.",
    )
    parser.add_argument(
        "--write-config",
        action="store_true",
        help="Write the estimated camera-frame offset into config translation_m.",
    )
    parser.add_argument(
        "--max-offset-m",
        type=float,
        default=0.20,
        help="Reject estimates longer than this; protects against bad non-pivot recordings.",
    )
    return parser.parse_args()


def trajectory_path(input_path: Path) -> Path:
    path = input_path.resolve()
    if path.is_dir():
        path = path / "trajectory.csv"
    if not path.exists():
        raise SystemExit(f"Trajectory file not found: {path}")
    return path


def load_poses(path: Path) -> list[np.ndarray]:
    dataframe = pd.read_csv(path)
    pose_columns = [f"pose_{index}" for index in range(16)]
    missing = [column for column in pose_columns if column not in dataframe.columns]
    if missing:
        raise SystemExit(f"Trajectory is missing pose matrix columns: {missing}")
    if "success" in dataframe.columns:
        dataframe = dataframe[dataframe["success"].astype(str).str.lower() == "true"]
    poses = [
        row[pose_columns].to_numpy(dtype=float).reshape(4, 4)
        for _, row in dataframe.iterrows()
    ]
    if len(poses) < 10:
        raise SystemExit("Need at least 10 successful poses for pivot calibration.")
    return poses


def estimate_offset_camera_frame(poses: list[np.ndarray]) -> tuple[np.ndarray, dict]:
    reference = poses[0]
    r0 = reference[:3, :3]
    t0 = reference[:3, 3]
    a_rows = []
    b_rows = []
    for pose in poses[1:]:
        a_rows.append(pose[:3, :3] - r0)
        b_rows.append(t0 - pose[:3, 3])
    a = np.concatenate(a_rows, axis=0)
    b = np.concatenate(b_rows, axis=0)
    offset, residuals, rank, singular_values = np.linalg.lstsq(a, b, rcond=None)
    wrist_points = np.stack(
        [pose[:3, :3] @ offset + pose[:3, 3] for pose in poses],
        axis=0,
    )
    camera_points = np.stack([pose[:3, 3] for pose in poses], axis=0)

    wrist_center = np.mean(wrist_points, axis=0)
    camera_center = np.mean(camera_points, axis=0)
    wrist_errors = np.linalg.norm(wrist_points - wrist_center, axis=1)
    camera_errors = np.linalg.norm(camera_points - camera_center, axis=1)
    summary = {
        "pose_count": len(poses),
        "rank": int(rank),
        "singular_values": [float(v) for v in singular_values],
        "offset_camera_to_wrist_m": [float(v) for v in offset],
        "offset_camera_to_wrist_mm": [float(v * 1000.0) for v in offset],
        "offset_norm_mm": float(np.linalg.norm(offset) * 1000.0),
        "camera_center_sway_rms_mm_before": float(
            np.sqrt(np.mean(camera_errors**2)) * 1000.0
        ),
        "wrist_pivot_sway_rms_mm_after": float(
            np.sqrt(np.mean(wrist_errors**2)) * 1000.0
        ),
        "camera_center_sway_max_mm_before": float(np.max(camera_errors) * 1000.0),
        "wrist_pivot_sway_max_mm_after": float(np.max(wrist_errors) * 1000.0),
    }
    return offset, summary


def update_config(config_path: Path, offset: np.ndarray, summary: dict) -> None:
    config = json.loads(config_path.read_text(encoding="utf-8"))
    config["translation_m"] = [float(v) for v in offset]
    config["translation_source"] = {
        "method": "estimated from pure wrist-pivot rotation trajectory",
        "translation_m_meaning": "hand/wrist origin expressed in the camera frame for camera_from_hand",
        "fit_summary": summary,
    }
    notes = config.setdefault("notes", [])
    notes.append(
        "translation_m was estimated from a pure-rotation pivot recording using least squares, minimizing wrist-point sway."
    )
    config_path.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")


def main() -> int:
    args = parse_args()
    path = trajectory_path(args.input)
    poses = load_poses(path)
    offset, summary = estimate_offset_camera_frame(poses)
    if np.linalg.norm(offset) > args.max_offset_m:
        summary["accepted"] = False
        print(json.dumps(summary, indent=2))
        raise SystemExit(
            f"Estimated offset is longer than --max-offset-m ({args.max_offset_m} m). "
            "Use a cleaner pure-rotation recording."
        )
    summary["accepted"] = True
    if args.write_config:
        update_config(args.config.resolve(), offset, summary)
        summary["updated_config"] = str(args.config.resolve())
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
