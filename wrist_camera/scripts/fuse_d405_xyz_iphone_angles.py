#!/usr/bin/env python3
"""Fuse D405 hand-frame XYZ with iPhone/Record3D wrist orientation.

The D405 RGB-D odometry is currently the better local position trace for this
project, while the iPhone ARKit/Record3D pose is the better orientation signal.
This script keeps D405 tx/ty/tz untouched and replaces the orientation at each
D405 frame with the nearest/interpolated iPhone orientation using the shared
Windows monotonic clock recorded by both capture processes.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from apply_hand_camera_extrinsic import euler_xyz_deg, rotation_vector_deg


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--d405-trajectory",
        type=Path,
        required=True,
        help="D405 hand_calibrated trajectory.csv whose XYZ should be kept.",
    )
    parser.add_argument(
        "--recording-session",
        type=Path,
        required=True,
        help="Raw recording session folder containing sidecars/camera/frames.",
    )
    parser.add_argument(
        "--iphone-trajectory",
        type=Path,
        required=True,
        help="Record3D iPhone sidecar trajectory.csv whose orientation should be used.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Output folder. Default: <D405 trajectory folder>/iphone_angle_fused.",
    )
    parser.add_argument(
        "--time-offset-s",
        type=float,
        default=0.0,
        help=(
            "Optional offset added to D405 monotonic timestamps before matching "
            "iPhone samples. Positive means use a later iPhone orientation."
        ),
    )
    parser.add_argument(
        "--max-sync-gap-s",
        type=float,
        default=0.25,
        help="Warn in summary when nearest iPhone samples are farther than this.",
    )
    return parser.parse_args()


def read_camera_frames(session: Path) -> pd.DataFrame:
    stem = session / "sidecars" / "camera" / "frames"
    parquet = stem.with_suffix(".parquet")
    csv = stem.with_suffix(".csv")
    if parquet.exists():
        return pd.read_parquet(parquet)
    if csv.exists():
        return pd.read_csv(csv)
    raise SystemExit(f"Camera frame timing table not found: {parquet} or {csv}")


def rotation_from_row(row: pd.Series) -> np.ndarray:
    pose_cols = [f"pose_{i}" for i in range(16)]
    if all(col in row for col in pose_cols):
        return row[pose_cols].to_numpy(dtype=float).reshape(4, 4)[:3, :3]
    if {"qw", "qx", "qy", "qz"}.issubset(row.index):
        return quat_wxyz_to_rotation(
            float(row["qw"]),
            float(row["qx"]),
            float(row["qy"]),
            float(row["qz"]),
        )
    raise SystemExit("iPhone trajectory must contain pose_0..pose_15 or qw/qx/qy/qz.")


def quat_wxyz_to_rotation(qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
    quat = np.array([qw, qx, qy, qz], dtype=float)
    norm = float(np.linalg.norm(quat))
    if norm <= 0 or not np.isfinite(norm):
        return np.eye(3)
    w, x, y, z = quat / norm
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
            [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
            [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
        ],
        dtype=float,
    )


def rotation_to_quat_wxyz(rotation: np.ndarray) -> np.ndarray:
    trace = float(np.trace(rotation))
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2.0
        quat = np.array(
            [
                0.25 * s,
                (rotation[2, 1] - rotation[1, 2]) / s,
                (rotation[0, 2] - rotation[2, 0]) / s,
                (rotation[1, 0] - rotation[0, 1]) / s,
            ],
            dtype=float,
        )
    else:
        diag = np.diag(rotation)
        axis = int(np.argmax(diag))
        if axis == 0:
            s = np.sqrt(max(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[2, 1] - rotation[1, 2]) / s,
                    0.25 * s,
                    (rotation[0, 1] + rotation[1, 0]) / s,
                    (rotation[0, 2] + rotation[2, 0]) / s,
                ],
                dtype=float,
            )
        elif axis == 1:
            s = np.sqrt(max(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[0, 2] - rotation[2, 0]) / s,
                    (rotation[0, 1] + rotation[1, 0]) / s,
                    0.25 * s,
                    (rotation[1, 2] + rotation[2, 1]) / s,
                ],
                dtype=float,
            )
        else:
            s = np.sqrt(max(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[1, 0] - rotation[0, 1]) / s,
                    (rotation[0, 2] + rotation[2, 0]) / s,
                    (rotation[1, 2] + rotation[2, 1]) / s,
                    0.25 * s,
                ],
                dtype=float,
            )
    norm = float(np.linalg.norm(quat))
    if norm <= 0 or not np.isfinite(norm):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    quat /= norm
    if quat[0] < 0:
        quat *= -1.0
    return quat


def slerp_quat_wxyz(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    q0 = q0 / max(float(np.linalg.norm(q0)), 1e-12)
    q1 = q1 / max(float(np.linalg.norm(q1)), 1e-12)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        result = q0 + alpha * (q1 - q0)
        return result / max(float(np.linalg.norm(result)), 1e-12)
    theta_0 = float(np.arccos(np.clip(dot, -1.0, 1.0)))
    sin_0 = float(np.sin(theta_0))
    theta = theta_0 * alpha
    s0 = np.cos(theta) - dot * np.sin(theta) / sin_0
    s1 = np.sin(theta) / sin_0
    return s0 * q0 + s1 * q1


def interpolate_quaternions(
    source_t: np.ndarray, source_q: np.ndarray, query_t: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    if len(source_t) < 1:
        raise SystemExit("iPhone trajectory contains no usable orientation samples.")
    order = np.argsort(source_t)
    source_t = source_t[order]
    source_q = source_q[order]
    result = []
    nearest_gaps = []
    for t in query_t:
        if len(source_t) == 1 or t <= source_t[0]:
            result.append(source_q[0])
            nearest_gaps.append(abs(float(t - source_t[0])))
            continue
        if t >= source_t[-1]:
            result.append(source_q[-1])
            nearest_gaps.append(abs(float(t - source_t[-1])))
            continue
        hi = int(np.searchsorted(source_t, t, side="right"))
        lo = hi - 1
        span = max(float(source_t[hi] - source_t[lo]), 1e-12)
        alpha = float((t - source_t[lo]) / span)
        result.append(slerp_quat_wxyz(source_q[lo], source_q[hi], alpha))
        nearest_gaps.append(min(abs(float(t - source_t[lo])), abs(float(source_t[hi] - t))))
    return np.stack(result, axis=0), np.asarray(nearest_gaps, dtype=float)


def main() -> int:
    args = parse_args()
    d405_path = args.d405_trajectory.resolve()
    session = args.recording_session.resolve()
    iphone_path = args.iphone_trajectory.resolve()
    output_dir = (
        args.output_dir.resolve()
        if args.output_dir
        else d405_path.parent / "iphone_angle_fused"
    )
    if not d405_path.exists():
        raise SystemExit(f"D405 trajectory not found: {d405_path}")
    if not session.exists():
        raise SystemExit(f"Recording session not found: {session}")
    if not iphone_path.exists():
        raise SystemExit(f"iPhone trajectory not found: {iphone_path}")

    d405 = pd.read_csv(d405_path)
    frames = read_camera_frames(session)
    iphone = pd.read_csv(iphone_path)
    if "frame_index" not in d405.columns:
        raise SystemExit("D405 trajectory is missing frame_index.")
    if "capture_time_monotonic_s" not in frames.columns:
        raise SystemExit("Camera frames table is missing capture_time_monotonic_s.")
    if "capture_time" not in iphone.columns:
        raise SystemExit("iPhone trajectory is missing capture_time.")

    frame_time = frames.set_index("frame_index")["capture_time_monotonic_s"]
    d405_frame_indices = d405["frame_index"].astype(int)
    missing_frames = sorted(set(d405_frame_indices).difference(frame_time.index.astype(int)))
    if missing_frames:
        raise SystemExit(f"Camera timing is missing D405 frame indices, first few: {missing_frames[:5]}")
    d405_abs_t = d405_frame_indices.map(frame_time).to_numpy(dtype=float) + args.time_offset_s

    iphone_abs_t = iphone["capture_time"].to_numpy(dtype=float)
    raw_rotations = [rotation_from_row(row) for _, row in iphone.iterrows()]
    initial_rotation_inv = raw_rotations[0].T
    relative_quats = np.stack(
        [rotation_to_quat_wxyz(initial_rotation_inv @ rotation) for rotation in raw_rotations],
        axis=0,
    )
    fused_quats, sync_gaps = interpolate_quaternions(
        iphone_abs_t, relative_quats, d405_abs_t
    )

    pose_cols = [f"pose_{i}" for i in range(16)]
    output = d405.copy()
    for row_index, quat in enumerate(fused_quats):
        rotation = quat_wxyz_to_rotation(*[float(v) for v in quat])
        pose = np.eye(4, dtype=float)
        pose[:3, :3] = rotation
        pose[:3, 3] = output.loc[row_index, ["tx_m", "ty_m", "tz_m"]].to_numpy(dtype=float)
        output.loc[row_index, ["qw", "qx", "qy", "qz"]] = quat
        output.loc[row_index, ["rotvec_x_deg", "rotvec_y_deg", "rotvec_z_deg"]] = rotation_vector_deg(rotation)
        output.loc[row_index, ["roll_x_deg", "pitch_y_deg", "yaw_z_deg"]] = euler_xyz_deg(rotation)
        output.loc[row_index, pose_cols] = pose.reshape(-1)
        output.loc[row_index, "iphone_sync_gap_s"] = float(sync_gaps[row_index])
    output["pose_reference_frame"] = "initial_d405_hand_xyz_with_initial_iphone_orientation"
    output["tracked_body_frame"] = "fused_wrist_d405_xyz_iphone_angles"
    output["position_source"] = "d405_hand_calibrated"
    output["orientation_source"] = "record3d_iphone_relative"

    output_dir.mkdir(parents=True, exist_ok=True)
    output.to_csv(output_dir / "trajectory.csv", index=False)
    poses = output[pose_cols].to_numpy(dtype=float).reshape(len(output), 4, 4)
    np.save(output_dir / "poses.npy", poses)
    summary = {
        "fusion": "D405 hand-calibrated tx/ty/tz + iPhone Record3D relative orientation",
        "d405_trajectory": str(d405_path),
        "recording_session": str(session),
        "iphone_trajectory": str(iphone_path),
        "output_dir": str(output_dir),
        "pose_count": int(len(output)),
        "time_offset_s": float(args.time_offset_s),
        "sync_gap_mean_ms": float(np.mean(sync_gaps) * 1000.0),
        "sync_gap_p95_ms": float(np.percentile(sync_gaps, 95) * 1000.0),
        "sync_gap_max_ms": float(np.max(sync_gaps) * 1000.0),
        "sync_gap_warning_count": int(np.sum(sync_gaps > args.max_sync_gap_s)),
        "max_sync_gap_s": float(args.max_sync_gap_s),
        "xyz_min_m": output[["tx_m", "ty_m", "tz_m"]].min().round(6).to_dict(),
        "xyz_max_m": output[["tx_m", "ty_m", "tz_m"]].max().round(6).to_dict(),
        "final_xyz_m": output[["tx_m", "ty_m", "tz_m"]].iloc[-1].round(6).to_dict(),
        "final_rpy_deg": output[["roll_x_deg", "pitch_y_deg", "yaw_z_deg"]].iloc[-1].round(3).to_dict(),
    }
    (output_dir / "fusion_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"Saved fused D405-XYZ + iPhone-angle trajectory: {output_dir / 'trajectory.csv'}")
    print(json.dumps(summary, indent=2))
    return 0 if summary["sync_gap_warning_count"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
