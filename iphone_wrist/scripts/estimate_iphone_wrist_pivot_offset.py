#!/usr/bin/env python3
"""Estimate iPhone-camera-to-wrist pivot offset from a pure-rotation recording.

Input should be an iPhone-only recording where the intended wrist point stayed
as stationary as possible while the phone/hand rotated through multiple angles.
The solver finds r in the zeroed iPhone frame such that:

    p_phone(t) + (R_phone(t) - I) @ r ~= constant wrist point

For a perfectly pure wrist rotation, the corrected wrist translation should be
near zero.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--session",
        type=Path,
        required=True,
        help="iphone_wrist recording folder containing raw_record3d_pose.csv.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=Path("iphone_wrist/calibration/iphone_to_hand_axes.json"),
    )
    parser.add_argument("--zero-seconds", type=float, default=1.5)
    parser.add_argument("--zero-search-seconds", type=float, default=6.0)
    parser.add_argument(
        "--write-calibration",
        action="store_true",
        help="Update the calibration JSON with the estimated wrist offset.",
    )
    parser.add_argument(
        "--max-samples",
        type=int,
        default=1200,
        help="Use at most this many evenly-spaced samples for fast least-squares solving. 0 uses all samples.",
    )
    return parser.parse_args()


def read_raw_rows(path: Path) -> list[dict]:
    rows = []
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            rows.append(
                {
                    key: int(value) if key == "processed_index" else float(value)
                    for key, value in row.items()
                }
            )
    if len(rows) < 20:
        raise SystemExit("Need at least 20 samples for pivot estimation.")
    return rows


def quat_wxyz_to_rotation(quat: np.ndarray) -> np.ndarray:
    q = np.array(quat, dtype=float)
    norm = float(np.linalg.norm(q))
    if norm <= 0.0 or not np.isfinite(norm):
        return np.eye(3)
    w, x, y, z = q / norm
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
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quat = np.array(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ],
            dtype=float,
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(max(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[2, 1] - rotation[1, 2]) / scale,
                    0.25 * scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                ],
                dtype=float,
            )
        elif index == 1:
            scale = np.sqrt(max(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[0, 2] - rotation[2, 0]) / scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    0.25 * scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                ],
                dtype=float,
            )
        else:
            scale = np.sqrt(max(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[1, 0] - rotation[0, 1]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    0.25 * scale,
                ],
                dtype=float,
            )
    norm = float(np.linalg.norm(quat))
    if norm <= 0.0 or not np.isfinite(norm):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    quat /= norm
    if quat[0] < 0.0:
        quat *= -1.0
    return quat


def average_quaternion_wxyz(quaternions: np.ndarray) -> np.ndarray:
    reference = quaternions[0].copy()
    aligned = []
    for quat in quaternions:
        q = quat.copy()
        if float(np.dot(reference, q)) < 0.0:
            q *= -1.0
        aligned.append(q)
    mean = np.mean(np.stack(aligned, axis=0), axis=0)
    norm = float(np.linalg.norm(mean))
    if norm <= 0.0 or not np.isfinite(norm):
        return reference
    mean /= norm
    if mean[0] < 0.0:
        mean *= -1.0
    return mean


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    inverse = np.eye(4, dtype=float)
    inverse[:3, :3] = transform[:3, :3].T
    inverse[:3, 3] = -inverse[:3, :3] @ transform[:3, 3]
    return inverse


def load_calibration(path: Path) -> tuple[dict, np.ndarray]:
    config = json.loads(path.read_text(encoding="utf-8"))
    axis = np.asarray(config["hand_axes_in_iphone_zeroed_frame"], dtype=float)
    if axis.shape != (3, 3):
        raise SystemExit("hand_axes_in_iphone_zeroed_frame must be a 3x3 matrix.")
    return config, axis


def reference_pose_from_initial_window(
    raw_rows: list[dict], zero_seconds: float, zero_search_seconds: float
) -> tuple[np.ndarray, int, tuple[float, float], list[float]]:
    times = np.array([float(row["timestamp_s"]) for row in raw_rows], dtype=float)
    xyz = np.array(
        [[row["raw_tx_m"], row["raw_ty_m"], row["raw_tz_m"]] for row in raw_rows],
        dtype=float,
    )
    best_score = None
    best_mask = None
    best_window = (0.0, zero_seconds)
    max_start = min(float(times[-1] - zero_seconds), zero_search_seconds - zero_seconds)
    if max_start >= 0:
        for start in np.arange(0.0, max_start + 1e-9, 0.05):
            stop = start + zero_seconds
            mask = (times >= start) & (times <= stop)
            if int(mask.sum()) < 10:
                continue
            ranges = xyz[mask].max(axis=0) - xyz[mask].min(axis=0)
            score = float(np.linalg.norm(ranges))
            if best_score is None or score < best_score:
                best_score = score
                best_mask = mask
                best_window = (float(start), float(stop))
    if best_mask is None:
        best_mask = times <= zero_seconds
    window = [row for row, keep in zip(raw_rows, best_mask) if keep]
    if len(window) < 3:
        window = raw_rows[: min(len(raw_rows), 10)]
        best_window = (float(window[0]["timestamp_s"]), float(window[-1]["timestamp_s"]))
    translations = np.array(
        [[row["raw_tx_m"], row["raw_ty_m"], row["raw_tz_m"]] for row in window],
        dtype=float,
    )
    quats = np.array(
        [[row["raw_qw"], row["raw_qx"], row["raw_qy"], row["raw_qz"]] for row in window],
        dtype=float,
    )
    reference = np.eye(4, dtype=float)
    reference[:3, :3] = quat_wxyz_to_rotation(average_quaternion_wxyz(quats))
    reference[:3, 3] = translations.mean(axis=0)
    translation_range_mm = ((translations.max(axis=0) - translations.min(axis=0)) * 1000.0).round(3).tolist()
    return reference, len(window), best_window, translation_range_mm


def raw_pose_from_row(row: dict) -> np.ndarray:
    pose = np.eye(4, dtype=float)
    pose[:3, :3] = quat_wxyz_to_rotation(
        np.array([row["raw_qw"], row["raw_qx"], row["raw_qy"], row["raw_qz"]], dtype=float)
    )
    pose[:3, 3] = [row["raw_tx_m"], row["raw_ty_m"], row["raw_tz_m"]]
    return pose


def estimate_offset(raw_rows: list[dict], calibration_path: Path, zero_seconds: float, zero_search_seconds: float) -> dict:
    config, axis = load_calibration(calibration_path)
    reference_pose, reference_count, zero_window, zero_range_mm = reference_pose_from_initial_window(
        raw_rows,
        zero_seconds,
        zero_search_seconds,
    )
    reference_inverse = rigid_inverse(reference_pose)
    a_blocks = []
    b_blocks = []
    raw_relative_poses = []
    for row in raw_rows:
        relative = reference_inverse @ raw_pose_from_row(row)
        raw_relative_poses.append(relative)
        rotation = relative[:3, :3]
        translation = relative[:3, 3]
        # translation + (rotation - I) @ r ~= 0
        a_blocks.append(rotation - np.eye(3, dtype=float))
        b_blocks.append(-translation)
    A = np.concatenate(a_blocks, axis=0)
    b = np.concatenate(b_blocks, axis=0)
    offset, residuals, rank, singular_values = np.linalg.lstsq(A, b, rcond=None)

    uncorrected = np.stack([pose[:3, 3] for pose in raw_relative_poses], axis=0)
    corrected = np.stack(
        [
            (pose[:3, 3] + (pose[:3, :3] - np.eye(3, dtype=float)) @ offset)
            for pose in raw_relative_poses
        ],
        axis=0,
    )
    result = {
        "source_session": str(args.session.resolve()) if "args" in globals() else "",
        "calibration_file": str(calibration_path.resolve()),
        "calibration_name": config.get("calibration_name"),
        "zero_window_start_s": float(zero_window[0]),
        "zero_window_end_s": float(zero_window[1]),
        "zero_sample_count": int(reference_count),
        "zero_translation_range_mm": zero_range_mm,
        "offset_iphone_zeroed_frame_m": offset.round(9).tolist(),
        "offset_iphone_zeroed_frame_mm": (offset * 1000.0).round(3).tolist(),
        "offset_hand_frame_m": (axis @ offset).round(9).tolist(),
        "offset_hand_frame_mm": ((axis @ offset) * 1000.0).round(3).tolist(),
        "rank": int(rank),
        "singular_values": [float(v) for v in singular_values],
        "uncorrected_sway_rms_mm": float(np.sqrt(np.mean(np.sum(uncorrected**2, axis=1))) * 1000.0),
        "corrected_sway_rms_mm": float(np.sqrt(np.mean(np.sum(corrected**2, axis=1))) * 1000.0),
        "uncorrected_sway_max_mm": float(np.linalg.norm(uncorrected, axis=1).max() * 1000.0),
        "corrected_sway_max_mm": float(np.linalg.norm(corrected, axis=1).max() * 1000.0),
        "accepted": bool(rank >= 3 and np.all(np.isfinite(offset))),
    }
    return result


def update_calibration(path: Path, result: dict) -> None:
    config = json.loads(path.read_text(encoding="utf-8"))
    config["wrist_position_in_iphone_zeroed_frame_m"] = result["offset_iphone_zeroed_frame_m"]
    config["wrist_position_in_hand_frame_m"] = result["offset_hand_frame_m"]
    notes = list(config.get("notes", []))
    notes.append(
        "Updated wrist pivot offset from "
        f"{result['source_session']}; corrected sway RMS "
        f"{result['corrected_sway_rms_mm']:.1f} mm."
    )
    config["notes"] = notes
    path.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")


def main() -> int:
    global args
    args = parse_args()
    session = args.session.resolve()
    raw_path = session / "raw_record3d_pose.csv"
    if not raw_path.exists():
        raise SystemExit(f"Raw iPhone pose CSV not found: {raw_path}")
    calibration = args.calibration.resolve()
    raw_rows = read_raw_rows(raw_path)
    if args.max_samples > 0 and len(raw_rows) > args.max_samples:
        indices = np.linspace(0, len(raw_rows) - 1, args.max_samples).round().astype(int)
        raw_rows = [raw_rows[int(index)] for index in indices]
    result = estimate_offset(
        raw_rows,
        calibration,
        args.zero_seconds,
        args.zero_search_seconds,
    )
    output = session / "estimated_wrist_pivot_offset.json"
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if args.write_calibration:
        update_calibration(calibration, result)
        result["calibration_updated"] = str(calibration)
    print(json.dumps(result, indent=2))
    return 0 if result["accepted"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
