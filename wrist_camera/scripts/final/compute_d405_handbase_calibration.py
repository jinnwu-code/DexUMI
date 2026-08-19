#!/usr/bin/env python3
"""Compute camera-to-right-wrist alignment from relative-pose calibration episodes."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from d405_handbase_calibration_dataset import iter_episodes


REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_OUTPUT = REPO_ROOT / "wrist_camera" / "calibration" / "d405_right_handbase_from_raw_odometry.json"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True, help="Calibration dataset session directory.")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT, help="Calibration JSON output path.")
    parser.add_argument("--sensor-name", default="d405_raw_odometry")
    parser.add_argument("--min-motion-m", type=float, default=0.003, help="Minimum hand motion from episode start.")
    parser.add_argument("--min-motion-deg", type=float, default=1.0, help="Minimum hand rotation from episode start.")
    parser.add_argument("--translation-weight", type=float, default=1.0)
    parser.add_argument("--rotation-weight", type=float, default=0.10)
    parser.add_argument("--max-nfev", type=int, default=400)
    return parser.parse_args()


def require_scipy():
    try:
        from scipy.optimize import least_squares
        from scipy.spatial.transform import Rotation
    except ImportError as exc:
        raise SystemExit(
            "Missing dependency: scipy. Install scipy in the DexUMI environment before running calibration."
        ) from exc
    return least_squares, Rotation


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def transform_from_vec(vec: np.ndarray, Rotation) -> np.ndarray:
    vec = np.asarray(vec, dtype=np.float64).reshape(6)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = vec[:3]
    transform[:3, :3] = Rotation.from_rotvec(vec[3:]).as_matrix()
    return transform


def vec_from_transform(transform: np.ndarray, Rotation) -> np.ndarray:
    return np.concatenate(
        [
            np.asarray(transform[:3, 3], dtype=np.float64),
            Rotation.from_matrix(transform[:3, :3]).as_rotvec(),
        ]
    )


def rotation_angle_deg(transform: np.ndarray, Rotation) -> float:
    return float(np.rad2deg(np.linalg.norm(Rotation.from_matrix(transform[:3, :3]).as_rotvec())))


def collect_pose_pairs(args: argparse.Namespace, Rotation) -> tuple[list[np.ndarray], list[np.ndarray], dict]:
    raw_poses: list[np.ndarray] = []
    hand_poses: list[np.ndarray] = []
    episode_stats = []
    for episode in iter_episodes(args.dataset):
        raw = np.asarray(episode.raw_camera_poses, dtype=np.float64).reshape(-1, 4, 4)
        hand = np.asarray(episode.hand_base_relative_poses, dtype=np.float64).reshape(-1, 4, 4)
        if raw.shape[0] != hand.shape[0]:
            raise ValueError(f"Pose count mismatch in {episode.episode_dir}")

        used = 0
        for raw_pose, hand_pose in zip(raw, hand, strict=True):
            hand_motion_m = float(np.linalg.norm(hand_pose[:3, 3]))
            hand_motion_deg = rotation_angle_deg(hand_pose, Rotation)
            if hand_motion_m < args.min_motion_m and hand_motion_deg < args.min_motion_deg:
                continue
            if not np.all(np.isfinite(raw_pose)) or not np.all(np.isfinite(hand_pose)):
                continue
            raw_poses.append(raw_pose)
            hand_poses.append(hand_pose)
            used += 1
        episode_stats.append(
            {
                "episode": str(episode.episode_dir),
                "samples_total": int(raw.shape[0]),
                "samples_used": int(used),
            }
        )

    stats = {
        "episode_count": len(episode_stats),
        "episodes": episode_stats,
        "sample_count": len(raw_poses),
    }
    if len(raw_poses) < 12:
        raise SystemExit(
            f"Not enough usable calibration samples: {len(raw_poses)}. "
            "Record several translations and rotations before computing calibration."
        )
    return raw_poses, hand_poses, stats


def residuals_for_x(
    vec: np.ndarray,
    raw_poses: list[np.ndarray],
    hand_poses: list[np.ndarray],
    Rotation,
    translation_weight: float,
    rotation_weight: float,
) -> np.ndarray:
    camera_from_hand = transform_from_vec(vec, Rotation)
    hand_from_camera = rigid_inverse(camera_from_hand)
    residuals: list[float] = []
    for raw_pose, hand_pose in zip(raw_poses, hand_poses, strict=True):
        predicted_hand = hand_from_camera @ raw_pose @ camera_from_hand
        error = rigid_inverse(hand_pose) @ predicted_hand
        residuals.extend((error[:3, 3] * float(translation_weight)).tolist())
        rotvec = Rotation.from_matrix(error[:3, :3]).as_rotvec()
        residuals.extend((rotvec * float(rotation_weight)).tolist())
    return np.asarray(residuals, dtype=np.float64)


def compute_metrics(raw_poses: list[np.ndarray], hand_poses: list[np.ndarray], camera_from_hand: np.ndarray, Rotation) -> dict:
    hand_from_camera = rigid_inverse(camera_from_hand)
    trans_errors = []
    rot_errors = []
    for raw_pose, hand_pose in zip(raw_poses, hand_poses, strict=True):
        predicted = hand_from_camera @ raw_pose @ camera_from_hand
        error = rigid_inverse(hand_pose) @ predicted
        trans_errors.append(float(np.linalg.norm(error[:3, 3])))
        rot_errors.append(rotation_angle_deg(error, Rotation))
    trans = np.asarray(trans_errors, dtype=np.float64)
    rot = np.asarray(rot_errors, dtype=np.float64)
    return {
        "translation_rmse_m": float(np.sqrt(np.mean(trans**2))),
        "translation_mean_m": float(np.mean(trans)),
        "translation_p95_m": float(np.percentile(trans, 95)),
        "rotation_rmse_deg": float(np.sqrt(np.mean(rot**2))),
        "rotation_mean_deg": float(np.mean(rot)),
        "rotation_p95_deg": float(np.percentile(rot, 95)),
    }


def main() -> int:
    args = parse_args()
    least_squares, Rotation = require_scipy()
    dataset_dir = args.dataset.expanduser().resolve()
    output_path = args.output.expanduser().resolve()
    raw_poses, hand_poses, sample_stats = collect_pose_pairs(args, Rotation)

    initial = np.zeros(6, dtype=np.float64)
    result = least_squares(
        residuals_for_x,
        initial,
        args=(raw_poses, hand_poses, Rotation, args.translation_weight, args.rotation_weight),
        loss="soft_l1",
        max_nfev=max(1, int(args.max_nfev)),
    )
    camera_from_hand = transform_from_vec(result.x, Rotation)
    metrics = compute_metrics(raw_poses, hand_poses, camera_from_hand, Rotation)

    payload = {
        "calibration_name": f"{args.sensor_name} to OpenArm right hand base",
        "version": 1,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "source_dataset": str(dataset_dir),
        "transform_direction": "camera_from_hand",
        "camera_from_hand_matrix": camera_from_hand.round(10).tolist(),
        "hand_from_camera_matrix": rigid_inverse(camera_from_hand).round(10).tolist(),
        "pose_conventions": {
            "raw_camera_pose": f"C0_T_Ct, relative {args.sensor_name} camera motion",
            "hand_base_relative_pose": "H0_T_Ht = inv(W_T_H0) @ W_T_Ht",
            "application_formula": "H0_T_Ht_est = inv(camera_from_hand) @ C0_T_Ct @ camera_from_hand",
        },
        "optimization": {
            "success": bool(result.success),
            "message": str(result.message),
            "nfev": int(result.nfev),
            "cost": float(result.cost),
            "translation_weight": float(args.translation_weight),
            "rotation_weight": float(args.rotation_weight),
        },
        "sample_stats": sample_stats,
        "fit_metrics": metrics,
    }

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(output_path), **metrics}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
