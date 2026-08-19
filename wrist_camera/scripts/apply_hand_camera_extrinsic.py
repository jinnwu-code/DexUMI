#!/usr/bin/env python3
"""Convert a world-from-camera trajectory into an initial-hand-frame trajectory."""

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
        type=Path,
        required=True,
        help="Camera-pose output folder containing trajectory.csv.",
    )
    parser.add_argument(
        "--config",
        type=Path,
        required=True,
        help="Camera-to-hand extrinsic calibration JSON.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Output folder. Default: <input>/hand_calibrated.",
    )
    return parser.parse_args()


def rotation_x(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_y(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotation_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def load_extrinsic(config_path: Path) -> tuple[dict, np.ndarray]:
    config = json.loads(config_path.read_text(encoding="utf-8"))
    rotation = config.get("rotation", {})
    if rotation.get("method") != "tait_bryan_xyz":
        raise SystemExit("Calibration rotation.method must be 'tait_bryan_xyz'.")
    expected_composition = "Rz(yaw) @ Ry(pitch) @ Rx(roll)"
    if rotation.get("matrix_composition") != expected_composition:
        raise SystemExit(f"Calibration matrix_composition must be '{expected_composition}'.")

    roll, pitch, yaw = np.deg2rad(
        [
            float(rotation["roll_x_deg"]),
            float(rotation["pitch_y_deg"]),
            float(rotation["yaw_z_deg"]),
        ]
    )
    reported_transform = np.eye(4)
    reported_transform[:3, :3] = (
        rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)
    )
    translation = np.asarray(config.get("translation_m", [0.0, 0.0, 0.0]), dtype=float)
    if translation.shape != (3,):
        raise SystemExit("Calibration translation_m must contain exactly three values.")
    reported_transform[:3, 3] = translation

    direction = config.get("transform_direction")
    if direction == "camera_from_hand":
        camera_from_measured_hand = reported_transform
    elif direction == "hand_from_camera":
        camera_from_measured_hand = rigid_inverse(reported_transform)
    else:
        raise SystemExit(
            "Calibration transform_direction must be 'camera_from_hand' or 'hand_from_camera'."
        )

    measured_hand_from_output_hand = np.asarray(
        config.get("output_hand_axes_in_measured_hand_frame", np.eye(3)),
        dtype=float,
    )
    if measured_hand_from_output_hand.shape != (3, 3):
        raise SystemExit(
            "Calibration output_hand_axes_in_measured_hand_frame must be a 3x3 matrix."
        )
    if not np.allclose(
        measured_hand_from_output_hand.T @ measured_hand_from_output_hand,
        np.eye(3),
        atol=1e-8,
    ):
        raise SystemExit("Calibration hand-axis remap must be orthonormal.")
    determinant = float(np.linalg.det(measured_hand_from_output_hand))
    if not np.isclose(determinant, 1.0, atol=1e-8):
        raise SystemExit(
            "Calibration hand-axis remap must be right-handed with determinant +1."
        )
    axis_transform = np.eye(4)
    axis_transform[:3, :3] = measured_hand_from_output_hand
    camera_from_hand = camera_from_measured_hand @ axis_transform
    return config, camera_from_hand


def quaternion_wxyz(rotation: np.ndarray) -> tuple[float, float, float, float]:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        values = (
            0.25 * scale,
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            values = (
                (rotation[2, 1] - rotation[1, 2]) / scale,
                0.25 * scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
            )
        elif index == 1:
            scale = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            values = (
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
            )
        else:
            scale = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            values = (
                (rotation[1, 0] - rotation[0, 1]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                0.25 * scale,
            )
    return tuple(float(value) for value in values)


def rotation_vector_deg(rotation: np.ndarray) -> tuple[float, float, float]:
    cos_angle = (float(np.trace(rotation)) - 1.0) * 0.5
    angle = float(np.arccos(np.clip(cos_angle, -1.0, 1.0)))
    if angle < 1e-12:
        return 0.0, 0.0, 0.0
    axis = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ],
        dtype=float,
    )
    axis /= 2.0 * np.sin(angle)
    rotvec = axis * np.rad2deg(angle)
    return tuple(float(value) for value in rotvec)


def euler_xyz_deg(rotation: np.ndarray) -> tuple[float, float, float]:
    """Return roll, pitch, yaw for R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    sy = -float(rotation[2, 0])
    sy = float(np.clip(sy, -1.0, 1.0))
    pitch = np.arcsin(sy)
    cy = np.cos(pitch)
    if abs(cy) > 1e-9:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = 0.0
        yaw = np.arctan2(-rotation[0, 1], rotation[1, 1])
    return tuple(float(np.rad2deg(value)) for value in (roll, pitch, yaw))


def read_camera_poses(trajectory_path: Path) -> tuple[pd.DataFrame, list[np.ndarray]]:
    dataframe = pd.read_csv(trajectory_path)
    pose_columns = [f"pose_{index}" for index in range(16)]
    missing = [column for column in pose_columns if column not in dataframe.columns]
    if missing:
        raise SystemExit(f"Trajectory is missing pose matrix columns: {missing}")
    poses = [
        row[pose_columns].to_numpy(dtype=float).reshape(4, 4)
        for _, row in dataframe.iterrows()
    ]
    if not poses:
        raise SystemExit("Trajectory contains no poses.")
    return dataframe, poses


def write_hand_trajectory(
    dataframe: pd.DataFrame,
    poses: list[np.ndarray],
    output_dir: Path,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    pose_columns = [f"pose_{index}" for index in range(16)]
    for row_index, pose in enumerate(poses):
        dataframe.loc[row_index, ["tx_m", "ty_m", "tz_m"]] = pose[:3, 3]
        dataframe.loc[row_index, ["qw", "qx", "qy", "qz"]] = quaternion_wxyz(
            pose[:3, :3]
        )
        dataframe.loc[row_index, ["rotvec_x_deg", "rotvec_y_deg", "rotvec_z_deg"]] = (
            rotation_vector_deg(pose[:3, :3])
        )
        dataframe.loc[
            row_index,
            ["roll_x_deg", "pitch_y_deg", "yaw_z_deg"],
        ] = euler_xyz_deg(pose[:3, :3])
        dataframe.loc[row_index, pose_columns] = pose.reshape(-1)
    dataframe["pose_reference_frame"] = "initial_hand"
    dataframe["tracked_body_frame"] = "hand"
    dataframe.to_csv(output_dir / "trajectory.csv", index=False)
    np.save(output_dir / "poses.npy", np.stack(poses, axis=0))


def main() -> int:
    args = parse_args()
    input_dir = args.input.resolve()
    config_path = args.config.resolve()
    output_dir = (
        args.output_dir.resolve()
        if args.output_dir
        else input_dir / "hand_calibrated"
    )
    trajectory_path = input_dir / "trajectory.csv"
    if not trajectory_path.exists():
        raise SystemExit(f"Camera trajectory not found: {trajectory_path}")
    if not config_path.exists():
        raise SystemExit(f"Extrinsic calibration not found: {config_path}")

    config, camera_from_hand = load_extrinsic(config_path)
    dataframe, world_from_camera = read_camera_poses(trajectory_path)
    world_from_hand = [pose @ camera_from_hand for pose in world_from_camera]
    if bool(config.get("rebase_to_initial_hand_frame", True)):
        initial_hand_from_world = rigid_inverse(world_from_hand[0])
        output_poses = [initial_hand_from_world @ pose for pose in world_from_hand]
        pose_convention = "initial_hand_from_current_hand"
    else:
        output_poses = world_from_hand
        pose_convention = "world_from_hand"

    write_hand_trajectory(dataframe, output_poses, output_dir)
    xyz = np.stack([pose[:3, 3] for pose in output_poses], axis=0)
    result = {
        "source_trajectory": str(trajectory_path),
        "calibration_file": str(config_path),
        "calibration_name": config.get("calibration_name", ""),
        "provisional": bool(config.get("provisional", False)),
        "pose_convention": pose_convention,
        "camera_from_hand_matrix": camera_from_hand.round(10).tolist(),
        "coordinate_remap": config.get("coordinate_remap", {}),
        "frame_count": len(output_poses),
        "final_xyz_m": xyz[-1].round(6).tolist(),
        "xyz_min_m": xyz.min(axis=0).round(6).tolist(),
        "xyz_max_m": xyz.max(axis=0).round(6).tolist(),
    }
    (output_dir / "hand_extrinsic_applied.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Applied camera-to-hand calibration: {config_path}")
    print(f"Pose convention: {pose_convention}")
    print(f"Saved calibrated hand trajectory: {output_dir / 'trajectory.csv'}")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
