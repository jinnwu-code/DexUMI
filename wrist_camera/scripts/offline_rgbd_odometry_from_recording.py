#!/usr/bin/env python3
"""Offline RGB-D odometry from a saved wrist-camera recording session.

This is the offline counterpart to `realsense_rgbd_odometry.py`: instead of
streaming from the RealSense camera, it reads a recorded session folder:

  - RGB MP4: `videos/observation.images.wrist/chunk-000/file-000.mp4`
  - depth sidecars: `sidecars/camera/depth_chunks/depth_chunk_*.npz`
  - intrinsics: `sidecars/camera/intrinsics.json`
  - frame timing: `sidecars/camera/frames.parquet`

It writes a first-pass visual-odometry trajectory. For guided move-and-return
tests, ``--optimize-return-loop`` adds a measured start/end RGB-D constraint
and pose-graph optimization to distribute accumulated drift over the path.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import conda_install_hint

DEFAULT_OUTPUT_ROOT = REPO_ROOT / "wrist_camera" / "captures" / "offline_pose_outputs"
VIDEO_KEY = "observation.images.wrist"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--session",
        type=Path,
        required=True,
        help="Recording session folder under wrist_camera/recordings.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Output folder. Default: wrist_camera/captures/offline_pose_outputs/<session_name>",
    )
    parser.add_argument(
        "--odom-width",
        type=int,
        default=320,
        help="Width used for Open3D odometry after downsampling. Use 0 for native width.",
    )
    parser.add_argument(
        "--odom-height",
        type=int,
        default=240,
        help="Height used for Open3D odometry after downsampling. Use 0 for native height.",
    )
    parser.add_argument(
        "--process-every",
        type=int,
        default=1,
        help="Process every N recorded frames.",
    )
    parser.add_argument(
        "--start-frame",
        type=int,
        default=0,
        help="First recorded frame index to process.",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=0,
        help="Maximum recorded frames to process. 0 means all available frames.",
    )
    parser.add_argument(
        "--max-depth-m",
        type=float,
        default=1.0,
        help="Ignore depth farther than this value. D405 is best at close range.",
    )
    parser.add_argument(
        "--method",
        choices=["hybrid", "color", "depth"],
        default="hybrid",
        help="Open3D odometry term when --backend open3d is used.",
    )
    parser.add_argument(
        "--backend",
        choices=["opencv_pnp", "open3d"],
        default="opencv_pnp",
        help="Pose backend. opencv_pnp uses feature matches plus depth-depth rigid fitting; open3d is dense RGB-D odometry.",
    )
    parser.add_argument(
        "--features",
        type=int,
        default=2000,
        help="ORB features for --backend opencv_pnp.",
    )
    parser.add_argument(
        "--min-matches",
        type=int,
        default=30,
        help="Minimum feature matches required for --backend opencv_pnp.",
    )
    parser.add_argument(
        "--min-inliers",
        type=int,
        default=12,
        help="Minimum PnP inliers required for --backend opencv_pnp.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show RGB preview with odometry status. Press q to stop.",
    )
    parser.add_argument(
        "--save-preview",
        action="store_true",
        help="Write an MP4 preview with pose status overlay.",
    )
    parser.add_argument(
        "--status-every",
        type=int,
        default=10,
        help="Print status every N processed frames. Use 0 to disable.",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress status prints.",
    )
    parser.add_argument(
        "--debug",
        action="store_true",
        help="Print detailed per-frame debug checkpoints.",
    )
    parser.add_argument(
        "--optimize-return-loop",
        action="store_true",
        help=(
            "For a guided move-and-return recording, directly register the first "
            "and final RGB-D frames and optimize the full pose graph. Open3D backend only."
        ),
    )
    parser.add_argument(
        "--return-loop-max-translation-m",
        type=float,
        default=0.10,
        help="Reject a start/end loop registration farther than this distance.",
    )
    parser.add_argument(
        "--return-loop-max-rotation-deg",
        type=float,
        default=20.0,
        help="Reject a start/end loop registration with more rotation than this.",
    )
    parser.add_argument(
        "--return-loop-preference",
        type=float,
        default=2.0,
        help="Open3D pose-graph preference assigned to the accepted return loop.",
    )
    return parser.parse_args()


def require_modules(backend: str):
    try:
        import cv2
    except ImportError as exc:
        raise SystemExit(
            "Missing offline odometry dependencies. "
            f"{conda_install_hint('opencv-contrib-python')}"
        ) from exc
    if backend == "open3d":
        try:
            import open3d as o3d
        except ImportError as exc:
            raise SystemExit(
                "Missing Open3D dependency. "
                f"{conda_install_hint('open3d')}"
            ) from exc
    else:
        o3d = None
    return cv2, o3d


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def read_table(stem: Path) -> pd.DataFrame:
    parquet_path = stem.with_suffix(".parquet")
    csv_path = stem.with_suffix(".csv")
    if parquet_path.exists():
        return pd.read_parquet(parquet_path)
    if csv_path.exists():
        return pd.read_csv(csv_path)
    raise FileNotFoundError(f"Missing table: {parquet_path} or {csv_path}")


def make_o3d_intrinsic(o3d, camera_matrix: np.ndarray, width: int, height: int):
    return o3d.camera.PinholeCameraIntrinsic(
        int(width),
        int(height),
        float(camera_matrix[0, 0]),
        float(camera_matrix[1, 1]),
        float(camera_matrix[0, 2]),
        float(camera_matrix[1, 2]),
    )


def make_jacobian(o3d, method: str):
    if method == "hybrid":
        return o3d.pipelines.odometry.RGBDOdometryJacobianFromHybridTerm()
    if method == "color":
        return o3d.pipelines.odometry.RGBDOdometryJacobianFromColorTerm()
    return o3d.pipelines.odometry.RGBDOdometryJacobianFromDepthTerm()


def make_rgbd_image(o3d, cv2, rgb_bgr, depth_raw, depth_scale_m, max_depth_m):
    rgb_rgb = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2RGB)
    color = o3d.geometry.Image(rgb_rgb)
    depth = o3d.geometry.Image(depth_raw)
    depth_scale_for_open3d = 1.0 / float(depth_scale_m)
    return o3d.geometry.RGBDImage.create_from_color_and_depth(
        color,
        depth,
        depth_scale=depth_scale_for_open3d,
        depth_trunc=max_depth_m,
        convert_rgb_to_intensity=False,
    )


def prepare_odometry_inputs(
    cv2,
    rgb_bgr: np.ndarray,
    depth_raw: np.ndarray,
    camera_matrix: np.ndarray,
    odom_width: int,
    odom_height: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int, int]:
    native_height, native_width = depth_raw.shape[:2]
    target_width = odom_width if odom_width > 0 else native_width
    target_height = odom_height if odom_height > 0 else native_height
    if target_width == native_width and target_height == native_height:
        return rgb_bgr, depth_raw, camera_matrix, native_width, native_height

    rgb_small = cv2.resize(rgb_bgr, (target_width, target_height), interpolation=cv2.INTER_AREA)
    depth_small = cv2.resize(depth_raw, (target_width, target_height), interpolation=cv2.INTER_NEAREST)

    scale_x = target_width / native_width
    scale_y = target_height / native_height
    scaled_intrinsics = camera_matrix.copy()
    scaled_intrinsics[0, 0] *= scale_x
    scaled_intrinsics[1, 1] *= scale_y
    scaled_intrinsics[0, 2] *= scale_x
    scaled_intrinsics[1, 2] *= scale_y
    return rgb_small, depth_small, scaled_intrinsics, target_width, target_height


def flatten_pose(pose: np.ndarray) -> list[float]:
    return [float(value) for value in pose.reshape(-1)]


def invert_rigid_transform(transform: np.ndarray) -> np.ndarray:
    inverse = np.eye(4, dtype=np.float64)
    for row in range(3):
        for col in range(3):
            inverse[row, col] = transform[col, row]
    for row in range(3):
        value = 0.0
        for col in range(3):
            value += inverse[row, col] * transform[col, 3]
        inverse[row, 3] = -value
    return inverse


def matmul4(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    result = np.zeros((4, 4), dtype=np.float64)
    for row in range(4):
        for col in range(4):
            total = 0.0
            for k in range(4):
                total += float(left[row, k]) * float(right[k, col])
            result[row, col] = total
    return result


def rotation_angle_degrees(rotation: np.ndarray) -> float:
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    return float(np.degrees(np.arccos(cosine)))


def trajectory_metrics(poses: list[np.ndarray]) -> dict:
    stacked = np.stack(poses, axis=0)
    xyz = stacked[:, :3, 3]
    start_xyz = xyz[0]
    distances = np.linalg.norm(xyz - start_xyz, axis=1)
    step_lengths = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    start_rotation_inverse = stacked[0, :3, :3].T
    rotation_degrees = np.asarray(
        [
            rotation_angle_degrees(pose[:3, :3] @ start_rotation_inverse)
            for pose in stacked
        ],
        dtype=np.float64,
    )
    return {
        "path_length_m": float(step_lengths.sum()),
        "max_distance_from_start_m": float(distances.max()),
        "max_distance_frame": int(distances.argmax()),
        "final_distance_from_start_m": float(distances[-1]),
        "max_rotation_from_start_deg": float(rotation_degrees.max()),
        "max_rotation_frame": int(rotation_degrees.argmax()),
        "final_rotation_from_start_deg": float(rotation_degrees[-1]),
        "xyz_min_m": xyz.min(axis=0).round(6).tolist(),
        "xyz_max_m": xyz.max(axis=0).round(6).tolist(),
    }


class DepthReader:
    def __init__(self, depth_dir: Path) -> None:
        self.depth_dir = depth_dir
        self.frame_to_chunk: dict[int, tuple[Path, int]] = {}
        self.cached_path: Path | None = None
        self.cached_depth: np.ndarray | None = None
        self._index_chunks()

    def _index_chunks(self) -> None:
        if not self.depth_dir.exists():
            raise FileNotFoundError(f"Missing depth chunk directory: {self.depth_dir}")
        for path in sorted(self.depth_dir.glob("depth_chunk_*.npz")):
            with np.load(path) as z:
                if "frame_index" not in z.files or "depth" not in z.files:
                    continue
                indices = z["frame_index"]
                for local_index, frame_index in enumerate(indices):
                    self.frame_to_chunk[int(frame_index)] = (path, int(local_index))
        if not self.frame_to_chunk:
            raise FileNotFoundError(f"No indexed depth frames found in: {self.depth_dir}")

    def read(self, frame_index: int) -> np.ndarray:
        match = self.frame_to_chunk.get(int(frame_index))
        if match is None:
            raise KeyError(f"No depth frame for recorded frame {frame_index}.")
        path, local_index = match
        if self.cached_path != path:
            with np.load(path) as z:
                self.cached_depth = z["depth"].copy()
            self.cached_path = path
        if self.cached_depth is None:
            raise RuntimeError("Depth cache is unexpectedly empty.")
        return self.cached_depth[local_index]


def read_rgb_frame(cv2, video, frame_index: int) -> np.ndarray:
    video.set(cv2.CAP_PROP_POS_FRAMES, int(frame_index))
    ok, frame = video.read()
    if not ok:
        raise RuntimeError(f"Could not read RGB video frame {frame_index}.")
    return frame


def make_orb(cv2, features: int):
    return cv2.ORB_create(
        nfeatures=max(100, int(features)),
        scaleFactor=1.2,
        nlevels=8,
        edgeThreshold=15,
        patchSize=31,
        fastThreshold=12,
    )


def detect_features(cv2, orb, rgb_bgr: np.ndarray):
    gray = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2GRAY)
    keypoints, descriptors = orb.detectAndCompute(gray, None)
    return keypoints, descriptors


BIT_COUNTS = np.asarray([bin(value).count("1") for value in range(256)], dtype=np.uint8)


def match_orb_descriptors_numpy(
    previous_descriptors: np.ndarray,
    current_descriptors: np.ndarray,
    ratio: float = 0.75,
    max_distance: int = 80,
    batch_size: int = 256,
) -> list[tuple[int, int, int]]:
    if previous_descriptors is None or current_descriptors is None:
        return []
    if len(previous_descriptors) == 0 or len(current_descriptors) < 2:
        return []
    previous = np.asarray(previous_descriptors, dtype=np.uint8)
    current = np.asarray(current_descriptors, dtype=np.uint8)
    matches: list[tuple[int, int, int]] = []
    for start in range(0, len(previous), batch_size):
        batch = previous[start : start + batch_size]
        xor = np.bitwise_xor(batch[:, None, :], current[None, :, :])
        distances = BIT_COUNTS[xor].sum(axis=2)
        best_two = np.argpartition(distances, kth=1, axis=1)[:, :2]
        best_distances = np.take_along_axis(distances, best_two, axis=1)
        order = np.argsort(best_distances, axis=1)
        sorted_indices = np.take_along_axis(best_two, order, axis=1)
        sorted_distances = np.take_along_axis(best_distances, order, axis=1)
        for local_i in range(batch.shape[0]):
            best = int(sorted_distances[local_i, 0])
            second = int(sorted_distances[local_i, 1])
            if best <= max_distance and best < ratio * max(1, second):
                matches.append((start + local_i, int(sorted_indices[local_i, 0]), best))
    return matches


def point_from_depth(
    pixel: tuple[float, float],
    depth: np.ndarray,
    camera_matrix: np.ndarray,
    depth_scale_m: float,
    max_depth_m: float,
) -> np.ndarray | None:
    u = int(round(pixel[0]))
    v = int(round(pixel[1]))
    height, width = depth.shape[:2]
    if u < 0 or u >= width or v < 0 or v >= height:
        return None
    depth_raw = float(depth[v, u])
    if depth_raw <= 0:
        return None
    z = depth_raw * depth_scale_m
    if z <= 0.05 or z > max_depth_m:
        return None
    fx = float(camera_matrix[0, 0])
    fy = float(camera_matrix[1, 1])
    cx = float(camera_matrix[0, 2])
    cy = float(camera_matrix[1, 2])
    x = (pixel[0] - cx) / fx * z
    y = (pixel[1] - cy) / fy * z
    return np.asarray([x, y, z], dtype=np.float64)


def robust_translation_transform(
    src: np.ndarray,
    dst: np.ndarray,
    min_inliers: int,
    threshold_m: float = 0.025,
) -> tuple[bool, np.ndarray, int]:
    """Estimate translation from matched 3D points without native PnP/SVD calls.

    This intentionally keeps rotation fixed to identity. It is a conservative
    first offline tracking signal for validating recordings. Use `--backend
    open3d` later when dense odometry is stable for a scene.
    """
    if src.shape[0] < max(3, min_inliers):
        return False, np.eye(4), 0
    deltas = dst - src
    initial_translation = np.median(deltas, axis=0)
    errors = np.linalg.norm(deltas - initial_translation, axis=1)
    inliers = errors < threshold_m
    inlier_count = int(inliers.sum())
    if inlier_count < min_inliers:
        return False, np.eye(4), inlier_count
    translation = np.median(deltas[inliers], axis=0)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = translation
    return True, transform, inlier_count


def estimate_relative_pose_rgbd_ransac(
    cv2,
    previous_keypoints,
    previous_descriptors,
    previous_depth: np.ndarray,
    current_keypoints,
    current_descriptors,
    current_depth: np.ndarray,
    camera_matrix: np.ndarray,
    depth_scale_m: float,
    max_depth_m: float,
    min_matches: int,
    min_inliers: int,
    debug: bool = False,
) -> tuple[bool, np.ndarray, dict]:
    stats = {
        "matches": 0,
        "points_3d": 0,
        "inliers": 0,
    }
    if previous_descriptors is None or current_descriptors is None:
        return False, np.eye(4), stats
    if len(previous_keypoints) < min_matches or len(current_keypoints) < min_matches:
        return False, np.eye(4), stats

    if debug:
        print("debug estimator match_descriptors", flush=True)
    matches = match_orb_descriptors_numpy(previous_descriptors, current_descriptors)
    if debug:
        print(f"debug estimator matches={len(matches)}", flush=True)
    stats["matches"] = len(matches)
    if len(matches) < min_matches:
        return False, np.eye(4), stats

    previous_points = []
    current_points = []
    if debug:
        print("debug estimator build_3d_points", flush=True)
    for query_index, train_index, _distance in matches:
        prev_pt = previous_keypoints[query_index].pt
        curr_pt = current_keypoints[train_index].pt
        prev_3d = point_from_depth(prev_pt, previous_depth, camera_matrix, depth_scale_m, max_depth_m)
        curr_3d = point_from_depth(curr_pt, current_depth, camera_matrix, depth_scale_m, max_depth_m)
        if prev_3d is None or curr_3d is None:
            continue
        previous_points.append(prev_3d)
        current_points.append(curr_3d)

    stats["points_3d"] = len(previous_points)
    if debug:
        print(f"debug estimator points_3d={len(previous_points)}", flush=True)
    if len(previous_points) < max(6, min_inliers):
        return False, np.eye(4), stats

    prev_array = np.asarray(previous_points, dtype=np.float64)
    curr_array = np.asarray(current_points, dtype=np.float64)
    if debug:
        print("debug estimator robust_translation", flush=True)
    ok, transform_prev_to_curr, inlier_count = robust_translation_transform(
        prev_array,
        curr_array,
        min_inliers=min_inliers,
    )
    if debug:
        print(f"debug estimator translation_ok={ok} inliers={inlier_count}", flush=True)
    stats["inliers"] = inlier_count
    if not ok:
        return False, np.eye(4), stats
    return True, transform_prev_to_curr, stats


def pose_to_quaternion_wxyz(pose: np.ndarray) -> tuple[float, float, float, float]:
    # Quaternion from rotation matrix, returned as w,x,y,z.
    r = pose[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(r)))
        if i == 0:
            s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
            w = (r[2, 1] - r[1, 2]) / s
            x = 0.25 * s
            y = (r[0, 1] + r[1, 0]) / s
            z = (r[0, 2] + r[2, 0]) / s
        elif i == 1:
            s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
            w = (r[0, 2] - r[2, 0]) / s
            x = (r[0, 1] + r[1, 0]) / s
            y = 0.25 * s
            z = (r[1, 2] + r[2, 1]) / s
        else:
            s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
            w = (r[1, 0] - r[0, 1]) / s
            x = (r[0, 2] + r[2, 0]) / s
            y = (r[1, 2] + r[2, 1]) / s
            z = 0.25 * s
    return float(w), float(x), float(y), float(z)


def save_trajectory(output_dir: Path, rows: list[dict], poses: list[np.ndarray]) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "processed_index",
                "frame_index",
                "timestamp_s",
                "color_frame_number",
                "depth_frame_number",
                "success",
                "backend",
                "matches",
                "points_3d",
                "inliers",
                "tx_m",
                "ty_m",
                "tz_m",
                "qw",
                "qx",
                "qy",
                "qz",
                *[f"pose_{i}" for i in range(16)],
            ]
        )
        for row, pose in zip(rows, poses):
            qw, qx, qy, qz = pose_to_quaternion_wxyz(pose)
            writer.writerow(
                [
                    row["processed_index"],
                    row["frame_index"],
                    row["timestamp_s"],
                    row["color_frame_number"],
                    row["depth_frame_number"],
                    row["success"],
                    row.get("backend", ""),
                    row.get("matches", 0),
                    row.get("points_3d", 0),
                    row.get("inliers", 0),
                    pose[0, 3],
                    pose[1, 3],
                    pose[2, 3],
                    qw,
                    qx,
                    qy,
                    qz,
                    *flatten_pose(pose),
                ]
            )
    np.save(output_dir / "poses.npy", np.stack(poses, axis=0))


def write_info(output_dir: Path, args: argparse.Namespace, session_info: dict) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    info = {
        "args": vars(args),
        "source_session_info": session_info,
        "pose_convention": "world_from_camera transform, initialized to identity at the first processed frame.",
        "processing_note": (
            "Frame-to-frame Open3D RGB-D odometry followed by a measured "
            "start/end return-loop pose-graph optimization."
            if args.optimize_return_loop
            else "Frame-to-frame visual odometry without loop correction; expect drift."
        ),
    }
    (output_dir / "offline_odometry_info.json").write_text(
        json.dumps(info, indent=2, default=str), encoding="utf-8"
    )


def optimize_return_loop_pose_graph(
    *,
    cv2,
    o3d,
    session: Path,
    video_path: Path,
    depth_reader: DepthReader,
    frame_indices: list[int],
    camera_matrix: np.ndarray,
    depth_scale_m: float,
    args: argparse.Namespace,
    raw_poses: list[np.ndarray],
    edge_transforms: list[np.ndarray],
    edge_information: list[np.ndarray],
    jacobian,
    odometry_option,
) -> tuple[list[np.ndarray], dict]:
    result = {
        "requested": True,
        "registration_success": False,
        "accepted": False,
        "start_frame": int(frame_indices[0]),
        "end_frame": int(frame_indices[-1]),
    }
    if len(raw_poses) < 2 or len(edge_transforms) != len(raw_poses) - 1:
        result["reason"] = "pose_graph_edge_count_mismatch"
        return raw_poses, result

    video = cv2.VideoCapture(str(video_path))
    if not video.isOpened():
        result["reason"] = "could_not_reopen_rgb_video"
        return raw_poses, result
    try:
        start_rgb = read_rgb_frame(cv2, video, frame_indices[0])
        end_rgb = read_rgb_frame(cv2, video, frame_indices[-1])
    finally:
        video.release()

    start_rgb, start_depth, loop_intrinsics, width, height = prepare_odometry_inputs(
        cv2,
        start_rgb,
        depth_reader.read(frame_indices[0]),
        camera_matrix,
        args.odom_width,
        args.odom_height,
    )
    end_rgb, end_depth, _, _, _ = prepare_odometry_inputs(
        cv2,
        end_rgb,
        depth_reader.read(frame_indices[-1]),
        camera_matrix,
        args.odom_width,
        args.odom_height,
    )
    intrinsic = make_o3d_intrinsic(o3d, loop_intrinsics, width, height)
    start_rgbd = make_rgbd_image(
        o3d, cv2, start_rgb, start_depth, depth_scale_m, args.max_depth_m
    )
    end_rgbd = make_rgbd_image(
        o3d, cv2, end_rgb, end_depth, depth_scale_m, args.max_depth_m
    )
    success, loop_transform, loop_information = (
        o3d.pipelines.odometry.compute_rgbd_odometry(
            start_rgbd,
            end_rgbd,
            intrinsic,
            np.eye(4),
            jacobian,
            odometry_option,
        )
    )
    loop_translation_m = float(np.linalg.norm(loop_transform[:3, 3]))
    loop_rotation_deg = rotation_angle_degrees(loop_transform[:3, :3])
    result.update(
        {
            "registration_success": bool(success),
            "measured_translation_m": loop_translation_m,
            "measured_rotation_deg": loop_rotation_deg,
            "information_trace": float(np.trace(loop_information)),
            "transform_start_to_end": loop_transform.round(9).tolist(),
        }
    )
    if not success:
        result["reason"] = "start_end_rgbd_registration_failed"
        return raw_poses, result
    if loop_translation_m > args.return_loop_max_translation_m:
        result["reason"] = "start_end_translation_exceeds_threshold"
        return raw_poses, result
    if loop_rotation_deg > args.return_loop_max_rotation_deg:
        result["reason"] = "start_end_rotation_exceeds_threshold"
        return raw_poses, result

    pose_graph = o3d.pipelines.registration.PoseGraph()
    for pose in raw_poses:
        pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(pose.copy()))
    for target_index, (transform, information) in enumerate(
        zip(edge_transforms, edge_information), start=1
    ):
        if information.shape != (6, 6) or not np.all(np.isfinite(information)):
            information = np.eye(6, dtype=np.float64) * 1e-3
        pose_graph.edges.append(
            o3d.pipelines.registration.PoseGraphEdge(
                target_index - 1,
                target_index,
                transform,
                information,
                uncertain=False,
            )
        )
    pose_graph.edges.append(
        o3d.pipelines.registration.PoseGraphEdge(
            0,
            len(raw_poses) - 1,
            loop_transform,
            loop_information,
            uncertain=True,
        )
    )
    optimization_option = o3d.pipelines.registration.GlobalOptimizationOption(
        max_correspondence_distance=0.03,
        edge_prune_threshold=0.25,
        preference_loop_closure=args.return_loop_preference,
        reference_node=0,
    )
    o3d.pipelines.registration.global_optimization(
        pose_graph,
        o3d.pipelines.registration.GlobalOptimizationLevenbergMarquardt(),
        o3d.pipelines.registration.GlobalOptimizationConvergenceCriteria(),
        optimization_option,
    )
    optimized_poses = [node.pose.copy() for node in pose_graph.nodes]
    result["accepted"] = True
    result["reason"] = "accepted_and_optimized"
    return optimized_poses, result


def main() -> int:
    args = parse_args()
    if args.process_every < 1:
        raise SystemExit("--process-every must be >= 1")
    if args.start_frame < 0:
        raise SystemExit("--start-frame must be >= 0")
    if args.optimize_return_loop and args.backend != "open3d":
        raise SystemExit("--optimize-return-loop requires --backend open3d")
    if args.return_loop_max_translation_m <= 0:
        raise SystemExit("--return-loop-max-translation-m must be > 0")
    if args.return_loop_max_rotation_deg <= 0:
        raise SystemExit("--return-loop-max-rotation-deg must be > 0")

    cv2, o3d = require_modules(args.backend)
    session = args.session
    if not session.exists():
        raise SystemExit(f"Session not found: {session}")
    output_dir = args.output_dir or (DEFAULT_OUTPUT_ROOT / session.name)

    intrinsics_meta = read_json(session / "sidecars" / "camera" / "intrinsics.json")
    session_info = read_json(session / "meta" / "info.json")
    camera_table = read_table(session / "sidecars" / "camera" / "frames")
    camera_matrix = np.asarray(intrinsics_meta["color_intrinsics_matrix"], dtype=np.float64)
    depth_scale_m = float(intrinsics_meta["depth_scale_m_per_unit"])

    video_path = session / "videos" / VIDEO_KEY / "chunk-000" / "file-000.mp4"
    video = cv2.VideoCapture(str(video_path))
    if not video.isOpened():
        raise SystemExit(f"Could not open RGB video: {video_path}")
    video_frames = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    video_fps = float(video.get(cv2.CAP_PROP_FPS)) or float(intrinsics_meta.get("fps", 30))

    depth_reader = DepthReader(session / "sidecars" / "camera" / "depth_chunks")

    frame_limit = min(video_frames, len(camera_table))
    end_frame = frame_limit
    if args.max_frames > 0:
        end_frame = min(end_frame, args.start_frame + args.max_frames)
    frame_indices = list(range(args.start_frame, end_frame, args.process_every))
    if not frame_indices:
        raise SystemExit("No frames selected for odometry.")

    output_dir.mkdir(parents=True, exist_ok=True)
    write_info(output_dir, args, session_info)

    preview_writer = None
    if args.save_preview:
        preview_path = output_dir / "odometry_preview.mp4"
        preview_writer = cv2.VideoWriter(
            str(preview_path),
            cv2.VideoWriter_fourcc(*"mp4v"),
            video_fps / float(args.process_every),
            (int(video.get(cv2.CAP_PROP_FRAME_WIDTH)), int(video.get(cv2.CAP_PROP_FRAME_HEIGHT))),
        )
        if not preview_writer.isOpened():
            raise SystemExit(f"Could not open preview writer: {preview_path}")

    if args.backend == "open3d":
        jacobian = make_jacobian(o3d, args.method)
        option = o3d.pipelines.odometry.OdometryOption()
        option.depth_diff_max = 0.03
        option.depth_min = 0.05
        option.depth_max = args.max_depth_m
    else:
        jacobian = None
        option = None
    orb = make_orb(cv2, args.features)

    pose_world_from_camera = np.eye(4, dtype=np.float64)
    previous_rgbd = None
    previous_keypoints = None
    previous_descriptors = None
    previous_depth_for_odom = None
    intrinsic = None
    rows: list[dict] = []
    poses: list[np.ndarray] = []
    odometry_edge_transforms: list[np.ndarray] = []
    odometry_edge_information: list[np.ndarray] = []
    success_count = 0
    failure_count = 0

    print(f"Offline RGB-D odometry from: {session}")
    print(f"Processing {len(frame_indices)} frames from recorded frames {args.start_frame}..{end_frame - 1}")
    print(f"Output: {output_dir}")

    try:
        for processed_index, frame_index in enumerate(frame_indices):
            if args.debug:
                print(f"debug frame={frame_index} read_rgb", flush=True)
            rgb = read_rgb_frame(cv2, video, frame_index)
            if args.debug:
                print(f"debug frame={frame_index} read_depth", flush=True)
            depth = depth_reader.read(frame_index)
            if args.debug:
                print(f"debug frame={frame_index} prepare_inputs", flush=True)
            rgb_for_odom, depth_for_odom, odom_intrinsics, width, height = prepare_odometry_inputs(
                cv2,
                rgb,
                depth,
                camera_matrix,
                args.odom_width,
                args.odom_height,
            )
            if args.backend == "open3d" and intrinsic is None:
                intrinsic = make_o3d_intrinsic(o3d, odom_intrinsics, width, height)

            success = True
            backend_stats = {}
            if args.backend == "open3d":
                if args.debug:
                    print(f"debug frame={frame_index} make_open3d_rgbd", flush=True)
                current_rgbd = make_rgbd_image(
                    o3d,
                    cv2,
                    rgb_for_odom,
                    depth_for_odom,
                    depth_scale_m,
                    args.max_depth_m,
                )
                if previous_rgbd is not None:
                    success, relative_prev_to_curr, information = o3d.pipelines.odometry.compute_rgbd_odometry(
                        previous_rgbd,
                        current_rgbd,
                        intrinsic,
                        np.eye(4),
                        jacobian,
                        option,
                    )
                    if success:
                        pose_world_from_camera = matmul4(
                            pose_world_from_camera,
                            invert_rigid_transform(relative_prev_to_curr),
                        )
                        success_count += 1
                    else:
                        relative_prev_to_curr = np.eye(4, dtype=np.float64)
                        information = np.eye(6, dtype=np.float64) * 1e-3
                        failure_count += 1
                        if not args.quiet:
                            print(f"frame={frame_index} odometry_failed_using_previous_pose")
                    odometry_edge_transforms.append(relative_prev_to_curr.copy())
                    odometry_edge_information.append(information.copy())
                previous_rgbd = current_rgbd
            else:
                if args.debug:
                    print(f"debug frame={frame_index} detect_features", flush=True)
                current_keypoints, current_descriptors = detect_features(cv2, orb, rgb_for_odom)
                if previous_keypoints is not None and previous_depth_for_odom is not None:
                    if args.debug:
                        print(f"debug frame={frame_index} estimate_relative_pose", flush=True)
                    success, relative_prev_to_curr, backend_stats = estimate_relative_pose_rgbd_ransac(
                        cv2=cv2,
                        previous_keypoints=previous_keypoints,
                        previous_descriptors=previous_descriptors,
                        previous_depth=previous_depth_for_odom,
                        current_keypoints=current_keypoints,
                        current_descriptors=current_descriptors,
                        current_depth=depth_for_odom,
                        camera_matrix=odom_intrinsics,
                        depth_scale_m=depth_scale_m,
                        max_depth_m=args.max_depth_m,
                        min_matches=args.min_matches,
                        min_inliers=args.min_inliers,
                        debug=args.debug,
                    )
                    if success:
                        pose_world_from_camera = matmul4(
                            pose_world_from_camera,
                            invert_rigid_transform(relative_prev_to_curr),
                        )
                        success_count += 1
                    else:
                        failure_count += 1
                        if not args.quiet:
                            print(
                                f"frame={frame_index} pnp_failed_using_previous_pose "
                                f"matches={backend_stats.get('matches', 0)} "
                                f"points3d={backend_stats.get('points_3d', 0)} "
                                f"inliers={backend_stats.get('inliers', 0)}"
                            )
                previous_keypoints = current_keypoints
                previous_descriptors = current_descriptors
                previous_depth_for_odom = depth_for_odom

            if args.debug:
                print(f"debug frame={frame_index} append_rows", flush=True)
            camera_row = camera_table.iloc[frame_index]
            timestamp = float(camera_row.get("rgb_video_frame_index", frame_index)) / video_fps
            rows.append(
                {
                    "processed_index": processed_index,
                    "frame_index": int(frame_index),
                    "timestamp_s": timestamp,
                    "color_frame_number": int(camera_row.get("color_frame_number", -1)),
                    "depth_frame_number": int(camera_row.get("depth_frame_number", -1)),
                    "success": bool(success),
                    "backend": args.backend,
                    "matches": int(backend_stats.get("matches", 0)),
                    "points_3d": int(backend_stats.get("points_3d", 0)),
                    "inliers": int(backend_stats.get("inliers", 0)),
                }
            )
            poses.append(pose_world_from_camera.copy())

            xyz = pose_world_from_camera[:3, 3]
            if not args.quiet and args.status_every > 0 and processed_index % args.status_every == 0:
                print(
                    f"frame={frame_index} processed={processed_index + 1}/{len(frame_indices)} "
                    f"success={success} pose_xyz_m={xyz[0]:.4f},{xyz[1]:.4f},{xyz[2]:.4f}"
                    + (
                        f" matches={backend_stats.get('matches', 0)}"
                        f" inliers={backend_stats.get('inliers', 0)}"
                        if args.backend == "opencv_pnp"
                        else ""
                    )
                )

            if args.preview or preview_writer is not None:
                preview = rgb.copy()
                label = "OK" if success else "ODOM FAIL"
                color = (0, 255, 0) if success else (0, 0, 255)
                cv2.putText(
                    preview,
                    f"{label} xyz=({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    color,
                    2,
                )
                if preview_writer is not None:
                    preview_writer.write(preview)
                if args.preview:
                    cv2.imshow("Offline RGB-D Odometry", preview)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
    finally:
        video.release()
        if preview_writer is not None:
            preview_writer.release()
        cv2.destroyAllWindows()

    if not poses:
        raise SystemExit("No poses were produced.")

    raw_poses = [pose.copy() for pose in poses]
    raw_metrics = trajectory_metrics(raw_poses)
    return_loop = {"requested": False, "accepted": False, "reason": "not_requested"}
    if args.optimize_return_loop:
        save_trajectory(output_dir / "raw_frame_to_frame", rows, raw_poses)
        poses, return_loop = optimize_return_loop_pose_graph(
            cv2=cv2,
            o3d=o3d,
            session=session,
            video_path=video_path,
            depth_reader=depth_reader,
            frame_indices=[int(row["frame_index"]) for row in rows],
            camera_matrix=camera_matrix,
            depth_scale_m=depth_scale_m,
            args=args,
            raw_poses=raw_poses,
            edge_transforms=odometry_edge_transforms,
            edge_information=odometry_edge_information,
            jacobian=jacobian,
            odometry_option=option,
        )

    save_trajectory(output_dir, rows, poses)
    optimized_metrics = trajectory_metrics(poses)
    summary = {
        "session": str(session),
        "output_dir": str(output_dir),
        "processed_frames": len(rows),
        "success_count_excluding_first": success_count,
        "failure_count": failure_count,
        "success_rate_excluding_first": success_count / max(1, success_count + failure_count),
        "final_xyz_m": poses[-1][:3, 3].round(6).tolist(),
        "raw_frame_to_frame_metrics": raw_metrics,
        "output_trajectory_metrics": optimized_metrics,
        "return_loop": return_loop,
        "method": args.method,
        "backend": args.backend,
        "process_every": args.process_every,
        "odom_size": [args.odom_width, args.odom_height],
        "max_depth_m": args.max_depth_m,
    }
    write_info(output_dir, args, session_info)
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"Saved trajectory to {output_dir / 'trajectory.csv'}")
    print(
        "Odometry success rate excluding first frame: "
        f"{summary['success_rate_excluding_first']:.3f} "
        f"({success_count}/{success_count + failure_count})"
    )
    print(f"Final xyz_m: {summary['final_xyz_m']}")
    print(
        "Return-to-start closure: "
        f"{optimized_metrics['final_distance_from_start_m'] * 1000.0:.1f} mm, "
        f"{optimized_metrics['final_rotation_from_start_deg']:.2f} deg"
    )
    if args.optimize_return_loop:
        print(
            "Return-loop optimization: "
            f"accepted={return_loop.get('accepted', False)} "
            f"measured_translation_mm={return_loop.get('measured_translation_m', 0.0) * 1000.0:.1f} "
            f"measured_rotation_deg={return_loop.get('measured_rotation_deg', 0.0):.2f} "
            f"reason={return_loop.get('reason', '')}"
        )
    loop_failed = args.optimize_return_loop and not return_loop.get("accepted", False)
    return 0 if failure_count == 0 and not loop_failed else 2


if __name__ == "__main__":
    raise SystemExit(main())
