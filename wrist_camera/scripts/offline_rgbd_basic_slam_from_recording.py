#!/usr/bin/env python3
"""Basic offline RGB-D SLAM baseline for saved wrist-camera recordings.

This is intentionally lightweight: it reuses the project's stable RGB-D feature
tracking code, adds keyframes, writes a sparse point map, and reports possible
loop closures. It is not bundle adjustment or full loop-closing SLAM yet; it is
the first baseline to reveal where D405-only tracking breaks.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT_DIR = Path(__file__).resolve().parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from offline_rgbd_odometry_from_recording import (  # noqa: E402
    DEFAULT_OUTPUT_ROOT,
    VIDEO_KEY,
    DepthReader,
    detect_features,
    estimate_relative_pose_rgbd_ransac,
    flatten_pose,
    invert_rigid_transform,
    make_orb,
    matmul4,
    point_from_depth,
    pose_to_quaternion_wxyz,
    prepare_odometry_inputs,
    read_json,
    read_rgb_frame,
    read_table,
    require_modules,
)


@dataclass
class Keyframe:
    keyframe_id: int
    processed_index: int
    frame_index: int
    timestamp_s: float
    pose: np.ndarray
    keypoints: object
    descriptors: np.ndarray | None
    depth: np.ndarray
    intrinsics: np.ndarray


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True, help="Recording session folder.")
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Output folder. Default: wrist_camera/captures/basic_slam_outputs/<session_name>",
    )
    parser.add_argument("--odom-width", type=int, default=320, help="Tracking width. 0 keeps native.")
    parser.add_argument("--odom-height", type=int, default=240, help="Tracking height. 0 keeps native.")
    parser.add_argument("--process-every", type=int, default=1, help="Process every Nth frame.")
    parser.add_argument("--start-frame", type=int, default=0, help="First recorded frame.")
    parser.add_argument("--max-frames", type=int, default=0, help="0 means all available frames.")
    parser.add_argument("--max-depth-m", type=float, default=1.0, help="Ignore farther depth.")
    parser.add_argument("--features", type=int, default=2500, help="ORB features.")
    parser.add_argument("--min-matches", type=int, default=30, help="Minimum feature matches.")
    parser.add_argument("--min-inliers", type=int, default=12, help="Minimum 3D inliers.")
    parser.add_argument(
        "--keyframe-every",
        type=int,
        default=15,
        help="Create at least one keyframe every N processed frames.",
    )
    parser.add_argument(
        "--keyframe-translation-m",
        type=float,
        default=0.003,
        help="Create a keyframe after this much estimated translation.",
    )
    parser.add_argument(
        "--map-point-step",
        type=int,
        default=12,
        help="Use every Nth keypoint with valid depth for sparse map export.",
    )
    parser.add_argument(
        "--loop-min-separation",
        type=int,
        default=4,
        help="Only compare loop candidates this many keyframes apart.",
    )
    parser.add_argument(
        "--loop-min-inliers",
        type=int,
        default=40,
        help="Minimum 3D inliers to report a loop candidate.",
    )
    parser.add_argument("--status-every", type=int, default=10, help="Print status every N frames.")
    parser.add_argument("--quiet", action="store_true", help="Suppress status prints.")
    return parser.parse_args()


def transform_points(pose: np.ndarray, points_camera: list[np.ndarray]) -> np.ndarray:
    if not points_camera:
        return np.zeros((0, 3), dtype=np.float64)
    camera = np.asarray(points_camera, dtype=np.float64)
    homogeneous = np.ones((camera.shape[0], 4), dtype=np.float64)
    homogeneous[:, :3] = camera
    world = (pose @ homogeneous.T).T
    return world[:, :3]


def extract_sparse_map_points(
    keyframe: Keyframe,
    depth_scale_m: float,
    max_depth_m: float,
    step: int,
) -> np.ndarray:
    points_camera: list[np.ndarray] = []
    if not keyframe.keypoints:
        return np.zeros((0, 3), dtype=np.float64)

    stride = max(1, int(step))
    for kp in keyframe.keypoints[::stride]:
        point = point_from_depth(kp.pt, keyframe.depth, keyframe.intrinsics, depth_scale_m, max_depth_m)
        if point is not None:
            points_camera.append(point)
    return transform_points(keyframe.pose, points_camera)


def save_ply(path: Path, points: np.ndarray) -> None:
    with path.open("w", encoding="utf-8") as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(points)}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        f.write("end_header\n")
        for x, y, z in points:
            f.write(f"{x:.8f} {y:.8f} {z:.8f}\n")


def save_trajectory(path: Path, rows: list[dict], poses: list[np.ndarray]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "processed_index",
                "frame_index",
                "timestamp_s",
                "success",
                "is_keyframe",
                "active_keyframe_id",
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
                    row["success"],
                    row["is_keyframe"],
                    row["active_keyframe_id"],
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


def save_keyframes(path: Path, keyframes: list[Keyframe]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "keyframe_id",
                "processed_index",
                "frame_index",
                "timestamp_s",
                "tx_m",
                "ty_m",
                "tz_m",
                "num_keypoints",
                "num_descriptors",
            ]
        )
        for kf in keyframes:
            writer.writerow(
                [
                    kf.keyframe_id,
                    kf.processed_index,
                    kf.frame_index,
                    kf.timestamp_s,
                    kf.pose[0, 3],
                    kf.pose[1, 3],
                    kf.pose[2, 3],
                    len(kf.keypoints),
                    0 if kf.descriptors is None else len(kf.descriptors),
                ]
            )


def save_loop_candidates(path: Path, loop_rows: list[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "current_keyframe_id",
                "candidate_keyframe_id",
                "matches",
                "points_3d",
                "inliers",
                "relative_tx_m",
                "relative_ty_m",
                "relative_tz_m",
            ],
        )
        writer.writeheader()
        writer.writerows(loop_rows)


def should_create_keyframe(
    processed_index: int,
    pose: np.ndarray,
    last_keyframe: Keyframe,
    keyframe_every: int,
    keyframe_translation_m: float,
) -> bool:
    if processed_index - last_keyframe.processed_index >= keyframe_every:
        return True
    translation = float(np.linalg.norm(pose[:3, 3] - last_keyframe.pose[:3, 3]))
    return translation >= keyframe_translation_m


def find_loop_candidates(
    keyframes: list[Keyframe],
    current: Keyframe,
    depth_scale_m: float,
    max_depth_m: float,
    min_matches: int,
    min_inliers: int,
    min_separation: int,
) -> list[dict]:
    candidates: list[dict] = []
    if current.descriptors is None:
        return candidates
    for candidate in keyframes:
        if current.keyframe_id - candidate.keyframe_id < min_separation:
            continue
        ok, relative, stats = estimate_relative_pose_rgbd_ransac(
            cv2=None,
            previous_keypoints=candidate.keypoints,
            previous_descriptors=candidate.descriptors,
            previous_depth=candidate.depth,
            current_keypoints=current.keypoints,
            current_descriptors=current.descriptors,
            current_depth=current.depth,
            camera_matrix=current.intrinsics,
            depth_scale_m=depth_scale_m,
            max_depth_m=max_depth_m,
            min_matches=min_matches,
            min_inliers=min_inliers,
        )
        if ok and stats.get("inliers", 0) >= min_inliers:
            candidates.append(
                {
                    "current_keyframe_id": current.keyframe_id,
                    "candidate_keyframe_id": candidate.keyframe_id,
                    "matches": int(stats.get("matches", 0)),
                    "points_3d": int(stats.get("points_3d", 0)),
                    "inliers": int(stats.get("inliers", 0)),
                    "relative_tx_m": float(relative[0, 3]),
                    "relative_ty_m": float(relative[1, 3]),
                    "relative_tz_m": float(relative[2, 3]),
                }
            )
    return candidates


def main() -> int:
    args = parse_args()
    cv2, _ = require_modules("opencv_pnp")

    session = args.session
    if not session.exists():
        raise SystemExit(f"Session not found: {session}")
    output_dir = args.output_dir or (DEFAULT_OUTPUT_ROOT.parent / "basic_slam_outputs" / session.name)
    output_dir.mkdir(parents=True, exist_ok=True)

    intrinsics_meta = read_json(session / "sidecars" / "camera" / "intrinsics.json")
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
    orb = make_orb(cv2, args.features)

    frame_limit = min(video_frames, len(camera_table))
    end_frame = frame_limit if args.max_frames <= 0 else min(frame_limit, args.start_frame + args.max_frames)
    frame_indices = list(range(args.start_frame, end_frame, max(1, args.process_every)))
    if not frame_indices:
        raise SystemExit("No frames selected.")

    pose = np.eye(4, dtype=np.float64)
    rows: list[dict] = []
    poses: list[np.ndarray] = []
    keyframes: list[Keyframe] = []
    loop_rows: list[dict] = []
    all_map_points: list[np.ndarray] = []
    failure_count = 0
    success_count = 0

    print(f"Basic RGB-D SLAM baseline from: {session}")
    print(f"Processing {len(frame_indices)} frames")
    print(f"Output: {output_dir}")

    try:
        for processed_index, frame_index in enumerate(frame_indices):
            rgb = read_rgb_frame(cv2, video, frame_index)
            depth = depth_reader.read(frame_index)
            rgb_odom, depth_odom, odom_intrinsics, _width, _height = prepare_odometry_inputs(
                cv2, rgb, depth, camera_matrix, args.odom_width, args.odom_height
            )
            keypoints, descriptors = detect_features(cv2, orb, rgb_odom)

            success = True
            stats = {"matches": 0, "points_3d": 0, "inliers": 0}
            if keyframes:
                active = keyframes[-1]
                success, relative_prev_to_curr, stats = estimate_relative_pose_rgbd_ransac(
                    cv2=cv2,
                    previous_keypoints=active.keypoints,
                    previous_descriptors=active.descriptors,
                    previous_depth=active.depth,
                    current_keypoints=keypoints,
                    current_descriptors=descriptors,
                    current_depth=depth_odom,
                    camera_matrix=odom_intrinsics,
                    depth_scale_m=depth_scale_m,
                    max_depth_m=args.max_depth_m,
                    min_matches=args.min_matches,
                    min_inliers=args.min_inliers,
                )
                if success:
                    pose = matmul4(active.pose, invert_rigid_transform(relative_prev_to_curr))
                    success_count += 1
                else:
                    pose = poses[-1].copy()
                    failure_count += 1

            camera_row = camera_table.iloc[frame_index]
            timestamp = float(camera_row.get("rgb_video_frame_index", frame_index)) / video_fps
            make_keyframe = False
            if not keyframes:
                make_keyframe = True
            elif success and should_create_keyframe(
                processed_index, pose, keyframes[-1], args.keyframe_every, args.keyframe_translation_m
            ):
                make_keyframe = True

            if make_keyframe:
                kf = Keyframe(
                    keyframe_id=len(keyframes),
                    processed_index=processed_index,
                    frame_index=int(frame_index),
                    timestamp_s=timestamp,
                    pose=pose.copy(),
                    keypoints=keypoints,
                    descriptors=descriptors,
                    depth=depth_odom.copy(),
                    intrinsics=odom_intrinsics.copy(),
                )
                new_loops = find_loop_candidates(
                    keyframes,
                    kf,
                    depth_scale_m=depth_scale_m,
                    max_depth_m=args.max_depth_m,
                    min_matches=args.min_matches,
                    min_inliers=args.loop_min_inliers,
                    min_separation=args.loop_min_separation,
                )
                loop_rows.extend(new_loops)
                all_map_points.append(
                    extract_sparse_map_points(kf, depth_scale_m, args.max_depth_m, args.map_point_step)
                )
                keyframes.append(kf)

            rows.append(
                {
                    "processed_index": processed_index,
                    "frame_index": int(frame_index),
                    "timestamp_s": timestamp,
                    "success": bool(success),
                    "is_keyframe": bool(make_keyframe),
                    "active_keyframe_id": keyframes[-1].keyframe_id if keyframes else -1,
                    "matches": int(stats.get("matches", 0)),
                    "points_3d": int(stats.get("points_3d", 0)),
                    "inliers": int(stats.get("inliers", 0)),
                }
            )
            poses.append(pose.copy())

            if not args.quiet and args.status_every > 0 and processed_index % args.status_every == 0:
                xyz = pose[:3, 3]
                print(
                    f"frame={frame_index} processed={processed_index + 1}/{len(frame_indices)} "
                    f"success={success} keyframes={len(keyframes)} loops={len(loop_rows)} "
                    f"xyz_m={xyz[0]:.4f},{xyz[1]:.4f},{xyz[2]:.4f} "
                    f"inliers={stats.get('inliers', 0)}"
                )
    finally:
        video.release()

    save_trajectory(output_dir / "trajectory.csv", rows, poses)
    save_keyframes(output_dir / "keyframes.csv", keyframes)
    save_loop_candidates(output_dir / "loop_candidates.csv", loop_rows)
    np.save(output_dir / "poses.npy", np.stack(poses, axis=0))

    if all_map_points:
        map_points = np.concatenate(all_map_points, axis=0)
    else:
        map_points = np.zeros((0, 3), dtype=np.float64)
    save_ply(output_dir / "sparse_map_points.ply", map_points)

    summary = {
        "session": str(session),
        "output_dir": str(output_dir),
        "processed_frames": len(rows),
        "success_count_excluding_first": success_count,
        "failure_count": failure_count,
        "success_rate_excluding_first": success_count / max(1, success_count + failure_count),
        "keyframes": len(keyframes),
        "loop_candidates": len(loop_rows),
        "sparse_map_points": int(len(map_points)),
        "final_xyz_m": poses[-1][:3, 3].round(6).tolist(),
        "notes": (
            "Basic keyframe RGB-D SLAM baseline: tracking + keyframes + sparse map + loop candidates. "
            "Loop candidates are diagnostics only; no pose-graph optimization is applied yet."
        ),
    }
    (output_dir / "slam_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"Saved basic SLAM outputs to {output_dir}")
    print(json.dumps(summary, indent=2))
    return 0 if failure_count == 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
