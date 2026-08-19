#!/usr/bin/env python3
"""Calibrate an arbitrary ArUco cube and track a D405 relative to it.

Calibration learns the rigid transform between the markers from simultaneous
observations, so the script does not assume a particular cube net or face
orientation. During tracking the cube must remain fixed in the workspace.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from collections import defaultdict, deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from realsense_d405_camera import RealSenseD405Camera, list_devices, require_modules


DEFAULT_CALIBRATION = Path("wrist_camera/calibration/aruco_cube.json")
DEFAULT_OUTPUT_DIR = Path("wrist_camera/captures/aruco_cube_tracking")


@dataclass
class MarkerObservation:
    marker_id: int
    corners: np.ndarray
    camera_from_marker: np.ndarray


def parse_marker_ids(value: str) -> list[int]:
    try:
        result = [int(part.strip()) for part in value.split(",") if part.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("Marker IDs must be comma-separated integers.") from exc
    if not result or len(result) != len(set(result)):
        raise argparse.ArgumentTypeError("Provide one or more unique marker IDs.")
    return result


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Learn ArUco cube geometry or track D405 6-DoF pose from a fixed cube."
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--calibrate-cube",
        action="store_true",
        help="Learn the rigid transforms among markers on an assembled cube.",
    )
    mode.add_argument(
        "--track",
        action="store_true",
        help="Track camera pose relative to a fixed, previously calibrated cube.",
    )
    mode.add_argument(
        "--scan-tags",
        action="store_true",
        help="Identify an unknown cube's OpenCV ArUco/AprilTag dictionary and IDs.",
    )
    parser.add_argument("--list", action="store_true", help="List RealSense devices and exit.")
    parser.add_argument("--device", help="RealSense serial number. Defaults to the first camera.")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument(
        "--dictionary",
        default="DICT_4X4_50",
        help="OpenCV ArUco dictionary used on the cube.",
    )
    parser.add_argument(
        "--marker-length-m",
        type=float,
        default=0.030,
        help="Measured black-square side length in metres (default: 0.030).",
    )
    parser.add_argument(
        "--marker-ids",
        type=parse_marker_ids,
        default=parse_marker_ids("0,1,2,3,4,5"),
        help="Comma-separated cube marker IDs (default: 0,1,2,3,4,5).",
    )
    parser.add_argument(
        "--anchor-id",
        type=int,
        default=None,
        help="Marker whose coordinate frame defines the cube frame (default: first ID).",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=DEFAULT_CALIBRATION,
        help="Cube calibration JSON to write/read.",
    )
    parser.add_argument(
        "--min-pair-samples",
        type=int,
        default=20,
        help="Recommended simultaneous observations per neighboring marker pair.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help="Tracking CSV output directory.",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=999999,
        help="Maximum frames in tracking mode.",
    )
    parser.add_argument(
        "--status-every",
        type=int,
        default=15,
        help="Print tracking status every N frames.",
    )
    return parser.parse_args()


def invert_transform(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    rotation = transform[:3, :3]
    result[:3, :3] = rotation.T
    result[:3, 3] = -rotation.T @ transform[:3, 3]
    return result


def project_rotation(matrix: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd(matrix)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u[:, -1] *= -1
        rotation = u @ vt
    return rotation


def average_transforms(transforms: Iterable[np.ndarray]) -> np.ndarray:
    values = list(transforms)
    if not values:
        raise ValueError("Cannot average an empty transform sequence.")
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = project_rotation(
        np.mean(np.stack([value[:3, :3] for value in values]), axis=0)
    )
    result[:3, 3] = np.median(
        np.stack([value[:3, 3] for value in values]), axis=0
    )
    return result


def rotation_angle_deg(rotation: np.ndarray) -> float:
    cosine = float(np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def transform_dispersion(transforms: list[np.ndarray], center: np.ndarray) -> tuple[float, float]:
    if len(transforms) < 2:
        return 0.0, 0.0
    translation_mm = [
        float(np.linalg.norm(value[:3, 3] - center[:3, 3]) * 1000.0)
        for value in transforms
    ]
    rotation_deg = [
        rotation_angle_deg(center[:3, :3].T @ value[:3, :3]) for value in transforms
    ]
    return float(np.median(translation_mm)), float(np.median(rotation_deg))


def rotation_to_euler_xyz_deg(rotation: np.ndarray) -> tuple[float, float, float]:
    """Return fixed-axis XYZ roll, pitch, yaw angles in degrees."""
    sy = math.sqrt(rotation[0, 0] ** 2 + rotation[1, 0] ** 2)
    singular = sy < 1e-8
    if not singular:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        pitch = math.atan2(-rotation[2, 0], sy)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = math.atan2(-rotation[1, 2], rotation[1, 1])
        pitch = math.atan2(-rotation[2, 0], sy)
        yaw = 0.0
    return tuple(math.degrees(value) for value in (roll, pitch, yaw))


def get_dictionary(cv2, name: str):
    if not hasattr(cv2, "aruco"):
        raise SystemExit("cv2.aruco is unavailable; install opencv-contrib-python.")
    if not hasattr(cv2.aruco, name):
        raise SystemExit(f"Unknown ArUco dictionary: {name}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def make_detector(cv2, dictionary):
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, parameters)
    return None


def available_dictionary_names(cv2) -> list[str]:
    """Return canonical OpenCV predefined dictionary names without aliases."""
    preferred_order = [
        "DICT_ARUCO_ORIGINAL",
        "DICT_4X4_50",
        "DICT_5X5_50",
        "DICT_6X6_50",
        "DICT_7X7_50",
        "DICT_APRILTAG_16h5",
        "DICT_APRILTAG_25h9",
        "DICT_APRILTAG_36h10",
        "DICT_APRILTAG_36h11",
    ]
    all_names = [
        name
        for name in dir(cv2.aruco)
        if name.startswith("DICT_") and isinstance(getattr(cv2.aruco, name), int)
    ]
    # The 50/100/250/1000 variants of one ArUco bit size are nested. Scanning
    # the smallest first gives the least ambiguous useful answer; larger sets
    # remain available if a marker ID is not in the 50-entry dictionary.
    ordered = preferred_order + sorted(name for name in all_names if name not in preferred_order)
    unique: list[str] = []
    seen_values: set[int] = set()
    for name in ordered:
        value = int(getattr(cv2.aruco, name))
        if value in seen_values:
            continue
        seen_values.add(value)
        unique.append(name)
    return unique


def scan_unknown_tags(cv2, rs, args: argparse.Namespace, serial: str) -> int:
    dictionary_names = available_dictionary_names(cv2)
    scanners = []
    for name in dictionary_names:
        dictionary = get_dictionary(cv2, name)
        scanners.append((name, dictionary, make_detector(cv2, dictionary)))

    camera = RealSenseD405Camera(rs, serial, args.width, args.height, args.fps)
    detection_frames: dict[str, int] = defaultdict(int)
    ids_seen: dict[str, set[int]] = defaultdict(set)
    last_matches: list[tuple[str, list[int], list[np.ndarray]]] = []
    frame_index = 0
    camera.start()
    print("Tag scanner started. Hold one cube face nearly square to the camera.")
    print("Press Q after a stable dictionary/ID result appears.")
    try:
        while True:
            frame = camera.get_frame()
            gray = cv2.cvtColor(frame.rgb, cv2.COLOR_BGR2GRAY)
            # A full dictionary scan is intentionally done every third frame;
            # the intervening frames keep the preview responsive.
            if frame_index % 3 == 0:
                matches: list[tuple[str, list[int], list[np.ndarray]]] = []
                for name, dictionary, detector in scanners:
                    if detector is not None:
                        corners, ids, _ = detector.detectMarkers(gray)
                    else:
                        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
                    if ids is None:
                        continue
                    id_list = sorted(int(value) for value in ids.reshape(-1))
                    matches.append((name, id_list, corners))
                    detection_frames[name] += 1
                    ids_seen[name].update(id_list)
                last_matches = matches

            view = frame.rgb.copy()
            ranked = sorted(
                last_matches,
                key=lambda match: (
                    -detection_frames[match[0]],
                    dictionary_names.index(match[0]),
                ),
            )
            if ranked:
                best_name, best_ids, best_corners = ranked[0]
                cv2.aruco.drawDetectedMarkers(view, best_corners)
                lines = [
                    "TAG SCAN - keep cube still and face camera",
                    f"best: {best_name} visible IDs {best_ids}",
                    f"all IDs seen: {sorted(ids_seen[best_name])}",
                    f"detected on {detection_frames[best_name]} scan frames",
                    "Q quit | use this dictionary and all six cube IDs for calibration",
                ]
            else:
                lines = [
                    "TAG SCAN - no supported tag decoded",
                    "Move closer, face one marker toward camera, avoid glare",
                    "Q quit",
                ]
            add_text(cv2, view, lines)
            cv2.imshow("D405 ArUco/AprilTag Dictionary Scanner", view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            frame_index += 1
    finally:
        camera.stop()
        cv2.destroyAllWindows()

    ranked_counts = sorted(detection_frames.items(), key=lambda item: -item[1])
    print("\nMost frequent tag matches:")
    for name, count in ranked_counts[:10]:
        print(f"  {name}: IDs {sorted(ids_seen[name])} ({count} scan frames)")
    if ranked_counts:
        best_name, _ = ranked_counts[0]
        ids = sorted(ids_seen[best_name])
        print("\nSuggested calibration arguments:")
        print(f"  --dictionary {best_name} --marker-ids {','.join(map(str, ids))}")
        print("Scan additional cube faces to learn the complete six-ID list.")
        return 0
    print("No OpenCV ArUco/AprilTag dictionary produced a detection.")
    return 1


def detect_markers(
    cv2,
    image: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    dictionary,
    detector,
    marker_length_m: float,
    allowed_ids: set[int],
) -> tuple[list[MarkerObservation], np.ndarray]:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if detector is not None:
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
    annotated = image.copy()
    if ids is None:
        return [], annotated

    cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
    observations: list[MarkerObservation] = []
    rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
        corners, marker_length_m, camera_matrix, distortion
    )
    for index, marker_value in enumerate(ids.reshape(-1)):
        marker_id = int(marker_value)
        if marker_id not in allowed_ids:
            continue
        rotation, _ = cv2.Rodrigues(rvecs[index].reshape(3))
        camera_from_marker = np.eye(4, dtype=np.float64)
        camera_from_marker[:3, :3] = rotation
        camera_from_marker[:3, 3] = tvecs[index].reshape(3)
        observations.append(
            MarkerObservation(
                marker_id=marker_id,
                corners=np.asarray(corners[index]).reshape(4, 2),
                camera_from_marker=camera_from_marker,
            )
        )
        cv2.drawFrameAxes(
            annotated,
            camera_matrix,
            distortion,
            rvecs[index].reshape(3),
            tvecs[index].reshape(3),
            marker_length_m * 0.6,
            2,
        )
    return observations, annotated


def add_text(cv2, image: np.ndarray, lines: list[str]) -> None:
    y = 24
    for line in lines:
        cv2.putText(
            image,
            line,
            (10, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (30, 255, 30),
            2,
            cv2.LINE_AA,
        )
        y += 23


def camera_distortion(frame) -> np.ndarray:
    value = getattr(frame, "distortion", None)
    if value is None:
        return np.zeros((5, 1), dtype=np.float64)
    return np.asarray(value, dtype=np.float64).reshape(-1, 1)


def calibration_graph(
    marker_ids: list[int],
    anchor_id: int,
    pair_samples: dict[tuple[int, int], list[np.ndarray]],
    min_samples: int = 1,
) -> tuple[dict[int, np.ndarray], dict[str, dict]]:
    edges: dict[int, list[tuple[int, np.ndarray]]] = defaultdict(list)
    quality: dict[str, dict] = {}
    for (first, second), samples in pair_samples.items():
        if first >= second or len(samples) < min_samples:
            continue
        center = average_transforms(samples)
        translation_mm, rotation_deg = transform_dispersion(samples, center)
        edges[first].append((second, center))
        edges[second].append((first, invert_transform(center)))
        quality[f"{first}->{second}"] = {
            "samples": len(samples),
            "median_translation_dispersion_mm": translation_mm,
            "median_rotation_dispersion_deg": rotation_deg,
        }

    anchor_from_marker = {anchor_id: np.eye(4, dtype=np.float64)}
    queue = deque([anchor_id])
    while queue:
        current = queue.popleft()
        for neighbor, current_from_neighbor in sorted(
            edges.get(current, []), key=lambda item: -len(pair_samples.get((current, item[0]), []))
        ):
            if neighbor in anchor_from_marker:
                continue
            anchor_from_marker[neighbor] = (
                anchor_from_marker[current] @ current_from_neighbor
            )
            queue.append(neighbor)
    return anchor_from_marker, quality


def save_calibration(
    path: Path,
    args: argparse.Namespace,
    device_serial: str,
    anchor_from_marker: dict[int, np.ndarray],
    quality: dict[str, dict],
) -> None:
    payload = {
        "schema_version": 1,
        "created_local": datetime.now().astimezone().isoformat(),
        "device_serial": device_serial,
        "dictionary": args.dictionary,
        "marker_length_m": args.marker_length_m,
        "anchor_id": args.anchor_id,
        "requested_marker_ids": args.marker_ids,
        "coordinate_convention": (
            "Cube frame equals the anchor marker frame. camera_from_marker maps "
            "marker coordinates into the OpenCV camera optical frame (+X right, +Y down, +Z forward)."
        ),
        "anchor_from_marker": {
            str(marker_id): transform.tolist()
            for marker_id, transform in sorted(anchor_from_marker.items())
        },
        "pair_quality": quality,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def load_calibration(path: Path) -> tuple[dict, dict[int, np.ndarray]]:
    if not path.exists():
        raise SystemExit(
            f"Calibration not found: {path}\nRun this script with --calibrate-cube first."
        )
    payload = json.loads(path.read_text(encoding="utf-8"))
    transforms = {
        int(marker_id): np.asarray(value, dtype=np.float64)
        for marker_id, value in payload["anchor_from_marker"].items()
    }
    return payload, transforms


def calibrate_cube(cv2, rs, args: argparse.Namespace, serial: str) -> int:
    dictionary = get_dictionary(cv2, args.dictionary)
    detector = make_detector(cv2, dictionary)
    allowed_ids = set(args.marker_ids)
    pair_samples: dict[tuple[int, int], list[np.ndarray]] = defaultdict(list)
    camera = RealSenseD405Camera(rs, serial, args.width, args.height, args.fps)
    camera.start()
    print("Cube calibration started.")
    print("Slowly show every cube edge/corner so neighboring marker faces are visible together.")
    print("The cube may move during this step. Press S to save when all IDs are connected; Q quits.")
    try:
        while True:
            frame = camera.get_frame()
            observations, view = detect_markers(
                cv2,
                frame.rgb,
                frame.intrinsics,
                camera_distortion(frame),
                dictionary,
                detector,
                args.marker_length_m,
                allowed_ids,
            )
            by_id = {observation.marker_id: observation for observation in observations}
            visible = sorted(by_id)
            for first_index, first in enumerate(visible):
                for second in visible[first_index + 1 :]:
                    first_from_second = (
                        invert_transform(by_id[first].camera_from_marker)
                        @ by_id[second].camera_from_marker
                    )
                    pair_samples[(first, second)].append(first_from_second)
                    pair_samples[(second, first)].append(invert_transform(first_from_second))

            anchor_from_marker, _ = calibration_graph(
                args.marker_ids,
                args.anchor_id,
                pair_samples,
                min_samples=args.min_pair_samples,
            )
            connected = sorted(anchor_from_marker)
            pair_summary = " ".join(
                f"{first}-{second}:{len(samples)}"
                for (first, second), samples in sorted(pair_samples.items())
                if first < second
            )
            add_text(
                cv2,
                view,
                [
                    f"CALIBRATE CUBE | visible: {visible or 'none'}",
                    f"connected with >= {args.min_pair_samples} samples: {connected}",
                    "Show two or three neighboring faces together",
                    "S save | R reset samples | Q quit",
                    pair_summary[-100:] if pair_summary else "No marker pairs collected yet",
                ],
            )
            cv2.imshow("D405 ArUco Cube Calibration", view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                return 1
            if key == ord("r"):
                pair_samples.clear()
                print("Calibration samples reset.")
            if key == ord("s"):
                missing = sorted(allowed_ids - set(anchor_from_marker))
                weak = [
                    f"{first}-{second} ({len(samples)})"
                    for (first, second), samples in pair_samples.items()
                    if first < second and len(samples) < args.min_pair_samples
                ]
                if missing:
                    print(f"Cannot save: marker IDs not connected to anchor: {missing}")
                    continue
                anchor_from_marker, quality = calibration_graph(
                    args.marker_ids,
                    args.anchor_id,
                    pair_samples,
                    min_samples=args.min_pair_samples,
                )
                save_calibration(
                    args.calibration, args, serial, anchor_from_marker, quality
                )
                print(f"Saved cube calibration: {args.calibration}")
                if weak:
                    print(
                        "Warning: some observed pairs have fewer than "
                        f"{args.min_pair_samples} samples: {', '.join(weak)}"
                    )
                return 0
    finally:
        camera.stop()
        cv2.destroyAllWindows()


def estimate_camera_pose(
    observations: list[MarkerObservation],
    anchor_from_marker: dict[int, np.ndarray],
) -> tuple[Optional[np.ndarray], list[int], float, float]:
    camera_from_anchor_candidates: list[np.ndarray] = []
    used_ids: list[int] = []
    for observation in observations:
        anchor_from_this = anchor_from_marker.get(observation.marker_id)
        if anchor_from_this is None:
            continue
        camera_from_anchor_candidates.append(
            observation.camera_from_marker @ invert_transform(anchor_from_this)
        )
        used_ids.append(observation.marker_id)
    if not camera_from_anchor_candidates:
        return None, [], math.nan, math.nan
    camera_from_anchor = average_transforms(camera_from_anchor_candidates)
    translation_mm, rotation_deg = transform_dispersion(
        camera_from_anchor_candidates, camera_from_anchor
    )
    anchor_from_camera = invert_transform(camera_from_anchor)
    return anchor_from_camera, sorted(used_ids), translation_mm, rotation_deg


def tracking_row(
    frame_index: int,
    frame,
    pose: Optional[np.ndarray],
    relative_pose: Optional[np.ndarray],
    used_ids: list[int],
    translation_dispersion_mm: float,
    rotation_dispersion_deg: float,
) -> dict:
    row = {
        "frame_index": frame_index,
        "unix_time_ns": time.time_ns(),
        "monotonic_time_ns": time.monotonic_ns(),
        "color_frame_number": frame.color_frame_number,
        "color_timestamp_ms": frame.color_timestamp_ms,
        "tracked": pose is not None,
        "marker_count": len(used_ids),
        "marker_ids": " ".join(str(value) for value in used_ids),
        "translation_dispersion_mm": translation_dispersion_mm,
        "rotation_dispersion_deg": rotation_dispersion_deg,
    }
    for prefix, transform in (("cube_camera", pose), ("zero_camera", relative_pose)):
        if transform is None:
            values = [math.nan] * 6
        else:
            roll, pitch, yaw = rotation_to_euler_xyz_deg(transform[:3, :3])
            values = [*transform[:3, 3], roll, pitch, yaw]
        for name, value in zip(("x_m", "y_m", "z_m", "roll_deg", "pitch_deg", "yaw_deg"), values):
            row[f"{prefix}_{name}"] = value
    if pose is None:
        matrix_values = [math.nan] * 16
    else:
        matrix_values = pose.reshape(-1).tolist()
    for index, value in enumerate(matrix_values):
        row[f"cube_from_camera_m{index // 4}{index % 4}"] = value
    return row


def track_cube(cv2, rs, args: argparse.Namespace, serial: str) -> int:
    payload, anchor_from_marker = load_calibration(args.calibration)
    dictionary_name = payload["dictionary"]
    marker_length_m = float(payload["marker_length_m"])
    dictionary = get_dictionary(cv2, dictionary_name)
    detector = make_detector(cv2, dictionary)
    allowed_ids = set(anchor_from_marker)
    camera = RealSenseD405Camera(rs, serial, args.width, args.height, args.fps)
    output_dir = args.output_dir / datetime.now().strftime("track_%Y%m%d_%H%M%S")
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "wrist_pose.csv"
    metadata_path = output_dir / "tracking_info.json"
    rows: list[dict] = []
    zero_pose: Optional[np.ndarray] = None
    camera.start()
    print(f"Tracking with calibration: {args.calibration}")
    print("IMPORTANT: keep the ArUco cube fixed during tracking.")
    print("Press Z to set the current camera pose as zero. Press Q to stop and save.")
    try:
        for frame_index in range(args.frames):
            frame = camera.get_frame()
            observations, view = detect_markers(
                cv2,
                frame.rgb,
                frame.intrinsics,
                camera_distortion(frame),
                dictionary,
                detector,
                marker_length_m,
                allowed_ids,
            )
            pose, used_ids, translation_mm, rotation_deg = estimate_camera_pose(
                observations, anchor_from_marker
            )
            relative_pose = (
                invert_transform(zero_pose) @ pose
                if pose is not None and zero_pose is not None
                else None
            )
            rows.append(
                tracking_row(
                    frame_index,
                    frame,
                    pose,
                    relative_pose,
                    used_ids,
                    translation_mm,
                    rotation_deg,
                )
            )

            if pose is None:
                status = "LOST - show any calibrated cube face"
                pose_text = "pose unavailable"
            else:
                roll, pitch, yaw = rotation_to_euler_xyz_deg(pose[:3, :3])
                x, y, z = pose[:3, 3]
                status = f"TRACKED with marker IDs {used_ids}"
                pose_text = (
                    f"cube<-camera m: {x:+.3f} {y:+.3f} {z:+.3f} | "
                    f"deg: {roll:+.1f} {pitch:+.1f} {yaw:+.1f}"
                )
            add_text(
                cv2,
                view,
                [
                    status,
                    pose_text,
                    f"fusion spread: {translation_mm:.1f} mm, {rotation_deg:.1f} deg",
                    f"zero: {'SET' if zero_pose is not None else 'not set'} | Z set zero | Q save/quit",
                ],
            )
            cv2.imshow("D405 ArUco Cube Wrist Tracking", view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("z"):
                if pose is None:
                    print("Cannot set zero: no calibrated cube marker is visible.")
                else:
                    zero_pose = pose.copy()
                    print("Zero pose set. Relative zero_camera_* columns now start at zero.")
            if args.status_every > 0 and frame_index % args.status_every == 0:
                print(f"frame={frame_index} {status}")
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        camera.stop()
        cv2.destroyAllWindows()

    if rows:
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    metadata = {
        "created_local": datetime.now().astimezone().isoformat(),
        "calibration": str(args.calibration),
        "device_serial": serial,
        "frames": len(rows),
        "tracked_frames": sum(bool(row["tracked"]) for row in rows),
        "pose_csv": str(csv_path),
        "pose_definition": (
            "cube_from_camera maps D405 optical-frame coordinates into the cube/anchor frame. "
            "zero_camera is camera motion relative to the pose captured by pressing Z."
        ),
    }
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    print(f"Saved pose log: {csv_path}")
    print(f"Saved tracking metadata: {metadata_path}")
    return 0 if rows else 1


def main() -> int:
    args = parse_args()
    if args.marker_length_m <= 0:
        raise SystemExit("--marker-length-m must be greater than zero.")
    if args.min_pair_samples <= 0:
        raise SystemExit("--min-pair-samples must be greater than zero.")
    if args.anchor_id is None:
        args.anchor_id = args.marker_ids[0]
    if args.anchor_id not in args.marker_ids:
        raise SystemExit("--anchor-id must be included in --marker-ids.")

    cv2, rs = require_modules()
    serials = list_devices(rs)
    if args.list:
        return 0
    if not args.calibrate_cube and not args.track and not args.scan_tags:
        raise SystemExit("Choose --scan-tags, --calibrate-cube, or --track (or use --list).")
    if not serials:
        return 1
    serial = args.device or serials[0]
    if args.scan_tags:
        return scan_unknown_tags(cv2, rs, args, serial)
    if args.calibrate_cube:
        return calibrate_cube(cv2, rs, args, serial)
    return track_cube(cv2, rs, args, serial)


if __name__ == "__main__":
    raise SystemExit(main())
