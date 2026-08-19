#!/usr/bin/env python3
"""RealSense D405 RGB-D diagnostic capture with optional ArUco pose output.

The D405's primary project role is DexUMI's OAK-1 W-style wrist RGB
observation. Depth and intrinsics are useful auxiliary data. Optional marker
pose is diagnostic and does not reproduce the iPhone/Record3D ARKit stream.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import conda_install_hint


@dataclass
class D405Frame:
    rgb: np.ndarray
    depth: Optional[np.ndarray]
    pose: Optional[np.ndarray]
    capture_time: float
    receive_time: float
    intrinsics: np.ndarray
    depth_scale: Optional[float]
    distortion: Optional[np.ndarray] = None
    color_frame_number: Optional[int] = None
    depth_frame_number: Optional[int] = None
    color_timestamp_ms: Optional[float] = None
    depth_timestamp_ms: Optional[float] = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture RealSense D405 RGB-D frames in a DexUMI-like format."
    )
    parser.add_argument("--list", action="store_true", help="List RealSense devices.")
    parser.add_argument("--device", help="RealSense serial number to use.")
    parser.add_argument("--width", type=int, default=640, help="Color/depth width.")
    parser.add_argument("--height", type=int, default=480, help="Color/depth height.")
    parser.add_argument("--fps", type=int, default=60, help="Stream FPS.")
    parser.add_argument(
        "--frames", type=int, default=300, help="Number of frames to capture."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("wrist_camera/captures/camera_test_output"),
        help="Directory for saved frames and metadata.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show live preview. Press q to quit early.",
    )
    parser.add_argument(
        "--save-every",
        type=int,
        default=30,
        help="Save one frame every N frames. Use 0 to disable frame saving.",
    )
    parser.add_argument(
        "--aruco",
        action="store_true",
        help="Estimate pose from a visible ArUco marker.",
    )
    parser.add_argument(
        "--marker-length-m",
        type=float,
        default=0.04,
        help="ArUco marker side length in meters.",
    )
    parser.add_argument(
        "--dictionary",
        default="DICT_4X4_50",
        help="OpenCV ArUco dictionary name, e.g. DICT_4X4_50 or DICT_6X6_250.",
    )
    return parser.parse_args()


def require_modules():
    try:
        import cv2
        import pyrealsense2 as rs
    except ImportError as exc:
        raise SystemExit(
            "Missing camera dependencies. "
            f"{conda_install_hint('pyrealsense2', 'opencv-contrib-python')}"
        ) from exc
    return cv2, rs


def list_devices(rs) -> list[str]:
    ctx = rs.context()
    serials: list[str] = []
    for device in ctx.devices:
        name = device.get_info(rs.camera_info.name)
        serial = device.get_info(rs.camera_info.serial_number)
        firmware = device.get_info(rs.camera_info.firmware_version)
        print(f"{serial}: {name}, firmware {firmware}")
        serials.append(serial)
    if not serials:
        print("No RealSense devices found.")
    return serials


def intrinsics_to_matrix(intrinsics) -> np.ndarray:
    return np.array(
        [
            [intrinsics.fx, 0.0, intrinsics.ppx],
            [0.0, intrinsics.fy, intrinsics.ppy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def get_aruco_dictionary(cv2, dictionary_name: str):
    if not hasattr(cv2, "aruco"):
        raise SystemExit(
            "cv2.aruco is not available. Install opencv-contrib-python, not opencv-python."
        )
    if not hasattr(cv2.aruco, dictionary_name):
        raise SystemExit(f"Unknown ArUco dictionary: {dictionary_name}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))


def estimate_aruco_pose(cv2, rgb, camera_matrix, marker_length_m, dictionary_name):
    dictionary = get_aruco_dictionary(cv2, dictionary_name)
    gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)

    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)

    if ids is None or len(ids) == 0:
        return None, rgb

    dist_coeffs = np.zeros((5, 1), dtype=np.float64)
    rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
        corners, marker_length_m, camera_matrix, dist_coeffs
    )

    pose = np.eye(4, dtype=np.float64)
    rotation_matrix, _ = cv2.Rodrigues(rvecs[0][0])
    pose[:3, :3] = rotation_matrix
    pose[:3, 3] = tvecs[0][0]

    annotated = rgb.copy()
    cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
    cv2.drawFrameAxes(
        annotated, camera_matrix, dist_coeffs, rvecs[0][0], tvecs[0][0], marker_length_m
    )
    return pose, annotated


class RealSenseD405Camera:
    def __init__(
        self,
        rs,
        device_serial: Optional[str],
        width: int,
        height: int,
        fps: int,
        align_to_color: bool = True,
    ) -> None:
        self.rs = rs
        self.device_serial = device_serial
        self.width = width
        self.height = height
        self.fps = fps
        self.align_to_color = align_to_color
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.profile = None
        self.align = rs.align(rs.stream.color)
        self.depth_scale = None

    def start(self) -> None:
        if self.device_serial:
            self.config.enable_device(self.device_serial)
        self.config.enable_stream(
            self.rs.stream.color,
            self.width,
            self.height,
            self.rs.format.bgr8,
            self.fps,
        )
        self.config.enable_stream(
            self.rs.stream.depth,
            self.width,
            self.height,
            self.rs.format.z16,
            self.fps,
        )
        self.profile = self.pipeline.start(self.config)
        depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()

    def stop(self) -> None:
        self.pipeline.stop()

    def get_frame(self, timeout_ms: int | None = None) -> D405Frame:
        if timeout_ms is None:
            frames = self.pipeline.wait_for_frames()
        else:
            frames = self.pipeline.wait_for_frames(int(timeout_ms))
        receive_time = time.monotonic()
        if self.align_to_color:
            frames = self.align.process(frames)

        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if not color_frame or not depth_frame:
            raise RuntimeError("Missing color or depth frame from RealSense.")

        rgb = np.asanyarray(color_frame.get_data()).copy()
        depth = np.asanyarray(depth_frame.get_data()).copy()
        intrinsics = intrinsics_to_matrix(
            color_frame.profile.as_video_stream_profile().intrinsics
        )
        color_intrinsics = color_frame.profile.as_video_stream_profile().intrinsics

        return D405Frame(
            rgb=rgb,
            depth=depth,
            pose=None,
            capture_time=receive_time,
            receive_time=receive_time,
            intrinsics=intrinsics,
            depth_scale=self.depth_scale,
            distortion=np.asarray(color_intrinsics.coeffs, dtype=np.float64),
            color_frame_number=color_frame.get_frame_number(),
            depth_frame_number=depth_frame.get_frame_number(),
            color_timestamp_ms=color_frame.get_timestamp(),
            depth_timestamp_ms=depth_frame.get_timestamp(),
        )


def save_frame(output_dir: Path, index: int, frame: D405Frame, cv2) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = output_dir / f"frame_{index:06d}"
    cv2.imwrite(str(stem.with_suffix(".png")), frame.rgb)
    if frame.depth is not None:
        np.save(str(stem) + "_depth.npy", frame.depth)
    np.savez(
        str(stem) + "_meta.npz",
        pose=frame.pose if frame.pose is not None else np.eye(4) * np.nan,
        intrinsics=frame.intrinsics,
        distortion=(
            frame.distortion
            if frame.distortion is not None
            else np.zeros(5, dtype=np.float64)
        ),
        capture_time=np.array(frame.capture_time),
        receive_time=np.array(frame.receive_time),
        depth_scale=np.array(frame.depth_scale if frame.depth_scale is not None else np.nan),
    )


def write_session_info(output_dir: Path, args: argparse.Namespace, serials: list[str]) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    info = {
        "args": vars(args),
        "detected_serials": serials,
        "note": "Pose is only populated when --aruco is enabled and a marker is detected.",
    }
    (output_dir / "session_info.json").write_text(
        json.dumps(info, indent=2, default=str), encoding="utf-8"
    )


def main() -> int:
    args = parse_args()
    cv2, rs = require_modules()

    serials = list_devices(rs)
    if args.list:
        return 0
    if not serials:
        return 1

    device_serial = args.device or serials[0]
    print(f"Using RealSense device: {device_serial}")
    write_session_info(args.output_dir, args, serials)

    camera = RealSenseD405Camera(
        rs=rs,
        device_serial=device_serial,
        width=args.width,
        height=args.height,
        fps=args.fps,
    )
    camera.start()
    print("Streaming. Press Ctrl+C, or q in preview, to stop.")

    try:
        for index in range(args.frames):
            frame = camera.get_frame()
            view = frame.rgb
            if args.aruco:
                pose, view = estimate_aruco_pose(
                    cv2,
                    frame.rgb,
                    frame.intrinsics,
                    args.marker_length_m,
                    args.dictionary,
                )
                frame.pose = pose
                if pose is not None:
                    xyz = pose[:3, 3]
                    print(
                        f"frame={index} pose_xyz_m="
                        f"{xyz[0]:.4f},{xyz[1]:.4f},{xyz[2]:.4f}"
                    )
                else:
                    print(f"frame={index} pose=None")
            else:
                print(f"frame={index} capture_time={frame.capture_time:.6f}")

            if args.save_every > 0 and index % args.save_every == 0:
                save_frame(args.output_dir, index, frame, cv2)

            if args.preview:
                cv2.imshow("RealSense D405 RGB", view)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        camera.stop()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
