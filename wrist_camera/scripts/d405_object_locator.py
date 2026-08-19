#!/usr/bin/env python3
"""Optional interactive D405 point-localization diagnostic.

Click an object in the aligned RGB preview to measure a robust median depth in
a small neighborhood and deproject that pixel to metric XYZ coordinates.

Coordinate convention:
    +X: right in the image
    +Y: down in the image
    +Z: forward from the camera

The primary DexUMI camera workflow is wrist RGB demonstration recording, not
explicit XYZ localization. This tool locates a selected surface point. It does
not identify an object, estimate
its full pose, or transform the point into the robot/world coordinate frame.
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

from wrist_camera.scripts.realsense_d405_camera import (
    RealSenseD405Camera,
    list_devices,
    require_modules,
)


@dataclass
class Selection:
    pixel_x: int
    pixel_y: int


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Locate a clicked RGB pixel in 3D using aligned RealSense D405 depth."
        )
    )
    parser.add_argument("--list", action="store_true", help="List RealSense devices.")
    parser.add_argument("--device", help="RealSense serial number to use.")
    parser.add_argument("--width", type=int, default=640, help="Stream width.")
    parser.add_argument("--height", type=int, default=480, help="Stream height.")
    parser.add_argument("--fps", type=int, default=30, help="Stream frame rate.")
    parser.add_argument(
        "--frames",
        type=int,
        default=0,
        help="Frames to process; 0 runs until q or Ctrl+C.",
    )
    parser.add_argument(
        "--center",
        action="store_true",
        help="Select the image center automatically (useful for a headless smoke test).",
    )
    parser.add_argument(
        "--no-preview",
        action="store_true",
        help="Disable the preview. Requires --center.",
    )
    parser.add_argument(
        "--patch-radius",
        type=int,
        default=5,
        help="Median-depth neighborhood radius in pixels.",
    )
    parser.add_argument(
        "--min-depth-m",
        type=float,
        default=0.04,
        help="Reject depth values closer than this distance.",
    )
    parser.add_argument(
        "--max-depth-m",
        type=float,
        default=1.0,
        help="Reject depth values farther than this distance.",
    )
    parser.add_argument(
        "--log-every",
        type=int,
        default=5,
        help="Write/print one selected-point measurement every N frames.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("wrist_camera/captures/object_locator/locations.jsonl"),
        help="JSONL output for selected-point measurements.",
    )
    return parser.parse_args()


def median_depth_m(
    depth_raw: np.ndarray,
    depth_scale: float,
    pixel_x: int,
    pixel_y: int,
    patch_radius: int,
    min_depth_m: float,
    max_depth_m: float,
) -> tuple[Optional[float], int]:
    height, width = depth_raw.shape[:2]
    x0 = max(0, pixel_x - patch_radius)
    x1 = min(width, pixel_x + patch_radius + 1)
    y0 = max(0, pixel_y - patch_radius)
    y1 = min(height, pixel_y + patch_radius + 1)
    patch_m = depth_raw[y0:y1, x0:x1].astype(np.float64) * depth_scale
    valid = patch_m[
        np.isfinite(patch_m)
        & (patch_m >= min_depth_m)
        & (patch_m <= max_depth_m)
    ]
    if valid.size == 0:
        return None, 0
    return float(np.median(valid)), int(valid.size)


def deproject_pixel(
    intrinsics: np.ndarray, pixel_x: int, pixel_y: int, depth_m: float
) -> np.ndarray:
    fx = float(intrinsics[0, 0])
    fy = float(intrinsics[1, 1])
    ppx = float(intrinsics[0, 2])
    ppy = float(intrinsics[1, 2])
    x_m = (float(pixel_x) - ppx) / fx * depth_m
    y_m = (float(pixel_y) - ppy) / fy * depth_m
    return np.array([x_m, y_m, depth_m], dtype=np.float64)


def append_jsonl(path: Path, record: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record, separators=(",", ":")) + "\n")


def main() -> int:
    args = parse_args()
    if args.no_preview and not args.center:
        raise SystemExit("--no-preview requires --center because mouse selection is unavailable.")
    if args.patch_radius < 0:
        raise SystemExit("--patch-radius must be nonnegative.")
    if args.log_every <= 0:
        raise SystemExit("--log-every must be positive.")
    if not 0.0 < args.min_depth_m < args.max_depth_m:
        raise SystemExit("Require 0 < --min-depth-m < --max-depth-m.")

    cv2, rs = require_modules()
    serials = list_devices(rs)
    if args.list:
        return 0
    if not serials:
        return 1

    serial = args.device or serials[0]
    camera = RealSenseD405Camera(
        rs=rs,
        device_serial=serial,
        width=args.width,
        height=args.height,
        fps=args.fps,
        align_to_color=True,
    )
    selection: Optional[Selection] = None
    window_name = "D405 Object Point Locator"

    def on_mouse(event, x, y, _flags, _userdata) -> None:
        nonlocal selection
        if event == cv2.EVENT_LBUTTONDOWN:
            selection = Selection(pixel_x=int(x), pixel_y=int(y))
            print(f"Selected pixel u={x}, v={y}")

    camera.start()
    if not args.no_preview:
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(window_name, on_mouse)

    print(f"Using RealSense D405 {serial}")
    print("Click the target object. Press c to clear, q to quit.")
    frame_index = 0
    try:
        while args.frames <= 0 or frame_index < args.frames:
            frame = camera.get_frame()
            if frame.depth is None or frame.depth_scale is None:
                raise RuntimeError("D405 frame did not contain usable depth data.")

            if args.center and selection is None:
                selection = Selection(args.width // 2, args.height // 2)

            view = frame.rgb.copy()
            measurement = None
            if selection is not None:
                depth_m, valid_pixels = median_depth_m(
                    frame.depth,
                    float(frame.depth_scale),
                    selection.pixel_x,
                    selection.pixel_y,
                    args.patch_radius,
                    args.min_depth_m,
                    args.max_depth_m,
                )
                cv2.drawMarker(
                    view,
                    (selection.pixel_x, selection.pixel_y),
                    (0, 255, 255),
                    cv2.MARKER_CROSS,
                    20,
                    2,
                )
                if depth_m is not None:
                    xyz_m = deproject_pixel(
                        frame.intrinsics,
                        selection.pixel_x,
                        selection.pixel_y,
                        depth_m,
                    )
                    measurement = {
                        "frame_index": frame_index,
                        "camera_serial": serial,
                        "host_monotonic_s": frame.receive_time,
                        "camera_timestamp_ms": frame.depth_timestamp_ms,
                        "pixel_u": selection.pixel_x,
                        "pixel_v": selection.pixel_y,
                        "depth_m": depth_m,
                        "x_camera_m": float(xyz_m[0]),
                        "y_camera_m": float(xyz_m[1]),
                        "z_camera_m": float(xyz_m[2]),
                        "valid_depth_pixels": valid_pixels,
                        "patch_radius_px": args.patch_radius,
                        "coordinate_frame": "d405_aligned_color_optical",
                    }
                    text = (
                        f"XYZ camera [m]: {xyz_m[0]:+.3f}, "
                        f"{xyz_m[1]:+.3f}, {xyz_m[2]:.3f}"
                    )
                    color = (0, 255, 0)
                else:
                    text = "No valid depth at selected point"
                    color = (0, 0, 255)
                cv2.putText(
                    view,
                    text,
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    color,
                    2,
                    cv2.LINE_AA,
                )
            else:
                cv2.putText(
                    view,
                    "Click the object to measure its 3D camera coordinates",
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

            if measurement is not None and frame_index % args.log_every == 0:
                append_jsonl(args.output, measurement)
                print(
                    f"frame={frame_index} pixel=({measurement['pixel_u']},"
                    f"{measurement['pixel_v']}) xyz_camera_m=("
                    f"{measurement['x_camera_m']:+.4f},"
                    f"{measurement['y_camera_m']:+.4f},"
                    f"{measurement['z_camera_m']:.4f}) "
                    f"valid_depth_pixels={measurement['valid_depth_pixels']}"
                )

            if not args.no_preview:
                cv2.imshow(window_name, view)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("c"):
                    selection = None
                    print("Selection cleared.")

            frame_index += 1
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        camera.stop()
        cv2.destroyAllWindows()

    print(f"Measurements saved to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
