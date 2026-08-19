#!/usr/bin/env python3
"""Create a higher-frame-rate MP4 copy of a saved camera video."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import conda_install_hint


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path, help="Input MP4.")
    parser.add_argument("--output", required=True, type=Path, help="Output MP4.")
    parser.add_argument("--target-fps", type=float, default=60.0)
    parser.add_argument(
        "--method",
        choices=("motion", "duplicate"),
        default="motion",
        help="motion uses optical-flow midpoint frames for 30-to-60 conversion.",
    )
    parser.add_argument("--status-every", type=int, default=100)
    return parser.parse_args()


def open_capture(path: Path) -> cv2.VideoCapture:
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise SystemExit(f"Could not open input video: {path}")
    return capture


def make_midpoint_frame(prev_frame: np.ndarray, next_frame: np.ndarray) -> np.ndarray:
    if not hasattr(cv2, "DISOpticalFlow_create"):
        return cv2.addWeighted(prev_frame, 0.5, next_frame, 0.5, 0)

    prev_gray = cv2.cvtColor(prev_frame, cv2.COLOR_BGR2GRAY)
    next_gray = cv2.cvtColor(next_frame, cv2.COLOR_BGR2GRAY)
    flow_forward = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST).calc(
        prev_gray, next_gray, None
    )
    flow_backward = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST).calc(
        next_gray, prev_gray, None
    )
    height, width = prev_gray.shape
    grid_x, grid_y = np.meshgrid(
        np.arange(width, dtype=np.float32),
        np.arange(height, dtype=np.float32),
    )
    prev_half = cv2.remap(
        prev_frame,
        grid_x - 0.5 * flow_forward[..., 0],
        grid_y - 0.5 * flow_forward[..., 1],
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )
    next_half = cv2.remap(
        next_frame,
        grid_x - 0.5 * flow_backward[..., 0],
        grid_y - 0.5 * flow_backward[..., 1],
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )
    return cv2.addWeighted(prev_half, 0.5, next_half, 0.5, 0)


def main() -> int:
    try:
        args = parse_args()
        input_path = args.input.resolve()
        output_path = args.output.resolve()
        output_path.parent.mkdir(parents=True, exist_ok=True)

        capture = open_capture(input_path)
        source_fps = float(capture.get(cv2.CAP_PROP_FPS) or 0.0)
        width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        source_frames = int(capture.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        if source_fps <= 0:
            raise SystemExit("Input video did not report a usable FPS.")
        ratio = args.target_fps / source_fps
        if abs(ratio - round(ratio)) > 0.02 or ratio < 1.0:
            raise SystemExit(
                f"This converter expects an integer FPS upscale. Got {source_fps:.3f} -> {args.target_fps:.3f}."
            )
        step_count = int(round(ratio))

        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(output_path), fourcc, args.target_fps, (width, height))
        if not writer.isOpened():
            raise SystemExit(f"Could not create output video: {output_path}")

        ok, prev_frame = capture.read()
        if not ok:
            raise SystemExit("Input video has no readable frames.")

        written = 0
        real_frames = 1
        synthetic_frames = 0
        while True:
            ok, next_frame = capture.read()
            if not ok:
                writer.write(prev_frame)
                written += 1
                for _ in range(step_count - 1):
                    writer.write(prev_frame)
                    written += 1
                    synthetic_frames += 1
                break

            writer.write(prev_frame)
            written += 1
            for insert_idx in range(1, step_count):
                if args.method == "motion" and step_count == 2:
                    inserted = make_midpoint_frame(prev_frame, next_frame)
                else:
                    alpha = insert_idx / float(step_count)
                    inserted = cv2.addWeighted(prev_frame, 1.0 - alpha, next_frame, alpha, 0)
                writer.write(inserted)
                written += 1
                synthetic_frames += 1

            real_frames += 1
            prev_frame = next_frame
            if args.status_every > 0 and real_frames % args.status_every == 0:
                print(f"processed={real_frames}/{source_frames} written={written}", flush=True)

        capture.release()
        writer.release()

        summary = {
            "input": str(input_path),
            "output": str(output_path),
            "source_fps": source_fps,
            "target_fps": float(args.target_fps),
            "width": width,
            "height": height,
            "source_frames": source_frames,
            "real_frames_read": real_frames,
            "output_frames_written": written,
            "synthetic_frames": synthetic_frames,
            "method": args.method,
        }
        output_path.with_suffix(".summary.json").write_text(
            json.dumps(summary, indent=2) + "\n",
            encoding="utf-8",
        )
        print(json.dumps(summary, indent=2), flush=True)
        return 0
    except ImportError as exc:
        raise SystemExit(conda_install_hint("opencv-python")) from exc


if __name__ == "__main__":
    raise SystemExit(main())
