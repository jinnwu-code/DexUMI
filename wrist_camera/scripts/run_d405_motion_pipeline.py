#!/usr/bin/env python3
"""Record a D405 motion session and always build its trajectory HTML.

The recorder runs in this Python process so a single Ctrl+C is handled by the
recorder without cancelling the post-processing steps. A manually stopped
capture is reconstructed as an open-ended path; a full-duration capture uses
the measured return-to-start constraint when that constraint is accepted.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import record_raw_session


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_REPO_ROOT = SCRIPT_DIR.parents[1]
MANUAL_STOP_REASONS = {"keyboard_interrupt", "preview_quit", "preview_closed"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record a user-ended D405 motion test and generate its trajectory HTML."
    )
    parser.add_argument("--device", help="D405 serial number.")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="Recording time limit in seconds. 0 records until the user stops it.",
    )
    parser.add_argument("--session-name")
    parser.add_argument("--repo-root", type=Path, default=DEFAULT_REPO_ROOT)
    parser.add_argument(
        "--existing-session",
        type=Path,
        help="Skip recording and generate the trace for an already-saved session.",
    )
    parser.add_argument(
        "--no-preview", action="store_true", help="Record without the OpenCV preview window."
    )
    parser.add_argument(
        "--live-iphone-orientation-json",
        type=Path,
        help="Optional live iPhone orientation JSON used by the D405 preview axes.",
    )
    return parser.parse_args()


def run_command(command: list[str]) -> int:
    completed = subprocess.run(command, check=False)
    return int(completed.returncode)


def read_session_metadata(session_path: Path) -> dict:
    metadata_path = session_path / "meta" / "recording_args.json"
    if not metadata_path.exists():
        raise RuntimeError(f"Recording metadata was not saved: {metadata_path}")
    return json.loads(metadata_path.read_text(encoding="utf-8"))


def process_session(repo_root: Path, session_path: Path) -> tuple[int, Path | None]:
    scripts = repo_root / "wrist_camera" / "scripts"
    inspector = scripts / "inspect_recording_timing.py"
    odometry = scripts / "offline_rgbd_odometry_from_recording.py"
    hand_calibrator = scripts / "apply_hand_camera_extrinsic.py"
    trajectory_overview = scripts / "visualize_offline_pose_trajectory.py"
    trajectory_animation = scripts / "visualize_offline_pose_3d_animation.py"
    hand_calibration = (
        repo_root / "wrist_camera" / "calibration" / "d405_to_hand_extrinsic.json"
    )

    metadata = read_session_metadata(session_path)
    frame_count = int(metadata.get("camera_frame_count", 0))
    stop_reason = str(metadata.get("stop_reason", "unknown"))
    stopped_early = stop_reason in MANUAL_STOP_REASONS

    print("", flush=True)
    print(
        f"Recording finalized: {frame_count} frames, stop_reason={stop_reason}",
        flush=True,
    )
    if frame_count < 2:
        print(
            "The recording was saved, but at least two frames are needed to calculate a path.",
            file=sys.stderr,
        )
        return 2, None

    live_hand_trajectory = (
        session_path
        / "sidecars"
        / "camera"
        / "live_hand_odometry"
        / "hand_trajectory.csv"
    )
    if live_hand_trajectory.exists():
        live_html = live_hand_trajectory.parent / "live_hand_trajectory_3d.html"
        print(
            "Creating a quick HTML replay from the just-finished live hand trace...",
            flush=True,
        )
        live_html_code = run_command(
            [
                sys.executable,
                str(trajectory_animation),
                "--trajectory",
                str(live_hand_trajectory),
                "--output",
                str(live_html),
                "--stride",
                "1",
                "--axis-scale",
                "0.03",
                "--frame-ms",
                "17",
                "--playback-hz",
                "60",
                "--axis-label-prefix",
                "hand",
                "--title",
                "D405 Low-Latency Live Hand Trace Replay",
            ]
        )
        if live_html_code == 0:
            print(f"Quick live-trace HTML: {live_html}", flush=True)
        else:
            print(
                "The live trace was saved as CSV, but its quick HTML replay failed; continuing with offline reconstruction.",
                file=sys.stderr,
                flush=True,
            )

    print("Checking frame timing...", flush=True)
    inspector_code = run_command([sys.executable, str(inspector), str(session_path)])
    if inspector_code != 0:
        print(
            f"Timing inspection returned {inspector_code}; trajectory processing will still be attempted.",
            file=sys.stderr,
            flush=True,
        )

    output_suffix = "_open3d_partial" if stopped_early else "_open3d_loop"
    pose_output = (
        repo_root
        / "wrist_camera"
        / "captures"
        / "offline_pose_outputs"
        / f"{session_path.name}{output_suffix}"
    )
    odometry_command = [
        sys.executable,
        str(odometry),
        "--session",
        str(session_path),
        "--output-dir",
        str(pose_output),
        "--odom-width",
        "320",
        "--odom-height",
        "240",
        "--backend",
        "open3d",
        "--method",
        "hybrid",
        "--max-depth-m",
        "1.0",
        "--status-every",
        "100",
    ]
    if stopped_early:
        print(
            "Reconstructing the partial 6-DoF path without forcing its endpoint back to the start...",
            flush=True,
        )
    else:
        print(
            "Reconstructing the full 6-DoF path and checking the measured return loop...",
            flush=True,
        )
        odometry_command.append("--optimize-return-loop")

    odometry_code = run_command(odometry_command)
    trajectory_csv = pose_output / "trajectory.csv"
    if not trajectory_csv.exists():
        print(
            f"Trajectory reconstruction failed with exit code {odometry_code}; no trajectory CSV was produced.",
            file=sys.stderr,
        )
        return odometry_code or 2, None
    if odometry_code != 0:
        print(
            f"Trajectory reconstruction reported exit code {odometry_code}, but a usable partial trace was saved; generating HTML anyway.",
            file=sys.stderr,
            flush=True,
        )

    summary_path = pose_output / "summary.json"
    loop_accepted = False
    if summary_path.exists():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        loop_accepted = bool(summary.get("return_loop", {}).get("accepted", False))

    if stopped_early:
        overview_title = "D405 Partial 6-DoF Path Trace"
        animation_title = "D405 Partial 6-DoF Motion Replay"
    elif loop_accepted:
        overview_title = "D405 6-DoF Path Trace - Loop Corrected"
        animation_title = "D405 6-DoF Motion Replay - Loop Corrected"
    else:
        overview_title = "D405 6-DoF Path Trace"
        animation_title = "D405 6-DoF Motion Replay"

    print("Creating the camera-frame overview and animated 3D trace...", flush=True)
    overview_code = run_command(
        [
            sys.executable,
            str(trajectory_overview),
            "--input",
            str(pose_output),
            "--title",
            overview_title,
        ]
    )
    animation_code = run_command(
        [
            sys.executable,
            str(trajectory_animation),
            "--input",
            str(pose_output),
            "--stride",
            "1",
            "--axis-scale",
            "0.03",
            "--frame-ms",
            "17",
            "--playback-hz",
            "60",
            "--axis-label-prefix",
            "camera",
            "--title",
            animation_title,
        ]
    )
    if overview_code != 0 or animation_code != 0:
        print("The trajectory was saved, but one or more HTML generators failed.", file=sys.stderr)
        return overview_code or animation_code, pose_output

    camera_overview_html = pose_output / "trajectory_overview.html"
    camera_animation_html = pose_output / "trajectory_3d_animation.html"

    hand_output = pose_output / "hand_calibrated"
    print(
        f"Applying fixed D405-to-hand extrinsic calibration: {hand_calibration}",
        flush=True,
    )
    calibration_code = run_command(
        [
            sys.executable,
            str(hand_calibrator),
            "--input",
            str(pose_output),
            "--config",
            str(hand_calibration),
            "--output-dir",
            str(hand_output),
        ]
    )
    if calibration_code != 0 or not (hand_output / "trajectory.csv").exists():
        print(
            "The camera trace was saved, but camera-to-hand calibration failed.",
            file=sys.stderr,
        )
        return calibration_code or 2, pose_output

    if stopped_early:
        hand_overview_title = "D405 Hand-Calibrated Partial 6-DoF Path Trace"
        hand_animation_title = "D405 Hand-Calibrated Partial 6-DoF Motion Replay"
    elif loop_accepted:
        hand_overview_title = "D405 Hand-Calibrated 6-DoF Path - Loop Corrected"
        hand_animation_title = "D405 Hand-Calibrated 6-DoF Replay - Loop Corrected"
    else:
        hand_overview_title = "D405 Hand-Calibrated 6-DoF Path Trace"
        hand_animation_title = "D405 Hand-Calibrated 6-DoF Motion Replay"

    print("Creating the calibrated hand-frame HTML files...", flush=True)
    hand_overview_code = run_command(
        [
            sys.executable,
            str(trajectory_overview),
            "--input",
            str(hand_output),
            "--title",
            hand_overview_title,
        ]
    )
    hand_animation_code = run_command(
        [
            sys.executable,
            str(trajectory_animation),
            "--input",
            str(hand_output),
            "--stride",
            "1",
            "--axis-scale",
            "0.03",
            "--frame-ms",
            "17",
            "--playback-hz",
            "60",
            "--axis-label-prefix",
            "hand",
            "--title",
            hand_animation_title,
        ]
    )
    if hand_overview_code != 0 or hand_animation_code != 0:
        print(
            "The calibrated hand trajectory was saved, but one or more hand HTML generators failed.",
            file=sys.stderr,
        )
        return hand_overview_code or hand_animation_code, hand_output

    hand_overview_html = hand_output / "trajectory_overview.html"
    hand_animation_html = hand_output / "trajectory_3d_animation.html"
    print("", flush=True)
    print(f"Motion-test capture: {session_path}", flush=True)
    print(f"Raw camera 6-DoF trajectory: {pose_output}", flush=True)
    print(f"Raw camera overview: {camera_overview_html}", flush=True)
    print(f"Raw camera animation: {camera_animation_html}", flush=True)
    print(f"Calibrated hand 6-DoF trajectory: {hand_output}", flush=True)
    print(f"Calibrated hand overview: {hand_overview_html}", flush=True)
    print(f"Calibrated hand animation: {hand_animation_html}", flush=True)
    return 0, hand_output


def main() -> int:
    args = parse_args()
    repo_root = args.repo_root.resolve()
    os.chdir(repo_root)
    if args.existing_session is not None:
        session_path = args.existing_session.resolve()
        result, _ = process_session(repo_root, session_path)
        return result
    if not args.device:
        raise SystemExit("--device is required unless --existing-session is used.")

    calibration_path = (
        repo_root / "wrist_camera" / "calibration" / "d405_to_hand_extrinsic.json"
    )
    calibration = json.loads(calibration_path.read_text(encoding="utf-8"))
    rotation = calibration["rotation"]
    print(
        "Loaded provisional D405-to-hand calibration: "
        f"roll X={rotation['roll_x_deg']} deg, "
        f"pitch Y={rotation['pitch_y_deg']} deg, "
        f"yaw Z={rotation['yaw_z_deg']} deg.",
        flush=True,
    )

    session_name = args.session_name or datetime.now().strftime(
        "d405_motion_capture_%Y%m%d_%H%M%S"
    )
    recordings_root = repo_root / "wrist_camera" / "recordings"
    session_path = recordings_root / session_name

    record_args = [
        "--device",
        args.device,
        "--width",
        str(args.width),
        "--height",
        str(args.height),
        "--fps",
        str(args.fps),
        "--duration-s",
        str(args.duration_s),
        "--frames",
        "2147483647",
        "--output-root",
        str(recordings_root),
        "--session-name",
        session_name,
        "--preview-every",
        "3",
        "--live-hand-trace",
        "--live-odom-width",
        "320",
        "--live-odom-height",
        "240",
        "--live-max-depth-m",
        "1.0",
        "--hand-extrinsic",
        str(
            repo_root
            / "wrist_camera"
            / "calibration"
            / "d405_to_hand_extrinsic.json"
        ),
        "--diagnostics",
        "--video-queue-size",
        "480",
        "--depth-queue-size",
        "128",
        "--depth-writer-threads",
        "8",
        "--task",
        "user-ended 6DoF hand motion recording",
    ]
    if args.live_iphone_orientation_json is not None:
        record_args.extend(
            [
                "--live-iphone-orientation-json",
                str(args.live_iphone_orientation_json),
            ]
        )
    if not args.no_preview:
        record_args.append("--preview")

    print(f"Starting recording: {session_name}", flush=True)
    print(
        "To finish early, press q while the preview is selected, or close the preview. Ctrl+C is also safe; press it only once, then wait for HTML generation.",
        flush=True,
    )
    recording_code = record_raw_session.main(record_args)
    if recording_code != 0:
        print(f"The D405 recorder returned exit code {recording_code}.", file=sys.stderr)
        return recording_code

    result, _ = process_session(repo_root, session_path)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
