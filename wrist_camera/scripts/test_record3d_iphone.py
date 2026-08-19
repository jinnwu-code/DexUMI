#!/usr/bin/env python3
"""Check whether the Record3D iPhone app is visible over USB and streams pose."""

from __future__ import annotations

import argparse
import time
from multiprocessing import Event

import numpy as np
from record3d import Record3DStream


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--timeout-s", type=float, default=10.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    devices = Record3DStream.get_connected_devices()
    print(f"Record3D connected devices: {len(devices)}", flush=True)
    for index, device in enumerate(devices):
        print(
            f"  [{index}] product_id={device.product_id} udid={device.udid}",
            flush=True,
        )
    if not devices:
        print(
            "No Record3D device is visible. Unlock the iPhone, trust this computer, "
            "open Record3D, and enable/start USB streaming in the app.",
            flush=True,
        )
        return 2
    if args.device_index >= len(devices):
        raise SystemExit(f"--device-index {args.device_index} is out of range.")

    event = Event()

    def on_new_frame() -> None:
        event.set()

    def on_stream_stopped() -> None:
        print("Record3D stream stopped.", flush=True)

    session = Record3DStream()
    session.on_new_frame = on_new_frame
    session.on_stream_stopped = on_stream_stopped
    print(f"Connecting to device index {args.device_index}...", flush=True)
    session.connect(devices[args.device_index])
    time.sleep(1.0)

    received = 0
    first_pose = None
    last_pose = None
    start = time.monotonic()
    while received < args.samples and time.monotonic() - start < args.timeout_s:
        if not event.wait(timeout=1.0):
            continue
        event.clear()
        rgb = session.get_rgb_frame()
        depth = session.get_depth_frame()
        pose = session.get_camera_pose()
        if rgb is None or depth is None or pose is None:
            continue
        pose_vec = np.array(
            [pose.tx, pose.ty, pose.tz, pose.qx, pose.qy, pose.qz, pose.qw],
            dtype=float,
        )
        if first_pose is None:
            first_pose = pose_vec.copy()
        last_pose = pose_vec.copy()
        received += 1
        if received <= 5 or received == args.samples:
            print(
                "sample="
                f"{received} rgb_shape={getattr(rgb, 'shape', None)} "
                f"depth_shape={getattr(depth, 'shape', None)} "
                f"xyz=({pose.tx:+.4f}, {pose.ty:+.4f}, {pose.tz:+.4f}) "
                f"quat=({pose.qx:+.4f}, {pose.qy:+.4f}, {pose.qz:+.4f}, {pose.qw:+.4f})",
                flush=True,
            )

    elapsed = max(time.monotonic() - start, 1e-9)
    print(
        f"Received {received} samples in {elapsed:.2f} s ({received / elapsed:.2f} Hz).",
        flush=True,
    )
    if received == 0:
        return 3
    if first_pose is not None and last_pose is not None:
        delta = last_pose[:3] - first_pose[:3]
        print(
            f"Pose delta xyz over test=({delta[0]:+.4f}, {delta[1]:+.4f}, {delta[2]:+.4f}) m",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
