#!/usr/bin/env python3
"""Check the Jinn DexUMI Python dependency stack."""

from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

from project_runtime import configure_matplotlib_cache


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--include-camera",
        action="store_true",
        help="Also import camera/SLAM dependencies: cv2, pyrealsense2, open3d.",
    )
    parser.add_argument(
        "--matplotlib-smoke",
        action="store_true",
        help="Render a tiny Matplotlib PNG into the temp directory.",
    )
    return parser.parse_args()


def check_core() -> None:
    import numpy as np
    import pandas as pd
    import serial

    print(f"python: {sys.version.split()[0]} ({sys.executable})")
    print(f"numpy: {np.__version__}")
    print(f"pandas: {pd.__version__}")
    print(f"pyserial: {serial.VERSION}")

    inv = np.linalg.inv(np.eye(3))
    if inv.shape != (3, 3):
        raise RuntimeError("Unexpected NumPy linalg result shape.")
    print("numpy linalg: OK")


def check_matplotlib(smoke: bool) -> None:
    cache_dir = configure_matplotlib_cache()
    import matplotlib

    print(f"matplotlib: {matplotlib.__version__}")
    print(f"MPLCONFIGDIR: {cache_dir}")

    if smoke:
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        output_path = Path(tempfile.gettempdir()) / "jinn_dexumi_matplotlib_smoke.png"
        plt.plot([0, 1, 2], [0, 1, 0])
        plt.title("Jinn DexUMI Matplotlib Smoke Test")
        plt.savefig(output_path)
        plt.close()
        print(f"matplotlib render: OK ({output_path})")


def check_camera() -> None:
    import cv2
    import open3d as o3d
    import pyrealsense2 as rs

    print(f"opencv: {cv2.__version__}")
    print(f"open3d: {o3d.__version__}")
    print(f"pyrealsense2: {getattr(rs, '__version__', 'import OK')}")


def main() -> int:
    args = parse_args()
    check_core()
    check_matplotlib(args.matplotlib_smoke)
    if args.include_camera:
        check_camera()
    print("Dependency check: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
