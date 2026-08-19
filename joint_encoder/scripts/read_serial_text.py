#!/usr/bin/env python3
"""Read plain text from a serial port and show timeout status."""

from __future__ import annotations

import argparse
import time
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Read plain serial text.")
    parser.add_argument("--port", required=True, help="Serial port, for example COM7.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate.")
    parser.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="Serial read timeout in seconds.",
    )
    parser.add_argument(
        "--output",
        help="Optional text file path to save received serial lines.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    try:
        import serial
    except ImportError as exc:
        raise SystemExit(
            "pyserial is required. Install it with: python -m pip install pyserial"
        ) from exc

    print(f"Opening {args.port} at {args.baud} baud.")
    print("Press Ctrl+C to stop.")
    if args.output:
        print(f"Saving received lines to {args.output}")

    waiting_count = 0
    output_path = Path(args.output) if args.output else None
    output_file = output_path.open("a", encoding="utf-8") if output_path else None

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            time.sleep(0.2)
            ser.reset_input_buffer()

            while True:
                raw_line = ser.readline()
                if raw_line:
                    line = raw_line.decode("utf-8", errors="replace").rstrip()
                    print(line)
                    if output_file:
                        output_file.write(line + "\n")
                        output_file.flush()
                    waiting_count = 0
                    continue

                waiting_count += 1
                if waiting_count % 2 == 0:
                    print("waiting for serial data...")
    finally:
        if output_file:
            output_file.close()

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped.")
        raise SystemExit(0)
