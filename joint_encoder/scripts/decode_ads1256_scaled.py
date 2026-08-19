"""Decode ADS1256 encoder readings into calibrated 0..1000 values.

Typical workflow:

1. Build calibration from a movement log:
   python joint_encoder\\scripts\\decode_ads1256_scaled.py ^
       --calibration-log joint_encoder\\calibration\\stm32_encoder_calibration_log.txt ^
       --write-calibration joint_encoder\\calibration\\ads1256_encoder_calibration_0_1000.json

2. Decode live serial:
   python joint_encoder\\scripts\\decode_ads1256_scaled.py ^
       --calibration joint_encoder\\calibration\\ads1256_encoder_calibration_0_1000.json ^
       --port COM7 --baud 230400

Scaling rule:
  scaled = (raw - raw_min) / (raw_max - raw_min) * 1000

By default this reports CH0..CH5, matching the six encoder channels currently in use.
"""

from __future__ import annotations

import argparse
import json
import re
import time
from pathlib import Path
from statistics import median


CHANNEL_RE = re.compile(r"\bCH([0-7])_raw=(-?\d+)\b")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Decode ADS1256 CHx_raw serial text into calibrated 0..1000 encoder values."
    )
    parser.add_argument(
        "--calibration-log",
        help="Text log containing CH0_raw..CH7_raw lines. Used to build min/max calibration.",
    )
    parser.add_argument(
        "--calibration",
        help="Existing calibration JSON to use for decoding.",
    )
    parser.add_argument(
        "--write-calibration",
        help="Write calibration JSON built from --calibration-log.",
    )
    parser.add_argument(
        "--input-log",
        help="Decode an existing text log instead of opening a serial port.",
    )
    parser.add_argument("--port", help="STM32 virtual COM port, for example COM7.")
    parser.add_argument("--baud", type=int, default=230400, help="Serial baud rate.")
    parser.add_argument("--timeout", type=float, default=1.0, help="Serial timeout in seconds.")
    parser.add_argument(
        "--channels",
        default="0,1,2,3,4,5",
        help="Comma-separated channel list to decode. Default: 0,1,2,3,4,5.",
    )
    parser.add_argument(
        "--invert",
        default="",
        help="Comma-separated channels to invert, so raw max becomes 0 and raw min becomes 1000.",
    )
    parser.add_argument(
        "--no-clip",
        action="store_true",
        help="Allow scaled values below 0 or above 1000 if raw goes beyond calibration range.",
    )
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Only print calibration summary; do not decode live/input data.",
    )
    return parser.parse_args()


def parse_channel_list(text: str) -> list[int]:
    channels: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        channel = int(part)
        if channel < 0 or channel > 7:
            raise ValueError(f"Channel out of range 0..7: {channel}")
        channels.append(channel)
    return channels


def parse_raw_line(line: str) -> list[int] | None:
    values: list[int | None] = [None] * 8
    for channel, raw in CHANNEL_RE.findall(line):
        values[int(channel)] = int(raw)
    if all(value is not None for value in values):
        return [int(value) for value in values]
    return None


def load_frames_from_log(path: Path) -> list[list[int]]:
    frames: list[list[int]] = []
    for line in path.read_text(errors="replace").splitlines():
        values = parse_raw_line(line)
        if values is not None:
            frames.append(values)
    return frames


def build_calibration(frames: list[list[int]], channels: list[int]) -> dict:
    if not frames:
        raise ValueError("No valid CH0_raw..CH7_raw frames found in calibration log.")

    calibration_channels: dict[str, dict[str, float]] = {}
    for channel in channels:
        values = [frame[channel] for frame in frames]
        raw_min = min(values)
        raw_max = max(values)
        raw_span = raw_max - raw_min
        if raw_span <= 0:
            raise ValueError(f"CH{channel} has no movement span; cannot scale.")
        calibration_channels[str(channel)] = {
            "raw_min": raw_min,
            "raw_max": raw_max,
            "raw_median": median(values),
            "raw_span": raw_span,
            "scaled_min": 0,
            "scaled_max": 1000,
        }

    return {
        "description": "ADS1256 encoder raw min/max calibration for 0..1000 scaling.",
        "scale_min": 0,
        "scale_max": 1000,
        "channels": calibration_channels,
    }


def load_calibration(path: Path) -> dict:
    with path.open(encoding="utf-8") as f:
        return json.load(f)


def save_calibration(path: Path, calibration: dict) -> None:
    with path.open("w", encoding="utf-8") as f:
        json.dump(calibration, f, indent=2)
        f.write("\n")


def scale_raw(raw: int, entry: dict, invert: bool | None, clip: bool) -> int:
    raw_min = float(entry["raw_min"])
    raw_max = float(entry["raw_max"])
    span = raw_max - raw_min
    if span == 0:
        scaled = 0.0
    else:
        scaled = (float(raw) - raw_min) / span * 1000.0
    should_invert = bool(entry.get("invert", False)) if invert is None else invert
    if should_invert:
        scaled = 1000.0 - scaled
    if clip:
        scaled = max(0.0, min(1000.0, scaled))
    return int(round(scaled))


def decode_values(values: list[int], calibration: dict, channels: list[int], invert_channels: set[int], clip: bool) -> dict[int, int]:
    decoded: dict[int, int] = {}
    entries = calibration["channels"]
    for channel in channels:
        entry = entries.get(str(channel))
        if entry is None:
            raise KeyError(f"CH{channel} is missing from calibration JSON.")
        invert = channel in invert_channels if invert_channels else None
        decoded[channel] = scale_raw(values[channel], entry, invert, clip)
    return decoded


def print_calibration_summary(calibration: dict, channels: list[int]) -> None:
    print("Calibration ranges for 0..1000 scaling:")
    print()
    print("| channel | name | raw minimum maps to | raw maximum maps to | raw_span | inverted |")
    print("| --- | --- | ---: | ---: | ---: | --- |")
    for channel in channels:
        entry = calibration["channels"][str(channel)]
        inverted = bool(entry.get("invert", False))
        scaled_min = int(entry.get("scaled_min", calibration.get("scale_min", 0)))
        scaled_max = int(entry.get("scaled_max", calibration.get("scale_max", 1000)))
        raw_min_scaled = scaled_max if inverted else scaled_min
        raw_max_scaled = scaled_min if inverted else scaled_max
        print(
            f"| CH{channel} | {entry.get('name', '')} | "
            f"{int(entry['raw_min'])} -> {raw_min_scaled} | "
            f"{int(entry['raw_max'])} -> {raw_max_scaled} | "
            f"{int(entry['raw_span'])} | {inverted} |"
        )
    print()


def print_decoded_line(values: list[int], decoded: dict[int, int]) -> None:
    raw_text = " ".join(f"CH{channel}_raw={values[channel]}" for channel in decoded)
    scaled_text = " ".join(f"CH{channel}_scaled={scaled}" for channel, scaled in decoded.items())
    print(f"{scaled_text} | {raw_text}")


def decode_input_log(path: Path, calibration: dict, channels: list[int], invert_channels: set[int], clip: bool) -> None:
    for line in path.read_text(errors="replace").splitlines():
        values = parse_raw_line(line)
        if values is None:
            continue
        decoded = decode_values(values, calibration, channels, invert_channels, clip)
        print_decoded_line(values, decoded)


def decode_serial(port: str, baud: int, timeout: float, calibration: dict, channels: list[int], invert_channels: set[int], clip: bool) -> None:
    try:
        import serial
    except ImportError as exc:
        raise SystemExit("pyserial is required. Install it with: python -m pip install pyserial") from exc

    print(f"Opening {port} at {baud} baud.")
    print("Press Ctrl+C to stop.")
    waiting_count = 0
    with serial.Serial(port, baud, timeout=timeout) as ser:
        time.sleep(0.2)
        ser.reset_input_buffer()
        while True:
            raw_line = ser.readline()
            if not raw_line:
                waiting_count += 1
                if waiting_count % 2 == 0:
                    print("waiting for serial data...")
                continue

            line = raw_line.decode("utf-8", errors="replace").strip()
            values = parse_raw_line(line)
            if values is None:
                continue
            waiting_count = 0
            decoded = decode_values(values, calibration, channels, invert_channels, clip)
            print_decoded_line(values, decoded)


def main() -> int:
    args = parse_args()
    channels = parse_channel_list(args.channels)
    invert_channels = set(parse_channel_list(args.invert))

    calibration: dict | None = None
    if args.calibration_log:
        frames = load_frames_from_log(Path(args.calibration_log))
        calibration = build_calibration(frames, channels)
        if args.write_calibration:
            save_calibration(Path(args.write_calibration), calibration)
            print(f"Wrote calibration: {args.write_calibration}")

    if args.calibration:
        calibration = load_calibration(Path(args.calibration))

    if calibration is None:
        raise SystemExit("Provide --calibration-log, --calibration, or both.")

    print_calibration_summary(calibration, channels)

    if args.summary_only:
        return 0

    if args.input_log:
        decode_input_log(Path(args.input_log), calibration, channels, invert_channels, not args.no_clip)
        return 0

    if args.port:
        decode_serial(args.port, args.baud, args.timeout, calibration, channels, invert_channels, not args.no_clip)
        return 0

    if not args.write_calibration:
        print("No --input-log or --port provided; printed calibration summary only.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped.")
        raise SystemExit(0)
