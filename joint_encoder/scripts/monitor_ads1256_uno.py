"""Monitor the Arduino Uno ADS1256 SPI diagnostic sketch.

Example:
    python joint_encoder\\scripts\\monitor_ads1256_uno.py --port COM3
"""

from __future__ import annotations

import argparse
import re
import sys
import time

try:
    import serial
except ImportError as exc:
    raise SystemExit(
        "pyserial is not installed. Install it with: pip install pyserial"
    ) from exc


HEX_FIELD_RE = re.compile(r"\b(M[01]_(?:STATUS|MUX|ADCON|DRATE))=0x([0-9A-Fa-f]{2})")
ADS_FIELD_RE = re.compile(r"\b(STATUS|MUX|ADCON|DRATE)=0x([0-9A-Fa-f]{2})")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read and lightly interpret ADS1256 Arduino Uno diagnostic output."
    )
    parser.add_argument("--port", required=True, help="Arduino Uno serial port, for example COM15")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--timeout", type=float, default=1.0, help="Serial read timeout in seconds")
    parser.add_argument(
        "--raw-only",
        action="store_true",
        help="Only print raw serial lines; do not add interpretation hints.",
    )
    return parser.parse_args()


def classify_registers(line: str) -> str | None:
    fields = {name: int(value, 16) for name, value in HEX_FIELD_RE.findall(line)}
    fields.update({name: int(value, 16) for name, value in ADS_FIELD_RE.findall(line)})
    if not fields:
        return None

    notes: list[str] = []

    labels = ("ADS",) if "STATUS" in fields else ("M1", "M0")

    for label in labels:
        if label == "ADS":
            values = [fields.get(name) for name in ("STATUS", "MUX", "ADCON", "DRATE")]
        else:
            values = [fields.get(f"{label}_{name}") for name in ("STATUS", "MUX", "ADCON", "DRATE")]
        known = [value for value in values if value is not None]
        if len(known) != 4:
            continue
        if all(value == 0x00 for value in known):
            notes.append(f"{label}: all 0x00, MISO may be held low or ADS is not answering")
        elif all(value == 0xFF for value in known):
            notes.append(f"{label}: all 0xFF, MISO may be floating/high or CS/MISO is open")
        elif known[0] in (0x30, 0x31, 0x32, 0x33):
            notes.append(f"{label}: STATUS looks plausible")
        else:
            notes.append(f"{label}: nonzero response, check whether values stay stable")

    if "DRDY=0" in line:
        notes.append("DRDY low means the ADC is producing data-ready pulses")
    elif "DRDY=1" in line:
        notes.append("DRDY high at sample instant is normal if it pulses low between prints")

    return " | ".join(notes) if notes else None


def main() -> int:
    args = parse_args()

    print(f"Opening {args.port} at {args.baud} baud.")
    print("Press Ctrl+C to stop.")
    print("Expected good sign: stable STATUS/MUX/ADCON/DRATE values that are not all 00 or FF.")

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            time.sleep(2.0)
            ser.reset_input_buffer()

            while True:
                data = ser.readline()
                if not data:
                    print("waiting for serial data...")
                    continue

                line = data.decode(errors="replace").strip()
                if not line:
                    continue

                print(line)
                if not args.raw_only:
                    note = classify_registers(line)
                    if note:
                        print(f"  -> {note}")

    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except serial.SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        print("Close Arduino IDE Serial Monitor or any other program using the same COM port.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
