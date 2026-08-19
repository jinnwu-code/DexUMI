"""Probe a Paxini PX-6AX GEN3 sensor through the serial converter board.

This script is based on the command frames in the advisor-provided Paxini
package, especially the single-sensor USB serial example. It is intentionally
small and conservative: send known commands, validate response framing/LRC, and
save raw frames for later decoding.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print(
        "Missing dependency: pyserial. Update the environment with:\n"
        "  conda env update -f environment.yml",
        file=sys.stderr,
    )
    raise SystemExit(2)


COMMANDS = {
    "calibrate": {
        "frame": "55 AA 0A 00 01 00 79 03 00 00 00 01 00 01 78",
        "expected_len": 0,
        "description": "sensor recalibration / zeroing",
    },
    "resultant": {
        "frame": "55 AA 09 00 01 00 FB F0 03 00 00 03 00 06",
        "expected_len": 3,
        "description": "3-byte resultant force payload",
    },
    "distributed": {
        "frame": "55 AA 09 00 01 00 FB 0E 04 00 00 E7 00 03",
        "expected_len": 231,
        "description": "distributed force payload, expected 77 x 3-byte values",
    },
}

RESPONSE_HEAD = bytes.fromhex("AA55")
DEFAULT_BAUD = 921600


@dataclass
class ParsedResponse:
    command: str
    rx_hex: str
    ok_head: bool
    complete: bool
    lrc_valid: bool | None
    data_hex: str
    data_len: int
    expected_len: int
    decoded_i24_preview: list[int]
    error: str = ""


def lrc(data: bytes) -> int:
    value = 0
    for byte in data:
        value = (value + byte) & 0xFF
    return ((~value) + 1) & 0xFF


def decode_int24_le_triplets(data: bytes, limit: int = 12) -> list[int]:
    values: list[int] = []
    usable = min(len(data) - (len(data) % 3), limit * 3)
    for index in range(0, usable, 3):
        raw = data[index] | (data[index + 1] << 8) | (data[index + 2] << 16)
        if raw & 0x800000:
            raw -= 0x1000000
        values.append(raw)
    return values


def compact_hex(value: str) -> str:
    return "".join(value.split()).upper()


def list_ports() -> None:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return

    for port in ports:
        print_console(f"{port.device}: {port.description}")


def print_console(text: str) -> None:
    encoding = sys.stdout.encoding or "utf-8"
    safe = text.encode(encoding, errors="replace").decode(encoding, errors="replace")
    print(safe)


def read_response(ser: serial.Serial, timeout_s: float) -> bytes:
    start = time.monotonic()
    response = bytearray()

    while time.monotonic() - start < timeout_s:
        waiting = ser.in_waiting
        if waiting:
            response.extend(ser.read(waiting))
            start = time.monotonic()
        time.sleep(0.001)

    return bytes(response)


def parse_response(command: str, response: bytes) -> ParsedResponse:
    expected_len = int(COMMANDS[command]["expected_len"])
    rx_hex = response.hex().upper()

    if not response:
        return ParsedResponse(
            command=command,
            rx_hex="",
            ok_head=False,
            complete=False,
            lrc_valid=None,
            data_hex="",
            data_len=0,
            expected_len=expected_len,
            decoded_i24_preview=[],
            error="no response",
        )

    if len(response) < 5:
        return ParsedResponse(
            command=command,
            rx_hex=rx_hex,
            ok_head=response.startswith(RESPONSE_HEAD),
            complete=False,
            lrc_valid=None,
            data_hex="",
            data_len=0,
            expected_len=expected_len,
            decoded_i24_preview=[],
            error="response too short",
        )

    ok_head = response[:2] == RESPONSE_HEAD
    declared_len = int.from_bytes(response[2:4], byteorder="little")
    lrc_pos = 4 + declared_len
    complete = lrc_pos < len(response)
    lrc_valid: bool | None = None

    if complete:
        lrc_valid = lrc(response[:lrc_pos]) == response[lrc_pos]

    # Vendor single-sensor example extracts payload from offset 13.
    data_start = 13
    data_end = min(data_start + expected_len, len(response))
    payload = response[data_start:data_end] if expected_len else b""

    error = ""
    if not ok_head:
        error = f"bad response head: {response[:2].hex().upper()}"
    elif not complete:
        error = f"incomplete response: declared_len={declared_len}, rx_len={len(response)}"
    elif lrc_valid is False:
        error = "LRC check failed"
    elif expected_len and len(payload) != expected_len:
        error = f"payload length mismatch: expected={expected_len}, got={len(payload)}"

    return ParsedResponse(
        command=command,
        rx_hex=rx_hex,
        ok_head=ok_head,
        complete=complete,
        lrc_valid=lrc_valid,
        data_hex=payload.hex().upper(),
        data_len=len(payload),
        expected_len=expected_len,
        decoded_i24_preview=decode_int24_le_triplets(payload),
        error=error,
    )


def open_serial(port: str, baud: int) -> serial.Serial:
    return serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0,
        write_timeout=0.5,
        inter_byte_timeout=0.001,
        xonxoff=False,
        rtscts=False,
    )


def run_command(ser: serial.Serial, command: str, timeout_s: float) -> ParsedResponse:
    frame = bytes.fromhex(compact_hex(str(COMMANDS[command]["frame"])))
    ser.reset_input_buffer()
    ser.write(frame)
    ser.flush()
    time.sleep(0.2)
    response = read_response(ser, timeout_s)
    return parse_response(command, response)


def print_result(parsed: ParsedResponse) -> None:
    status = "OK" if not parsed.error else "CHECK"
    lrc_text = "n/a" if parsed.lrc_valid is None else str(parsed.lrc_valid)
    print_console(
        f"{status} {parsed.command}: "
        f"rx={len(bytes.fromhex(parsed.rx_hex)) if parsed.rx_hex else 0} bytes, "
        f"payload={parsed.data_len}/{parsed.expected_len}, "
        f"head={parsed.ok_head}, complete={parsed.complete}, lrc={lrc_text}"
    )
    if parsed.decoded_i24_preview:
        print_console(f"  int24 preview: {parsed.decoded_i24_preview}")
    if parsed.error:
        print_console(f"  note: {parsed.error}")


def write_jsonl(path: Path, record: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def selected_commands(args: argparse.Namespace) -> list[str]:
    if args.command:
        return args.command
    return ["calibrate", "resultant", "distributed"]


def run_probe(args: argparse.Namespace) -> int:
    log_path = Path(args.log)
    print_console(f"Opening {args.port} at {args.baud} baud.")
    print_console(f"Logging raw frames to {log_path}")

    with open_serial(args.port, args.baud) as ser:
        for repeat_index in range(args.repeat):
            for command in selected_commands(args):
                parsed = run_command(ser, command, args.timeout)
                print_result(parsed)
                write_jsonl(
                    log_path,
                    {
                        "wall_time_utc": datetime.now(timezone.utc).isoformat(),
                        "monotonic_s": time.monotonic(),
                        "repeat_index": repeat_index,
                        "command": command,
                        "description": COMMANDS[command]["description"],
                        "tx_hex": compact_hex(str(COMMANDS[command]["frame"])),
                        "rx_hex": parsed.rx_hex,
                        "ok_head": parsed.ok_head,
                        "complete": parsed.complete,
                        "lrc_valid": parsed.lrc_valid,
                        "data_hex": parsed.data_hex,
                        "data_len": parsed.data_len,
                        "expected_len": parsed.expected_len,
                        "decoded_i24_preview": parsed.decoded_i24_preview,
                        "error": parsed.error,
                    },
                )
                time.sleep(args.interval)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Probe Paxini PX-6AX GEN3 serial communication board.",
    )
    parser.add_argument("--list", action="store_true", help="List available serial ports and exit.")
    parser.add_argument("--port", help="Serial port, for example COM18.")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate.")
    parser.add_argument("--timeout", type=float, default=1.5, help="Response timeout in seconds.")
    parser.add_argument("--repeat", type=int, default=1, help="Number of command cycles to run.")
    parser.add_argument("--interval", type=float, default=0.1, help="Delay between commands in seconds.")
    parser.add_argument(
        "--command",
        action="append",
        choices=sorted(COMMANDS),
        help="Command to run. Can be repeated. Default: calibrate, resultant, distributed.",
    )
    parser.add_argument(
        "--log",
        default="tactile_sensor/logs/paxini_serial_probe.jsonl",
        help="JSONL log path for raw TX/RX frames.",
    )
    return parser


def main(argv: Iterable[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list:
        list_ports()
        return 0

    if not args.port:
        parser.error("--port is required unless --list is used")

    return run_probe(args)


if __name__ == "__main__":
    raise SystemExit(main())
