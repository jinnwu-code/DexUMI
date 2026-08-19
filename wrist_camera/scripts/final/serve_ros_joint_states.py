#!/usr/bin/env python3
"""Expose the latest ROS JointState through a read-only JSON-lines TCP API."""

from __future__ import annotations

import argparse
import json
import socketserver
import threading
import time
from typing import Any

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5016)
    return parser.parse_args()


class JointStateSnapshotNode(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("dexumi_joint_state_snapshot")
        self.lock = threading.Lock()
        self.latest: dict[str, Any] = {
            "ready": False,
            "names": [],
            "positions": [],
            "velocities": [],
            "receive_time_monotonic": 0.0,
            "ros_timestamp_s": 0.0,
        }
        self.subscription = self.create_subscription(JointState, topic, self._on_joint_state, 10)
        self.get_logger().info(f"Listening for actual joint feedback on {topic}")

    def _on_joint_state(self, msg: JointState) -> None:
        count = min(len(msg.name), len(msg.position))
        if count == 0:
            return
        velocity_by_name = {
            str(msg.name[index]): float(msg.velocity[index])
            for index in range(min(len(msg.name), len(msg.velocity)))
        }
        names = [str(name) for name in msg.name[:count]]
        with self.lock:
            self.latest = {
                "ready": True,
                "names": names,
                "positions": [float(value) for value in msg.position[:count]],
                "velocities": [velocity_by_name.get(name, 0.0) for name in names],
                "receive_time_monotonic": time.monotonic(),
                "ros_timestamp_s": float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
            }

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.latest)


class JointStateHandler(socketserver.StreamRequestHandler):
    node: JointStateSnapshotNode

    def handle(self) -> None:
        for line in self.rfile:
            try:
                payload = json.loads(line.decode("utf-8"))
                cmd = str(payload.get("cmd", "latest")).strip().lower()
                response = (
                    {"ok": True, "latest": self.node.snapshot()}
                    if cmd == "latest"
                    else {"ok": False, "error": f"unknown command: {cmd}"}
                )
            except Exception as exc:
                response = {"ok": False, "error": str(exc)}
            self.wfile.write((json.dumps(response, separators=(",", ":")) + "\n").encode("utf-8"))


def make_server(host: str, port: int, node: JointStateSnapshotNode):
    class Handler(JointStateHandler):
        pass

    class ReusableThreadingTCPServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True

    Handler.node = node
    server = ReusableThreadingTCPServer((host, port), Handler)
    server.daemon_threads = True
    return server


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = JointStateSnapshotNode(args.joint_state_topic)
    server = make_server(args.host, args.port, node)
    server_thread = threading.Thread(target=server.serve_forever, name="joint-state-api", daemon=True)
    server_thread.start()
    node.get_logger().info(f"Serving read-only joint states on {args.host}:{args.port}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
