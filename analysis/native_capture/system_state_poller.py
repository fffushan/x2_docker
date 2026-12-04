#!/usr/bin/env python3
"""Poll the X2 system-mode services and republish them as JSON on a ROS topic.

The firmware publishes `/aima/sm/system_state` with a message type the shipped AimDK
prebuilt package does not contain, so `ros2 bag record` cannot subscribe to it. The
authoritative mode is available through the `GetSystemState`/`GetMcAction` services
instead, and this node turns those service responses into a decodable
`std_msgs/String` timeline that lands in the capture bag next to the joint data.

Published message: JSON on ``/x2_capture/system_state`` (topic configurable):

  {"t": <unix seconds, float>, "seq": <int>,
   "system_state": {...} | null, "mc_action": {...} | null,
   "error": null | "GetSystemState: timeout" | ...}

The service responses are dumped generically with
``rosidl_runtime_py.convert.message_to_ordereddict`` rather than field by field, because
the exact schema of the AimDK status messages is not documented here. The analyzer
searches the dumped dictionary for state-like fields.

This node only calls read-only services; it never publishes to a HAL topic.

Usage (on the robot, with the AimDK prebuilt environment applied):
  python3 system_state_poller.py                 # poll until interrupted
  python3 system_state_poller.py --once          # one poll, print, exit
  python3 system_state_poller.py --period 0.5 --topic /x2_capture/system_state
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from typing import Any

STATE_SRV = "/aimdk_5Fmsgs/srv/GetSystemState"
ACTION_SRV = "/aimdk_5Fmsgs/srv/GetMcAction"

# Field-name fragments that identify mode-relevant values inside a dumped message.
_MODE_KEY_HINTS = ("state", "status", "action", "mode")


def _jsonable(value: Any) -> Any:
    """Convert a dumped ROS message value into something json.dumps accepts."""
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    if isinstance(value, (bytes, bytearray)):
        return f"<{len(value)} bytes>"
    return str(value)


def _mode_fields(dumped: dict, prefix: str = "") -> dict[str, Any]:
    """Collect leaf values whose key looks mode-related, keyed by their dotted path."""
    out: dict[str, Any] = {}
    for key, value in dumped.items():
        path = f"{prefix}{key}"
        if isinstance(value, dict):
            out.update(_mode_fields(value, f"{path}."))
        elif any(h in key.lower() for h in _MODE_KEY_HINTS):
            out[path] = value
    return out


def _dump(msg: Any) -> dict:
    """Dump a ROS message to a nested dict, falling back to repr if conversion fails."""
    try:
        from rosidl_runtime_py.convert import message_to_ordereddict

        return _jsonable(message_to_ordereddict(msg))
    except Exception as exc:  # pragma: no cover - defensive, schema independent
        return {"<dump failed>": f"{type(exc).__name__}: {exc}"}


def _fill_request(request: Any) -> Any:
    """Best-effort stamp fill; zero stamps are accepted by these services too."""
    try:
        now = time.time()
        header = getattr(request, "header", None)
        inner = getattr(header, "header", None)
        if inner is not None and hasattr(inner, "stamp"):
            inner.stamp.sec = int(now)
            inner.stamp.nanosec = int((now - int(now)) * 1e9)
    except Exception:
        pass
    return request


class Poller:
    """Small sequential service poller; keeps one outstanding call per service."""

    def __init__(self, topic: str, period: float, timeout: float, marker_topic: str) -> None:
        import rclpy
        from aimdk_msgs.srv import GetMcAction, GetSystemState
        from rclpy.node import Node
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._period = period
        self._timeout = timeout
        self._seq = 0
        self._pending: dict[str, tuple[Any, float]] = {}
        self._results: dict[str, Any] = {}
        self._errors: dict[str, str] = {}

        self.node: Node = Node("x2_capture_system_state")
        self.pub = self.node.create_publisher(String, topic, 10)
        # Advertise the operator-marker topic without publishing to it. rosbag2 resolves a
        # topic's type from the graph, and `ros2 topic pub --once` blocks until a subscriber
        # matches, so a long-lived publisher here is what lets the capture record markers at
        # all before any marker has been sent.
        self.marker_pub = self.node.create_publisher(String, marker_topic, 10)
        self.state_client = self.node.create_client(GetSystemState, STATE_SRV)
        self.action_client = self.node.create_client(GetMcAction, ACTION_SRV)
        self._services = {
            "system_state": (GetSystemState, self.state_client),
            "mc_action": (GetMcAction, self.action_client),
        }
        self.node.create_timer(period, self._on_timer)

    def _start_calls(self) -> None:
        deadline = time.monotonic() + self._timeout
        for name, (_srv_type, client) in self._services.items():
            if not client.service_is_ready():
                self._errors[name] = "service not available"
                continue
            request = _fill_request(client.srv_type.Request())
            self._pending[name] = (client.call_async(request), deadline)
            self._errors.pop(name, None)

    def _collect_calls(self) -> None:
        now = time.monotonic()
        for name in list(self._pending):
            future, deadline = self._pending[name]
            if future.done():
                self._pending.pop(name)
                try:
                    self._results[name] = _dump(future.result())
                except Exception as exc:
                    self._errors[name] = f"{type(exc).__name__}: {exc}"
                    self._results.pop(name, None)
            elif now > deadline:
                self._pending.pop(name)
                future.cancel()
                self._errors[name] = "timeout"

    def _publish(self) -> dict:
        payload = {
            "t": time.time(),
            "seq": self._seq,
            "system_state": self._results.get("system_state"),
            "mc_action": self._results.get("mc_action"),
            "error": "; ".join(f"{k}: {v}" for k, v in self._errors.items()) or None,
        }
        self._seq += 1
        from std_msgs.msg import String

        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        return payload

    def _on_timer(self) -> None:
        if not self._pending:
            self._start_calls()
        self._collect_calls()
        # Publish on a settled cycle, or on the first cycle so a gap is visible.
        if not self._pending:
            self._publish()

    def summary_line(self) -> str:
        parts = []
        for name in ("system_state", "mc_action"):
            dumped = self._results.get(name)
            if isinstance(dumped, dict):
                for path, value in list(_mode_fields(dumped).items())[:4]:
                    parts.append(f"{path}={value}")
        if self._errors:
            parts.append("; ".join(f"{k}: {v}" for k, v in self._errors.items()))
        return " ".join(parts)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--topic", default="/x2_capture/system_state")
    ap.add_argument("--marker-topic", default="/x2_capture/event", help="operator-marker topic to advertise")
    ap.add_argument("--period", type=float, default=0.5, help="poll period in seconds")
    ap.add_argument("--timeout", type=float, default=1.0, help="per-call timeout in seconds")
    ap.add_argument("--once", action="store_true", help="poll once, print, and exit")
    ap.add_argument("--verbose", action="store_true", help="print every published payload")
    args = ap.parse_args()

    import rclpy

    rclpy.init()
    poller = Poller(args.topic, args.period, args.timeout, args.marker_topic)
    deadline = time.monotonic() + max(3.0, 3.0 * args.timeout)
    try:
        if args.once:
            while time.monotonic() < deadline:
                rclpy.spin_once(poller.node, timeout_sec=0.1)
                if poller._results or poller._errors:
                    break
            line = poller.summary_line()
            print(f"system state: {line if line else 'unavailable'}")
            return 0

        print(
            f"publishing {args.topic} every {args.period:.2f}s "
            f"(advertising {args.marker_topic}); Ctrl-C to stop",
            flush=True,
        )
        last_report = 0.0
        while rclpy.ok():
            rclpy.spin_once(poller.node, timeout_sec=0.05)
            if args.verbose or (time.monotonic() - last_report) > 10.0:
                last_report = time.monotonic()
                line = poller.summary_line()
                if line:
                    print(f"[{time.strftime('%H:%M:%S')}] {line}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        poller.node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
