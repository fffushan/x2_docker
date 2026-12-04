#!/usr/bin/env python3
"""Minimal consumer for the watchdog test.

Subscribes to the state and to its diagnostics, prints each diagnostics line,
and leaves after --seconds.  Used by run_watchdog_test.sh.
"""
from __future__ import annotations

import argparse

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--state-topic", default="/x2_root_state/odometry")
    ap.add_argument("--diagnostics-topic", default="/x2_root_state/diagnostics")
    args = ap.parse_args()

    rclpy.init()
    node = Node("watchdog_consumer")
    seen: list[int] = []
    node.create_subscription(Odometry, args.state_topic, lambda _m: seen.append(1), 10)
    node.create_subscription(String, args.diagnostics_topic,
                             lambda m: print("DIAG " + m.data, flush=True), 10)
    import time
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"consumer leaving, odom seen={len(seen)}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
