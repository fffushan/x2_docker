#!/usr/bin/env python3
"""Record the odom trace (pelvis position + orientation) to CSV for analysis.

Used for the bandhook Phase 3 acceptance: compare the pelvis-z mean/σ and the xy
path between a release-via-shim run and a band-free restart run.

Usage (inside the container):
  python3 odom_trace.py --duration 60 --out /tmp/trace_shim.csv
"""
from __future__ import annotations

import argparse
import csv
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class OdomTracer(Node):
    def __init__(self) -> None:
        super().__init__("x2_odom_trace")
        self.t0 = None
        self.rows: list[tuple] = []
        self.create_subscription(Odometry, "/aima/hal/odom/state", self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, msg: Odometry) -> None:
        if self.t0 is None:
            self.t0 = time.time()
        t = time.time() - self.t0
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.rows.append((t, p.x, p.y, p.z, q.w, q.x, q.y, q.z))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--out", default="/tmp/odom_trace.csv")
    args = ap.parse_args()

    rclpy.init()
    node = OdomTracer()
    deadline = time.time() + args.duration
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "qw", "qx", "qy", "qz"])
        w.writerows(node.rows)
    print(f"wrote {len(node.rows)} odom samples to {args.out}")


if __name__ == "__main__":
    main()
