#!/usr/bin/env python3
"""Save the KF node's published state to CSV, so its output can be analysed.

    save_node_output.py --seconds 120 --out /path/to/state.csv

Columns: stamp_s, age_s, x, y, vx, vy, yaw_rate.
"""
from __future__ import annotations

import argparse
import csv
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--state-topic", default="/x2_root_state/odometry")
    args = ap.parse_args()

    rclpy.init()
    node = Node("node_output_saver")
    rows: list[tuple] = []
    t0 = time.monotonic()

    def on_state(msg: Odometry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rows.append((round(stamp, 6), round(time.monotonic() - t0, 6),
                     msg.pose.pose.position.x, msg.pose.pose.position.y,
                     msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                     msg.twist.twist.angular.z))

    node.create_subscription(Odometry, args.state_topic, on_state, 10)
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)

    with open(args.out, "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["stamp_s", "arrival_s", "x", "y", "vx", "vy", "yaw_rate"])
        writer.writerows(rows)
    print(f"wrote {len(rows)} samples to {args.out}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
