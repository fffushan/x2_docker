#!/usr/bin/env python3
"""Emit a fake UWB pose for the simulator lane, from the simulator's own ground truth.

Purpose: give the root-state estimator (`root_state_kf_node.py`) something to consume in
simulation, so its error against ground truth can be measured.  A recorded bag has no root
truth, so this is the only way to answer "is the velocity estimate any good".

What it does, once per second:

  p_sensor = p_root_world + Rz(psi_true) . R(q_chest) . lever      (then add noise)

The sign matters.  The estimator's measurement model is
`z = p_pelvis + Rz(psi) . R(q_chest) . lever`, so the emulated sensor must *add* the offset to
the true root position.  Subtracting it instead makes the filter converge to
`root - 2 * offset`, a ~0.36 m error, while its own residual and NIS still look healthy.
Compare against ground truth, not against the residual.

`lever` and the chest attitude are the estimator's own measurement model, so the published
value is exactly what that model expects.  Consequence to state plainly: this tests the
filter's noise handling, its frame-offset behaviour and its velocity output.  It does **not**
test lever-arm or kinematic mismatch between the estimator's model and the real robot.

Design choices that matter:

* `psi_true` defaults to a nonzero frame yaw.  Publishing in the simulator's world frame
  would make the estimator's frame offset trivially zero and delete the hardest state.  Put
  the sensor frame somewhere else, and record the truth so the offset error is measurable.
* Noise is applied in the **sensor** frame, per axis, with the two levels measured from the
  real device in gyro-confirmed still windows (sigma 0.021 m x, 0.053 m y).  The real sensor
  is anisotropic, so one scalar would be a lie.
* Publish QoS is RELIABLE + TRANSIENT_LOCAL, which is what the estimator's subscription
  accepts (best_effort + transient_local).  A volatile publisher is silently incompatible.
* Stamps are taken at publish time.  The node drops `stamp > arrival`, samples older than
  `--max-latency` (0.1 s default) and non-increasing stamps.
* The clean value and the noise realisation are published and logged, so estimator error can
  be separated from injected noise.

Simulator only.  Refuses to run on a Jetson unless `--allow-non-sim` is given.

Usage:
  python3 sim_fake_uwb.py --frame-yaw-deg 30 --sigma-x 0.021 --sigma-y 0.053 \
      --log-csv /tmp/fake_uwb.csv
"""
import argparse
import csv
import math
import os
import random
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import Imu

BEST_EFFORT = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
# What root_state_kf_node.py accepts for /aima/hal/sensor/uwb/pose.
UWB_OUT = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rot_from_quat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class FakeUwb(Node):
    def __init__(self, args):
        super().__init__("x2_sim_fake_uwb")
        self.args = args
        self.rng = random.Random(args.seed)
        self.np_rng = np.random.default_rng(args.seed)
        self.lever = np.array(args.lever, dtype=float)
        self.psi = math.radians(args.frame_yaw_deg)
        self.bias = np.array([args.bias_x, args.bias_y], dtype=float)

        self.root_p = None
        self.chest_q = None
        self.odom_count = 0
        self.chest_count = 0
        self.published = 0
        self.skipped = 0

        self.create_subscription(Odometry, args.odom_topic, self.on_odom, BEST_EFFORT)
        self.create_subscription(Imu, args.chest_topic, self.on_chest, BEST_EFFORT)
        self.pub = self.create_publisher(Odometry, args.topic, UWB_OUT)
        self.pub_truth = self.create_publisher(Odometry, args.truth_topic, UWB_OUT)

        self.csv = None
        self.csv_writer = None
        if args.log_csv:
            self.csv = open(args.log_csv, "w", newline="")
            self.csv_writer = csv.writer(self.csv)
            self.csv_writer.writerow(["t_wall", "t_node", "root_x", "root_y", "clean_x", "clean_y",
                                      "noise_x", "noise_y", "pub_x", "pub_y"])
        self.next_publish = time.monotonic() + 1.0
        self.create_timer(0.02, self.tick)
        self.get_logger().info(
            f"fake UWB: odom={args.odom_topic} chest={args.chest_topic} -> {args.topic}; "
            f"1 Hz, sigma=({args.sigma_x}, {args.sigma_y}) m, psi_true="
            f"{args.frame_yaw_deg:.2f} deg, lever={self.lever.tolist()}, seed={args.seed}")
        self.get_logger().info(f"clean values on {args.truth_topic}; csv={args.log_csv}")

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.root_p = np.array([p.x, p.y, p.z])
        self.odom_count += 1

    def on_chest(self, msg):
        q = msg.orientation
        self.chest_q = (q.x, q.y, q.z, q.w)
        self.chest_count += 1

    def tick(self):
        now = time.monotonic()
        if now < self.next_publish:
            return
        dt = 1.0 + self.rng.uniform(-self.args.rate_jitter_low, self.args.rate_jitter_high)
        self.next_publish = now + dt
        if self.root_p is None or self.chest_q is None:
            self.skipped += 1
            if self.skipped <= 3 or self.skipped % 30 == 0:
                self.get_logger().warn(
                    f"skipping a sample: odom={self.odom_count} chest={self.chest_count} "
                    f"(need one of each before the first publish)")
            return

        # The sensor frame sits at a yaw offset from the world frame, so the estimator must
        # estimate that offset rather than being handed a zero.
        r_chest = rot_from_quat(*self.chest_q)
        offset_body = r_chest @ self.lever
        offset_world = np.array([
            math.cos(self.psi) * offset_body[0] - math.sin(self.psi) * offset_body[1],
            math.sin(self.psi) * offset_body[0] + math.cos(self.psi) * offset_body[1],
            offset_body[2],
        ])
        clean = self.root_p + offset_world
        noise = np.array([self.np_rng.normal(0.0, self.args.sigma_x),
                          self.np_rng.normal(0.0, self.args.sigma_y)])
        published = clean[:2] + noise + self.bias

        stamp = self.get_clock().now().to_msg()
        for target, xy in ((self.pub, published), (self.pub_truth, clean[:2])):
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = self.args.frame_id
            msg.child_frame_id = self.args.child_frame_id
            msg.pose.pose.position.x = float(xy[0])
            msg.pose.pose.position.y = float(xy[1])
            msg.pose.pose.position.z = 0.0
            target.publish(msg)

        self.published += 1
        if self.csv_writer is not None:
            self.csv_writer.writerow([time.time(), stamp.sec + stamp.nanosec * 1e-9,
                                      self.root_p[0], self.root_p[1], clean[0], clean[1],
                                      noise[0], noise[1], published[0], published[1]])
            self.csv.flush()
        if self.published <= 3 or self.published % 20 == 0:
            self.get_logger().info(
                f"published {self.published}: root=({self.root_p[0]:.3f}, {self.root_p[1]:.3f}) "
                f"clean=({clean[0]:.3f}, {clean[1]:.3f}) noise=({noise[0]:+.4f}, {noise[1]:+.4f})")

    def shutdown(self):
        if self.csv is not None:
            self.csv.close()
        self.get_logger().info(
            f"stopping: published {self.published}, skipped {self.skipped}, "
            f"odom samples {self.odom_count}, chest samples {self.chest_count}")


def main():
    ap = argparse.ArgumentParser(description="Fake UWB pose from simulator ground truth")
    ap.add_argument("--odom-topic", default="/aima/hal/odom/state")
    ap.add_argument("--chest-topic", default="/aima/hal/imu/chest/state")
    ap.add_argument("--topic", default="/aima/hal/sensor/uwb/pose")
    ap.add_argument("--truth-topic", default="/x2_sim/uwb_truth")
    ap.add_argument("--frame-id", default="world_uwb")
    ap.add_argument("--child-frame-id", default="torso_link")
    ap.add_argument("--lever", type=float, nargs=3, default=(-0.16, 0.08, 0.45),
                    help="root to sensor offset in the body frame; the estimator's own default")
    ap.add_argument("--frame-yaw-deg", type=float, default=30.0,
                    help="yaw of the sensor frame relative to the simulator world; the estimator's "
                         "psi should converge to this.  Zero would delete the hardest state")
    ap.add_argument("--sigma-x", type=float, default=0.021, help="m, sensor x, measured")
    ap.add_argument("--sigma-y", type=float, default=0.053, help="m, sensor y, measured")
    ap.add_argument("--bias-x", type=float, default=0.0, help="m, static offset, default none")
    ap.add_argument("--bias-y", type=float, default=0.0)
    ap.add_argument("--rate-jitter-low", type=float, default=0.05,
                    help="s, interval is 1 - low .. 1 + high, matching the measured intervals")
    ap.add_argument("--rate-jitter-high", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=20261014)
    ap.add_argument("--log-csv", default="")
    ap.add_argument("--allow-non-sim", action="store_true",
                    help="bypass the Jetson guard; the real sensor exists there")
    args = ap.parse_args()

    if os.path.exists("/etc/nv_tegra_release") and not args.allow_non_sim:
        print("refusing to run: this looks like a Jetson, where the real UWB exists. "
              "Use --allow-non-sim only for a deliberate offline test.", file=sys.stderr)
        return 2

    rclpy.init()
    node = FakeUwb(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
