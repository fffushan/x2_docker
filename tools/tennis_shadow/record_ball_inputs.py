#!/usr/bin/env python3
"""Record everything a ball-estimate experiment needs, and change nothing.

Streams, all recorded as they arrive with no filtering and no conversion:

  /aima/hal/joint/{arm,head,leg,waist}/state   aimdk_msgs/JointStateArray
  /aima/hal/imu/torso/state                    sensor_msgs/Imu   (pelvis orientation)
  /aima/hal/imu/chest/state                    sensor_msgs/Imu   (torso imu, informational)
  /x2/tennis/ball_camera                       geometry_msgs/PointStamped  (the estimate)
  /x2/tennis/ball_plate_truth                  geometry_msgs/PointStamped  (sim only)

Why a separate recorder: the controller's evidence stores the ball term it CONSUMED (pelvis
frame, converted at the capture stamp) and the raw message at 1 Hz.  To attribute a ball error
to a camera motion we need the raw camera-frame point at its own rate, next to the joint and
IMU samples that describe the same instant.  This script is that source and nothing else: it
never publishes, so it cannot disturb the run.

Output, one directory per run (default ``~/data/ball_probe/<UTC run id>/``):

  joints.csv      t_mono_s,t_wall_s,group,name,position,velocity,effort,error_code,
                  stamp_ns,recv_mono_s
  imu.csv         t_mono_s,t_wall_s,source,quat_w..z,ang_vel_x..z,lin_acc_x..z,
                  stamp_ns,recv_mono_s
  ball.csv        t_mono_s,t_wall_s,stamp_ns,frame_id,x,y,z,age_s
  ball_truth.csv  same columns as ball.csv, from --truth-topic, if it exists
  meta.json       topic list, host, start/end, per-stream message counts

Usage, inside the sim container or on the robot:

  python3 record_ball_inputs.py --out ~/data/ball_probe/my-run

Stop with Ctrl+C or a signal: the files are flushed and closed, and a summary is printed.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

JOINT_GROUPS = ("arm", "head", "leg", "waist")


def sensor_qos() -> QoSProfile:
    # The vendor joint and IMU streams are best-effort sensor data; the ball publisher uses the
    # same profile.  A recorder that asks for RELIABLE would be silently incompatible.
    return QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)


def stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


class Recorder(Node):
    def __init__(self, args):
        super().__init__("ball_input_recorder")
        self.args = args
        out = Path(args.out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        self.out = out
        self.counts = {
            "joints": 0, "imu": 0, "ball": 0, "ball_truth": 0,
        }
        self.per_group = {g: 0 for g in JOINT_GROUPS}
        self.started_mono = time.monotonic()
        self.started_wall = time.time()
        self._joint_file = open(out / "joints.csv", "w", buffering=1)
        self._imu_file = open(out / "imu.csv", "w", buffering=1)
        self._ball_file = open(out / "ball.csv", "w", buffering=1)
        self._truth_file = open(out / "ball_truth.csv", "w", buffering=1)
        self._joint_file.write(
            "t_mono_s,t_wall_s,group,name,position,velocity,effort,error_code,stamp_ns,recv_mono_s\n")
        self._imu_file.write(
            "t_mono_s,t_wall_s,source,quat_w,quat_x,quat_y,quat_z,"
            "ang_vel_x,ang_vel_y,ang_vel_z,lin_acc_x,lin_acc_y,lin_acc_z,stamp_ns,recv_mono_s\n")
        self._ball_file.write("t_mono_s,t_wall_s,stamp_ns,frame_id,x,y,z,age_s\n")
        self._truth_file.write("t_mono_s,t_wall_s,stamp_ns,frame_id,x,y,z,age_s\n")

        from aimdk_msgs.msg import JointStateArray  # noqa: WPS433 - ROS import, needed at runtime
        from geometry_msgs.msg import PointStamped
        from sensor_msgs.msg import Imu

        qos = sensor_qos()
        self._subs = []
        for group in JOINT_GROUPS:
            topic = f"/aima/hal/joint/{group}/state"
            self._subs.append(self.create_subscription(
                JointStateArray, topic,
                lambda msg, g=group: self.on_joints(g, msg), qos))
        for source, topic in (("torso", "/aima/hal/imu/torso/state"),
                              ("chest", "/aima/hal/imu/chest/state")):
            self._subs.append(self.create_subscription(
                Imu, topic, lambda msg, s=source: self.on_imu(s, msg), qos))
        self._subs.append(self.create_subscription(
            PointStamped, args.ball_topic, self.on_ball, qos))
        self._subs.append(self.create_subscription(
            PointStamped, args.truth_topic, self.on_truth, qos))

        self._last_report = time.monotonic()
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            "recording joints/imu/%s/%s into %s (no publishing, read-only)"
            % (args.ball_topic, args.truth_topic, self.out))

    # ---------------------------------------------------------------- callbacks ----
    def on_joints(self, group, msg):
        now_mono = time.monotonic()
        now_wall = time.time()
        st = stamp_ns(msg)
        lines = []
        for joint in msg.joints:
            lines.append("%.9f,%.9f,%s,%s,%.9g,%.9g,%.9g,%d,%d,%.9f\n" % (
                now_mono, now_wall, group, joint.name, joint.position, joint.velocity,
                joint.effort, int(joint.error_code), st, now_mono))
        self._joint_file.writelines(lines)
        self.counts["joints"] += 1
        self.per_group[group] += 1

    def on_imu(self, source, msg):
        now_mono = time.monotonic()
        o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self._imu_file.write(
            "%.9f,%.9f,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%.9f\n" % (
                now_mono, time.time(), source, o.w, o.x, o.y, o.z,
                w.x, w.y, w.z, a.x, a.y, a.z, stamp_ns(msg), now_mono))
        self.counts["imu"] += 1

    def _write_point(self, handle, msg, key):
        st = stamp_ns(msg)
        now_mono = time.monotonic()
        now_wall = time.time()
        age_s = now_wall - st * 1e-9 if st else float("nan")
        handle.write("%.9f,%.9f,%d,%s,%.9g,%.9g,%.9g,%.6f\n" % (
            now_mono, now_wall, st, msg.header.frame_id, msg.point.x, msg.point.y,
            msg.point.z, age_s))
        self.counts[key] += 1

    def on_ball(self, msg):
        self._write_point(self._ball_file, msg, "ball")

    def on_truth(self, msg):
        self._write_point(self._truth_file, msg, "ball_truth")

    # ---------------------------------------------------------------- reporting ----
    def report(self):
        elapsed = time.monotonic() - self.started_mono
        self.get_logger().info(
            "%.1f s: joints %d (%s), imu %d, ball %d, truth %d"
            % (elapsed, self.counts["joints"],
               " ".join("%s=%d" % (g, self.per_group[g]) for g in JOINT_GROUPS),
               self.counts["imu"], self.counts["ball"], self.counts["ball_truth"]))

    def close(self):
        for handle in (self._joint_file, self._imu_file, self._ball_file, self._truth_file):
            try:
                handle.flush()
                handle.close()
            except Exception:
                pass
        meta = {
            "host": os.uname().nodename,
            "started_utc": datetime.fromtimestamp(self.started_wall, timezone.utc).isoformat(),
            "duration_s": round(time.monotonic() - self.started_mono, 2),
            "counts": self.counts,
            "messages_per_group": self.per_group,
            "topics": {
                "joints": [f"/aima/hal/joint/{g}/state" for g in JOINT_GROUPS],
                "imu": ["/aima/hal/imu/torso/state", "/aima/hal/imu/chest/state"],
                "ball": self.args.ball_topic,
                "ball_truth": self.args.truth_topic,
            },
            "note": "raw subscription records; nothing is converted or filtered",
        }
        (self.out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=None,
                    help="output directory (default ~/data/ball_probe/<UTC run id>)")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after this many seconds; 0 (default) runs until Ctrl+C")
    ap.add_argument("--ball-topic", default="/x2/tennis/ball_camera")
    ap.add_argument("--truth-topic", default="/x2/tennis/ball_plate_truth")
    args = ap.parse_args()
    if args.out is None:
        rid = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        args.out = str(Path("~/data/ball_probe").expanduser() / rid)

    rclpy.init()
    recorder = Recorder(args)
    stop = {"now": False}

    def on_signal(*_):
        stop["now"] = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, on_signal)
    deadline = time.monotonic() + args.duration if args.duration > 0 else None
    try:
        while rclpy.ok() and not stop["now"]:
            rclpy.spin_once(recorder, timeout_sec=0.1)
            if deadline is not None and time.monotonic() >= deadline:
                break
    finally:
        recorder.report()
        recorder.close()
        recorder.destroy_node()
        rclpy.shutdown()
    print("wrote %s" % Path(recorder.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
