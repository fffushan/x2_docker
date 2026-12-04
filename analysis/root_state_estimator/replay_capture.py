#!/usr/bin/env python3
"""Replay an extracted capture onto ROS topics, to test the KF node without the robot.

The recorded header stamps are shifted so that the first IMU sample lands at "now",
which keeps the relative timing exact and makes the node's latency rule behave as it
does on the robot: the stale startup burst is older than its arrival by about 10 s.

    python3 replay_capture.py --streams streams.npz --speed 5
"""

from __future__ import annotations

import argparse
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def stamp_msg(seconds: float):
    from builtin_interfaces.msg import Time
    t = Time()
    t.sec = int(np.floor(seconds))
    t.nanosec = int(round((seconds - t.sec) * 1e9))
    if t.nanosec >= 1_000_000_000:
        t.sec += 1
        t.nanosec -= 1_000_000_000
    return t


class Replayer(Node):
    def __init__(self, args, streams):
        super().__init__("x2_capture_replay")
        self.args = args
        self.s = streams
        best_effort = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        uwb_qos = QoSProfile(depth=20, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_imu = self.create_publisher(Imu, args.imu_topic, best_effort)
        self.pub_chest = None
        if args.lever_attitude_topic and len(streams.get("q_chest", [])):
            self.pub_chest = self.create_publisher(Imu, args.lever_attitude_topic, best_effort)
        self.pub_uwb = self.create_publisher(Odometry, args.uwb_topic, uwb_qos)
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_offset = self.create_publisher(Float64, args.offset_topic, latched)
        self.sent = {"imu": 0, "chest": 0, "uwb": 0}

    def run(self) -> None:
        s = self.s
        t_imu, t_ch = s["t_imu"], s.get("t_chest")
        offset = time.time() + self.args.lead_in
        events = [(float(t), "imu", i) for i, t in enumerate(t_imu)]
        # Chest IMU samples are published together with the pelvis IMU sample, so
        # they must not appear as separate events.
        events += [(float(t), "uwb", i) for i, t in enumerate(s["t_uwb"])]
        events.sort()
        # index the chest stream by nearest pelvis-IMU sample so both use one clock
        chest_of_imu = None
        if t_ch is not None and len(t_ch):
            chest_of_imu = np.searchsorted(t_ch, t_imu).clip(0, len(t_ch) - 1)
        start = time.time() + self.args.lead_in
        m = Float64()
        m.data = float(offset)
        self.pub_offset.publish(m)
        for rel, kind, i in events:
            due = start + rel / self.args.speed
            delay = due - time.time()
            if delay > 0:
                time.sleep(delay)
            if self.sent["imu"] % 500 == 0:
                m = Float64()
                m.data = float(offset)
                self.pub_offset.publish(m)
            if kind == "imu":
                m = Imu()
                m.header.stamp = stamp_msg(offset + float(t_imu[i]))
                m.header.frame_id = "base_link"
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(
                    float, s["f_imu"][i])
                w = s["w_imu"][i] if "w_imu" in s else (0.0, 0.0, 0.0)
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, w)
                q = s["q_imu"][i]
                m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = map(float, q)
                self.pub_imu.publish(m)
                self.sent["imu"] += 1
                if self.pub_chest is not None:
                    j = int(chest_of_imu[i])
                    c = Imu()
                    c.header.stamp = stamp_msg(offset + float(t_ch[j]))
                    c.header.frame_id = "torso_link"
                    c.linear_acceleration.x, c.linear_acceleration.y, c.linear_acceleration.z = map(
                        float, s["f_chest"][j])
                    qc = s["q_chest"][j]
                    c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = map(float, qc)
                    self.pub_chest.publish(c)
                    self.sent["chest"] += 1
            else:
                m = Odometry()
                m.header.stamp = stamp_msg(offset + float(s["stamp_uwb"][i]))
                m.header.frame_id = "world_uwb"
                m.child_frame_id = "torso_link"
                m.pose.pose.position.x = float(s["p_uwb"][i][0])
                m.pose.pose.position.y = float(s["p_uwb"][i][1])
                # position.z carries yaw in degrees, exactly as the robot sends it
                m.pose.pose.position.z = float(s["yaw_deg_uwb"][i])
                m.pose.pose.orientation.w = 1.0
                self.pub_uwb.publish(m)
                self.sent["uwb"] += 1
        print(f"[replay] sent {self.sent} at speed {self.args.speed}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--streams", required=True)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--imu-topic", default="/aima/hal/imu/torso/state")
    ap.add_argument("--lever-attitude-topic", default="/aima/hal/imu/chest/state")
    ap.add_argument("--uwb-topic", default="/aima/hal/sensor/uwb/pose")
    ap.add_argument("--lead-in", type=float, default=1.5, help="delay before the first sample [s]")
    ap.add_argument("--offset-topic", default="/x2_capture_replay/stamp_offset")
    args = ap.parse_args(argv)
    raw = np.load(args.streams)
    streams = {k: raw[k] for k in raw.files}
    rclpy.init()
    node = Replayer(args, streams)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
