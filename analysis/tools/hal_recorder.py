#!/usr/bin/env python3
"""Record X2 HAL topics to JSON for offline analysis (frames, conventions, names).

Subscribes to the odometry, both IMU channels and the joint groups and writes a JSON
file with one list per topic. Used to verify, against the vendor MJCF:

  * which IMU topic is mounted on the pelvis (site imu_0) and which on the torso,
  * what the odom pose refers to and whether its twist / the IMU gyro are expressed in
    the body frame or the world frame,
  * the joint naming and order of every HAL group.

Usage (inside the container):
  python3 hal_recorder.py --out /work/x2_docker/logs/hal_dump.json --duration 6
"""
from __future__ import annotations

import argparse
import json
import time

import rclpy
from aimdk_msgs.msg import JointStateArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

JOINT_GROUPS = ("leg", "waist", "arm", "head")


class Recorder(Node):
    def __init__(self) -> None:
        super().__init__("x2_hal_recorder")
        self.data: dict[str, list] = {"odom": [], "imu": {}, "joints": {}}
        for name in ("torso", "chest"):
            self.data["imu"][name] = []
            self.create_subscription(
                Imu,
                f"/aima/hal/imu/{name}/state",
                lambda msg, n=name: self._on_imu(n, msg),
                qos_profile_sensor_data,
            )
        for group in JOINT_GROUPS:
            self.data["joints"][group] = []
            self.create_subscription(
                JointStateArray,
                f"/aima/hal/joint/{group}/state",
                lambda msg, g=group: self._on_joints(g, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            Odometry, "/aima/hal/odom/state", self._on_odom, qos_profile_sensor_data
        )

    @staticmethod
    def _stamp(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        self.data["odom"].append(
            {
                "t": self._stamp(msg),
                "now": time.time(),
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,
                "p": [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z],
                "q": [
                    msg.pose.pose.orientation.w,
                    msg.pose.pose.orientation.x,
                    msg.pose.pose.orientation.y,
                    msg.pose.pose.orientation.z,
                ],
                "v": [
                    msg.twist.twist.linear.x,
                    msg.twist.twist.linear.y,
                    msg.twist.twist.linear.z,
                ],
                "w": [
                    msg.twist.twist.angular.x,
                    msg.twist.twist.angular.y,
                    msg.twist.twist.angular.z,
                ],
            }
        )

    def _on_imu(self, name: str, msg: Imu) -> None:
        self.data["imu"][name].append(
            {
                "t": self._stamp(msg),
                "frame_id": msg.header.frame_id,
                "q": [
                    msg.orientation.w,
                    msg.orientation.x,
                    msg.orientation.y,
                    msg.orientation.z,
                ],
                "w": [
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                ],
                "a": [
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z,
                ],
            }
        )

    def _on_joints(self, group: str, msg: JointStateArray) -> None:
        self.data["joints"][group].append(
            {
                "t": self._stamp(msg),
                "names": [j.name for j in msg.joints],
                "pos": [j.position for j in msg.joints],
                "vel": [j.velocity for j in msg.joints],
            }
        )


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--duration", type=float, default=6.0)
    args = ap.parse_args()

    rclpy.init()
    node = Recorder()
    t0 = time.time()
    while time.time() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    with open(args.out, "w") as fh:
        json.dump(node.data, fh)
    print(f"wrote {args.out}")
    print(f"  odom:   {len(node.data['odom'])} samples")
    for name, samples in node.data["imu"].items():
        print(f"  imu/{name}: {len(samples)} samples  frame_id={samples[0]['frame_id'] if samples else '-'}")
    for group, samples in node.data["joints"].items():
        if samples:
            print(f"  joints/{group}: {len(samples)} samples, {len(samples[0]['names'])} joints")
    if node.data["odom"]:
        o = node.data["odom"][0]
        print(f"  odom frame_id={o['frame_id']} child_frame_id={o['child_frame_id']}")


if __name__ == "__main__":
    main()
