#!/usr/bin/env python3
"""hal_static_stream.py — a frozen HAL state stream for controller parity runs.

Publishes the HAL topics a controller consumes — the four joint-state groups, the torso
and chest IMUs, and odometry — carrying ONE constant state, at the rates the simulator
uses. A controller driven by this stream sees the same sensor values for the whole run, so
its observation is a function of its own motion frame alone. That is what makes an exact
controller-vs-controller comparison possible with no replay timing jitter: two controllers
are run one after another against the same frozen state and compared frame by frame
(analysis/tools/compare_obs_parity.py; sim2sim unification Stage S3).

The state is what a static test can exercise: joint positions/velocities, the IMU
orientation and gyro, and a fixed odometry pose. Rate-of-change terms that only exist
while the robot moves (for example the odom-derived base_lin_vel) are deliberately not
exercised — no deployed tracking export uses them.

Usage (inside the x2-humble container, with ~/ws sourced):

  python3 analysis/tools/hal_static_stream.py --duration 20 \
      --joint-pos "left_knee_joint=0.3,right_knee_joint=0.3" \
      --joint-vel "*=0.05" --quat 0.99144 0.13053 0.0 0.0 --gyro 0.05 -0.03 0.02

`name=value` pairs; the name `*` sets every joint that has no explicit value. Every field
defaults to 0 / identity, so a bare invocation publishes the neutral pose.
"""
import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from aimdk_msgs.msg import JointState, JointStateArray, MessageHeader
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

# Joint names per HAL group, in robot_model.h (include/x2_rl_deploy_controller/robot_model.h)
# order. The controllers match joints by name, so the order inside a group only has to be
# stable.
JOINT_GROUPS = {
    "leg": [
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
        "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
        "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
        "right_ankle_pitch_joint", "right_ankle_roll_joint",
    ],
    "waist": ["waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"],
    "arm": [
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    ],
    "head": ["head_pitch_joint", "head_yaw_joint"],
}

JOINT_TOPICS = {group: "/aima/hal/joint/%s/state" % group for group in JOINT_GROUPS}


def parse_pairs(text, what):
    """`name=value[,name=value...]`; `*` is the wildcard default."""
    out = {}
    if not text:
        return out
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        if "=" not in item:
            sys.exit("error: %s entry %r is not name=value" % (what, item))
        name, value = item.split("=", 1)
        out[name.strip()] = float(value)
    return out


def value_for(pairs, name):
    if name in pairs:
        return pairs[name]
    return pairs.get("*", 0.0)


class StaticStream(Node):
    def __init__(self, args):
        super().__init__("hal_static_stream")
        self.args = args
        self.joint_pos = parse_pairs(args.joint_pos, "--joint-pos")
        self.joint_vel = parse_pairs(args.joint_vel, "--joint-vel")

        # --joint-names prints what this stream will publish and exits (handled in main): the
        # controller has to know exactly which joints are covered, and a silent typo would look
        # like a missing joint at the controller instead of a broken test.
        unknown = sorted((set(self.joint_pos) | set(self.joint_vel)) - {"*"})
        known = {name for names in JOINT_GROUPS.values() for name in names}
        for name in unknown:
            if name not in known:
                sys.exit("error: --joint-* names an unknown joint: %s" % name)

        self.joint_pubs = {group: self.create_publisher(JointStateArray, topic, qos_profile_sensor_data)
                           for group, topic in JOINT_TOPICS.items()}
        self.torso_imu_pub = self.create_publisher(Imu, "/aima/hal/imu/torso/state", qos_profile_sensor_data)
        self.chest_imu_pub = self.create_publisher(Imu, "/aima/hal/imu/chest/state", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/aima/hal/odom/state", qos_profile_sensor_data)

        period = 1.0 / args.rate_hz
        self.create_timer(period, self.publish_joints)
        self.create_timer(period, self.publish_imus)
        self.create_timer(period, self.publish_odom)

        self.warned = False
        self.get_logger().info(
            "frozen HAL stream: %d joints at %.0f Hz, quat=(%.4f, %.4f, %.4f, %.4f), gyro=(%.4f, %.4f, %.4f)"
            % (sum(len(v) for v in JOINT_GROUPS.values()), args.rate_hz, *args.quat, *args.gyro))

    def publish_joints(self):
        header = MessageHeader()
        header.stamp = self.get_clock().now().to_msg()
        for group, names in JOINT_GROUPS.items():
            msg = JointStateArray()
            msg.header = header
            for name in names:
                joint = JointState()
                joint.name = name
                joint.position = value_for(self.joint_pos, name)
                joint.velocity = value_for(self.joint_vel, name)
                joint.effort = 0.0
                msg.joints.append(joint)
            self.joint_pubs[group].publish(msg)

    def _imu(self, gyro_scale=1.0):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "torso_link"
        msg.orientation.w = self.args.quat[0]
        msg.orientation.x = self.args.quat[1]
        msg.orientation.y = self.args.quat[2]
        msg.orientation.z = self.args.quat[3]
        msg.angular_velocity.x = self.args.gyro[0] * gyro_scale
        msg.angular_velocity.y = self.args.gyro[1] * gyro_scale
        msg.angular_velocity.z = self.args.gyro[2] * gyro_scale
        return msg

    def publish_imus(self):
        self.torso_imu_pub.publish(self._imu())
        self.chest_imu_pub.publish(self._imu())

    def publish_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "pelvis"
        msg.pose.pose.position.x = self.args.odom_pos[0]
        msg.pose.pose.position.y = self.args.odom_pos[1]
        msg.pose.pose.position.z = self.args.odom_pos[2]
        msg.pose.pose.orientation.w = self.args.quat[0]
        msg.pose.pose.orientation.x = self.args.quat[1]
        msg.pose.pose.orientation.y = self.args.quat[2]
        msg.pose.pose.orientation.z = self.args.quat[3]
        self.odom_pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joint-pos", default="", help="name=value pairs; '*' is the default for unnamed joints")
    ap.add_argument("--joint-vel", default="", help="name=value pairs; '*' is the default for unnamed joints")
    ap.add_argument("--quat", type=float, nargs=4, default=[1.0, 0.0, 0.0, 0.0], metavar=("W", "X", "Y", "Z"),
                    help="IMU / odometry orientation (default identity)")
    ap.add_argument("--gyro", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                    help="torso and chest IMU angular velocity (rad/s)")
    ap.add_argument("--odom-pos", type=float, nargs=3, default=[0.0, 0.0, 0.674], metavar=("X", "Y", "Z"),
                    help="fixed odometry position (default the harness standing height)")
    ap.add_argument("--rate-hz", type=float, default=200.0, help="publish rate for every topic (default 200)")
    ap.add_argument("--duration", type=float, default=30.0, help="seconds to publish, then exit")
    ap.add_argument("--list-joints", action="store_true", help="print the joint set this stream publishes and exit")
    args = ap.parse_args()

    norm = math.sqrt(sum(v * v for v in args.quat))
    if norm <= 0.0:
        sys.exit("error: --quat must be a non-zero quaternion")
    args.quat = [v / norm for v in args.quat]

    if args.list_joints:
        for group, names in JOINT_GROUPS.items():
            for name in names:
                print("%s %s" % (group, name))
        return 0

    rclpy.init()
    node = StaticStream(args)
    deadline = node.get_clock().now().nanoseconds + int(args.duration * 1e9)
    try:
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
            except Exception:
                break  # the context went away (shutdown raced the deadline)
    except KeyboardInterrupt:
        pass
    node.get_logger().info("frozen HAL stream done after %.1f s" % args.duration)
    try:
        node.destroy_node()
    except Exception:
        pass
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
