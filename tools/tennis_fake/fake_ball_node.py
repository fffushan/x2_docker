#!/usr/bin/env python3
"""Publish a fixed tennis-ball position, so the controller's tennis family can be exercised
without a working estimator.

The controller subscribes to ``/x2/tennis/ball_camera`` (``geometry_msgs/msg/PointStamped``) with
``rclcpp::SensorDataQoS().keep_last(1)`` -- BEST_EFFORT, VOLATILE, depth 1 -- and converts the point
itself: camera -> head_pitch_link -> pelvis -> tennis_racket, then subtracts the racket's face-site
offset.  So the point below is in the **stereo camera optical** frame (+x right, +y down, +z
forward, metres).  This node does no transformation and publishes no frame guarantees beyond the
label; the controller takes the numbers as given.

Default point: the value measured during the 2026-10-27 simulator rehearsal, which put the ball
0.2336 m along the plate normal -- i.e. resting on the strings -- while the robot held the carry
pose.  It is a constant, so the ball's PLATE-frame position moves as the arm moves: the policy will
see a ball that slides around the racket even when the robot is still.  That is inherent to a fixed
camera-frame point, and it is fine for checking the pipeline and the action scale.  It is not a
physics-consistent ball.

Usage (on the robot):
    source /opt/ros/humble/setup.bash
    python3 fake_ball_node.py                       # fixed point, 20 Hz, until Ctrl-C
    python3 fake_ball_node.py --x 0.16 --y -0.11 --z 0.38
    python3 fake_ball_node.py --rate 50 --once      # one message then exit

Do not set RMW_IMPLEMENTATION: the robot has only Fast DDS installed, and the controller runs on it.
"""

from __future__ import annotations

import argparse
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# Measured 2026-10-27: reproduces the ball resting on the plate at the carry pose.
MEASURED_CAMERA_POINT = (0.161050, -0.111354, 0.376291)
FRAME_ID = "ken_stereo_left_rectified_optical"


class FakeBall(Node):
  def __init__(self, args: argparse.Namespace) -> None:
    super().__init__("tennis_fake_ball")
    # Must match the controller's SensorDataQoS().keep_last(1), or the subscription never matches.
    qos = QoSProfile(
      depth=1,
      history=HistoryPolicy.KEEP_LAST,
      reliability=ReliabilityPolicy.BEST_EFFORT,
      durability=DurabilityPolicy.VOLATILE,
    )
    self._pub = self.create_publisher(PointStamped, args.topic, qos)
    self._point = (args.x, args.y, args.z)
    self._frame = args.frame
    self._period = 1.0 / args.rate
    self._sent = 0
    self._once = args.once
    self._log_every = max(1, int(args.rate))  # one line per second

  def tick(self) -> bool:
    msg = PointStamped()
    # Wall-clock now: the controller rejects a stamp that is not strictly newer than the last one,
    # and never checks the age, so a steadily advancing stamp is all that is required.
    now = self.get_clock().now().to_msg()
    msg.header.stamp = now
    msg.header.frame_id = self._frame
    msg.point.x, msg.point.y, msg.point.z = self._point
    self._pub.publish(msg)
    self._sent += 1
    if self._sent == 1:
      self.get_logger().info(
        f"publishing {self._point} in {self._frame} on {self._pub.topic_name} at {1.0/self._period:.1f} Hz"
      )
    elif self._sent % self._log_every == 0:
      self.get_logger().info(f"sent {self._sent} messages")
    return not self._once


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--topic", default="/x2/tennis/ball_camera")
  ap.add_argument("--frame", default=FRAME_ID)
  ap.add_argument("--x", type=float, default=MEASURED_CAMERA_POINT[0])
  ap.add_argument("--y", type=float, default=MEASURED_CAMERA_POINT[1])
  ap.add_argument("--z", type=float, default=MEASURED_CAMERA_POINT[2])
  ap.add_argument("--rate", type=float, default=20.0, help="publish rate in Hz (perception runs ~19)")
  ap.add_argument("--once", action="store_true", help="publish one message and exit")
  args = ap.parse_args()

  rclpy.init()
  node = FakeBall(args)
  stop = False

  def _stop(*_):
    nonlocal stop
    stop = True

  signal.signal(signal.SIGINT, _stop)
  signal.signal(signal.SIGTERM, _stop)
  try:
    while not stop:
      if not node.tick():
        break
      time.sleep(1.0 / args.rate)
  finally:
    node.get_logger().info(f"stopped after {node._sent} messages")
    node.destroy_node()
    rclpy.shutdown()
  return 0


if __name__ == "__main__":
  sys.exit(main())
