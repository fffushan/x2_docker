#!/usr/bin/env python3
"""Read-only probe: ball topic contract and head-joint channels. Makes no command."""
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0

rclpy.init()
node = rclpy.create_node("tennis_precheck_probe")
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST, depth=1)

ball = {"n": 0, "stamps": [], "frames": set(), "last": None, "pts": []}


def on_ball(msg):
  ball["n"] += 1
  ball["stamps"].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
  ball["frames"].add(msg.header.frame_id)
  if len(ball["pts"]) < 3:
    ball["pts"].append((msg.point.x, msg.point.y, msg.point.z))


node.create_subscription(PointStamped, "/x2/tennis/ball_camera", on_ball, qos)

head = {"n": 0, "pos": {}, "err": set(), "names": None}
try:
  from aimdk_msgs.msg import JointStateArray

  def on_head(msg):
    head["n"] += 1
    for js in msg.joints:
      head["pos"].setdefault(js.name, []).append(js.position)
      head["err"].add((js.name, js.error_code))

  from rclpy.qos import DurabilityPolicy

  # The HAL publishes this topic BEST_EFFORT + TRANSIENT_LOCAL with depth 1; a
  # default (RELIABLE) subscriber is rejected by the middleware and receives nothing.
  head_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
  node.create_subscription(JointStateArray, "/aima/hal/joint/head/state", on_head, head_qos)
except Exception as exc:  # aimdk not sourced
  print(f"head probe skipped: {type(exc).__name__}: {exc}")

end = time.time() + DURATION
while time.time() < end:
  rclpy.spin_once(node, timeout_sec=0.1)

print(f"=== ball  /x2/tennis/ball_camera   {ball['n']} msgs in {DURATION:.0f}s"
      f"  = {ball['n'] / DURATION:.2f} Hz")
if ball["n"]:
  d = [(b - a) * 1e3 for a, b in zip(ball["stamps"], ball["stamps"][1:])]
  dup = sum(1 for x in d if x == 0.0)
  back = sum(1 for x in d if x < 0.0)
  print(f"    frame_id {sorted(ball['frames'])}")
  print(f"    stamp delta ms: min {min(d):.1f} mean {statistics.mean(d):.1f} "
        f"max {max(d):.1f}   duplicates {dup}  backwards {back}")
  x, y, z = ball["pts"][0]
  print(f"    first point ({x:+.4f}, {y:+.4f}, {z:+.4f}) m")

print(f"=== head  /aima/hal/joint/head/state   {head['n']} msgs")
for name, series in head["pos"].items():
  print(f"    {name:24s} n={len(series):4d} distinct={len(set(round(v, 6) for v in series)):3d}"
        f"  range {min(series):+.4f}..{max(series):+.4f}")
bad = sorted(e for e in head["err"] if e[1] != 0)
print(f"    non-zero error_code: {bad if bad else 'none'}")

node.destroy_node()
rclpy.shutdown()
