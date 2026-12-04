#!/usr/bin/env python3
"""Count messages on the joint command topics, both QoS dialects. Read-only."""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

TOPICS = [f"/aima/hal/joint/{g}/command" for g in ("arm", "head", "leg", "waist")]
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0

profiles = {
  "best_effort": QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST, depth=1),
  "reliable": QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1),
  "volatile+te": QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST, depth=1,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL),
}

rclpy.init()
node = rclpy.create_node("command_quiet_probe")
try:
  from aimdk_msgs.msg import JointCommandArray
except Exception as exc:
  print(f"cannot import aimdk_msgs: {exc}")
  raise SystemExit(1)

counts = {}
for topic in TOPICS:
  for name, qos in profiles.items():
    key = (topic, name)
    counts[key] = 0
    node.create_subscription(
      JointCommandArray, topic,
      lambda msg, k=key: counts.__setitem__(k, counts[k] + 1), qos)

time.sleep(DURATION)

print(f"messages in {DURATION:.0f}s per topic and QoS dialect")
for topic in TOPICS:
  row = "  ".join(f"{name}={counts[(topic, name)]}" for name in profiles)
  print(f"  {topic:34s} {row}")

node.destroy_node()
rclpy.shutdown()
