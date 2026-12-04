#!/usr/bin/env python3
"""QoS-aware live census: does each candidate topic actually deliver data?"""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

CANDIDATES = [
    "/aima/hal/sensor/uwb/pose",
    "/aima/mc/body_pose",
    "/aima/mc/locomotion/velocity",
    "/slam/localization/odometry",
    "/slam/mapping/odometry",
    "/relocalization_pose",
    "/uwb_fusion/pose",
    "/aima/mc/leg_odometry",
    "/aima/hal/joint/leg/state",
    "/aima/mc/common/state",
    "/aima/hal/imu/torso/state",
]
WINDOW = 15.0


def profiles():
    return {
        "reliable+volatile": QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                                        reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.VOLATILE),
        "best_effort+volatile": QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                                          reliability=ReliabilityPolicy.BEST_EFFORT,
                                          durability=DurabilityPolicy.VOLATILE),
        "best_effort+transient_local": QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                                                  reliability=ReliabilityPolicy.BEST_EFFORT,
                                                  durability=DurabilityPolicy.TRANSIENT_LOCAL),
    }


class Probe(Node):
    def __init__(self):
        super().__init__("topic_census_probe")
        self.counts = {}
        self.first = {}
        self.sample = {}

    def add(self, topic, cls, label, qos):
        key = (topic, label)
        self.counts[key] = 0

        def cb(msg, key=key, topic=topic):
            self.counts[key] += 1
            if key not in self.first:
                self.first[key] = time.time()
                self.sample[(topic, label)] = msg

        try:
            self.create_subscription(cls, topic, cb, qos)
        except Exception as exc:
            self.counts[key] = f"subscribe failed: {exc}"


def main():
    rclpy.init()
    node = Probe()
    p = profiles()
    for topic in CANDIDATES:
        try:
            cls = get_message(_types()[topic])
        except Exception as exc:
            print(f"{topic}\n    TYPE UNAVAILABLE: {type(exc).__name__}: {exc}")
            continue
        for label, qos in p.items():
            node.add(topic, cls, label, qos)
    t0 = time.time()
    while time.time() - t0 < WINDOW:
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f"\n=== {WINDOW:.0f} s window ===")
    for topic in CANDIDATES:
        rows = [(k[1], v) for k, v in node.counts.items() if k[0] == topic]
        if not rows:
            continue
        print(f"{topic}")
        for label, v in sorted(rows):
            n = v if isinstance(v, str) else f"{v} msgs -> {v/WINDOW:.2f} Hz"
            print(f"    {label:<30} {n}")
        for (t, label), msg in node.sample.items():
            if t == topic:
                print(f"    first sample ({label}): {str(msg)[:400]}")
                break
    node.destroy_node()
    rclpy.shutdown()


def _types():
    """One-shot topic/type discovery using a node's graph query."""
    import subprocess, json
    out = subprocess.run(["ros2", "topic", "list", "-t"], capture_output=True, text=True).stdout
    types = {}
    for line in out.splitlines():
        if " [" in line:
            name, ty = line.rsplit(" [", 1)
            types[name.strip()] = ty.rstrip("]").strip()
    return types


if __name__ == "__main__":
    main()
