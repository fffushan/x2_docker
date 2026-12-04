#!/usr/bin/env python3
"""Independent witness: subscribe to the same sensor topics as the controller and report only
gaps > 20 ms, with a wall-clock timestamp.  Cheap on purpose: one callback body per message,
no formatting, no locks.  If the witness shows no gap while the controller reports a 100 ms
receive stall, the fault is inside the controller process (scheduling), not the publisher."""
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from aimdk_msgs.msg import JointStateArray
from sensor_msgs.msg import Imu

DIR = os.environ.get("X2_PROBE_DIR", "/tmp")

TOPICS = [
    ("/aima/hal/joint/arm/state", JointStateArray),
    ("/aima/hal/joint/head/state", JointStateArray),
    ("/aima/hal/joint/leg/state", JointStateArray),
    ("/aima/hal/joint/waist/state", JointStateArray),
    ("/aima/hal/imu/torso/state", Imu),
]
GAP_MS = 20.0
SUMMARY_S = 5.0


class Witness(Node):
    def __init__(self, out):
        super().__init__("x2_witness")
        self.out = out
        self.last = {}
        self.worst = {n: 0.0 for n, _ in TOPICS}
        self.last_stamp = {}
        self.quat = None
        self._last_msg = None
        self.count = {n: 0 for n, _ in TOPICS}
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for name, typ in TOPICS:
            self.create_subscription(typ, name, lambda m, n=name: self.on_msg(
                n, m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec, m), qos)
        self.create_timer(SUMMARY_S, self.summary)

    def tilt(self):
        q = self.quat
        if q is None:
            return None
        w, x, y, z = q
        # angle between the body z axis and world z
        up_z = 1.0 - 2.0 * (x * x + y * y)
        import math
        up_z = max(-1.0, min(1.0, up_z))
        return math.degrees(math.acos(up_z))

    def on_msg(self, name, stamp_ns, msg=None):
        self._last_msg = msg
        now = time.monotonic()
        prev = self.last.get(name)
        self.last[name] = now
        self.count[name] += 1
        # Header-stamp tracking separates "the publisher stopped" from "we were late":
        # a late callback that still receives a batch of messages with closely spaced
        # stamps proves the publisher kept stamping through the hole.
        if name.endswith("/imu/torso/state"):
            m = self._last_msg
            if m is not None:
                o = m.orientation
                self.quat = (o.w, o.x, o.y, o.z)
        pstamp = self.last_stamp.get(name)
        if stamp_ns:
            self.last_stamp[name] = stamp_ns
        if prev is not None:
            gap_ms = (now - prev) * 1000.0
            if gap_ms > self.worst[name]:
                self.worst[name] = gap_ms
            if gap_ms > GAP_MS:
                self.out.write("%.3f GAP %s %.1f ms\n" % (time.time(), name, gap_ms))
            if pstamp and stamp_ns and gap_ms > GAP_MS:
                self.out.write("%.3f STAMPGAP %s %.1f ms\n" %
                          (time.time(), name, (stamp_ns - pstamp) / 1e6))

    def summary(self):
        parts = ["%s n=%d worst=%.1fms" % ("/".join(n.split("/")[-3:-1]), self.count[n], self.worst[n])
                 for n, _ in TOPICS]
        t = self.tilt()
        if t is not None:
            parts.append("tilt=%.1fdeg" % t)
        self.out.write("%.3f SUM %s\n" % (time.time(), " | ".join(parts)))


def main():
    rclpy.init()
    with open(os.path.join(DIR, "wit.log"), "w", buffering=1) as out:
        node = Witness(out)
        out.write("%.3f START witness\n" % time.time())
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, Exception):
            pass
        out.write("%.3f END witness\n" % time.time())


if __name__ == "__main__":
    main()
