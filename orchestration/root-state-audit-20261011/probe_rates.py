#!/usr/bin/env python3
import time, statistics
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from aimdk_msgs.msg import JointStateArray

WINDOW = 25.0
class P(Node):
    def __init__(self):
        super().__init__("rate_probe")
        self.stamps = {}
        self.recv = {}
        q = QoSProfile(depth=50, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Odometry, "/aima/hal/sensor/uwb/pose",
                                 lambda m: self.hit("uwb_pose", m), q)
        self.create_subscription(Imu, "/aima/hal/imu/torso/state",
                                 lambda m: self.hit("torso_imu", m), q)
        self.create_subscription(JointStateArray, "/aima/hal/joint/leg/state",
                                 lambda m: self.hit("leg_state", m), q)
    def hit(self, key, msg):
        self.recv.setdefault(key, []).append(time.time())
        st = msg.header.stamp if hasattr(msg.header, "stamp") else msg.header.header.stamp
        self.stamps.setdefault(key, []).append(st.sec + st.nanosec * 1e-9)

rclpy.init(); n = P(); t0 = time.time()
while time.time() - t0 < WINDOW: rclpy.spin_once(n, timeout_sec=0.2)
print(f"=== {WINDOW:.0f} s window, best-effort QoS ===")
for key in ("uwb_pose", "torso_imu", "leg_state"):
    if key not in n.recv: print(f"{key}: nothing"); continue
    r = n.recv[key]; s = n.stamps[key]
    dt = [b - a for a, b in zip(r, r[1:])]
    sdt = [b - a for a, b in zip(s, s[1:])]
    print(f"  {key}: {len(r)} msgs -> {len(r)/WINDOW:.2f} Hz")
    if dt:
        print(f"    arrival dt  : p50={statistics.median(dt)*1000:.1f} ms max={max(dt)*1000:.1f} ms")
        print(f"    header dt   : p50={statistics.median(sdt)*1000:.1f} ms max={max(sdt)*1000:.1f} ms")
    print(f"    header lag  : p50={statistics.median([r[i]-s[i] for i in range(len(r))])*1000:+.2f} ms "
          f"max={max(r[i]-s[i] for i in range(len(r)))*1000:+.2f} ms")
rclpy.shutdown()
