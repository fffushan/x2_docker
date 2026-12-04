#!/usr/bin/env python3
"""Record the root-state KF node's output on the robot for a bounded time.

The robot should be standing still.  At rest the frame offset is not observable,
so this test checks boundedness, smoothness, rate, and the input plumbing, not
accuracy (there is no ground truth for velocity).

    python3 run_live_test.py --duration 90 --out live-<timestamp>
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import String

OUT_QOS = QoSProfile(depth=500, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--duration", type=float, default=90.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--output-topic", default="/x2_root_state/odometry")
    ap.add_argument("--diagnostics-topic", default="/x2_root_state/diagnostics")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Node("kf_live_recorder")
    rows = []
    diags = []

    def on_odom(m: Odometry):
        rows.append((time.time(),
                     m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                     m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                     m.twist.twist.linear.x, m.twist.twist.linear.y,
                     math.degrees(2 * math.atan2(m.pose.pose.orientation.z,
                                                 m.pose.pose.orientation.w)),
                     m.twist.twist.angular.z,
                     math.sqrt(max(m.pose.covariance[0], 0.0)),
                     math.sqrt(max(m.pose.covariance[7], 0.0)),
                     math.sqrt(max(m.twist.covariance[0], 0.0)),
                     math.sqrt(max(m.twist.covariance[7], 0.0))))

    node.create_subscription(Odometry, args.output_topic, on_odom, OUT_QOS)
    node.create_subscription(String, args.diagnostics_topic,
                             lambda m: diags.append((time.time(), json.loads(m.data))), OUT_QOS)
    print(f"[live] recording {args.output_topic} for {args.duration:.0f} s -> {out}")

    start = time.time()
    while time.time() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.1)

    with (out / "odom.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["arrival", "stamp", "x", "y", "z", "vx", "vy", "yaw_deg", "wz",
                    "sigma_x", "sigma_y", "sigma_vx", "sigma_vy"])
        w.writerows(rows)
    with (out / "diagnostics.jsonl").open("w") as fh:
        for t, d in diags:
            d["_arrival"] = t
            fh.write(json.dumps(d, sort_keys=True) + "\n")

    lines = []
    if not rows:
        lines.append("FAIL: no output samples received")
    else:
        arr = np.array([r[0] for r in rows])
        arr = arr - arr[0]
        px = np.array([r[2] for r in rows])
        py = np.array([r[3] for r in rows])
        vx = np.array([r[5] for r in rows])
        vy = np.array([r[6] for r in rows])
        speed = np.hypot(vx, vy)
        dv = np.hypot(np.diff(vx), np.diff(vy))
        lines.append(f"samples {len(rows)} over {arr[-1]:.2f} s -> rate {(len(arr)-1)/arr[-1]:.2f} Hz")
        lines.append(f"publish interval: p50 {np.median(np.diff(arr))*1000:.2f} ms, "
                     f"p99 {np.quantile(np.diff(arr),0.99)*1000:.2f} ms")
        lines.append(f"standing speed: mean {speed.mean():.4f}, p50 {np.median(speed):.4f}, "
                     f"p95 {np.quantile(speed,0.95):.4f}, max {speed.max():.4f} m/s")
        lines.append(f"velocity step per 20 ms: p50 {np.median(dv):.6f}, p99 {np.quantile(dv,0.99):.5f}, "
                     f"max {dv.max():.5f} m/s")
        lines.append(f"position jitter (std): x {px.std(ddof=1)*1000:.1f} mm, y {py.std(ddof=1)*1000:.1f} mm"
                     f"; span x {px.max()-px.min():.3f} m, y {py.max()-py.min():.3f} m")
        lines.append(f"reported sigma: x p50 {np.median([r[9] for r in rows]):.4f}, "
                     f"y p50 {np.median([r[10] for r in rows]):.4f}, "
                     f"vx p50 {np.median([r[11] for r in rows]):.4f}, "
                     f"vy p50 {np.median([r[12] for r in rows]):.4f} m/s")
    if diags:
        d = diags[-1][1]
        lines.append(f"diagnostics: initialised {d['initialised']}, ready {d['ready']}, "
                     f"published {d['published']}")
        lines.append(f"counts: {json.dumps(d['counts'], sort_keys=True)}")
        lines.append(f"psi {d['psi_deg']:+.3f} deg +- {d['psi_sigma_deg']:.3f} deg, "
                     f"bias {d['bias']}, sigma_v {d['sigma_v']}, nis_mean_20 {d['nis_mean_20']}")
        lines.append(f"final state (x, y, vx, vy): {d['state']}, yaw_uwb {d['yaw_uwb_deg']:+.3f} deg")
        lines.append(f"diagnostics received: {len(diags)}")
    else:
        lines.append("FAIL: no diagnostics received")
    text = "\n".join(lines)
    print(text)
    (out / "summary.txt").write_text(text + "\n")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if rows and diags else 1


if __name__ == "__main__":
    raise SystemExit(main())
