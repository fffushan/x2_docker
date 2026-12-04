#!/usr/bin/env python3
"""Measure the ball body's pivot offset and the floor plane, by rolling the ball.

The mocap tracks the ball body's pivot, which is not the ball's centre.  Rolling the ball makes
the pivot trace a sphere around the centre, so over a full revolution about a horizontal axis:

    min .. max of the pivot's height  ->  span = 2 * |pivot offset perpendicular to the roll axis|
    midpoint                          ->  the ball's CENTRE height, independent of the offset

With the ball rolling on the standing surface, `centre height = d_W + radius`, so the midpoint
gives the floor plane offset absolutely - no assumption about the pivot.

Two catches, both checked here: the ball must actually TURN (the quaternions prove it), and the
roll must be a full revolution, otherwise the midpoint is not the centre.

  python3 tools/ball_pivot_probe.py --out roll.csv
  python3 tools/ball_pivot_probe.py --radius 0.0335 --axis Z

Roll on the FLOOR, not on a table: the floor is the surface the fit needs.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys

import numpy as np

DEFAULT_AXIS = {"X": 0, "Y": 1, "Z": 2}


def quat_xyzw_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rotation_angle(A: np.ndarray, B: np.ndarray) -> float:
    c = (float(np.trace(A.T @ B)) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def summarise(heights, quats, radius, up):
    h = np.asarray(heights, float)
    if len(h) < 20:
        return None
    lo, hi = float(h.min()), float(h.max())
    mid = 0.5 * (lo + hi)
    # Motion measured on a decimated sequence.  Summing per-frame angles measures quaternion
    # noise, not rotation: at 100 Hz a still ball appears to spin hundreds of degrees.
    step = max(1, len(quats) // 40)
    mats = [quat_xyzw_to_matrix(q) for q in quats[::step]]
    path = sum(rotation_angle(a, b) for a, b in zip(mats, mats[1:]))
    dev_deg, dev_axis = 0.0, np.zeros(3)
    for m in mats[1:]:
        angle = rotation_angle(mats[0], m)
        if angle > dev_deg:
            dev_deg = angle
            w = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
            n = np.linalg.norm(w)
            dev_axis = w / n if n > 1e-9 else np.zeros(3)
    return {"samples": len(h), "min_m": lo, "max_m": hi, "mid_m": mid,
            "span_mm": 1000 * (hi - lo), "path_deg": math.degrees(path),
            "dev_deg": math.degrees(dev_deg), "dev_axis": dev_axis,
            "centre_m": mid, "d_world_m": mid - radius,
            "pivot_offset_mm": 500 * (hi - lo)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/optitrack/frames")
    ap.add_argument("--ball-body", default="Tennis_10MK")
    ap.add_argument("--radius", type=float, default=0.0335, help="ball radius in metres")
    ap.add_argument("--axis", choices="XYZ", default="Z", help="world vertical (default Z)")
    ap.add_argument("--out", default="roll.csv")
    args = ap.parse_args()
    up = DEFAULT_AXIS[args.axis]

    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except Exception as error:
        print(f"ROS is not available here ({error}); run this on the robot")
        return 2

    heights, quats, valid_rate, total = [], [], 0, 0

    rclpy.init()
    node = rclpy.create_node("ball_pivot_probe")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)
    handle = open(args.out, "w", newline="")
    writer = csv.writer(handle)
    writer.writerow(["x", "y", "z", "qx", "qy", "qz", "qw", "valid"])

    def cb(msg):
        nonlocal valid_rate, total
        try:
            frame = json.loads(msg.data)
        except Exception:
            return
        total += 1
        body = next((b for b in (frame.get("rigid_bodies") or [])
                     if b.get("name") == args.ball_body), None)
        if body is None:
            return
        ok = bool(body.get("tracking_valid"))
        pos = body.get("position_m") or [0, 0, 0]
        quat = body.get("orientation_xyzw") or [0, 0, 0, 1]
        writer.writerow([*pos, *quat, int(ok)])
        if not ok:
            return
        valid_rate += 1
        heights.append(float(pos[up]))
        quats.append([float(v) for v in quat])

    node.create_subscription(String, args.topic, cb, qos)
    print(f"rolling the ball on the {args.axis}-up surface; radius {1000*args.radius:.1f} mm."
          f"  Roll it at least one full turn in two different directions, then Ctrl-C.", flush=True)

    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        while rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception as error:
                if "context is not valid" in str(error) or "Destroyable" in str(error):
                    break
                raise
    except KeyboardInterrupt:
        pass
    finally:
        handle.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    s = summarise(heights, quats, args.radius, up)
    print(f"\nframes {total}, ball valid {valid_rate}")
    if s is None:
        print("too few valid ball samples to say anything; was the ball tracked?")
        return 1
    axis_tilt = math.degrees(math.acos(min(1.0, abs(float(s["dev_axis"][up])))))
    print(f"samples {s['samples']}, rotation path {s['path_deg']:.0f} deg,"
          f" furthest orientation {s['dev_deg']:.0f} deg about an axis {axis_tilt:.0f} deg from"
          f" vertical")
    print(f"pivot height: min {1000*s['min_m']:+.1f}  max {1000*s['max_m']:+.1f}"
          f"  midpoint {1000*s['mid_m']:+.1f} mm")
    print(f"floor plane offset d_W = midpoint - radius = {1000*s['d_world_m']:+.1f} mm")
    if s["span_mm"] >= 5.0:
        print(f"the pivot DOES move with orientation: offset {s['pivot_offset_mm']:.1f} mm"
              f" perpendicular to the roll axis.  Roll about a second, perpendicular axis to get"
              f" the other component.  The midpoint above stands either way.")
        if axis_tilt < 60.0:
            print("  WARNING: the rotation axis is steep, not horizontal: this was a spin, not a"
                  " roll, and the span is not the pivot offset")
    elif s["dev_deg"] >= 150.0:
        print("a full revolution with no pivot movement: the pivot is within about"
              f" {s['span_mm']/2:.1f} mm of the centre, so the midpoint is the centre height")
        print("  that is the good case: no pivot correction is needed")
    else:
        print(f"  WARNING: not enough rotation to conclude anything (furthest orientation"
              f" {s['dev_deg']:.0f} deg, a full revolution reads near 180).  Roll it, do not slide"
              f" it, through at least one full turn")
    print(f"\nwrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
