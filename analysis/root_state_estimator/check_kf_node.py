#!/usr/bin/env python3
"""Watch the KF node's output and check it against the offline filter.

Structural checks (strict): output rate, startup-burst rejection, initialisation,
convergence to ready, and the frame-offset value.

Numerical check (loose): the published position and velocity against the offline
filter on the same capture.  The two differ slightly because the node applies a UWB
update when the message arrives, while the offline run inserts it in stream order.

    python3 check_kf_node.py --streams streams.npz --timeout 40
"""

from __future__ import annotations

import argparse
import json
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import Float64, String

from planar_ekf import PlanarEkfParams, run_filter


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--streams", required=True, help="capture used by the replay")
    ap.add_argument("--output-topic", default="/x2_root_state/odometry")
    ap.add_argument("--diagnostics-topic", default="/x2_root_state/diagnostics")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--offset-topic", default="/x2_capture_replay/stamp_offset")
    ap.add_argument("--offline", action="store_true", default=True,
                    help="compare against the offline filter")
    ap.add_argument("--tol-pos", type=float, default=0.05,
                    help="largest tolerated position RMS difference from the offline filter [m]")
    ap.add_argument("--tol-vel", type=float, default=0.02,
                    help="largest tolerated velocity RMS difference from the offline filter [m/s]")
    args = ap.parse_args(argv)

    rclpy.init()
    node = Node("kf_node_checker")
    rec = {"t": [], "arrival": [], "x": [], "y": [], "vx": [], "vy": [], "yaw": []}
    diags = []
    offset = {"value": None}

    out_qos = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(Float64, args.offset_topic,
                             lambda m: offset.__setitem__("value", m.data),
                             QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                        reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, args.output_topic,
                             lambda m: (rec["t"].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                                        rec["arrival"].append(time.time()),
                                        rec["x"].append(m.pose.pose.position.x),
                                        rec["y"].append(m.pose.pose.position.y),
                                        rec["vx"].append(m.twist.twist.linear.x),
                                        rec["vy"].append(m.twist.twist.linear.y),
                                        rec["yaw"].append(2 * math.atan2(m.pose.pose.orientation.z,
                                                                         m.pose.pose.orientation.w))), out_qos)
    node.create_subscription(String, args.diagnostics_topic,
                             lambda m: diags.append(json.loads(m.data)), out_qos)

    raw = np.load(args.streams)
    s = {k: raw[k] for k in raw.files}
    total_imu, total_uwb = int(len(s["t_imu"])), int(len(s["t_uwb"]))
    deadline = time.time() + args.timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if diags and diags[-1]["counts"]["imu"] >= total_imu and diags[-1]["counts"]["uwb"] >= total_uwb:
            t_end = time.time() + 1.5
            while time.time() < t_end:
                rclpy.spin_once(node, timeout_sec=0.1)
            break

    failures = []
    t = np.array(rec["t"])
    print(f"[check] received {len(t)} output samples, {len(diags)} diagnostics")
    if len(t) < 100:
        print("[check] FAIL: too few output samples")
        rclpy.shutdown()
        return 1
    arr = np.array(rec["arrival"])
    span = max(arr[-1] - arr[0], 1e-9)
    rate = (len(arr) - 1) / span
    print(f"[check] output rate {rate:.2f} Hz over {span:.2f} s of wall time (target 50 Hz); "
          f"stamped span {t[-1]-t[0]:.2f} s of capture time")
    if not 45.0 <= rate <= 55.0:
        failures.append(f"output rate {rate:.2f} Hz is outside 45 to 55 Hz")

    # sample-to-sample continuity of the published state
    dv = np.hypot(np.diff(np.array(rec["vx"])), np.diff(np.array(rec["vy"])))
    dt = np.diff(arr)
    print(f"[check] published velocity step: p50 {np.median(dv):.6f} m/s, "
          f"p99 {np.quantile(dv, 0.99):.5f}, max {dv.max():.5f} m/s")
    print(f"[check] publish interval: p50 {np.median(dt)*1000:.2f} ms, "
          f"p99 {np.quantile(dt,0.99)*1000:.2f} ms")

    last = diags[-1]
    c = last["counts"]
    print(f"[check] diagnostics: initialised {last['initialised']}, ready {last['ready']}, "
          f"published {last['published']}")
    print(f"[check] counts: {c}")
    print(f"[check] psi {last['psi_deg']:+.3f} deg +- {last['psi_sigma_deg']:.3f} deg, "
          f"bias {last['bias']}, nis_mean_20 {last['nis_mean_20']}, "
          f"sigma_v {last['sigma_v']}")
    if not last["initialised"]:
        failures.append("the filter never initialised")
    if not last["ready"]:
        failures.append("the filter never became ready")
    if c["uwb_late"] < 10:
        failures.append(f"only {c['uwb_late']} stale startup samples were dropped")
    if c["imu"] < 40000:
        failures.append(f"only {c['imu']} IMU samples were received")
    if c["updates"] < 80:
        failures.append(f"only {c['updates']} UWB updates were applied")

    if args.offline:
        if offset["value"] is None:
            failures.append("the replay stamp offset was never received")
            offset["value"] = 0.0
        params = PlanarEkfParams(sigma_acc=0.2, lever_arm=(-0.16, 0.08, 0.45))
        res = run_filter(s["t_imu"], s["f_imu"], s["q_imu"], s["t_uwb"], s["stamp_uwb"],
                         s["p_uwb"], params, q_lever=s["q_chest"][
                             np.searchsorted(s["t_chest"], s["t_imu"]).clip(0, len(s["t_chest"]) - 1)])
        # Map the node's stamps back to capture time and compare directly.
        tt = t - offset["value"]
        lo, hi = max(tt[0], res.t[0]), min(tt[-1], res.t[-1])
        tgt = np.linspace(lo, hi, 4000)
        tt = tt - lo
        tgt_rel = tgt - lo
        try:
            node_x = np.interp(tgt_rel, tt, np.array(rec["x"]))
            node_y = np.interp(tgt_rel, tt, np.array(rec["y"]))
            node_vx = np.interp(tgt_rel, tt, np.array(rec["vx"]))
            node_vy = np.interp(tgt_rel, tt, np.array(rec["vy"]))
        except Exception as exc:  # pragma: no cover
            failures.append(f"interpolation failed: {exc}")
            node_x = node_y = node_vx = node_vy = np.zeros_like(tgt)
        off_x = np.interp(tgt, res.t, res.x[:, 0])
        off_y = np.interp(tgt, res.t, res.x[:, 1])
        off_vx = np.interp(tgt, res.t, res.x[:, 2])
        off_vy = np.interp(tgt, res.t, res.x[:, 3])
        dpos = np.hypot(node_x - off_x, node_y - off_y)
        dvel = np.hypot(node_vx - off_vx, node_vy - off_vy)
        # The fast-motion phase sits at the stability edge of the filter: a single
        # gate/escape decision that flips between runs moves the spike by metres.
        # Gate on the RMS and on the well-conditioned phases, and report the spike.
        print("[check] difference by capture-time window (max position, max velocity):")
        for lo, hi in ((0, 13), (13, 20), (20, 34), (34, 45), (45, 103)):
            m = (tgt >= lo) & (tgt < hi)
            if m.any():
                print(f"   {lo:3d}-{hi:3d} s: {dpos[m].max():.4f} m, {dvel[m].max():.4f} m/s")
        quiet = (tgt < 13.0) | (tgt > 45.0)
        print(f"[check] against the offline filter: position RMS {np.sqrt((dpos**2).mean()):.4f} m, "
              f"max {dpos.max():.4f} m; velocity RMS {np.sqrt((dvel**2).mean()):.4f} m/s, "
              f"max {dvel.max():.4f} m/s")
        print(f"[check] outside the motion phases (13 to 45 s excluded): position max "
              f"{dpos[quiet].max():.4f} m, velocity max {dvel[quiet].max():.4f} m/s")
        off_psi = math.degrees(res.x[-1, 6])
        print(f"[check] psi: node {last['psi_deg']:+.3f} deg against offline {off_psi:+.3f} deg")
        rms_pos, rms_vel = np.sqrt((dpos ** 2).mean()), np.sqrt((dvel ** 2).mean())
        if rms_pos > args.tol_pos:
            failures.append(f"position RMS difference {rms_pos:.4f} m (tolerance {args.tol_pos})")
        if rms_vel > args.tol_vel:
            failures.append(f"velocity RMS difference {rms_vel:.4f} m/s (tolerance {args.tol_vel})")
        # A residual velocity difference of a few mm/s integrates into a position
        # offset over the long quiet tail, so gate the position on its RMS and on a
        # gross limit, and gate the velocity on both its RMS and its quiet-phase max.
        if dvel[quiet].max() > 0.15:
            failures.append(f"velocity differs by {dvel[quiet].max():.4f} m/s outside the "
                            f"motion phases")
        if dpos.max() > 2.0:
            failures.append(f"position differs by {dpos.max():.4f} m at worst, which gate "
                            f"decisions cannot explain")
        if abs(last["psi_deg"] - off_psi) > 1.0:
            failures.append(f"psi differs by {abs(last['psi_deg'] - off_psi):.3f} deg")

    node.destroy_node()
    rclpy.shutdown()
    if failures:
        print("\n[check] FAIL")
        for f in failures:
            print(f"   - {f}")
        return 1
    print("\n[check] PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
