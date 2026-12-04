#!/usr/bin/env python3
"""Score the root-state estimator against simulator ground truth, from a run's bag.

The bag comes from `run_estimator_in_sim.sh`, which records:
  /aima/hal/odom/state        simulator ground truth: root pose and twist
  /aima/hal/sensor/uwb/pose   the fake UWB the estimator consumed
  /x2_sim/uwb_truth           the same value before noise
  /x2_root_state/odometry     the estimator's output, 50 Hz
  /x2_root_state/diagnostics  the estimator's own JSON diagnostics

Reported: position error, velocity error, and the frame-offset error.  The frame offset is read
as `mean(yaw_estimate - yaw_truth)`, because the estimator's published yaw is its gyro yaw plus
its frame offset, and the gyro yaw tracks the true root yaw.

Usage:
  uv run --with rosbags --with numpy python3 analyze_estimator_in_sim.py <bag dir or db3> \
      [--psi-true 30.0] [--last 30]
"""
import argparse
import glob
import json
import sqlite3
import sys

import numpy as np

from rosbags.typesys import Stores, get_typestore

ts = get_typestore(Stores.ROS2_HUMBLE)
try:
    from rosbags.serde import deserialize_cdr as _decode
except Exception:  # noqa: BLE001
    _decode = None

TRUTH = "/aima/hal/odom/state"
EST = "/x2_root_state/odometry"
UWB = "/aima/hal/sensor/uwb/pose"
CLEAN = "/x2_sim/uwb_truth"
DIAG = "/x2_root_state/diagnostics"


def decode(raw, msgtype):
    return _decode(raw, msgtype, ts) if _decode else ts.deserialize_cdr(raw, msgtype)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--psi-true", type=float, default=30.0,
                    help="the frame yaw offset the fake UWB was built with, degrees")
    ap.add_argument("--last", type=float, default=30.0,
                    help="seconds at the end treated as settled")
    ap.add_argument("--lever", type=float, nargs=3, default=(-0.16, 0.08, 0.45))
    args = ap.parse_args()

    paths = glob.glob(args.bag)
    if not paths:
        raise SystemExit(f"no bag at {args.bag}")
    db = paths[0] if paths[0].endswith(".db3") else glob.glob(f"{paths[0]}/*.db3")[0]
    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)

    def series(topic):
        row = con.execute("select t.id, t.type from topics t where t.name=?", (topic,)).fetchone()
        if not row:
            return None
        out = []
        for t, b in con.execute("select m.timestamp, m.data from messages m "
                                "where m.topic_id=? order by m.timestamp", (row[0],)):
            m = decode(bytes(b), row[1])
            p, q = m.pose.pose.position, m.pose.pose.orientation
            out.append((t * 1e-9, p.x, p.y, q.x, q.y, q.z, q.w,
                        m.twist.twist.linear.x, m.twist.twist.linear.y))
        return np.array(out)

    def yaw(a):
        return np.arctan2(2 * (a[:, 6] * a[:, 5] + a[:, 3] * a[:, 4]),
                          1 - 2 * (a[:, 4] ** 2 + a[:, 5] ** 2))

    truth, est = series(TRUTH), series(EST)
    if truth is None or est is None or len(est) < 10:
        raise SystemExit(f"missing data: truth={None if truth is None else len(truth)} "
                         f"estimate={None if est is None else len(est)}")
    print(f"bag: {db}")
    print(f"truth {len(truth)} messages at {1 / np.median(np.diff(truth[:, 0])):.0f} Hz; "
          f"estimator {len(est)} at {1 / np.median(np.diff(est[:, 0])):.1f} Hz")

    # Truth velocity in the world frame. The topic's twist is the body-frame twist (child_frame_id
    # is base_link), so rotate it by the true root yaw.
    ty_all = yaw(truth)
    vx_w = np.cos(ty_all) * truth[:, 7] - np.sin(ty_all) * truth[:, 8]
    vy_w = np.sin(ty_all) * truth[:, 7] + np.cos(ty_all) * truth[:, 8]
    speed_t = np.hypot(vx_w, vy_w)
    print(f"truth speed: median {np.median(speed_t):.5f} m/s, p95 {np.percentile(speed_t, 95):.5f} m/s")

    # Align on the estimator's own stamps, skipping the first samples while the filter starts.
    te = est[:, 0]
    sel = te > est[0, 0] + 3.0
    te = te[sel]
    est_s = est[sel]
    px = np.interp(te, truth[:, 0], truth[:, 1])
    py = np.interp(te, truth[:, 0], truth[:, 2])
    ty = np.interp(te, truth[:, 0], ty_all)
    vxt = np.interp(te, truth[:, 0], vx_w)
    vyt = np.interp(te, truth[:, 0], vy_w)

    ex, ey = est_s[:, 1] - px, est_s[:, 2] - py
    evx, evy = est_s[:, 7] - vxt, est_s[:, 8] - vyt
    e_norm = np.hypot(ex, ey)
    e_speed = np.abs(np.hypot(est_s[:, 7], est_s[:, 8]) - np.hypot(vxt, vyt))
    dyaw = np.degrees(np.angle(np.exp(1j * (yaw(est_s) - ty))))
    tail = te > (te[-1] - args.last)

    print(f"\n=== position error against truth  (n={sel.sum()}, last {args.last:.0f} s in brackets)")
    print(f"  x: mean {ex.mean():+.4f} [{ex[tail].mean():+.4f}]  sd {ex.std():.4f} [{ex[tail].std():.4f}] m")
    print(f"  y: mean {ey.mean():+.4f} [{ey[tail].mean():+.4f}]  sd {ey.std():.4f} [{ey[tail].std():.4f}] m")
    print(f"  norm: median {np.median(e_norm):.4f} [{np.median(e_norm[tail]):.4f}]  "
          f"p95 {np.percentile(e_norm, 95):.4f} m")

    print("\n=== velocity error against truth  (this is the number a bag cannot give)")
    print(f"  vx: mean {evx.mean():+.5f}  sd {evx.std():.5f} m/s   "
          f"[settled sd {evx[tail].std():.5f}]")
    print(f"  vy: mean {evy.mean():+.5f}  sd {evy.std():.5f} m/s   "
          f"[settled sd {evy[tail].std():.5f}]")
    print(f"  speed: median {np.median(e_speed):.5f}  p95 {np.percentile(e_speed, 95):.5f} m/s   "
          f"[settled median {np.median(e_speed[tail]):.5f}]")
    print(f"  report: the truth speed above is the reference; anything above it is estimator error")

    print("\n=== frame offset psi")
    psi_est = float(dyaw.mean())
    psi_err = psi_est - args.psi_true
    print(f"  mean(yaw_estimate - yaw_truth) = {psi_est:+.3f} deg  (sd {dyaw.std():.3f} deg)")
    print(f"  psi_true was {args.psi_true:+.3f} deg  ->  psi error {psi_err:+.3f} deg")
    lever_h = float(np.hypot(args.lever[0], args.lever[1]))
    predicted = lever_h * 2 * abs(np.sin(np.radians(psi_err) / 2))
    print(f"  a {abs(psi_err):.1f} deg offset error with a {lever_h:.3f} m horizontal lever arm "
          f"predicts a {predicted:.3f} m position bias; measured {np.hypot(ex.mean(), ey.mean()):.3f} m")

    fake, clean = series(UWB), series(CLEAN)
    if fake is not None and clean is not None:
        n = min(len(fake), len(clean))
        d = np.hypot(fake[:n, 1] - clean[:n, 1], fake[:n, 2] - clean[:n, 2])
        print(f"\n=== injected noise (sanity): {n} samples, |published - clean| median "
              f"{np.median(d):.4f} m, max {d.max():.4f} m")

    row = con.execute("select m.data from messages m, topics t "
                      "where m.topic_id=t.id and t.name=? order by m.timestamp desc limit 1",
                      (DIAG,)).fetchone()
    if row:
        try:
            j = json.loads(decode(bytes(row[0]), "std_msgs/msg/String").data)
        except Exception:  # noqa: BLE001
            j = {}
        print("\n=== estimator diagnostics (last message)")
        for key in ("ready", "reason", "updates", "rejected", "escapes", "yaw", "yaw_rate",
                    "residual_m", "nis_mean_20", "sigma", "position", "velocity"):
            if key in j:
                v = j[key]
                print(f"  {key}: {v if not isinstance(v, (list, dict)) else json.dumps(v)[:120]}")
        if not j:
            print("  could not parse the diagnostics payload")
    con.close()


if __name__ == "__main__":
    main()
