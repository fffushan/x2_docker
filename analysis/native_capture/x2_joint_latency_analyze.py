#!/usr/bin/env python3
"""Analyse an X2 latency-probe bag: dead time from command step to response onset.

Offline (no ROS): decode the AimDK joint command/state topics with `rosbags` and
measure, for every pulse in the train produced by `x2_joint_latency_probe.py`:

    dead_time = (first response onset) - (header.stamp of the stepped command)

Three onsets are reported per pulse, in increasing strictness:

  * effort  - onset of the *measured torque*.  The current loop responds far
              faster than the joint accelerates, so this is the best estimate of
              the forward transport delay and is essentially free of mechanics.
  * velocity
  * position

Run on the laptop:  uv run --with rosbags python3 x2_joint_latency_analyze.py <bag>
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import Counter  # noqa: F401  (kept for ad-hoc inspection)
from pathlib import Path

import numpy as np

MM = Path(os.environ.get(
    "X2_AIMDK_MSG_DIR",
    "/home/agiuser/projects/x2_docker/.cross-aarch64/workspace/install/share/aimdk_msgs/msg",
))


def load(bag: Path) -> dict:
  from rosbags.rosbag2 import Reader
  from rosbags.typesys import Stores, get_types_from_msg, get_typestore

  ts = get_typestore(Stores.ROS2_HUMBLE)
  for n in ("MessageHeader", "DomainErrorState", "JointState", "JointStateArray",
            "JointCommand", "JointCommandArray"):
    ts.register(get_types_from_msg((MM / f"{n}.msg").read_text(), f"aimdk_msgs/msg/{n}"))

  out: dict = {"command": {}, "state": {}}
  with Reader(str(bag)) as reader:
    for con, recv, raw in reader.messages():
      topic = con.topic
      if not topic.startswith("/aima/hal/joint/leg/"):
        continue
      msg = ts.deserialize_cdr(raw, con.msgtype)
      kind = "command" if topic.endswith("/command") else "state"
      if out[kind]:
        continue
      names = [j.name for j in msg.joints]
      stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
      out[kind] = {
        "names": names,
        "recv": [], "stamp": [],
        "position": [], "velocity": [], "effort": [],
        "stiffness": [], "damping": [],
      }
  # second pass: stream the rows (rosbags readers are single-pass per instance)
  with Reader(str(bag)) as reader:
    for con, recv, raw in reader.messages():
      topic = con.topic
      kind = "command" if topic.endswith("/command") else ("state" if topic.endswith("/state") else None)
      if kind is None or not topic.startswith("/aima/hal/joint/leg/"):
        continue
      msg = ts.deserialize_cdr(raw, con.msgtype)
      d = out[kind]
      if not d["names"]:
        continue
      d["recv"].append(recv * 1e-9)
      d["stamp"].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
      d["position"].append([j.position for j in msg.joints])
      d["velocity"].append([j.velocity for j in msg.joints])
      d["effort"].append([j.effort for j in msg.joints])
      if kind == "command":
        d["stiffness"].append([j.stiffness for j in msg.joints])
        d["damping"].append([j.damping for j in msg.joints])
  for kind in ("command", "state"):
    d = out[kind]
    if not d["names"]:
      raise SystemExit(f"error: no /aima/hal/joint/leg/{kind} messages found in {bag}")
    for k in ("recv", "stamp", "position", "velocity", "effort", "stiffness", "damping"):
      if d[k]:
        d[k] = np.asarray(d[k], dtype=np.float64)
  return out


def onset_index(t: np.ndarray, x: np.ndarray, t0: float, baseline: float,
                sigma: float, k: float, sustain: int = 2, horizon: float = 0.12) -> float | None:
  """First time after t0 where |x-baseline| exceeds k*sigma for `sustain` samples."""
  thr = max(k * sigma, 1e-9)
  idx = np.searchsorted(t, t0)
  end = np.searchsorted(t, t0 + horizon)
  run = 0
  for i in range(idx, min(end, len(t))):
    if abs(x[i] - baseline) > thr:
      run += 1
      if run >= sustain:
        return float(t[i - sustain + 1] - t0)
    else:
      run = 0
  return None


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__,
                               formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("bag", type=Path, help="capture directory or its bag/ directory")
  ap.add_argument("--joint", default="left_ankle_pitch_joint")
  ap.add_argument("--amplitude", type=float, default=0.03, help="commanded step (rad)")
  ap.add_argument("--k", type=float, default=5.0, help="onset threshold in sigma")
  ap.add_argument("--horizon-ms", type=float, default=120.0)
  ap.add_argument("--settle-ms", type=float, default=150.0,
                  help="quiet window before a step used for the baseline noise")
  ap.add_argument("--out", type=Path, default=None, help="write JSON + PNG here")
  args = ap.parse_args()

  if not (args.bag / "metadata.yaml").is_file() and (args.bag / "bag" / "metadata.yaml").is_file():
    args.bag = args.bag / "bag"
  data = load(args.bag)
  cmd, st = data["command"], data["state"]
  if args.joint not in cmd["names"] or args.joint not in st["names"]:
    raise SystemExit(f"error: {args.joint} not in leg topics: {cmd['names']}")
  jc, js = cmd["names"].index(args.joint), st["names"].index(args.joint)
  cp, ce = cmd["position"][:, jc], cmd["effort"][:, jc]
  sp, sv, se = st["position"][:, js], st["velocity"][:, js], st["effort"][:, js]

  # --- find the commanded step edges from the command signal itself ----------
  # Do NOT assume the baseline is the most common value: the hold is longer than
  # the quiet phase, so the high plateau can be the modal sample.  Use the
  # observed extremes and a midpoint threshold instead.
  lo, hi = float(np.min(cp)), float(np.max(cp))
  step = hi - lo
  mid = 0.5 * (lo + hi)
  above = cp > mid
  rising = np.where(above[1:] & ~above[:-1])[0] + 1
  falling = np.where(~above[1:] & above[:-1])[0] + 1
  print(f"[analyze] leg command rows {cp.size}, state rows {sp.size}")
  print(f"[analyze] commanded range {lo:+.4f} .. {hi:+.4f} rad (step {step:.4f}); "
        f"{len(rising)} rising / {len(falling)} falling edges")
  if abs(step - args.amplitude) > 0.5 * args.amplitude:
    print(f"[analyze] WARNING: observed step {step:.4f} differs from --amplitude "
          f"{args.amplitude:.4f}; using the observed step for reporting")
  base = lo
  if not rising.size:
    raise SystemExit("error: no commanded step edges found; is this the probe bag?")
  print(f"[analyze] commanded stiffness at a step: kp={cmd['stiffness'][rising[0], jc]:.1f} "
        f"kd={cmd['damping'][rising[0], jc]:.2f}")
  print(f"[analyze] expected torque step ~ "
        f"{cmd['stiffness'][rising[0], jc] * step:.2f} Nm")

  # --- per-pulse dead times --------------------------------------------------
  rows = []
  for i, r in enumerate(rising):
    t0 = cmd["stamp"][r]
    pre = (cmd["stamp"] >= t0 - args.settle_ms / 1000.0) & (cmd["stamp"] < t0)
    pre_s = (st["stamp"] >= t0 - args.settle_ms / 1000.0) & (st["stamp"] < t0)
    row = {"pulse": int(i), "t0": float(t0), "cmd_gap_ms": None}
    if i:
      row["cmd_gap_ms"] = float((t0 - cmd["stamp"][rising[i - 1]]) * 1e3)
    if pre_s.sum() > 5:
      for name, sig in (("effort", se), ("velocity", sv), ("position", sp)):
        bl = float(np.median(sig[pre_s]))
        sd = float(np.std(sig[pre_s])) or 1e-9
        d = onset_index(st["stamp"], sig, t0, bl, sd, args.k,
                        horizon=args.horizon_ms / 1000.0)
        row[f"{name}_onset_ms"] = None if d is None else float(d * 1e3)
        row[f"{name}_baseline"] = bl
        row[f"{name}_sigma"] = sd
    rows.append(row)

  def summarize(key: str) -> None:
    vals = np.array([r[key] for r in rows if r.get(key) is not None])
    if vals.size == 0:
      print(f"[analyze] {key}: no onsets detected")
      return
    q1, q2, q3 = np.percentile(vals, [25, 50, 75])
    print(f"[analyze] {key:16s} n={vals.size:3d}  median={q2:6.2f} ms  "
          f"IQR=[{q1:.2f}, {q3:.2f}]  min/max=[{vals.min():.2f}, {vals.max():.2f}]")

  print()
  for key in ("effort_onset_ms", "velocity_onset_ms", "position_onset_ms"):
    summarize(key)
  print(f"\n[analyze] the *forward transport* estimate is effort_onset_ms."
        f"\n[analyze] compare it against the same pulse replayed in sim (modelled 0-10 ms).")

  # --- plot: pulses aligned at t0 -------------------------------------------
  if args.out:
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "dead_times.json").write_text(json.dumps(
      {"bag": str(args.bag), "joint": args.joint, "amplitude": args.amplitude,
       "k_sigma": args.k, "pulses": rows}, indent=2))
    try:
      import matplotlib
      matplotlib.use("Agg")
      import matplotlib.pyplot as plt
      n = min(6, len(rows))
      fig, axes = plt.subplots(n, 1, figsize=(11, 2.1 * n), sharex=True)
      axes = np.atleast_1d(axes)
      for ax, row in zip(axes, rows[:n]):
        t0 = row["t0"]
        for sig, t, lab, c in ((ce, cmd["stamp"], "cmd torque (ff, Nm)", "tab:gray"),
                               (se, st["stamp"], "measured torque (Nm)", "tab:red"),
                               (sp, st["stamp"], "measured pos (rad)", "tab:blue")):
          m = (t >= t0 - 0.05) & (t <= t0 + args.horizon_ms / 1000.0)
          x = t[m] - t0
          y = sig[m]
          if lab.startswith("measured pos"):
            y = (y - np.median(y)) * 10.0
          elif lab.startswith("cmd torque"):
            y = y * 0
          ax.plot(x * 1e3, y, lw=1.1, label=lab, color=c)
        ax.axvline(0, color="k", ls=":", lw=1)
        if row.get("effort_onset_ms") is not None:
          ax.axvline(row["effort_onset_ms"], color="tab:red", ls="--", lw=1)
          ax.set_title(f"pulse {row['pulse']}: torque onset {row['effort_onset_ms']:.2f} ms",
                       fontsize=9)
        ax.grid(alpha=.3)
        ax.legend(fontsize=7, loc="upper left")
      axes[-1].set_xlabel("ms since the commanded step (header.stamp)")
      fig.suptitle(f"{args.joint}: command step -> measured response")
      fig.tight_layout(rect=[0, 0, 1, 0.97])
      fig.savefig(args.out / "pulse_onsets.png", dpi=120)
      print(f"[analyze] wrote {args.out/'dead_times.json'} and {args.out/'pulse_onsets.png'}")
    except Exception as exc:  # noqa: BLE001
      print(f"[analyze] plot skipped: {exc}", file=sys.stderr)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
