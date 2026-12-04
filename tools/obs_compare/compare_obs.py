"""Compare the x2_docker policy observation against the mjlab reference, term by term.

Reads the controller's evidence CSV (``samples.csv``), takes the first ticks where the tennis family
is active, and lines them up with the mjlab reference log produced by ``mjlab_obs_log.py``.

The alignment is by tick index from the first engaged tick, because both sides start an episode with
the ball at the spawn: mjlab pins it 0.2337 m above the plate, and the harness holds it 0.2336 m
above the plate in the plate frame.

Usage:
  python3 compare_obs.py --csv samples.csv --reference /tmp/mjlab_obs.json [--ticks 40]
"""

from __future__ import annotations

import argparse
import csv
import json

import numpy as np


def load_reference(path: str) -> tuple[list[dict], list[dict]]:
  payload = json.load(open(path))
  return payload["records"], payload["terms"]


def newest_samples(path: str) -> str:
  """Accept a directory: take the newest samples_<run>.csv the controller wrote."""
  import glob
  import os
  if os.path.isdir(path):
    found = sorted(glob.glob(os.path.join(path, "samples_*.csv")), key=os.path.getmtime)
    if not found:
      raise SystemExit(f"no samples_*.csv in {path}")
    print(f"using {os.path.basename(found[-1])} (newest of {len(found)})")
    return found[-1]
  return path


def load_controller(path: str, ticks: int) -> tuple[np.ndarray, dict]:
  path = newest_samples(path)
  with open(path) as handle:
    reader = csv.DictReader(handle)
    rows, meta = [], {}
    for row in reader:
      if "tennis" not in (row.get("active_policy_identity") or "").lower():
        continue
      if not rows:
        for key in ("true_observation_width", "config_path", "policy_path",
                    "policy_sha256", "t_wall", "control_tick"):
          meta[key] = row.get(key)
      ticks_here = [float(row[f"obs{i}"]) for i in range(105)]
      rows.append({"obs": ticks_here,
                   "t_wall": float(row["t_wall"]),
                   "control_tick": row.get("control_tick"),
                   "identity": row.get("active_policy_identity")})
      if len(rows) >= ticks:
        break
  return np.array([r["obs"] for r in rows], dtype=float), meta


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--csv", required=True)
  ap.add_argument("--reference", required=True)
  ap.add_argument("--ticks", type=int, default=40)
  args = ap.parse_args()

  records, terms = load_reference(args.reference)
  ref = np.array([r["obs"] for r in records[: args.ticks]], dtype=float)
  ctl, meta = load_controller(args.csv, args.ticks)
  n = min(len(ref), len(ctl))

  print(f"reference ticks {len(ref)}  controller ticks {len(ctl)}  compared {n}")
  print(f"controller: width={meta.get('true_observation_width')} "
        f"policy={str(meta.get('policy_path')).split('/')[-1]} "
        f"sha={str(meta.get('policy_sha256'))[:12]}")
  print(f"first tennis tick t_wall={meta.get('t_wall')} control_tick={meta.get('control_tick')}")

  print(f"\n{'term':22s} {'slots':>9} {'max|d|':>10} {'mean|d|':>10}   verdict")
  for term in terms:
    a, b = term["start"], term["end"]
    delta = np.abs(ref[:n, a:b] - ctl[:n, a:b])
    worst = float(delta.max())
    mean = float(delta.mean())
    if term["name"] == "ball_pos":
      verdict = "MATCH" if worst < 0.02 else ("OFF" if worst < 0.10 else "MISMATCH")
    elif term["name"] in ("base_ang_vel", "projected_gravity"):
      verdict = "MATCH" if worst < 0.15 else "differs (base pose, expected)"
    elif term["name"] == "joint_pos":
      verdict = "MATCH" if worst < 0.10 else "differs (PD sag, expected)"
    elif term["name"] == "command":
      verdict = "MATCH" if worst < 0.05 else "differs (command sampling)"
    else:
      verdict = "MATCH" if worst < 0.10 else "differs"
    print(f"{term['name']:22s} {term['start']:3d}-{term['end']-1:<5d} {worst:10.4f} {mean:10.4f}   {verdict}")

  a, b = 102, 105
  print("\nball_pos (plate frame), mjlab -> x2_docker, first 12 ticks:")
  for i in range(min(12, n)):
    print(f"  tick {i:2d}  mjlab {np.round(ref[i, a:b], 4)}   x2_docker {np.round(ctl[i, a:b], 4)}"
          f"   d {np.round(ctl[i, a:b] - ref[i, a:b], 4)}")

  print("\njoint_pos worst slots (mjlab includes the pinned carry pose, x2_docker the PD result):")
  delta = np.abs(ref[:n, 6:37] - ctl[:n, 6:37])
  worst = np.argsort(delta.max(axis=0))[::-1][:5]
  names = json.load(open(args.reference)).get("joint_names")
  for slot in worst:
    index = int(slot)
    label = names[index] if names and index < len(names) else f"slot {6 + index}"
    print(f"  {label:32s} max|d| {delta[:, index].max():.4f} rad")


if __name__ == "__main__":
  main()
