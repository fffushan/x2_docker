#!/usr/bin/env python3
"""CANDIDATE sim waveform check — not a validated detector, not the rev3 implementation.

What this is: a development check for a four-leg alternating waveform in a saved SIMULATION trace.
Saved verdicts from this file are CANDIDATE SIM WAVEFORMS, not field validation.

What this is not (all still open):
  * no quiet guard / calibration (B_quiet), so no amplitude floor is justified beyond the parameter;
  * no rest-dwell endpoint confirmation: R.zigzag drops an unconfirmed end, so a "core" counted here
    is not guaranteed to be an upper bound on the rest-dwell variant;
  * no finite-value or gap validation, and the clock is hardwired to 20 ms rather than read from the
    trace;
  * the comparable-alternation guard is EXPLORATORY. It was informed by the hardware reference after
    the unguarded counts had been seen, so it is not predeclared for any result already published.

Frequency convention: adjacent extrema are HALF cycles. A full cycle is E(i+2)-E(i); the mean cycle
rate of a core is 2/(E4-E0). Do not read the extremum intervals as cycle periods.

Original summary line: does a saved simulation trace contain fast leg ringing?

Purpose (operator, 2026-11-22): the hardware log is the only hardware input. It seeds a replay
through a checkpoint in simulation. This tool answers the question about the SIMULATION RESULT: is
there ringing in the legs, and in which joint.

Observable: four-leg cores in the raw simulated knee angle. A core is 5 extrema
(L-H-L-H-L or its mirror H-L-H-L-H), so 4 excursions and 2 returns. Each leg must exceed the
excursion floor, each extremum interval must lie inside the pilot range, and the core must fit inside
the pilot span. Endpoint dwell confirmation is NOT applied here; a counted core is therefore an upper
bound on what the full rule would accept. The step/reach context is reported separately.

This is a development tool. The excursion floor is a parameter, defaulting to the operator proposal
1.0 deg = pi/180 rad; it is not a validated visibility threshold.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ring_detect as R  # noqa: E402

FLOOR_DEG = 1.0
P_MIN_S, P_MAX_S, CORE_S = 0.05, 0.30, 0.60
RATIO_MAX = 3.0
"""Comparable-alternation guard: longest leg / shortest leg inside one core.

A ring repeats a similar excursion; a step is one large leg plus jitter. Without this guard a
four-leg core is satisfied by two swing legs of 0.2-0.6 rad and two small reversals, which is how a
reach passes as a ring. The reference train in the m6 hardware lane has legs
0.1545/0.0686/0.1003/0.130 rad, ratio 2.25, so 3.0 admits the known ring with margin. This is a
definition of the observable, not a tuned threshold."""
KNEES = ("right_knee_joint", "left_knee_joint")


def zigzag(t, q, hyst):
    return [p for p in R.zigzag(t, q, hyst) if 0 < p[0] < t.size - 1]


def cores(t, q, floor, ratio_max=RATIO_MAX):
    pivots = zigzag(t, q, floor)
    found = []
    for k in range(len(pivots) - 4):
        w = pivots[k:k + 5]
        kinds = "".join(p[2] for p in w)
        if kinds not in ("LHLHL", "HLHLH"):
            continue
        times = [float(t[p[0]]) for p in w]
        legs = [abs(w[i + 1][1] - w[i][1]) for i in range(4)]
        gaps = np.diff(times)
        if min(legs) < floor or gaps.min() < P_MIN_S or gaps.max() > P_MAX_S:
            continue
        ratio = max(legs) / min(legs)
        if ratio_max and ratio > ratio_max:
            continue
        if times[-1] - times[0] > CORE_S:
            continue
        cycle_intervals = [round(float(times[i + 2] - times[i]), 4) for i in range(3)]
        found.append({"start": times[0], "end": times[-1], "legs": [round(x, 4) for x in legs],
                      "ratio": round(float(ratio), 2),
                      "half_cycle_s": [round(float(g), 4) for g in gaps],
                      "cycle_s": cycle_intervals,
                      "cycle_hz": round(2.0 / (times[-1] - times[0]), 2),
                      "polarity": "rise-first" if kinds == "LHLHL" else "dip-first"})
    return found


def episodes(found, join_s=0.0):
    """Union of cores that overlap in time, one episode per overlapping cluster."""
    out = []
    for c in sorted(found, key=lambda x: x["start"]):
        if out and c["start"] <= out[-1]["end"] + join_s:
            out[-1]["end"] = max(out[-1]["end"], c["end"])
            out[-1]["cores"] += 1
        else:
            out.append({"start": c["start"], "end": c["end"], "cores": 1})
    return out


def step_context(data):
    if "sim_base_pos" not in data.files:
        return {}
    base = np.asarray(data["sim_base_pos"], float)
    base = base[np.isfinite(base).all(axis=1)]
    if base.shape[0] < 2:
        return {}
    d = base[-1] - base[0]
    return {"base_xy_travel_m": round(float(np.hypot(*d[:2])), 3),
            "base_xy_path_m": round(float(np.sum(np.hypot(*np.diff(base[:, :2], axis=0).T))), 3)}


def score(path, floor_deg, ratio_max=RATIO_MAX):
    data = np.load(path)
    names = [str(n) for n in data["joint_names"]]
    q = np.asarray(data["sim_joint_pos"], float)
    t = np.arange(q.shape[0]) * 0.02
    floor = math.radians(floor_deg)
    out = {"trace": str(path), "frames": int(q.shape[0]), "seconds": round(float(t[-1]), 2),
           "floor_deg": floor_deg, "ratio_max": ratio_max, "knees": {}, "context": step_context(data)}
    verdict = "no"
    for knee in KNEES:
        found = cores(t, q[:, names.index(knee)], floor, ratio_max)
        eps = episodes(found)
        out["knees"][knee] = {
            "cores": len(found),
            "episodes": eps,
            "occupancy_s": round(sum(e["end"] - e["start"] for e in eps), 3),
            "detail": found[:6],
        }
        if found:
            verdict = "yes"
    out["ringing"] = verdict
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traces", nargs="+", type=Path)
    ap.add_argument("--floor-deg", type=float, default=FLOOR_DEG)
    ap.add_argument("--ratio-max", type=float, default=RATIO_MAX,
                    help="longest/shortest leg inside one core; 0 disables the guard")
    ap.add_argument("--json-out", type=Path)
    args = ap.parse_args()
    results = [score(p, args.floor_deg, args.ratio_max) for p in args.traces]
    print(f"{'trace':52s} {'frames':>6s} {'sec':>5s} {'RK':>3s} {'LK':>3s} {'eps':>4s} "
          f"{'occ_s':>6s} {'base_xy':>7s}  verdict")
    for r in results:
        rk = r["knees"]["right_knee_joint"]; lk = r["knees"]["left_knee_joint"]
        print(f"{r['trace'][-52:]:52s} {r['frames']:6d} {r['seconds']:5.1f} {rk['cores']:3d} "
              f"{lk['cores']:3d} {len(rk['episodes']) + len(lk['episodes']):4d} "
              f"{rk['occupancy_s'] + lk['occupancy_s']:6.2f} "
              f"{r['context'].get('base_xy_travel_m', float('nan')):7.2f}  {r['ringing']}")
    for r in results:
        for knee, cell in r["knees"].items():
            for c in cell["detail"][:3]:
                print(f"  {Path(r['trace']).parent.name:14s} {knee.split('_')[0]:5s} "
                      f"{c['start']:6.2f}-{c['end']:6.2f} s {c['polarity']:9s} "
                      f"legs {c['legs']} ratio {c['ratio']} cycles {c['cycle_s']} s "
                      f"= {c['cycle_hz']} Hz")
    if args.json_out:
        args.json_out.write_text(json.dumps(results, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
