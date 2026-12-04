"""Publish-to-response delay for every joint, from an extracted step-test bag.

Usage:  python analyse_all_joints.py <extract dir> [--level 0.05 0.2]

Reads the `<group>_cmd.csv` / `<group>_state.csv` / `joints_<group>_*.json`
files written by `extract_joint_step.py`.

Method (unchanged from the 3-joint run, so numbers stay comparable):
  * a command edge is a sample whose target differs from the previous one by at
    least 2 deg; the tool commands instant target changes;
  * baseline = median joint position over the 300 ms before the edge, using the
    state stream's own clock (meas_stamp when populated, else stamp);
  * a level time is the first state sample that departs the baseline by that
    angle with three-sample persistence, timed from the command publish stamp;
  * t50 is the same rule at half the commanded jump.

A joint whose pre-step span exceeds 0.02 deg is flagged `dirty`: its baseline was
still moving when the step started (the waist does this when 1.5 s of settle is
shorter than its own settling time).  For a dirty joint quote the 0.2 deg level,
not 0.05 deg.

Ramp exclusion (added 2026-11-24).  A sweep bag also contains the move to the
carry pose and the move back, and these are the largest edges in the file (3-85
deg).  They used to be scored as steps, which contaminated 22 of 31 joints in the
first sweep bag.  The tool moves one joint at a time during the sweep but all
joints at once for a pose ramp, so an edge that shares its publish stamp with
edges on two or more other joints is dropped.  Pass `--keep-ramps` to score them
anyway, `--directions` to print the two directions separately.
"""

from __future__ import annotations

import csv
import json
import math
import os
import statistics as st
import sys

import numpy as np

DEG = 180.0 / math.pi


def load_group(d: str, group: str):
    cmd_p = os.path.join(d, f"{group}_cmd.csv")
    st_p = os.path.join(d, f"{group}_state.csv")
    names_p = os.path.join(d, f"joints_{group}_cmd.json")
    if not (os.path.exists(cmd_p) and os.path.exists(st_p) and os.path.exists(names_p)):
        return None
    names = json.load(open(names_p))
    cmd = np.genfromtxt(cmd_p, delimiter=",", names=True)
    sta = np.genfromtxt(st_p, delimiter=",", names=True)
    return names, cmd, sta


def clock_of(rec, n_cols):
    """State clock: meas_stamp when populated, else stamp."""
    meas = rec["meas_ns"]
    stamp = rec["stamp_ns"]
    return np.where(meas != 0, meas, stamp)


def crossings(cmd_t, cmd_p, st_t, st_p, jump, levels):
    pre = (st_t >= cmd_t - 300e6) & (st_t < cmd_t - 5e6)
    if pre.sum() < 50:
        return None
    base = float(np.median(st_p[pre]))
    span = float(st_p[pre].max() - st_p[pre].min()) * DEG
    sign = 1.0 if jump > 0 else -1.0
    post = np.where(st_t >= cmd_t)[0]
    post = post[st_t[post] <= cmd_t + 1400e6]
    if post.size == 0:
        return None
    out = {"span": span, "base": base}
    for name, level in levels:
        thr = level if name != "t50" else abs(jump) * 0.5
        hit = None
        run = 0
        first = None
        for i in post:
            if sign * (st_p[i] - base) > thr:
                run += 1
                if run == 1:
                    first = st_t[i]
                if run == 3:
                    hit = first
                    break
            else:
                run = 0
        out[name] = (hit - cmd_t) / 1e6 if hit is not None else float("nan")
    return out


def median_or_nan(xs):
    xs = [x for x in xs if x == x]
    return st.median(xs) if xs else float("nan")


def edges_of(names, cmd):
    """Every target edge of at least 2 deg: (joint, column, index, jump, stamp)."""
    out = []
    stamp = cmd["stamp_ns"]
    for j, name in enumerate(names):
        col = f"p{j}"
        if col not in cmd.dtype.names:
            continue
        d_target = np.diff(cmd[col]) * DEG
        for i in np.where(np.abs(d_target) >= 2.0)[0] + 1:
            out.append((name, col, int(i), float(cmd[col][i] - cmd[col][i - 1]), int(stamp[i])))
    return out


def ramp_flags(edges, tolerance_ns=100e6):
    """True for edges that belong to a multi-joint move (pose ramp, release)."""
    n = len(edges)
    drop = [False] * n
    order = sorted(range(n), key=lambda k: edges[k][5])
    a = 0
    while a < n:
        t = edges[order[a]][5]
        b = a
        cluster = []
        while b < n and edges[order[b]][5] - t <= tolerance_ns:
            cluster.append(order[b])
            b += 1
        if len({edges[k][0] for k in cluster}) >= 3:
            for k in cluster:
                drop[k] = True
        a = b
    return drop


def main() -> int:
    d = sys.argv[1]
    per_dir = "--directions" in sys.argv
    keep_ramps = "--keep-ramps" in sys.argv
    levels = [("l005", 0.05 / DEG), ("l02", 0.2 / DEG), ("t50", None)]

    groups = {}
    for group in ("leg", "waist", "arm", "head"):
        got = load_group(d, group)
        if got:
            groups[group] = got

    edges = []
    for group, (names, cmd, _sta) in groups.items():
        for e in edges_of(names, cmd):
            edges.append((group,) + e)
    drop = ramp_flags(edges)
    kept = [e for e, k in zip(edges, drop) if not k or keep_ramps]
    print(f"edges: {len(edges)} detected, {sum(drop)} multi-joint",
          f"({'kept' if keep_ramps else 'dropped'}), {len(kept)} used")

    print(f"{'joint':30s} {'n':>2s} {'amp':>5s} {'0.05deg':>8s} {'0.20deg':>8s} {'t50':>7s}  flag")
    for group, (names, cmd, sta) in groups.items():
        st_t = clock_of(sta, None)
        order = np.argsort(st_t)
        st_t = st_t[order]
        mine = [e for e in kept if e[0] == group]
        rows = []
        for j, name in enumerate(names):
            col = f"p{j}"
            if col not in cmd.dtype.names or col not in sta.dtype.names:
                continue
            ev = [e for e in mine if e[1] == name]
            if not ev:
                rows.append((name, 0, float("nan"), [], "no step"))
                continue
            per = []
            amps = []
            for _g, _n, _c, i, jump, _t in ev:
                r = crossings(cmd["stamp_ns"][i], cmd[col], st_t, sta[col][order], jump, levels)
                if r is None:
                    continue
                r["jump"] = jump
                per.append(r)
                amps.append(round(abs(jump) * DEG))
            if not per:
                rows.append((name, 0, float("nan"), [], "no usable edge"))
                continue
            amp = st.median(amps)
            l005 = median_or_nan([r["l005"] for r in per])
            l02 = median_or_nan([r["l02"] for r in per])
            t50 = median_or_nan([r["t50"] for r in per])
            dirty = max(r["span"] for r in per) > 0.02
            rows.append((name, len(per), amp, (l005, l02, t50), "dirty" if dirty else ""))
            if per_dir:
                for sign, label in ((1, "+"), (-1, "-")):
                    sub = [x for x in per if (x["jump"] > 0) == (sign > 0)]
                    if not sub:
                        continue
                    rows.append((f"  {label}{amp:.0f} deg", len(sub), amp,
                                 (median_or_nan([x["l005"] for x in sub]),
                                  median_or_nan([x["l02"] for x in sub]),
                                  median_or_nan([x["t50"] for x in sub])), ""))
        for name, n, amp, vals, flag in rows:
            if n == 0:
                print(f"{name:30s} {0:2d} {'-':>5s} {'-':>8s} {'-':>8s} {'-':>7s}  {flag}")
                continue
            a, b, c = vals
            print(f"{name:30s} {n:2d} {amp:5.0f} {a:8.1f} {b:8.1f} {c:7.1f}  {flag}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
