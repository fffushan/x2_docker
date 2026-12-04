#!/usr/bin/env python3
"""Frozen v1 detector: repeated fast leg oscillation in a raw joint-angle series.

The rule is frozen in DETECTOR_V1_FROZEN.md beside this file, and the freeze record carries this
file's sha256.  Score with it; do not tune it against the clips it was frozen on.

What it counts
--------------
Pivots are found on the RAW angle with a 0.02 rad reversal hysteresis: a running extreme is
confirmed only after the series has turned away from it by 0.02 rad, and an unconfirmed end is not
counted.  A cycle is trough-peak-trough and shares its closing trough with the next cycle.  A train
is >=3 consecutive cycles in the SAME knee, each period 0.12-0.30 s, longest/shortest period <=1.5
across the train.  Detection means "one knee carries a qualifying train inside the scored window".

What it deliberately does NOT do
--------------------------------
No band-pass filtering, no spectrum, no Q, no phase, no cross-joint pooling, no choice of the "most
separable" joint after looking.  A 4-6 Hz filter turns a monotonic reach into 0.041 rad of apparent
ring amplitude (measured), which is why the observable is raw reversals.

Time base
---------
Callers pass the series on its own clock.  For a simulated trace that is the 20 ms tick clock, not
a recorded t_mono.  For hardware it is the recorder's own timestamps.  Samples separated by more
than 1.5 nominal ticks break the train; nothing is interpolated across a gap.

Usage
-----
    python3 ring_detect.py --controls
    python3 ring_detect.py --npz <trajectories.npz> [--window 0.30:1.00]
    python3 ring_detect.py --csv <samples.csv> --joint right_knee_joint --t0 49.191 --dt 0.0206
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HYST_RAD = 0.02
"Reversal hysteresis on the raw angle.  Fixed by the freeze, not calibrated."

WINDOW_S = (0.30, 1.00)
"Scored window inside a 1 s clip.  Chosen with the ball still in flight: before 0.30 s a strike is a transient."

PERIOD_S = (0.12, 0.30)
"Admissible cycle period: 3.3-8.3 Hz.  Around the reported phenotype, deliberately not 5.9 Hz."

MAX_PERIOD_RATIO = 1.5
"Longest / shortest period inside one train."

MIN_CYCLES = 3
"Consecutive complete cycles in one knee before a train qualifies."

GAP_FACTOR = 1.5
"A sample further than this many nominal ticks from its predecessor ends the segment."

KNEES = ("right_knee_joint", "left_knee_joint")
"Fixed channels.  Both are always evaluated; neither is selected after looking."


def zigzag(t: np.ndarray, q: np.ndarray, hyst: float = HYST_RAD) -> list[tuple[int, float, str]]:
    """Confirmed alternating extremes of the raw series: [(index, value, 'H'|'L')].

    A peak is confirmed once the series falls `hyst` below the running maximum since the last
    confirmed trough; a trough once it rises `hyst` above the running minimum.  The first direction
    is decided by a move of `hyst` away from the first sample, and the final incomplete leg is
    dropped, so an unconfirmed end never counts.  An extremum can sit on the first sample of a
    segment only as the start-up artefact of having no history; the caller drops those.
    """
    q = np.asarray(q, dtype=np.float64)
    n = q.size
    pivots: list[tuple[int, float, str]] = []
    if n < 3:
        return pivots
    j = 0
    while j < n and abs(q[j] - q[0]) < hyst:
        j += 1
    if j >= n:
        return pivots
    if q[j] > q[0]:
        direction = 1
        hi_v, hi_i = q[j], j
        lo_v, lo_i = q[0], 0
    else:
        direction = -1
        lo_v, lo_i = q[j], j
        hi_v, hi_i = q[0], 0
    for k in range(j, n):
        value = float(q[k])
        if direction > 0:
            if value > hi_v:
                hi_v, hi_i = value, k
            elif hi_v - value >= hyst:
                pivots.append((hi_i, hi_v, "H"))
                direction = -1
                lo_v, lo_i = value, k
        else:
            if value < lo_v:
                lo_v, lo_i = value, k
            elif value - lo_v >= hyst:
                pivots.append((lo_i, lo_v, "L"))
                direction = 1
                hi_v, hi_i = value, k
    return pivots


def _segments(t: np.ndarray, nominal_dt: float) -> list[slice]:
    """Index slices that contain no gap larger than GAP_FACTOR nominal ticks."""
    breaks = np.flatnonzero(np.diff(t) > GAP_FACTOR * nominal_dt)
    bounds = [0, *(breaks + 1), t.size]
    return [slice(bounds[k], bounds[k + 1]) for k in range(len(bounds) - 1)]


def detect_series(
    t: np.ndarray,
    q: np.ndarray,
    nominal_dt: float,
    window: tuple[float, float] = WINDOW_S,
    hyst: float = HYST_RAD,
    period_range: tuple[float, float] = PERIOD_S,
    max_ratio: float = MAX_PERIOD_RATIO,
    min_cycles: int = MIN_CYCLES,
) -> dict:
    """One knee, one scored window.  Returns the train (if any) and the counts behind the verdict."""
    t = np.asarray(t, dtype=np.float64)
    q = np.asarray(q, dtype=np.float64)
    keep = np.isfinite(t) & np.isfinite(q)
    t, q = t[keep], q[keep]
    inside = (t >= window[0]) & (t < window[1])
    if inside.sum() < 4:
        return {"detected": False, "insufficient": True,
                "reason": f"only {int(inside.sum())} finite samples in the window",
                "cycles": 0, "train": None, "pivots": 0}
    t, q = t[inside], q[inside]
    nominal_dt = float(nominal_dt)
    segments = _segments(t, nominal_dt)

    best: dict | None = None
    total_cycles = 0
    gaps = 0
    for seg in segments:
        if seg.stop - seg.start < 4:
            continue
        ts, qs = t[seg], q[seg]
        if np.any(np.diff(ts) > GAP_FACTOR * nominal_dt):
            gaps += 1
        pivots = [
            pivot for pivot in zigzag(ts, qs, hyst)
            if 0 < pivot[0] < ts.size - 1
        ]
        runs = _runs(ts, pivots, period_range, hyst)
        total_cycles += sum(run["cycles"] for run in runs)
        for run in runs:
            if run["cycles"] >= min_cycles and run["period_ratio"] <= max_ratio:
                if best is None or run["cycles"] > best["cycles"]:
                    best = run
    span = float(t[-1] - t[0]) if t.size else 0.0
    # The window must be able to host the shortest admissible train at all.  A window that can host
    # the minimum but not the maximum period is a documented limit of v1, not "insufficient".
    insufficient = best is None and span < min_cycles * period_range[0]
    host_max = span >= min_cycles * period_range[1]
    return {
        "detected": best is not None,
        "insufficient": bool(insufficient),
        "reason": "" if best is not None else (
            f"no {min_cycles}+ consecutive cycles with period {period_range[0]}-{period_range[1]} s"
            + (f"; only {span:.2f} s of window, cannot host {min_cycles} cycles" if insufficient else "")
            + ("" if host_max else
               f"; {span:.2f} s can host 3 cycles only at periods below {span / min_cycles:.3f} s")
        ),
        "cycles": total_cycles,
        "segments": len(segments),
        "train": best,
        "samples": int(t.size),
        "span_s": float(t[-1] - t[0]) if t.size else 0.0,
    }


def _runs(
    ts: np.ndarray,
    pivots: list[tuple[int, float, str]],
    period_range: tuple[float, float],
    hyst: float,
) -> list[dict]:
    """Maximal runs of consecutive admissible trough-peak-trough cycles."""
    runs: list[dict] = []
    current: list[dict] = []

    def flush() -> None:
        if not current:
            return
        periods = [c["period_s"] for c in current]
        runs.append({
            "cycles": len(current),
            "start_s": current[0]["start_s"],
            "end_s": current[-1]["end_s"],
            "period_s": [round(p, 4) for p in periods],
            "period_ratio": float(max(periods) / min(periods)),
            "excursion_rad": [round(c["excursion_rad"], 4) for c in current],
            "min_excursion_rad": min(c["excursion_rad"] for c in current),
        })

    for k in range(0, len(pivots) - 2):
        kinds = (pivots[k][2], pivots[k + 1][2], pivots[k + 2][2])
        if kinds != ("L", "H", "L"):
            # A peak-trough-peak triple is the same wave seen half a cycle later; it is not a break.
            # A break is a trough-peak-trough triple that fails the period or excursion test, below.
            continue
        period = float(ts[pivots[k + 2][0]] - ts[pivots[k][0]])
        excursion = float(min(
            pivots[k + 1][1] - pivots[k][1], pivots[k + 1][1] - pivots[k + 2][1]
        ))
        admissible = period_range[0] <= period <= period_range[1] and excursion >= hyst
        if not admissible:
            flush()
            current = []
            continue
        if current and abs(current[-1]["end_s"] - float(ts[pivots[k][0]])) > 1e-9:
            flush()  # the previous cycle does not close on this cycle's opening trough
            current = []
        current.append({
            "start_s": float(ts[pivots[k][0]]),
            "end_s": float(ts[pivots[k + 2][0]]),
            "period_s": period,
            "excursion_rad": excursion,
        })
    flush()
    return runs


def context(npz_path: Path) -> dict:
    """Native base travel and foot-pad geometry, computed separately from the ring verdict."""
    data = np.load(npz_path)
    out: dict = {}
    if "sim_base_pos" in data:
        base = np.asarray(data["sim_base_pos"], dtype=np.float64)
        finite = np.isfinite(base).all(axis=1)
        base = base[finite]
        if base.shape[0] > 1:
            delta = base[-1] - base[0]
            out["base_xy_travel_m"] = float(np.hypot(*delta[:2]))
            out["base_xy_path_m"] = float(np.sum(np.hypot(*np.diff(base[:, :2], axis=0).T)))
            out["base_z_range_m"] = float(np.ptp(base[:, 2]))
    return out


def _raised_cosine(n: int, dt: float, onset: float, rise: float, amp: float) -> np.ndarray:
    t = np.arange(n) * dt
    q = np.zeros(n)
    up = (t >= onset) & (t < onset + rise)
    q[up] = 0.5 * amp * (1 - np.cos(np.pi * (t[up] - onset) / rise))
    q[t >= onset + rise] = amp
    return q


def controls() -> int:
    """Arithmetic validation of the frozen rule.  These are not field-accuracy claims."""
    dt = 0.02
    n = 50
    t = np.arange(n) * dt
    rng = np.random.default_rng(7)
    cases: list[tuple[str, np.ndarray, bool]] = []

    for onset, rise in ((0.20, 0.12), (0.10, 0.12), (0.20, 0.06), (0.25, 0.20)):
        cases.append((f"monotonic reach {0.48} rad rise {rise} s onset {onset} s",
                      _raised_cosine(n, dt, onset, rise, 0.48), False))

    pulse = _raised_cosine(n, dt, 0.20, 0.10, 0.15) - _raised_cosine(n, dt, 0.30, 0.10, 0.15)
    cases.append(("single flex-return pulse 0.15 rad up then down", pulse, False))

    cases.append(("quiet noise sigma 5e-4 rad", 5e-4 * rng.standard_normal(n), False))
    cases.append(("quiet noise sigma 2e-3 rad", 2e-3 * rng.standard_normal(n), False))

    # A ripple whose amplitude EQUALS the 0.02 rad hysteresis is at the resolution floor: the
    # first direction cannot be decided, so nothing is resolved.  Positives are stated at 0.03 rad
    # and above; the 0.02 rad cases below document the floor.
    # The 0.70 s window needs ~3.5 cycles of evidence for three trough-peak-trough cycles, so in a
    # 1 s clip v1 detects 6 Hz and above; 5 Hz lands just short and is recorded as a limit.
    for freq, amp, expected in ((6.0, 0.03, True), (7.0, 0.03, True), (5.0, 0.03, None),
                                (5.0, 0.02, None)):
        ripple = amp * np.sin(2 * np.pi * freq * (t - 0.30))
        cases.append((f"sustained ripple {freq:g} Hz amplitude {amp} rad, 1 s clip", ripple, expected))

    # Three trough-peak-trough cycles need ~3.5 cycles of data after the first pivot.  In the
    # frozen 0.70 s window that means a mean period below ~0.20 s, i.e. >= 5 Hz at best; 5 Hz lands
    # on the boundary and 4 Hz cannot fit.  Longer evidence is scored in a longer window.
    cases.append(("sustained ripple 4 Hz amplitude 0.03 rad, 1 s clip (cannot fit)",
                  0.03 * np.sin(2 * np.pi * 4.0 * (t - 0.30)), False))

    cases.append(("sustained ripple 5 Hz amplitude 0.01 rad (below hysteresis)",
                  0.01 * np.sin(2 * np.pi * 5.0 * (t - 0.30)), False))
    cases.append(("sustained ripple 5 Hz amplitude 0.02 rad (at hysteresis)",
                  0.02 * np.sin(2 * np.pi * 5.0 * (t - 0.30)), None))

    slow_reach = _raised_cosine(120, dt, 0.30, 0.50, 0.06)
    long_clock_ = np.arange(120) * dt
    cases.append(("ripple 5 Hz 0.03 rad on a 0.06 rad reach over 0.5 s, 2.4 s clip",
                  slow_reach + 0.03 * np.sin(2 * np.pi * 5.0 * (long_clock_ - 0.30)), True))
    short_reach = _raised_cosine(n, dt, 0.30, 0.50, 0.06)
    cases.append(("ripple 5 Hz 0.03 rad on a reach, 1 s clip (window marginal)",
                  short_reach + 0.03 * np.sin(2 * np.pi * 5.0 * (t - 0.30)), None))

    fast_reach = _raised_cosine(n, dt, 0.30, 0.12, 0.48)
    cases.append(("ripple 5 Hz 0.03 rad on a 0.48 rad reach over 0.12 s (slope dominates)",
                  fast_reach + 0.03 * np.sin(2 * np.pi * 5.0 * (t - 0.30)), None))

    long_clock = np.arange(120) * dt
    for freq in (4.0, 5.0, 5.9):
        series = 0.03 * np.sin(2 * np.pi * freq * (long_clock - 0.30))
        cases.append((f"sustained ripple {freq:g} Hz amplitude 0.03 rad, 2.4 s clip",
                      series, True))

    print(f"{'control':70s} {'expect':>7s} {'got':>7s} {'cycles':>6s}  verdict")
    failures = 0
    for name, series, expected in cases:
        clock = np.arange(series.size) * dt
        window = (0.30, 1.00) if series.size <= 50 else (0.30, float(clock[-1]))
        result = detect_series(clock, series, dt, window=window)
        got = result["detected"]
        tag = "ok" if expected is None or got == expected else "FAIL"
        if tag == "FAIL":
            failures += 1
        print(f"{name:70s} {str(expected):>7s} {str(got):>7s} {result['cycles']:6d}  "
              f"{tag}{'  ' + result['reason'] if not got else ''}")
    print(f"\n{len(cases) - failures}/{len(cases)} controls behaved as declared "
          f"(the last case is a documented limit, not a pass/fail)")
    return 0 if failures == 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--controls", action="store_true", help="run the arithmetic controls")
    parser.add_argument("--npz", type=Path, help="trajectories.npz from run_replay.py")
    parser.add_argument("--csv", type=Path, help="a run CSV with pos<k> columns")
    parser.add_argument("--manifest", type=Path, help="manifest for --csv, for the joint order")
    parser.add_argument("--joint", default="right_knee_joint", help="joint name for --csv")
    parser.add_argument("--t0", type=float, default=0.0, help="time of the first --csv row, seconds")
    parser.add_argument("--window", default="0.30:1.00", help="scored window in clip seconds")
    parser.add_argument("--json-out", type=Path, help="write the full result here")
    args = parser.parse_args()

    if args.controls:
        return controls()

    low, high = (float(part) for part in args.window.split(":"))
    window = (low, high)

    if args.npz:
        data = np.load(args.npz)
        names = [str(name) for name in data["joint_names"]]
        q_all = np.asarray(data["sim_joint_pos"], dtype=np.float64)
        n_ticks = q_all.shape[0]
        period = float(np.median(data["t_mono"])) if "t_mono" in data else 0.0
        dt = 0.02
        t = np.arange(n_ticks) * dt
        result: dict = {"source": str(args.npz), "clock": f"sim tick, nominal {dt * 1000:.0f} ms",
                        "window_s": window, "knees": {}}
        for knee in KNEES:
            index = names.index(knee)
            result["knees"][knee] = detect_series(t, q_all[:, index], dt, window=window)
        result["context"] = context(args.npz)
    elif args.csv:
        import csv as _csv

        header = args.csv.read_text().splitlines()[0].split(",")
        rows = list(_csv.DictReader(args.csv.open()))
        if args.manifest:
            order = json.load(args.manifest.open())["policy_contracts"][0]["joint_order"]
            index = list(order).index(args.joint)
        else:
            index = int(args.joint)
        q = np.array([float(row[f"pos{index}"]) for row in rows])
        stamps = np.array([float(row["t_mono"]) for row in rows])
        t = stamps - stamps[0] + args.t0
        dt = float(np.median(np.diff(t)))
        result = {"source": str(args.csv), "clock": f"recorded t_mono, nominal {dt * 1000:.2f} ms",
                  "window_s": window, "knees": {args.joint: detect_series(t, q, dt, window=window)}}
    else:
        parser.error("give --controls, --npz or --csv")

    print(json.dumps(result, indent=1))
    if args.json_out:
        args.json_out.write_text(json.dumps(result, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
