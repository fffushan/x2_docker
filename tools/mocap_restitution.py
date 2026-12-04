#!/usr/bin/env python3
"""Rebound coefficient of a ball off a surface, from one ``mocap_logger.py`` session.

Why the height method and not the velocity
------------------------------------------
A tennis-ball contact lasts 4-6 ms.  ``mocap_logger`` samples at ~100 Hz, so the
feed has 0-1 samples inside the contact and the launch is unresolved.  Fitting a
line over "the 40 ms after the impact" therefore averages the compression phase
with the release and **biases v_out low**.  On the 2026-11-11 free-racket session
that estimator returned e = 0.53 where the rebound heights give 0.87.

The height method uses only the ballistic arcs, which the 100 Hz feed resolves
well: for every bounce,

    e = sqrt( (z_apex_after - z_impact) / (z_apex_before - z_impact) )

Every local maximum before the minimum starts a drop, every local maximum after it
ends the rebound, so one session of repeated drops yields one e per bounce.  The
sampling error is ~0.1 mm at an apex and ~5 mm at the minimum (v ~ 4 m/s,
half a sample of contact), i.e. well under 0.01 in e.

What the surfaces are
---------------------
The bed height comes from the resting ball: ``--bed`` overrides it, otherwise the
script takes the median z of the last ``--rest-s`` seconds and subtracts the ball
radius.  Bounces whose minimum lies within ``--band`` of the bed are reported as
``surface``; minima near the ball radius are reported as ``floor``.

    python3 tools/mocap_restitution.py --session ~/data/mocap_probe/<session>
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

BALL_RADIUS_M = 0.0335      # measured against the shipped ball, 2026-11-11
SAMPLE_HZ = 100.0
G = 9.81


def _num(text: str, default: float = float("nan")) -> float:
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


def load_ball(session: Path) -> tuple[np.ndarray, np.ndarray]:
    """``t`` in seconds from the first row and the ball's world ``z``."""
    rows = list(csv.DictReader(open(session / "mocap.csv")))
    t = np.array([_num(r["t_recv_ns"]) for r in rows]) * 1e-9
    z = np.array([_num(r["ball_z"]) for r in rows])
    keep = np.isfinite(t) & np.isfinite(z)
    t, z = t[keep], z[keep]
    return t - t[0], z


def resting_bed(z: np.ndarray, rest_s: float) -> float:
    n = max(1, int(rest_s * SAMPLE_HZ))
    return float(np.median(z[-n:])) - BALL_RADIUS_M


def analyse(session: Path, bed: float | None, rest_s: float, band: float) -> int:
    t, z = load_ball(session)
    if len(t) < 50:
        print(f"{session}: only {len(t)} ball samples", file=sys.stderr)
        return 1
    if bed is None:
        bed = resting_bed(z, rest_s)
    grid = np.arange(t[0], t[-1], 1.0 / SAMPLE_HZ)
    zg = np.interp(grid, t, z)
    zs = np.convolve(zg, np.ones(3) / 3.0, mode="same")

    minima = [k for k in range(3, len(zs) - 3) if zs[k] <= zs[k - 1] and zs[k] < zs[k + 1]]
    maxima = [k for k in range(3, len(zs) - 3) if zs[k] >= zs[k - 1] and zs[k] > zs[k + 1]]

    print(f"session {session}")
    print(f"  ball samples {len(t)}  span {t[-1]:.1f} s  bed z {bed:.4f} m (ball centre at rest {bed + BALL_RADIUS_M:.4f})")
    print(f"  band {band * 1000:.0f} mm around the bed\n")
    print("   t_impact   z_impact   h_drop   h_rebound    e     surface")
    by_surface: dict[str, list[float]] = {}
    for k in minima:
        prev = [m for m in maxima if m < k]
        nxt = [m for m in maxima if m > k]
        if not prev or not nxt:
            continue
        h_drop = zs[prev[-1]] - zs[k]
        h_reb = zs[nxt[0]] - zs[k]
        if h_drop < 0.08 or h_reb <= 0.0:
            continue
        near_bed = abs(zs[k] - bed) <= band
        near_floor = zs[k] < BALL_RADIUS_M + band
        surface = "bed" if near_bed else ("floor" if near_floor else "other")
        e = float(np.sqrt(h_reb / h_drop))
        by_surface.setdefault(surface, []).append(e)
        print(f"  {grid[k]:8.2f}   {zs[k]:7.3f}   {h_drop:6.3f}   {h_reb:8.3f}   {e:.2f}   {surface}")
    print()
    for surface, values in sorted(by_surface.items()):
        a = np.array(values)
        print(
            f"  {surface:6s} n={len(a):3d}  e median {np.median(a):.2f}  mean {a.mean():.2f}  "
            f"sd {a.std():.2f}  IQR {np.percentile(a, 25):.2f}-{np.percentile(a, 75):.2f}"
        )
    return 0


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--session", type=Path, required=True, help="a mocap_logger output directory")
    p.add_argument("--bed", type=float, default=None,
                   help="bed height in world z; default is read from the resting ball")
    p.add_argument("--rest-s", type=float, default=8.0,
                   help="seconds at the end of the log during which the ball rests on the bed")
    p.add_argument("--band", type=float, default=0.05,
                   help="half-width of the band that counts as a bed impact (default 50 mm)")
    return p.parse_args(argv)


if __name__ == "__main__":
    args = parse_args()
    sys.exit(analyse(args.session, args.bed, args.rest_s, args.band))
