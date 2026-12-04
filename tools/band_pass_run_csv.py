#!/usr/bin/env python3
"""Band-pass a run CSV's joint columns, so the viewer shows one oscillation and not the whole move.

Why this exists
---------------
A 5 Hz joint alternation of a few hundredths of a rad rides on a 0.2-0.4 rad swing every time the
ball is struck.  Played at real speed, and even at quarter speed, the eye sees the swing and not the
alternation.  This tool keeps each joint's mean pose and replaces its motion with the component in
one band, so the thing under study is the only thing on screen.

WHAT IT IS NOT.  The output is a filtered view, not a recording.  Every row keeps `state` and
`t_mono` from the source, the joint columns are the band-passed angles, the recorded angles are kept
in `pos_true<k>`, and `active_policy_identity` gains a `+band` suffix so the viewer's readout cannot
be mistaken for an unmodified run.  Do not score a filtered CSV; score the original.

Band and phase
--------------
Zero-phase (forward-backward) third-order Butterworth, so nothing is time-shifted: a feature at row k
in the filtered file is at row k in the original.  The band is removed from the mean, which is then
added back, so the robot holds its average pose and oscillates around it instead of collapsing to
the zero pose.

Usage
-----
    python3 tools/band_pass_run_csv.py --run <samples.csv> --band 4:6 --out <samples_bp.csv>
    python3 tools/replay_run.py --run <samples_bp.csv> --viewer viser --speed 0.1
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, filtfilt

MOTION_COLUMNS = ("pos", "tgt", "pub")
"Columns the viewer draws as the robot's motion, in the joint order it resolves from the manifest."


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True, type=Path, help="source samples CSV")
    parser.add_argument("--band", default="4:6", help="band in Hz as LO:HI (default 4:6)")
    parser.add_argument("--out", type=Path, default=None,
                        help="output CSV (default <run stem>_bp<LO>-<HI>Hz.csv)")
    parser.add_argument("--columns", default=",".join(MOTION_COLUMNS),
                        help=f"comma-separated column families to filter (default {','.join(MOTION_COLUMNS)})")
    args = parser.parse_args()

    low, high = (float(part) for part in args.band.split(":"))
    if not 0.0 < low < high:
        raise SystemExit(f"--band {args.band}: need 0 < LO < HI")

    header = args.run.read_text().splitlines()[0].split(",")
    raw = np.genfromtxt(args.run, delimiter=",", skip_header=1, dtype=str, encoding="utf-8")
    if raw.ndim == 1:
        raw = raw[None, :]
    column = {name: i for i, name in enumerate(header)}
    for needed in ("t_mono", "state"):
        if needed not in column:
            raise SystemExit(f"{args.run}: no {needed} column")
    times = raw[:, column["t_mono"]].astype(np.float64)
    if len(times) < 8:
        raise SystemExit(f"{args.run}: {len(times)} rows is too few for a band-pass")
    dt = float(np.median(np.diff(times)))
    if not np.isfinite(dt) or dt <= 0:
        raise SystemExit(f"{args.run}: the t_mono column is not increasing")
    fs = 1.0 / dt
    if high >= fs / 2:
        raise SystemExit(f"--band {args.band}: the top is at or above Nyquist ({fs / 2:.2f} Hz)")

    sos_b, sos_a = butter(3, [low / (fs / 2), high / (fs / 2)], btype="band")

    out = raw.copy()
    out_header = list(header)
    families = [name.strip() for name in args.columns.split(",") if name.strip()]
    filtered: list[str] = []
    for family in families:
        present = sorted((int(name[len(family):]), i) for name, i in column.items()
                         if name.startswith(family) and name[len(family):].isdigit())
        if not present:
            print(f"note: no {family}<k> columns; skipped")
            continue
        for _joint, index in present:
            series = raw[:, index].astype(np.float64)
            if not np.isfinite(series).all():
                continue
            mean = float(series.mean())
            out[:, index] = mean + filtfilt(sos_b, sos_a, series - mean)
        filtered.append(f"{family}*")

    for family in families:
        present = sorted((int(name[len(family):]), i) for name, i in column.items()
                         if name.startswith(family) and name[len(family):].isdigit())
        for joint, index in present:
            out_header.append(f"{family}_true{joint}")
            out = np.column_stack([out, raw[:, index]])
    if "active_policy_identity" in column:
        suffix = f"+band{low:g}-{high:g}Hz"
        identity = out[:, column["active_policy_identity"]].astype(object)
        for i in range(len(identity)):
            identity[i] = str(identity[i]) + suffix
        out[:, column["active_policy_identity"]] = identity

    target = args.out or args.run.with_name(
        f"{args.run.stem}_bp{low:g}-{high:g}Hz.csv")
    with open(target, "w", newline="") as stream:
        stream.write(",".join(out_header) + "\n")
        for row in out:
            stream.write(",".join(str(value) for value in row) + "\n")

    amplitudes = []
    for name, index in sorted(column.items()):
        if name.startswith("pos") and name[3:].isdigit():
            series = raw[:, index].astype(np.float64)
            if np.isfinite(series).all():
                amplitudes.append(float(np.ptp(filtfilt(sos_b, sos_a, series - series.mean()))) / 2.0)
    print(f"wrote {target}: {len(out)} rows, {len(out_header)} columns, {dt * 1000:.1f} ms per row")
    print(f"  band {low:g}-{high:g} Hz on {', '.join(filtered) or 'nothing'}; recorded columns kept as "
          f"*_true<k>; identity suffixed {suffix if 'active_policy_identity' in column else '(n/a)'}")
    if amplitudes:
        print(f"  band amplitude over the 31 joints: median {np.median(amplitudes):.4f} rad, "
              f"max {np.max(amplitudes):.4f} rad")
    print(f"  play it with: python3 tools/replay_run.py --run {target} --viewer viser --speed 0.1")
    return 0


if __name__ == "__main__":
    sys.exit(main())
