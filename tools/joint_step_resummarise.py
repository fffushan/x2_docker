#!/usr/bin/env python3
"""Rebuild `steps.csv` and `summary.txt` for a finished run, from its own CSVs.

WHY.  Run `20261109T073458Z` stepped 24 joints for 42 minutes and then wrote
"no complete step window was recorded", because the in-run summary compared window times in the
absolute epoch clock with state rows whose clock is `t_rel`.  The measurements themselves were
never in doubt: `states.csv` holds every sample, `commands.csv` holds every phase boundary.  This
script rebuilds the two files from those, so a run whose summary is lost or wrong does not have to
be repeated on the robot.

    python3 tools/joint_step_resummarise.py ~/data/robot234_all/20261109T073458Z \
        --config x2_tennis_hardware.yaml

It reads `commands.csv` to recover the step windows (one per contiguous `step/to` phase for one
joint) and streams `states.csv` once, keeping only the samples that fall inside a window, then
calls the tool's own `summarise`, so the numbers are produced by the same code as a live run.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import joint_step_test as tool  # noqa: E402


def windows_from_commands(path: Path):
    """{joint: [(index, amplitude_deg, t_to, t_back, t_end)]} from the 20 Hz command log.

    The command log has no step-index column, so the windows are recovered from the phase runs
    themselves: a window is one maximal run of `step/to` for one joint, paired with the `step/back`
    run that follows it, and numbered by its order within that joint.

    The first version of this function keyed the window on `int(amplitude) - 1` where the step index
    belonged.  `-0.5` and `0.5` gave -1, which happened to match the stored (always zero) index, but
    every row of a hold with |amplitude| >= 1 looked like a new window: 58 rows per hold, 8 such
    holds per joint, 465 to 469 windows per joint instead of about 10, each 0.05 s long.  With a
    0.05 s window every "peak", "steady" and "travel" is a single sample, which is why the first
    rebuilt table showed nonsense like -80 % overshoot on a 0.5 deg step.
    """
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                t = float(row["t_rel"])
            except (KeyError, ValueError):
                continue
            rows.append((t, row.get("mode") or "", row.get("phase") or "",
                         row.get("joint") or "-", float(row.get("amplitude_deg") or 0.0)))
    if not rows:
        return {}

    runs = []
    for key, chunk in itertools.groupby(rows, key=lambda r: r[1:]):
        chunk = list(chunk)
        runs.append((key, chunk[0][0], chunk[-1][0]))

    # One pass over the runs.  A window opens at the first row of a `step/to` run and closes at the
    # first row of the next run of any kind, because that is when the phase changed; the `t_end` is
    # the end of the `back` run when the closing run is one.
    per_joint, open_windows = {}, {}
    for (mode, phase, joint, amplitude), t_from, t_run_end in runs:
        record = open_windows.pop(joint, None)
        if record is not None:
            record["t_back"] = t_from
            record["t_end"] = t_run_end if (mode == "step" and phase == "back") else t_from
        if mode == "step" and phase == "to" and joint not in ("-", ""):
            windows = per_joint.setdefault(joint, [])
            record = dict(index=len(windows), amplitude=amplitude, t_to=t_from,
                          t_back=None, t_end=None, run_end=t_run_end)
            windows.append(record)
            open_windows[joint] = record
    for joint, record in open_windows.items():        # the log ended inside a hold
        record["t_back"] = record["run_end"]
        record["t_end"] = record["run_end"]
    return {joint: [(r["index"], r["amplitude"], r["t_to"], r["t_back"], r["t_end"])
                    for r in windows]
            for joint, windows in per_joint.items()}


def collect_states(path: Path, per_joint: dict, margin_s: float = 0.4):
    """One pass over states.csv, keeping only the samples that fall inside some window."""
    wanted = {}
    for joint, windows in per_joint.items():
        wanted[joint] = sorted((t_to - margin_s, t_end + margin_s) for _, _, t_to, _, t_end in windows)
    kept = {joint: [] for joint in wanted}
    clock = None
    with open(path, newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader)
        index = {name: position for position, name in enumerate(header)}
        t_rel_at = index.get("t_rel")
        t_mono_at = index.get("t_mono")
        if t_rel_at is None and t_mono_at is None:
            raise SystemExit("states.csv has neither t_rel nor t_mono")
        # OLD RUNS have no t_rel column: their clock is the epoch, so subtract the first sample.
        first_epoch = None
        for values in reader:
            if t_rel_at is not None:
                try:
                    t = float(values[t_rel_at])
                except (ValueError, IndexError):
                    continue
            else:
                try:
                    epoch = float(values[t_mono_at])
                except (ValueError, IndexError):
                    continue
                if first_epoch is None:
                    first_epoch = epoch
                t = epoch - first_epoch
            for joint, spans in wanted.items():
                if not any(lo <= t <= hi for lo, hi in spans):
                    continue
                row = {"t_mono": t, "t_rel": t}
                pos_at = index.get("pos:" + joint)
                vel_at = index.get("vel:" + joint)
                if pos_at is not None and values[pos_at]:
                    row["pos:" + joint] = float(values[pos_at])
                elif pos_at is not None:
                    continue                       # the row belongs to another group
                if vel_at is not None and values[vel_at]:
                    row["vel:" + joint] = float(values[vel_at])
                kept[joint].append(row)
    return kept


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path, help="run directory holding states.csv and commands.csv")
    ap.add_argument("--config", default="x2_tennis_hardware.yaml",
                    help="config whose joint_default.pose is the carry pose")
    ap.add_argument("--settle-s", type=float, default=None,
                    help="default: meta.json's settle_s, else 3.0")
    args = ap.parse_args()

    meta_path = args.run / "meta.json"
    meta = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
    settle_s = args.settle_s if args.settle_s is not None else float(meta.get("settle_s", 3.0))

    carry = {}
    try:
        carry = tool.carry_pose_from_config(tool.resolve_config(args.config))
    except (OSError, SystemExit, KeyError) as exc:
        print("warning: carry pose unavailable (%s); sag is reported against 0" % exc)

    per_joint = windows_from_commands(args.run / "commands.csv")
    print("windows from commands.csv: %d joints, %d holds"
          % (len(per_joint), sum(len(v) for v in per_joint.values())))
    kept = collect_states(args.run / "states.csv", per_joint)
    print("samples kept: %d" % sum(len(v) for v in kept.values()))

    summary, tested = [], []
    for joint, windows in per_joint.items():
        rows = tool.summarise(kept[joint], joint, windows, settle_s=settle_s,
                              carry_rad=carry.get(joint, 0.0))
        if not rows:
            print("  %-26s %2d windows, none usable" % (joint, len(windows)))
            continue
        tested.append(joint)
        for row in rows:
            row["joint"] = joint
        summary.extend(rows)
        print("  %-26s %2d/%2d windows" % (joint, len(rows), len(windows)))
    summary.sort(key=lambda r: r["t_to"])
    if not summary:
        print("no complete window; nothing written")
        return 1

    out = args.run
    with open(out / "steps.csv", "w", newline="") as handle:
        fields = ["joint"] + [key for key in summary[0] if key != "joint"]
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(summary)
    lines = ["joints %s  amplitudes %s deg  ended %s" % (
        ", ".join(tested), meta.get("amplitudes_deg", "-"), meta.get("ended", "-")), "",
        "rebuilt offline by tools/joint_step_resummarise.py", ""]
    lines.append("joint                      idx  amp(deg)  sag(deg)  peak(deg)  steady(deg)  "
                 "travel(deg)  rise(ms)  tau63(ms)  overshoot(%)  step_err(deg)  peak_speed(deg/s)")
    for row in summary:
        lines.append("%-26s %3d %9.2f %9.3f %10.3f %12.3f %12.3f %9.1f %10.1f %13.1f %16.3f %18.2f"
                     % (row["joint"], row["index"] + 1, row["amplitude_deg"], row["sag_deg"],
                        row["peak_deg"], row["steady_deg"], row["travel_deg"], row["rise_ms"],
                        row["tau63_ms"], row["overshoot_pct"], row["steady_error_deg"],
                        row["peak_speed_deg_s"]))
    text = "\n".join(lines) + "\n"
    (out / "summary.txt").write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
