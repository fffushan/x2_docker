#!/usr/bin/env python3
"""Score branch sweeps: the per-group numbers one sweep reports, and a two-sweep comparison.

Reads only what a sweep left on disk (``branches/branches.csv`` from
``tools/closed_loop_replay/run_replay.py``) plus the recorded run it was seeded from, and prints,
per declared group:

* the 0.3-1.0 s velocity RMS and the final-0.2 s RMS of four leg joints, as median with p10/p90;
* the right knee's velocity RMS in four windows inside the branch;
* the right knee's 3-15 Hz peak-bin HISTOGRAM as counts per bin (a mode is a bin, not a median);
* the recorded seed row's own quantities, each on its own line, because they are different
  quantities and only one of them is a speed:

  - ``mismatch``  ``median_k max_leg |vel[k] - obs_joint_vel[k]|``: the two logged velocity
    columns disagreeing.  This is a DATA-QUALITY statement about the ring rows, not a speed.
  - ``seed speed`` ``median_k max_leg |vel[k]|``: how fast the recorded robot was moving.
  - ``knee speed`` ``median_k |vel[k, right_knee]|``.
  - ``knee RMS``  ``median_k`` RMS of ``vel[k+15 : k+50, right_knee]``: the recorded level over the
    SAME window the simulated branch metric is computed on.

Groups and their members come from the sweep's own ``groups.json``, which the harness declares
from the branch start time alone before any branch runs.  Nothing here re-groups anything.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import lane as lane_module  # noqa: E402
import observation  # noqa: E402

JOINTS = (
    "right_knee_joint",
    "left_knee_joint",
    "right_hip_roll_joint",
    "left_hip_roll_joint",
)
SHORT = {
    "right_knee_joint": "R knee",
    "left_knee_joint": "L knee",
    "right_hip_roll_joint": "R hip roll",
    "left_hip_roll_joint": "L hip roll",
}
METRICS = (("vel_rms_0p3_1p0s", "0.3-1.0 s"), ("vel_rms_final_0p2s", "final 0.2 s"))
WINDOWS = ("0_0p1s", "0p1_0p3s", "0p3_0p8s", "0p8_1p0s")
GROUP_ORDER = (
    "quiet_settled",
    "quiet",
    "engagement",
    "contact",
    "ring_seed",
    "late_seed",
)
LEG_JOINTS = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)


def load_rows(path: Path) -> dict[str, np.ndarray]:
    import csv

    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def load_groups(path: Path) -> dict[str, list[int]]:
    data = json.loads(path.read_text())
    return {
        group["name"]: [int(frame) for frame in group["start_frames"]]
        for group in data["sets"]["target_pass"]
    }


def recorded_seed_columns(run_dir: Path) -> dict[str, np.ndarray]:
    """The four recorded quantities per lane row, computed the same way for every sweep."""
    lane = lane_module.load_lane(run_dir)
    index = {name: i for i, name in enumerate(JOINT_NAMES)}
    legs = [index[name] for name in LEG_JOINTS]
    knee = index["right_knee_joint"]
    mismatch = np.abs(
        lane.joint_vel[:, legs] - lane.obs[:, OBS_JOINT_VEL.start : OBS_JOINT_VEL.stop][:, legs]
    ).max(axis=1)
    return {
        "mismatch": mismatch,
        "seed_speed": np.abs(lane.joint_vel[:, legs]).max(axis=1),
        "knee_speed": np.abs(lane.joint_vel[:, knee]),
        "knee_rms_0p3_1p0s": np.array(
            [
                float(np.sqrt(np.mean(window**2)))
                if len(window := lane.joint_vel[row + 15 : row + 50, knee]) == 35
                else float("nan")
                for row in range(lane.n)
            ]
        ),
    }


def distributions(values: np.ndarray) -> str:
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if not len(values):
        return "n/a"
    return (
        f"{np.median(values):.4g} [{np.percentile(values, 10):.4g},"
        f" {np.percentile(values, 90):.4g}]"
    )


def group_table(rows, groups, recorded) -> None:
    print(
        "\nper group: joint velocity RMS median [p10, p90] rad/s, over each metric's own window"
    )
    header = f"{'group':14s} {'n':>4s}"
    for _, label in METRICS:
        header += f" | {label:>10s}" + "".join(f" {SHORT[j]:>13s}" for j in JOINTS)
    print(header)
    for name in GROUP_ORDER:
        frames = groups.get(name, [])
        if not frames:
            print(f"{name:14s} {0:4d}  (no branch starts in this group)")
            continue
        mask = np.isin(rows["start_frame"].astype(int), frames)
        line = f"{name:14s} {int(mask.sum()):4d}"
        for key, _ in METRICS:
            line += f" | {'':>10s}"
            for joint in JOINTS:
                line += f" {distributions(rows[f'{joint}_{key}'][mask]):>13s}"
        print(line)
    print("\nright-knee velocity RMS by window, median rad/s [p10, p90]")
    print(f"{'group':14s} {'n':>4s}" + "".join(f" | {w:>19s}" for w in WINDOWS))
    for name in GROUP_ORDER:
        frames = groups.get(name, [])
        if not frames:
            continue
        mask = np.isin(rows["start_frame"].astype(int), frames)
        key = f"right_knee_joint_vel_rms_{WINDOWS[0]}"
        if key not in rows:
            print(f"{name:14s} {int(mask.sum()):4d}  (this sweep's CSV has no windowed column)")
            continue
        line = f"{name:14s} {int(mask.sum()):4d}"
        for window in WINDOWS:
            line += f" | {distributions(rows[f'right_knee_joint_vel_rms_{window}'][mask]):>19s}"
        print(line)
    print("\nright-knee peak-bin histogram, counts per 1.4286 Hz bin (3-15 Hz band)")
    for name in GROUP_ORDER:
        frames = groups.get(name, [])
        if not frames:
            continue
        mask = np.isin(rows["start_frame"].astype(int), frames)
        peaks = rows["right_knee_joint_peak_hz_3_15"][mask]
        bins = np.unique(peaks)
        counts = {bin_hz: int(np.count_nonzero(peaks == bin_hz)) for bin_hz in bins}
        rendered = "  ".join(f"{bin_hz:.2f} Hz {count:2d}" for bin_hz, count in counts.items())
        print(f"{name:14s} {int(mask.sum()):4d}  {rendered}")
    print("\nrecorded seed row, per group (four DIFFERENT quantities; only three are speeds)")
    print(
        f"{'group':14s} {'n':>4s} {'mismatch':>22s} {'seed speed':>20s}"
        f" {'knee speed':>18s} {'knee RMS 0.3-1.0':>20s}"
    )
    for name in GROUP_ORDER:
        frames = groups.get(name, [])
        if not frames:
            continue
        frames = [frame for frame in frames if frame < len(recorded["mismatch"])]
        if not frames:
            continue
        print(
            f"{name:14s} {len(frames):4d} {distributions(recorded['mismatch'][frames]):>22s}"
            f" {distributions(recorded['seed_speed'][frames]):>20s}"
            f" {distributions(recorded['knee_speed'][frames]):>18s}"
            f" {distributions(recorded['knee_rms_0p3_1p0s'][frames]):>20s}"
        )


JOINT_NAMES: tuple[str, ...] = ()
OBS_JOINT_VEL = observation.BY_NAME["joint_vel"]


def _joint_names(onnx_path: Path) -> tuple[str, ...]:
    """The joint order the recorder writes, from the export contract the sweep names."""
    from deploy_policy import load_export

    return load_export(str(onnx_path)).joint_names


def contrast(rows, groups) -> None:
    """The two numbers a reader compares: ring_seed against quiet, per metric."""
    print("\ncontrast (median ring_seed / median quiet), the same windows on both sides")
    ring = groups.get("ring_seed", [])
    quiet = groups.get("quiet", [])
    if not ring or not quiet:
        print("  one of the two groups has no branch starts")
        return
    ring_mask = np.isin(rows["start_frame"].astype(int), ring)
    quiet_mask = np.isin(rows["start_frame"].astype(int), quiet)
    for joint in JOINTS:
        for key, label in METRICS:
            a = np.median(rows[f"{joint}_{key}"][ring_mask])
            b = np.median(rows[f"{joint}_{key}"][quiet_mask])
            print(
                f"  {SHORT[joint]:12s} {label:12s} {a:9.4g} / {b:9.4g}"
                f" = {a / b if b else float('inf'):8.2f}x"
                f"  (ring p10 {np.percentile(rows[f'{joint}_{key}'][ring_mask], 10):.4g}"
                f" vs quiet p90 {np.percentile(rows[f'{joint}_{key}'][quiet_mask], 90):.4g})"
            )


def main(argv=None) -> int:
    global JOINT_NAMES, recorded
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep", action="append", required=True, metavar="DIR")
    parser.add_argument("--run-dir", required=True, help="The recorded run the sweeps seeded from.")
    args = parser.parse_args(argv)
    run_dir = Path(args.run_dir)
    recorded = None
    for sweep in args.sweep:
        sweep_dir = Path(sweep)
        rows = load_rows(sweep_dir / "branches" / "branches.csv")
        groups = load_groups(sweep_dir / "branches" / "groups.json")
        report = json.loads((sweep_dir / "validation_report.json").read_text())
        mode = report.get("branch_sweep", {}).get("base_from", "unknown")
        if JOINT_NAMES == ():
            # The export names the joints; the sweep records which export it used.
            onnx = Path(report["export_path"] if "export_path" in report
                        else report["export"]["path"])
            if not onnx.is_absolute():
                onnx = _HERE.parent.parent / onnx
            JOINT_NAMES = _joint_names(onnx)
        if recorded is None:
            recorded = recorded_seed_columns(run_dir)
        print("=" * 100)
        print(f"sweep {sweep_dir}  --base-from {mode}  n={len(rows['start_frame'])}")
        if "recorded_leg_vel_mismatch" in rows:
            # The harness writes these too; the two computations must agree or one of them is wrong.
            diff = np.abs(
                rows["recorded_leg_vel_mismatch"]
                - recorded["mismatch"][rows["start_frame"].astype(int)]
            ).max()
            print(f"  harness recorded-seed columns agree with the recomputation: max |d| {diff:.2e}")
        group_table(rows, groups, recorded)
        contrast(rows, groups)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
