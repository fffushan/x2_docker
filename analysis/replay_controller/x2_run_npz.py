#!/usr/bin/env python3
"""Convert one X2 controller evidence run CSV into the replay tool's prepared format.

Input is ``samples_<run>.csv`` from the controller evidence writer
(``x2_rl_deploy_controller/src/hardware_evidence.cc``). The columns used here are:

===========  =========================================================
CSV column   Prepared field
===========  =========================================================
``pos<i>``   ``state_<group>_position`` (measured joint position)
``vel<i>``   ``state_<group>_velocity``
``eff<i>``   ``state_<group>_effort``
``pub<i>``   ``command_<group>_position`` (published target)
``cmd_eff``  ``command_<group>_effort``
``kp<i>``    ``command_<group>_stiffness``
``kd<i>``    ``command_<group>_damping``
===========  =========================================================

``command_<group>_velocity`` is zero because the run records no published target
velocity. ``tgt<i>`` is not used; it is the target before the controller rate
limiter, and the published target is what reached the robot. The torso quaternion
(``[w, x, y, z]``) and gyro become ``imu_torso_q`` / ``imu_torso_w``.

Joint index order is the controller ``PolicyMetadata::joint_names`` order. The
evidence writer fills ``pos<i>`` with
``board.joints[metadata_.joint_names[i]]``, so index 0 is the first policy joint.
The 31 names are the fixed controller order (leg, waist, arm, head); see
``x2_body_table_generated.h`` ``kJointNames``. This conversion splits that order
into the replay tool's ``leg``, ``waist``, ``arm`` and ``head`` groups and writes
the per-group name lists into ``summary.json`` ``joint_identity``.

Times are ``t_wall - t_wall[0]`` seconds and non-decreasing. The prepared origin is
zero and ``summary.json`` ``capture.t0`` is zero, so the replay loader's single
origin subtraction is a no-op and the loaded time axis is the relative one. The
absolute wall-clock origin is kept in ``capture.source_t_wall0`` for callers that
must map controller events onto this prepared series.

Run::

    python3 analysis/replay_controller/x2_run_npz.py \\
        --run ~/data/robot234_runs/RUN/samples_RUN.csv --out DIR
"""
from __future__ import annotations

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np

try:
    from .data import GROUP_ORDER
except ImportError:
    from data import GROUP_ORDER

# The controller's fixed joint order, split into replay groups. The order inside
# each group is the controller index order, not alphabetical.
JOINT_GROUPS: dict[str, tuple[str, ...]] = {
    "leg": (
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
        "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
        "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
        "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    ),
    "waist": ("waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"),
    "arm": (
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_yaw_joint", "left_wrist_pitch_joint",
        "left_wrist_roll_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_yaw_joint", "right_wrist_pitch_joint",
        "right_wrist_roll_joint",
    ),
    "head": ("head_yaw_joint", "head_pitch_joint"),
}
JOINT_NAMES: tuple[str, ...] = tuple(
    name for group in GROUP_ORDER for name in JOINT_GROUPS[group]
)
JOINT_INDEX = {name: index for index, name in enumerate(JOINT_NAMES)}

# Output field -> CSV column prefix. ``None`` means a constant zero column.
STATE_BLOCKS = {"position": "pos", "velocity": "vel", "effort": "eff"}
COMMAND_BLOCKS = {
    "position": "pub",
    "velocity": None,
    "effort": "cmd_eff",
    "stiffness": "kp",
    "damping": "kd",
}
FRONT_COLUMNS = (
    "t_wall", "quat_w", "quat_x", "quat_y", "quat_z",
    "ang_vel_x", "ang_vel_y", "ang_vel_z",
)
IMU_NAME = "torso"


def _block_indices(header: list[str], prefix: str, source: Path) -> list[int]:
    """Column indices of ``<prefix>0 .. <prefix>30``, checked as an exact set.

    A short or padded block is rejected instead of being accepted by position.
    """
    pattern = re.compile(rf"^{re.escape(prefix)}(\d+)$")
    found: dict[int, int] = {}
    for index, name in enumerate(header):
        match = pattern.match(name)
        if match:
            found[int(match.group(1))] = index
    expected = set(range(len(JOINT_NAMES)))
    if set(found) != expected:
        missing = sorted(expected - set(found))
        extra = sorted(set(found) - expected)
        detail = []
        if missing:
            detail.append("missing " + ", ".join(f"{prefix}{i}" for i in missing[:6]))
        if extra:
            detail.append("unexpected " + ", ".join(f"{prefix}{i}" for i in extra[:6]))
        raise ValueError(
            f"{source.name}: column block '{prefix}' has width {len(found)}, "
            f"expected {len(JOINT_NAMES)} ({'; '.join(detail)})"
        )
    return [found[i] for i in range(len(JOINT_NAMES))]


def _read_csv(source: Path) -> tuple[np.ndarray, dict[str, np.ndarray], dict[str, np.ndarray]]:
    """Return absolute ``t_wall``, one array per CSV block, and the IMU arrays."""
    with source.open(newline="") as handle:
        reader = csv.reader(handle)
        try:
            header = next(reader)
        except StopIteration:
            raise ValueError(f"{source}: empty CSV, no header") from None
        rows = [row for row in reader if row]
    if not rows:
        raise ValueError(f"{source}: CSV has a header but no samples")
    missing_front = [name for name in FRONT_COLUMNS if name not in header]
    if missing_front:
        raise ValueError(
            f"{source.name}: missing required column(s) {', '.join(missing_front)}"
        )
    position = {name: header.index(name) for name in FRONT_COLUMNS}

    for index, row in enumerate(rows):
        if len(row) != len(header):
            raise ValueError(
                f"{source.name}: data row {index + 2} has {len(row)} fields, "
                f"header has {len(header)}"
            )
    prefixes = sorted({*STATE_BLOCKS.values(), *(v for v in COMMAND_BLOCKS.values() if v)})
    columns: dict[str, list[int]] = {
        prefix: _block_indices(header, prefix, source) for prefix in prefixes
    }

    def take(row: list[str], indices: list[int], name: str) -> list[float]:
        values = [float(row[i]) for i in indices]
        if not all(np.isfinite(values)):
            raise ValueError(f"{source.name}: column block '{name}' has a non-finite value")
        return values

    arrays: dict[str, np.ndarray] = {}
    for prefix, indices in columns.items():
        arrays[prefix] = np.array(
            [take(row, indices, prefix) for row in rows], dtype=np.float64
        )
    t_abs = np.array([float(row[position["t_wall"]]) for row in rows], dtype=np.float64)
    if not np.all(np.isfinite(t_abs)):
        raise ValueError(f"{source.name}: t_wall has a non-finite value")
    steps = np.diff(t_abs)
    if np.any(steps < 0):
        index = int(np.argmax(steps < 0))
        raise ValueError(
            f"{source.name}: t_wall goes backwards between CSV rows {index + 2} and "
            f"{index + 3}: {t_abs[index]!r} -> {t_abs[index + 1]!r}"
        )
    imu = {
        name: np.array([float(row[position[name]]) for row in rows], dtype=np.float64)
        for name in FRONT_COLUMNS
    }
    return t_abs, arrays, imu


def build_prepared(source: Path, zero_command_effort: bool = False) -> tuple[dict[str, np.ndarray], dict]:
    """Build prepared arrays and summary metadata for one run CSV."""
    source = Path(source).expanduser()
    if not source.is_file():
        raise FileNotFoundError(f"no such run CSV: {source}")
    t_abs, values, imu = _read_csv(source)
    t_rel = t_abs - t_abs[0]

    arrays: dict[str, np.ndarray] = {}
    for group in GROUP_ORDER:
        indices = [JOINT_INDEX[name] for name in JOINT_GROUPS[group]]
        for kind, blocks in (("state", STATE_BLOCKS), ("command", COMMAND_BLOCKS)):
            arrays[f"{kind}_{group}_t"] = t_rel
            for field, csv_name in blocks.items():
                if csv_name is None:
                    data = np.zeros((len(t_rel), len(indices)), dtype=np.float64)
                else:
                    data = values[csv_name][:, indices]
                arrays[f"{kind}_{group}_{field}"] = np.asarray(data, dtype=np.float32)
    if zero_command_effort:
        # On hardware the published effort is zero: the only torque is the firmware's
        # proportional-derivative law, using the published position, zero velocity, and the
        # published stiffness/damping.  CSV cmd_eff is the controller's own PD evaluation against
        # the MEASURED state, so passing it through makes the replay apply the PD law twice.
        for group in GROUP_ORDER:
            arrays[f"command_{group}_effort"] = np.zeros_like(arrays[f"command_{group}_effort"])
    arrays[f"imu_{IMU_NAME}_t"] = t_rel
    arrays[f"imu_{IMU_NAME}_q"] = np.asarray(
        np.column_stack([imu["quat_w"], imu["quat_x"], imu["quat_y"], imu["quat_z"]]),
        dtype=np.float32,
    )
    arrays[f"imu_{IMU_NAME}_w"] = np.asarray(
        np.column_stack([imu["ang_vel_x"], imu["ang_vel_y"], imu["ang_vel_z"]]),
        dtype=np.float32,
    )

    run_id = source.stem.removeprefix("samples_")
    summary = {
        "scope": "prepared replay input converted from one controller evidence run",
        "capture": {
            "t0": 0.0,
            "t1": float(t_rel[-1]),
            "origin": "first CSV row; prepared npz times are t_wall - t_wall[0]",
            "source": str(source.resolve()),
            "run_id": run_id,
            "source_t_wall0": float(t_abs[0]),
            "source_t_wall1": float(t_abs[-1]),
            "samples": int(len(t_abs)),
            "timing": "CSV t_wall; prepared times are t_wall - t_wall[0]",
            "control_period_s": float(np.median(np.diff(t_abs))) if len(t_abs) > 1 else None,
        },
        "joint_identity": {
            group: {"names": list(JOINT_GROUPS[group])} for group in GROUP_ORDER
        },
        "mapping": {
            **{f"state.{field}": f"CSV {name}" for field, name in STATE_BLOCKS.items()},
            **{
                f"command.{field}": ("constant 0" if name is None else f"CSV {name}")
                for field, name in COMMAND_BLOCKS.items()
            },
            "imu_torso_q": "CSV quat_w, quat_x, quat_y, quat_z",
            "imu_torso_w": "CSV ang_vel_x, ang_vel_y, ang_vel_z",
        },
        "imu": {IMU_NAME: {"frame_id": "pelvis"}},
        "limitations": [
            "Command velocity is not recorded and is written as zero.",
            "command.<group>.effort is CSV cmd_eff. The evidence writer computes cmd_eff as "
            "kp*(target - measured q) + kd*(0 - measured dq); the published effort field "
            "itself is zero.",
            "The CSV samples the published command at about 50 Hz; the firmware loop is faster.",
            "Recorded times are evidence-row timestamps, not firmware actuation timestamps.",
        ],
    }
    if zero_command_effort:
        summary["limitations"].append(
            "command.<group>.effort is forced to zero (--no-command-effort). The physical command "
            "on the robot carries no feedforward effort, so the sim torque is the PD law only."
        )
    return arrays, summary


def write_prepared(arrays: dict[str, np.ndarray], summary: dict, out: Path) -> Path:
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "series.npz", **arrays)
    (out / "summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n"
    )
    return out / "series.npz"


def convert_run(source: Path, out: Path, zero_command_effort: bool = False) -> tuple[Path, dict]:
    """Convert one CSV into ``out/series.npz`` and ``out/summary.json``."""
    arrays, summary = build_prepared(source, zero_command_effort=zero_command_effort)
    npz_path = write_prepared(arrays, summary, out)
    return npz_path, summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", type=Path, required=True, help="controller samples_<run>.csv")
    parser.add_argument("--out", type=Path, required=True, help="prepared output directory")
    parser.add_argument("--no-command-effort", action="store_true",
                        help="zero command effort: the PD law is then applied once, as on the robot")
    args = parser.parse_args()
    try:
        npz_path, summary = convert_run(args.run, args.out, zero_command_effort=args.no_command_effort)
    except (ValueError, FileNotFoundError) as exc:
        parser.error(str(exc))
    capture = summary["capture"]
    print(
        f"Wrote {npz_path}: {capture['samples']} samples, "
        f"t_wall0={capture['source_t_wall0']:.6f}, duration={capture['t1']:.3f}s"
    )
    for group in GROUP_ORDER:
        print(f"  {group}: {len(JOINT_GROUPS[group])} joints")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
