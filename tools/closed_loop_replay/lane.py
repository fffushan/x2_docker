#!/usr/bin/env python3
"""One hardware run's a+t lane, read from the controller's evidence CSV.

The recorder writes one row per control tick with a fixed column schema; a row's
``true_observation_width`` says which policy produced it (0 before any policy,
102 for the 31-action standing/tennis-carry lanes, 112 for the deployed 29-action
tennis policy).  The a+t lane is therefore the contiguous block of rows whose
width is 112, and that block is bounded by the ``policy_switch`` and ``latch``
events in the event log.

Nothing here interprets the numbers: this module returns the recorded columns as
arrays in the recorder's own order, plus the two event timestamps, so the caller
can state what it used.
"""
from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

JOINT_COUNT = 31
ACTION_COUNT = 29
LANE_WIDTH = 112


@dataclass(frozen=True)
class Lane:
    """The a+t rows, one entry per recorded control tick."""

    run_dir: Path
    t_wall: np.ndarray  # (n,) seconds since the epoch
    t_mono: np.ndarray  # (n,) monotonic seconds
    quat_wxyz: np.ndarray  # (n, 4) pelvis IMU attitude
    ang_vel: np.ndarray  # (n, 3) pelvis IMU rate, rad/s
    joint_pos: np.ndarray  # (n, 31) measured joint position, rad
    joint_vel: np.ndarray  # (n, 31) measured joint velocity, rad/s
    joint_eff: np.ndarray  # (n, 31) measured joint effort
    cmd_eff: np.ndarray  # (n, 31) commanded effort from kp/kd and the target
    target: np.ndarray  # (n, 31) emitted position target
    published: np.ndarray  # (n, 31) published position command
    kp: np.ndarray  # (n, 31) published stiffness
    kd: np.ndarray  # (n, 31) published damping
    obs: np.ndarray  # (n, 112) the deployed policy's own input
    act: np.ndarray  # (n, 29) the raw action that input produced
    body_pos: np.ndarray  # (n, 3) RAW mocap body world position, m (robot_wx/wy/wz)
    body_quat_wxyz: np.ndarray  # (n, 4) RAW mocap body world attitude (robot_qw/qx/qy/qz)
    body_valid: np.ndarray  # (n,) bool: that row carries a finite robot_w* and robot_q* pose
    capture_stamp_us: np.ndarray  # (n,) the mocap sample's own capture stamp, usec (NaN if absent)
    action_age_us: np.ndarray  # (n,) age of that action when the row was written
    sensor_age_us: np.ndarray  # (n,) age of the joint/IMU sample when the row was written
    policy_identity: tuple[str, ...]

    @property
    def base_pos(self) -> np.ndarray:
        """Alias of ``body_pos``.  The column is the marker BODY, not the pelvis."""
        return self.body_pos

    @property
    def base_pos_valid(self) -> np.ndarray:
        """Alias of ``body_valid``."""
        return self.body_valid

    @property
    def n(self) -> int:
        return len(self.t_wall)

    @property
    def ball_term(self) -> np.ndarray:
        """The 12 recorded ``ball_hist_pelvis`` values, verbatim."""
        return self.obs[:, 100:112]

    @property
    def command(self) -> np.ndarray:
        """The 3 recorded ``command`` values the policy was given."""
        return self.obs[:, 97:100]

    @property
    def dt(self) -> np.ndarray:
        """Per-row control period from the monotonic clock, seconds."""
        return np.diff(self.t_mono, prepend=self.t_mono[0])


def _series(rows: list[list[str]], col: dict[str, int], prefix: str, count: int):
    return np.array(
        [[float(r[col[f"{prefix}{i}"]]) for i in range(count)] for r in rows]
    )


BODY_POS_COLUMNS = ("robot_wx", "robot_wy", "robot_wz")
"""The recorder's mocap BODY world position, metres, before the pelvis conversion."""

BODY_QUAT_COLUMNS = ("robot_qw", "robot_qx", "robot_qy", "robot_qz")
"""The recorder's mocap BODY world attitude, wxyz, before the pelvis conversion."""

CAPTURE_STAMP_COLUMN = "mocap_capture_stamp_us"
"""The capture stamp of the mocap sample this row used, microseconds."""


def _optional_float(text: str) -> float:
    """One CSV cell as a float, NaN when the cell is empty."""
    return float(text) if text else np.nan


def recorded_body_pose(
    col: dict[str, int], rows: list[list[str]]
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Read the raw mocap body pose per row, and whether each row's pose is usable.

    These columns are the marker BODY, not the pelvis: the recorder writes them "before the pelvis
    conversion" (``hardware_evidence.cc``), so a pelvis pose needs the deploy config's measured
    body -> pelvis transform (see ``mocap_frame``).  The columns are optional: an older recorder
    writes no ``robot_*``, a mocap dropout writes a value that is not finite, and a quaternion that
    is not normalisable is not a pose.  All three cases are reported, not repaired: a row that
    fails any of them gets a zero position, the identity attitude and ``False``, so the caller can
    fall back and say which rows it did that for.
    """
    n = len(rows)
    if not all(name in col for name in BODY_POS_COLUMNS + BODY_QUAT_COLUMNS):
        return (
            np.zeros((n, 3)),
            np.tile([1.0, 0.0, 0.0, 0.0], (n, 1)),
            np.zeros(n, dtype=bool),
        )
    pos = np.array(
        [[_optional_float(row[col[name]]) for name in BODY_POS_COLUMNS] for row in rows],
        dtype=np.float64,
    )
    quat = np.array(
        [[_optional_float(row[col[name]]) for name in BODY_QUAT_COLUMNS] for row in rows],
        dtype=np.float64,
    )
    norm = np.linalg.norm(quat, axis=1)
    valid = np.isfinite(pos).all(axis=1) & np.isfinite(norm) & (norm > 1e-9)
    pos[~valid] = 0.0
    quat[valid] /= norm[valid, None]
    quat[~valid] = np.array([1.0, 0.0, 0.0, 0.0])
    return pos, quat, valid


def recorded_capture_stamp(col: dict[str, int], rows: list[list[str]]) -> np.ndarray:
    """The capture stamp per row in microseconds, NaN where the column or the cell is absent."""
    if CAPTURE_STAMP_COLUMN not in col:
        return np.full(len(rows), np.nan)
    return np.array(
        [_optional_float(row[col[CAPTURE_STAMP_COLUMN]]) for row in rows], dtype=np.float64
    )


def read_events(run_dir: Path) -> list[dict]:
    path = next(iter(sorted(Path(run_dir).glob("events_*.jsonl"))), None)
    if path is None:
        return []
    with open(path) as handle:
        return [json.loads(line) for line in handle if line.strip()]


def lane_bounds(run_dir: Path) -> dict[str, float]:
    """Wall-clock times of the switch into the tennis policy and of the latch."""
    events = read_events(run_dir)
    bounds: dict[str, float] = {}
    for event in events:
        if event.get("event") == "policy_switch":
            bounds["switch_t"] = float(event["t"])
        if event.get("event") == "latch":
            bounds["latch_t"] = float(event["t"])
    return bounds


def load_lane(run_dir: str | Path, width: int = LANE_WIDTH) -> Lane:
    """Read the a+t lane (rows whose observation width is ``width``).

    Raises if the selected rows are not one contiguous block, because a split
    block would mean two engagements and one continuous replay would be a
    fabricated episode.
    """
    run_dir = Path(run_dir)
    samples = next(iter(sorted(run_dir.glob("samples_*.csv"))), None)
    if samples is None:
        raise FileNotFoundError(f"no samples_*.csv in {run_dir}")

    with open(samples, newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader)
        col = {name: i for i, name in enumerate(header)}
        selected = [r for r in reader if r[col["true_observation_width"]] == str(width)]
    if not selected:
        raise ValueError(f"{samples} has no rows with true_observation_width == {width}")

    indices = [int(r[col["control_tick"]]) for r in selected]
    steps = np.diff(indices)
    if np.any(steps <= 0):
        raise ValueError(
            "the selected rows are not in increasing control-tick order; refusing to "
            "treat a disordered block as one lane"
        )

    identities = tuple(sorted({r[col["active_policy_identity"]] for r in selected}))
    if len(identities) != 1:
        raise ValueError(f"the lane mixes policy identities {identities}")

    body_pos, body_quat, body_valid = recorded_body_pose(col, selected)
    lane = Lane(
        run_dir=run_dir,
        t_wall=np.array([float(r[col["t_wall"]]) for r in selected]),
        t_mono=np.array([float(r[col["t_mono"]]) for r in selected]),
        quat_wxyz=np.array(
            [
                [float(r[col[k]]) for k in ("quat_w", "quat_x", "quat_y", "quat_z")]
                for r in selected
            ]
        ),
        ang_vel=np.array(
            [
                [float(r[col[k]]) for k in ("ang_vel_x", "ang_vel_y", "ang_vel_z")]
                for r in selected
            ]
        ),
        joint_pos=_series(selected, col, "pos", JOINT_COUNT),
        joint_vel=_series(selected, col, "vel", JOINT_COUNT),
        joint_eff=_series(selected, col, "eff", JOINT_COUNT),
        cmd_eff=_series(selected, col, "cmd_eff", JOINT_COUNT),
        target=_series(selected, col, "tgt", JOINT_COUNT),
        published=_series(selected, col, "pub", JOINT_COUNT),
        kp=_series(selected, col, "kp", JOINT_COUNT),
        kd=_series(selected, col, "kd", JOINT_COUNT),
        obs=_series(selected, col, "obs", width),
        act=_series(selected, col, "act", ACTION_COUNT),
        body_pos=body_pos,
        body_quat_wxyz=body_quat,
        body_valid=body_valid,
        capture_stamp_us=recorded_capture_stamp(col, selected),
        action_age_us=np.array([float(r[col["action_age_us"]]) for r in selected]),
        sensor_age_us=np.array([float(r[col["sensor_age_us"]]) for r in selected]),
        policy_identity=identities,
    )
    return lane


def lane_report(lane: Lane) -> dict:
    """Facts about the lane a reader needs in order to judge the replay."""
    bounds = lane_bounds(lane.run_dir)
    gaps = np.diff(lane.t_mono)
    return {
        "run_dir": str(lane.run_dir),
        "frames": lane.n,
        "policy_identity": list(lane.policy_identity),
        "t_wall_span_s": float(lane.t_wall[-1] - lane.t_wall[0]),
        "t_mono_span_s": float(lane.t_mono[-1] - lane.t_mono[0]),
        "mean_dt_s": float(gaps.mean()),
        "min_dt_s": float(gaps.min()),
        "max_dt_s": float(gaps.max()),
        "nominal_dt_s": 0.02,
        "event_bounds": bounds,
        "lane_starts_after_switch_s": (
            float(lane.t_wall[0] - bounds["switch_t"]) if "switch_t" in bounds else None
        ),
        "lane_ends_before_latch_s": (
            float(bounds["latch_t"] - lane.t_wall[-1]) if "latch_t" in bounds else None
        ),
        "ball_term_all_zero_frames": int(
            np.count_nonzero(~np.any(lane.ball_term, axis=1))
        ),
        "ball_term_first_nonzero_frame": int(
            np.argmax(np.any(lane.ball_term, axis=1))
        ),
        "command_unique_rows": int(np.unique(lane.command, axis=0).shape[0]),
        "max_row_gap_s": float(gaps.max()),
        "recorded_body_pose": {
            "position_columns": list(BODY_POS_COLUMNS),
            "attitude_columns": list(BODY_QUAT_COLUMNS),
            "frame": "RAW motion-capture marker body, before the pelvis conversion; not the "
                     "pelvis, so it needs the deploy config's body -> pelvis transform",
            "valid_rows": int(lane.body_valid.sum()),
            "world_range_m": (
                [
                    [
                        float(lane.body_pos[lane.body_valid, axis].min()),
                        float(lane.body_pos[lane.body_valid, axis].max()),
                    ]
                    for axis in range(3)
                ]
                if lane.body_valid.any()
                else None
            ),
            "capture_stamp_us": {
                "column": CAPTURE_STAMP_COLUMN,
                "finite_rows": int(np.isfinite(lane.capture_stamp_us).sum()),
                "distinct_rows": (
                    int(
                        np.count_nonzero(
                            np.diff(lane.capture_stamp_us[np.isfinite(lane.capture_stamp_us)])
                            != 0.0
                        )
                    )
                    + 1
                    if np.isfinite(lane.capture_stamp_us).any()
                    else 0
                ),
                "note": "one stamp per ball/acquisition sample, not one per control row: "
                        "consecutive rows can share a stamp",
            },
        },
    }
