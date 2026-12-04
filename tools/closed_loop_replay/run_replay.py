#!/usr/bin/env python3
"""Closed-loop replay of one hardware tennis run inside the training simulator.

The recorded a+t lane is replayed frame by frame: the observation's ball term is
copied verbatim out of the log, the other six terms are assembled from the
simulator's own state, the deployed ONNX policy is run outside the environment, and
the deploy controller's target pipeline (scale, default pose, hold pose, engagement
blend, 2 rad/s slew limit with its exempt joints) turns the action into the joint
target the physics is given.

Two validations run first and their numbers are printed before anything is
replayed:

**A -- observation builder.**  The 100 non-ball values are rebuilt from the
recorded joint and base state and differenced against the recorded ``obs0..99``,
per term group.

**B -- action mapping.**  The policy is run on the recorded 112-wide observation,
and the resulting target is differenced against the recorded ``tgt`` and ``pub``,
per joint.

Run it with the mjlab interpreter, because the simulator is built from it::

  /home/agiuser/projects/mjlab/.venv/bin/python \
    tools/closed_loop_replay/run_replay.py \
    --run-dir /home/agiuser/data/robot234_runs/20261111T041336Z

Outputs go to ``<run-dir>/closed_loop_replay/`` unless ``--output-dir`` says
otherwise: ``per_joint.csv``, ``per_frame.csv``, ``trajectories.npz``,
``joint_compare.png`` and ``report.json``.
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from scipy.signal import butter, filtfilt

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import actuator_work  # noqa: E402
import compare  # noqa: E402
import deploy_policy  # noqa: E402
import mocap_frame  # noqa: E402
import observation  # noqa: E402
import sim_env  # noqa: E402
import sole_plane  # noqa: E402
from deploy_policy import (  # noqa: E402
    DEFAULT_CONFIG,
    DEFAULT_ONNX,
    OnnxActor,
    TargetMapper,
    build_adapter_target,
    expected_gains,
    load_deploy_config,
    load_export,
)
from lane import lane_report, load_lane  # noqa: E402


def _trim_lane_to_ball(lane, min_norm: float = 0.01):
    """Drop the leading frames whose recorded ball is zero-filled.

    The first a+t frame carries a zero ``ball_hist_pelvis``: the lane opened before any mocap
    sample had arrived.  Seeding simulator state from that frame puts the ball at the pelvis
    origin, which is not where the ball was, so a ball-seeded run starts at the first frame that
    actually carries a position.  Joints, attitude and ball then come from the same instant.
    """
    import dataclasses

    norms = np.linalg.norm(lane.ball_term[:, 0:3], axis=1)
    valid = np.nonzero(norms > min_norm)[0]
    if len(valid) == 0:
        raise SystemExit("the recorded lane carries no ball sample; nothing to seed")
    start = int(valid[0])
    if start == 0:
        return lane, 0
    sliced = {}
    for field in dataclasses.fields(lane):
        value = getattr(lane, field.name)
        sliced[field.name] = value[start:] if isinstance(value, np.ndarray) else value
    return type(lane)(**sliced), start


def _slice_lane(lane, start: int):
    """Drop the leading ``start`` rows, keeping every array column aligned.

    The row that becomes row 0 supplies the whole initial condition: joints, attitude,
    angular rate, base height and the seeded ball.  Nothing before it is used.
    """
    import dataclasses

    if start <= 0:
        return lane, 0
    if start >= lane.n:
        raise SystemExit(f"--start-frame {start} is past the last lane row ({lane.n - 1})")
    sliced = {}
    for field in dataclasses.fields(lane):
        value = getattr(lane, field.name)
        sliced[field.name] = value[start:] if isinstance(value, np.ndarray) else value
    return type(lane)(**sliced), start


def _quat_matrix(q_wxyz: np.ndarray) -> np.ndarray:
    """Rotation matrix of a (w, x, y, z) quaternion, normalised first."""
    w, x, y, z = np.asarray(q_wxyz, dtype=np.float64) / np.linalg.norm(q_wxyz)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


BRANCH_JOINTS = (
    "left_knee_joint",
    "right_knee_joint",
    "left_hip_roll_joint",
    "right_hip_roll_joint",
    "left_hip_yaw_joint",
    "right_hip_yaw_joint",
    "left_ankle_roll_joint",
    "right_ankle_roll_joint",
)
"""The joints a branch reports: the ones an oscillation shows up in first."""

BRANCH_MIDDLE_S = (0.3, 1.0)
"""The settled window inside a branch, in seconds from its start."""

BRANCH_FINAL_S = 0.2
"""The tail of a branch whose velocity RMS is the sustained level it ends at."""

BRANCH_BAND_HZ = (4.0, 12.0)
"""The band the drone sits in, in Hz."""

BRANCH_PEAK_JOINTS = ("right_knee_joint", "right_hip_roll_joint")
BRANCH_RING_BAND_HZ = (4.0, 6.0)
"""The band the ring amplitude is measured in.

On 2026-11-22 the operator defined ringing as "small joint angle alternations at relatively high
frequency", which separates it from the 0.2-0.4 rad swing of a strike response.  A broadband velocity
RMS mixes the two: kd7 and p4 scored 1.83 and 1.67 rad/s on it and still behaved differently on the
robot.  This band is the same one used on the hardware lanes, so a branch and a recorded run report
the same quantity."""
"""The joints whose per-branch peak frequency is reported, in Hz."""

BRANCH_PEAK_BAND_HZ = (3.0, 15.0)
"""The band the peak is searched in.  Wider than ``BRANCH_BAND_HZ`` so a peak outside the
scored band is still reported; the peak carries the window's own bin width, which for the 0.7 s
window at 20 ms is 1.43 Hz, so it is a bin index, not an interpolated frequency."""

FAITHFULNESS_LEG_JOINTS = (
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
"""The 12 leg joints the seeded-target residual is reported over."""

FAITHFULNESS_ARM_JOINTS = tuple(
    f"{side}_{segment}_joint"
    for side in ("left", "right")
    for segment in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                    "wrist_yaw", "wrist_pitch", "wrist_roll")
)
"""The 14 arm joints the seeded-target residual is reported over."""

BRANCH_KNEE_WINDOWS_S = (
    ("0_0p1s", 0.0, 0.1),
    ("0p1_0p3s", 0.1, 0.3),
    ("0p3_0p8s", 0.3, 0.8),
    ("0p8_1p0s", 0.8, 1.0),
)
"""Right-knee velocity RMS windows inside a branch, in seconds from its start.  They split the
0.3-1.0 s reporting window into an early and a late part and add the two windows before it, so a
level that is only a tick-0 kick shows up as a first-window number and nothing else."""

BRANCH_LAST_WINDOW_S = 0.5
"""The length of the lane tail the ``last_0p5s`` group covers."""

PROBE_ROW = 200
"""The lane row printed on its own, because it is the row an independent probe used."""


def _band_share(signal: np.ndarray, dt: float, band=BRANCH_BAND_HZ) -> float:
    """Share of the signal's power that lies inside ``band``.

    The window's own periodogram: mean removed, then ``|rfft|^2`` summed inside the band over
    the sum above DC.  The frequency resolution is ``1 / (len * dt)``, which for the 0.7 s
    window at 20 ms is 1.4 Hz; that is reported as it is, not interpolated.
    """
    centred = np.asarray(signal, dtype=np.float64) - np.mean(signal)
    power = np.abs(np.fft.rfft(centred)) ** 2
    freqs = np.fft.rfftfreq(len(centred), dt)
    total = float(power[1:].sum())
    if total <= 0.0:
        return 0.0
    return float(power[(freqs >= band[0]) & (freqs <= band[1])].sum()) / total


def _peak_frequency(
    signal: np.ndarray, dt: float, band=BRANCH_PEAK_BAND_HZ
) -> tuple[float, float]:
    """The strongest in-band frequency of ``signal``, and the bin width it was read at.

    Same periodogram as ``_band_share``: mean removed, ``|rfft|^2``, bins at
    ``1 / (len * dt)``.  No interpolation between bins, so the answer is quantised by the
    returned bin width and the report says so.  A signal with no power in the band returns
    0.0 Hz.
    """
    centred = np.asarray(signal, dtype=np.float64) - np.mean(signal)
    power = np.abs(np.fft.rfft(centred)) ** 2
    freqs = np.fft.rfftfreq(len(centred), dt)
    bin_hz = float(freqs[1] - freqs[0]) if len(freqs) > 1 else float("nan")
    inside = (freqs >= band[0]) & (freqs <= band[1])
    if not inside.any() or power[inside].max() <= 0.0:
        return 0.0, bin_hz
    return float(freqs[inside][int(np.argmax(power[inside]))]), bin_hz


def _branch_metrics(
    joint_vel: np.ndarray,
    joint_pos: np.ndarray,
    raw_action: np.ndarray,
    joint_names: tuple[str, ...],
    dt: float,
) -> dict[str, float]:
    """The per-joint numbers one branch reports, keyed by their CSV column name."""
    fps = 1.0 / dt
    middle = slice(
        int(round(BRANCH_MIDDLE_S[0] * fps)), int(round(BRANCH_MIDDLE_S[1] * fps))
    )
    span = int(round(BRANCH_FINAL_S * fps))
    final = slice(len(joint_vel) - span, len(joint_vel))
    index = {name: i for i, name in enumerate(joint_names)}
    missing = [name for name in BRANCH_JOINTS + BRANCH_PEAK_JOINTS if name not in index]
    if missing:
        raise ValueError(f"the joint list carries no {missing}")
    metrics: dict[str, float] = {}
    for name in BRANCH_JOINTS:
        series = np.asarray(joint_vel[:, index[name]], dtype=np.float64)
        window = series[middle]
        metrics[f"{name}_vel_rms_0p3_1p0s"] = float(np.sqrt(np.mean(window**2)))
        metrics[f"{name}_share_4_12hz"] = _band_share(window, dt)
        metrics[f"{name}_vel_rms_final_0p2s"] = float(np.sqrt(np.mean(series[final] ** 2)))
    for name in BRANCH_PEAK_JOINTS:
        peak_hz, bin_hz = _peak_frequency(
            np.asarray(joint_vel[:, index[name]], dtype=np.float64)[middle], dt
        )
        metrics[f"{name}_peak_hz_3_15"] = peak_hz
        metrics[f"{name}_peak_bin_hz"] = bin_hz
    # Ring amplitude: the 4-6 Hz component of the joint ANGLE, as a half peak-to-peak.  Zero-phase
    # forward-backward filtering keeps every feature at the row it came from, and the mean is removed
    # first so the strike response's swing cannot leak in through the DC term.
    for name in BRANCH_JOINTS:
        series = np.asarray(joint_pos[middle][:, index[name]], dtype=np.float64)
        if series.size < 8 or not np.isfinite(series).all():
            metrics[f"{name}_ring_amp_rad"] = float("nan")
            continue
        sos_b, sos_a = butter(
            3,
            [BRANCH_RING_BAND_HZ[0] / (0.5 * fps), BRANCH_RING_BAND_HZ[1] / (0.5 * fps)],
            btype="band",
        )
        band = filtfilt(sos_b, sos_a, series - series.mean())
        metrics[f"{name}_ring_amp_rad"] = float(0.5 * np.ptp(band))
    knee = np.asarray(joint_vel[:, index["right_knee_joint"]], dtype=np.float64)
    for label, start_s, stop_s in BRANCH_KNEE_WINDOWS_S:
        segment = knee[
            int(round(start_s * fps)) : int(round(stop_s * fps))
        ]
        metrics[f"right_knee_joint_vel_rms_{label}"] = float(
            np.sqrt(np.mean(segment**2))
        )
    metrics["max_abs_action"] = float(np.abs(raw_action).max())
    return metrics


def _parse_span(value: str) -> tuple[int, int]:
    """Parse a ``START:END`` lane row span."""
    parts = value.split(":")
    if len(parts) != 2:
        raise SystemExit(f"--branch-frames {value}: expected START:END")
    try:
        return int(parts[0]), int(parts[1])
    except ValueError as error:
        raise SystemExit(f"--branch-frames {value}: {error}") from error


def _position_velocity(
    pos: np.ndarray, t_mono: np.ndarray, valid: np.ndarray
) -> np.ndarray:
    """First-order finite difference of ``pos`` over the lane's own clock, per row.

    The lane's rows are not evenly spaced (mean 20.6 ms, 20.04-21.35 ms on the m6 lane), so each
    difference is divided by the time between the two rows it uses, not by a nominal 20 ms.  A
    row whose own triple is not usable gets zero velocity, and a neighbour that is not usable is
    dropped in favour of a one-sided difference, so one dropped mocap sample cannot put a spike
    into a branch's seed.
    """
    pos = np.asarray(pos, dtype=np.float64)
    t = np.asarray(t_mono, dtype=np.float64)
    ok = np.asarray(valid, dtype=bool)
    n = len(t)
    index = np.arange(n)
    previous = np.clip(index - 1, 0, n - 1)
    following = np.clip(index + 1, 0, n - 1)
    has_previous = ok & np.roll(ok, 1) & (index > 0) & (t - t[previous] > 1e-9)
    has_following = ok & np.roll(ok, -1) & (index < n - 1) & (t[following] - t > 1e-9)
    both = has_previous & has_following
    ahead = has_following & ~has_previous
    behind = has_previous & ~has_following
    velocity = np.zeros_like(pos)
    velocity[both] = (pos[following[both]] - pos[previous[both]]) / (
        (t[following[both]] - t[previous[both]])[:, None]
    )
    velocity[ahead] = (pos[following[ahead]] - pos[ahead]) / (
        (t[following[ahead]] - t[ahead])[:, None]
    )
    velocity[behind] = (pos[behind] - pos[previous[behind]]) / (
        (t[behind] - t[previous[behind]])[:, None]
    )
    return velocity


def _base_state_from_lane(lane) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per lane row: the recorded base world position, its finite difference, and the flag.

    The record carries ``robot_wx/wy/wz``, the mocap pelvis world position; ``obs_consistency.md``
    rebuilds the recorded ball term from the same columns to about 1 mm, so they are a real pelvis
    track and not a relabelled duplicate of something else.  ``valid`` is false on a row whose
    triple is absent or not finite, and the caller then falls back to the sole-plane FK height at
    ``(0, 0)`` with zero linear velocity.
    """
    pos = np.asarray(lane.base_pos, dtype=np.float64)
    valid = np.asarray(lane.base_pos_valid, dtype=bool)
    return pos, _position_velocity(pos, lane.t_mono, valid), valid


def _previous_action_seed_row(row: int) -> int:
    """The lane row whose raw action seeds a branch at ``row``.

    The actor's ``actions`` term at row ``k`` is row ``k-1``'s raw action (``obs_consistency.md``
    §4.5: bit-exact on 247/254 m6 rows), so a branch whose first row is ``row`` must see
    ``lane.act[row - 1]``.  Row 0 has no earlier row in the lane, so it keeps ``lane.act[0]``.
    """
    return max(int(row) - 1, 0)


GRAVITY_TERM = observation.BY_NAME["projected_gravity"]


def _gravity_seed_residual(
    seeded_gravity: np.ndarray, recorded_obs_row: np.ndarray
) -> dict[str, float]:
    """|seeded projected_gravity - recorded obs3..5|, and the same after a 180 deg yaw relabel.

    The actor's first input carries the gravity rebuilt from the seeded attitude, while the robot's
    carried the logged value.  ``obs_consistency.md`` §4.1 says a fixed 179.93 deg yaw makes the
    logged value agree with a rebuild from ``quat_*``; the second number is that relabelling
    (pelvis x and y negated), so the pair says whether the seeded attitude needs it or already
    carries it.
    """
    recorded = np.asarray(recorded_obs_row, dtype=np.float64)[
        GRAVITY_TERM.start : GRAVITY_TERM.stop
    ]
    gravity = np.asarray(seeded_gravity, dtype=np.float64)
    yaw_180 = gravity * np.array([-1.0, -1.0, 1.0])
    return {
        "seeded_gravity_residual_norm": float(np.linalg.norm(gravity - recorded)),
        "seeded_gravity_residual_yaw180_norm": float(np.linalg.norm(yaw_180 - recorded)),
    }


def _target_seed_residual(
    emitted_target: np.ndarray, recorded_target: np.ndarray, joint_names: tuple[str, ...]
) -> dict[str, float]:
    """|first emitted target - recorded tgt at the same row|, over the legs and the arms.

    This is the faithfulness check: with the engagement blend disarmed, the branch's first target
    is the direct action-to-target map of the action the seeded observation produces, so a small
    residual means the branch begins where the robot was commanded, and a large one means the
    seeded observation still differs from the one the robot acted on.
    """
    diff = np.abs(np.asarray(emitted_target, dtype=np.float64) - np.asarray(recorded_target, np.float64))
    index = {name: i for i, name in enumerate(joint_names)}
    out: dict[str, float] = {}
    for label, names in (("legs12", FAITHFULNESS_LEG_JOINTS), ("arms", FAITHFULNESS_ARM_JOINTS)):
        missing = [name for name in names if name not in index]
        if missing:
            raise ValueError(f"the joint list carries no {missing}")
        values = diff[[index[name] for name in names]]
        out[f"tgt0_residual_{label}_median"] = float(np.median(values))
        out[f"tgt0_residual_{label}_max"] = float(values.max())
    return out


def _branch_base_state(
    row: int,
    fk_height: float,
    base_pos: np.ndarray,
    base_vel: np.ndarray,
    recorded: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, int, float]:
    """The base state one branch is reset to, and the two numbers it reports about it.

    ``(0, 0, FK height)`` with a zero linear velocity is the fallback, used only when the row's
    recorded pelvis triple is absent or not finite; it is also what every branch used before the
    record's pelvis track was read.  ``base_height_minus_recorded_m`` is NaN on a fallback row,
    because that row has no recorded height to difference against.
    """
    if recorded[row]:
        return (
            np.asarray(base_pos[row], dtype=np.float64).copy(),
            np.asarray(base_vel[row], dtype=np.float64).copy(),
            1,
            float(fk_height - base_pos[row, 2]),
        )
    return (
        np.array([0.0, 0.0, float(fk_height)], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        0,
        float("nan"),
    )


GRAVITY_SIM_FRAME = np.array([0.0, 0.0, -1.0])
"""Gravity direction in the simulator's own frame: normal to its ground plane."""

FLOOR_DATUM_FITTED = "fitted"
"""The floor datum is ONE constant fitted to the lane: ``floor_z = median over the lane's rows of
(p_WP.z - sole-plane FK height)``.  This is a level-floor datum in the capture world's vertical and
it is FITTED, not physical: it is chosen so this lane's own soles sit on the simulator's ground.
It is the datum the physics is seeded on, because a diagnostic whose two arms differ by a constant
height offset would be comparing datum shifts, not seeds."""

FLOOR_DATUM_SURVEYED = "surveyed"
"""The floor datum is the SURVEYED PLANE ``n . p = d`` (fit.json, 0.4224 deg off vertical), so the
seeded height is the signed height above the floor as it was measured.  Reported beside the fitted
datum; on this lane the plane sits 5.7 mm above the FK sole plane, which starts the feet 7.5 mm
inside the simulator's ground."""


def _gravity_direction(rotation_align: np.ndarray, convention: str) -> np.ndarray:
    """The world-frame gravity DIRECTION the convention names, unit.

    ``sim_z`` is ``(0, 0, -1)``: whatever the floor's tilt, gravity is normal to it.  This is the
    vector the actor's ``projected_gravity`` term has always assumed.

    ``mocap_vertical`` is ``R_align @ (0, 0, -1)``: the capture world's own vertical, carried
    through the floor alignment.  The survey puts the fitted floor 0.42 deg off that vertical, so
    under this convention the physics integrates a gravity that is not normal to the sim's ground
    plane, and the actor term is given the same vector so the two agree by construction.
    """
    if convention == mocap_frame.GRAVITY_SIM_Z:
        return GRAVITY_SIM_FRAME.copy()
    if convention == mocap_frame.GRAVITY_MOCAP_VERTICAL:
        return rotation_align @ GRAVITY_SIM_FRAME
    raise SystemExit(
        f"gravity convention {convention!r}: choose from "
        f"{mocap_frame.GRAVITY_SIM_Z!r} or {mocap_frame.GRAVITY_MOCAP_VERTICAL!r}"
    )


def _gravity_convention_table(
    lane,
    rotation_align: np.ndarray,
    rotation_mocap_world: np.ndarray,
    rotation_imu: np.ndarray,
    dpsi_rad: np.ndarray,
) -> dict[str, dict]:
    """The seeded projected_gravity against the recorded obs3..6, for all four combinations.

    The four are the two attitude options crossed with the two gravity conventions.  A branch's
    actor input carries the gravity of the attitude it was seeded with, so this table states what
    each combination would feed, without stepping the simulator.
    """
    recorded = np.asarray(lane.obs[:, observation.BY_NAME["projected_gravity"].start :
                                  observation.BY_NAME["projected_gravity"].stop], dtype=np.float64)
    attitudes = {
        mocap_frame.ATTITUDE_FULL_MOCAP: (
            mocap_frame.aligned_rotations(rotation_align, rotation_mocap_world),
            np.zeros(len(dpsi_rad)),
        ),
        mocap_frame.ATTITUDE_IMU_HEADING: mocap_frame.heading_aligned_rotations(
            rotation_align, rotation_mocap_world, rotation_imu, dpsi_rad
        ),
    }
    table: dict[str, dict] = {}
    for attitude, (rotations, _) in attitudes.items():
        quat = mocap_frame.quat_wxyz_from_matrices(rotations)
        for convention in (mocap_frame.GRAVITY_SIM_Z, mocap_frame.GRAVITY_MOCAP_VERTICAL):
            seeded = observation.projected_gravity_from_quat(
                quat, _gravity_direction(rotation_align, convention)
            )
            residual = np.linalg.norm(seeded - recorded, axis=1)
            table[f"{attitude}+{convention}"] = {
                "attitude": attitude,
                "gravity": convention,
                "residual_norm": _distribution(residual),
            }
    return table


def _mocap_seed_plan(lane, args) -> dict:
    """Per-row base state in the simulator's world, built from the RAW mocap body columns.

    The construction, in the order the code applies it:

    1. body -> pelvis, ``src/mocap_frame_check.cc``: ``R_WP = R_WB R_PB^T``,
       ``p_WP = p_WB - R_WP t_PB``, with ``R_PB`` / ``t_PB`` from the deploy YAML.
    2. floor: the surveyed plane ``n . p = d``; ``R_align`` is the minimal rotation taking ``n`` to
       ``+z``, and ``p_ref`` is the lane's first row projected ONTO the plane, so
       ``R_align (p_W - p_ref)`` has z equal to the signed height above the floor for every row.
    3. base attitude, two options (``--mocap-attitude``): the mocap pelvis attitude itself, or the
       IMU tilt with the mocap heading (``R_align Rz(dpsi) R_IMU``).
    4. base velocity: central difference of ``p_WP`` over DISTINCT capture stamps, then into the
       aligned world.  A capture stamp can repeat on consecutive control rows, so the difference
       is taken frame against frame, not row against row.
    5. base angular velocity: ``R_align R_WP gyro_body``.

    Everything is returned per row plus a JSON-ready statement of what was used, including the two
    FLOOR DATUM predictions, which are reported side by side and not conflated.
    """
    transform = mocap_frame.load_body_to_pelvis(args.deploy_config)
    plane = mocap_frame.load_floor_plane(args.floor_fit)
    rotation_align = mocap_frame.alignment_rotation(plane.normal)
    axis, angle_deg = mocap_frame.alignment_axis_angle_deg(plane.normal)
    valid = np.asarray(lane.body_valid, dtype=bool)
    pos_pelvis, quat_pelvis = mocap_frame.pelvis_pose_from_body(
        lane.body_pos, lane.body_quat_wxyz, transform
    )
    rotation_mocap_world = mocap_frame.matrices_from_quat_wxyz(quat_pelvis)
    height = plane.height(pos_pelvis)
    reference = mocap_frame.plane_reference(plane, pos_pelvis[0])
    aligned_pos = mocap_frame.aligned_positions(rotation_align, pos_pelvis, reference)

    velocity_mocap_world, velocity_stats = mocap_frame.stamp_velocity(
        pos_pelvis, lane.capture_stamp_us, valid
    )
    if not velocity_stats["usable"]:
        velocity_mocap_world = _position_velocity(pos_pelvis, lane.t_mono, valid)
        velocity_stats = {
            **velocity_stats,
            "clock": "t_mono FALLBACK: the capture stamps do not form usable distinct frames",
        }
    linear_velocity = velocity_mocap_world @ rotation_align.T
    angular_velocity = (
        mocap_frame.world_angular_velocity(quat_pelvis, lane.ang_vel) @ rotation_align.T
    )

    rotation_imu = mocap_frame.matrices_from_quat_wxyz(lane.quat_wxyz)
    dpsi = mocap_frame.heading_difference(
        rotation_align, rotation_mocap_world, rotation_imu
    )
    dpsi_used = dpsi
    if args.mocap_heading == mocap_frame.HEADING_FIXED:
        fixed = float(np.median(dpsi[valid])) if valid.any() else float(np.median(dpsi))
        dpsi_used = np.full(len(dpsi), fixed)
    if args.mocap_attitude == mocap_frame.ATTITUDE_FULL_MOCAP:
        rotation_seed = mocap_frame.aligned_rotations(rotation_align, rotation_mocap_world)
        heading_residual = np.zeros(len(dpsi))
    else:
        rotation_seed, heading_residual = mocap_frame.heading_aligned_rotations(
            rotation_align, rotation_mocap_world, rotation_imu, dpsi_used
        )
    quat_seed = mocap_frame.quat_wxyz_from_matrices(rotation_seed)

    # The FK sole plane per row, from the model's own chain: this is the same kinematics the
    # simulator's foot spheres approximate, so the two datum predictions below are statements about
    # the DATUM, not about the robot.
    chain = sole_plane.Chain(str(sole_plane.CHAIN_PATH))
    soles = np.stack(
        [sole_plane.sole_points_in_pelvis(chain, row) for row in lane.joint_pos]
    )
    soles_world = pos_pelvis[:, None, :] + np.einsum(
        "nij,nfj->nfi", rotation_mocap_world, soles
    )
    gap_plane = (soles_world @ plane.normal - plane.offset_m).min(axis=1)
    gap_level = soles_world[:, :, 2].min(axis=1)
    fitted_floor_z = float(np.median(gap_level))
    gap_fitted = gap_level - fitted_floor_z
    z_seed_fitted = pos_pelvis[:, 2] - fitted_floor_z
    # Which datum drives the seeded base HEIGHT.  The horizontal part is the aligned offset from
    # the lane's first row either way; only z changes, because the two datums disagree about where
    # the floor is by the plane-vs-sole-plane offset (5.7 mm on this lane).
    if args.floor_datum == FLOOR_DATUM_FITTED:
        sim_pos = np.column_stack([aligned_pos[:, 0], aligned_pos[:, 1], z_seed_fitted])
    else:
        sim_pos = np.column_stack([aligned_pos[:, 0], aligned_pos[:, 1], height])

    gravity_convention = args.gravity_world
    gravity_direction = _gravity_direction(rotation_align, gravity_convention)
    gravity_table = _gravity_convention_table(
        lane, rotation_align, rotation_mocap_world, rotation_imu, dpsi
    )

    report = {
        "mode": args.base_from,
        "body_to_pelvis": {
            "source": transform.path,
            "fields": "hardware.ball_observation.mocap.rotation_body_to_pelvis_rpy_deg + "
                      "translation_body_origin_in_pelvis_m",
            "rpy_deg": list(transform.rpy_deg),
            "translation_body_origin_in_pelvis_m": [
                float(value) for value in transform.translation_m
            ],
            "rotation_body_to_pelvis": transform.rotation.tolist(),
            "expected_floor_offset_m": transform.expected_floor_offset_m,
            "expected_floor_offset_use": "NOT a height datum here: it is the controller's own "
                                        "warning-gate value and is recorded for reference only",
            "construction": "R_WP = R_WB R_PB^T; p_WP = p_WB - R_WP t_PB",
        },
        "floor_plane": {
            "source": plane.path,
            "session": plane.session,
            "normal": [float(value) for value in plane.normal],
            "offset_m": float(plane.offset_m),
            "plane": "n . p = d; signed height above the floor is n . p - d",
            "tilt_from_vertical_deg": plane.tilt_from_vertical_deg(),
            "local_surface_height_m": plane.local_surface_height_m,
            "alignment_axis": axis,
            "alignment_angle_deg": angle_deg,
            "alignment_rotation": rotation_align.tolist(),
            "alignment_construction": "minimal (Rodrigues) rotation taking n to +z",
            "reference_point_m": [float(value) for value in reference],
            "reference_construction": "the lane's first row projected onto the plane, "
                                      "p0 - n (n . p0 - d), so the plane maps to sim z = 0",
            "height_above_floor_m": _distribution(height[valid]),
            "surveys_plane_height_m": _distribution(height[valid]),
            "fitted_height_m": _distribution((pos_pelvis[:, 2] - fitted_floor_z)[valid]),
        },
        "floor_datum": {
            "choice": args.floor_datum,
            "fitted_floor_z_m": fitted_floor_z,
            "note": "the datum that drives the seeded base HEIGHT.  `fitted` is one constant "
                    "fitted to this lane's own rows (level-floor FK in the capture world's "
                    "vertical) so the lane's soles sit on the simulator's ground; it is "
                    "FITTED, not physical.  `surveyed` is the measured plane.  The horizontal "
                    "base position is the aligned offset from the lane's first row either way",
        },
        "base_position": {
            "sim_z": (
                "p_WP.z - floor_z, the FITTED level-floor datum"
                if args.floor_datum == FLOOR_DATUM_FITTED
                else "n . p_WP - d, the signed height above the surveyed plane"
            ),
            "sim_xy": "R_align (p_WP - p_ref) horizontal part: offsets from the lane's first row",
            "base_z_seed_m": _distribution(sim_pos[:, 2][valid]),
            "base_z_seed_surveyed_datum_m": _distribution(height[valid]),
            "base_z_seed_fitted_datum_m": _distribution(z_seed_fitted[valid]),
            "legacy_base_z_seed_m_robot_wz": _distribution(lane.body_pos[:, 2][valid]),
            "base_z_seed_change_m": _distribution(
                (sim_pos[:, 2] - lane.body_pos[:, 2])[valid]
            ),
        },
        "floor_datum_comparison": {
            "surveyed_plane": {
                "label": "surveyed plane n . p = d: the measured floor",
                "sole_gap_m": _distribution(gap_plane[valid]),
            },
            "lane_fitted_constant": {
                "label": "FITTED, not physical: floor_z = median over the lane's own rows of "
                         "(p_WP.z - sole-plane FK height), applied to the level-floor FK",
                "floor_z_m": fitted_floor_z,
                "sole_gap_m": _distribution(gap_fitted[valid]),
                "base_z_seed_m": _distribution(z_seed_fitted[valid]),
            },
            "plane_minus_fitted_m": _distribution((gap_plane - gap_fitted)[valid]),
            "base_z_seed_plane_minus_fitted_m": _distribution(
                (sim_pos[:, 2] - z_seed_fitted)[valid]
            ),
            "note": "neither the plane offset nor the tighter scatter of one prediction proves a "
                    "sole-geometry cause; both are stated as predictions",
        },
        "base_velocity": {
            **velocity_stats,
            "construction": "central difference of p_WP over DISTINCT capture frames, then "
                            "R_align (dp/dt)",
            "speed_m_s": _distribution(np.linalg.norm(linear_velocity, axis=1)[valid]),
        },
        "base_angular_velocity": {
            "construction": "R_align (R_WP gyro_body): the logged gyro is a pelvis-body rate",
            "norm_rad_s": _distribution(np.linalg.norm(angular_velocity, axis=1)[valid]),
            "legacy_norm_rad_s": _distribution(np.linalg.norm(lane.ang_vel, axis=1)[valid]),
        },
        "attitude": {
            "option": args.mocap_attitude,
            "heading_option": args.mocap_heading,
            "heading_difference_deg": _distribution(np.degrees(dpsi[valid])),
            "heading_difference_fixed_deg": (
                float(np.degrees(dpsi_used[0]))
                if args.mocap_heading == mocap_frame.HEADING_FIXED
                else None
            ),
            "heading_residual_deg": _distribution(np.degrees(heading_residual[valid])),
            "note": "an IMU-tilt / mocap-heading estimate unless the option is full_mocap; not a "
                    "measured synchronised attitude",
        },
        "gravity": {
            "convention": gravity_convention,
            "direction": [float(value) for value in gravity_direction],
            "actor_and_physics_agree": True,
            "fitted_floor_off_true_vertical_deg": plane.tilt_from_vertical_deg(),
            "note": "the present data do not identify a physical gravity direction independently "
                    "of these assumptions",
            "seeded_residual_by_convention": gravity_table,
        },
    }
    return {
        "sim_pos": sim_pos,
        "linear_velocity": linear_velocity,
        "angular_velocity": angular_velocity,
        "quat_seed": quat_seed,
        "gravity_direction": gravity_direction,
        "height": height,
        "gap_plane": gap_plane,
        "gap_fitted": gap_fitted,
        "z_seed_fitted": z_seed_fitted,
        "dpsi": dpsi,
        "report": report,
    }


def _distribution(values) -> dict[str, float]:
    """n, median, p10, p90, min and max of a per-branch column, over its finite values."""
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if not len(values):
        return {"n": 0, "median": None, "p10": None, "p90": None, "min": None, "max": None}
    return {
        "n": int(len(values)),
        "median": float(np.median(values)),
        "p10": float(np.percentile(values, 10)),
        "p90": float(np.percentile(values, 90)),
        "min": float(values.min()),
        "max": float(values.max()),
    }


def branch_groups(lane_end_s: float) -> tuple[dict, ...]:
    """The branch groups, declared from the branch START TIME alone.

    ``select`` maps the branch start times to a mask, so a group can only ever be a statement about
    WHEN a branch starts: no simulated number enters the definition, and nothing is re-grouped
    after a result is known.  ``last_0p5s`` is its own labelled group and stays in every table: a
    group whose simulated level contradicts the recorded level for the same window is reported as
    a replay divergence in its own row, not filtered out.
    """
    last_start = float(lane_end_s) - BRANCH_LAST_WINDOW_S
    return (
        {
            "name": "quiet",
            "definition": "t_start < 2.0 s",
            "role": "start_time",
            "select": lambda t: t < 2.0,
        },
        {
            "name": "contact",
            "definition": "2.0 <= t_start <= 4.4 s",
            "role": "start_time",
            "select": lambda t: (t >= 2.0) & (t <= 4.4),
        },
        {
            "name": "post_loss",
            "definition": "t_start > 4.4 s",
            "role": "start_time",
            "select": lambda t: t > 4.4,
        },
        {
            "name": "engagement",
            "definition": "t_start < 1.2 s (lane-opening transient)",
            "role": "start_time",
            "select": lambda t: t < 1.2,
        },
        {
            "name": "quiet_settled",
            "definition": "1.2 <= t_start < 2.0 s (quiet without the engagement transient)",
            "role": "start_time",
            "select": lambda t: (t >= 1.2) & (t < 2.0),
        },
        {
            "name": "ring_seed",
            "definition": "t_start >= 3.74 s (last 1.5 s of the lane)",
            "role": "start_time",
            "select": lambda t: t >= 3.74,
        },
        {
            "name": "late_seed",
            "definition": "t_start >= 4.1 s (whole 0.3-1.0 s window is post-loss)",
            "role": "start_time",
            "select": lambda t: t >= 4.1,
        },
        {
            "name": "last_0p5s",
            "definition": f"t_start >= {last_start:.3f} s (last 0.5 s of the lane)",
            "role": "last_0p5s_divergence_check",
            "select": lambda t: t >= last_start,
        },
    )


def control_branch_groups(lane_end_s: float) -> tuple[dict, ...]:
    """The control lane's own start-time split, declared the same way as ``branch_groups``.

    It is a separate set because the control lane is a different recorded run with a different
    length: its windows are fifths of the lane rather than phases of one ball exchange.  ``select``
    still sees only the branch start time, and ``last_0p5s`` is again its own labelled group.
    """
    last_start = float(lane_end_s) - BRANCH_LAST_WINDOW_S
    return (
        {
            "name": "first_5s",
            "definition": "t_start < 5 s",
            "role": "start_time",
            "select": lambda t: t < 5.0,
        },
        {
            "name": "mid_5_12s",
            "definition": "5 <= t_start < 12 s",
            "role": "start_time",
            "select": lambda t: (t >= 5.0) & (t < 12.0),
        },
        {
            "name": "after_12s",
            "definition": "t_start >= 12 s",
            "role": "start_time",
            "select": lambda t: t >= 12.0,
        },
        {
            "name": "last_0p5s",
            "definition": f"t_start >= {last_start:.3f} s (last 0.5 s of the lane)",
            "role": "last_0p5s_divergence_check",
            "select": lambda t: t >= last_start,
        },
    )


def _branch_group_membership(
    groups: tuple[dict, ...], starts: list[int], t_start: np.ndarray
) -> list[dict]:
    """Resolve each group to the branch start frames that belong to it."""
    t = np.asarray(t_start, dtype=np.float64)
    resolved = []
    for group in groups:
        mask = np.asarray(group["select"](t), dtype=bool)
        resolved.append(
            {
                "name": group["name"],
                "definition": group["definition"],
                "role": group["role"],
                "n": int(mask.sum()),
                "start_frames": [int(starts[i]) for i in np.nonzero(mask)[0]],
            }
        )
    return resolved


def _branch_sweep(
    args,
    lane,
    contract,
    deploy_cfg,
    actor,
    env,
    sim_default: np.ndarray,
    out_dir: Path,
    delay_ticks: int,
    report: dict,
) -> int:
    """Run one short closed-loop branch per lane row and write ``branches.csv``.

    Each branch resets the SAME environment to the recorded state of its start row -- joints, the
    recorded pelvis world position and its finite difference (or, when that row has no usable
    ``robot_w*``, the sole-plane FK height at ``(0, 0)`` and a zero velocity), the recorded
    attitude and the logged gyro -- and then closes the loop for ``--seconds`` with the recorded
    ball term and command.  ``reset_data`` clears the previous branch's solver warm start before
    the state is written, so branches do not leak into each other through contact history.

    ``--blend-s`` sets the engagement blend the branch starts with: 0.0 (the default) is "already
    engaged", which is what the hardware was when these rows were recorded, and every other value
    reproduces the pipeline's ``blend_s`` for a branch that is treated as a fresh engagement.
    """
    step_dt = float(env.step_dt)
    frames = int(round(args.seconds / step_dt))
    if abs(frames * step_dt - args.seconds) > 1e-9:
        raise SystemExit(
            f"--seconds {args.seconds} is not a whole number of {step_dt:g} s control ticks"
        )
    if args.seconds < BRANCH_MIDDLE_S[1]:
        raise SystemExit(
            f"--seconds {args.seconds} does not cover the {BRANCH_MIDDLE_S[0]}-s to "
            f"{BRANCH_MIDDLE_S[1]}-s window this report is defined over"
        )
    start, stop = (0, lane.n) if args.branch_frames is None else _parse_span(args.branch_frames)
    stop = min(stop, lane.n)
    if start < 0 or stop <= start:
        raise SystemExit(f"--branch-frames {start}:{stop}: no lane row in that span")
    if args.branch_stride < 1:
        raise SystemExit(f"--branch-stride {args.branch_stride}: must be at least 1")
    if args.ball_sim:
        raise SystemExit(
            "--branch-sweep feeds the RECORDED ball term every tick; --ball-sim would make "
            "the ball a second source"
        )
    requested = list(range(start, stop, args.branch_stride))
    starts = [row for row in requested if row + frames <= lane.n]
    if not starts:
        raise SystemExit(
            f"no start frame in {start}:{stop} has the {frames} rows a {args.seconds}-s branch "
            f"needs (the lane has {lane.n})"
        )
    branch_out = Path(args.branch_out) if args.branch_out else out_dir / "branches"
    branch_out.mkdir(parents=True, exist_ok=True)

    # Per-substep actuator work.  Only in branch mode, and only when asked for: the trace wraps
    # env.sim.step and writes nothing but its own buffer, so a run without the flag steps the
    # same trajectories as before this option existed.
    work_out = Path(args.work_out) if args.work_out else None
    work_dofs: tuple = ()
    work_rows: list[dict[str, object]] = []
    if args.actuator_work_joints:
        work_names = [name.strip() for name in args.actuator_work_joints.split(",") if name.strip()]
        work_dofs = actuator_work.resolve_work_dofs(env, work_names)
        work_out.mkdir(parents=True, exist_ok=True)
        model_path = work_out / "model.json"
        # Read the model facts once: the file and the report carry the same record.
        model_record = actuator_work.model_record(env, work_dofs)
        model_path.write_text(json.dumps(model_record, indent=1) + "\n")
        _say(
            f"\nactuator work trace: {', '.join(dof.name for dof in work_dofs)} at every "
            f"physics substep ({model_record['timestep_s']:g} s), model facts -> "
            f"{model_path}"
        )
        _say(
            "  the per-substep hook does not exist in ManagerBasedRlEnv.step, so env.sim.step "
            "is wrapped for the duration of each branch; the wrapper only reads"
        )
        report["actuator_work"] = {
            "requested_joints": work_names,
            "work_out": str(work_out),
            "model_json": str(model_path),
            "model": model_record,
            "torque_semantics": "tau = qfrc_actuator[dof] at the logged substep",
            "hook": "env.sim.step wrapped (no per-substep hook in ManagerBasedRlEnv.step)",
            "analysis": f"python {_HERE / 'actuator_work.py'} --work-dir {work_out}",
        }

    joint_index = {name: i for i, name in enumerate(contract.joint_names)}
    hold_ids = np.nonzero(~contract.commanded_joint_mask)[0]
    action_ids = contract.action_joint_indices
    chain = sole_plane.Chain(str(sole_plane.CHAIN_PATH))
    _say(
        f"\nbranch sweep: {len(starts)} branches x {frames} frames ({args.seconds:g} s) from "
        f"lane rows {starts[0]}..{starts[-1]} stride {args.branch_stride}"
    )
    if len(starts) < len(requested):
        _say(
            f"  {len(requested) - len(starts)} requested start frame(s) skipped: the lane ends "
            f"before a full branch fits (last usable row {lane.n - frames})"
        )

    rows: list[dict[str, object]] = []
    sweep_started = time.monotonic()
    if args.base_from == "mocap":
        plan = _mocap_seed_plan(lane, args)
        base_pos_all = plan["sim_pos"]
        base_vel_all = plan["linear_velocity"]
        base_recorded_all = np.asarray(lane.body_valid, dtype=bool)
        base_quat_all = plan["quat_seed"]
        base_ang_vel_all = plan["angular_velocity"]
        gravity_direction = plan["gravity_direction"]
        report["mocap_base_frame"] = plan["report"]
        _print_mocap_frame(plan["report"])
    else:
        plan = None
        base_pos_all, base_vel_all, base_recorded_all = _base_state_from_lane(lane)
        base_quat_all = lane.quat_wxyz
        base_ang_vel_all = lane.ang_vel
        gravity_direction = GRAVITY_SIM_FRAME
        report["mocap_base_frame"] = None
    lane_end_s = float(lane.t_mono[-1] - lane.t_mono[0])
    t_start = np.array([float(lane.t_mono[row] - lane.t_mono[0]) for row in starts])
    # Both declared sets are resolved here, before the first branch is stepped, so no group can
    # depend on a number this sweep is about to produce:
    #   target_pass  -- the m6/p4 target lanes, grouped by phase of the ball exchange
    #   control_pass -- the control lane, grouped by fifths of its own (longer) lane
    membership = {
        name: _branch_group_membership(groups, starts, t_start)
        for name, groups in (
            ("target_pass", branch_groups(lane_end_s)),
            ("control_pass", control_branch_groups(lane_end_s)),
        )
    }
    groups_path = branch_out / "groups.json"
    groups_path.write_text(
        json.dumps(
            {
                "declared_before_any_branch": True,
                "rule": "a branch belongs to a group if and only if its START time is in the "
                        "stated interval; no simulated value enters a definition and no group "
                        "is filtered out of a table",
                "sets": membership,
            },
            indent=1,
        )
        + "\n"
    )
    report["branch_groups"] = {
        "path": str(groups_path),
        "declared_before_any_branch": True,
        "rule": "start time only; `last_0p5s` is its own labelled group in both sets and is "
                "kept in every table as a replay-divergence check, not filtered out",
        "sets": {
            name: [
                {key: value for key, value in group.items() if key != "start_frames"}
                for group in groups
            ]
            for name, groups in membership.items()
        },
        "last_0p5s_window_s": BRANCH_LAST_WINDOW_S,
    }
    _say(f"branch groups declared before any branch runs, start time only -> {groups_path}")
    for set_name, groups in membership.items():
        _say(f"  {set_name}")
        for group in groups:
            _say(f"    {group['name']:14s} {group['definition']:52s} n={group['n']:4d}")

    # One ceiling for every branch: the limits and the published gains do not depend on the start
    # frame, and building it once keeps every branch on the same table.
    torque_limiter = _torque_limiter(args, contract, deploy_cfg)

    for order, row in enumerate(starts):
        fk_height = sole_plane.base_height(lane.joint_pos[row], lane.quat_wxyz[row], chain)
        base_pos, base_lin_vel, from_record, height_minus = _branch_base_state(
            row, fk_height, base_pos_all, base_vel_all, base_recorded_all
        )
        previous_action_row = _previous_action_seed_row(row)
        sim_env.reset_state(
            env,
            joint_pos=lane.joint_pos[row],
            joint_vel=lane.joint_vel[row],
            base_pos=base_pos,
            base_quat_wxyz=base_quat_all[row],
            base_ang_vel=base_ang_vel_all[row],
            hold_joint_ids=hold_ids,
            base_lin_vel=base_lin_vel,
            ball_pos_world=None,
            reset_data=True,
        )
        mapper = TargetMapper(
            contract, deploy_cfg, lane.joint_pos[row], step_dt, blend_s=args.blend_s
        )
        if args.first_target == "recorded":
            # The actuator held the recorded target at this instant; the policy's own first
            # output differs from it because the recorded state and the recorded command were
            # produced by two different estimators.  Applying the recorded target removes that
            # step without touching the seed state.
            _inner_mapper = mapper
            _recorded_target = np.asarray(lane.target[row], dtype=np.float64).copy()
            _first_pending = [True]

            def mapper(raw_action, _inner=_inner_mapper, _target=_recorded_target, _first=_first_pending):
                if _first[0]:
                    _first[0] = False
                    return _target
                return _inner(raw_action)
        seeded_gravity = observation.projected_gravity_from_quat(
            sim_env.read_state(env)["base_quat"], gravity_direction
        )
        # The tick-0 clearance of the seeded state, before any step: the lowest foot-sphere
        # bottom against the simulator's z = 0 ground.  This is the check on the frame and the
        # floor datum together -- a wrong datum shows up here as a constant offset.
        foot_clearance = sim_env.foot_penetration(env)

        def observation_fn(state, frame, previous_action, start_row=row):
            """The actor input at ``frame`` of this branch: sim proprioception, logged ball."""
            proprio = observation.build_proprioception(
                ang_vel=state["ang_vel"][None, :],
                quat_wxyz=state["base_quat"][None, :],
                joint_pos=state["joint_pos"][None, :],
                joint_vel=state["joint_vel"][None, :],
                previous_action=previous_action[None, :],
                command=lane.command[start_row + frame][None, :],
                default_joint_pos=contract.default_joint_pos,
                gravity_world=gravity_direction,
            )
            return observation.splice_ball_term(
                proprio, lane.ball_term[start_row + frame][None, :]
            )[0]

        started = time.monotonic()
        trace = None
        if work_dofs:
            label = f"{Path(contract.path).stem}_row{row:04d}"
            trace = actuator_work.branch_trace(
                env,
                work_dofs,
                work_out / f"{label}.csv",
                work_out / f"{label}.json",
                {
                    "label": label,
                    "policy_onnx": contract.path,
                    "policy_sha256": contract.sha256,
                    "start_frame": int(row),
                    "t_start_s": float(lane.t_mono[row] - lane.t_mono[0]),
                    "seconds": float(args.seconds),
                    "control_ticks": int(frames),
                    "delay_ms": float(args.delay_ms),
                    "first_target": args.first_target,
                    "blend_s": float(args.blend_s),
                    "base_from": args.base_from,
                    "mocap_attitude": (
                        args.mocap_attitude if args.base_from == "mocap" else None
                    ),
                    "mocap_heading": (
                        args.mocap_heading if args.base_from == "mocap" else None
                    ),
                    "floor_datum": args.floor_datum if args.base_from == "mocap" else None,
                    "gravity_opt_m_s2": [
                        float(value) for value in env.sim.mj_model.opt.gravity
                    ],
                    "seed_state": {
                        dof.name: {
                            "qpos_rad": float(lane.joint_pos[row, joint_index[dof.name]]),
                            "qvel_rad_s": float(lane.joint_vel[row, joint_index[dof.name]]),
                            "recorded_target_rad": float(
                                lane.target[row, joint_index[dof.name]]
                            ),
                        }
                        for dof in work_dofs
                    },
                },
            )
        with (contextlib.nullcontext() if trace is None else trace):
            record = sim_env.run_closed_loop(
                env,
                frames=frames,
                observation_fn=observation_fn,
                policy=actor,
                mapper=mapper,
                action_joint_indices=action_ids,
                sim_default_joint_pos=sim_default,
                action_scale=contract.action_scale,
                delay_ticks=delay_ticks,
                initial_target=lane.joint_pos[row],
                initial_previous_action=lane.act[previous_action_row],
                target_projection=torque_limiter,
            )
        if trace is not None:
            work_rows.append(
                {
                    key: trace.meta[key]
                    for key in (
                        "label",
                        "csv",
                        "start_frame",
                        "substeps",
                        "first_time_s",
                        "last_time_s",
                        "max_joint_limit_row_nnz",
                    )
                }
            )
        wall_s = time.monotonic() - started
        metrics = _branch_metrics(
            record.joint_vel, record.joint_pos, record.raw_action, contract.joint_names, step_dt
        )
        leg_ids = [joint_index[name] for name in FAITHFULNESS_LEG_JOINTS]
        knee_id = joint_index["right_knee_joint"]
        recorded_knee = np.asarray(lane.joint_vel[row, knee_id], dtype=np.float64)
        rows.append(
            {
                "start_frame": row,
                "t_start_s": float(lane.t_mono[row] - lane.t_mono[0]),
                "base_from_record": from_record,
                "base_height_minus_recorded_m": height_minus,
                "base_lin_vel_norm": float(np.linalg.norm(base_lin_vel)),
                "base_z_seed_m": float(base_pos[2]),
                "previous_action_row": previous_action_row,
                **_gravity_seed_residual(seeded_gravity, lane.obs[row]),
                **_target_seed_residual(
                    record.target[0], lane.target[row], contract.joint_names
                ),
                **metrics,
                # Tick-0 clearance of the seeded state; NaN in legacy only if the reset failed.
                "foot_clearance_m": float(foot_clearance),
                # The recorded seed row's own numbers, so a group's simulated level can be read
                # beside the state it started from.  `mismatch` is a DATA-QUALITY statement about
                # the two logged velocity columns, not a speed.
                "recorded_leg_vel_max": float(np.abs(lane.joint_vel[row, leg_ids]).max()),
                "recorded_leg_vel_mismatch": float(
                    np.abs(
                        lane.joint_vel[row, leg_ids]
                        - lane.obs[
                            row,
                            observation.BY_NAME["joint_vel"].start :
                            observation.BY_NAME["joint_vel"].stop,
                        ][leg_ids]
                    ).max()
                ),
                "recorded_right_knee_vel_abs": float(abs(recorded_knee)),
                "recorded_right_knee_rms_0p3_1p0s": float(
                    np.sqrt(
                        np.mean(
                            np.asarray(
                                lane.joint_vel[
                                    row + int(round(BRANCH_MIDDLE_S[0] / step_dt)) :
                                    row + int(round(BRANCH_MIDDLE_S[1] / step_dt)),
                                    knee_id,
                                ],
                                dtype=np.float64,
                            )
                            ** 2
                        )
                    )
                ),
                # The row-level probes the reviewer asked for: what the actuator sees on tick 0,
                # and what the actor's `actions` history carries on tick 1.
                "probe_tick0_leg_ctrl_error_rad": float(
                    np.abs(
                        np.asarray(record.applied_target[0], dtype=np.float64)[leg_ids]
                        - lane.joint_pos[row, leg_ids]
                    ).max()
                ),
                "probe_tick0_leg_ctrl_error_recorded_rad": float(
                    np.abs(lane.target[row, leg_ids] - lane.joint_pos[row, leg_ids]).max()
                ),
                "probe_act1_minus_recorded_actk_max": float(
                    np.abs(
                        np.asarray(record.raw_action[0], dtype=np.float64)
                        - lane.act[row]
                    ).max()
                ),
                # Mocap base-frame numbers, per row.  NaN under --base-from legacy, which has no
                # plane datum: nothing is fabricated for the mode that does not use it.
                "height_above_floor_m": (
                    float(plan["height"][row]) if plan else float("nan")
                ),
                "height_above_fitted_floor_m": (
                    float(plan["z_seed_fitted"][row]) if plan else float("nan")
                ),
                "sole_gap_plane_m": (
                    float(plan["gap_plane"][row]) if plan else float("nan")
                ),
                "sole_gap_fitted_m": (
                    float(plan["gap_fitted"][row]) if plan else float("nan")
                ),
                "base_z_seed_fitted_datum_m": (
                    float(plan["z_seed_fitted"][row]) if plan else float("nan")
                ),
                "heading_dpsi_deg": (
                    float(np.degrees(plan["dpsi"][row])) if plan else float("nan")
                ),
            }
        )
        _say(
            f"[branch] {order + 1}/{len(starts)} start frame {row}"
            f" (t {rows[-1]['t_start_s']:.3f} s) base {base_pos.round(4).tolist()}"
            f"{' recorded' if from_record else ' FK fallback'}"
            f" |v| {rows[-1]['base_lin_vel_norm']:.4f} m/s"
            f" foot {foot_clearance * 1000.0:+.3f} mm"
            f" gravity residual {rows[-1]['seeded_gravity_residual_norm']:.4f}"
            f" tgt0 legs/arms max {rows[-1]['tgt0_residual_legs12_max']:.4f}"
            f"/{rows[-1]['tgt0_residual_arms_max']:.4f} rad"
            f"  {wall_s:.2f} s wall"
        )

    path = branch_out / "branches.csv"
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    key: (value if isinstance(value, int) else f"{value:.9g}")
                    for key, value in row.items()
                }
            )

    wall = time.monotonic() - sweep_started
    _say(
        f"branch sweep: {len(rows)} branches, {wall:.2f} s total,"
        f" {wall / len(rows):.2f} s per branch -> {path}"
    )
    _print_branch_residuals(rows, args.base_from)
    if work_dofs:
        report["actuator_work"]["branches"] = work_rows
        _say(
            f"actuator work: {len(work_rows)} substep traces -> {work_out}"
        )
    report["branch_sweep"] = {
        "branches": len(rows),
        "start_frames": [int(row["start_frame"]) for row in rows],
        "branch_out": str(branch_out),
        "branches_csv": str(path),
        "groups_json": str(groups_path),
        "engagement_blend_s": float(args.blend_s),
        "base_from": args.base_from,
        "previous_action_seed": "lane.act[row - 1]; row 0 uses lane.act[0]",
        "base_state": {
            "mode": args.base_from,
            "source": (
                "mocap: raw marker-body pose converted to the pelvis and aligned to the surveyed "
                "floor plane (see mocap_base_frame)"
                if args.base_from == "mocap"
                else "legacy: recorded robot_wx/wy/wz when that row's triple is finite; "
                     "otherwise the sole-plane FK height at (0, 0)"
            ),
            "linear_velocity": (
                "mocap: central difference of p_WP over DISTINCT capture frames, rotated into "
                "the aligned world"
                if args.base_from == "mocap"
                else "legacy: first-order finite difference of the recorded position over the "
                     "lane's own t_mono, one-sided at a lane end"
            ),
            "angular_velocity": (
                "mocap: R_align (R_WP gyro_body), world frame"
                if args.base_from == "mocap"
                else "legacy: recorded pelvis IMU rate written unrotated"
            ),
            "attitude": (
                f"mocap: {args.mocap_attitude}, heading {args.mocap_heading}"
                if args.base_from == "mocap"
                else "legacy: recorded pelvis IMU quaternion"
            ),
            "rows_from_record": int(sum(int(row["base_from_record"]) for row in rows)),
        },
        "foot_clearance_at_tick_0_m": _distribution(
            [row["foot_clearance_m"] for row in rows]
        ),
        "foot_clearance_abs_max_m": _distribution(
            [abs(row["foot_clearance_m"]) for row in rows]
        ),
        "base_z_seed_m": _distribution([row["base_z_seed_m"] for row in rows]),
        "height_above_floor_m": _distribution(
            [row["height_above_floor_m"] for row in rows]
        ),
        "sole_gap_plane_m": _distribution([row["sole_gap_plane_m"] for row in rows]),
        "sole_gap_fitted_m": _distribution([row["sole_gap_fitted_m"] for row in rows]),
        "recorded_seed_row": {
            "leg_vel_mismatch": _distribution(
                [row["recorded_leg_vel_mismatch"] for row in rows]
            ),
            "leg_vel_max": _distribution([row["recorded_leg_vel_max"] for row in rows]),
            "right_knee_vel_abs": _distribution(
                [row["recorded_right_knee_vel_abs"] for row in rows]
            ),
            "right_knee_rms_0p3_1p0s": _distribution(
                [row["recorded_right_knee_rms_0p3_1p0s"] for row in rows]
            ),
        },
        "peak_frequency": {
            "joints": list(BRANCH_PEAK_JOINTS),
            "band_hz": list(BRANCH_PEAK_BAND_HZ),
            "window_s": list(BRANCH_MIDDLE_S),
            "bin_hz": float(rows[0].get(f"{BRANCH_PEAK_JOINTS[0]}_peak_bin_hz", float("nan"))),
        },
        "seeded_gravity_residual": {
            "vs_recorded_obs3_5": _distribution(
                [row["seeded_gravity_residual_norm"] for row in rows]
            ),
            "after_180deg_yaw_relabel": _distribution(
                [row["seeded_gravity_residual_yaw180_norm"] for row in rows]
            ),
        },
        "seeded_target_residual_rad": {
            key: _distribution([row[key] for row in rows])
            for key in (
                "tgt0_residual_legs12_median",
                "tgt0_residual_legs12_max",
                "tgt0_residual_arms_median",
                "tgt0_residual_arms_max",
            )
        },
        "base_height_minus_recorded_m": _distribution(
            [row["base_height_minus_recorded_m"] for row in rows]
        ),
        "base_lin_vel_norm_m_s": _distribution(
            [row["base_lin_vel_norm"] for row in rows]
        ),
    }
    compare.save_report(out_dir / "validation_report.json", report)
    _say(f"branch report written to {out_dir / 'validation_report.json'}")
    return 0


def _number(value, digits: int = 4) -> str:
    """Format a distribution entry, or ``n/a`` when the group had no finite value."""
    return "n/a" if value is None else f"{value:.{digits}g}"


def _print_mocap_frame(report: dict) -> None:
    """Print the frame facts a reader needs before any branch number is read."""
    transform = report["body_to_pelvis"]
    plane = report["floor_plane"]
    attitude = report["attitude"]
    gravity = report["gravity"]
    velocity = report["base_velocity"]
    _say("\nMOCAP BASE FRAME (--base-from mocap)")
    _say(
        "  body -> pelvis from "
        f"{transform['source']}\n"
        f"    rpy_deg {transform['rpy_deg']}  t_PB {transform['translation_body_origin_in_pelvis_m']}\n"
        "    convention " + transform["construction"]
    )
    _say(
        f"  floor plane {plane['source']} ({plane['session']})\n"
        f"    n {np.round(plane['normal'], 9).tolist()}  d {plane['offset_m']:.12f} m"
        f"  tilt from vertical {plane['tilt_from_vertical_deg']:.6f} deg\n"
        f"    R_align axis {np.round(plane['alignment_axis'], 6).tolist()}"
        f" angle {plane['alignment_angle_deg']:.6f} deg (n -> +z)\n"
        f"    p_ref (first lane row on the plane) {np.round(plane['reference_point_m'], 6).tolist()}"
    )
    height = plane["height_above_floor_m"]
    _say(
        "  signed height above the plane h = n.p_WP - d:"
        f" p10 {_number(height['p10'])} p50 {_number(height['median'])}"
        f" p90 {_number(height['p90'])} min {_number(height['min'])} max {_number(height['max'])} m"
    )
    datum_choice = report["floor_datum"]
    _say(
        f"  base height datum {datum_choice['choice'].upper()}"
        + (
            f" (FITTED constant, not physical): floor_z = "
            f"{datum_choice['fitted_floor_z_m']:.9f} m; the base z is p_WP.z - floor_z"
            if datum_choice["choice"] == FLOOR_DATUM_FITTED
            else " (the measured plane): the base z is n . p_WP - d"
        )
    )
    base = report["base_position"]
    _say(
        "  base z seed: p10/p50/p90 "
        f"{_number(base['base_z_seed_m']['p10'])}/{_number(base['base_z_seed_m']['median'])}"
        f"/{_number(base['base_z_seed_m']['p90'])} m"
        "  | same row, surveyed datum "
        f"{_number(base['base_z_seed_surveyed_datum_m']['median'])} m"
        "  | FITTED datum "
        f"{_number(base['base_z_seed_fitted_datum_m']['median'])} m"
        "  | legacy (robot_wz) "
        f"{_number(base['legacy_base_z_seed_m_robot_wz']['median'])} m"
        "  | change vs legacy "
        f"{_number(base['base_z_seed_change_m']['median'])} m median"
    )
    datum = report["floor_datum_comparison"]
    _say(
        "  floor datum, two predictions (both reported, neither gated on):\n"
        "    (i) surveyed plane n.p = d: sole gap "
        f"median {_number(datum['surveyed_plane']['sole_gap_m']['median'])} m,"
        f" p10 {_number(datum['surveyed_plane']['sole_gap_m']['p10'])},"
        f" p90 {_number(datum['surveyed_plane']['sole_gap_m']['p90'])}\n"
        "    (ii) FITTED lane-median constant (not physical): floor_z "
        f"{datum['lane_fitted_constant']['floor_z_m']:.9f} m, sole gap"
        f" median {_number(datum['lane_fitted_constant']['sole_gap_m']['median'])} m,"
        f" p10 {_number(datum['lane_fitted_constant']['sole_gap_m']['p10'])},"
        f" p90 {_number(datum['lane_fitted_constant']['sole_gap_m']['p90'])}\n"
        "    plane minus fitted sole gap: median "
        f"{_number(datum['plane_minus_fitted_m']['median'])} m,"
        f" p10 {_number(datum['plane_minus_fitted_m']['p10'])},"
        f" p90 {_number(datum['plane_minus_fitted_m']['p90'])}"
    )
    _say(
        "  base velocity: "
        f"{velocity['clock']}: {velocity['rows']} rows, {velocity['frames']} distinct frames,"
        f" {velocity['rows_sharing_a_stamp']} rows share the stamp of the row above,"
        f" {velocity['frames_that_took_a_one_sided_difference']} frames one-sided,"
        f" {velocity['frames_with_no_usable_neighbour']} with no usable neighbour;"
        f" speed median {_number(velocity['speed_m_s']['median'])} m/s"
    )
    _say(
        "  heading: dpsi = yaw(R_align R_WP) - yaw(R_align R_IMU):"
        f" p10 {_number(attitude['heading_difference_deg']['p10'], 5)} deg,"
        f" p50 {_number(attitude['heading_difference_deg']['median'], 5)},"
        f" p90 {_number(attitude['heading_difference_deg']['p90'], 5)},"
        f" min {_number(attitude['heading_difference_deg']['min'], 5)},"
        f" max {_number(attitude['heading_difference_deg']['max'], 5)}) option"
        f" {attitude['heading_option']}"
        + (
            f", fixed registration {attitude['heading_difference_fixed_deg']:.5f} deg"
            if attitude["heading_difference_fixed_deg"] is not None
            else ""
        )
        + f"; heading residual after composing p50"
        f" {_number(attitude['heading_residual_deg']['median'], 3)} deg"
    )
    _say(
        f"  attitude option {attitude['option']}: "
        "an IMU-tilt / mocap-heading estimate, NOT a measured synchronised attitude"
    )
    _say(
        f"  gravity convention {gravity['convention']}: direction"
        f" {np.round(gravity['direction'], 9).tolist()} used by BOTH the physics and the actor's"
        " projected_gravity term; the fitted floor is"
        f" {gravity['fitted_floor_off_true_vertical_deg']:.6f} deg off that vertical;"
        " the data do not identify a physical gravity direction independently of these assumptions"
    )
    _say("  seeded projected_gravity vs recorded obs3:6, p50 / p90 / max|.|:")
    for key, row in gravity["seeded_residual_by_convention"].items():
        dist = row["residual_norm"]
        _say(
            f"    {key:34s} {_number(dist['median'], 6)} / {_number(dist['p90'], 6)}"
            f" / {_number(dist['max'], 6)}"
        )


def _print_branch_residuals(rows: list[dict[str, object]], base_from: str = "legacy") -> None:
    """Print the two seed residuals and the base-state numbers over the branches."""
    _say("\nseeded-target residual (first emitted target vs recorded tgt at the seed row):")
    for label in ("legs12", "arms"):
        median = _distribution([row[f"tgt0_residual_{label}_median"] for row in rows])
        worst = _distribution([row[f"tgt0_residual_{label}_max"] for row in rows])
        _say(
            f"  {label:7s} n={median['n']}  per-branch median: median"
            f" {_number(median['median'])} max {_number(median['max'])}"
            f"  per-branch max: median {_number(worst['median'])}"
            f" max {_number(worst['max'])} rad"
        )
    _say("seeded projected_gravity vs recorded obs3..5 at the seed row:")
    for key in ("seeded_gravity_residual_norm", "seeded_gravity_residual_yaw180_norm"):
        dist = _distribution([row[key] for row in rows])
        _say(
            f"  {key:38s} n={dist['n']} median {_number(dist['median'])}"
            f" p10 {_number(dist['p10'])} p90 {_number(dist['p90'])}"
            f" max {_number(dist['max'])}"
        )
    height = _distribution([row["base_height_minus_recorded_m"] for row in rows])
    _say(
        (
            "sole-plane FK height (IMU attitude, level floor) minus the seeded base z: "
            if base_from == "mocap"
            else "sole-plane FK height minus recorded robot_wz: "
        )
        + f"median {_number(height['median'])} m, min {_number(height['min'])},"
        f" max {_number(height['max'])}"
    )
    speed = _distribution([row["base_lin_vel_norm"] for row in rows])
    _say(
        "seeded base linear speed: "
        f"median {_number(speed['median'])} m/s, max {_number(speed['max'])}"
    )
    for joint in BRANCH_PEAK_JOINTS:
        peak = _distribution([row[f"{joint}_peak_hz_3_15"] for row in rows])
        _say(
            f"{joint} peak frequency, {BRANCH_PEAK_BAND_HZ[0]:g}-{BRANCH_PEAK_BAND_HZ[1]:g} Hz:"
            f" median {_number(peak['median'], 3)} Hz over n={peak['n']}"
            f" (bin width {rows[0][f'{joint}_peak_bin_hz']:.4f} Hz, so +-1 bin)"
        )
    clearance = _distribution([row["foot_clearance_m"] for row in rows])
    clearance_abs = _distribution([abs(row["foot_clearance_m"]) for row in rows])
    _say(
        "tick-0 foot clearance (lowest foot-sphere bottom against z = 0): "
        f"median {clearance['median'] * 1000.0:+.3f} mm,"
        f" p10 {clearance['p10'] * 1000.0:+.3f}, p90 {clearance['p90'] * 1000.0:+.3f},"
        f" max |z| {clearance_abs['max'] * 1000.0:.3f} mm over n={clearance['n']}"
    )
    plane_gap = _distribution([row["sole_gap_plane_m"] for row in rows])
    fitted_gap = _distribution([row["sole_gap_fitted_m"] for row in rows])
    if base_from == "mocap":
        _say(
            "  FK prediction, surveyed plane: median "
            f"{plane_gap['median'] * 1000.0:+.3f} mm | FITTED lane-median datum:"
            f" median {fitted_gap['median'] * 1000.0:+.3f} mm"
        )
    probe = next((row for row in rows if int(row["start_frame"]) == PROBE_ROW), None)
    if probe is not None:
        _say(
            f"row {PROBE_ROW} probes: tick-0 leg |target - pos| "
            f"{probe['probe_tick0_leg_ctrl_error_rad']:.5f} rad (recorded"
            f" {probe['probe_tick0_leg_ctrl_error_recorded_rad']:.5f}); tick-1 action history"
            f" vs recorded act[k]: max |d| {probe['probe_act1_minus_recorded_actk_max']:.5f}"
        )


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, help="Recorded run directory.")
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Where to write the artefacts. Defaults to <run-dir>/closed_loop_replay.",
    )
    parser.add_argument("--onnx", default=DEFAULT_ONNX, help="Exported policy.")
    parser.add_argument(
        "--deploy-config", default=DEFAULT_CONFIG, help="Deploy hardware YAML."
    )
    parser.add_argument(
        "--gains",
        default="onnx",
        choices=("onnx", "config"),
        help=(
            "Where the simulated joint DAMPING comes from.  `onnx` (default) takes it from the "
            "export's `joint_damping` metadata, in contract joint order, which is the table the "
            "robot applied; `config` keeps the task's own actuator damping, which is the "
            "vendor table the deploy YAML also lists (right arm 3.0 against the measured "
            "4.74/4.78/4.38/3.90).  `kp` is the task's either way."
        ),
    )
    parser.add_argument(
        "--joint-kp",
        default="",
        help=(
            "Per-joint stiffness override for the simulated plant: comma-separated NAME=VALUE, e.g. "
            "'waist_yaw=30'. A name without the '_joint' suffix gets it appended. Only the named "
            "joints change; every other joint keeps the task's kp. Recorded in report.json and "
            "verified against the compiled model's actuator_biasprm."
        ),
    )
    parser.add_argument(
        "--joint-kd",
        default="",
        help=(
            "Per-joint damping override, same syntax as --joint-kp, applied on top of --gains. This "
            "is the gain-sweep path: the export metadata carries only damping, kp always comes from "
            "the task."
        ),
    )
    parser.add_argument(
        "--delay-ms",
        type=float,
        default=0.0,
        help=(
            "Apply each emitted joint target this many milliseconds after it was computed, "
            "through a FIFO of control ticks (one tick is the environment's step, 20 ms), so "
            "--delay-ms 20 is one tick.  0 (default) reproduces the undelayed harness."
        ),
    )
    parser.add_argument("--device", default="cuda:0", help="Torch device for mujoco_warp.")
    parser.add_argument(
        "--frames",
        type=int,
        default=0,
        help="Stop after this many frames (0 = the whole lane).",
    )
    parser.add_argument(
        "--heartbeat-every", type=int, default=100, help="Frames between heartbeats."
    )
    parser.add_argument(
        "--ball-on-plate",
        action="store_true",
        help=(
            "Seed the ball at its recorded first-frame position at rest instead of parking it "
            "100 m away.  The recorded observation is pelvis-relative, so it is rotated by the "
            "recorded base attitude into the simulator's world."
        ),
    )
    parser.add_argument(
        "--right-arm-measured",
        action="store_true",
        help=(
            "Install the measured right-arm damping in the simulator (kd 4.74/4.78/4.38/3.90). "
            "That is the plant the measured-arm campaign trained against; the base task uses 3.0, "
            "which makes the sim arm faster than the arm the policy learnt on."
        ),
    )
    parser.add_argument(
        "--seed-joint-vel",
        choices=("row", "obs"),
        default="row",
        help=(
            "Which joint-velocity state seeds the plant. `row` (default) is the recorded `vel` "
            "column of the seed row. `obs` is the actor's own joint_vel term from that row "
            "(obs37:67), which is the board snapshot the hardware policy actually received: the "
            "two are different snapshots and differ by several rad/s on fast channels. The two "
            "locked head entries are zero in the observation, so they are taken from the row."
        ),
    )
    parser.add_argument(
        "--seed-base-ang-vel",
        choices=("row", "obs"),
        default="row",
        help=(
            "Which pelvis angular velocity seeds the plant: the recorded gyro column (`row`) or "
            "the actor's base_ang_vel term (obs0:3, `obs`). Same snapshot question as "
            "--seed-joint-vel. Base LINEAR velocity has no observation term; only the row-motion "
            "finite difference can supply it and it stays zero here."
        ),
    )
    parser.add_argument(
        "--seed-joint-vel-obs-indices",
        default="",
        help=(
            "Comma-separated joint indices (0-28, the 29 non-head joints) whose rate is taken from the "
            "actor's observation term while every other joint keeps the recorded row value. One "
            "component at a time gives a single-factor sensitivity test of the reset."
        ),
    )
    parser.add_argument(
        "--seed-joint-vel-row-indices",
        default="",
        help=(
            "Comma-separated joint indices forced back to the recorded row value while the baseline "
            "comes from --seed-joint-vel obs. The reverse direction of a single-component swap."
        ),
    )
    parser.add_argument(
        "--seed-base-ang-vel-row-axes",
        default="",
        help="Comma-separated pelvis-frame axes forced back to the recorded gyro on the obs baseline.",
    )
    parser.add_argument(
        "--seed-base-ang-vel-obs-axes",
        default="",
        help=(
            "Comma-separated PELVIS-frame axes (0,1,2) taken from the actor's base_ang_vel term while "
            "the other axes keep the recorded gyro. The composed pelvis-frame vector is converted to "
            "the world frame once, after composition."
        ),
    )
    parser.add_argument(
        "--ball-lane-offset",
        type=int,
        default=0,
        help=(
            "Read the actor's recorded ball history from this many lane rows after the start "
            "row instead of from the same row.  It crosses the ball sequence with the seeded "
            "state without touching anything else: the six non-ball observation terms, the "
            "controller and the comparison rows still come from the start row.  Requires the "
            "offset range to stay inside the lane; nothing is padded or truncated."
        ),
    )
    parser.add_argument(
        "--ball-hold-static",
        action="store_true",
        help=(
            "During --ball-hold-frames, freeze the ball where it was seeded instead of following "
            "the recorded track.  The recorded track carries the operator's hand motion and throw, "
            "so a hold that follows it can end with the ball already low; a static hold leaves the "
            "ball hanging for the requested time and releases it at rest from that height."
        ),
    )
    parser.add_argument(
        "--ball-hold-frames",
        type=int,
        default=0,
        help=(
            "Pin the ball to the RECORDED track for this many frames, then let it fall freely. "
            "A hardware log often starts with the operator holding the ball in the air (this run: "
            "0.77 m above the pelvis, held for 1.07 s).  Without the hold the sim drops the ball "
            "from frame 0 and the racket strikes it at the wrong time.  0 disables the hold."
        ),
    )
    parser.add_argument(
        "--ball-seed",
        choices=("plate", "recorded"),
        default="plate",
        help=(
            "Where --ball-sim puts the ball.  `plate` reseats it one radius above the string bed "
            "at the first lane frame; `recorded` keeps it where the log has it, at rest, so the "
            "run starts from the logged engagement state instead of a bed start."
        ),
    )
    parser.add_argument(
        "--ball-sim",
        action="store_true",
        help=(
            "Feed the policy the SIMULATED ball instead of the logged one, i.e. close the loop "
            "on the ball as well as on the joints.  Requires --ball-on-plate for a seed."
        ),
    )
    parser.add_argument(
        "--ball-history",
        default="sim20",
        choices=("sim20", "training60", "hw5", "hw_spaced"),
        help=(
            "Spacing of the three simulated ball slots.  `sim20` (default) is one sample per "
            "control tick, ages 0/20/40 ms.  `training60` reproduces the trained stream, whose "
            "acquisition interval is 60 ms with a 40-140 ms latency, so the slots are 60/120/180 "
            "ms old.  `hw5` reproduces the deployed publisher, whose three slots arrive about "
            "5 ms apart and therefore carry nearly the same ball state."
        ),
    )
    parser.add_argument(
        "--start-frame",
        type=int,
        default=0,
        help=(
            "Start the replay at this a+t lane row instead of row 0.  The chosen row supplies "
            "the joints, attitude, base height and seeded ball; earlier rows are dropped.  "
            "Use the row at which the ball leaves the operator's hand, so the episode begins "
            "with a free ball instead of a held one."
        ),
    )
    parser.add_argument(
        "--bed-tilt",
        default=None,
        metavar="NX,NY,NZ",
        help=(
            "Tilt the string bed so its plane normal in the racket frame is NX,NY,NZ, via "
            "MJLAB_TENNIS_BED_TILT.  (0,0,1) is the shipped geometry.  The measured value is "
            "0.071198,-0.021035,0.997240, i.e. 4.2576 deg, roll -1.21, pitch -4.08, from the "
            "ball-placement fit of 2026-11-18.  The rotation is about the face centre, so the "
            "face_center site, the body frame and every FK result do not move."
        ),
    )
    parser.add_argument(
        "--branch-sweep",
        action="store_true",
        help=(
            "Instead of one continuous replay, run short branches cut out of the lane: reset "
            "the one environment to the recorded state at each start frame, then close the loop "
            "for --seconds with the recorded ball term and command.  Writes branches.csv."
        ),
    )
    parser.add_argument(
        "--branch-frames",
        default=None,
        metavar="START:END",
        help="Lane rows the branch sweep starts from (default: all of them).",
    )
    parser.add_argument(
        "--branch-stride",
        type=int,
        default=1,
        help="Step between branch start frames (default 1).",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=1.0,
        help=(
            "Length of one branch in seconds (default 1.0).  It has to cover the 0.3-1.0 s "
            "reporting window, so values below 1.0 are refused."
        ),
    )
    parser.add_argument(
        "--branch-out",
        type=Path,
        help="Where branches.csv goes.  Defaults to <output-dir>/branches.",
    )
    parser.add_argument(
        "--blend-s",
        type=float,
        default=None,
        help=(
            "Length of the engagement blend a BRANCH starts with, in seconds.  0.0 (the "
            "default) is 'already engaged': the branch's first target is the direct "
            "action-to-target map, which is what the robot was doing when these rows were "
            "recorded.  0.5 reproduces the deploy pipeline's own blend for a branch treated "
            "as a fresh engagement.  The slew limiter is applied either way."
        ),
    )
    parser.add_argument(
        "--first-target",
        choices=("policy", "recorded"),
        default="policy",
        help=(
            "Which target a BRANCH applies on its first tick.  'policy' (the default) is the "
            "policy's own first output through the deploy mapper.  'recorded' applies the "
            "recorded `tgt` row instead, i.e. exactly what the robot's actuator held at that "
            "instant, and closes the loop from tick 1.  Use it to separate a seed whose state "
            "and command disagree from the ring itself: the ring-window rows carry a 0.14 rad "
            "first-target residual, the quiet rows 0.002-0.004 rad."
        ),
    )
    parser.add_argument(
        "--base-from",
        choices=("legacy", "mocap"),
        default="legacy",
        help=(
            "Where a branch's base state comes from.  `legacy` (default) seeds the recorded "
            "robot_wx/wy/wz, the recorded pelvis IMU quaternion, the recorded IMU gyro written "
            "unrotated, and a velocity from the finite difference over t_mono: every earlier "
            "result was produced this way.  `mocap` converts the raw marker-body pose to the "
            "pelvis (deploy config), aligns the capture world to the surveyed floor plane, and "
            "takes the world-frame linear and angular velocity from the capture stamps.  See "
            "tools/closed_loop_replay/mocap_frame.py."
        ),
    )
    parser.add_argument(
        "--mocap-attitude",
        choices=(mocap_frame.ATTITUDE_FULL_MOCAP, mocap_frame.ATTITUDE_IMU_HEADING),
        default=mocap_frame.ATTITUDE_IMU_HEADING,
        help=(
            "Which attitude a `--base-from mocap` branch is seeded with.  "
            "`imu_heading` (default) is R_align Rz(dpsi) R_IMU: the IMU tilt the actor was fed, "
            "with the mocap heading.  `full_mocap` is R_align R_WP: the mocap body's own "
            "attitude, converted to the pelvis."
        ),
    )
    parser.add_argument(
        "--mocap-heading",
        choices=(mocap_frame.HEADING_PER_ROW, mocap_frame.HEADING_FIXED),
        default=mocap_frame.HEADING_PER_ROW,
        help=(
            "How the heading difference between the mocap pelvis attitude and the IMU is taken: "
            "`per_row` (default) each row's own dpsi, or `fixed` one dpsi (the lane median) for "
            "the whole lane, so per-row estimator disagreement is not read as heading motion."
        ),
    )
    parser.add_argument(
        "--gravity-world",
        choices=(mocap_frame.GRAVITY_SIM_Z, mocap_frame.GRAVITY_MOCAP_VERTICAL),
        default=None,
        help=(
            "Gravity direction used by BOTH the physics and the actor's projected_gravity term.  "
            "`mocap_vertical` (the default under --base-from mocap) is R_align @ (0,0,-1), the "
            "capture world's own vertical; `sim_z` is (0,0,-1), normal to the aligned floor.  "
            "Default under --base-from legacy is `sim_z`, unchanged."
        ),
    )
    parser.add_argument(
        "--floor-fit",
        default=str(mocap_frame.FLOOR_FIT_PATH),
        help=(
            "The mocap floor survey whose plane `n . p = d` is the datum under "
            "--base-from mocap (default: the robot-162 survey fit.json)."
        ),
    )
    parser.add_argument(
        "--floor-datum",
        choices=(FLOOR_DATUM_FITTED, FLOOR_DATUM_SURVEYED),
        default=FLOOR_DATUM_FITTED,
        help=(
            "Which datum drives the seeded base HEIGHT under --base-from mocap.  `fitted` "
            "(default) is ONE constant fitted to this lane's own rows (median of p_WP.z minus the "
            "sole-plane FK height, level floor, capture-world vertical): FITTED, not physical, and "
            "chosen so this lane's soles sit on the simulator's ground.  `surveyed` is the measured "
            "floor plane n . p = d.  Both predictions are reported either way; on this lane the "
            "surveyed plane starts the feet about 7.5 mm inside the ground."
        ),
    )
    parser.add_argument(
        "--actuator-work-joints",
        default=None,
        metavar="JOINTS",
        help=(
            "BRANCH mode only: log, at EVERY physics substep of each branch, the simulation "
            "time, qpos, qvel, qfrc_actuator, actuator_force and qfrc_constraint (total and the "
            "joint-limit part) at these joints, comma-separated.  The torque is "
            "qfrc_actuator[dof], the post-clamp generalized actuator force the physics "
            "integrated -- not the position target and not the requested PD torque.  The "
            "trace wraps env.sim.step, because ManagerBasedRlEnv.step exposes no per-substep "
            "hook.  Analysis: actuator_work.py --work-dir <--work-out>."
        ),
    )
    parser.add_argument(
        "--work-out",
        type=Path,
        help="Where the per-substep work CSVs go.  Required with --actuator-work-joints.",
    )
    parser.add_argument(
        "--no-torque-limit",
        action="store_true",
        help=(
            "Disable the actuator torque ceiling.  By default the emitted target goes through "
            "the deploy controller's projection: an over-limit position demand is replaced by "
            "the position that produces exactly the joint's URDF effort limit, which is what "
            "command_composition.h:ApplyTorqueLimit does now.  Use this flag to reproduce a run "
            "recorded before that clamp existed, byte for byte; a run recorded WITH the clamp "
            "reproduces under the default."
        ),
    )
    parser.add_argument(
        "--validation-only",
        action="store_true",
        help="Run validations A and B and stop before the simulator.",
    )
    return parser.parse_args(argv)


def _say(message: str) -> None:
    print(message, flush=True)


def _mjlab_revision() -> str:
    """The mjlab checkout the simulator came from, or "unknown"."""
    try:
        import mjlab

        return _git_head(Path(mjlab.__file__).resolve().parents[2])
    except Exception:  # pragma: no cover - mjlab is optional for the validation only
        return "unknown"


def _git_head(path: Path) -> str:
    try:
        return subprocess.run(
            ["git", "-C", str(path), "rev-parse", "--short", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except Exception:  # pragma: no cover - git is optional for this evidence
        return "unknown"


def validation_a(lane, contract) -> dict:
    """Rebuild the 100 non-ball values from recorded state and diff them."""
    default = contract.default_joint_pos
    previous = observation.previous_action_from_rows(lane.act)
    rebuilt = observation.build_proprioception(
        ang_vel=lane.ang_vel,
        quat_wxyz=lane.quat_wxyz,
        joint_pos=lane.joint_pos,
        joint_vel=lane.joint_vel,
        previous_action=previous,
        command=lane.command,
        default_joint_pos=default,
    )
    full = observation.splice_ball_term(rebuilt, lane.ball_term)
    report = {
        "terms": observation.group_errors(full, lane.obs),
        "row_notes": {
            "the recorder writes each row's own raw action, so the actor's "
            "'actions' term of row k is row k-1's action; the first row of the "
            "engagement has seen none and its term is zero"
        },
    }

    # Negative controls: the same comparison with one plausible mapping error in
    # place.  A test that cannot reject these is not measuring the layout.
    rotated = np.roll(lane.joint_pos, 1, axis=1)
    wrong_joint = observation.build_proprioception(
        ang_vel=lane.ang_vel,
        quat_wxyz=lane.quat_wxyz,
        joint_pos=rotated,
        joint_vel=lane.joint_vel,
        previous_action=previous,
        command=lane.command,
        default_joint_pos=default,
    )
    span = observation.BY_NAME["joint_pos"]
    report["negative_control_joint_order_rotated_by_one"] = {
        "max_abs_diff": float(
            np.abs(wrong_joint[:, span.start : span.stop]
                   - lane.obs[:, span.start : span.stop]).max()
        )
    }
    same_row_action = observation.build_proprioception(
        ang_vel=lane.ang_vel,
        quat_wxyz=lane.quat_wxyz,
        joint_pos=lane.joint_pos,
        joint_vel=lane.joint_vel,
        previous_action=lane.act,
        command=lane.command,
        default_joint_pos=default,
    )
    span = observation.BY_NAME["actions"]
    report["negative_control_actions_taken_from_the_same_row"] = {
        "max_abs_diff": float(
            np.abs(same_row_action[:, span.start : span.stop]
                   - lane.obs[:, span.start : span.stop]).max()
        )
    }
    same_row_gravity = observation.build_proprioception(
        ang_vel=lane.ang_vel,
        quat_wxyz=lane.quat_wxyz,
        joint_pos=lane.joint_pos,
        joint_vel=lane.joint_vel,
        previous_action=previous,
        command=lane.command,
        default_joint_pos=default,
    )
    span = observation.BY_NAME["base_ang_vel"]
    same_row_gravity[:, span.start : span.stop] = 0.0
    report["negative_control_base_ang_vel_zeroed"] = {
        "max_abs_diff": float(
            np.abs(same_row_gravity[:, 0:6] - lane.obs[:, 0:6]).max()
        )
    }
    report["rebuilt"] = rebuilt
    report["full"] = full
    return report


def validation_b(lane, contract, deploy_cfg, actor) -> dict:
    """Run the policy on recorded observations and compare against `tgt` and `pub`."""
    actions = actor(lane.obs)
    raw_targets = np.stack(
        [build_adapter_target(contract, deploy_cfg, action) for action in actions]
    )
    mapper = TargetMapper(
        contract, deploy_cfg, lane.joint_pos[0], deploy_cfg.inference_dt_s
    )
    emitted = np.stack([mapper(action) for action in actions])
    raw_residual = np.abs(raw_targets - lane.target)
    emitted_residual = np.abs(emitted - lane.target)
    # The recorder writes fewer rows than the lane spans control ticks, so a replay
    # that advances one pipeline tick per row runs out of phase after a skipped tick.
    control_ticks = int(round((lane.t_mono[-1] - lane.t_mono[0]) / 0.02)) + 1
    unaligned = np.ones(lane.n, dtype=bool)
    unaligned[1:] = np.abs(lane.obs[1:, 68:97] - lane.act[:-1]).max(axis=1) > 1e-6
    return {
        "actions": actions,
        "raw_targets": raw_targets,
        "emitted_targets": emitted,
        "action_max_abs_diff": float(np.abs(actions - lane.act).max()),
        "raw_per_joint_max_abs_diff": raw_residual.max(axis=0).tolist(),
        "emitted_per_joint_max_abs_diff": emitted_residual.max(axis=0).tolist(),
        "raw_target_max_abs_diff": float(raw_residual.max()),
        "raw_target_median_abs_diff": float(np.median(raw_residual)),
        "raw_target_exact_fraction": float(np.mean(raw_residual < 1e-6)),
        "emitted_target_max_abs_diff": float(emitted_residual.max()),
        "emitted_target_median_abs_diff": float(np.median(emitted_residual)),
        "emitted_target_exact_fraction": float(np.mean(emitted_residual == 0.0)),
        "emitted_frames_at_most_1e4": int(
            np.count_nonzero(emitted_residual.max(axis=1) <= 1e-4)
        ),
        "emitted_frames_above_1e4": int(
            np.count_nonzero(emitted_residual.max(axis=1) > 1e-4)
        ),
        "published_minus_target_max_abs_diff": float(
            np.abs(lane.published - lane.target).max()
        ),
        "one_slew_step_rad": float(
            deploy_cfg.max_rad_s * deploy_cfg.inference_dt_s
        ),
        "lane_control_ticks_spanned": control_ticks,
        "recorded_rows": int(lane.n),
        "control_ticks_without_a_row": control_ticks - int(lane.n),
        "rows_whose_action_did_not_advance": int(np.count_nonzero(unaligned[1:])),
    }


def _print_validation_a(report: dict) -> None:
    _say("\nVALIDATION A -- observation builder (rebuilt from recorded state)")
    _say(f"{'term':18s} {'width':>5s} {'max|d|':>12s} {'median|d|':>12s}"
         f" {'p99|d|':>12s} {'exact':>7s}")
    for name, row in report["terms"].items():
        _say(
            f"{name:18s} {row['width']:5d} {row['max_abs_diff']:12.3e}"
            f" {row['median_abs_diff']:12.3e} {row['p99_abs_diff']:12.3e}"
            f" {100.0 * row['exact_fraction']:6.1f}%"
        )
    _say("negative controls (a wrong mapping must be rejected by the same test):")
    for name, row in report.items():
        if name.startswith("negative_control"):
            _say(f"  {name}: max|d| = {row['max_abs_diff']:.3e}")


def _print_validation_b(report: dict, contract) -> None:
    _say("\nVALIDATION B -- action mapping (policy on the recorded 112-wide obs)")
    _say(
        "  max |policy(obs_k) - recorded act_k|        = "
        f"{report['action_max_abs_diff']:.3e}"
    )
    _say(
        "  max |recorded pub - recorded tgt|          = "
        f"{report['published_minus_target_max_abs_diff']:.3e}"
    )
    _say(
        "  target = default + scale*action:"
        f" max = {report['raw_target_max_abs_diff']:.3e},"
        f" median = {report['raw_target_median_abs_diff']:.3e},"
        f" within 1e-6 on {100.0 * report['raw_target_exact_fraction']:.1f}% of rows"
    )
    _say(
        "  the same target through the deploy blend + slew limit:"
        f" max = {report['emitted_target_max_abs_diff']:.3e}"
        f" (= {report['emitted_target_max_abs_diff'] / report['one_slew_step_rad']:.2f}"
        " slew steps),"
        f" bit-exact on {100.0 * report['emitted_target_exact_fraction']:.1f}% of"
        " entries,"
        f" frames above 1e-4 rad = {report['emitted_frames_above_1e4']}"
        f" of {report['recorded_rows']}"
    )
    _say(
        f"  lane spans {report['lane_control_ticks_spanned']} control ticks but has"
        f" {report['recorded_rows']} rows, so {report['control_ticks_without_a_row']}"
        " ticks have no row;"
        f" {report['rows_whose_action_did_not_advance']} recorded rows did not"
        " advance the action"
    )
    _say(f"{'joint':34s} {'raw max|d|':>12s} {'emitted max|d|':>15s}")
    for joint, raw, emitted in zip(
        contract.joint_names,
        report["raw_per_joint_max_abs_diff"],
        report["emitted_per_joint_max_abs_diff"],
    ):
        _say(f"{joint:34s} {raw:12.3e} {emitted:15.3e}")


def _torque_limiter(args, contract, deploy_cfg):
    """The actuator ceiling the emit-time projection applies, or None when it is disabled."""
    if args.no_torque_limit:
        return None
    return deploy_policy.TorqueLimiter(contract, deploy_cfg)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.blend_s is None:
        args.blend_s = 0.0
    if args.blend_s < 0.0:
        raise SystemExit(f"--blend-s {args.blend_s}: a blend cannot last a negative time")
    if args.blend_s != 0.0 and not args.branch_sweep:
        raise SystemExit(
            "--blend-s only applies to --branch-sweep: the continuous replay starts at the "
            "recorded engagement row, so it keeps the pipeline's own 0.5 s blend"
        )
    if args.actuator_work_joints and not args.branch_sweep:
        raise SystemExit(
            "--actuator-work-joints traces a BRANCH: ManagerBasedRlEnv.step runs the decimation "
            "loop internally and only the branch path is instrumented, so pass --branch-sweep"
        )
    if args.actuator_work_joints and args.work_out is None:
        raise SystemExit("--actuator-work-joints needs --work-out <dir> for the substep CSVs")
    if args.work_out is not None and not args.actuator_work_joints:
        raise SystemExit("--work-out is only written together with --actuator-work-joints")
    if args.gains == "onnx" and args.right_arm_measured:
        raise SystemExit(
            "--gains onnx already takes the damping from the export, which carries the "
            "measured right arm (4.74/4.78/4.38/3.90); pass --gains config to keep "
            "--right-arm-measured"
        )
    if args.bed_tilt:
        # Read by the asset builder when the task config is built, a few lines below.
        os.environ["MJLAB_TENNIS_BED_TILT"] = args.bed_tilt
    if args.gravity_world is None:
        args.gravity_world = (
            mocap_frame.GRAVITY_MOCAP_VERTICAL
            if args.base_from == "mocap"
            else mocap_frame.GRAVITY_SIM_Z
        )
    if args.base_from == "legacy" and args.gravity_world != mocap_frame.GRAVITY_SIM_Z:
        raise SystemExit(
            "--gravity-world mocap_vertical needs --base-from mocap: the vector is the capture "
            "world's vertical carried through the floor alignment, which legacy does not compute"
        )
    if args.base_from == "legacy" and args.floor_datum != FLOOR_DATUM_FITTED:
        raise SystemExit(
            "--floor-datum only applies to --base-from mocap: legacy seeds the recorded mocap "
            "world z, which is neither datum"
        )
    if args.base_from == "mocap" and not args.branch_sweep:
        raise SystemExit(
            "--base-from mocap seeds a BRANCH: the continuous replay starts from the recorded "
            "engagement row, so it has no per-row base state to convert"
        )
    run_dir = Path(args.run_dir).resolve()
    out_dir = Path(args.output_dir) if args.output_dir else run_dir / "closed_loop_replay"
    out_dir.mkdir(parents=True, exist_ok=True)

    lane = load_lane(run_dir)
    contract = load_export(args.onnx)
    deploy_cfg = load_deploy_config(contract, args.deploy_config)
    actor = OnnxActor(contract)
    torque_limiter = _torque_limiter(args, contract, deploy_cfg)
    report: dict = {
        "run_dir": str(run_dir),
        "outputs": str(out_dir),
        "tool_revision": _git_head(_HERE.parent.parent),
        "mjlab_revision": _mjlab_revision(),
        "lane": lane_report(lane),
        "export": {
            "path": contract.path,
            "sha256": contract.sha256,
            "run_path": contract.run_path,
            "observation_names": list(contract.observation_names),
            "action_count": contract.action_count,
            "input_width": actor.width,
        },
        "deploy_config": {
            "path": deploy_cfg.path,
            "max_rad_s": deploy_cfg.max_rad_s,
            "exempt_joints": list(deploy_cfg.exempt_joints),
            "gain_multiplier": deploy_cfg.gain_multiplier,
            "hold_pose_head": {
                name: float(deploy_cfg.hold_pose[i])
                for i, name in enumerate(contract.joint_names)
                if not contract.commanded_joint_mask[i]
            },
        },
        "observation_layout": [
            {"name": term.name, "start": term.start, "stop": term.stop}
            for term in observation.TERMS
        ],
        "torque_limit": (
            torque_limiter.report()
            if torque_limiter is not None
            else {
                "enabled": False,
                "note": "--no-torque-limit: the pre-ceiling controller, so a run recorded "
                        "before the clamp is reproduced byte for byte",
            }
        ),
    }
    _say(
        "actuator torque ceiling: "
        + (
            f"ON, {torque_limiter.limit_nm.min():g}-{torque_limiter.limit_nm.max():g} N.m "
            "(URDF effort limits); an over-limit demand is replaced by the position that "
            "produces exactly the limit"
            if torque_limiter is not None
            else "OFF (--no-torque-limit): the emitted target is the pre-ceiling one"
        )
    )

    started = time.time()
    va = validation_a(lane, contract)
    vb = validation_b(lane, contract, deploy_cfg, actor)
    _print_validation_a(va)
    _print_validation_b(vb, contract)
    report["validation_a"] = {k: v for k, v in va.items() if k not in ("rebuilt", "full")}
    report["validation_b"] = {
        k: v for k, v in vb.items() if k not in ("actions", "raw_targets", "emitted_targets")
    }
    # How a branch is engaged and seeded, recorded in the report the pass leaves behind.  The
    # branch sweep re-arms nothing: on the hardware the 0.5 s engagement blend had already
    # completed when these rows were logged, so a branch starts engaged unless --blend-s says
    # otherwise, and the actor's `actions` term is the row BEFORE the seed row.
    report["engagement"] = {
        "blend_s": float(args.blend_s),
        "pipeline_blend_s": 0.5,
        "scope": "branch sweep only" if args.branch_sweep else "continuous replay (--branch-sweep "
                 "not given; --blend-s not applied)",
        "note": "0.0 means the branch is already engaged: its first target is the direct "
                "action-to-target map, with no pull toward the seeded pose.  The target slew "
                "limiter is unchanged and still applied (the deploy config's 1e6 rad/s makes "
                "it inert).",
        "slew_limit_rad_s": float(deploy_cfg.max_rad_s),
    }
    report["branch_seeding"] = {
        "previous_action": "lane.act[row - 1] -- the actor's `actions` term at row k is row "
                           "k-1's raw action (obs_consistency.md 4.5)",
        "previous_action_row_zero": "row 0 uses lane.act[0], because the lane has no row -1",
        "base_position": "recorded robot_wx/wy/wz (mocap pelvis world position) when that "
                         "row's triple is finite; otherwise the sole-plane FK height at (0, 0)",
        "base_linear_velocity": "first-order finite difference of the recorded position over "
                                "the lane's own t_mono; zero when the row has no usable triple",
        "fallback_flag_column": "base_from_record",
        "first_target": args.first_target,
    }
    _say(
        "branch first target: "
        + (
            "the recorded tgt row (tick 0 reproduces the actuator's own target)"
            if args.first_target == "recorded"
            else "the policy's own first output"
        )
    )
    _say(
        f"\nengagement blend per branch: --blend-s {args.blend_s:g} s"
        + (
            " (engaged: first target is the direct action-to-target map)"
            if args.blend_s == 0.0
            else " (pull from the seeded pose; the hardware had finished its 0.5 s blend)"
        )
    )
    _say(
        "branch previous-action seed: lane.act[row - 1]; row 0 uses lane.act[0]"
    )
    _say(
        "branch base state: recorded robot_wx/wy/wz + its finite difference, FK height and "
        "zero velocity only where that row's triple is not finite"
    )
    # Written before the simulator runs, so the two validation numbers are on disk
    # even if the replay is interrupted, and rewritten at the end.  A stale copy from
    # an earlier invocation can therefore never sit beside fresher artefacts.
    compare.save_report(out_dir / "validation_report.json", report)
    if args.validation_only:
        _say(f"\nvalidation only: wrote {out_dir / 'validation_report.json'}")
        return 0

    ##
    # Closed loop.
    ##
    full_ball_term = None
    full_n = lane.n
    if args.ball_lane_offset:
        full_ball_term = np.asarray(lane.ball_term).copy()
    if args.start_frame > 0:
        lane, _started = _slice_lane(lane, args.start_frame)
        _say(f"starting at lane row {args.start_frame}: {lane.n} frames remain")
    frames = args.frames if args.frames > 0 else lane.n
    ball_series = np.asarray(lane.ball_term)
    if args.ball_lane_offset:
        base = args.start_frame + args.ball_lane_offset
        if base < 0 or base + frames > full_n:
            raise SystemExit(
                f"--ball-lane-offset {args.ball_lane_offset} takes the ball rows to "
                f"{base}..{base + frames - 1}, outside the lane (0..{full_n - 1})"
            )
        ball_series = np.zeros_like(np.asarray(lane.ball_term))
        ball_series[: min(frames, ball_series.shape[0])] = full_ball_term[base : base + frames]
        _say(f"ball history crossed: state row {args.start_frame}, ball rows {base}..{base + frames - 1}")
    height = sole_plane.base_height(lane.joint_pos[0], lane.quat_wxyz[0])
    report["initial_state"] = {
        "base_height_m": float(height),
        "source": "sole-plane FK of the 31 recorded joint angles, "
        "rotated by the recorded pelvis attitude (tools/racket_chain.json)",
        "start_frame": int(args.start_frame),
        "base_xy_m": [0.0, 0.0],
        "base_linear_velocity_m_s": [0.0, 0.0, 0.0],
        "base_angular_velocity_rad_s": lane.ang_vel[0].tolist(),
        "sole_plane_chain": sole_plane.chain_summary(),
        "ball": {
            "position_m": list(sim_env.BALL_PARK_POSITION),
            "note": "parked 100 m away; the run asserts the racket-ball contact "
            "sensor never fires",
        },
    }
    ball_seed_world = None
    args.ball_sim = bool(args.ball_sim)
    if args.ball_on_plate or args.ball_sim:
        lane, skipped = _trim_lane_to_ball(lane)
        report["initial_state"]["frames_skipped_with_zero_ball"] = skipped
        # The trim shortens the lane, so a requested frame count can no longer be honoured.
        frames = min(frames, lane.n)
        if skipped:
            _say(f"skipped {skipped} leading frame(s) whose ball term is zero-filled")
        ball_pelvis = np.asarray(lane.ball_term[0, 0:3], dtype=np.float64)
        rot = _quat_matrix(np.asarray(lane.quat_wxyz[0], dtype=np.float64))
        # The base sits at (0, 0, height) and the observation is pelvis-relative, so the world
        # position is base + R * p_pelvis.  Velocity zero: the recorded ball rests on the plate.
        ball_seed_world = np.array([0.0, 0.0, height]) + rot @ ball_pelvis
        report["initial_state"]["ball"] = {
            "pelvis_frame_m": ball_pelvis.tolist(),
            "world_m": ball_seed_world.tolist(),
            "velocity_m_s": [0.0, 0.0, 0.0],
            "note": "seeded at the recorded first-frame ball position at rest; the contact "
                    "sensor may fire",
        }
        _say(f"ball seeded at {np.round(ball_seed_world, 4).tolist()} (world, at rest)")
    _say(
        f"\nclosed loop: {frames} frames, base height {height:.5f} m, "
        f"task {sim_env.TASK_ID}"
    )
    gravity_direction = None
    if args.base_from == "mocap":
        _plane = mocap_frame.load_floor_plane(args.floor_fit)
        gravity_direction = _gravity_direction(
            mocap_frame.alignment_rotation(_plane.normal), args.gravity_world
        )
    def _gain_pairs(text: str) -> dict[str, float]:
        out: dict[str, float] = {}
        for part in str(text).replace(";", ",").split(","):
            part = part.strip()
            if not part:
                continue
            if "=" not in part:
                raise SystemExit(f"--joint-kp/--joint-kd expects NAME=VALUE, got {part!r}")
            name, value = (piece.strip() for piece in part.split("=", 1))
            if not name.endswith("_joint"):
                name = f"{name}_joint"
            if name in out:
                raise SystemExit(f"{name} appears twice in a gain override")
            out[name] = float(value)
        return out

    kp_override = _gain_pairs(args.joint_kp)
    kd_override = _gain_pairs(args.joint_kd)
    env = sim_env.build_env(
        device=args.device,
        right_arm_measured=args.right_arm_measured,
        joint_stiffness=kp_override or None,
        gravity_direction=gravity_direction,
        joint_damping=(
            {
                **(
                    dict(zip(contract.joint_names, (float(value) for value in contract.kd)))
                    if args.gains == "onnx"
                    else {}
                ),
                **kd_override,
            }
            if (args.gains == "onnx" or kd_override)
            else None
        ),
    )
    robot = env.scene["robot"]
    if gravity_direction is not None:
        # Read back what the compiled model carries, so the vector the physics integrates is a
        # measured number in the report and not only a requested one.
        applied = np.asarray(env.sim.mj_model.opt.gravity, dtype=np.float64)
        magnitude = float(np.linalg.norm(applied))
        report["sim_gravity"] = {
            "requested_direction": [float(value) for value in gravity_direction],
            "applied_vector_m_s2": [float(value) for value in applied],
            "applied_direction": [float(value) for value in applied / magnitude],
            "magnitude_m_s2": magnitude,
            "max_direction_error": float(
                np.abs(applied / magnitude - gravity_direction).max()
            ),
            "read_from": "model.opt.gravity of the compiled scene, after the config was applied",
        }
        _say(
            f"sim gravity applied: {np.round(applied, 6).tolist()} m/s^2 (direction error "
            f"{report['sim_gravity']['max_direction_error']:.3e})"
        )
    sim_default = robot.data.default_joint_pos[0].cpu().numpy().astype(np.float64)
    action_ids = contract.action_joint_indices
    scale = contract.action_scale
    # What the actuators are actually given, read from the compiled model: a position actuator
    # stores -kp in biasprm[:, 1] and -kd in biasprm[:, 2].
    plant = sim_env.plant_gains(env, contract.joint_names)
    _right = [
        name
        for name in contract.joint_names
        if "right_shoulder" in name or "right_elbow" in name or "right_wrist" in name
    ]
    if kp_override or kd_override:
        requested = {
            name: (
                kp_override.get(name, plant[name][0]),
                kd_override.get(name, plant[name][1]),
            )
            for name in sorted({*kp_override, *kd_override})
        }
        wrong = {
            name: {"requested": value, "compiled": plant[name]}
            for name, value in requested.items()
            if abs(plant[name][0] - value[0]) > 1e-6 or abs(plant[name][1] - value[1]) > 1e-6
        }
        report["gain_override"] = {
            "requested_kp": kp_override,
            "requested_kd": kd_override,
            "compiled": {name: list(values) for name, values in requested.items()},
            "mismatch": wrong,
        }
        _say(
            "gain override: "
            + ", ".join(
                f"{name} kp {plant[name][0]:.3f} kd {plant[name][1]:.3f}" for name in requested
            )
        )
        if wrong:
            raise SystemExit(f"the compiled plant did not take the gain override: {wrong}")
    report["sim_plant"] = {
        "gains": args.gains,
        "source": (
            "kp from the task's actuator configuration, kd from the export's `joint_damping` "
            "metadata in contract joint order"
            if args.gains == "onnx"
            else "kp and kd from the task's actuator configuration (the vendor table the "
            "deploy YAML lists)"
        ),
        "per_joint": {
            name: {"kp": kp, "kd": kd} for name, (kp, kd) in plant.items()
        },
        "right_arm_kp": [plant[name][0] for name in _right],
        "right_arm_kd": [plant[name][1] for name in _right],
        "read_from": "model.actuator_biasprm of the compiled scene",
    }
    _say(f"\nsim plant gains per joint -- {report['sim_plant']['source']}")
    _say(f"  {'joint':34s} {'kp':>9s} {'kd':>9s}")
    for name, (kp, kd) in plant.items():
        _say(f"  {name:34s} {kp:9.3f} {kd:9.4f}")
    _say(
        "sim plant right arm kp "
        f"{[round(plant[name][0], 2) for name in _right]} kd "
        f"{[round(plant[name][1], 2) for name in _right]}"
    )
    if args.gains == "onnx":
        # An explicit --joint-kd is the experiment, so it is excluded from the parity check rather
        # than tripping it: the remaining joints must still match the export exactly.
        keep = [i for i, name in enumerate(contract.joint_names) if name not in kd_override]
        injected = np.array([plant[contract.joint_names[i]][1] for i in keep])
        difference = float(np.abs(injected - np.asarray(contract.kd, float)[keep]).max()) if keep else 0.0
        report["sim_plant"]["kd_vs_export_joint_damping_max_abs_diff"] = difference
        _say(
            "injected kd against the export's joint_damping "
            f"({len(keep)} non-overridden joints): max |d| = {difference:.3e}"
        )
        if difference > 1e-9:
            raise SystemExit(
                "the compiled plant's damping does not match the export's joint_damping "
                f"(max |d| = {difference:.3e}): the branch plant would not be the robot's"
            )
    # Verify the tilt seam by compiling the asset twice, with and without the tilt, and taking
    # the rotation between the two racket body quats. Comparing against the nominal constant
    # instead would be wrong: the asset pipeline recentres body frames, so the compiled quat is
    # not RACKET_QUAT. The same pipeline runs on both sides here, so the difference is the tilt.
    import mujoco

    from mjlab.asset_zoo.robots.agibot_x2 import tennis_constants as _tc

    def _racket_quat(env_value):
        previous = os.environ.get(_tc.BED_TILT_ENV)
        if env_value is None:
            os.environ.pop(_tc.BED_TILT_ENV, None)
        else:
            os.environ[_tc.BED_TILT_ENV] = env_value
        try:
            m = _tc.get_tennis_spec().compile()
            bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "tennis_racket")
            return np.asarray(m.body_quat[bid], dtype=np.float64)
        finally:
            if previous is None:
                os.environ.pop(_tc.BED_TILT_ENV, None)
            else:
                os.environ[_tc.BED_TILT_ENV] = previous

    def _mat_of(q):
        out = np.zeros(9)
        mujoco.mju_quat2Mat(out, np.asarray(q, dtype=np.float64))
        return out.reshape(3, 3)

    q_ref = _racket_quat(None)
    q_now = _racket_quat(args.bed_tilt or "0,0,1")
    rot_rel = _mat_of(q_ref).T @ _mat_of(q_now)
    bed_n = rot_rel @ np.array([0.0, 0.0, 1.0])
    bed_n = bed_n / np.linalg.norm(bed_n)
    bed_n = bed_n if bed_n[2] > 0.0 else -bed_n
    bed_ang = float(np.degrees(np.arccos(min(abs(bed_n[2]), 1.0))))
    report["sim_plant"]["bed_tilt"] = {
        "requested": args.bed_tilt or "unset (shipped (0,0,1))",
        "applied_to": "tennis_racket body orientation relative to racket_clamp (RACKET_QUAT)",
        "bed_normal_nominal_racket_frame": [float(v) for v in bed_n],
        "bed_angle_from_nominal_normal_deg": bed_ang,
        "roll_deg": float(np.degrees(np.arctan2(bed_n[1], bed_n[2]))),
        "pitch_deg": float(np.degrees(np.arctan2(-bed_n[0], bed_n[2]))),
        "source": "rotation between the tennis_racket body quat of two compilations of the same "
        "asset, one untilted; the FK chain in tools/racket_chain.json stays nominal",
    }
    _say(
        f"sim racket mount: bed normal {np.round(bed_n, 6).tolist()} in the nominal racket "
        f"frame = {bed_ang:.4f} deg, roll "
        f"{report['sim_plant']['bed_tilt']['roll_deg']:+.3f} pitch "
        f"{report['sim_plant']['bed_tilt']['pitch_deg']:+.3f}"
    )
    report["initial_state"]["base_height_from_sim_default_state_m"] = float(
        robot.data.default_root_state[0, 2].item()
    )
    report["sim_default_vs_export_default_max_abs_diff_rad"] = float(
        np.abs(sim_default - contract.default_joint_pos).max()
    )
    hold_ids = np.nonzero(~contract.commanded_joint_mask)[0]
    seed_joint_vel = np.asarray(lane.joint_vel[0], dtype=np.float64).copy()
    seed_base_ang_vel = np.asarray(lane.ang_vel[0], dtype=np.float64).copy()
    joint_names = [str(n) for n in contract.joint_names]
    obs_joint_vel = np.asarray(lane.obs[0, 37:68], dtype=np.float64).copy()
    obs_base_ang_vel = np.asarray(lane.obs[0, 0:3], dtype=np.float64).copy()

    def _index_list(text, upper):
        out = []
        for part in str(text).replace(";", ",").split(","):
            part = part.strip()
            if not part:
                continue
            value = int(part)
            if not 0 <= value <= upper:
                raise SystemExit(f"index {value} outside 0..{upper}")
            out.append(value)
        return sorted(set(out))

    joint_swap = _index_list(args.seed_joint_vel_obs_indices, seed_joint_vel.size - 1)
    axis_swap = _index_list(args.seed_base_ang_vel_obs_axes, 2)
    if args.seed_joint_vel == "obs":
        joint_swap = [i for i in range(seed_joint_vel.size) if i not in set(int(x) for x in hold_ids)]
    if args.seed_base_ang_vel == "obs":
        axis_swap = [0, 1, 2]
    joint_back = _index_list(args.seed_joint_vel_row_indices, seed_joint_vel.size - 1)
    axis_back = _index_list(args.seed_base_ang_vel_row_axes, 2)
    if set(joint_swap) & set(int(x) for x in hold_ids):
        raise SystemExit("a locked head joint cannot take the observation rate; it is zero there")
    # A row-forced component wins: it is removed from the observation set instead of added to it, so
    # the reverse direction ("all-actor baseline, one component back to row") is expressible.
    joint_swap = [i for i in joint_swap if i not in set(joint_back)]
    axis_swap = [a for a in axis_swap if a not in set(axis_back)]

    joint_changes, identical = [], 0
    joint_swap = sorted(set(joint_swap))
    axis_swap = sorted(set(axis_swap))
    for i in joint_swap:
        old, new = float(seed_joint_vel[i]), float(obs_joint_vel[i])
        if abs(new - old) == 0.0:
            identical += 1
        joint_changes.append(
            {"index": int(i), "joint": joint_names[i] if i < len(joint_names) else "",
             "row": round(old, 6), "obs": round(new, 6), "delta": round(new - old, 6)}
        )
        seed_joint_vel[i] = new
    axis_changes = []
    for a in axis_swap:
        old, new = float(seed_base_ang_vel[a]), float(obs_base_ang_vel[a])
        if abs(new - old) == 0.0:
            identical += 1
        axis_changes.append({"axis": int(a), "row": round(old, 6), "obs": round(new, 6),
                             "delta": round(new - old, 6)})
        seed_base_ang_vel[a] = new
    report["initial_state"]["seed_component_swap"] = {
        "joint_vel_from_obs": joint_changes,
        "base_ang_vel_from_obs": axis_changes,
        "joint_vel_forced_back_to_row": sorted(int(x) for x in joint_back),
        "base_ang_vel_forced_back_to_row": sorted(int(x) for x in axis_back),
        "identical_source_components": identical,
        "frame": "pelvis-frame composition, converted to world once below",
    }
    report["initial_state"]["seed_joint_vel_pelvis_rad_s"] = seed_joint_vel.tolist()
    report["initial_state"]["seed_base_ang_vel_pelvis_rad_s"] = seed_base_ang_vel.tolist()
    report["initial_state"]["seed_sources"] = {
        "joint_vel": args.seed_joint_vel,
        "base_ang_vel": args.seed_base_ang_vel,
        "base_lin_vel": "zero",
    }
    # The recorded gyro and the observation term are PELVIS-frame rates; the free joint's root state
    # takes a WORLD-frame rate (mocap_frame.world_angular_velocity, mjlab/entity.py:921).  Writing the
    # pelvis-frame vector here was a frame bug: the plant then held R_WP^T of the intended rate.
    seed_base_ang_vel_world = np.asarray(
        mocap_frame.world_angular_velocity(lane.quat_wxyz[0], seed_base_ang_vel), dtype=np.float64
    ).reshape(3)
    report["initial_state"]["seed_base_ang_vel_frame"] = "pelvis->world R_WP @ w"
    report["initial_state"]["seed_base_ang_vel_world_rad_s"] = seed_base_ang_vel_world.tolist()
    sim_env.reset_state(
        env,
        joint_pos=lane.joint_pos[0],
        joint_vel=seed_joint_vel,
        base_pos=np.array([0.0, 0.0, height]),
        base_quat_wxyz=lane.quat_wxyz[0],
        base_ang_vel=seed_base_ang_vel_world,
        hold_joint_ids=hold_ids,
        ball_pos_world=ball_seed_world,
    )
    if args.ball_sim and args.ball_seed == "recorded":
        # Keep the logged initial condition.  The recorded history says the ball is almost
        # stationary at the first lane frame (~0.06 m/s across the three slots), so a rest seed
        # is faithful.  Reseating it on the bed would move it by the height it was hanging at,
        # which for this run is 253 mm -- the whole point of starting from the logged state.
        _err = float(np.linalg.norm(sim_env.ball_position(env) - ball_seed_world))
        report["ball_seed_recorded"] = {
            "pelvis_frame_m": np.asarray(lane.ball_term[0, 0:3]).tolist(),
            "world_m": np.asarray(ball_seed_world).tolist(),
            "velocity_m_s": [0.0, 0.0, 0.0],
            "history_ages_s": np.asarray(lane.ball_term[0, 3::4]).tolist(),
            "seed_error_m": _err,
            "source": "ball_hist_pelvis newest slot at the first lane frame, rotated by the "
                      "recorded base attitude; NOT reseated on the string bed",
        }
        _say(
            "ball seeded where the log has it: "
            f"{np.round(np.asarray(ball_seed_world), 4).tolist()} (world, at rest)"
        )
    elif args.ball_sim:
        # Surface contact, not the recorded 4 mm-from-centre point.  The plate comes from the
        # CHAIN, not from the compiled scene: on a warp environment `env.sim.mj_data` is a mirror
        # that has not been synced since the reset, so reading geom_xmat there returns the default
        # pose (this cost two runs).  The chain is verified against the compiled bed to 1.5 mm.
        from racket_orientation import Chain as _Chain

        _chain = _Chain("/home/agiuser/projects/x2_docker/tools/racket_chain.json")
        _q = {n: float(lane.joint_pos[0][i]) for i, n in enumerate(contract.joint_names)}
        _pos, _rot = _chain.fk(_q)[_chain.index["tennis_racket"]]
        _face_pelvis = _pos + _rot @ np.array([0.515, 0.0, 0.0015])
        _normal_pelvis = _rot @ np.array([0.0, 0.0, 1.0])
        _rot_base = _quat_matrix(np.asarray(lane.quat_wxyz[0], dtype=np.float64))
        _base = np.array([0.0, 0.0, height])
        _face_world = _base + _rot_base @ _face_pelvis
        _normal_world = _rot_base @ _normal_pelvis
        _radius = sim_env.ball_radius(env)
        _centre = _face_world + _radius * _normal_world
        _err = sim_env.place_ball(env, _centre)
        report["ball_seed_on_plate"] = {
            "plate_centre_world_m": _face_world.tolist(),
            "plate_normal_world": _normal_world.tolist(),
            "radius_m": _radius,
            "centre_world_m": _centre.tolist(),
            "reseat_error_m": _err,
            "source": "tools/racket_chain.json FK at the recorded first lane frame, rotated by "
                      "the recorded base attitude; agrees with the compiled string bed to 1.5 mm",
        }
        _say(
            f"ball reseated on the bed surface: plate {np.round(_face_world, 4).tolist()} "
            f"normal {np.round(_normal_world, 3).tolist()} radius {_radius:.4f} m"
        )
        _say(
            "ball reseated on the bed surface: centre "
            f"{np.round(report['ball_seed_on_plate']['centre_world_m'], 4).tolist()} "
            f"normal {np.round(report['ball_seed_on_plate']['plate_normal_world'], 3).tolist()} "
            f"radius {report['ball_seed_on_plate']['radius_m']:.4f} m"
        )
    report["initial_state"]["foot_penetration_m"] = sim_env.foot_penetration(env)
    report["initial_state"]["foot_penetration_note"] = (
        "deepest foot sphere below z = 0 just after the initial state was written; "
        "the chain's sole-plane fit and the model's foot spheres differ by about 1 mm"
    )

    # The controller's clock is `1 / command.inference_hz`; the environment's is
    # `timestep * decimation`.  They have to agree or the slew limit integrates at a
    # different rate than the robot's did.
    if abs(float(env.step_dt) - deploy_cfg.inference_dt_s) > 1e-12:
        raise SystemExit(
            f"the environment steps at {env.step_dt} s but the controller at "
            f"{deploy_cfg.inference_dt_s} s; the commanded target cannot match"
        )
    if args.delay_ms < 0.0:
        raise SystemExit(f"--delay-ms {args.delay_ms}: a target delay cannot be negative")
    step_dt = float(env.step_dt)
    delay_ticks = int(round(args.delay_ms / 1000.0 / step_dt))
    report["target_delay"] = {
        "requested_ms": float(args.delay_ms),
        "control_tick_s": step_dt,
        "effective_ticks": delay_ticks,
        "effective_ms": delay_ticks * step_dt * 1000.0,
        "note": "the emitted target is applied this many control ticks after it was computed; "
        "the FIFO starts full of the engagement pose",
    }
    _say(
        f"\ntarget delay: requested {args.delay_ms:g} ms = {delay_ticks} control tick(s) = "
        f"{delay_ticks * step_dt * 1000.0:g} ms at {step_dt * 1000.0:g} ms per tick"
    )
    if delay_ticks * step_dt * 1000.0 != args.delay_ms:
        _say(
            f"  note: {args.delay_ms:g} ms is not a whole number of ticks; the quantised "
            f"delay above is what is applied"
        )
    mapper = TargetMapper(
        contract, deploy_cfg, lane.joint_pos[0], step_dt
    )

    if args.branch_sweep:
        return _branch_sweep(
            args,
            lane,
            contract,
            deploy_cfg,
            actor,
            env,
            sim_default,
            out_dir,
            delay_ticks,
            report,
        )

    ball_ring: list[np.ndarray] = []

    # The age list and the frame spacing between slots for each --ball-history choice.
    # `sim20` is the harness default: one sample per control tick, 0 / 20 / 40 ms.
    # `training60` mirrors the trained condition, whose stream rate is 15 Hz, i.e. one
    # acquisition every 3 control steps (60 ms), with a 40-140 ms stream latency; the slots
    # are 3 / 6 / 9 frames deep, so the newest is 60 ms old.
    # `hw5` mirrors what the deployed publisher actually gives the robot: the three slots
    # arrive 5.2 ms apart (16.2-17.0 ms span in the archived runs, 110-120 Hz publisher),
    # so all three carry nearly the same ball state.
    _HISTORY = {
        "sim20": ((0.0, 0.02, 0.04), (1, 2, 3)),
        "training60": ((0.06, 0.12, 0.18), (3, 6, 9)),
        "hw5": ((0.0, 0.005, 0.010), (1, 1, 1)),
        # What the deployed publisher actually fed the robot on .162: the three slots are
        # 125 ms apart but the newest is only ~25 ms old, so against the trained 60/120/260 ms
        # the spacing is close and the whole stream is ~35 ms fresher.  Depths 1 / 5 / 8 frames
        # give 20 / 100 / 160 ms on a 20 ms control step.
        "hw_spaced": ((0.020, 0.100, 0.160), (1, 5, 8)),
    }
    if args.ball_history not in _HISTORY:
        raise SystemExit(f"--ball-history {args.ball_history}: choose from {sorted(_HISTORY)}")
    _ages, _depths = _HISTORY[args.ball_history]
    _ring_depth = max(_depths)

    def _sim_ball_term(state) -> np.ndarray:
        """The 12 recorded-shape values, built from the SIMULATED ball.

        The adapter's shape is three samples of (x, y, z, age) in the pelvis frame, newest
        first.  The simulator has no transport delay and no capture offset, so the spacing is
        whatever --ball-history asks for; see the table above.
        """
        world = sim_env.ball_position(env)
        quat = np.asarray(state["base_quat"], dtype=np.float64)
        quat = quat / np.linalg.norm(quat)
        rel = world - np.asarray(state["base_pos"], dtype=np.float64)
        pelvis = _quat_matrix(quat).T @ rel
        ball_ring.append(pelvis)
        while len(ball_ring) > _ring_depth:
            ball_ring.pop(0)
        samples = [ball_ring[-d] if len(ball_ring) >= d else ball_ring[0] for d in _depths]
        term = np.zeros(12, dtype=np.float64)
        for k, (position, age) in enumerate(zip(samples, _ages)):
            term[4 * k:4 * k + 3] = position
            term[4 * k + 3] = age
        return term

    hold_world: np.ndarray | None = None

    def observation_fn(state, frame, previous_action):
        """The 112-wide actor input: six terms from the sim, the ball from the sim or the log."""
        nonlocal hold_world
        proprio = observation.build_proprioception(
            ang_vel=state["ang_vel"][None, :],
            quat_wxyz=state["base_quat"][None, :],
            joint_pos=state["joint_pos"][None, :],
            joint_vel=state["joint_vel"][None, :],
            previous_action=previous_action[None, :],
            command=lane.command[frame][None, :],
            default_joint_pos=contract.default_joint_pos,
        )
        if (
            args.ball_sim
            and args.ball_hold_static
            and args.ball_hold_frames
            and frame < args.ball_hold_frames
        ):
            # Static hold: the ball hangs where it was seeded, at rest, and is released from that
            # point when the hold ends.  Nothing of the recorded track is used after seeding.
            if hold_world is None:
                hold_world = np.asarray(sim_env.ball_position(env), dtype=np.float64)
            sim_env.place_ball(env, hold_world)
        elif args.ball_sim and args.ball_hold_frames and frame < args.ball_hold_frames:
            # Hold phase: put the ball where the operator had it, so the policy receives the same
            # ball input the robot did.  The recorded sample is pelvis-relative; the sim's own
            # base pose maps it back to world, so the policy's view stays the recorded one.  The
            # ball is written at rest every frame, which is what a hand does to it.
            if np.any(lane.ball_term[frame]):
                _rb = _quat_matrix(np.asarray(state["base_quat"], dtype=np.float64))
                sim_env.place_ball(
                    env,
                    np.asarray(state["base_pos"], dtype=np.float64)
                    + _rb @ np.asarray(lane.ball_term[frame, 0:3], dtype=np.float64),
                )
        ball_term = (
            _sim_ball_term(state) if args.ball_sim else ball_series[frame]
        )
        return observation.splice_ball_term(proprio, ball_term[None, :])[0]

    def heartbeat(frame: int, total: int) -> None:
        elapsed = time.time() - started
        _say(f"[replay] frame {frame}/{total}  elapsed {elapsed:6.1f} s")

    record = sim_env.run_closed_loop(
        env,
        frames=frames,
        observation_fn=observation_fn,
        policy=actor,
        mapper=mapper,
        action_joint_indices=action_ids,
        sim_default_joint_pos=sim_default,
        action_scale=scale,
        heartbeat=heartbeat,
        heartbeat_every=args.heartbeat_every,
        delay_ticks=delay_ticks,
        initial_target=lane.joint_pos[0],
        target_projection=torque_limiter,
    )

    ctrl_error = np.abs(record.ctrl - record.applied_target).max(axis=0)
    report["actuator_target_check"] = {
        "max_abs_diff_rad": float(ctrl_error.max()),
        "description": "what the actuators were given against the target applied this tick, "
        "which is the emitted target when --delay-ms is 0",
    }
    report["ball_contact_frames"] = int(np.count_nonzero(record.ball_contact))
    report["step_wall_s_mean"] = float(record.wall_s.mean())

    active = np.argsort(-lane.joint_pos.std(axis=0))[: compare.ACTIVE_JOINT_COUNT]
    active = np.sort(active)
    rows = compare.per_joint_table(
        record.joint_pos,
        lane.joint_pos[:frames],
        contract.joint_names,
        contract.action_joint_names,
    )
    frames_summary = compare.frame_series(
        record.joint_pos, lane.joint_pos[:frames], active
    )
    report["comparison"] = {
        "aggregate": compare.aggregate(rows, active),
        "lag_scan": compare.best_lag(record.joint_pos, lane.joint_pos[:frames], active),
        "frames": frames_summary,
        "first_divergence_rule": {
            "threshold_rad": compare.DIVERGENCE_THRESHOLD_RAD,
            "hold_frames": compare.DIVERGENCE_HOLD_FRAMES,
            "joints": "the twelve most active joints by recorded standard deviation",
        },
    }
    report["initial_state"]["base_height_after_reset"] = float(
        record.base_pos[0, 2]
    )

    compare.write_per_joint(out_dir / "per_joint.csv", rows, active)
    compare.write_per_frame(
        out_dir / "per_frame.csv",
        frames_summary,
        contract.joint_names,
        record.joint_pos,
        lane.joint_pos[:frames],
        record.base_pos,
        record.base_quat,
    )
    compare.plot_joint_compare(
        out_dir / "joint_compare.png",
        record.joint_pos,
        lane.joint_pos[:frames],
        contract.joint_names,
        active,
        float(env.step_dt),
    )
    kp, kd = expected_gains(contract, deploy_cfg)
    compare.save_trajectories(
        out_dir / "trajectories.npz",
        {
            "joint_names": np.array(contract.joint_names),
            "action_joint_names": np.array(contract.action_joint_names),
            "sim_joint_pos": record.joint_pos,
            "sim_joint_vel": record.joint_vel,
            "real_joint_pos": lane.joint_pos[:frames],
            "real_joint_vel": lane.joint_vel[:frames],
            "emitted_target": record.target,
            "applied_target": record.applied_target,
            "applied_ctrl": record.ctrl,
            "raw_action": record.raw_action,
            "observation": record.observation,
            # The actor's ACTUAL ball input: this is `ball_series`, which is the crossed series
            # under --ball-lane-offset.  Writing `lane.ball_term` here was a provenance bug: the
            # crossed runs' NPZ carried the uncrossed stream while `observation` carried the
            # crossed one (max difference 1.1643 rad on the newest slot).
            "ball_term": ball_series[:frames],
            "sim_ball_pos": record.ball_pos,
            "ball_loop": "sim" if args.ball_sim else "log",
            "command": lane.command[:frames],
            "sim_base_pos": record.base_pos,
            "sim_base_quat_wxyz": record.base_quat,
            "t_wall": lane.t_wall[:frames],
            "t_mono": lane.t_mono[:frames],
            "expected_kp": kp,
            "expected_kd": kd,
            "export_default_joint_pos": contract.default_joint_pos,
            "sim_default_joint_pos": sim_default,
            "action_scale": scale,
            "documented_chain_height": np.array([height]),
        },
    )
    report["elapsed_s"] = float(time.time() - started)
    compare.save_report(out_dir / "report.json", report)

    aggregate = report["comparison"]["aggregate"]
    _say("\nCLOSED LOOP")
    _say(
        f"  active-joint RMSE {aggregate['active_joint_rmse_rad']:.4f} rad,"
        f" mean r {aggregate['active_joint_mean_correlation']:.2f},"
        f" mean amplitude ratio {aggregate['mean_amplitude_ratio']:.2f}"
    )
    _say(
        f"  all-joint RMS RMSE {aggregate['all_joint_rmse_rad']:.4f} rad,"
        f" worst joint {aggregate['all_joint_rmse_max_joint']}"
        f" {aggregate['all_joint_rmse_max_rad']:.4f} rad"
    )
    lag = report["comparison"]["lag_scan"]
    _say(
        f"  lag scan: best lag {lag['best_lag_frames']} frames"
        f" ({lag['rms_at_best_lag_rad']:.4f} rad) against"
        f" {lag['rms_at_zero_lag_rad']:.4f} rad at zero lag"
    )
    _say(
        f"  first divergence frame {frames_summary['first_divergence_frame']}"
        f" (RMS over 12 active joints > {frames_summary['threshold_rad']} rad"
        f" for {frames_summary['hold_frames']} frames)"
    )
    _say(f"  artefacts in {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
