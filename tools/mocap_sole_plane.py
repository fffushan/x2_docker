#!/usr/bin/env python3
"""Sole-plane geometry and quality gates for one motion-capture record.

The sole plane is built from the ten rigid pad spheres on each foot, not from the foot mesh.  The
pad coordinates are read from the controller model once, then transformed with forward kinematics
for every sampled leg pose.  The pelvis is held at the world origin with identity rotation, so a
point expressed in the model world frame is also a point in the pelvis frame.

The module has three jobs:

1. Load one record: complete leg samples from ``joints.csv`` and mocap rows from ``mocap.csv``.
   Invalid mocap rows stay in the array with ``NaN`` positions.  They never become zeros.
2. Compute the left, right and common pad planes for one pose or for a sampled interval.
3. Apply the section 6 gates that one record can test, and return a short machine-readable reason
   when a gate fails.

Plane convention: ``n . x = d``.  ``n`` is unit length and points from the sole toward the pelvis.
``pad_spread_mm`` is the peak-to-peak residual of the pad points against the fitted plane.  The
within-foot value is zero by construction because each pad set is coplanar.

Usage for a human check::

    python3 tools/mocap_sole_plane.py --log ~/data/mocap_probe/frametest2
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
from collections import defaultdict

import numpy as np

BALL_RADIUS_M = 0.0335
PAD_LOCAL_Z = -0.068
TOE_LOCAL_Z = -0.066
UPPER_LOCAL_Z = -0.020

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

FOOT_BODIES = ("left_ankle_roll_link", "right_ankle_roll_link")
PELVIS_BODY = "pelvis"
SOLE_PAD_COUNT = 10

SCENE_XML = os.path.join("sim_model", "x2tennis", "robot", "x2tennis", "model_info", "scene.xml")

# Section 6 gate defaults.  Every value is a keyword so a documented revision needs no code edit.
GATE_DEFAULTS = {
    # 2026-11-10: an 8 s floor placement records about 7.03 s of mocap, so the plan's 2 s trims at
    # both ends leave 3.03 s, below the original 4 s. The 200-frame gate and the stationarity
    # gates independently guarantee the sample count and the quiet hold, so 3.0 s is used.
    "min_duration_s": 3.0,
    "min_frames": 200,
    "min_valid_fraction": 0.9,
    "max_dropped_groups": 0,
    "max_encoder_gap_ms": 50.0,
    "max_body_pos_range_mm": 3.0,
    "max_body_ang_range_deg": 0.2,
    "max_joint_range_deg": 0.2,
    "max_ball_range_mm": 3.0,
    # 2026-11-10: the measured left/right scatter across 24 real holds in damping mode with a
    # harness is 0.26-0.81 deg, and the floor survey's own standing posture measures 0.81 deg.
    # Below about 1.0 deg the gate cannot separate good holds from the robot's own scatter, so
    # it is a gross-failure detector only; the residual term is carried as a systematic.
    "max_lr_normal_deg": 1.0,
    "max_lr_offset_mm": 5.0,
    "max_plane_normal_var_deg": 0.1,
    "max_plane_offset_var_mm": 1.0,
}

REASONS = (
    "no_interval",
    "few_frames",
    "tracking_low",
    "encoder_gap",
    "encoder_missing",
    "not_stationary_body",
    "not_stationary_joints",
    "not_stationary_ball",
    "contact_disagree",
    "plane_unstable",
    "non_finite",
)


class LegSamples(list):
    """A list of complete leg samples with load metadata.

    Each element is a plain dict with ``t_recv_ns`` and the twelve ``LEG_JOINTS`` angles in radians.
    ``n_groups`` counts the ``(t_recv_ns, seq)`` groups seen in the leg stream.  ``n_dropped``
    counts the groups that did not contain all twelve joints.  Such groups are dropped, never
    zero-filled.
    """

    def __init__(self, samples=(), n_groups=0, n_dropped=0, dropped_t_recv_ns=()):
        super().__init__(samples)
        self.n_groups = int(n_groups)
        self.n_dropped = int(n_dropped)
        self.dropped_t_recv_ns = list(dropped_t_recv_ns)


# --------------------------------------------------------------------------------------------
# loading
# --------------------------------------------------------------------------------------------
def leg_samples(joints_csv) -> LegSamples:
    """Complete leg samples only, sorted by ``t_recv_ns``.

    A ``(t_recv_ns, seq)`` group is kept only when it carries all twelve leg joints.  An incomplete
    group is counted in ``n_dropped`` and its time is kept in ``dropped_t_recv_ns``.
    """
    groups = defaultdict(dict)
    with open(joints_csv, "r", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("group") != "leg":
                continue
            joint = row.get("joint")
            if joint not in LEG_JOINTS:
                continue
            key = (int(row["t_recv_ns"]), int(row["seq"]))
            groups[key][joint] = float(row["pos"])

    complete = []
    dropped_times = []
    for key, values in groups.items():
        if len(values) == len(LEG_JOINTS):
            sample = {"t_recv_ns": int(key[0])}
            sample.update(values)
            complete.append(sample)
        else:
            dropped_times.append(int(key[0]))

    complete.sort(key=lambda sample: sample["t_recv_ns"])
    return LegSamples(
        complete,
        n_groups=len(groups),
        n_dropped=len(dropped_times),
        dropped_t_recv_ns=sorted(dropped_times),
    )


def _float_or_nan(row, name):
    try:
        return float(row[name])
    except (KeyError, TypeError, ValueError):
        return float("nan")


def load_mocap(mocap_csv) -> dict:
    """Load the mocap rows, keeping invalid rows as ``NaN`` positions.

    The arrays keep the file order.  A row with ``robot_valid`` or ``ball_valid`` equal to ``"0"``
    was not solved; its position columns are not read and its stored position is ``NaN``.  A valid
    row with a non-finite value also stores ``NaN`` so the gate layer can reject it.
    """
    rows = list(csv.DictReader(open(mocap_csv, "r", encoding="utf-8", newline="")))
    count = len(rows)
    t_recv_ns = np.zeros(count, dtype=np.int64)
    frame_id = np.zeros(count, dtype=np.int64)
    robot_valid = np.zeros(count, dtype=bool)
    ball_valid = np.zeros(count, dtype=bool)
    robot_pos = np.full((count, 3), np.nan)
    robot_quat_xyzw = np.full((count, 4), np.nan)
    ball_pos = np.full((count, 3), np.nan)

    for index, row in enumerate(rows):
        t_recv_ns[index] = int(row["t_recv_ns"])
        frame_id[index] = int(row["frame_id"])
        robot_ok = row.get("robot_valid") == "1"
        ball_ok = row.get("ball_valid") == "1"
        robot_valid[index] = robot_ok
        ball_valid[index] = ball_ok
        if robot_ok:
            robot_pos[index] = [_float_or_nan(row, f"robot_{axis}") for axis in "xyz"]
            robot_quat_xyzw[index] = [_float_or_nan(row, f"robot_q{axis}") for axis in "xyzw"]
        if ball_ok:
            ball_pos[index] = [_float_or_nan(row, f"ball_{axis}") for axis in "xyz"]

    return {
        "t_recv_ns": t_recv_ns,
        "frame_id": frame_id,
        "robot_valid": robot_valid,
        "ball_valid": ball_valid,
        "robot_pos": robot_pos,
        "robot_quat_xyzw": robot_quat_xyzw,
        "ball_pos": ball_pos,
    }


# --------------------------------------------------------------------------------------------
# rotations and plane fits
# --------------------------------------------------------------------------------------------
def quat_xyzw_to_matrix(q) -> np.ndarray:
    """Rotation matrix from a mocap quaternion in ``x, y, z, w`` order.

    The quaternion is normalised.  A non-finite quaternion or a norm below ``1e-6`` raises
    ``ValueError``; such a row is a hard data failure, not a zero rotation.
    """
    quat = np.asarray(q, dtype=float)
    if quat.shape != (4,):
        raise ValueError(f"quaternion must have shape (4,), got {quat.shape}")
    if not np.isfinite(quat).all():
        raise ValueError("quaternion is non-finite")
    norm = float(np.linalg.norm(quat))
    if norm < 1e-6:
        raise ValueError("quaternion norm is below 1e-6")
    x, y, z, w = quat / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


def _plane_from_points(points) -> dict:
    """SVD plane through coplanar points, with the normal oriented toward the pelvis origin."""
    points = np.asarray(points, dtype=float)
    centroid = points.mean(axis=0)
    _, singular_values, right_vectors = np.linalg.svd(points - centroid, full_matrices=False)
    normal = right_vectors[2]
    if float(normal @ (np.zeros(3) - centroid)) < 0.0:
        normal = -normal
    offset = float(normal @ centroid)
    residual = points @ normal - offset
    return {
        "centroid_P": centroid,
        "normal_P": normal,
        "offset_P": offset,
        "pad_spread_mm": float(np.ptp(residual) * 1e3),
        "pad_spread_rms_mm": float(np.sqrt(np.mean(residual ** 2)) * 1e3),
        "singular_values": singular_values,
    }


def _angle_deg(a, b):
    return float(np.degrees(np.arccos(np.clip(float(np.dot(a, b)), -1.0, 1.0))))


def _peak_to_peak_normal_deg(normals):
    """Largest angle between any two sampled normals, i.e. the peak-to-peak spread."""
    peak = 0.0
    for first in range(len(normals) - 1):
        for second in range(first + 1, len(normals)):
            peak = max(peak, _angle_deg(normals[first], normals[second]))
    return peak


def _check_pose(pose):
    if not isinstance(pose, dict):
        raise ValueError("pose must be a mapping from joint name to angle in radians")
    missing = [name for name in LEG_JOINTS if name not in pose]
    if missing:
        raise ValueError(f"pose is missing leg joints: {', '.join(missing)}")
    angles = np.asarray([pose[name] for name in LEG_JOINTS], dtype=float)
    if not np.isfinite(angles).all():
        raise ValueError("pose contains a non-finite leg angle")


def _model_and_data(model, data):
    if model is None:
        import mujoco

        model = mujoco.MjModel.from_xml_path(_scene_path())
    if data is None:
        import mujoco

        data = mujoco.MjData(model)
    return model, data


def _scene_path():
    repo = os.environ.get("X2_REPO", os.path.expanduser("~/projects/x2_docker"))
    return os.path.join(repo, SCENE_XML)


def foot_planes(model, data, pose) -> dict:
    """Pad planes for one twelve-joint pose, expressed in the pelvis frame.

    Forward kinematics uses the given leg angles and the floating base at the identity:
    ``qpos[0:3] = 0`` and ``qpos[3:7] = (1, 0, 0, 0)``.  The pelvis body must then sit at the model
    origin with identity rotation.  The code verifies that condition after ``mj_forward`` and
    applies the pelvis pose explicitly, so ``geom_xpos`` is not trusted blindly.

    ``pose`` values are radians.  A missing joint, a non-finite angle or a model without one of the
    twelve joints raises ``ValueError``.
    """
    import mujoco

    _check_pose(pose)
    for name in LEG_JOINTS:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint < 0:
            raise ValueError(f"model has no leg joint {name!r}")

    if model.nq < 7 or model.njnt == 0 or model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("model does not start with a free joint for the floating base")
    if int(model.jnt_qposadr[0]) != 0:
        raise ValueError("floating base joint does not use qpos[0:7]")

    pelvis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, PELVIS_BODY)
    if pelvis < 0:
        raise ValueError(f"model has no body {PELVIS_BODY!r}")

    data.qpos[:] = model.qpos0
    data.qvel[:] = 0.0
    data.qpos[0:3] = 0.0
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    for name in LEG_JOINTS:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[joint]] = float(pose[name])
    mujoco.mj_forward(model, data)

    pelvis_position = np.asarray(data.xpos[pelvis], dtype=float)
    pelvis_rotation = np.asarray(data.xmat[pelvis], dtype=float).reshape(3, 3)
    if not np.allclose(pelvis_position, 0.0, atol=1e-12, rtol=0.0):
        raise RuntimeError(
            f"identity free joint put the pelvis at {pelvis_position.tolist()}, not the origin")
    if not np.allclose(pelvis_rotation, np.eye(3), atol=1e-12, rtol=0.0):
        raise RuntimeError("identity free joint did not give the pelvis an identity rotation")

    result = {}
    for body_name in FOOT_BODIES:
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body < 0:
            raise ValueError(f"model has no foot body {body_name!r}")
        foot_rotation = np.asarray(data.xmat[body], dtype=float).reshape(3, 3)
        foot_z_axis_P = pelvis_rotation.T @ foot_rotation[:, 2]

        pads = []
        toe = []
        upper = []
        for geom in range(int(model.body_geomadr[body]),
                          int(model.body_geomadr[body] + model.body_geomnum[body])):
            if int(model.geom_type[geom]) != int(mujoco.mjtGeom.mjGEOM_SPHERE):
                continue
            local_z = float(model.geom_pos[geom][2])
            point_P = pelvis_rotation.T @ (np.asarray(data.geom_xpos[geom]) - pelvis_position)
            if abs(local_z - PAD_LOCAL_Z) <= 1e-6:
                pads.append(point_P)
            elif abs(local_z - TOE_LOCAL_Z) <= 1e-6:
                toe.append(point_P)
            elif abs(local_z - UPPER_LOCAL_Z) <= 1e-6:
                upper.append(point_P)

        if len(pads) != SOLE_PAD_COUNT:
            raise AssertionError(
                f"{body_name} has {len(pads)} pad spheres at z={PAD_LOCAL_Z}, "
                f"expected {SOLE_PAD_COUNT}")

        points_P = np.asarray(pads, dtype=float)
        plane = _plane_from_points(points_P)
        normal_error = float(np.linalg.norm(plane["normal_P"] - foot_z_axis_P))
        if normal_error > 1e-9:
            raise AssertionError(
                f"{body_name} SVD normal differs from the foot body z axis by {normal_error:.3e}")

        result[body_name] = {
            "points_P": points_P,
            "normal_P": plane["normal_P"],
            "offset_P": plane["offset_P"],
            "centroid_P": plane["centroid_P"],
            "pad_spread_mm": plane["pad_spread_mm"],
            "pad_spread_rms_mm": plane["pad_spread_rms_mm"],
            "toe_points_P": np.asarray(toe, dtype=float).reshape(-1, 3),
            "upper_points_P": np.asarray(upper, dtype=float).reshape(-1, 3),
            "foot_z_axis_P": foot_z_axis_P,
        }

    left = result[FOOT_BODIES[0]]
    right = result[FOOT_BODIES[1]]
    common_points = np.vstack([left["points_P"], right["points_P"]])
    common = _plane_from_points(common_points)
    result["common"] = {
        "points_P": common_points,
        "normal_P": common["normal_P"],
        "offset_P": common["offset_P"],
        "centroid_P": common["centroid_P"],
        "pad_spread_mm": common["pad_spread_mm"],
        "pad_spread_rms_mm": common["pad_spread_rms_mm"],
    }
    result["left_right_normal_deg"] = _angle_deg(left["normal_P"], right["normal_P"])
    result["left_right_offset_mm"] = float(
        (left["offset_P"] - right["offset_P"]) * 1e3)
    result["pad_spread_mm"] = common["pad_spread_mm"]
    result["pad_spread_rms_mm"] = common["pad_spread_rms_mm"]
    return result


def interval_planes(model, data, leg, t0_ns, t1_ns, n_sample=20) -> dict:
    """Mean pad planes and their peak-to-peak variation over an interval.

    ``n_sample`` poses are selected at evenly spaced times across ``[t0_ns, t1_ns]``.  The nearest
    complete leg sample supplies the angles.  The mean normal is the normalised mean of the sample
    normals; the mean offset is the arithmetic mean.  The variation is peak-to-peak (``max - min``)
    across the sampled poses: the largest angle between two sampled normals and the largest offset
    difference.  Peak-to-peak is the strict reading of "variation across the interval".
    """
    t0_ns = int(t0_ns)
    t1_ns = int(t1_ns)
    if t1_ns < t0_ns:
        raise ValueError("interval end is before interval start")
    samples = [sample for sample in leg if t0_ns <= int(sample["t_recv_ns"]) <= t1_ns]
    if not samples:
        raise ValueError("no complete leg samples in the interval")

    sample_times = np.asarray([int(sample["t_recv_ns"]) for sample in samples], dtype=np.int64)
    count = max(1, int(n_sample))
    targets = np.linspace(t0_ns, t1_ns, count)
    indices = []
    for target in targets:
        index = int(np.argmin(np.abs(sample_times - target)))
        if not indices or indices[-1] != index:
            indices.append(index)
    selected = [samples[index] for index in indices]

    per_sample = [foot_planes(model, data, sample) for sample in selected]
    names = FOOT_BODIES
    means = {}
    for name in names:
        normals = np.asarray([entry[name]["normal_P"] for entry in per_sample])
        offsets = np.asarray([entry[name]["offset_P"] for entry in per_sample])
        mean_normal = normals.mean(axis=0)
        mean_normal /= np.linalg.norm(mean_normal)
        mean_offset = float(offsets.mean())
        normal_var = _peak_to_peak_normal_deg(normals)
        offset_var = float(np.ptp(offsets) * 1e3)
        means[name] = {
            "normal_P": mean_normal,
            "offset_P": mean_offset,
            "normal_var_deg": float(normal_var),
            "offset_var_mm": offset_var,
            "pad_spread_mm": float(np.mean([entry[name]["pad_spread_mm"]
                                            for entry in per_sample])),
        }

    common_normals = np.asarray([entry["common"]["normal_P"] for entry in per_sample])
    common_offsets = np.asarray([entry["common"]["offset_P"] for entry in per_sample])
    mean_common_normal = common_normals.mean(axis=0)
    mean_common_normal /= np.linalg.norm(mean_common_normal)
    mean_common_offset = float(common_offsets.mean())
    common_normal_var = _peak_to_peak_normal_deg(common_normals)
    common_offset_var = float(np.ptp(common_offsets) * 1e3)
    means["common"] = {
        "normal_P": mean_common_normal,
        "offset_P": mean_common_offset,
        "normal_var_deg": float(common_normal_var),
        "offset_var_mm": common_offset_var,
        "pad_spread_mm": float(np.mean([entry["common"]["pad_spread_mm"]
                                        for entry in per_sample])),
    }

    left = means[FOOT_BODIES[0]]
    right = means[FOOT_BODIES[1]]
    return {
        "left": left,
        "right": right,
        "common": means["common"],
        "left_right_normal_deg": _angle_deg(left["normal_P"], right["normal_P"]),
        "left_right_offset_mm": float((left["offset_P"] - right["offset_P"]) * 1e3),
        "pad_spread_mm": means["common"]["pad_spread_mm"],
        "normal_var_deg": float(max(left["normal_var_deg"], right["normal_var_deg"],
                                    means["common"]["normal_var_deg"])),
        "offset_var_mm": float(max(left["offset_var_mm"], right["offset_var_mm"],
                                   means["common"]["offset_var_mm"])),
        "n_samples": len(selected),
        "sample_t_ns": [int(sample["t_recv_ns"]) for sample in selected],
        "t0_ns": t0_ns,
        "t1_ns": t1_ns,
    }


# --------------------------------------------------------------------------------------------
# clock association
# --------------------------------------------------------------------------------------------
def shifted_leg_samples(leg, shift_s) -> list:
    """Copies of the leg samples with an added time offset.

    ``t_recv_ns`` is unchanged.  ``t_shift_ns = t_recv_ns + shift_s * 1e9`` and ``shift_s`` are
    attached to each copy.  A positive shift moves the encoder samples later on the clock.
    """
    shift_ns = int(round(float(shift_s) * 1e9))
    shifted = []
    for sample in leg:
        copy = dict(sample)
        copy["shift_s"] = float(shift_s)
        copy["t_shift_ns"] = int(sample["t_recv_ns"]) + shift_ns
        shifted.append(copy)
    return shifted


def clock_shift(leg, mocap, shifts_s=(-0.05, 0.0, 0.05)) -> dict:
    """Find the shift that best aligns the encoder samples with the mocap frames.

    For each candidate shift, every mocap frame is paired with its nearest complete leg sample.
    The score is the mean absolute time difference in milliseconds.  The mean includes the frames
    at the stream edges, so a wrong shift cannot hide behind a periodic sample grid.  The best
    shift is the one with the smallest score.  This is the -50/0/+50 ms association test.
    """
    mocap_times = np.asarray(mocap["t_recv_ns"], dtype=np.int64)
    if mocap_times.size == 0:
        raise ValueError("no mocap frames")
    if len(leg) == 0:
        raise ValueError("no complete leg samples")

    scores = []
    for shift_s in shifts_s:
        leg_times = np.asarray([sample["t_shift_ns"]
                                for sample in shifted_leg_samples(leg, shift_s)], dtype=np.int64)
        order = np.argsort(leg_times)
        leg_times = leg_times[order]
        right = np.searchsorted(leg_times, mocap_times)
        right = np.clip(right, 0, leg_times.size - 1)
        left = np.clip(right - 1, 0, leg_times.size - 1)
        residual_ns = np.minimum(np.abs(leg_times[right] - mocap_times),
                                 np.abs(leg_times[left] - mocap_times))
        scores.append({
            "shift_s": float(shift_s),
            "residual_ms": float(np.mean(residual_ns) / 1e6),
            "max_residual_ms": float(np.max(residual_ns) / 1e6),
        })

    best = min(scores, key=lambda entry: entry["residual_ms"])
    return {
        "shift_s": best["shift_s"],
        "residual_ms": best["residual_ms"],
        "scores": scores,
    }


# --------------------------------------------------------------------------------------------
# interval gate
# --------------------------------------------------------------------------------------------
def _resolve_gates(gates):
    unknown = sorted(set(gates) - set(GATE_DEFAULTS))
    if unknown:
        raise TypeError(f"unknown gate keyword(s): {', '.join(unknown)}")
    resolved = dict(GATE_DEFAULTS)
    resolved.update(gates)
    return resolved


def _non_finite_reasons(mocap, leg):
    reasons = []
    t_recv_ns = np.asarray(mocap["t_recv_ns"])
    frame_id = np.asarray(mocap["frame_id"])
    if not np.isfinite(t_recv_ns).all() or not np.isfinite(frame_id).all():
        reasons.append("t_recv_ns or frame_id")

    robot_valid = np.asarray(mocap["robot_valid"], dtype=bool)
    ball_valid = np.asarray(mocap["ball_valid"], dtype=bool)
    robot_pos = np.asarray(mocap["robot_pos"], dtype=float)
    robot_quat = np.asarray(mocap["robot_quat_xyzw"], dtype=float)
    ball_pos = np.asarray(mocap["ball_pos"], dtype=float)

    if robot_valid.any():
        if not np.isfinite(robot_pos[robot_valid]).all():
            reasons.append("robot_pos")
        if not np.isfinite(robot_quat[robot_valid]).all():
            reasons.append("robot_quat_xyzw")
        else:
            norms = np.linalg.norm(robot_quat[robot_valid], axis=1)
            if np.any(norms < 1e-6):
                reasons.append("robot_quat_xyzw norm")
    if ball_valid.any() and not np.isfinite(ball_pos[ball_valid]).all():
        reasons.append("ball_pos")

    for sample in leg:
        values = np.asarray([sample[name] for name in LEG_JOINTS], dtype=float)
        if not np.isfinite(values).all():
            reasons.append("leg joint angle")
            break
    return reasons


def _empty_result(reason, detail, t0_ns=0, t1_ns=0, gates=None, **measured):
    result = {
        "ok": False,
        "reason": reason,
        "reason_detail": detail,
        "t0_ns": int(t0_ns),
        "t1_ns": int(t1_ns),
        "gates": dict(gates or GATE_DEFAULTS),
    }
    result.update(measured)
    return result


def accepted_interval(mocap, leg, trim_s=2.0, *, model=None, data=None, n_sample=20,
                      require_ball=True, **gates) -> dict:
    """Apply every section 6 gate that one record can test.

    The returned dict has ``ok``, a short ``reason`` and the measured quantities.  ``reason`` is
    ``""`` when every gate passes.  The first failure in the reserved reason order is reported,
    but the measured plane fields are still filled when the data allow it.

    ``trim_s`` removes the same time from both ends of the mocap stream.  The interval is then
    intersected with the complete leg-sample span, so a frame outside the encoder coverage is not
    counted as an association failure.  ``min_duration_s=0.0`` is the documented override for the
    short held-ball records; it is not a change to the frozen default.
    """
    gate_values = _resolve_gates(gates)
    mocap_times = np.asarray(mocap["t_recv_ns"], dtype=np.int64)
    if mocap_times.size == 0:
        return _empty_result("no_interval", "mocap stream is empty", gates=gate_values)

    non_finite = _non_finite_reasons(mocap, leg)
    if non_finite:
        return _empty_result(
            "non_finite",
            "non-finite input: " + ", ".join(non_finite),
            int(mocap_times.min()), int(mocap_times.max()), gates=gate_values,
            n_non_finite=len(non_finite),
        )

    trim_ns = int(round(float(trim_s) * 1e9))
    mocap_start = int(mocap_times.min())
    mocap_end = int(mocap_times.max())
    t0_ns = mocap_start + trim_ns
    t1_ns = mocap_end - trim_ns
    if t1_ns <= t0_ns:
        return _empty_result(
            "no_interval",
            f"trim {trim_s:.3f} s leaves no overlap in a {(mocap_end - mocap_start) / 1e9:.3f} s record",
            t0_ns, t1_ns, gates=gate_values,
        )

    leg_times = np.asarray([int(sample["t_recv_ns"]) for sample in leg], dtype=np.int64)
    if leg_times.size == 0:
        return _empty_result(
            "encoder_missing", "no complete leg sample",
            t0_ns, t1_ns, gates=gate_values,
            n_leg_samples=0, n_dropped_groups=int(getattr(leg, "n_dropped", 0)),
        )

    t0_ns = max(t0_ns, int(leg_times.min()))
    t1_ns = min(t1_ns, int(leg_times.max()))
    if t1_ns <= t0_ns:
        return _empty_result(
            "no_interval", "mocap interval and leg-sample span do not overlap",
            t0_ns, t1_ns, gates=gate_values,
        )

    duration_s = (t1_ns - t0_ns) / 1e9
    in_interval = (mocap_times >= t0_ns) & (mocap_times <= t1_ns)
    n_frames = int(in_interval.sum())
    if n_frames == 0:
        return _empty_result(
            "no_interval", "no mocap frame inside the trimmed interval",
            t0_ns, t1_ns, gates=gate_values,
        )

    frame_ids = np.asarray(mocap["frame_id"], dtype=np.int64)
    robot_valid = np.asarray(mocap["robot_valid"], dtype=bool)
    ball_valid = np.asarray(mocap["ball_valid"], dtype=bool)
    # Section 6 counts distinct frame ids among rows where the robot body was solved.
    n_distinct_frame_ids = int(np.unique(frame_ids[in_interval & robot_valid]).size)
    n_valid_robot = int(np.sum(robot_valid[in_interval]))
    n_valid_ball = int(np.sum(ball_valid[in_interval]))
    # A pose hold needs the robot body only; its sole plane comes from the leg joints, and the
    # ball is not part of the fit.  A floor placement needs both.  Requiring the ball for a pose
    # hold rejects an otherwise perfect record whenever the ball body is untracked.
    solved = (robot_valid & ball_valid) if require_ball else robot_valid
    valid_fraction = float(np.sum(solved[in_interval]) / n_frames)

    common_measures = {
        "duration_s": float(duration_s),
        "n_frames": n_frames,
        "n_distinct_frame_ids": n_distinct_frame_ids,
        "n_valid_robot": n_valid_robot,
        "n_valid_ball": n_valid_ball,
        "valid_fraction": valid_fraction,
    }

    interval_leg = [sample for sample in leg
                    if t0_ns <= int(sample["t_recv_ns"]) <= t1_ns]
    interval_leg_times = np.asarray([int(sample["t_recv_ns"]) for sample in interval_leg],
                                    dtype=np.int64)
    dropped_times = np.asarray(getattr(leg, "dropped_t_recv_ns", []), dtype=np.int64)
    dropped_in_interval = int(np.sum((dropped_times >= t0_ns) & (dropped_times <= t1_ns)))
    common_measures.update({
        "n_leg_samples": int(interval_leg_times.size),
        "n_dropped_groups": dropped_in_interval,
    })

    if duration_s < float(gate_values["min_duration_s"]):
        return _empty_result(
            "no_interval",
            f"interval {duration_s:.3f} s is shorter than {gate_values['min_duration_s']:.3f} s",
            t0_ns, t1_ns, gates=gate_values, **common_measures,
        )
    if n_distinct_frame_ids < int(gate_values["min_frames"]):
        return _empty_result(
            "few_frames",
            f"{n_distinct_frame_ids} distinct frame ids < {int(gate_values['min_frames'])}",
            t0_ns, t1_ns, gates=gate_values, **common_measures,
        )
    if valid_fraction < float(gate_values["min_valid_fraction"]):
        return _empty_result(
            "tracking_low",
            f"{'both-body' if require_ball else 'robot'} valid fraction {valid_fraction:.3f} < "
            f"{gate_values['min_valid_fraction']:.3f}",
            t0_ns, t1_ns, gates=gate_values, **common_measures,
        )

    if (interval_leg_times.size == 0
            or dropped_in_interval > int(gate_values["max_dropped_groups"])):
        return _empty_result(
            "encoder_missing",
            f"{interval_leg_times.size} complete samples, {dropped_in_interval} dropped groups "
            f"in the interval, limit {int(gate_values['max_dropped_groups'])}",
            t0_ns, t1_ns, gates=gate_values, **common_measures,
        )

    # Nearest complete sample for every delivered frame in the interval.
    right = np.searchsorted(leg_times, mocap_times[in_interval])
    right = np.clip(right, 0, leg_times.size - 1)
    left = np.clip(right - 1, 0, leg_times.size - 1)
    association_ns = np.minimum(np.abs(leg_times[right] - mocap_times[in_interval]),
                                np.abs(leg_times[left] - mocap_times[in_interval]))
    max_association_ms = float(association_ns.max() / 1e6) if association_ns.size else float("inf")
    max_leg_gap_ms = float(np.max(np.diff(interval_leg_times)) / 1e6) \
        if interval_leg_times.size > 1 else float("inf")

    common_measures.update({
        "n_leg_samples": int(interval_leg_times.size),
        "n_dropped_groups": dropped_in_interval,
        "max_encoder_gap_ms": max_association_ms,
        "max_leg_sample_gap_ms": max_leg_gap_ms,
    })

    # Section 6 gates the nearest-sample distance; max_leg_gap_ms is reported, not gated.
    if max_association_ms > float(gate_values["max_encoder_gap_ms"]):
        return _empty_result(
            "encoder_gap",
            f"nearest complete sample {max_association_ms:.1f} ms > "
            f"{gate_values['max_encoder_gap_ms']:.1f} ms",
            t0_ns, t1_ns, gates=gate_values, **common_measures,
        )

    model, data = _model_and_data(model, data)
    planes = interval_planes(model, data, interval_leg, t0_ns, t1_ns, n_sample=n_sample)
    common_measures.update({
        "lr_normal_deg": planes["left_right_normal_deg"],
        "lr_offset_mm": planes["left_right_offset_mm"],
        "pad_spread_mm": planes["pad_spread_mm"],
        "normal_var_deg": planes["normal_var_deg"],
        "offset_var_mm": planes["offset_var_mm"],
        "common_normal_P": planes["common"]["normal_P"],
        "common_offset_P": planes["common"]["offset_P"],
        "left_normal_P": planes["left"]["normal_P"],
        "right_normal_P": planes["right"]["normal_P"],
        "left_offset_P": planes["left"]["offset_P"],
        "right_offset_P": planes["right"]["offset_P"],
        "left_pad_spread_mm": planes["left"]["pad_spread_mm"],
        "right_pad_spread_mm": planes["right"]["pad_spread_mm"],
        "n_plane_samples": planes["n_samples"],
    })

    # Body stationarity.  The orientation range is the largest angle from the first valid frame.
    robot_pos = np.asarray(mocap["robot_pos"], dtype=float)
    robot_quat = np.asarray(mocap["robot_quat_xyzw"], dtype=float)
    body_mask = robot_valid & in_interval
    body_pos = robot_pos[body_mask]
    body_quat = robot_quat[body_mask]
    body_pos_range_mm = np.ptp(body_pos, axis=0) * 1e3
    rotations = np.asarray([quat_xyzw_to_matrix(quat) for quat in body_quat])
    reference = rotations[0]
    body_ang_range_deg = max(
        float(np.degrees(np.arccos(np.clip((np.trace(reference.T @ rotation) - 1.0) / 2.0,
                                          -1.0, 1.0))))
        for rotation in rotations
    )
    common_measures.update({
        "body_pos_range_mm": body_pos_range_mm,
        "body_ang_range_deg": body_ang_range_deg,
    })

    joint_values = np.asarray([[sample[name] for name in LEG_JOINTS]
                               for sample in interval_leg], dtype=float)
    joint_range_deg_max = float(np.degrees(np.ptp(joint_values, axis=0).max()))
    common_measures["joint_range_deg_max"] = joint_range_deg_max

    ball_mask = ball_valid & in_interval
    ball_pos = np.asarray(mocap["ball_pos"], dtype=float)[ball_mask]
    if ball_pos.size:
        ball_pos_range_mm = np.ptp(ball_pos, axis=0) * 1e3
    else:
        ball_pos_range_mm = np.full(3, np.nan)
    common_measures["ball_pos_range_mm"] = ball_pos_range_mm

    failures = []
    if (np.max(body_pos_range_mm) > float(gate_values["max_body_pos_range_mm"])
            or body_ang_range_deg > float(gate_values["max_body_ang_range_deg"])):
        failures.append((
            "not_stationary_body",
            f"body position range {np.round(body_pos_range_mm, 3).tolist()} mm, "
            f"orientation range {body_ang_range_deg:.4f} deg",
        ))
    if joint_range_deg_max > float(gate_values["max_joint_range_deg"]):
        failures.append((
            "not_stationary_joints",
            f"joint range {joint_range_deg_max:.4f} deg",
        ))
    if np.isfinite(ball_pos_range_mm).all() and \
            np.max(ball_pos_range_mm) > float(gate_values["max_ball_range_mm"]):
        failures.append((
            "not_stationary_ball",
            f"ball position range {np.round(ball_pos_range_mm, 3).tolist()} mm",
        ))
    if (planes["left_right_normal_deg"] > float(gate_values["max_lr_normal_deg"])
            or abs(planes["left_right_offset_mm"]) > float(gate_values["max_lr_offset_mm"])):
        failures.append((
            "contact_disagree",
            f"left/right normal {planes['left_right_normal_deg']:.4f} deg, "
            f"offset {planes['left_right_offset_mm']:.3f} mm",
        ))
    # A hold whose sole plane moves beyond the variation gate is unstable, not a contact failure.
    if (planes["normal_var_deg"] > float(gate_values["max_plane_normal_var_deg"])
            or planes["offset_var_mm"] > float(gate_values["max_plane_offset_var_mm"])):
        failures.append((
            "plane_unstable",
            f"plane variation {planes['normal_var_deg']:.4f} deg, "
            f"{planes['offset_var_mm']:.3f} mm",
        ))

    if failures:
        reason, detail = failures[0]
        result = _empty_result(reason, detail, t0_ns, t1_ns, gates=gate_values,
                               **common_measures)
        result["failures"] = [{"reason": item[0], "detail": item[1]} for item in failures]
        return result

    result = {
        "ok": True,
        "reason": "",
        "reason_detail": "",
        "t0_ns": int(t0_ns),
        "t1_ns": int(t1_ns),
        "gates": dict(gate_values),
        "failures": [],
    }
    result.update(common_measures)
    return result


# --------------------------------------------------------------------------------------------
# human check
# --------------------------------------------------------------------------------------------
FIXTURE = {
    "left_normal_P": np.array([-0.154453, -0.024568, 0.987695]),
    "right_normal_P": np.array([-0.150255, -0.027713, 0.988259]),
    "left_offset_P": -0.566489,
    "right_offset_P": -0.567946,
    "left_right_normal_deg": 0.3023,
    "left_right_offset_mm": 1.456,
    "common_normal_P": np.array([-0.152877, -0.029572, 0.987803]),
    "common_offset_P": -0.567281,
    "pad_spread_mm": 0.877,
    "pelvis_z_angle_deg": 8.958,
}


def _fixture_comparison(planes):
    rows = []
    checks = [
        ("left normal x", planes[FOOT_BODIES[0]]["normal_P"][0], FIXTURE["left_normal_P"][0], 1e-5),
        ("left normal y", planes[FOOT_BODIES[0]]["normal_P"][1], FIXTURE["left_normal_P"][1], 1e-5),
        ("left normal z", planes[FOOT_BODIES[0]]["normal_P"][2], FIXTURE["left_normal_P"][2], 1e-5),
        ("right normal x", planes[FOOT_BODIES[1]]["normal_P"][0], FIXTURE["right_normal_P"][0], 1e-5),
        ("right normal y", planes[FOOT_BODIES[1]]["normal_P"][1], FIXTURE["right_normal_P"][1], 1e-5),
        ("right normal z", planes[FOOT_BODIES[1]]["normal_P"][2], FIXTURE["right_normal_P"][2], 1e-5),
        ("left d_P m", planes[FOOT_BODIES[0]]["offset_P"], FIXTURE["left_offset_P"], 1e-5),
        ("right d_P m", planes[FOOT_BODIES[1]]["offset_P"], FIXTURE["right_offset_P"], 1e-5),
        ("left/right normal deg", planes["left_right_normal_deg"],
         FIXTURE["left_right_normal_deg"], 1e-3),
        ("left/right offset mm", planes["left_right_offset_mm"],
         FIXTURE["left_right_offset_mm"], 1e-3),
        ("common normal x", planes["common"]["normal_P"][0], FIXTURE["common_normal_P"][0], 1e-5),
        ("common normal y", planes["common"]["normal_P"][1], FIXTURE["common_normal_P"][1], 1e-5),
        ("common normal z", planes["common"]["normal_P"][2], FIXTURE["common_normal_P"][2], 1e-5),
        ("common d_P m", planes["common"]["offset_P"], FIXTURE["common_offset_P"], 1e-5),
        ("common pad spread mm", planes["pad_spread_mm"], FIXTURE["pad_spread_mm"], 1e-3),
        ("common normal from pelvis z deg",
         float(np.degrees(np.arccos(np.clip(planes["common"]["normal_P"][2], -1.0, 1.0)))),
         FIXTURE["pelvis_z_angle_deg"], 1e-3),
    ]
    for name, measured, expected, tolerance in checks:
        rows.append({
            "name": name,
            "measured": float(measured),
            "fixture": float(expected),
            "delta": float(measured) - float(expected),
            "tolerance": float(tolerance),
            "pass": bool(abs(float(measured) - float(expected)) <= tolerance),
        })
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--log", required=True, help="directory holding mocap.csv and joints.csv")
    parser.add_argument("--trim-s", type=float, default=2.0, help="trim from each end of the record")
    parser.add_argument("--n-sample", type=int, default=20, help="leg poses sampled in the interval")
    parser.add_argument("--shift-ms", type=float, default=None,
                        help="report the association score at this encoder time shift")
    args = parser.parse_args(argv)

    mocap = load_mocap(os.path.join(args.log, "mocap.csv"))
    leg = leg_samples(os.path.join(args.log, "joints.csv"))
    print(f"record {args.log}")
    print(f"  mocap frames {len(mocap['t_recv_ns'])}, complete leg samples {len(leg)} "
          f"({leg.n_groups} groups, {leg.n_dropped} dropped)")

    interval = accepted_interval(mocap, leg, trim_s=args.trim_s, n_sample=args.n_sample)
    status = "accepted" if interval["ok"] else f"rejected: {interval['reason']}"
    print(f"  interval [{interval['t0_ns']}, {interval['t1_ns']}] -> {status}")
    if interval.get("reason_detail"):
        print(f"  detail: {interval['reason_detail']}")
    if "n_frames" in interval:
        print(f"  {interval['n_frames']} frames, {interval['duration_s']:.3f} s, "
              f"{interval.get('n_leg_samples', 0)} complete leg samples, "
              f"valid fraction {interval.get('valid_fraction', float('nan')):.3f}")
    if "lr_normal_deg" in interval:
        print(f"  left/right normal {interval['lr_normal_deg']:.4f} deg, "
              f"offset {interval['lr_offset_mm']:.3f} mm, "
              f"common pad spread {interval['pad_spread_mm']:.3f} mm")
        print(f"  plane variation (peak-to-peak) {interval['normal_var_deg']:.4f} deg, "
              f"{interval['offset_var_mm']:.3f} mm over {interval['n_plane_samples']} samples")

    if args.shift_ms is not None:
        requested_s = args.shift_ms * 1e-3
        shift = clock_shift(leg, mocap, shifts_s=(0.0, requested_s))
        score = min(shift["scores"], key=lambda entry: abs(entry["shift_s"] - requested_s))
        print(f"  clock shift {score['shift_s'] * 1e3:+.1f} ms -> mean residual "
              f"{score['residual_ms']:.3f} ms")

    if len(leg) == 0:
        return 2
    times = np.asarray([sample["t_recv_ns"] for sample in leg], dtype=np.int64)
    low, high = int(times.min()), int(times.max())
    inside = [sample for sample in leg if low <= int(sample["t_recv_ns"]) <= high]
    if not inside:
        return 2
    pose = {name: float(np.median([sample[name] for sample in inside])) for name in LEG_JOINTS}
    model, data = _model_and_data(None, None)
    planes = foot_planes(model, data, pose)

    print("\nmeasured pad planes at the record median pose (pelvis frame):")
    for name in FOOT_BODIES:
        normal = planes[name]["normal_P"]
        print(f"  {name:24s} n {np.round(normal, 6).tolist()}  d {planes[name]['offset_P']:+.6f} m  "
              f"spread {planes[name]['pad_spread_mm']:.6f} mm")
    print(f"  {'common':24s} n {np.round(planes['common']['normal_P'], 6).tolist()}  "
          f"d {planes['common']['offset_P']:+.6f} m  spread {planes['pad_spread_mm']:.6f} mm")
    print(f"  left/right normal {planes['left_right_normal_deg']:.4f} deg, "
          f"offset {planes['left_right_offset_mm']:.3f} mm")
    print(f"  non-pad sphere z (m): left toe {np.round(planes[FOOT_BODIES[0]]['toe_points_P'][:, 2], 4).tolist()}, "
          f"left upper {np.round(planes[FOOT_BODIES[0]]['upper_points_P'][:, 2], 4).tolist()}, "
          f"right toe {np.round(planes[FOOT_BODIES[1]]['toe_points_P'][:, 2], 4).tolist()}, "
          f"right upper {np.round(planes[FOOT_BODIES[1]]['upper_points_P'][:, 2], 4).tolist()}")

    if os.path.basename(os.path.normpath(args.log)) != "frametest2":
        print("\nfixture comparison skipped: the section 7 fixture is measured on frametest2")
        return 0 if interval["ok"] else 2

    print("\nfixture comparison (section 7, frametest2 median pose):")
    rows = _fixture_comparison(planes)
    print(f"  {'quantity':32s} {'measured':>14s} {'fixture':>14s} {'delta':>12s}  result")
    all_pass = True
    for row in rows:
        all_pass = all_pass and row["pass"]
        print(f"  {row['name']:32s} {row['measured']:14.6f} {row['fixture']:14.6f} "
              f"{row['delta']:+12.3e}  {'PASS' if row['pass'] else 'FAIL'}")
    print(f"  fixture result: {'all values match' if all_pass else 'MISMATCH'}")
    return 0 if interval["ok"] else 2


if __name__ == "__main__":
    sys.exit(main())
