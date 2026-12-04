#!/usr/bin/env python3
"""Offline floor-plane and six-parameter body-to-pelvis fit for one motion-capture session.

This module implements stage B of ``docs/plan/PLAN-mocap-pelvis-fit-tools.md``.  Stage A
(:mod:`mocap_sole_plane`) supplies the sole-pad geometry, the forward-kinematics planes and the
per-record interval gates.  This module adds:

* ``floor``     fits the world floor plane from the ball placements, ``floor_plane.json``.
* ``postures``  writes one row per stationary posture record, ``postures.csv``.
* ``fit``       solves the six-parameter transform, ``fit.json``.
* ``validate``  writes ``validation.json``: held-out checks, bootstrap, leave-one-out, repeat
  groups, systematic sensitivities and the 2 m propagation.
* ``report``    writes plots and a text summary from the four artifacts (matplotlib is imported
  inside that command only).
* ``synthetic`` builds a noiseless session with a known transform and checks the recovery.
  :func:`coplanar_roll_pose` builds the roll postures: both pad planes on one tilted plane.

Frame and sign conventions are frozen by the contract:

* ``q_P = R @ q_B + t`` with ``q_B = R_WB.T @ (p_W - p_WB)``.
* plane convention ``n . x = d``, ``n`` unit and pointing from the sole toward the pelvis.
* mocap quaternions are ``x, y, z, w``.
* one floor point per placement: the per-axis median of the valid ball frames in the accepted
  interval.  Frames are never treated as independent placements.
* the ball rests on the surface, so ``d_surface = d_ball_centre - ball_radius``.

Contract revision 3 scopes the stationary-ball gate to floor placements.  The ball is a drift
monitor during a posture hold, not a measurement input, so pose records report the range and are
not rejected by it.  Any rejected record rejects the session: the fit records are inputs, and the
check and repeat records are gates.  Dropping a rejected ``floor_check``, ``floor_end`` or
``pose_check`` record would leave its gate unmeasured and let the session pass without evidence.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import pathlib
import sys

import numpy as np

import mocap_sole_plane as msp

BALL_RADIUS_M = msp.BALL_RADIUS_M
QUATERNION_CONVENTION = "xyzw"
PLANE_CONVENTION = "n.x = d, n toward robot"

PURPOSES = ("floor_fit", "floor_check", "pose_fit", "pose_check", "floor_end")
FLOOR_PURPOSES = ("floor_fit", "floor_check", "floor_end")
POSE_PURPOSES = ("pose_fit", "pose_check")
MANIFEST_COLUMNS = (
    "record_id", "purpose", "repeat_id", "pose_label", "ball_location_label",
    "operator_contact_ok", "notes",
)
REPEAT_GROUPS = ("pilot", "repeat2", "repeat3")
ANKLE_JOINTS = (
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)

POSTURE_COLUMNS = (
    "record_id", "purpose", "repeat_id", "pose_label", "accepted", "reject_reason",
    "t0_ns", "t1_ns", "n_frames", "n_valid_robot", "valid_fraction", "n_leg_samples",
    "max_encoder_gap_ms", "max_leg_sample_gap_ms",
    "body_pos_range_mm_x", "body_pos_range_mm_y", "body_pos_range_mm_z",
    "body_ang_range_deg", "joint_range_deg_max", "ball_pos_range_mm",
    "n_P_x", "n_P_y", "n_P_z", "d_P_m",
    "lr_normal_deg", "lr_offset_mm", "pad_spread_mm", "normal_var_deg", "offset_var_mm",
)
# ``normal_var_deg`` and ``offset_var_mm`` are peak-to-peak across the sampled poses; the values
# come from ``mocap_sole_plane.interval_planes`` (section 6 revision 4).

# Section 6 floor gates.  ``min_placements`` is the new gate: a plane needs three points.
FLOOR_GATE_DEFAULTS = {
    "min_placements": 3,
    "min_spread_ratio": 0.25,
    "max_rms_residual_mm": 3.0,
    "max_reserved_mm": 5.0,
    "max_floor_end_offset_mm": 3.0,
    "max_floor_end_normal_deg": 0.1,
}

# Section 6 identifiability gates.  ``rank_tol`` is relative to the largest singular value.
FIT_GATE_DEFAULTS = {
    "required_rank": 3,
    "rank_tol": 1e-3,
    "max_condition": 30.0,
}

# Section 6 validation and repeatability gates.
VALIDATION_GATE_DEFAULTS = {
    "max_heldout_normal_deg": 0.25,
    "max_heldout_offset_median_mm": 5.0,
    "max_heldout_offset_max_mm": 10.0,
    "max_heldout_floor_ball_mm": 10.0,
    "max_bootstrap_translation_mm": 10.0,
    "max_bootstrap_rotation_deg": 0.5,
    "bootstrap_draws": 2000,
    "bootstrap_seed": 0,
}

# Section 5 systematic sweep: parameter name and the one-sided bound.  ``joint_bias_deg`` is 0.3 deg
# because the operator poses the robot in damping mode, where gravity sag can bias the joint pose.
SENSITIVITY_PERTURBATIONS = (
    ("floor_offset_mm", 3.0),
    ("ball_radius_mm", 2.0),
    ("sole_offset_mm", 5.0),
    ("joint_bias_deg", 0.3),
)

# The shipped transform, used only as the injected truth of the synthetic session.
SYNTHETIC_ROTATION_RPY_DEG = (-9.389553319976487, 3.897787736418677, 97.335440038706)
SYNTHETIC_TRANSLATION_M = (0.00911768465026596, -0.028910290889658248, 0.0013344558539989393)
SYNTHETIC_FLOOR_NORMAL = np.array([0.03, -0.02, 1.0]) / np.linalg.norm([0.03, -0.02, 1.0])
SYNTHETIC_SURFACE_OFFSET_M = 0.0


# --------------------------------------------------------------------------------------------
# small numerical helpers
# --------------------------------------------------------------------------------------------
def _as_list(values) -> list:
    return [float(value) for value in np.asarray(values, dtype=float).reshape(-1)]


def _unit(vector) -> np.ndarray:
    vector = np.asarray(vector, dtype=float)
    return vector / float(np.linalg.norm(vector))


def skew(vector) -> np.ndarray:
    x, y, z = np.asarray(vector, dtype=float)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rotation_about_axis(axis, angle_rad) -> np.ndarray:
    """Right-handed rotation matrix about ``axis`` by ``angle_rad``."""
    axis = _unit(axis)
    cross = skew(axis)
    return np.eye(3) + math.sin(angle_rad) * cross + (1.0 - math.cos(angle_rad)) * (cross @ cross)


def minimal_rotation(source, target) -> np.ndarray:
    """Smallest rotation that maps the unit vector ``source`` onto ``target``."""
    source = _unit(source)
    target = _unit(target)
    cosine = float(source @ target)
    if cosine > 1.0 - 1e-12:
        return np.eye(3)
    if cosine < -1.0 + 1e-12:
        axis = np.cross(source, [1.0, 0.0, 0.0])
        if float(np.linalg.norm(axis)) < 1e-9:
            axis = np.cross(source, [0.0, 1.0, 0.0])
        return rotation_about_axis(axis, math.pi)
    cross = np.cross(source, target)
    return np.eye(3) + skew(cross) + (skew(cross) @ skew(cross)) / (1.0 + cosine)


def rpy_to_matrix(rpy_deg) -> np.ndarray:
    """``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`` from degrees."""
    roll, pitch, yaw = np.radians(np.asarray(rpy_deg, dtype=float))
    return rotation_about_axis([0.0, 0.0, 1.0], yaw) @ \
        rotation_about_axis([0.0, 1.0, 0.0], pitch) @ \
        rotation_about_axis([1.0, 0.0, 0.0], roll)


def quat_xyzw_from_matrix(rotation) -> np.ndarray:
    """Mocap-order quaternion ``x, y, z, w`` from a rotation matrix, ``w >= 0``."""
    matrix = np.asarray(rotation, dtype=float).reshape(3, 3)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quat = [(matrix[2, 1] - matrix[1, 2]) / scale,
                (matrix[0, 2] - matrix[2, 0]) / scale,
                (matrix[1, 0] - matrix[0, 1]) / scale,
                0.25 * scale]
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        quat = [0.25 * scale,
                (matrix[0, 1] + matrix[1, 0]) / scale,
                (matrix[0, 2] + matrix[2, 0]) / scale,
                (matrix[2, 1] - matrix[1, 2]) / scale]
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        quat = [(matrix[0, 1] + matrix[1, 0]) / scale,
                0.25 * scale,
                (matrix[1, 2] + matrix[2, 1]) / scale,
                (matrix[0, 2] - matrix[2, 0]) / scale]
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        quat = [(matrix[0, 2] + matrix[2, 0]) / scale,
                (matrix[1, 2] + matrix[2, 1]) / scale,
                0.25 * scale,
                (matrix[1, 0] - matrix[0, 1]) / scale]
    quat = np.asarray(quat, dtype=float)
    quat /= np.linalg.norm(quat)
    if quat[3] < 0.0:
        quat = -quat
    return quat


def angle_between_deg(first, second) -> float:
    cosine = float(np.dot(_unit(first), _unit(second)))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def rotation_angle_deg(first, second) -> float:
    """Angle of the relative rotation ``first.T @ second`` in degrees.

    The skew part is used with ``atan2`` so an identical pair returns exactly zero; the trace form
    alone returns a spurious micro-degree angle from rounding near the identity.
    """
    relative = np.asarray(first, dtype=float).T @ np.asarray(second, dtype=float)
    skew_part = 0.5 * np.array([relative[2, 1] - relative[1, 2],
                                relative[0, 2] - relative[2, 0],
                                relative[1, 0] - relative[0, 1]])
    cosine = (float(np.trace(relative)) - 1.0) / 2.0
    return float(np.degrees(math.atan2(float(np.linalg.norm(skew_part)), cosine)))


def _rms(values) -> float:
    values = np.asarray(values, dtype=float)
    return float(np.sqrt(np.mean(values ** 2)))


def _in_plane_basis(normal) -> tuple:
    normal = _unit(normal)
    helper = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    first = _unit(np.cross(normal, helper))
    second = np.cross(normal, first)
    return first, second


def _model_and_data(model=None, data=None) -> tuple:
    if model is None or data is None:
        import mujoco

        repo = os.environ.get("X2_REPO", os.path.expanduser("~/projects/x2_docker"))
        scene = os.path.join(repo, msp.SCENE_XML)
        model = mujoco.MjModel.from_xml_path(scene)
        data = mujoco.MjData(model)
    return model, data


# --------------------------------------------------------------------------------------------
# manifest and record loading
# --------------------------------------------------------------------------------------------
def load_manifest(session) -> list:
    """Manifest rows in file order.

    Every row must name a purpose in :data:`PURPOSES` and a record directory under ``session``.
    A missing or unknown purpose is refused, never defaulted.
    """
    session = pathlib.Path(session)
    path = session / "manifest.csv"
    if not path.is_file():
        raise ValueError(f"manifest not found: {path}")
    records = []
    seen = set()
    with open(path, "r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        header = reader.fieldnames or []
        for column in ("record_id", "purpose"):
            if column not in header:
                raise ValueError(f"manifest is missing the {column!r} column: {path}")
        for row in reader:
            record_id = (row.get("record_id") or "").strip()
            purpose = (row.get("purpose") or "").strip()
            if not record_id:
                raise ValueError(f"manifest row without a record_id: {path}")
            if record_id in seen:
                raise ValueError(f"duplicate record_id {record_id!r} in {path}")
            if purpose not in PURPOSES:
                raise ValueError(
                    f"record {record_id!r}: purpose {purpose!r} is not one of {PURPOSES}")
            record = {column: (row.get(column) or "").strip() for column in MANIFEST_COLUMNS}
            record["record_id"] = record_id
            record["purpose"] = purpose
            record["path"] = session / record_id
            if not record["path"].is_dir():
                raise ValueError(f"record {record_id!r} has no directory: {record['path']}")
            records.append(record)
            seen.add(record_id)
    if not records:
        raise ValueError(f"manifest has no records: {path}")
    return records


def apply_shift(leg, shift_ms) -> msp.LegSamples:
    """Copy of the leg samples with the receipt clock moved by ``shift_ms``.

    A positive shift moves the encoder samples later on the common clock.  The default ``0`` is
    the frozen association; ``-50`` and ``+50`` exercise the static-data assumption.
    """
    shift_ns = int(round(float(shift_ms) * 1e6))
    if shift_ns == 0:
        return leg
    samples = []
    for sample in leg:
        copy = dict(sample)
        copy["t_recv_ns"] = int(sample["t_recv_ns"]) + shift_ns
        samples.append(copy)
    return msp.LegSamples(
        samples,
        n_groups=int(getattr(leg, "n_groups", 0)),
        n_dropped=int(getattr(leg, "n_dropped", 0)),
        dropped_t_recv_ns=[int(value) + shift_ns
                           for value in getattr(leg, "dropped_t_recv_ns", [])],
    )


def analyse_record(record, *, model, data, trim_s=2.0, n_sample=20, shift_ms=0.0, **gates) -> dict:
    """Interval gates, sole plane, body pose and ball point of one record.

    Pose records are accepted with the stationary-ball gate reported but not applied (section 6
    revision 3).  The returned dict always carries ``accepted`` and ``reject_reason``; the measured
    quantities are ``None`` when the record is rejected.
    """
    record_gates = dict(gates)
    ball_gated = record["purpose"] in FLOOR_PURPOSES
    if not ball_gated and "max_ball_range_mm" not in record_gates:
        record_gates["max_ball_range_mm"] = float("inf")

    mocap = msp.load_mocap(record["path"] / "mocap.csv")
    leg = apply_shift(msp.leg_samples(record["path"] / "joints.csv"), shift_ms)
    interval = msp.accepted_interval(
        mocap, leg, trim_s=trim_s, model=model, data=data, n_sample=n_sample,
        require_ball=ball_gated, **record_gates)

    result = {
        "record_id": record["record_id"],
        "purpose": record["purpose"],
        "repeat_id": record["repeat_id"],
        "pose_label": record["pose_label"],
        "ball_location_label": record["ball_location_label"],
        "accepted": bool(interval["ok"]),
        "reject_reason": interval["reason"],
        "reject_detail": interval.get("reason_detail", ""),
        "ball_gated": bool(ball_gated),
        "gates": interval.get("gates", {}),
        "t0_ns": int(interval["t0_ns"]),
        "t1_ns": int(interval["t1_ns"]),
        "n_frames": None,
        "n_valid_robot": None,
        "valid_fraction": None,
        "n_leg_samples": None,
        "max_encoder_gap_ms": None,
        "max_leg_sample_gap_ms": None,
        "body_pos_range_mm": None,
        "body_ang_range_deg": None,
        "joint_range_deg_max": None,
        "ball_pos_range_mm": None,
        "n_P": None,
        "d_P": None,
        "lr_normal_deg": None,
        "lr_offset_mm": None,
        "pad_spread_mm": None,
        "normal_var_deg": None,
        "offset_var_mm": None,
        "ball_point": None,
        "ball_spread_mm": None,
        "R_WB": None,
        "p_WB": None,
        "pose": None,
    }
    if not interval["ok"]:
        return result

    t0_ns = result["t0_ns"]
    t1_ns = result["t1_ns"]
    ball_mask = (mocap["ball_valid"]
                 & (mocap["t_recv_ns"] >= t0_ns)
                 & (mocap["t_recv_ns"] <= t1_ns))
    ball_positions = np.asarray(mocap["ball_pos"], dtype=float)[ball_mask]
    if len(ball_positions):
        result["ball_point"] = np.median(ball_positions, axis=0)
        result["ball_spread_mm"] = np.ptp(ball_positions, axis=0) * 1e3
    else:
        # A pose hold does not need the ball, and a ball body that is not tracked at all yields
        # no valid row.  Only a floor placement needs the point, and it says so through its own
        # gate; np.ptp on an empty array would abort the whole session instead.
        result["ball_point"] = None
        result["ball_spread_mm"] = None

    result["n_P"] = np.asarray(interval["common_normal_P"], dtype=float)
    result["d_P"] = float(interval["common_offset_P"])
    result["lr_normal_deg"] = float(interval["lr_normal_deg"])
    result["lr_offset_mm"] = float(interval["lr_offset_mm"])
    result["pad_spread_mm"] = float(interval["pad_spread_mm"])
    result["normal_var_deg"] = float(interval["normal_var_deg"])
    result["offset_var_mm"] = float(interval["offset_var_mm"])
    result["n_frames"] = int(interval["n_frames"])
    result["n_valid_robot"] = int(interval["n_valid_robot"])
    result["valid_fraction"] = float(interval["valid_fraction"])
    result["n_leg_samples"] = int(interval["n_leg_samples"])
    result["max_encoder_gap_ms"] = float(interval["max_encoder_gap_ms"])
    # Reported, not gated: the association gate already bounds a stream hole (section 6).
    result["max_leg_sample_gap_ms"] = float(interval["max_leg_sample_gap_ms"])
    result["body_pos_range_mm"] = np.asarray(interval["body_pos_range_mm"], dtype=float)
    result["body_ang_range_deg"] = float(interval["body_ang_range_deg"])
    result["joint_range_deg_max"] = float(interval["joint_range_deg_max"])
    result["ball_pos_range_mm"] = np.asarray(interval["ball_pos_range_mm"], dtype=float)

    body_mask = (mocap["robot_valid"]
                 & (mocap["t_recv_ns"] >= t0_ns)
                 & (mocap["t_recv_ns"] <= t1_ns))
    body_times = np.asarray(mocap["t_recv_ns"], dtype=np.int64)[body_mask]
    body_positions = np.asarray(mocap["robot_pos"], dtype=float)[body_mask]
    body_quaternions = np.asarray(mocap["robot_quat_xyzw"], dtype=float)[body_mask]
    midpoint = int(np.argmin(np.abs(body_times - (t0_ns + t1_ns) // 2)))
    result["R_WB"] = msp.quat_xyzw_to_matrix(body_quaternions[midpoint])
    result["p_WB"] = body_positions[midpoint]

    interval_leg = [sample for sample in leg if t0_ns <= int(sample["t_recv_ns"]) <= t1_ns]
    result["pose"] = {
        name: float(np.median([sample[name] for sample in interval_leg]))
        for name in msp.LEG_JOINTS
    }
    return result


def analyse_records(session, *, model=None, data=None, trim_s=2.0, n_sample=20,
                    shift_ms=0.0, **gates) -> list:
    """One analysis dict per manifest row, in manifest order."""
    model, data = _model_and_data(model, data)
    return [
        analyse_record(record, model=model, data=data, trim_s=trim_s, n_sample=n_sample,
                       shift_ms=shift_ms, **gates)
        for record in load_manifest(session)
    ]


# --------------------------------------------------------------------------------------------
# floor plane
# --------------------------------------------------------------------------------------------
def _plane_through_points(points) -> tuple:
    """SVD plane ``(normal, centroid, singular_values)``, normal oriented to positive z."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    centroid = points.mean(axis=0)
    singular_values = np.zeros(3)
    right_vectors = np.eye(3)
    if points.shape[0] >= 2:
        _, values, vectors = np.linalg.svd(points - centroid, full_matrices=False)
        singular_values[:values.size] = values
        right_vectors[:vectors.shape[0]] = vectors
    normal = right_vectors[2]
    if normal[2] < 0.0:
        normal = -normal
    return normal, centroid, singular_values


def fit_floor_plane(placements, *, reserved=(), floor_end=(),
                    ball_radius_m=BALL_RADIUS_M, ball_centre_offset_m=(0.0, 0.0, 0.0),
                    min_placements=3, min_spread_ratio=0.25, max_rms_residual_mm=3.0,
                    max_reserved_mm=5.0, max_floor_end_offset_mm=3.0,
                    max_floor_end_normal_deg=0.1) -> dict:
    """World floor plane from one ball-centre point per placement.

    Fewer than ``min_placements`` points refuse with ``too_few_placements``.  A plane through one
    or two points has no measured normal, so the normal and the surface offset stay ``None``; the
    spread gate is never loosened to fabricate one.

    ``reserved`` holds the ``floor_check`` points; each must stay within ``max_reserved_mm`` of the
    unchanged ball-centre plane.  ``floor_end`` is a separate block: its mean offset change and its
    fitted normal change are compared against the same unchanged plane.
    """
    offset = np.asarray(ball_centre_offset_m, dtype=float)
    placement_points = np.asarray([entry["point_world"] for entry in placements],
                                  dtype=float).reshape(-1, 3) + offset
    reserved_points = np.asarray([entry["point_world"] for entry in reserved],
                                 dtype=float).reshape(-1, 3) + offset
    end_points = np.asarray([entry["point_world"] for entry in floor_end],
                            dtype=float).reshape(-1, 3) + offset

    result = {
        "normal_world": None,
        "surface_offset_m": None,
        "ball_centre_offset_m": _as_list(offset),
        "ball_centre_offset_source": "unknown",
        "ball_radius_m": float(ball_radius_m),
        "placements": [],
        "rms_residual_mm": None,
        "max_residual_mm": None,
        "spread_singular_values": [],
        "spread_second_over_first": 0.0,
        "reserved": [],
        "reserved_max_mm": None,
        "floor_end": {"n": int(len(floor_end)), "mean_offset_change_mm": None,
                      "normal_change_deg": None},
        "n_placements": int(len(placements)),
        "gates": {},
        "accepted": False,
        "reject_reason": "",
    }

    if placement_points.shape[0] < int(min_placements):
        normal, centroid, singular_values = _plane_through_points(placement_points)
        result["spread_singular_values"] = _as_list(singular_values[:2])
        result["spread_second_over_first"] = (
            float(singular_values[1] / singular_values[0]) if singular_values[0] > 0.0 else 0.0)
        result["placements"] = [
            {"record_id": entry["record_id"], "point_world": _as_list(entry["point_world"]),
             "spread_mm": _as_list(entry.get("spread_mm", np.zeros(3))), "residual_mm": None}
            for entry in placements
        ]
        result["reserved"] = [
            {"record_id": entry["record_id"], "residual_mm": None} for entry in reserved
        ]
        result["reject_reason"] = "too_few_placements"
        return result

    normal, centroid, singular_values = _plane_through_points(placement_points)
    d_ball_centre = float(normal @ centroid)
    d_surface = d_ball_centre - float(ball_radius_m)
    residuals_mm = (placement_points @ normal - d_ball_centre) * 1e3
    spread_ratio = (float(singular_values[1] / singular_values[0])
                    if singular_values[0] > 0.0 else 0.0)

    result.update({
        "normal_world": _as_list(normal),
        "surface_offset_m": d_surface,
        "placements": [
            {"record_id": entry["record_id"], "point_world": _as_list(entry["point_world"]),
             "spread_mm": _as_list(entry.get("spread_mm", np.zeros(3))),
             "residual_mm": float(residual)}
            for entry, residual in zip(placements, residuals_mm)
        ],
        "rms_residual_mm": _rms(residuals_mm),
        "max_residual_mm": float(np.max(np.abs(residuals_mm))),
        "spread_singular_values": _as_list(singular_values[:2]),
        "spread_second_over_first": spread_ratio,
    })

    if reserved_points.size:
        reserved_residuals = (reserved_points @ normal - d_ball_centre) * 1e3
        result["reserved"] = [
            {"record_id": entry["record_id"], "residual_mm": float(residual)}
            for entry, residual in zip(reserved, reserved_residuals)
        ]
        result["reserved_max_mm"] = float(np.max(np.abs(reserved_residuals)))
    else:
        result["reserved"] = []
        result["reserved_max_mm"] = None

    end_offset = None
    end_normal_change = None
    if end_points.size:
        end_offset = float(np.mean(end_points @ normal - d_ball_centre) * 1e3)
        if end_points.shape[0] >= int(min_placements):
            end_normal, _, _ = _plane_through_points(end_points)
            end_normal_change = angle_between_deg(normal, end_normal)
    result["floor_end"] = {
        "n": int(end_points.shape[0]),
        "mean_offset_change_mm": end_offset,
        "normal_change_deg": end_normal_change,
    }

    if spread_ratio < float(min_spread_ratio):
        result["reject_reason"] = "floor_spread"
    elif float(result["rms_residual_mm"]) > float(max_rms_residual_mm):
        result["reject_reason"] = "floor_residual"
    elif result["reserved_max_mm"] is not None and \
            float(result["reserved_max_mm"]) > float(max_reserved_mm):
        result["reject_reason"] = "reserved_residual"
    elif (end_offset is not None
          and abs(end_offset) > float(max_floor_end_offset_mm)
          or (end_normal_change is not None
              and end_normal_change > float(max_floor_end_normal_deg))):
        result["reject_reason"] = "floor_end_drift"
    else:
        result["accepted"] = True
    return result


def build_floor(records, *, ball_radius_m=BALL_RADIUS_M,
                ball_centre_offset_m=(0.0, 0.0, 0.0), min_placements=3,
                min_spread_ratio=0.25, max_rms_residual_mm=3.0, max_reserved_mm=5.0,
                max_floor_end_offset_mm=3.0, max_floor_end_normal_deg=0.1) -> dict:
    """Floor fit from every accepted floor record, in manifest order."""

    def _entries(purpose):
        return [
            {"record_id": record["record_id"], "point_world": record["ball_point"],
             "spread_mm": record["ball_spread_mm"]}
            for record in records
            if record["purpose"] == purpose and record["accepted"]
        ]

    return fit_floor_plane(
        _entries("floor_fit"),
        reserved=_entries("floor_check"),
        floor_end=_entries("floor_end"),
        ball_radius_m=ball_radius_m,
        ball_centre_offset_m=ball_centre_offset_m,
        min_placements=min_placements,
        min_spread_ratio=min_spread_ratio,
        max_rms_residual_mm=max_rms_residual_mm,
        max_reserved_mm=max_reserved_mm,
        max_floor_end_offset_mm=max_floor_end_offset_mm,
        max_floor_end_normal_deg=max_floor_end_normal_deg,
    )


# --------------------------------------------------------------------------------------------
# six-parameter fit
# --------------------------------------------------------------------------------------------
def plane_correspondence(n_W, d_W, R_WB, p_WB) -> tuple:
    """World floor plane in the marker frame: ``n_B = R_WB.T n_W``, ``d_B = d_W - n_W.p_WB``."""
    normal_W = _unit(n_W)
    rotation_WB = np.asarray(R_WB, dtype=float).reshape(3, 3)
    position_WB = np.asarray(p_WB, dtype=float).reshape(3)
    return rotation_WB.T @ normal_W, float(d_W - normal_W @ position_WB)


def offset_residual_mm(n_P, d_P, d_B, translation) -> float:
    """Plane-equation residual ``n_P . t - (d_P - d_B)`` in millimetres."""
    return float((_unit(n_P) @ np.asarray(translation, dtype=float).reshape(3)
                  - (float(d_P) - float(d_B))) * 1e3)


def build_holds(records, n_W, d_W, purpose="pose_fit") -> list:
    """Accepted holds with the marker-frame and pelvis-frame plane correspondences."""
    holds = []
    for record in records:
        if record["purpose"] != purpose or not record["accepted"]:
            continue
        n_B, d_B = plane_correspondence(n_W, d_W, record["R_WB"], record["p_WB"])
        holds.append({
            "record_id": record["record_id"],
            "repeat_id": record["repeat_id"],
            "pose_label": record["pose_label"],
            "n_P": np.asarray(record["n_P"], dtype=float),
            "d_P": float(record["d_P"]),
            "n_B": n_B,
            "d_B": d_B,
            "R_WB": np.asarray(record["R_WB"], dtype=float),
            "p_WB": np.asarray(record["p_WB"], dtype=float),
            "pose": dict(record["pose"]),
            "ball_point": np.asarray(record["ball_point"], dtype=float),
            "n_frames": int(record["n_frames"] or 0),
        })
    return holds


def wahba_rotation(n_B, n_P) -> np.ndarray:
    """Proper rotation ``R`` with ``R @ n_Bi ~ n_Pi``, equal weight per hold.

    The SVD solution is the Wahba solution for unit vectors.  The smallest singular direction is
    flipped when needed so the determinant is ``+1``; a reflection is never returned.
    """
    first = np.asarray(n_B, dtype=float).reshape(-1, 3)
    second = np.asarray(n_P, dtype=float).reshape(-1, 3)
    if first.shape != second.shape or first.shape[0] == 0:
        raise ValueError("Wahba rotation needs one normal pair per hold")
    left, _, right = np.linalg.svd(first.T @ second)
    determinant = float(np.linalg.det(right.T @ left.T))
    correction = np.diag([1.0, 1.0, 1.0 if determinant >= 0.0 else -1.0])
    return right.T @ correction @ left.T


def _matrix_rank(singular_values, rank_tol) -> int:
    if singular_values.size == 0:
        return 0
    return int(np.count_nonzero(singular_values > float(rank_tol) * float(singular_values[0])))


def fit_transform(holds, *, rank_tol=1e-3) -> dict:
    """Closed-form six-parameter fit of one hold set.

    Order follows the parent plan section 7: marker-frame normals and offsets, Wahba rotation,
    then a linear least-squares translation.  ``rank_N`` counts singular values of ``N`` above
    ``rank_tol * s_max``; the condition number is reported independently of that tolerance.
    """
    holds = list(holds)
    if not holds:
        raise ValueError("no holds to fit")
    n_B = np.asarray([hold["n_B"] for hold in holds], dtype=float)
    n_P = np.asarray([hold["n_P"] for hold in holds], dtype=float)
    d_B = np.asarray([hold["d_B"] for hold in holds], dtype=float)
    d_P = np.asarray([hold["d_P"] for hold in holds], dtype=float)

    rotation = wahba_rotation(n_B, n_P)
    translation, *_ = np.linalg.lstsq(n_P, d_P - d_B, rcond=None)

    rotated = n_B @ rotation.T
    normal_angles_deg = np.degrees(np.arccos(
        np.clip(np.sum(n_P * rotated, axis=1), -1.0, 1.0)))
    offset_residuals_mm = (n_P @ translation - (d_P - d_B)) * 1e3

    singular_values = np.linalg.svd(n_P, compute_uv=False)
    singular_max = float(singular_values[0]) if singular_values.size else 0.0
    singular_min = float(singular_values[-1]) if singular_values.size else 0.0
    if singular_values.size >= 3 and singular_min > 0.0:
        condition = min(singular_max / singular_min, float(np.finfo(float).max))
    else:
        condition = float(np.finfo(float).max)

    information = np.sum([np.eye(3) - np.outer(normal, normal) for normal in n_P], axis=0)
    information_eigenvalues = np.linalg.eigvalsh(information)

    return {
        "R": rotation,
        "t": np.asarray(translation, dtype=float),
        "det_rotation": float(np.linalg.det(rotation)),
        "n_holds": int(len(holds)),
        "normal_angles_deg": [float(value) for value in normal_angles_deg],
        "offset_residuals_mm": [float(value) for value in offset_residuals_mm],
        "rms_normal_deg": _rms(normal_angles_deg),
        "rms_offset_mm": _rms(offset_residuals_mm),
        "singular_values_N": [float(value) for value in singular_values],
        "rank_N": _matrix_rank(singular_values, rank_tol),
        "rank_tol": float(rank_tol),
        "condition_N": float(condition),
        "rotation_information_eigenvalues": [float(value) for value in information_eigenvalues],
    }


def predict_world_plane(R, t, n_P, d_P, R_WB, p_WB) -> tuple:
    """Sole plane in the world frame predicted by a candidate ``(R, t)``."""
    normal_W = np.asarray(R_WB, dtype=float) @ np.asarray(R, dtype=float).T @ _unit(n_P)
    offset_W = float(d_P) + float(normal_W @ np.asarray(p_WB, dtype=float)) \
        - float(_unit(n_P) @ np.asarray(t, dtype=float))
    return normal_W, offset_W


# --------------------------------------------------------------------------------------------
# outcome label
# --------------------------------------------------------------------------------------------
def evaluate_outcome(*, data_failures, floor_accepted, fit, validation, systematic_complete,
                     required_rank=3, max_condition=30.0) -> dict:
    """One of the four contract labels, in the frozen precedence.

    ``rank_N`` and ``condition_N`` are independent triggers, so a small ``rank_tol`` can never
    decide the verdict alone.  Held-out validation is evaluated only after the excitation screen:
    a fit without three independent normals is not validated, it is declined.  The four labels are
    exhaustive, so a held-out failure has no ``model_consistent_candidate`` label and falls to
    ``reject_data`` with the failing quantity in the reason list.
    """
    reasons = list(data_failures)
    if not floor_accepted:
        reasons.append("floor fit not accepted")
    if fit is None:
        reasons.append("no six-parameter fit")
    if reasons:
        return {"outcome": "reject_data", "reasons": reasons}

    excitation = []
    if fit["rank_N"] < int(required_rank):
        excitation.append(f"rank_N {fit['rank_N']} < {int(required_rank)}")
    if fit["condition_N"] > float(max_condition):
        excitation.append(f"condition_N {fit['condition_N']:.3g} > {float(max_condition):g}")
    if min(fit["rotation_information_eigenvalues"]) <= 0.0:
        excitation.append(
            "rotation information eigenvalue "
            f"{min(fit['rotation_information_eigenvalues']):.3g} <= 0")
    if excitation:
        return {"outcome": "insufficient_excitation", "reasons": excitation}

    if validation is None or not validation.get("available"):
        return {"outcome": "reject_data", "reasons": ["held-out validation data unavailable"]}
    if validation["failures"]:
        return {"outcome": "reject_data", "reasons": list(validation["failures"])}
    if systematic_complete:
        return {"outcome": "candidate_for_adoption_review",
                "reasons": ["all checks pass with a stated uncertainty budget"]}
    return {"outcome": "model_consistent_candidate",
            "reasons": ["fit and held-out validation pass; systematic bounds incomplete"]}


# --------------------------------------------------------------------------------------------
# uncertainty and validation
# --------------------------------------------------------------------------------------------
def held_out_check(holds, n_W, d_W, R, t, ball_radius_m=BALL_RADIUS_M) -> dict:
    """Residuals of the held-out postures against the unchanged floor plane."""
    normal_deg = []
    offset_mm = []
    floor_ball_mm = []
    records = []
    for hold in holds:
        normal_W, offset_W = predict_world_plane(
            R, t, hold["n_P"], hold["d_P"], hold["R_WB"], hold["p_WB"])
        normal_residual = angle_between_deg(normal_W, n_W)
        offset_residual = (offset_W - float(d_W)) * 1e3
        # The ball surface point is the centre minus the radius along the measured floor normal.
        surface_point = np.asarray(hold["ball_point"], dtype=float) \
            - float(ball_radius_m) * _unit(n_W)
        ball_surface = float(normal_W @ surface_point - offset_W) * 1e3
        normal_deg.append(normal_residual)
        offset_mm.append(offset_residual)
        floor_ball_mm.append(ball_surface)
        records.append({
            "record_id": hold["record_id"],
            "normal_deg": float(normal_residual),
            "offset_mm": float(offset_residual),
            "floor_ball_mm": float(ball_surface),
        })
    if not records:
        return {
            "available": False,
            "normal_deg_max": None,
            "offset_median_mm": None,
            "offset_max_mm": None,
            "floor_ball_max_mm": None,
            "records": [],
        }
    absolute_offsets = np.abs(offset_mm)
    return {
        "available": True,
        "normal_deg_max": float(np.max(normal_deg)),
        "offset_median_mm": float(np.median(absolute_offsets)),
        "offset_max_mm": float(np.max(absolute_offsets)),
        "floor_ball_max_mm": float(np.max(np.abs(floor_ball_mm))),
        "records": records,
    }


def bootstrap_holds(holds, R, t, *, draws=2000, seed=0, rank_tol=1e-3) -> dict:
    """Resample whole holds, never frames, and refit.

    Each draw takes ``len(holds)`` holds with replacement, so a long record has the same weight as
    a short one.  ``n_frames`` is metadata and cannot enter the draw.
    """
    holds = list(holds)
    if not holds:
        return {"draws": int(draws), "seed": int(seed), "translation_95_radius_mm": None,
                "rotation_95_deg": None, "translation_max_mm": None, "rotation_max_deg": None}
    generator = np.random.default_rng(int(seed))
    translation_errors = []
    rotation_errors = []
    for _ in range(int(draws)):
        indices = generator.integers(0, len(holds), len(holds))
        draw = [holds[int(index)] for index in indices]
        fitted = fit_transform(draw, rank_tol=rank_tol)
        translation_errors.append(float(np.linalg.norm(fitted["t"] - t)) * 1e3)
        rotation_errors.append(rotation_angle_deg(R, fitted["R"]))
    return {
        "draws": int(draws),
        "seed": int(seed),
        "translation_95_radius_mm": float(np.percentile(translation_errors, 95)),
        "rotation_95_deg": float(np.percentile(rotation_errors, 95)),
        "translation_max_mm": float(np.max(translation_errors)),
        "rotation_max_deg": float(np.max(rotation_errors)),
    }


def leave_one_out(holds, R, t, *, rank_tol=1e-3) -> dict:
    """Refit without each hold; the largest change names the influential hold."""
    holds = list(holds)
    if len(holds) < 2:
        return {"n": len(holds), "translation_max_mm": None, "rotation_max_deg": None,
                "records": []}
    records = []
    for index, hold in enumerate(holds):
        reduced = holds[:index] + holds[index + 1:]
        fitted = fit_transform(reduced, rank_tol=rank_tol)
        records.append({
            "record_id": hold["record_id"],
            "translation_mm": float(np.linalg.norm(fitted["t"] - t)) * 1e3,
            "rotation_deg": rotation_angle_deg(R, fitted["R"]),
        })
    return {
        "n": len(holds),
        "translation_max_mm": float(max(entry["translation_mm"] for entry in records)),
        "rotation_max_deg": float(max(entry["rotation_deg"] for entry in records)),
        "records": records,
    }


def group_fits(holds, R, t, *, rank_tol=1e-3) -> dict:
    """Fit each repeat group separately and compare it with the combined solution."""
    holds = list(holds)
    result = {}
    for group in REPEAT_GROUPS + ("all",):
        subset = holds if group == "all" else [hold for hold in holds
                                               if hold["repeat_id"] == group]
        if not subset:
            result[group] = {"n_holds": 0, "rank_N": None, "condition_N": None,
                             "rms_normal_deg": None, "rms_offset_mm": None,
                             "rotation_from_combined_deg": None,
                             "translation_from_combined_mm": None}
            continue
        fitted = fit_transform(subset, rank_tol=rank_tol)
        result[group] = {
            "n_holds": int(fitted["n_holds"]),
            "rank_N": int(fitted["rank_N"]),
            "condition_N": float(fitted["condition_N"]),
            "rms_normal_deg": float(fitted["rms_normal_deg"]),
            "rms_offset_mm": float(fitted["rms_offset_mm"]),
            "rotation_from_combined_deg": rotation_angle_deg(R, fitted["R"]),
            "translation_from_combined_mm": float(np.linalg.norm(fitted["t"] - t)) * 1e3,
        }
    return result


def _biased_holds(holds, model, data, bias_deg, joints=ANKLE_JOINTS) -> list:
    biased = []
    for hold in holds:
        pose = dict(hold["pose"])
        for name in joints:
            pose[name] = pose[name] + math.radians(float(bias_deg))
        planes = msp.foot_planes(model, data, pose)
        copy = dict(hold)
        copy["pose"] = pose
        copy["n_P"] = np.asarray(planes["common"]["normal_P"], dtype=float)
        copy["d_P"] = float(planes["common"]["offset_P"])
        biased.append(copy)
    return biased


def _sensitivity_entry(parameter, delta, nominal, fitted) -> dict:
    return {
        "parameter": parameter,
        "delta": float(delta),
        "translation_mm": float(np.linalg.norm(fitted["t"] - nominal["t"])) * 1e3,
        "rotation_deg": rotation_angle_deg(nominal["R"], fitted["R"]),
    }


def sensitivity_report(holds, n_W, d_W, nominal, *, model, data, rank_tol=1e-3) -> list:
    """Systematic sweep of the section 5 perturbations, both signs of each bound.

    The floor offset moves ``d_W`` along ``n_W``; the ball radius moves it the other way because
    ``d_surface = d_ball_centre - radius``; a common sole offset moves every ``d_P``; a joint bias
    recomputes the sole plane with forward kinematics.
    """
    n_W = _unit(n_W)
    d_W = float(d_W)
    entries = []
    for parameter, bound in SENSITIVITY_PERTURBATIONS:
        for sign in (1.0, -1.0):
            delta = sign * float(bound)
            if parameter == "floor_offset_mm":
                perturbed_floor = d_W + delta * 1e-3
                fitted = _refit_with_floor(holds, n_W, perturbed_floor, rank_tol)
            elif parameter == "ball_radius_mm":
                fitted = _refit_with_floor(holds, n_W, d_W - delta * 1e-3, rank_tol)
            elif parameter == "sole_offset_mm":
                shifted = []
                for hold in holds:
                    copy = dict(hold)
                    copy["d_P"] = float(hold["d_P"]) + delta * 1e-3
                    shifted.append(copy)
                fitted = fit_transform(shifted, rank_tol=rank_tol)
            elif parameter == "joint_bias_deg":
                fitted = fit_transform(
                    _biased_holds(holds, model, data, delta), rank_tol=rank_tol)
            else:
                raise ValueError(f"unknown sensitivity parameter {parameter!r}")
            entries.append(_sensitivity_entry(parameter, delta, nominal, fitted))
    return entries


def _refit_with_floor(holds, n_W, d_W, rank_tol) -> dict:
    moved = []
    for hold in holds:
        n_B, d_B = plane_correspondence(n_W, d_W, hold["R_WB"], hold["p_WB"])
        copy = dict(hold)
        copy["n_B"] = n_B
        copy["d_B"] = d_B
        moved.append(copy)
    return fit_transform(moved, rank_tol=rank_tol)


def propagation_2m(bootstrap, lever_m=2.0) -> dict:
    """Worst-case point error at ``lever_m`` from the random interval, in millimetres."""
    translation = bootstrap.get("translation_95_radius_mm")
    rotation = bootstrap.get("rotation_95_deg")
    radius = None
    if translation is not None and rotation is not None:
        radius = float(translation) + float(lever_m) * 1e3 * math.radians(float(rotation))
    return {
        "translation_mm": translation,
        "rotation_deg": rotation,
        "radius_mm": radius,
        "lever_m": float(lever_m),
    }


def validate_fit(holds, check_holds, n_W, d_W, fit, *, model, data,
                 ball_radius_m=BALL_RADIUS_M,
                 max_heldout_normal_deg=0.25, max_heldout_offset_median_mm=5.0,
                 max_heldout_offset_max_mm=10.0, max_heldout_floor_ball_mm=10.0,
                 max_bootstrap_translation_mm=10.0, max_bootstrap_rotation_deg=0.5,
                 bootstrap_draws=2000, bootstrap_seed=0, rank_tol=1e-3) -> dict:
    """Held-out residuals, random interval, repeat groups and systematic sweep.

    The random confidence interval and the systematic sensitivities are reported in separate
    blocks.  A sensitivity that cannot be bounded stays ``unknown``; it is never replaced by the
    bootstrap interval.
    """
    held_out = held_out_check(check_holds, n_W, d_W, fit["R"], fit["t"], ball_radius_m)
    bootstrap = bootstrap_holds(holds, fit["R"], fit["t"], draws=bootstrap_draws,
                                seed=bootstrap_seed, rank_tol=rank_tol)
    leave_one = leave_one_out(holds, fit["R"], fit["t"], rank_tol=rank_tol)
    groups = group_fits(holds, fit["R"], fit["t"], rank_tol=rank_tol)
    sensitivities = sensitivity_report(holds, n_W, d_W, fit, model=model, data=data,
                                       rank_tol=rank_tol)

    failures = []
    if not held_out["available"]:
        failures.append("no accepted held-out posture record")
    else:
        if held_out["normal_deg_max"] > float(max_heldout_normal_deg):
            failures.append(
                f"held-out normal {held_out['normal_deg_max']:.4f} deg > "
                f"{float(max_heldout_normal_deg):g} deg")
        if held_out["offset_median_mm"] > float(max_heldout_offset_median_mm):
            failures.append(
                f"held-out offset median {held_out['offset_median_mm']:.3f} mm > "
                f"{float(max_heldout_offset_median_mm):g} mm")
        if held_out["offset_max_mm"] > float(max_heldout_offset_max_mm):
            failures.append(
                f"held-out offset max {held_out['offset_max_mm']:.3f} mm > "
                f"{float(max_heldout_offset_max_mm):g} mm")
        if held_out["floor_ball_max_mm"] > float(max_heldout_floor_ball_mm):
            failures.append(
                f"held-out floor-ball {held_out['floor_ball_max_mm']:.3f} mm > "
                f"{float(max_heldout_floor_ball_mm):g} mm")
    if bootstrap["translation_95_radius_mm"] is not None:
        if bootstrap["translation_95_radius_mm"] > float(max_bootstrap_translation_mm):
            failures.append(
                f"bootstrap translation radius {bootstrap['translation_95_radius_mm']:.3f} mm > "
                f"{float(max_bootstrap_translation_mm):g} mm")
        if bootstrap["rotation_95_deg"] > float(max_bootstrap_rotation_deg):
            failures.append(
                f"bootstrap rotation {bootstrap['rotation_95_deg']:.4f} deg > "
                f"{float(max_bootstrap_rotation_deg):g} deg")

    return {
        "available": bool(held_out["available"]),
        "held_out": held_out,
        "bootstrap": bootstrap,
        "leave_one_out": leave_one,
        "group_fits": groups,
        "sensitivity": sensitivities,
        "propagation_2m": propagation_2m(bootstrap),
        "failures": failures,
    }


# --------------------------------------------------------------------------------------------
# payloads and artifact writers
# --------------------------------------------------------------------------------------------
def _number(value):
    return int(value) if isinstance(value, int) else float(value)


def gate_report(record_gates, floor_gates, fit_gates, validation_gates, shift_ms) -> dict:
    """Every gate value used, so an artifact never hides a threshold."""
    return {
        "record": {key: _number(value) for key, value in record_gates.items()},
        "pose_ball_gate": "reported, not gated (section 6 revision 3)",
        "floor": {key: _number(value) for key, value in floor_gates.items()},
        "fit": {key: _number(value) for key, value in fit_gates.items()},
        "validation": {key: _number(value) for key, value in validation_gates.items()},
        "sensitivity": {name: float(bound) for name, bound in SENSITIVITY_PERTURBATIONS},
        "association_shift_ms": float(shift_ms),
    }


def floor_payload(floor, gates, records) -> dict:
    """``floor_plane.json`` content."""
    payload = dict(floor)
    payload["ball_centre_offset_m"] = _as_list(floor["ball_centre_offset_m"])
    payload["gates"] = gates
    payload["rejected_records"] = [
        {"record_id": record["record_id"], "purpose": record["purpose"],
         "reject_reason": record["reject_reason"]}
        for record in records
        if not record["accepted"] and record["purpose"] in FLOOR_PURPOSES
    ]
    return payload


def fit_payload(fit, outcome, reasons, gates, validation,
                ball_centre_offset_source="unknown") -> dict:
    """``fit.json`` content.

    The transform is published only for the two candidate labels.  A rejected or
    insufficient-excitation session keeps the two controller key names with ``null`` values: a
    numeric transform from a rank-one posture set must not be read as a result.

    The random interval and the systematic sweep stay in separate blocks.  An unmeasured
    ball-centre offset leaves the systematic bound ``unknown``; the bootstrap interval never
    replaces it.
    """
    candidate = fit is not None and outcome in (
        "model_consistent_candidate", "candidate_for_adoption_review")
    systematic_bounded = (validation is not None and validation["sensitivity"] != []
                          and ball_centre_offset_source != "unknown")
    uncertainty = {
        "bootstrap": validation["bootstrap"] if validation is not None else None,
        "leave_one_out": validation["leave_one_out"] if validation is not None else None,
        "propagation_2m": validation["propagation_2m"] if validation is not None else None,
        "sensitivity": validation["sensitivity"] if validation is not None else [],
        "ball_centre_offset_source": ball_centre_offset_source,
        "systematic": "stated" if systematic_bounded else "unknown",
    }
    notes = (
        "Closed-form normal solution: the Wahba rotation is the maximum-likelihood estimate for "
        "isotropic normal noise, and the translation is then exact and linear given the rotation. "
        "No nonlinear refinement is applied in build 1. "
        f"Outcome reasons: {'; '.join(reasons) if reasons else 'none'}."
    )
    return {
        "rotation_body_to_pelvis_matrix": (
            _as_list(np.asarray(fit["R"], dtype=float)) if candidate else None),
        "translation_body_origin_in_pelvis_m": (
            _as_list(np.asarray(fit["t"], dtype=float)) if candidate else None),
        "det_rotation": float(fit["det_rotation"]) if candidate else None,
        "quaternion_convention": QUATERNION_CONVENTION,
        "plane_convention": PLANE_CONVENTION,
        "n_holds": int(fit["n_holds"]) if fit is not None else 0,
        "normal_angles_deg": list(fit["normal_angles_deg"]) if fit is not None else [],
        "offset_residuals_mm": list(fit["offset_residuals_mm"]) if fit is not None else [],
        "rms_normal_deg": float(fit["rms_normal_deg"]) if fit is not None else None,
        "rms_offset_mm": float(fit["rms_offset_mm"]) if fit is not None else None,
        "singular_values_N": list(fit["singular_values_N"]) if fit is not None else [],
        "rank_N": int(fit["rank_N"]) if fit is not None else 0,
        "rank_tol": float(fit["rank_tol"]) if fit is not None else float(gates["fit"]["rank_tol"]),
        "condition_N": float(fit["condition_N"]) if fit is not None else None,
        "rotation_information_eigenvalues": (
            list(fit["rotation_information_eigenvalues"]) if fit is not None else []),
        "uncertainty": uncertainty,
        "outcome": outcome,
        "notes": notes,
        "gates": gates,
    }


def validation_payload(validation, outcome, gates) -> dict:
    """``validation.json`` content."""
    if validation is None:
        held_out = {"normal_deg_max": None, "offset_median_mm": None, "offset_max_mm": None,
                    "floor_ball_max_mm": None}
        bootstrap = {"draws": 0, "translation_95_radius_mm": None, "rotation_95_deg": None}
        leave_one = {"translation_max_mm": None, "rotation_max_deg": None}
        groups = {group: {} for group in REPEAT_GROUPS + ("all",)}
        sensitivity = []
        propagation = {"translation_mm": None, "rotation_deg": None, "radius_mm": None}
        failures = ["validation was not run"]
    else:
        held_out = {key: validation["held_out"][key] for key in
                    ("normal_deg_max", "offset_median_mm", "offset_max_mm",
                     "floor_ball_max_mm")}
        bootstrap = validation["bootstrap"]
        leave_one = validation["leave_one_out"]
        groups = validation["group_fits"]
        sensitivity = validation["sensitivity"]
        propagation = validation["propagation_2m"]
        failures = validation["failures"]
    return {
        "held_out": held_out,
        "bootstrap": bootstrap,
        "leave_one_out": leave_one,
        "group_fits": groups,
        "sensitivity": sensitivity,
        "propagation_2m": propagation,
        "gates": gates,
        "failures": list(failures),
        "outcome": outcome,
    }


def _write_json(path, payload) -> None:
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
        handle.write("\n")


def write_floor_plane(session, analysis) -> pathlib.Path:
    path = pathlib.Path(session) / "analysis" / "floor_plane.json"
    _write_json(path, floor_payload(analysis["floor"], analysis["gates"], analysis["records"]))
    return path


def write_postures(session, analysis) -> pathlib.Path:
    path = pathlib.Path(session) / "analysis" / "postures.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(POSTURE_COLUMNS))
        writer.writeheader()
        for record in analysis["records"]:
            if record["purpose"] not in POSE_PURPOSES:
                continue
            writer.writerow(_posture_row(record))
    return path


def _posture_row(record) -> dict:
    row = {column: "" for column in POSTURE_COLUMNS}
    row.update({
        "record_id": record["record_id"],
        "purpose": record["purpose"],
        "repeat_id": record["repeat_id"],
        "pose_label": record["pose_label"],
        "accepted": "true" if record["accepted"] else "false",
        "reject_reason": record["reject_reason"],
        "t0_ns": record["t0_ns"],
        "t1_ns": record["t1_ns"],
    })
    if not record["accepted"]:
        return row
    body_range = np.asarray(record["body_pos_range_mm"], dtype=float)
    # The contract names one ball range column; it carries the largest per-axis range.
    ball_range = np.asarray(record["ball_pos_range_mm"], dtype=float)
    normal = np.asarray(record["n_P"], dtype=float)
    row.update({
        "n_frames": record["n_frames"],
        "n_valid_robot": record["n_valid_robot"],
        "valid_fraction": f"{record['valid_fraction']:.6f}",
        "n_leg_samples": record["n_leg_samples"],
        "max_encoder_gap_ms": f"{record['max_encoder_gap_ms']:.6f}",
        "max_leg_sample_gap_ms": f"{record['max_leg_sample_gap_ms']:.6f}",
        "body_pos_range_mm_x": f"{body_range[0]:.6f}",
        "body_pos_range_mm_y": f"{body_range[1]:.6f}",
        "body_pos_range_mm_z": f"{body_range[2]:.6f}",
        "body_ang_range_deg": f"{record['body_ang_range_deg']:.6f}",
        "joint_range_deg_max": f"{record['joint_range_deg_max']:.6f}",
        "ball_pos_range_mm": f"{float(np.max(ball_range)):.6f}",
        "n_P_x": f"{normal[0]:.9f}",
        "n_P_y": f"{normal[1]:.9f}",
        "n_P_z": f"{normal[2]:.9f}",
        "d_P_m": f"{record['d_P']:.9f}",
        "lr_normal_deg": f"{record['lr_normal_deg']:.6f}",
        "lr_offset_mm": f"{record['lr_offset_mm']:.6f}",
        "pad_spread_mm": f"{record['pad_spread_mm']:.6f}",
        "normal_var_deg": f"{record['normal_var_deg']:.6f}",
        "offset_var_mm": f"{record['offset_var_mm']:.6f}",
    })
    return row


def write_fit(session, analysis) -> pathlib.Path:
    path = pathlib.Path(session) / "analysis" / "fit.json"
    payload = fit_payload(analysis["fit"], analysis["outcome"], analysis["outcome_reasons"],
                          analysis["gates"], analysis["validation"],
                          analysis["floor"]["ball_centre_offset_source"])
    _write_json(path, payload)
    return path


def write_validation(session, analysis) -> pathlib.Path:
    path = pathlib.Path(session) / "analysis" / "validation.json"
    payload = validation_payload(analysis["validation"], analysis["outcome"], analysis["gates"])
    _write_json(path, payload)
    return path


def write_analysis(session, analysis) -> list:
    """Write all four artifacts under ``session/analysis``."""
    return [
        write_floor_plane(session, analysis),
        write_postures(session, analysis),
        write_fit(session, analysis),
        write_validation(session, analysis),
    ]


# --------------------------------------------------------------------------------------------
# session analysis
# --------------------------------------------------------------------------------------------
def analyse_session(session, *, trim_s=2.0, n_sample=20, shift_ms=0.0, with_validation=True,
                    model=None, data=None,
                    ball_radius_m=BALL_RADIUS_M, ball_centre_offset_m=(0.0, 0.0, 0.0),
                    ball_centre_offset_source="unknown",
                    min_placements=3, min_spread_ratio=0.25, max_rms_residual_mm=3.0,
                    max_reserved_mm=5.0, max_floor_end_offset_mm=3.0,
                    max_floor_end_normal_deg=0.1,
                    required_rank=3, rank_tol=1e-3, max_condition=30.0,
                    max_heldout_normal_deg=0.25, max_heldout_offset_median_mm=5.0,
                    max_heldout_offset_max_mm=10.0, max_heldout_floor_ball_mm=10.0,
                    max_bootstrap_translation_mm=10.0, max_bootstrap_rotation_deg=0.5,
                    bootstrap_draws=2000, bootstrap_seed=0, **record_gates) -> dict:
    """Everything the four artifacts need, from the manifest and the record directories.

    Every section 6 gate is a keyword with the frozen default.  ``**record_gates`` are the stage A
    interval gates; ``min_duration_s=0.0`` is the documented override for the short held-ball
    records.
    """
    model, data = _model_and_data(model, data)
    records = analyse_records(session, model=model, data=data, trim_s=trim_s,
                              n_sample=n_sample, shift_ms=shift_ms, **record_gates)
    floor = build_floor(
        records, ball_radius_m=ball_radius_m, ball_centre_offset_m=ball_centre_offset_m,
        min_placements=min_placements, min_spread_ratio=min_spread_ratio,
        max_rms_residual_mm=max_rms_residual_mm, max_reserved_mm=max_reserved_mm,
        max_floor_end_offset_mm=max_floor_end_offset_mm,
        max_floor_end_normal_deg=max_floor_end_normal_deg)
    floor["ball_centre_offset_source"] = ball_centre_offset_source

    # Every rejected record is a reject_data reason.  Dropping a rejected floor_check, floor_end
    # or pose_check record would make its reserved, repeat or held-out gate vacuous.
    data_failures = [
        f"record {record['record_id']} ({record['purpose']}) rejected: "
        f"{record['reject_reason']} ({record['reject_detail']})"
        for record in records
        if not record["accepted"]
    ]
    if not any(record["purpose"] == "pose_fit" and record["accepted"] for record in records):
        data_failures.append("no accepted pose_fit hold")

    n_W = floor["normal_world"]
    holds = []
    check_holds = []
    if n_W is not None:
        d_W = float(floor["surface_offset_m"])
        holds = build_holds(records, n_W, d_W, purpose="pose_fit")
        check_holds = build_holds(records, n_W, d_W, purpose="pose_check")

    fit = fit_transform(holds, rank_tol=rank_tol) if holds else None
    validation = None
    if with_validation and fit is not None:
        validation = validate_fit(
            holds, check_holds, n_W, float(floor["surface_offset_m"]), fit,
            model=model, data=data, ball_radius_m=ball_radius_m,
            max_heldout_normal_deg=max_heldout_normal_deg,
            max_heldout_offset_median_mm=max_heldout_offset_median_mm,
            max_heldout_offset_max_mm=max_heldout_offset_max_mm,
            max_heldout_floor_ball_mm=max_heldout_floor_ball_mm,
            max_bootstrap_translation_mm=max_bootstrap_translation_mm,
            max_bootstrap_rotation_deg=max_bootstrap_rotation_deg,
            bootstrap_draws=bootstrap_draws, bootstrap_seed=bootstrap_seed, rank_tol=rank_tol)

    systematic_complete = ball_centre_offset_source != "unknown" and \
        validation is not None and len(validation["sensitivity"]) > 0
    verdict = evaluate_outcome(
        data_failures=data_failures, floor_accepted=bool(floor["accepted"]), fit=fit,
        validation=validation, systematic_complete=systematic_complete,
        required_rank=required_rank, max_condition=max_condition)

    record_gate_values = dict(msp.GATE_DEFAULTS)
    record_gate_values.update(record_gates)
    floor_gate_values = {
        "min_placements": min_placements,
        "min_spread_ratio": min_spread_ratio,
        "max_rms_residual_mm": max_rms_residual_mm,
        "max_reserved_mm": max_reserved_mm,
        "max_floor_end_offset_mm": max_floor_end_offset_mm,
        "max_floor_end_normal_deg": max_floor_end_normal_deg,
    }
    fit_gate_values = {"required_rank": required_rank, "rank_tol": rank_tol,
                       "max_condition": max_condition}
    validation_gate_values = {
        "max_heldout_normal_deg": max_heldout_normal_deg,
        "max_heldout_offset_median_mm": max_heldout_offset_median_mm,
        "max_heldout_offset_max_mm": max_heldout_offset_max_mm,
        "max_heldout_floor_ball_mm": max_heldout_floor_ball_mm,
        "max_bootstrap_translation_mm": max_bootstrap_translation_mm,
        "max_bootstrap_rotation_deg": max_bootstrap_rotation_deg,
        "bootstrap_draws": bootstrap_draws,
        "bootstrap_seed": bootstrap_seed,
    }

    return {
        "records": records,
        "floor": floor,
        "holds": holds,
        "check_holds": check_holds,
        "fit": fit,
        "validation": validation,
        "outcome": verdict["outcome"],
        "outcome_reasons": verdict["reasons"],
        "gates": gate_report(record_gate_values, floor_gate_values, fit_gate_values,
                             validation_gate_values, shift_ms),
    }


# --------------------------------------------------------------------------------------------
# synthetic session
# --------------------------------------------------------------------------------------------
def coplanar_roll_pose(model, data, roll_deg, max_knee_deg=70.0) -> dict:
    """Pose with both pad planes on one tilted plane.

    Both ankles roll by ``roll_deg``.  The feet are separated across the roll axis, so the two pad
    planes stay parallel but their offsets differ by ``n_y * separation``.  A differential knee on
    the side that the roll lifts shortens that leg and closes the offset; a secant iteration on the
    left/right offset finds the knee angle.  The result is verified against the contact gates, so a
    pose that cannot be made coplanar is a fixture error, not data.
    """
    side = "left" if float(roll_deg) >= 0.0 else "right"

    def _pose(knee_deg):
        pose = {name: 0.0 for name in msp.LEG_JOINTS}
        pose["left_ankle_roll_joint"] = math.radians(float(roll_deg))
        pose["right_ankle_roll_joint"] = math.radians(float(roll_deg))
        pose[f"{side}_knee_joint"] = math.radians(float(knee_deg))
        pose[f"{side}_hip_pitch_joint"] = -math.radians(float(knee_deg)) / 2.0
        pose[f"{side}_ankle_pitch_joint"] = -math.radians(float(knee_deg)) / 2.0
        return pose

    def _offset(knee_deg):
        return float(msp.foot_planes(model, data, _pose(knee_deg))["left_right_offset_mm"])

    low, high = 0.0, float(max_knee_deg)
    low_value, high_value = _offset(low), _offset(high)
    knee = high
    for _ in range(12):
        if high_value == low_value:
            break
        knee = high - high_value * (high - low) / (high_value - low_value)
        value = _offset(knee)
        if abs(value) <= 1e-3:
            break
        low, low_value, high, high_value = high, high_value, knee, value
    pose = _pose(knee)
    planes = msp.foot_planes(model, data, pose)
    if (abs(planes["left_right_offset_mm"]) > 5.0
            or planes["left_right_normal_deg"] > 0.5):
        raise ValueError(
            f"cannot make the {roll_deg:+.1f} deg roll pose coplanar: "
            f"offset {planes['left_right_offset_mm']:.3f} mm, "
            f"normal {planes['left_right_normal_deg']:.3f} deg")
    return pose


def _default_postures(model, data) -> tuple:
    """Five symmetric-or-coplanar postures: neutral, two pitches and two rolls, eight degrees."""
    def _pose(**overrides):
        pose = {name: 0.0 for name in msp.LEG_JOINTS}
        pose.update({name: math.radians(value) for name, value in overrides.items()})
        return pose

    return (
        ("neutral", _pose()),
        ("pitch_a", _pose(left_ankle_pitch_joint=8.0, right_ankle_pitch_joint=8.0)),
        ("pitch_b", _pose(left_ankle_pitch_joint=-8.0, right_ankle_pitch_joint=-8.0)),
        ("roll_a", coplanar_roll_pose(model, data, 8.0)),
        ("roll_b", coplanar_roll_pose(model, data, -8.0)),
    )


def _default_check_postures(model, data) -> tuple:
    def _pose(**overrides):
        pose = {name: 0.0 for name in msp.LEG_JOINTS}
        pose.update({name: math.radians(value) for name, value in overrides.items()})
        return pose

    return (
        ("check_pitch", _pose(left_ankle_pitch_joint=4.0, right_ankle_pitch_joint=4.0)),
        ("check_roll", coplanar_roll_pose(model, data, -4.0)),
        ("check_neutral", _pose()),
    )


def _write_record_directory(path, *, times_s, pose, R_WB, p_WB, ball_point,
                            ball_rotation=None) -> None:
    """One synthetic record: constant posture, constant body pose and constant ball."""
    path = pathlib.Path(path)
    path.mkdir(parents=True, exist_ok=True)
    machine_quat = quat_xyzw_from_matrix(R_WB)
    ball_quat = (np.array([0.0, 0.0, 0.0, 1.0]) if ball_rotation is None
                 else quat_xyzw_from_matrix(ball_rotation))

    mocap_header = [
        "t_recv_ns", "frame_id", "motive_s", "recv_unix_ms", "nbodies",
        "robot_valid", "robot_err", "robot_x", "robot_y", "robot_z",
        "robot_qx", "robot_qy", "robot_qz", "robot_qw",
        "ball_valid", "ball_err", "ball_x", "ball_y", "ball_z",
        "ball_qx", "ball_qy", "ball_qz", "ball_qw",
    ]
    with open(path / "mocap.csv", "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(mocap_header)
        for frame_id, time_s in enumerate(times_s):
            time_ns = int(round(time_s * 1e9))
            writer.writerow([
                time_ns, frame_id, f"{time_s:.6f}", int(time_ns // 1_000_000), 2,
                1, 0.001, *[f"{value:.9f}" for value in p_WB],
                *[f"{value:.9f}" for value in machine_quat],
                1, 0.001, *[f"{value:.9f}" for value in ball_point],
                *[f"{value:.9f}" for value in ball_quat],
            ])

    joint_header = [
        "t_recv_ns", "group", "hdr_stamp_ns", "meas_stamp_ns", "seq",
        "dom_state", "joint", "pos", "vel", "eff", "err",
    ]
    with open(path / "joints.csv", "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(joint_header)
        for seq, time_s in enumerate(times_s):
            time_ns = int(round(time_s * 1e9))
            for name in msp.LEG_JOINTS:
                writer.writerow([time_ns, "leg", 0, 0, seq, 0, name,
                                 f"{float(pose[name]):.9f}", 0.0, 0.0, 0])


def build_synthetic_session(out_dir, *, postures=None, check_postures=None,
                            repeat_ids=("pilot", "repeat2", "repeat3"),
                            n_floor_fit=6, n_floor_check=2, n_floor_end=3,
                            duration_s=8.5, rate_hz=50.0,
                            rotation=None, translation=None,
                            floor_normal=None, surface_offset_m=SYNTHETIC_SURFACE_OFFSET_M,
                            ball_radius_m=BALL_RADIUS_M, model=None, data=None) -> dict:
    """Noiseless session with a known transform, floor plane and floor placements.

    Each posture hold gets the body pose that the injected transform predicts for the given floor
    plane, so the closed-form fit must recover ``R`` and ``t`` exactly.  The generated manifest
    and records use the same names and layout as a recorded session.
    """
    model, data = _model_and_data(model, data)
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    postures = tuple(postures if postures is not None else _default_postures(model, data))
    check_postures = tuple(check_postures if check_postures is not None
                           else _default_check_postures(model, data))
    rotation = np.asarray(rotation if rotation is not None
                          else rpy_to_matrix(SYNTHETIC_ROTATION_RPY_DEG), dtype=float)
    translation = np.asarray(translation if translation is not None
                             else SYNTHETIC_TRANSLATION_M, dtype=float)
    normal_W = _unit(floor_normal if floor_normal is not None else SYNTHETIC_FLOOR_NORMAL)
    d_W = float(surface_offset_m)
    e1, e2 = _in_plane_basis(normal_W)
    times_s = np.arange(0.0, float(duration_s), 1.0 / float(rate_hz))

    def _surface_point(u, v):
        return d_W * normal_W + float(u) * e1 + float(v) * e2

    def _ball_point(u, v):
        return _surface_point(u, v) + float(ball_radius_m) * normal_W

    def _body_pose(pose, yaw_rad):
        planes = msp.foot_planes(model, data, pose)
        n_P = np.asarray(planes["common"]["normal_P"], dtype=float)
        d_P = float(planes["common"]["offset_P"])
        axis = rotation.T @ n_P
        body_rotation = minimal_rotation(axis, normal_W) @ rotation_about_axis(axis, yaw_rad)
        height = d_W - d_P + float(n_P @ translation)
        body_position = height * normal_W + 0.25 * e1
        return body_rotation, body_position, n_P, d_P

    manifest_rows = []
    floor_coordinates = {
        "floor_fit": ((-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0),
                       (0.0, 0.3), (0.4, -0.6)),
        "floor_check": ((0.8, 0.2), (-0.7, -0.8)),
        "floor_end": ((-0.5, -0.5), (0.5, 0.5), (0.9, -0.2)),
    }
    requested = {"floor_fit": int(n_floor_fit), "floor_check": int(n_floor_check),
                 "floor_end": int(n_floor_end)}
    for purpose, count in requested.items():
        if count > len(floor_coordinates[purpose]):
            raise ValueError(
                f"synthetic session has {len(floor_coordinates[purpose])} {purpose} "
                f"coordinates, {count} requested")
    floor_slots = [(purpose, u, v) for purpose, coordinates in floor_coordinates.items()
                   for u, v in coordinates[:requested[purpose]]]
    counters = {}
    for purpose, u, v in floor_slots:
        counters[purpose] = counters.get(purpose, 0) + 1
        record_id = f"{purpose}_{counters[purpose]:02d}"
        body_rotation, body_position, _, _ = _body_pose(postures[0][1], 0.0)
        _write_record_directory(
            out_dir / record_id, times_s=times_s, pose=postures[0][1],
            R_WB=body_rotation, p_WB=body_position, ball_point=_ball_point(u, v))
        manifest_rows.append({
            "record_id": record_id, "purpose": purpose, "repeat_id": "1",
            "pose_label": "floor", "ball_location_label": f"{u:+.2f}/{v:+.2f}",
            "operator_contact_ok": "1", "notes": "synthetic floor placement",
        })

    reference_ball = _ball_point(1.2, -1.0)
    hold_index = 0
    for repeat_index, repeat_id in enumerate(repeat_ids):
        ordered = postures if repeat_index % 2 == 0 else tuple(reversed(postures))
        for name, pose in ordered:
            hold_index += 1
            record_id = f"pose_fit_{hold_index:02d}"
            yaw = math.radians(15.0 * (hold_index % 4))
            body_rotation, body_position, _, _ = _body_pose(pose, yaw)
            _write_record_directory(
                out_dir / record_id, times_s=times_s, pose=pose,
                R_WB=body_rotation, p_WB=body_position, ball_point=reference_ball)
            manifest_rows.append({
                "record_id": record_id, "purpose": "pose_fit", "repeat_id": repeat_id,
                "pose_label": name, "ball_location_label": "reference",
                "operator_contact_ok": "1", "notes": "synthetic posture hold",
            })

    for index, (name, pose) in enumerate(check_postures, start=1):
        record_id = f"pose_check_{index:02d}"
        yaw = math.radians(-11.0 * index)
        body_rotation, body_position, _, _ = _body_pose(pose, yaw)
        _write_record_directory(
            out_dir / record_id, times_s=times_s, pose=pose,
            R_WB=body_rotation, p_WB=body_position, ball_point=reference_ball)
        manifest_rows.append({
            "record_id": record_id, "purpose": "pose_check", "repeat_id": "check",
            "pose_label": name, "ball_location_label": "reference",
            "operator_contact_ok": "1", "notes": "synthetic held-out posture",
        })

    with open(out_dir / "manifest.csv", "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(MANIFEST_COLUMNS))
        writer.writeheader()
        writer.writerows(manifest_rows)

    return {
        "session": out_dir,
        "rotation": rotation,
        "translation": translation,
        "floor_normal": normal_W,
        "surface_offset_m": d_W,
        "ball_radius_m": float(ball_radius_m),
        "n_records": len(manifest_rows),
        "n_holds": hold_index,
    }


# --------------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------------
def _print_outcome(analysis) -> None:
    print(f"  outcome: {analysis['outcome']}")
    for reason in analysis["outcome_reasons"]:
        print(f"    {reason}")
    fit = analysis["fit"]
    if fit is not None:
        print(f"  holds {fit['n_holds']}, rank_N {fit['rank_N']} "
              f"(rank_tol {fit['rank_tol']:g}), condition_N {fit['condition_N']:.4g}, "
              f"rms normal {fit['rms_normal_deg']:.6f} deg, "
              f"rms offset {fit['rms_offset_mm']:.6f} mm")


def cmd_floor(args) -> int:
    analysis = analyse_session(args.session, shift_ms=args.shift_ms, with_validation=False)
    path = write_floor_plane(args.session, analysis)
    floor = analysis["floor"]
    print(f"floor plane: {floor['n_placements']} placements, "
          f"accepted {floor['accepted']}"
          + (f", reject_reason {floor['reject_reason']}" if not floor["accepted"] else ""))
    if floor["normal_world"] is not None:
        print(f"  normal {np.round(floor['normal_world'], 6).tolist()} "
              f"surface offset {floor['surface_offset_m']:.6f} m")
        print(f"  rms {floor['rms_residual_mm']:.3f} mm, "
              f"spread ratio {floor['spread_second_over_first']:.3f}, "
              f"reserved max {floor['reserved_max_mm']}")
    print(f"wrote {path}")
    return 0


def cmd_postures(args) -> int:
    analysis = analyse_session(args.session, shift_ms=args.shift_ms, with_validation=False)
    path = write_postures(args.session, analysis)
    rows = [record for record in analysis["records"] if record["purpose"] in POSE_PURPOSES]
    accepted = sum(1 for record in rows if record["accepted"])
    print(f"posture records: {len(rows)}, accepted {accepted}, "
          f"association shift {args.shift_ms:+.1f} ms")
    print(f"wrote {path}")
    return 0


def cmd_fit(args) -> int:
    """Write ``fit.json`` plus the two artifacts its outcome depends on, from one analysis."""
    analysis = analyse_session(args.session)
    path = write_fit(args.session, analysis)
    write_floor_plane(args.session, analysis)
    write_postures(args.session, analysis)
    _print_outcome(analysis)
    print(f"wrote {path}")
    return 0


def cmd_validate(args) -> int:
    analysis = analyse_session(args.session)
    path = write_validation(args.session, analysis)
    _print_outcome(analysis)
    validation = analysis["validation"]
    if validation is not None:
        held_out = validation["held_out"]
        print(f"  held-out normal {held_out['normal_deg_max']} deg, "
              f"offset median {held_out['offset_median_mm']} mm")
        print(f"  bootstrap 95% translation {validation['bootstrap']['translation_95_radius_mm']} "
              f"mm, rotation {validation['bootstrap']['rotation_95_deg']} deg")
        for failure in validation["failures"]:
            print(f"  failure: {failure}")
    print(f"wrote {path}")
    return 0


def cmd_report(args) -> int:
    """Plots and a text summary from the four artifacts; matplotlib is imported here only."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    analysis_dir = pathlib.Path(args.session) / "analysis"
    floor = _read_json(analysis_dir / "floor_plane.json")
    fit = _read_json(analysis_dir / "fit.json")
    validation = _read_json(analysis_dir / "validation.json")
    with open(analysis_dir / "postures.csv", "r", encoding="utf-8", newline="") as handle:
        postures = list(csv.DictReader(handle))

    figure, axes = plt.subplots(2, 2, figsize=(12.0, 8.0))
    placement_ids = [entry["record_id"] for entry in floor["placements"]]
    placement_residuals = [0.0 if entry["residual_mm"] is None else entry["residual_mm"]
                           for entry in floor["placements"]]
    reserved_ids = [entry["record_id"] for entry in floor["reserved"]]
    reserved_residuals = [0.0 if entry["residual_mm"] is None else entry["residual_mm"]
                          for entry in floor["reserved"]]
    axes[0, 0].bar(range(len(placement_ids)), placement_residuals, color="tab:blue",
                   label="floor_fit")
    axes[0, 0].bar(range(len(placement_ids), len(placement_ids) + len(reserved_ids)),
                   reserved_residuals, color="tab:orange", label="floor_check")
    axes[0, 0].axhline(FLOOR_GATE_DEFAULTS["max_reserved_mm"], color="k", linestyle=":", linewidth=1)
    axes[0, 0].set_xticks(range(len(placement_ids) + len(reserved_ids)))
    axes[0, 0].set_xticklabels(placement_ids + reserved_ids, rotation=90, fontsize=7)
    axes[0, 0].set_ylabel("residual to ball-centre plane (mm)")
    axes[0, 0].set_title("floor placements; dotted line: reserved gate")
    axes[0, 0].legend(fontsize=8)

    normals = [(float(row["n_P_x"]), float(row["n_P_y"])) for row in postures if row["n_P_x"]]
    if normals:
        axes[0, 1].scatter([normal[0] for normal in normals], [normal[1] for normal in normals],
                           c="tab:purple")
        axes[0, 1].set_xlabel("n_P x")
        axes[0, 1].set_ylabel("n_P y")
        axes[0, 1].set_title("sole-normal coverage in the pelvis frame")
    else:
        axes[0, 1].text(0.5, 0.5, "no accepted posture", ha="center", va="center")
        axes[0, 1].set_axis_off()

    normal_angles = fit["normal_angles_deg"]
    offset_residuals = fit["offset_residuals_mm"]
    axes[1, 0].bar(range(len(normal_angles)), normal_angles, color="tab:green")
    axes[1, 0].set_xlabel("fit hold index")
    axes[1, 0].set_ylabel("normal residual (deg)")
    axes[1, 0].set_title("residuals by posture")
    twin = axes[1, 0].twinx()
    twin.plot(range(len(offset_residuals)), offset_residuals, "k.-")
    twin.set_ylabel("offset residual (mm)")

    if validation["bootstrap"]["draws"]:
        labels = ["translation (mm)", "rotation (deg)"]
        values = [validation["bootstrap"]["translation_95_radius_mm"],
                  validation["bootstrap"]["rotation_95_deg"]]
        axes[1, 1].bar(labels, values, color="tab:red")
        axes[1, 1].set_title("95% random interval, whole-hold resampling")
    else:
        axes[1, 1].text(0.5, 0.5, "no bootstrap", ha="center", va="center")
        axes[1, 1].set_axis_off()

    figure.tight_layout()
    image_path = analysis_dir / "report.png"
    figure.savefig(image_path, dpi=120)
    plt.close(figure)

    comparison = "no candidate transform"
    matrix = fit["rotation_body_to_pelvis_matrix"]
    if matrix is not None:
        rotation = np.asarray(matrix, dtype=float).reshape(3, 3)
        shipped = rpy_to_matrix(SYNTHETIC_ROTATION_RPY_DEG)
        angle = rotation_angle_deg(shipped, rotation)
        shift = float(np.linalg.norm(
            np.asarray(fit["translation_body_origin_in_pelvis_m"], dtype=float)
            - np.asarray(SYNTHETIC_TRANSLATION_M, dtype=float))) * 1e3
        comparison = (f"{angle:.4f} deg and {shift:.3f} mm from the shipped tape transform "
                      "(comparison only, not a prior)")

    lines = [
        f"session: {args.session}",
        f"floor: accepted {floor['accepted']} reject_reason {floor['reject_reason']!r}",
        f"floor normal: {floor['normal_world']}",
        f"floor surface offset: {floor['surface_offset_m']} m",
        f"floor RMS residual: {floor['rms_residual_mm']} mm",
        f"outcome: {fit['outcome']}",
        f"shipped-transform comparison: {comparison}",
        f"held-out normal max: {validation['held_out']['normal_deg_max']} deg",
        f"held-out offset max: {validation['held_out']['offset_max_mm']} mm",
        f"bootstrap 95% translation: "
        f"{validation['bootstrap']['translation_95_radius_mm']} mm",
        f"bootstrap 95% rotation: {validation['bootstrap']['rotation_95_deg']} deg",
        "systematic bounds: "
        + ("unknown" if not validation["sensitivity"] else "see validation.json"),
    ]
    text_path = analysis_dir / "report.txt"
    text_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"wrote {image_path}")
    print(f"wrote {text_path}")
    return 0


def cmd_synthetic(args) -> int:
    out_dir = pathlib.Path(args.out)
    injected = build_synthetic_session(out_dir)
    analysis = analyse_session(out_dir)
    write_analysis(out_dir, analysis)
    print(f"synthetic session: {out_dir} ({injected['n_records']} records, "
          f"{injected['n_holds']} fit holds)")
    fit = analysis["fit"]
    _print_outcome(analysis)
    if fit is None:
        print("no transform was recovered")
        return 1
    rotation_error_deg = rotation_angle_deg(injected["rotation"], fit["R"])
    translation_error_m = float(np.linalg.norm(fit["t"] - injected["translation"]))
    print("  injected  R (row-major) "
          f"{np.round(np.asarray(injected['rotation']).reshape(-1), 9).tolist()}")
    print("  recovered R (row-major) "
          f"{np.round(np.asarray(fit['R']).reshape(-1), 9).tolist()}")
    print(f"  injected  t {np.round(injected['translation'], 9).tolist()} m")
    print(f"  recovered t {np.round(fit['t'], 9).tolist()} m")
    print(f"  rotation error {rotation_error_deg:.3e} deg, "
          f"translation error {translation_error_m:.3e} m")
    if rotation_error_deg > 1e-6 or translation_error_m > 1e-6:
        print("recovery exceeds 1e-6")
        return 1
    return 0


def _read_json(path) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)

    floor_parser = commands.add_parser("floor", help="fit the world floor plane")
    floor_parser.add_argument("--session", required=True, help="session directory")
    floor_parser.add_argument("--shift-ms", type=float, default=0.0,
                              help="move the encoder receipt clock by this many milliseconds")
    floor_parser.set_defaults(handler=cmd_floor)

    posture_parser = commands.add_parser("postures", help="write one row per posture record")
    posture_parser.add_argument("--session", required=True, help="session directory")
    posture_parser.add_argument("--shift-ms", type=float, default=0.0,
                                help="move the encoder receipt clock by this many milliseconds")
    posture_parser.set_defaults(handler=cmd_postures)

    fit_parser = commands.add_parser("fit", help="solve the six-parameter transform")
    fit_parser.add_argument("--session", required=True, help="session directory")
    fit_parser.set_defaults(handler=cmd_fit)

    validate_parser = commands.add_parser("validate", help="write the validation report")
    validate_parser.add_argument("--session", required=True, help="session directory")
    validate_parser.set_defaults(handler=cmd_validate)

    report_parser = commands.add_parser("report", help="plot the four artifacts")
    report_parser.add_argument("--session", required=True, help="session directory")
    report_parser.set_defaults(handler=cmd_report)

    synthetic_parser = commands.add_parser("synthetic", help="build and check a synthetic session")
    synthetic_parser.add_argument("--out", required=True, help="output session directory")
    synthetic_parser.set_defaults(handler=cmd_synthetic)

    args = parser.parse_args(argv)
    try:
        return int(args.handler(args))
    except (ValueError, FileNotFoundError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
