#!/usr/bin/env python3
"""Motion-capture BODY frame -> robot PELVIS frame -> simulator world, for the evidence columns.

The recorder writes two different attitudes for the same instant, and they are not the same
quantity:

* ``robot_qw/qx/qy/qz`` and ``robot_wx/wy/wz`` are the RAW motion-capture rigid body's pose, the
  marker body bolted to the pelvis (``hardware_evidence.cc``: "before the pelvis conversion").
  It is a *body* frame: its axes are the marker mounting's axes, not the robot's, so a heading
  taken from it is offset from the robot's heading by the mounting yaw.
* ``quat_w/x/y/z`` and ``ang_vel_x/y/z`` are the pelvis IMU: the robot's own pelvis attitude and
  body-frame rate.  They carry no world position and no world heading.

So a base pose needs one conversion and one composition, and this module is the only place that
knows either.  Everything below follows ``src/mocap_frame_check.cc`` and
``docs/reports/REPORT-mocap-frame-calibration.md``:

    R_PB = Rz(yaw) Ry(pitch) Rx(roll)     from ``rotation_body_to_pelvis_rpy_deg``
    t_PB = ``translation_body_origin_in_pelvis_m``, the B origin expressed in P
    R_WP = R_WB R_PB^T                     with R_WB from the mocap quaternion
    p_WP = p_WB - R_WP t_PB                the pelvis position in the capture world

The floor is a measured PLANE, not a height (``analysis/fit.json`` of the survey session): the
plane ``n.p = d`` is the floor surface in the capture world, and it is 0.42 deg off the capture
world's own vertical.  The simulator's ground is the flat plane ``z = 0``, so the capture world is
rotated onto it by the MINIMAL rotation ``R_align`` that takes ``n`` to ``+z``; under that rotation
the signed height above the floor is exactly the simulator's ``z``, for every row, with no
level-floor approximation.  ``R_align`` is a rotation of the frame, so it does NOT establish which
way gravity points: the two conventions are named in ``GRAVITY_SIM_Z`` / ``GRAVITY_MOCAP_VERTICAL``
and the caller states which one it used.
"""
from __future__ import annotations

import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

_TOOLS = Path(__file__).resolve().parent.parent
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))

GRAVITY_SIM_Z = "sim_z"
"""Gravity is ``-z`` of the simulator frame, i.e. normal to the fitted floor.  This is the
convention the actor's hard-coded ``projected_gravity`` term assumes."""

GRAVITY_MOCAP_VERTICAL = "mocap_vertical"
"""Gravity is the capture world's own vertical, ``R_align @ (0, 0, -1)``, i.e. normal to the
capture world's z axis rather than to the fitted floor.  Physics and the actor term can both be
given this vector, so they agree by construction."""

FLOOR_FIT_PATH = Path(
    "/home/agiuser/data/mocap_probe/floor6d_20261120T214839/analysis/fit.json"
)
"""The survey the floor plane comes from: 6 sole-plane holds on ``robot-162``, 2026-11-20 21:48."""

MOCAP_BLOCK = ("hardware", "ball_observation", "mocap")
"""Where the deploy YAML keeps the body -> pelvis transform."""


# ------------------------------------------------------------------ rotations ----------------

def rpy_to_matrix(rpy_deg) -> np.ndarray:
    """``Rz(yaw) @ Ry(pitch) @ Rx(roll)``, the deploy package's one rpy convention.

    ``x2::tennis::urdf_rpy_to_quaternion`` implements this composition for a fixed joint's
    ``<origin rpy=...>``; the mocap calibration is stated in the same convention, so a matrix
    recomposed here must reproduce the delivered one.
    """
    roll, pitch, yaw = (np.radians(float(value)) for value in rpy_deg)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    about_x = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    about_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    about_z = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return about_z @ about_y @ about_x


def matrices_from_quat_wxyz(quat_wxyz: np.ndarray) -> np.ndarray:
    """``(..., 4)`` wxyz quaternions to ``(..., 3, 3)`` rotation matrices, normalised first."""
    q = np.asarray(quat_wxyz, dtype=np.float64)
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    q = q / norm
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    out = np.empty(q.shape[:-1] + (3, 3), dtype=np.float64)
    out[..., 0, 0] = 1.0 - 2.0 * (y * y + z * z)
    out[..., 0, 1] = 2.0 * (x * y - w * z)
    out[..., 0, 2] = 2.0 * (x * z + w * y)
    out[..., 1, 0] = 2.0 * (x * y + w * z)
    out[..., 1, 1] = 1.0 - 2.0 * (x * x + z * z)
    out[..., 1, 2] = 2.0 * (y * z - w * x)
    out[..., 2, 0] = 2.0 * (x * z - w * y)
    out[..., 2, 1] = 2.0 * (y * z + w * x)
    out[..., 2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return out


def quat_wxyz_from_matrix(rotation: np.ndarray) -> np.ndarray:
    """``(3, 3)`` rotation matrix to a unit ``(4,)`` wxyz quaternion with ``w >= 0``.

    Shepperd's branch on the largest diagonal term: any single branch loses precision when its
    denominator is small, and a rotation that is one of the four branches is exactly the case a
    fixed-formula version gets wrong.
    """
    r = np.asarray(rotation, dtype=np.float64)
    trace = float(np.trace(r))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quat = np.array(
            [
                0.25 * scale,
                (r[2, 1] - r[1, 2]) / scale,
                (r[0, 2] - r[2, 0]) / scale,
                (r[1, 0] - r[0, 1]) / scale,
            ]
        )
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        scale = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        quat = np.array(
            [
                (r[2, 1] - r[1, 2]) / scale,
                0.25 * scale,
                (r[0, 1] + r[1, 0]) / scale,
                (r[0, 2] + r[2, 0]) / scale,
            ]
        )
    elif r[1, 1] > r[2, 2]:
        scale = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        quat = np.array(
            [
                (r[0, 2] - r[2, 0]) / scale,
                (r[0, 1] + r[1, 0]) / scale,
                0.25 * scale,
                (r[1, 2] + r[2, 1]) / scale,
            ]
        )
    else:
        scale = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        quat = np.array(
            [
                (r[1, 0] - r[0, 1]) / scale,
                (r[0, 2] + r[2, 0]) / scale,
                (r[1, 2] + r[2, 1]) / scale,
                0.25 * scale,
            ]
        )
    quat = quat / np.linalg.norm(quat)
    return -quat if quat[0] < 0.0 else quat


def quat_wxyz_from_matrices(rotations: np.ndarray) -> np.ndarray:
    """``(..., 3, 3)`` matrices to ``(..., 4)`` wxyz quaternions."""
    r = np.asarray(rotations, dtype=np.float64)
    flat = r.reshape((-1, 3, 3))
    return np.stack([quat_wxyz_from_matrix(item) for item in flat]).reshape(
        r.shape[:-2] + (4,)
    )


def yaw_of(rotation: np.ndarray) -> np.ndarray:
    """Heading about ``+z`` of a rotation matrix, ``atan2(R[1, 0], R[0, 0])``, radians."""
    r = np.asarray(rotation, dtype=np.float64)
    return np.arctan2(r[..., 1, 0], r[..., 0, 0])


def wrap_pi(angle):
    """Wrap an angle to ``(-pi, pi]``."""
    wrapped = np.mod(np.asarray(angle, dtype=np.float64) + np.pi, 2.0 * np.pi) - np.pi
    return float(wrapped) if np.ndim(wrapped) == 0 else wrapped


def about_z(angle_rad: float) -> np.ndarray:
    """Rotation of ``angle_rad`` about ``+z``."""
    c, s = np.cos(float(angle_rad)), np.sin(float(angle_rad))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def alignment_rotation(normal) -> np.ndarray:
    """The MINIMAL rotation that takes ``normal`` to ``+z`` (Rodrigues, no twist about it).

    For a unit ``n`` with ``c = n . z`` and ``a = n x z``, the axis is ``a / |a|`` and the angle is
    ``acos(c)``.  For ``n`` already equal to ``+z`` the rotation is the identity, and for
    ``n = -z`` the axis is undefined and this refuses rather than picking one.
    """
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    z = np.array([0.0, 0.0, 1.0])
    cross = np.cross(n, z)
    sine = float(np.linalg.norm(cross))
    cosine = float(n @ z)
    if sine < 1e-12:
        if cosine > 0.0:
            return np.eye(3)
        raise ValueError(f"normal {n.tolist()} is antiparallel to +z: no minimal rotation")
    axis = cross / sine
    skew = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ]
    )
    angle = float(np.arctan2(sine, cosine))
    return np.eye(3) + sine * skew + (1.0 - cosine) * (skew @ skew)


def alignment_axis_angle_deg(normal) -> tuple[list[float], float]:
    """The axis and angle of ``alignment_rotation``, for the report."""
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    cross = np.cross(n, np.array([0.0, 0.0, 1.0]))
    sine = float(np.linalg.norm(cross))
    angle = float(np.degrees(np.arctan2(sine, float(n @ np.array([0.0, 0.0, 1.0])))))
    axis = (cross / sine) if sine > 0.0 else np.zeros(3)
    return [float(value) for value in axis], angle


# ------------------------------------------------------------------ the calibration --------

@dataclass(frozen=True)
class BodyToPelvis:
    """The measured rigid transform from the marker body to the pelvis, from the deploy YAML."""

    path: str
    rpy_deg: tuple[float, float, float]
    translation_m: np.ndarray  # t_PB: the B origin expressed in P
    rotation: np.ndarray  # R_PB
    expected_floor_offset_m: float
    """The deploy YAML's ``frame_check.expected_floor_offset_m``.  It is the controller's own
    warning-gate datum for the floor height measured at the robot's standing spot; it is NOT used
    here as a height datum.  The floor datum of this replay is the surveyed plane."""


def load_body_to_pelvis(path: str | Path) -> BodyToPelvis:
    """Read the transform out of the deploy YAML that the run is actually replayed against.

    The three fields live under ``hardware.ball_observation.mocap``, beside ``robot_body``, and
    neither the rotation nor the translation has a code default, so a file that omits either is
    refused instead of being replaced by a guess.
    """
    import yaml

    with open(path) as handle:
        cfg = yaml.safe_load(handle)
    block = cfg
    for key in MOCAP_BLOCK:
        if not isinstance(block, dict) or key not in block:
            raise ValueError(f"{path} has no {'.'.join(MOCAP_BLOCK)} block")
        block = block[key]
    for key in ("rotation_body_to_pelvis_rpy_deg", "translation_body_origin_in_pelvis_m"):
        if key not in block:
            raise ValueError(f"{path} {'.'.join(MOCAP_BLOCK)} has no {key}")
    rpy = tuple(float(value) for value in block["rotation_body_to_pelvis_rpy_deg"])
    translation = np.asarray(
        block["translation_body_origin_in_pelvis_m"], dtype=np.float64
    )
    if len(rpy) != 3 or translation.shape != (3,):
        raise ValueError(f"{path}: the transform needs three rpy degrees and three metres")
    rotation = rpy_to_matrix(rpy)
    deviation = float(np.abs(rotation @ rotation.T - np.eye(3)).max())
    determinant = float(np.linalg.det(rotation))
    if deviation > 1e-9 or abs(determinant - 1.0) > 1e-9:
        raise ValueError(
            f"{path}: the composed rotation is not orthonormal (|RtR-I| {deviation:.3e},"
            f" det {determinant:.12f})"
        )
    offset = block.get("frame_check", {}).get("expected_floor_offset_m")
    return BodyToPelvis(
        path=str(path),
        rpy_deg=rpy,
        translation_m=translation,
        rotation=rotation,
        expected_floor_offset_m=float("nan") if offset is None else float(offset),
    )


def pelvis_pose_from_body(
    pos_body: np.ndarray, quat_body: np.ndarray, transform: BodyToPelvis
) -> tuple[np.ndarray, np.ndarray]:
    """Pelvis pose in the capture world from the raw marker-body pose.

    ``R_WP = R_WB R_PB^T`` and ``p_WP = p_WB - R_WP t_PB``: the B origin sits at ``+t_PB`` in the
    pelvis frame, so the pelvis origin is that offset rotated into the world and subtracted.  The
    inverse relation, ``p_WB = p_WP + R_WP t_PB`` and ``R_WB = R_WP R_PB``, is what the deploy
    controller's own ``mocap_frame_check`` uses; the tests check the two compose to the identity.
    """
    pos_body = np.atleast_2d(np.asarray(pos_body, dtype=np.float64))
    quat = np.atleast_2d(np.asarray(quat_body, dtype=np.float64))
    if pos_body.shape[-1] != 3 or quat.shape[-1] != 4:
        raise ValueError("the body pose needs a 3-vector position and a 4-vector wxyz quaternion")
    if pos_body.shape[0] != quat.shape[0]:
        raise ValueError("the body position and attitude have different row counts")
    norm = np.linalg.norm(quat, axis=1)
    if np.any(~np.isfinite(norm)) or np.any(norm < 1e-9):
        raise ValueError("a body quaternion is not finite or not normalisable")
    rotation_body_world = matrices_from_quat_wxyz(quat)
    rotation_pelvis_world = rotation_body_world @ transform.rotation.T
    pos_pelvis = pos_body - np.einsum(
        "nij,j->ni", rotation_pelvis_world, transform.translation_m
    )
    return pos_pelvis, quat_wxyz_from_matrices(rotation_pelvis_world)


def world_angular_velocity(
    quat_pelvis_wxyz: np.ndarray, gyro_body: np.ndarray
) -> np.ndarray:
    """``R_WP @ gyro_body``: a pelvis-frame rate as a world-frame rate.

    ``write_root_state_to_sim`` takes the free joint's rate in the WORLD frame
    (``mjlab/entity.py:921``), so the logged gyro cannot be written as it stands.
    """
    quat = np.atleast_2d(np.asarray(quat_pelvis_wxyz, dtype=np.float64))
    gyro = np.atleast_2d(np.asarray(gyro_body, dtype=np.float64))
    if quat.shape[0] != gyro.shape[0]:
        raise ValueError("the attitude and the rate have different row counts")
    return np.einsum("nij,nj->ni", matrices_from_quat_wxyz(quat), gyro)


# ------------------------------------------------------------------ the surveyed floor -----

@dataclass(frozen=True)
class FloorPlane:
    """The surveyed floor in the capture world: the plane ``normal . p = offset``."""

    path: str
    session: str
    normal: np.ndarray
    offset_m: float
    local_surface_height_m: float

    def height(self, pos_pelvis: np.ndarray) -> np.ndarray:
        """Signed height of each point above the plane, ``n . p - d``."""
        pos = np.atleast_2d(np.asarray(pos_pelvis, dtype=np.float64))
        return pos @ self.normal - self.offset_m

    def tilt_from_vertical_deg(self) -> float:
        return float(np.degrees(np.arccos(min(abs(float(self.normal[2])), 1.0))))


def load_floor_plane(path: str | Path = FLOOR_FIT_PATH) -> FloorPlane:
    """Read the plane normal and offset out of the survey's ``fit.json``."""
    with open(path) as handle:
        fit = json.load(handle)
    floor = fit.get("floor")
    if floor is None or "normal_world" not in floor or "offset_m" not in floor:
        raise ValueError(f"{path} carries no floor.normal_world / floor.offset_m")
    normal = np.asarray(floor["normal_world"], dtype=np.float64)
    normal = normal / np.linalg.norm(normal)
    return FloorPlane(
        path=str(path),
        session=str(fit.get("session", "")),
        normal=normal,
        offset_m=float(floor["offset_m"]),
        local_surface_height_m=float(floor.get("local_surface_height_m", float("nan"))),
    )


def plane_reference(plane: FloorPlane, pos_pelvis_row: np.ndarray) -> np.ndarray:
    """The lane's reference row projected ONTO the plane, ``p0 - n (n . p0 - d)``.

    The reference has to lie on the plane: the aligned position is ``R_align (p_W - p_ref)``, and
    its z is ``n . (p_W - p_ref)``, so only a ``p_ref`` with ``n . p_ref = d`` makes the plane map
    to ``z = 0`` and the simulator's z equal to the signed height above the floor.
    """
    p0 = np.asarray(pos_pelvis_row, dtype=np.float64)
    return p0 - plane.normal * (float(plane.normal @ p0) - plane.offset_m)


def aligned_positions(
    rotation_align: np.ndarray, pos_pelvis: np.ndarray, reference: np.ndarray
) -> np.ndarray:
    """``R_align (p_W - p_ref)`` per row: the capture position in the simulator's world."""
    pos = np.atleast_2d(np.asarray(pos_pelvis, dtype=np.float64))
    return (pos - np.asarray(reference, dtype=np.float64)) @ rotation_align.T


def aligned_rotations(rotation_align: np.ndarray, rotations: np.ndarray) -> np.ndarray:
    """``R_align R`` per row."""
    r = np.asarray(rotations, dtype=np.float64)
    return np.einsum("ij,njk->nik", rotation_align, r)


# ------------------------------------------------------------------ attitude options -------

ATTITUDE_FULL_MOCAP = "full_mocap"
"""The seeded attitude is the mocap body's, converted to the pelvis and aligned:
``R_align R_WP``.  It carries the mocap heading, and the mocap tilt, which is a different
attitude estimate from the IMU the actor was fed."""

ATTITUDE_IMU_HEADING = "imu_heading"
"""The seeded attitude is the IMU's tilt with the mocap HEADING: ``R_align Rz(dpsi) R_IMU``.

The robot's own gravity term came from the IMU, and a rotation about the vertical does not move
gravity, so this keeps the actor's tilt term tied to the measurement it was fed while putting the
heading in the capture world's frame.  ``dpsi`` is the per-row heading difference between the
mocap-converted pelvis attitude and the IMU attitude."""

HEADING_PER_ROW = "per_row"
"""``dpsi`` from each row's own two attitudes."""

HEADING_FIXED = "fixed"
"""One ``dpsi`` for the whole lane (the median of the per-row values): a fixed registration, so
the per-row disagreement between two estimators is not read as heading motion."""


def heading_aligned_rotations(
    rotation_align: np.ndarray,
    rotation_mocap_world: np.ndarray,
    rotation_imu_bodyworld: np.ndarray,
    dpsi_rad: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """``R_align Rz(dpsi) R_IMU`` per row, and the heading that it lands on.

    ``dpsi`` is the per-row heading difference ``yaw(R_align R_WP) - yaw(R_align R_IMU)``.  The
    second return value is ``yaw(R_seed) - yaw(R_align R_WP)``: a yaw about the vertical is not
    generally additive under a tilted composition, so the residual is reported rather than assumed
    to be zero.
    """
    mocap_aligned = aligned_rotations(rotation_align, rotation_mocap_world)
    imu = np.atleast_3d(np.asarray(rotation_imu_bodyworld, dtype=np.float64))
    dpsi = np.atleast_1d(np.asarray(dpsi_rad, dtype=np.float64))
    # R_align Rz(dpsi) R_IMU: R_align is applied ONCE, to the composed attitude.
    seeded = np.stack(
        [rotation_align @ about_z(float(value)) @ item for value, item in zip(dpsi, imu)]
    )
    residual = wrap_pi(yaw_of(seeded) - yaw_of(mocap_aligned))
    return seeded, residual


def heading_difference(
    rotation_align: np.ndarray,
    rotation_mocap_world: np.ndarray,
    rotation_imu_bodyworld: np.ndarray,
) -> np.ndarray:
    """``yaw(R_align R_WP) - yaw(R_align R_IMU)`` per row, wrapped to ``(-pi, pi]``."""
    mocap_aligned = aligned_rotations(rotation_align, rotation_mocap_world)
    imu_aligned = aligned_rotations(rotation_align, rotation_imu_bodyworld)
    return wrap_pi(yaw_of(mocap_aligned) - yaw_of(imu_aligned))


# ------------------------------------------------------------------ velocity ----------------

def stamp_velocity(
    pos: np.ndarray, stamp_us: np.ndarray, valid: np.ndarray | None = None
) -> tuple[np.ndarray, dict]:
    """Central difference of ``pos`` over the capture stamps, using DISTINCT frames only.

    ``mocap_capture_stamp_us`` belongs to the ball getter and not to the body track, so the same
    stamp can appear on several consecutive control rows.  Differencing consecutive rows would
    then divide by a zero time step; this groups rows that share a stamp into one frame and
    differences frame against frame instead.  A frame with no usable neighbour on both sides falls
    back to a one-sided difference, and a frame with no usable neighbour at all gets zero.

    Returns the per-row velocity and a statement of what was skipped.
    """
    pos = np.atleast_2d(np.asarray(pos, dtype=np.float64))
    stamp = np.asarray(stamp_us, dtype=np.float64).reshape(-1)
    n = len(stamp)
    if pos.shape[0] != n:
        raise ValueError(
            f"{pos.shape[0]} positions but {n} stamps: the two must be the same rows"
        )
    ok = np.isfinite(pos).all(axis=1) & np.isfinite(stamp)
    if valid is not None:
        ok &= np.asarray(valid, dtype=bool).reshape(-1)

    # Frame boundaries: a row starts a new frame when its stamp differs from the row above it.
    boundary = np.ones(n, dtype=bool)
    boundary[1:] = stamp[1:] != stamp[:-1]
    frame_of_row = np.cumsum(boundary) - 1
    frame_rows = np.nonzero(boundary)[0]
    frame_stamp = stamp[frame_rows]
    frame_pos = np.array([pos[frame_of_row == index][0] for index in range(len(frame_rows))])
    frame_ok = np.array(
        [bool(ok[frame_of_row == index].any()) for index in range(len(frame_rows))]
    )

    frames = len(frame_rows)
    velocity = np.zeros((frames, 3), dtype=np.float64)
    one_sided = np.zeros(frames, dtype=bool)
    none = np.zeros(frames, dtype=bool)
    # The NEAREST usable frame on each side: a single unusable frame is stepped over rather than
    # ending the difference, so one dropped capture sample cannot zero a neighbour's velocity.
    previous_usable = np.full(frames, -1, dtype=int)
    following_usable = np.full(frames, -1, dtype=int)
    for index in range(1, frames):
        previous_usable[index] = index - 1 if frame_ok[index - 1] else previous_usable[index - 1]
    for index in range(frames - 2, -1, -1):
        following_usable[index] = (
            index + 1 if frame_ok[index + 1] else following_usable[index + 1]
        )
    for index in range(frames):
        if not frame_ok[index]:
            none[index] = True
            continue
        behind = int(previous_usable[index])
        ahead = int(following_usable[index])
        if behind >= 0 and ahead >= 0:
            dt = (frame_stamp[ahead] - frame_stamp[behind]) / 1e6
            if abs(dt) > 1e-9:
                velocity[index] = (frame_pos[ahead] - frame_pos[behind]) / dt
                continue
        if ahead >= 0:
            dt = (frame_stamp[ahead] - frame_stamp[index]) / 1e6
            if abs(dt) > 1e-9:
                velocity[index] = (frame_pos[ahead] - frame_pos[index]) / dt
                one_sided[index] = True
                continue
        if behind >= 0:
            dt = (frame_stamp[index] - frame_stamp[behind]) / 1e6
            if abs(dt) > 1e-9:
                velocity[index] = (frame_pos[index] - frame_pos[behind]) / dt
                one_sided[index] = True
                continue
        none[index] = True

    stats = {
        "clock": "mocap_capture_stamp_us, distinct frames",
        "rows": int(n),
        "frames": int(frames),
        "rows_sharing_a_stamp": int(n - frames),
        "rows_whose_stamp_repeats_the_row_above": int(np.count_nonzero(~boundary[1:])),
        "frames_that_took_a_one_sided_difference": int(one_sided.sum()),
        "frames_with_no_usable_neighbour": int(none.sum()),
        "usable": bool(frames >= 3 and int(none.sum()) < frames),
    }
    return velocity[frame_of_row], stats
