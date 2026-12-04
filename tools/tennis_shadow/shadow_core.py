"""Pure functions for the tennis shadow-ball node: replay clock, delay line, noise, frames.

``tennis_shadow_node.py`` imports this module, and so does ``tests/test_tennis_shadow.py``.
It imports only the standard library and numpy, so the tests run without ROS and without
MuJoCo.

The frame chain here is the inverse half of the controller's chain in
``x2_controller/x2_rl_deploy_controller/src/tennis_frame.cc``:

    controller:  p_camera --(camera mount, head pitch, pelvis)--> p_pelvis
                 p_pelvis --(right arm, clamp, racket, face site)--> p_plate
    this module: p_ball_in_pelvis --(the same camera mount + head pitch)--> p_camera

The mount constants below are copied from ``tennis_frame.h``.  They are the single
authority for the chain; if that header changes, this file must change with it.
"""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import dataclass
from typing import Any, Deque, Optional, Tuple

import numpy as np

#: Physics step of the overlay and of the training observation pipeline, seconds.  The node is a
#: receiver of that stream: it samples the packet at `capture_hz`, which must be faster than the
#: publish rate for a drawn latency to mean anything.
TIMESTEP_S = 0.001

# ---------------------------------------------------------------- controller geometry ------
#
# `stereo_head_front` on `head_pitch_link`: the APPROVED nominal mount the controller uses.
# Source: x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/tennis_frame.h
# (kCameraMountXyzM, kCameraMountRpyRad), itself from the vendor URDF v1.3.0 line 993.
CONTROLLER_CAMERA_MOUNT_XYZ = (0.067995, 0.029784, 0.05)
CONTROLLER_CAMERA_MOUNT_RPY = (-1.5708, 0.0, -1.574)

# Training's mount, mjlab `agibot_x2/tennis_constants.py` (CAMERA_MOUNT_XYZ and the rpy its
# quaternion was computed from).  Used only for the startup bias log: the node publishes in the
# controller's frame, and the operator must be able to see how far that is from training's.
TRAINING_CAMERA_MOUNT_XYZ = (0.05058, 0.03013, 0.032504)
TRAINING_CAMERA_MOUNT_RPY = (-1.5903, 0.0087267, -1.5709)

# Centre of the plate's top surface in the `tennis_racket` body frame [m]
# (mjlab tennis_constants.FACE_SITE_POS, tennis_frame.h kFaceSiteXyzM).  Subtracted AFTER the
# rotation into the racket axes; see `ball_plate_point`.
FACE_SITE_XYZ = (0.515, 0.0, 0.0015)

# The plate-frame topic's frame_id.  The plate frame is the `tennis_racket` body axes with the
# origin moved to the centre of the top surface; ROS has no canonical name for it.
TRUTH_FRAME_ID = "plate"


# ---------------------------------------------------------------- quaternions --------------

def quat_normalize(quaternion, eps: float = 1e-9) -> Optional[np.ndarray]:
    """Unit wxyz quaternion, or None when it is not finite or too short to normalize."""
    q = np.asarray(quaternion, dtype=float).reshape(4)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(norm) or norm < eps:
        return None
    return q / norm


def quat_conj(quaternion) -> np.ndarray:
    q = np.asarray(quaternion, dtype=float)
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_mul(a, b) -> np.ndarray:
    """Hamilton product: R(a*b) == R(a) @ R(b)."""
    aw, ax, ay, az = np.asarray(a, dtype=float)
    bw, bx, by, bz = np.asarray(b, dtype=float)
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def quat_to_matrix(quaternion) -> np.ndarray:
    """Rotation matrix of a wxyz quaternion: maps child-frame vectors into the parent frame."""
    q = quat_normalize(quaternion)
    if q is None:
        raise ValueError("quaternion is not normalizable")
    w, x, y, z = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def quat_from_matrix(matrix) -> np.ndarray:
    """wxyz quaternion of a rotation matrix, inverse of `quat_to_matrix`."""
    R = np.asarray(matrix, dtype=float).reshape(3, 3)
    trace = float(np.trace(R))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [
                0.25 * s,
                (R[2, 1] - R[1, 2]) / s,
                (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s,
            ]
        )
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = np.array(
            [
                (R[2, 1] - R[1, 2]) / s,
                0.25 * s,
                (R[0, 1] + R[1, 0]) / s,
                (R[0, 2] + R[2, 0]) / s,
            ]
        )
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = np.array(
            [
                (R[0, 2] - R[2, 0]) / s,
                (R[0, 1] + R[1, 0]) / s,
                0.25 * s,
                (R[1, 2] + R[2, 1]) / s,
            ]
        )
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = np.array(
            [
                (R[1, 0] - R[0, 1]) / s,
                (R[0, 2] + R[2, 0]) / s,
                (R[1, 2] + R[2, 1]) / s,
                0.25 * s,
            ]
        )
    q = quat_normalize(q)
    if q is None:
        raise ValueError("matrix produced a degenerate quaternion")
    return q


def quat_rotate(quaternion, vector) -> np.ndarray:
    """Rotate a 3-vector by a wxyz quaternion (no matrix allocation)."""
    q = quat_normalize(quaternion)
    if q is None:
        raise ValueError("quaternion is not normalizable")
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(vector, dtype=float).reshape(3)
    return v + 2.0 * w * np.cross(u, v) + 2.0 * np.cross(u, np.cross(u, v))


def urdf_rpy_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis rpy to wxyz: R = Rz(yaw) @ Ry(pitch) @ Rx(roll).

    This is the composition `tennis_frame.cc::urdf_rpy_to_quaternion` uses for the fixed
    joint origins, including the camera mount.
    """
    if not (math.isfinite(roll) and math.isfinite(pitch) and math.isfinite(yaw)):
        raise ValueError("rpy must be finite")
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    qx = np.array([cr, sr, 0.0, 0.0])
    qy = np.array([cp, 0.0, sp, 0.0])
    qz = np.array([cy, 0.0, 0.0, sy])
    return quat_normalize(quat_mul(qz, quat_mul(qy, qx)))


# ---------------------------------------------------------------- rigid poses --------------

@dataclass(frozen=True)
class RigidPose:
    """A child frame in its parent frame: origin position [m] and wxyz orientation."""

    position: np.ndarray
    orientation_wxyz: np.ndarray


def compose_pose(parent: RigidPose, child: RigidPose) -> RigidPose:
    """`child` expressed in the parent's parent frame."""
    q = quat_normalize(quat_mul(parent.orientation_wxyz, child.orientation_wxyz))
    if q is None:
        raise ValueError("composed orientation is degenerate")
    position = np.asarray(parent.position, float) + quat_rotate(
        parent.orientation_wxyz, child.position
    )
    return RigidPose(position, q)


def inverse_pose(pose: RigidPose) -> RigidPose:
    q = quat_normalize(pose.orientation_wxyz)
    if q is None:
        raise ValueError("pose orientation is degenerate")
    conjugate = quat_conj(q)
    return RigidPose(-quat_rotate(conjugate, pose.position), conjugate)


def point_to_child(pose: RigidPose, point_in_parent) -> np.ndarray:
    """A point given in the parent frame, expressed in the child frame."""
    q = quat_normalize(pose.orientation_wxyz)
    if q is None:
        raise ValueError("pose orientation is degenerate")
    return quat_rotate(quat_conj(q), np.asarray(point_in_parent, float) - pose.position)


def point_to_parent(pose: RigidPose, point_in_child) -> np.ndarray:
    """A point given in the child frame, expressed in the parent frame."""
    q = quat_normalize(pose.orientation_wxyz)
    if q is None:
        raise ValueError("pose orientation is degenerate")
    return np.asarray(pose.position, float) + quat_rotate(q, point_in_child)


# ---------------------------------------------------------------- frame chain -----------------

def camera_pose_in_pelvis(
    head_pitch_pose_in_pelvis: RigidPose,
    mount_xyz=CONTROLLER_CAMERA_MOUNT_XYZ,
    mount_rpy=CONTROLLER_CAMERA_MOUNT_RPY,
) -> RigidPose:
    """The camera optical frame in the pelvis frame.

    `head_pitch_pose_in_pelvis` comes from the model's forward kinematics; the mount is the
    fixed `stereo_head_front` transform, whose rpy is URDF fixed-axis roll-pitch-yaw.
    """
    mount = RigidPose(
        np.asarray(mount_xyz, dtype=float).reshape(3),
        urdf_rpy_to_quat(*(float(v) for v in mount_rpy)),
    )
    return compose_pose(head_pitch_pose_in_pelvis, mount)


def ball_camera_point(ball_in_pelvis, camera_in_pelvis: RigidPose) -> np.ndarray:
    """The ball centre in the camera optical frame: +x right, +y down, +z forward."""
    return point_to_child(camera_in_pelvis, ball_in_pelvis)


def fixed_ball_camera_point(mode, camera_in_pelvis: RigidPose, pelvis_quat, target_pelvis,
                           point_cam=None, ref_quat=None):
    """The camera-frame point of a ball that does NOT come from the simulator's ball body.

    `mode` is the same vocabulary the hardware publisher uses:

      camera  the point is constant in the camera optical frame, so the policy's ball input does
              not move at all;
      pelvis  the ball is fixed in the pelvis frame and turns with the body;
      world   the ball is fixed in the ROOM at `target_pelvis`, with the room frame given by
              `ref_quat` (latched once at the start).  Body rotation is tracked, body translation
              is not, because the hardware publisher cannot estimate it either.

    `world` and `pelvis` share `fake_ball_kin.ball_in_pelvis` with the hardware tool, so the two
    fakes cannot drift apart.
    """
    if mode == "camera":
        if point_cam is None:
            raise ValueError("camera mode needs point_cam")
        return np.asarray(point_cam, dtype=float)
    if mode == "pelvis":
        return ball_camera_point(np.asarray(target_pelvis, dtype=float), camera_in_pelvis)
    if mode == "world":
        import fake_ball_kin

        target = fake_ball_kin.ball_in_pelvis(
            np.asarray(target_pelvis, dtype=float), pelvis_quat, ref_quat
        )
        return ball_camera_point(target, camera_in_pelvis)
    raise ValueError("unknown fixed mode %r; use camera, pelvis or world" % (mode,))


def ball_plate_point(
    ball_in_pelvis, racket_in_pelvis: RigidPose, face_site_xyz=FACE_SITE_XYZ
) -> np.ndarray:
    """The ball centre in the plate frame, exactly as the controller computes it.

    `R_racket^T * (p_ball - p_racket) - FACE_SITE`: the vector is rotated into the racket axes
    first, then the face-site offset is subtracted, so the origin moves to the centre of the
    plate's top surface.  The axes stay the `tennis_racket` body axes.
    """
    q = quat_normalize(racket_in_pelvis.orientation_wxyz)
    if q is None:
        raise ValueError("racket orientation is degenerate")
    rotated = quat_to_matrix(q).T @ (
        np.asarray(ball_in_pelvis, float) - racket_in_pelvis.position
    )
    return rotated - np.asarray(face_site_xyz, dtype=float).reshape(3)


def plate_to_camera_rotation(
    camera_in_pelvis: RigidPose, racket_in_pelvis: RigidPose
) -> np.ndarray:
    """Rotation that maps a plate-frame vector into the camera optical frame.

    The plate keeps the `tennis_racket` body axes (only its origin moves to the centre of
    the top surface), so a plate-frame delta is rotated by the racket orientation and then
    by the inverse camera orientation.  This is the rotation the node applies to the
    plate-frame observation noise before publishing in the camera frame.
    """
    camera_rotation = quat_to_matrix(camera_in_pelvis.orientation_wxyz)
    racket_rotation = quat_to_matrix(racket_in_pelvis.orientation_wxyz)
    return camera_rotation.T @ racket_rotation


def mount_bias(
    mount_xyz,
    mount_rpy,
    training_xyz=TRAINING_CAMERA_MOUNT_XYZ,
    training_rpy=TRAINING_CAMERA_MOUNT_RPY,
):
    """How far a camera mount is from training's: (delta_mm, norm_mm, angle_deg).

    The startup log prints this once so the systematic frame bias of the controller's mount is
    visible instead of silent.
    """
    delta_mm = (np.asarray(mount_xyz, float) - np.asarray(training_xyz, float)) * 1000.0
    norm_mm = float(np.linalg.norm(delta_mm))
    q_cli = urdf_rpy_to_quat(*(float(v) for v in mount_rpy))
    q_training = urdf_rpy_to_quat(*(float(v) for v in training_rpy))
    q_rel = quat_mul(quat_conj(q_training), q_cli)
    angle_deg = math.degrees(2.0 * math.acos(min(1.0, abs(float(q_rel[0])))))
    return delta_mm, norm_mm, angle_deg


# ---------------------------------------------------------------- sample ring ---------------

class SampleRing:
    """A bounded ring of timestamped samples, readable at any lag.

    The stream model reads the sample captured `latency` seconds ago, and the latency is drawn
    per acquisition, so consecutive reads can move BACKWARD in time.  A destructive read - keep
    only what is newer than the sample returned - cannot serve that: the frame a later draw asks
    for may already have been discarded.  This ring therefore never discards on read; the owner
    prunes what is older than the longest latency it can ask for.

    `push` refuses a stamp that is not newer than the newest, so a repeated, torn or reordered
    packet cannot displace a newer sample.  `nearest` refuses a target outside the ring's span
    instead of answering with an edge sample: at startup the ring holds less history than the
    drawn latency asks for, and a short history must produce silence, not a too-fresh sample.
    """

    def __init__(self, capacity: int):
        if int(capacity) < 1:
            raise ValueError("capacity must be at least 1")
        self._capacity = int(capacity)
        self._samples: Deque[Tuple[int, Any]] = deque()
        self._newest_ns: Optional[int] = None

    def push(self, stamp_ns: int, value: Any) -> bool:
        stamp_ns = int(stamp_ns)
        if self._newest_ns is not None and stamp_ns <= self._newest_ns:
            return False
        if len(self._samples) >= self._capacity:
            self._samples.popleft()
        self._samples.append((stamp_ns, value))
        self._newest_ns = stamp_ns
        return True

    def nearest(self, target_ns: int) -> Optional[Tuple[int, Any]]:
        if not self._samples:
            return None
        target_ns = int(target_ns)
        if target_ns < self._samples[0][0] or target_ns > self._newest_ns:
            return None
        best = 0
        best_distance = abs(self._samples[0][0] - target_ns)
        for index in range(1, len(self._samples)):
            distance = abs(self._samples[index][0] - target_ns)
            if distance < best_distance:      # strict: a tie keeps the older sample
                best = index
                best_distance = distance
        return self._samples[best]

    def at_or_before(self, target_ns: int) -> Optional[Tuple[int, Any]]:
        """The newest sample captured at or before `target_ns`; never a future sample.

        The replay uses this instead of `nearest`: a packet captured after the requested source
        instant is truth from the future, even when it is geometrically closer.
        """
        if not self._samples:
            return None
        target_ns = int(target_ns)
        if target_ns < self._samples[0][0] or target_ns > self._newest_ns:
            return None
        for stamp_ns, value in reversed(self._samples):
            if stamp_ns <= target_ns:
                return stamp_ns, value
        return None

    def prune_before(self, limit_ns: int) -> None:
        limit_ns = int(limit_ns)
        while self._samples and self._samples[0][0] < limit_ns:
            self._samples.popleft()

    def __len__(self) -> int:
        return len(self._samples)

    @property
    def oldest_ns(self) -> Optional[int]:
        return self._samples[0][0] if self._samples else None

    @property
    def newest_ns(self) -> Optional[int]:
        return self._newest_ns


# ---------------------------------------------------------------- mocap replay ---------------

MOCAP_REPLAY_MODES = ("timing", "scatter")


class MocapReplay:
    """The measured motion-capture trace as a relative-time replay clock.

    Every time is the fixture's own relative second; this class never reads a ROS, wall or
    monotonic clock.  The node maps these seconds onto its one monotonic replay base.

    `advance()` wraps the trace by adding one whole trace span to the capture and delivery
    times, and by adding one frame-id epoch.  A repeated trace therefore keeps increasing
    times and ids.  The fixture's one recorded backward frame-id step is preserved inside an
    epoch: it is part of the measured order, not a wrap artefact.

    `timing` emits the base trajectory with no residual.  `scatter` adds the stored world-frame
    residual where the fixture says it is supported.  Zero outside support means no
    contribution, not a measured zero error.
    """

    def __init__(self, arrays, mode: str, delay_s: float = 0.0):
        if mode not in MOCAP_REPLAY_MODES:
            raise ValueError("mode must be one of %s" % (MOCAP_REPLAY_MODES,))
        capture = np.asarray(arrays["capture_s"], dtype=float).reshape(-1)
        due = np.asarray(arrays["due_s"], dtype=float).reshape(-1)
        frame_id = np.asarray(arrays["frame_id"], dtype=np.int64).reshape(-1)
        residual = np.asarray(arrays["residual_xyz_m"], dtype=float)
        supported = np.asarray(arrays["residual_supported"], dtype=bool).reshape(-1)
        ball_valid = np.asarray(arrays["ball_valid"], dtype=bool).reshape(-1)
        robot_valid = np.asarray(arrays["robot_valid"], dtype=bool).reshape(-1)
        n = capture.size
        if n < 2 or any(array.shape[0] != n for array in (due, frame_id, supported,
                                                           ball_valid, robot_valid)):
            raise ValueError("replay arrays must be non-empty and the same length")
        if residual.shape != (n, 3):
            raise ValueError("residual_xyz_m must be (N, 3)")
        if not (np.all(np.isfinite(capture)) and np.all(np.isfinite(due))):
            raise ValueError("replay times must be finite")
        if np.any(capture < 0.0) or np.any(due < capture - 1e-12):
            raise ValueError("replay delivery cannot precede capture")
        if np.any(frame_id < 0):
            raise ValueError("replay frame ids must be non-negative")
        delay_s = float(delay_s)
        if not math.isfinite(delay_s) or delay_s < 0.0:
            raise ValueError("delay_s must be finite and non-negative")
        self._mode = mode
        self._capture = capture
        self._due = due
        self._frame_id = frame_id
        self._residual = residual
        self._supported = supported
        self._ball_valid = ball_valid
        self._robot_valid = robot_valid
        self._length = n
        self._delay_s = delay_s
        self._index = 0
        self._epoch = 0
        self._time_offset_s = 0.0
        last_step = float(capture[-1] - capture[-2])
        if not math.isfinite(last_step) or last_step <= 0.0:
            last_step = max(1e-3, float(capture[-1]) / max(1, n - 1))
        # Advance both clocks past the whole trace.  The max keeps DELIVERY monotone even when
        # the last recorded lag exceeds the first one; the capture term keeps source time
        # monotone on its own.
        self._wrap_span_s = max(float(capture[-1]) + last_step,
                                float(due[-1] - due[0]) + last_step)
        self._frame_id_stride = int(frame_id.max()) - int(frame_id.min()) + 1
        self._max_history_s = float(np.max(due - capture)) + self._delay_s

    @property
    def length(self) -> int:
        return self._length

    @property
    def index(self) -> int:
        return self._index

    @property
    def epoch(self) -> int:
        return self._epoch

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def max_history_s(self) -> float:
        return self._max_history_s

    def capture_s(self, index: Optional[int] = None) -> float:
        i = self._index if index is None else int(index)
        return float(self._capture[i] + self._time_offset_s)

    def due_s(self, index: Optional[int] = None) -> float:
        i = self._index if index is None else int(index)
        return float(self._due[i] + self._time_offset_s + self._delay_s)

    def frame_id(self, index: Optional[int] = None) -> int:
        i = self._index if index is None else int(index)
        return int(self._frame_id[i]) + self._epoch * self._frame_id_stride

    def valid(self, index: Optional[int] = None) -> Tuple[bool, bool]:
        i = self._index if index is None else int(index)
        return bool(self._ball_valid[i]), bool(self._robot_valid[i])

    def residual_xyz_m(self, index: Optional[int] = None) -> np.ndarray:
        i = self._index if index is None else int(index)
        if self._mode != "scatter" or not self._supported[i]:
            return np.zeros(3)
        return self._residual[i]

    def advance(self) -> None:
        self._index += 1
        if self._index >= self._length:
            self._index = 0
            self._epoch += 1
            self._time_offset_s += self._wrap_span_s


def mocap_frame_json(frame_id: int, robot_body: str, ball_body: str,
                     robot_position, robot_quat_wxyz, robot_valid: bool,
                     ball_position, ball_valid: bool,
                     ball_quat_wxyz=(1.0, 0.0, 0.0, 0.0)) -> str:
    """One schema_version 1 motion-capture frame as JSON.

    Both configured bodies are always present.  The shim publishes quaternions w,x,y,z; this
    payload takes Motive's x,y,z,w, so the order is converted here and nowhere else.
    `tracking_valid` carries the effective validity.  An absent source id is never represented:
    the caller emits no frame at all for it.
    """
    if int(frame_id) < 0:
        raise ValueError("frame_id must be non-negative")
    if not robot_body or not ball_body or robot_body == ball_body:
        raise ValueError("robot_body and ball_body must be non-empty and different")

    def body(name, valid, position, quaternion_wxyz):
        point = np.asarray(position, dtype=float).reshape(3)
        quat = quat_normalize(quaternion_wxyz)
        if not np.all(np.isfinite(point)):
            if valid:
                raise ValueError("a valid body needs a finite position")
            point = np.zeros(3)
        if quat is None:
            if valid:
                raise ValueError("a valid body needs a unit quaternion")
            quat = np.array([1.0, 0.0, 0.0, 0.0])
        return {
            "name": name,
            "tracking_valid": bool(valid),
            "position_m": [float(value) for value in point],
            "orientation_xyzw": [float(quat[1]), float(quat[2]), float(quat[3]),
                                 float(quat[0])],
        }

    return json.dumps(
        {
            "schema_version": 1,
            "frame_id": int(frame_id),
            "rigid_bodies": [
                body(robot_body, robot_valid, robot_position, robot_quat_wxyz),
                body(ball_body, ball_valid, ball_position, ball_quat_wxyz),
            ],
        },
        separators=(",", ":"),
    )


# ---------------------------------------------------------------- noise ----------------------

class PlateUniformNoise:
    """Per-axis uniform position noise, as in training.

    Training applies `Unoise(n_min=-BALL_POSITION_NOISE_M, n_max=BALL_POSITION_NOISE_M)` to the
    measured ball position, so a half-width ``m`` gives standard deviation ``m/sqrt(3)``.  The
    shipped `publisher.json` carries the half-widths of the `p4-bed30` condition,
    (10, 10, 15) mm.  One draw per published frame, which is one draw per acquisition.

    FRAME.  This node adds the draw in the PLATE frame (x along the shaft, y across it, z along
    the normal) and rotates it into the camera frame.  Training adds its draw in the frame the
    history term stores, which for this policy is the PELVIS frame.  The magnitudes match; the
    axes differ by the racket's attitude in the pelvis, so the two error ellipsoids are not
    identical.  The frame of the draw is a known residual difference (see the README).
    """

    def __init__(self, half_width_m, seed: int):
        widths = np.asarray(half_width_m, dtype=float).reshape(3)
        if not np.all(np.isfinite(widths)) or np.any(widths < 0.0):
            raise ValueError("half-widths must be finite and non-negative")
        self._half_widths_m = widths
        self._rng = np.random.default_rng(int(seed))

    def sample(self) -> np.ndarray:
        if not np.any(self._half_widths_m):
            return np.zeros(3)
        return self._rng.uniform(-self._half_widths_m, self._half_widths_m)


# ------------------------------------------------------- motion-scaled lateral noise ----------

def motion_sigma(speed_mps: float, gain_s_per_m: float) -> float:
    """Extra standard deviation [m] for a camera that moves at ``speed_mps``.

    Measured on `.234` run `20261108T075430Z` with the ball held still (report
    `docs/reports/REPORT-ball-position-error-source.md`, section 3c).  The ball error grows
    with the camera's own speed.  Two channels, two gains:

    * image plane (camera x/y): 0.67 deg still against 1.57 deg swinging, `+0.73`
      correlation with camera speed, about 6 mm against 12-25 mm at the measured stand-off;
    * depth (camera z): 9.2 mm still against 23.4 mm swinging.  The **driver** of the depth
      elevation is not identified, so its gain here is a magnitude match, not a mechanism.

    The relation is linear through the origin.  A positive intercept would double-count the
    static noise that the plate-frame term already carries.
    """
    speed = float(speed_mps)
    gain = float(gain_s_per_m)
    if not math.isfinite(speed) or not math.isfinite(gain):
        raise ValueError("speed and gain must be finite")
    if speed < 0.0 or gain < 0.0:
        raise ValueError("speed and gain must be non-negative")
    return gain * speed


# The old name, kept because the lateral term was the first one written.
motion_lateral_sigma = motion_sigma


class MotionNoise:
    """Speed-scaled Gaussian noise in the camera frame: image plane and depth separately.

    x and y are the image plane, where the measurement showed a real speed dependence.  z is
    depth, where the measurement showed a larger error under motion but no identifiable
    driver; its gain exists so a run can be sized to the observed magnitude and no further.
    """

    def __init__(self, gain_lateral_s_per_m: float, cap_lateral_m: float,
                 gain_depth_s_per_m: float, cap_depth_m: float, seed: int):
        for name, value in (("gain_lateral", gain_lateral_s_per_m), ("cap_lateral", cap_lateral_m),
                            ("gain_depth", gain_depth_s_per_m), ("cap_depth", cap_depth_m)):
            if not math.isfinite(float(value)):
                raise ValueError("%s must be finite" % name)
            if float(value) < 0.0:
                raise ValueError("%s must be non-negative" % name)
        self._gain = float(gain_lateral_s_per_m)
        self._cap = float(cap_lateral_m)
        self._gain_depth = float(gain_depth_s_per_m)
        self._cap_depth = float(cap_depth_m)
        self._rng = np.random.default_rng(int(seed))
        self.last_sigma_lateral_m = 0.0
        self.last_sigma_depth_m = 0.0

    def sample(self, speed_mps: float) -> np.ndarray:
        sigma_lat = min(motion_sigma(speed_mps, self._gain), self._cap)
        sigma_depth = min(motion_sigma(speed_mps, self._gain_depth), self._cap_depth)
        self.last_sigma_lateral_m = sigma_lat
        self.last_sigma_depth_m = sigma_depth
        if sigma_lat <= 0.0 and sigma_depth <= 0.0:
            return np.zeros(3)
        return np.array([
            self._rng.normal(0.0, sigma_lat) if sigma_lat > 0.0 else 0.0,
            self._rng.normal(0.0, sigma_lat) if sigma_lat > 0.0 else 0.0,
            self._rng.normal(0.0, sigma_depth) if sigma_depth > 0.0 else 0.0,
        ])


# ---------------------------------------------------------------- stream schedule -----------

def bounds_pair(bounds, name: str) -> Tuple[float, float]:
    """One number or two, as an ordered ``(low, high)`` pair of finite non-negative values."""
    if isinstance(bounds, (int, float)) and not isinstance(bounds, bool):
        bounds = (bounds,)
    values = tuple(float(value) for value in bounds)
    if len(values) == 1:
        values = (values[0], values[0])
    if len(values) != 2:
        raise ValueError("%s must be one number or two" % name)
    low, high = values
    if not (math.isfinite(low) and math.isfinite(high)) or low < 0.0 or high < low:
        raise ValueError("%s must satisfy 0 <= low <= high" % name)
    return low, high


class StreamSchedule:
    """mjlab's ball-stream acquisition schedule, in seconds.

    Training does not publish on a grid.  At each acquisition it draws a latency for THAT
    sample, then waits one interval, and with probability `stall_prob` extends that wait by a
    drawn stall.  A stall is therefore not a separate state: the sample arrives late and its age
    grows, which is the only way a stall is visible to the policy.

    The draw order is fixed (latency, rate, stall) so a seeded run reproduces frame for frame,
    and a zero stall probability draws no random number at all, exactly as in training.

    `acquisition` returns `(latency_s, gap_s)`: the latency of the sample being emitted now, and
    the gap from now until the next acquisition.
    """

    def __init__(self, rate_hz, latency_s, stall_prob: float, stall_s, seed: int):
        self._rate = bounds_pair(rate_hz, "rate_hz")
        self._latency = bounds_pair(latency_s, "latency_s")
        self._stall = bounds_pair(stall_s, "stall_s")
        if self._rate[0] <= 0.0:
            raise ValueError("rate_hz must be positive")
        if not 0.0 <= stall_prob <= 1.0:
            raise ValueError("stall probability must be in [0, 1]")
        self._stall_prob = float(stall_prob)
        self._rng = np.random.default_rng(int(seed))

    def latency_s(self) -> float:
        return float(self._rng.uniform(self._latency[0], self._latency[1]))

    def gap_s(self) -> float:
        rate = float(self._rng.uniform(self._rate[0], self._rate[1]))
        gap = 1.0 / rate
        if self._stall_prob > 0.0 and float(self._rng.random()) < self._stall_prob:
            gap += float(self._rng.uniform(self._stall[0], self._stall[1]))
        return gap

    def acquisition(self) -> Tuple[float, float]:
        """Draw this sample's latency, then the gap to the next acquisition."""
        return self.latency_s(), self.gap_s()


# ---------------------------------------------------------------- stamps ---------------------

def stamp_sec_nanosec(stamp_ns: int) -> Tuple[int, int]:
    """Split a nanosecond stamp into the (sec, nanosec) pair a ROS header takes."""
    return divmod(int(stamp_ns), 1_000_000_000)
