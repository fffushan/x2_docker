"""Small, dependency-free kinematics for the fake ball publisher.

The publisher runs on the robot, where there is no MuJoCo and no guarantee of numpy, so this
module uses plain floats and 3x3 nested lists.  It implements exactly the MuJoCo/URDF body-chain
convention the controller's own `tennis_frame.h` mount uses:

    R_child = R_parent . R_body_quat . Rot(axis, q)
    t_child = t_parent + R_parent . body_pos

with the joint axis expressed in the CHILD body frame and the body pose expressed in the PARENT
body frame.  `derive_fake_ball.py` writes the chain straight out of the simulator model, so the
numbers here are the model's, not a transcription.  `tests/test_fake_ball.py` checks this FK
against MuJoCo for random joint values.

Everything is a (R, t) pair: R is a 3x3 row-major list, t is a 3-list, both in metres.
"""

from __future__ import annotations

import math

IDENTITY = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 0.0])


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(r, v):
    return [sum(r[i][k] * v[k] for k in range(3)) for i in range(3)]


def mat_t_vec(r, v):
    """r^T v, the inverse rotation applied to a vector."""
    return [sum(r[k][i] * v[k] for k in range(3)) for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def mat_t(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def quat_to_mat(q):
    """Rotation matrix from (w, x, y, z), normalised first."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def axis_angle_mat(axis, angle):
    """Rodrigues rotation about a body-frame axis."""
    ax, ay, az = axis
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    c, s = math.cos(angle), math.sin(angle)
    k = 1.0 - c
    return [
        [c + ax * ax * k, ax * ay * k - az * s, ax * az * k + ay * s],
        [ay * ax * k + az * s, c + ay * ay * k, ay * az * k - ax * s],
        [az * ax * k - ay * s, az * ay * k + ax * s, c + az * az * k],
    ]


def rpy_to_mat(roll, pitch, yaw):
    """URDF fixed-axis roll/pitch/yaw, the same convention as `tennis_frame.h`."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def chain_to_head(chain, joint_value):
    """Compose the pelvis -> head chain.  `joint_value(name)` returns the measured angle.

    Returns the (R, t) of the last body of the chain in the pelvis frame.
    """
    r = [row[:] for row in IDENTITY[0]]
    t = list(IDENTITY[1])
    for link in chain:
        t = add(t, mat_vec(r, link["pos"]))
        r = mat_mul(r, quat_to_mat(link["quat"]))
        r = mat_mul(r, axis_angle_mat(link["axis"], joint_value(link["joint"])))
    return r, t


def camera_in_pelvis(chain, mount, joint_value):
    """The camera pose in the pelvis frame: head pose then the fixed mount."""
    r_head, t_head = chain_to_head(chain, joint_value)
    r_mount = rpy_to_mat(*mount["rpy"])
    r = mat_mul(r_head, r_mount)
    t = add(t_head, mat_vec(r_head, mount["xyz"]))
    return r, t


def ball_in_pelvis(target_pelvis, pelvis_quat, ref_quat=None):
    """The ball position in the pelvis frame for a target that is fixed in the room.

    `target_pelvis` is the target as the robot saw it at the reference attitude `ref_quat`, which
    must be latched ONCE at the start.  A later rotation of the pelvis then moves the ball through
    the pelvis frame, exactly as a fixed ball does.

    Both tools share this function: the hardware publisher turns it into a camera-frame point with
    its own FK, and the simulator's publisher turns it into a camera-frame point from the poses the
    simulator publishes.  One place to change the semantics is the point of it.
    """
    r = quat_to_mat(pelvis_quat)
    r_ref = quat_to_mat(ref_quat if ref_quat is not None else (1.0, 0.0, 0.0, 0.0))
    return mat_t_vec(r, mat_vec(r_ref, target_pelvis))


def point_for_mode(mode, spec, joint_value, pelvis_quat, ref_quat=None):
    """The point to publish, in the camera optical frame, for one of the three modes.

      camera  the point is constant in the camera frame: the ball hangs off the head, so the
              policy's ball input does not move at all.  No joints, no IMU.
      pelvis  the point is constant in the pelvis frame: the ball hangs off the body and turns
              with the waist.  Joints only.
      world   the point is fixed in the ROOM, which is what the simulator's welded ball is.  The
              room frame is the pelvis frame at `ref_quat`, that is, the attitude the robot had
              when the publisher started, so `target_pelvis` means what it says: 0.4 m above the
              plate as the robot stands.  A later yaw or lean then moves the ball in the pelvis
              frame, exactly as a fixed ball does.

    `ref_quat` must therefore be latched ONCE, at the start.  Using the instantaneous attitude as
    the reference instead makes the ball rotate with the robot: on 2026-11-08T134824Z the robot
    stood at yaw +25.3 deg and then turned -15.8 deg, which placed the ball 0.22 m off the plate
    and swept it 139 mm through the pelvis frame while it should have stayed still in the room.

    The pelvis POSITION is not estimated in any mode, so translation of the body does not move the
    ball.  The rotation term is kept exactly.
    """
    if mode == "camera":
        return list(spec["point_cam"])
    r_cam, t_cam = camera_in_pelvis(spec["chain"], spec["mount"], joint_value)
    if mode == "pelvis":
        ball_pelvis = list(spec["target_pelvis"])
    elif mode == "world":
        ball_pelvis = ball_in_pelvis(spec["target_pelvis"], pelvis_quat, ref_quat)
    else:
        raise ValueError(f"unknown mode {mode!r}; use camera, pelvis or world")
    return mat_t_vec(r_cam, sub(ball_pelvis, t_cam))


def backdated_stamp_ns(now_ns: int, age_ms: float) -> int:
    """The capture stamp to publish: `now` minus the age the policy should see.

    The controller differences the message stamp against its own clock, and training saw ages of
    0.10-0.18 s.  Publishing `now` would give an age near zero, which is outside that band; the
    stamp is therefore backdated by `age_ms` so the observation carries a trained age.
    """
    return int(now_ns - round(age_ms * 1e6))


def euler_deg(q):
    """(roll, pitch, yaw) in degrees from a (w, x, y, z) quaternion, for operator diagnostics."""
    r = quat_to_mat(q)
    pitch = math.degrees(-math.asin(max(-1.0, min(1.0, r[2][0]))))
    roll = math.degrees(math.atan2(r[2][1], r[2][2]))
    yaw = math.degrees(math.atan2(r[1][0], r[0][0]))
    return roll, pitch, yaw
