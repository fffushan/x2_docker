"""Tests for the mocap body -> pelvis -> simulator-frame conversion.

Every case is checked against a construction that is known independently: the calibration matrix
is the one the measurement delivered (pasted below from the deploy YAML comment), the forward
relation is the one ``src/mocap_frame_check.cc`` inverts, and the floor-plane cases are built from
a plane whose height at a point is arithmetic.

Nothing here reads a recorded run, builds a simulator or uses a GPU.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mocap_frame  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
DEPLOY_YAML = (
    REPO
    / "x2_controller/x2_rl_deploy_controller/config/hardware"
    / "x2_tennis_mocap_hardware_162_jointlock_spaced.yaml"
)

CALIBRATED_RPY_DEG = (9.456507257, -9.150115987, -43.759992106)
CALIBRATED_TRANSLATION_M = (-0.040344, 0.002864, 0.006904)
"""``robot-162``'s marker mounting, `floor6d_20261120T214839` (fit.json)."""

DELIVERED_MATRIX = np.array(
    [
        [0.713052872809, 0.663369952003, -0.226927097012],
        [-0.682837977681, 0.730499014541, -0.010172806441],
        [0.159021686619, 0.162208188862, 0.973858617383],
    ]
)
"""Row-major, copied from the deploy YAML's ``rotation_body_to_pelvis_rpy_deg`` comment: the matrix
the measurement delivered, which the Euler triple was decomposed from."""


@pytest.fixture(scope="module")
def transform() -> mocap_frame.BodyToPelvis:
    return mocap_frame.load_body_to_pelvis(DEPLOY_YAML)


def test_composed_rpy_reproduces_the_matrix_the_calibration_delivered():
    # The YAML states the check it was decomposed with: recomposing R = Rz*Ry*Rx must reproduce
    # the delivered matrix.  A different convention (Rx*Ry*Rz, or a degree/radian slip) misses it
    # by tens of degrees, not by 1e-12.
    composed = mocap_frame.rpy_to_matrix(CALIBRATED_RPY_DEG)
    np.testing.assert_allclose(composed, DELIVERED_MATRIX, atol=1e-9, rtol=0.0)


def test_the_loaded_transform_is_the_calibration_and_its_rotation_is_a_rotation(transform):
    np.testing.assert_allclose(transform.rotation, DELIVERED_MATRIX, atol=1e-9, rtol=0.0)
    np.testing.assert_allclose(transform.translation_m, CALIBRATED_TRANSLATION_M, atol=1e-12)
    assert transform.expected_floor_offset_m == pytest.approx(0.0074)
    np.testing.assert_allclose(
        transform.rotation @ transform.rotation.T, np.eye(3), atol=1e-12
    )
    assert np.linalg.det(transform.rotation) == pytest.approx(1.0, abs=1e-12)


def test_pelvis_rotation_is_orthonormal_with_determinant_plus_one(transform):
    rng = np.random.default_rng(7)
    quats = rng.normal(size=(64, 4))
    quats /= np.linalg.norm(quats, axis=1, keepdims=True)
    pos = rng.normal(size=(64, 3))
    _, pelvis_quat = mocap_frame.pelvis_pose_from_body(pos, quats, transform)
    rotation = mocap_frame.matrices_from_quat_wxyz(pelvis_quat)
    identity = np.einsum("nji,njk->nik", rotation, rotation)
    np.testing.assert_allclose(identity, np.tile(np.eye(3), (64, 1, 1)), atol=1e-12)
    np.testing.assert_allclose(np.linalg.det(rotation), np.ones(64), atol=1e-12)


def test_pelvis_pose_inverts_the_controller_forward_relation(transform):
    # src/mocap_frame_check.cc goes pelvis -> body: R_WB = R_WP R_PB, p_WB = p_WP + R_WP t_PB.
    # Going back must recover the recorded body pose exactly.
    rng = np.random.default_rng(11)
    body_quat = rng.normal(size=(8, 4))
    body_quat /= np.linalg.norm(body_quat, axis=1, keepdims=True)
    body_pos = rng.normal(size=(8, 3))
    pelvis_pos, pelvis_quat = mocap_frame.pelvis_pose_from_body(
        body_pos, body_quat, transform
    )
    rot_wp = mocap_frame.matrices_from_quat_wxyz(pelvis_quat)
    rot_wb = mocap_frame.matrices_from_quat_wxyz(body_quat)
    np.testing.assert_allclose(rot_wp @ transform.rotation, rot_wb, atol=1e-12)
    np.testing.assert_allclose(
        pelvis_pos + np.einsum("nij,j->ni", rot_wp, transform.translation_m),
        body_pos,
        atol=1e-12,
    )


def test_world_angular_velocity_rotates_the_body_rate(transform):
    # A pelvis yawed 90 deg: a body-frame rate along its own x is a world-frame rate along y.
    quat = mocap_frame.quat_wxyz_from_matrix(mocap_frame.about_z(np.pi / 2.0))
    out = mocap_frame.world_angular_velocity(quat[None, :], np.array([[1.0, 0.0, 0.0]]))
    np.testing.assert_allclose(out[0], [0.0, 1.0, 0.0], atol=1e-12)
    # Identity attitude: unchanged, which is why an unrotated gyro is only correct at identity.
    out = mocap_frame.world_angular_velocity(
        np.array([[1.0, 0.0, 0.0, 0.0]]), np.array([[0.1, -0.2, 0.3]])
    )
    np.testing.assert_allclose(out[0], [0.1, -0.2, 0.3], atol=1e-15)


def test_alignment_maps_the_floor_normal_to_z_and_preserves_the_height_exactly():
    plane = mocap_frame.load_floor_plane()
    rotation = mocap_frame.alignment_rotation(plane.normal)
    np.testing.assert_allclose(rotation @ plane.normal, [0.0, 0.0, 1.0], atol=1e-12)
    assert np.linalg.det(rotation) == pytest.approx(1.0, abs=1e-12)
    assert plane.tilt_from_vertical_deg() == pytest.approx(0.4224, abs=1e-4)
    axis, angle_deg = mocap_frame.alignment_axis_angle_deg(plane.normal)
    np.testing.assert_allclose(np.linalg.norm(axis), 1.0, atol=1e-12)
    assert angle_deg == pytest.approx(plane.tilt_from_vertical_deg(), abs=1e-9)

    # Two points 2 m apart along the tilted plane's own y: the rotated z must be the signed plane
    # height, not the raw world z, which is what an un-aligned seed would put on the ground.
    points = np.array([[0.0, 0.0, 0.0], [-0.0041, 2.2065, 0.65], [0.30, 1.10, 0.90]])
    reference = mocap_frame.plane_reference(plane, points[0])
    assert float(plane.normal @ reference) == pytest.approx(plane.offset_m, abs=1e-15)
    aligned = mocap_frame.aligned_positions(rotation, points, reference)
    np.testing.assert_allclose(
        aligned[:, 2], plane.height(points), atol=1e-12
    )
    # The same points differenced against the RAW first row (not projected onto the plane) leave
    # the plane offset behind: 7.6 mm here, which is why the reference is projected.
    unprojected = (points - points[0]) @ rotation.T
    assert abs(float(unprojected[1, 2] - plane.height(points)[1])) > 5e-3


def test_heading_option_keeps_the_imu_tilt_and_takes_the_mocap_heading(transform):
    plane = mocap_frame.load_floor_plane()
    rotation_align = mocap_frame.alignment_rotation(plane.normal)
    # An IMU attitude with a small tilt and a heading 70 deg away from the mocap body's.
    imu = mocap_frame.rpy_to_matrix((2.0, -3.0, 10.0))
    body = mocap_frame.rpy_to_matrix((1.0, 4.0, 80.0))
    _, pelvis_quat = mocap_frame.pelvis_pose_from_body(
        np.zeros((1, 3)), mocap_frame.quat_wxyz_from_matrix(body)[None, :], transform
    )
    rot_wp = mocap_frame.matrices_from_quat_wxyz(pelvis_quat)
    dpsi = mocap_frame.heading_difference(
        rotation_align, rot_wp, imu[None, :, :]
    )
    seeded, residual = mocap_frame.heading_aligned_rotations(
        rotation_align, rot_wp, imu[None, :, :], dpsi
    )
    # The heading lands on the mocap one, and the residual states how far off it is.
    assert abs(float(residual[0])) < np.radians(1.0)
    # Gravity, the two conventions, both stated as the norm of the difference:
    #   gravity = R_align (0,0,-1)  -> the composed attitude reproduces the IMU's own gravity
    #                                  EXACTLY (a rotation about +z leaves the down axis fixed);
    #   gravity = (0,0,-1) in the simulator frame -> the fitted floor's 0.42 deg tilt is rotated
    #                                  into the term, and the difference is |n_xy|.
    reference = np.array([0.0, 0.0, -1.0])
    imu_gravity = imu.T @ reference
    seeded_gravity = seeded[0].T @ (rotation_align @ reference)
    assert np.linalg.norm(seeded_gravity - imu_gravity) < 1e-12
    seeded_gravity_sim_z = seeded[0].T @ reference
    # The difference is the fitted plane's tilt (7.4e-3 here) to a few 1e-8: the yaw that is
    # added back is the heading of a TILTED composition, so it cancels the tilt of the floor
    # normal only to first order.
    assert np.linalg.norm(seeded_gravity_sim_z - imu_gravity) == pytest.approx(
        np.linalg.norm(plane.normal[:2]), rel=1e-4
    )


def test_stamp_velocity_differences_distinct_frames_and_guards_the_divisor():
    # A row repeated twice at the same stamp: the time step across the repeat is zero, and a
    # consecutive-row difference would divide by it.
    stamps = np.array([0, 20000, 20000, 40000, 60000, 60000, 80000], dtype=np.float64)
    velocity = np.array([0.5, -1.5, 2.0])
    pos = (stamps / 1e6)[:, None] * velocity[None, :]
    out, stats = mocap_frame.stamp_velocity(pos, stamps)
    np.testing.assert_allclose(out, np.tile(velocity, (7, 1)), atol=1e-12)
    assert stats["frames"] == 5
    assert stats["rows_sharing_a_stamp"] == 2
    assert stats["rows_whose_stamp_repeats_the_row_above"] == 2
    assert stats["usable"] is True
    # A frozen stamp for four rows cannot be differenced at all and is reported, not guessed.
    frozen = np.array([0, 20000, 20000, 20000, 20000, 40000], dtype=np.float64)
    flat = np.zeros((6, 3))
    out, stats = mocap_frame.stamp_velocity(flat, frozen)
    np.testing.assert_allclose(out, np.zeros((6, 3)))
    assert stats["frames"] == 3
    assert stats["rows_sharing_a_stamp"] == 3


def test_stamp_velocity_drops_an_unusable_frame_without_a_spike():
    stamps = np.array([0, 20000, 40000, 60000], dtype=np.float64)
    pos = np.array([[0.0, 0, 0], [0.02, 0, 0], [np.nan, 0, 0], [0.06, 0, 0]])
    out, stats = mocap_frame.stamp_velocity(pos, stamps, valid=np.array([1, 1, 0, 1], bool))
    # Rows 1 and 3 take one-sided differences across the unusable row; nothing gets a spike.
    np.testing.assert_allclose(
        out[[0, 1, 3]], np.tile([1.0, 0.0, 0.0], (3, 1)), atol=1e-9
    )
    np.testing.assert_allclose(out[2], np.zeros(3))
    assert stats["frames_that_took_a_one_sided_difference"] == 2
    assert stats["frames_with_no_usable_neighbour"] == 1


def test_quat_matrix_round_trip_is_exact_for_a_rotated_frame():
    rng = np.random.default_rng(3)
    for _ in range(32):
        quat = rng.normal(size=4)
        quat /= np.linalg.norm(quat)
        rotation = mocap_frame.matrices_from_quat_wxyz(quat)
        back = mocap_frame.quat_wxyz_from_matrix(rotation)
        np.testing.assert_allclose(
            mocap_frame.matrices_from_quat_wxyz(back), rotation, atol=1e-12
        )
