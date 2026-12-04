"""Tests for the tennis shadow-ball core: no ROS, no MuJoCo, no simulator.

Run from the repository root with any interpreter that has numpy and pytest:

    /home/agiuser/projects/mjlab/.venv/bin/python -m pytest \
        tools/tennis_shadow/tests/test_tennis_shadow.py -q

The frame-chain tests reimplement the controller's camera chain from the constants in
``x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/tennis_frame.h``
with plain rotation matrices, so they check this module's quaternion code against an
independent implementation of the same physics, not against itself.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import shadow_core as core  # noqa: E402

# ---------------------------------------------------------------- controller constants -----
#
# Copied from tennis_frame.h (kCameraMount*, kClamp*, kRacket*, kFaceSiteXyzM).  These are the
# values the controller composes; the test must not import them from the module under test,
# or a wrong constant in shadow_core.py would pass silently.
CLAMP_XYZ = np.array([-0.0143531, -0.0252336, -0.0375])
CLAMP_QUAT_WXYZ = np.array([0.0, 0.707107, 0.707107, 0.0])
RACKET_XYZ = np.array([0.0252336, -0.0756469, 0.05])
RACKET_QUAT_WXYZ = np.array([0.5, -0.5, -0.5, 0.5])
FACE_SITE_XYZ = np.array([0.515, 0.0, 0.0015])


def _rot_x(angle: float) -> np.ndarray:
    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, math.cos(angle), -math.sin(angle)],
            [0.0, math.sin(angle), math.cos(angle)],
        ]
    )


def _rot_y(angle: float) -> np.ndarray:
    return np.array(
        [
            [math.cos(angle), 0.0, math.sin(angle)],
            [0.0, 1.0, 0.0],
            [-math.sin(angle), 0.0, math.cos(angle)],
        ]
    )


def _rot_z(angle: float) -> np.ndarray:
    return np.array(
        [
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )


def _quat_to_matrix(quaternion) -> np.ndarray:
    """Independent wxyz -> matrix conversion for the controller reimplementation."""
    w, x, y, z = np.asarray(quaternion, dtype=float) / np.linalg.norm(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


# ---------------------------------------------------------------- delay buffer -------------

def test_sample_ring_serves_a_lag_that_moves_backward():
    """The latency is drawn per acquisition, so a later read can ask for an OLDER sample.

    A destructive delay line cannot do this: the frame the second draw asks for is one the
    first draw already discarded.  The ring must keep it.
    """
    ring = core.SampleRing(capacity=64)
    for index in range(40):
        assert ring.push(index * 5_000_000, index) is True     # 200 Hz capture

    # 140 ms back, then 40 ms back: the second target is NEWER, the third older again.
    assert ring.nearest(195_000_000 - 140_000_000) == (55_000_000, 11)
    assert ring.nearest(195_000_000 - 40_000_000) == (155_000_000, 31)
    assert ring.nearest(195_000_000 - 140_000_000) == (55_000_000, 11)
    assert len(ring) == 40          # nothing was discarded by the reads


def test_sample_ring_refuses_a_target_it_cannot_serve():
    """A ring shorter than the drawn latency must be silent, not answer with its edge."""
    ring = core.SampleRing(capacity=8)
    assert ring.nearest(0) is None
    ring.push(10_000_000, "a")
    assert ring.nearest(5_000_000) is None          # older than everything held
    assert ring.nearest(10_000_000) == (10_000_000, "a")
    assert ring.nearest(11_000_000) is None         # newer than the newest: impossible, refused
    assert ring.nearest(20_000_000) is None


def test_sample_ring_tie_keeps_the_older_sample():
    ring = core.SampleRing(capacity=8)
    for index in range(3):
        ring.push(index * 10_000_000, index)
    assert ring.nearest(15_000_000) == (10_000_000, 1)


def test_sample_ring_refuses_out_of_order_and_bounds_itself():
    ring = core.SampleRing(capacity=4)
    assert ring.push(20_000_000, "new") is True
    assert ring.push(10_000_000, "old") is False
    assert ring.push(20_000_000, "duplicate") is False
    assert len(ring) == 1
    for index in range(100):
        ring.push(1_000_000_000 + index * 1_000_000, index)
        assert len(ring) <= 4
    # Pruning is the owner's job, and it only removes what is older than the limit.
    ring.prune_before(1_000_000_000 + 97 * 1_000_000)
    assert len(ring) == 3
    assert ring.oldest_ns == 1_000_000_000 + 97 * 1_000_000
    assert ring.newest_ns == 1_000_000_000 + 99 * 1_000_000


def test_sample_ring_rejects_empty_capacity():
    with pytest.raises(ValueError):
        core.SampleRing(capacity=0)


def test_noise_seed_is_reproducible():
    first = core.PlateUniformNoise((0.005, 0.005, 0.008), seed=7)
    second = core.PlateUniformNoise((0.005, 0.005, 0.008), seed=7)
    other = core.PlateUniformNoise((0.005, 0.005, 0.008), seed=8)

    first_draws = np.array([first.sample() for _ in range(5)])
    second_draws = np.array([second.sample() for _ in range(5)])
    other_draws = np.array([other.sample() for _ in range(5)])

    np.testing.assert_array_equal(first_draws, second_draws)
    assert not np.array_equal(first_draws, other_draws)


def test_uniform_plate_noise_bounds_and_axis_assignment():
    # BALL_POSITION_NOISE_M: half-widths in the plate frame, x along the shaft, y across it,
    # z along the normal.  The normal axis is the wide one (8 mm against 5 mm).
    half_widths = np.array([0.005, 0.005, 0.008])
    noise = core.PlateUniformNoise(half_widths, seed=3)
    draws = np.array([noise.sample() for _ in range(100_000)])

    # Every draw is inside the symmetric bounds of its own axis.
    assert np.all(draws <= half_widths)
    assert np.all(draws >= -half_widths)
    # The support reaches the bounds, so the axis order is not hidden by a wider draw.
    observed_max = np.max(np.abs(draws), axis=0)
    assert np.all(observed_max > 0.99 * half_widths)
    assert observed_max[2] > 1.5 * observed_max[0]
    # A symmetric uniform half-width m has standard deviation m/sqrt(3).  This fails if the
    # 8 mm normal half-width is assigned to x or y instead of the plate normal z.
    np.testing.assert_allclose(
        draws.std(axis=0), half_widths / math.sqrt(3.0), rtol=0.02, atol=0.0
    )


def test_uniform_plate_noise_zero_half_width_is_silent():
    silent = core.PlateUniformNoise((0.0, 0.0, 0.0), seed=3)
    np.testing.assert_array_equal(silent.sample(), np.zeros(3))


def test_noise_rejects_negative_half_width():
    with pytest.raises(ValueError):
        core.PlateUniformNoise((0.005, -0.001, 0.008), seed=0)


# ---------------------------------------------------------------- quaternion basics --------

def test_urdf_rpy_is_rz_ry_rx():
    roll, pitch, yaw = 0.3, -0.4, 0.7
    expected = _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)
    np.testing.assert_allclose(
        core.quat_to_matrix(core.urdf_rpy_to_quat(roll, pitch, yaw)), expected, atol=1e-12
    )


def test_quat_from_matrix_round_trips():
    rng = np.random.default_rng(11)
    for _ in range(20):
        quaternion = core.quat_normalize(rng.normal(size=4))
        recovered = core.quat_from_matrix(core.quat_to_matrix(quaternion))
        # A quaternion and its negative are the same rotation.
        assert abs(abs(float(np.dot(quaternion, recovered))) - 1.0) < 1e-10


# ---------------------------------------------------------------- frame chain --------------

def test_identity_camera_pose_leaves_the_point_unchanged():
    camera = core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
    point = np.array([1.0, 2.0, 3.0])
    np.testing.assert_allclose(core.ball_camera_point(point, camera), point, atol=0.0)


def test_ninety_degree_yaw_camera_pose():
    # Camera axes yawed +90 deg about world z: p_cam = Rz(90)^T p.
    camera = core.RigidPose(np.zeros(3), core.urdf_rpy_to_quat(0.0, 0.0, math.pi / 2.0))
    np.testing.assert_allclose(
        core.ball_camera_point(np.array([1.0, 2.0, 3.0]), camera),
        np.array([2.0, -1.0, 3.0]),
        atol=1e-12,
    )


def test_controller_mount_gives_an_optical_frame():
    # With an identity head pose, the camera basis in the head frame must be the ROS optical
    # frame: +x right (head -y), +y down (head -z), +z forward (head +x).
    camera = core.camera_pose_in_pelvis(
        core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
    )
    rotation = core.quat_to_matrix(camera.orientation_wxyz)
    np.testing.assert_allclose(rotation @ np.array([1.0, 0, 0]), [0, -1, 0], atol=5e-3)
    np.testing.assert_allclose(rotation @ np.array([0, 1.0, 0]), [0, 0, -1], atol=5e-3)
    np.testing.assert_allclose(rotation @ np.array([0, 0, 1.0]), [1, 0, 0], atol=5e-3)
    np.testing.assert_allclose(camera.position, core.CONTROLLER_CAMERA_MOUNT_XYZ, atol=0.0)


def test_head_pitch_camera_point_matches_hand_computation():
    # Head pitch +0.3 rad, mount at (0.02, 0, 0.40) in the pelvis frame.
    head = core.RigidPose(np.array([0.02, 0.0, 0.40]), core.urdf_rpy_to_quat(0.0, 0.3, 0.0))
    camera = core.camera_pose_in_pelvis(head)
    point = np.array([0.4, -0.2, 0.9])

    # Hand computation with plain matrices, independent of this module's quaternions.
    mount_rotation = _rot_z(-1.574) @ _rot_y(0.0) @ _rot_x(-1.5708)
    head_rotation = _rot_y(0.3)
    camera_rotation = head_rotation @ mount_rotation
    camera_position = np.array([0.02, 0.0, 0.40]) + head_rotation @ np.array(
        [0.067995, 0.029784, 0.05]
    )
    expected = camera_rotation.T @ (point - camera_position)

    np.testing.assert_allclose(camera.position, camera_position, atol=1e-12)
    np.testing.assert_allclose(
        core.ball_camera_point(point, camera), expected, atol=1e-12
    )
    # The same vector, to 1e-9, as computed once by hand and pinned here.
    np.testing.assert_allclose(
        core.ball_camera_point(point, camera),
        [0.229311010, -0.539966473, 0.148006169],
        atol=1e-9,
    )


def _controller_racket_pose(wrist_rotation: np.ndarray, wrist_position: np.ndarray):
    """The controller's wrist -> clamp -> tennis_racket chain, in plain matrices."""
    clamp_rotation = wrist_rotation @ _quat_to_matrix(CLAMP_QUAT_WXYZ)
    racket_position = wrist_position + wrist_rotation @ CLAMP_XYZ + clamp_rotation @ RACKET_XYZ
    racket_rotation = clamp_rotation @ _quat_to_matrix(RACKET_QUAT_WXYZ)
    return racket_position, racket_rotation


def test_controller_inverse_chain_recovers_the_world_point():
    # A world pose, a measured head pitch, a measured wrist, and a ball somewhere in front of
    # the robot.  Everything the controller needs to go camera -> plate is here.
    pelvis_position = np.array([0.12, -0.05, 0.70])
    pelvis_rotation = _rot_z(0.35)

    head_position = np.array([0.02, 0.0, 0.40])
    head_rotation = _rot_y(0.3)

    wrist_position = np.array([0.18, -0.30, 0.15])
    wrist_rotation = _rot_z(0.4) @ _rot_y(-0.2) @ _rot_x(0.1)

    ball_in_pelvis = np.array([0.5, -0.35, 0.9])
    ball_in_world = pelvis_position + pelvis_rotation @ ball_in_pelvis

    # The node's half: pelvis point -> camera point.
    camera_in_pelvis = core.camera_pose_in_pelvis(
        core.RigidPose(head_position, core.quat_from_matrix(head_rotation))
    )
    camera_point = core.ball_camera_point(ball_in_pelvis, camera_in_pelvis)

    # The controller's half, reimplemented here from the same constants:
    # `camera_point_to_pelvis`, then `pelvis_point_to_plate` at the identity pelvis orientation.
    mount_rotation = _rot_z(-1.574) @ _rot_y(0.0) @ _rot_x(-1.5708)
    camera_rotation = head_rotation @ mount_rotation
    camera_position = head_position + head_rotation @ np.array(
        [0.067995, 0.029784, 0.05]
    )
    ball_recovered_in_pelvis = camera_position + camera_rotation @ camera_point
    np.testing.assert_allclose(ball_recovered_in_pelvis, ball_in_pelvis, atol=1e-12)

    racket_position, racket_rotation = _controller_racket_pose(wrist_rotation, wrist_position)
    plate_point = racket_rotation.T @ (ball_recovered_in_pelvis - racket_position) - FACE_SITE_XYZ

    # The node's own plate formula (debug truth) must agree with the controller's arithmetic.
    node_racket = core.RigidPose(racket_position, core.quat_from_matrix(racket_rotation))
    np.testing.assert_allclose(
        core.ball_plate_point(ball_in_pelvis, node_racket, FACE_SITE_XYZ),
        plate_point,
        atol=1e-12,
    )

    # Invert the plate transform and recover the pelvis point, then the world point: this is the
    # composition the node promises, in the direction the controller consumes it.
    pelvis_recovered = racket_position + racket_rotation @ (plate_point + FACE_SITE_XYZ)
    np.testing.assert_allclose(pelvis_recovered, ball_in_pelvis, atol=1e-12)
    world_recovered = pelvis_position + pelvis_rotation @ pelvis_recovered
    np.testing.assert_allclose(world_recovered, ball_in_world, atol=1e-12)


def test_plate_to_camera_rotation_maps_plate_axes():
    camera = core.RigidPose(
        np.zeros(3), core.urdf_rpy_to_quat(0.0, 0.0, math.pi / 2.0)
    )
    plate = core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
    rotation = core.plate_to_camera_rotation(camera, plate)
    # Camera yawed +90 deg: the plate normal is unchanged, the shaft rotates into -y.
    np.testing.assert_allclose(rotation @ [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(rotation @ [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], atol=1e-12)


def test_mount_bias_is_measured_against_training():
    delta_mm, norm_mm, angle_deg = core.mount_bias(
        core.CONTROLLER_CAMERA_MOUNT_XYZ, core.CONTROLLER_CAMERA_MOUNT_RPY
    )
    np.testing.assert_allclose(delta_mm, [17.415, -0.346, 17.496], atol=1e-12)
    assert norm_mm == pytest.approx(24.688295951725795, abs=1e-9)
    assert angle_deg == pytest.approx(1.237562368691211, abs=1e-9)

    # A mount equal to training's has zero bias.
    delta_mm, norm_mm, angle_deg = core.mount_bias(
        core.TRAINING_CAMERA_MOUNT_XYZ, core.TRAINING_CAMERA_MOUNT_RPY
    )
    np.testing.assert_array_equal(delta_mm, np.zeros(3))
    assert norm_mm == 0.0
    assert angle_deg == pytest.approx(0.0, abs=1e-12)


# ---------------------------------------------------------------- stream schedule -----------

TRAINING_RATE_HZ = (15.0, 15.0)
TRAINING_LATENCY_S = (0.040, 0.140)
TRAINING_STALL_PROB = 0.1
TRAINING_STALL_S = (0.100, 0.200)


def _training_schedule(seed=0):
    return core.StreamSchedule(
        TRAINING_RATE_HZ, TRAINING_LATENCY_S, TRAINING_STALL_PROB, TRAINING_STALL_S, seed
    )


def test_stream_schedule_draws_the_training_condition():
    """Every draw must land in the training bounds, and the stall rate must be the configured one."""
    schedule = _training_schedule(seed=3)
    latencies, gaps = [], []
    for _ in range(4000):
        latency_s, gap_s = schedule.acquisition()
        latencies.append(latency_s)
        gaps.append(gap_s)

    period_s = 1.0 / TRAINING_RATE_HZ[0]
    assert min(latencies) >= TRAINING_LATENCY_S[0]
    assert max(latencies) <= TRAINING_LATENCY_S[1]
    # A gap is either one interval or one interval plus a stall.
    extended = [gap for gap in gaps if gap > period_s + 1e-9]
    plain = [gap for gap in gaps if gap <= period_s + 1e-9]
    assert len(extended) + len(plain) == len(gaps)
    assert all(abs(gap - period_s) < 1e-9 for gap in plain)
    assert all(period_s + TRAINING_STALL_S[0] - 1e-9 <= gap
               <= period_s + TRAINING_STALL_S[1] + 1e-9 for gap in extended)
    # 4000 draws: a 10 % rate is 400, and the binomial sd is about 19.
    assert 330 <= len(extended) <= 470


def test_stream_schedule_zero_stall_draws_no_stall_and_stays_reproducible():
    first = core.StreamSchedule((15.0, 15.0), (0.040, 0.140), 0.0, (0.1, 0.2), seed=11)
    second = core.StreamSchedule((15.0, 15.0), (0.040, 0.140), 0.0, (0.1, 0.2), seed=11)
    for _ in range(50):
        assert first.acquisition() == second.acquisition()
    schedule = core.StreamSchedule((15.0, 15.0), (0.040, 0.140), 0.0, (0.1, 0.2), seed=11)
    assert all(abs(schedule.gap_s() - 1 / 15.0) < 1e-12 for _ in range(200))


def test_stream_schedule_is_reproducible_frame_for_frame():
    a = _training_schedule(seed=7)
    b = _training_schedule(seed=7)
    c = _training_schedule(seed=8)
    sequence_a = [a.acquisition() for _ in range(20)]
    assert sequence_a == [b.acquisition() for _ in range(20)]
    assert sequence_a != [c.acquisition() for _ in range(20)]


def test_stream_schedule_matches_the_two_robots_of_one_seed_draw_order():
    """Latency is drawn for the sample being emitted; the gap is drawn after it."""
    schedule = core.StreamSchedule((15.0, 15.0), (0.040, 0.140), 0.0, (0.1, 0.2), seed=5)
    probe = np.random.default_rng(5)
    for _ in range(10):
        latency_s, _ = schedule.acquisition()
        assert latency_s == float(probe.uniform(0.040, 0.140))
        assert probe.uniform(15.0, 15.0)                  # the rate draw
        # stall_prob is 0, so no stall number was drawn


@pytest.mark.parametrize("rate, latency, stall, probability", [
    ((0.0, 0.0), (0.04, 0.14), (0.1, 0.2), 0.1),     # rate must be positive
    ((15.0, 15.0), (0.14, 0.04), (0.1, 0.2), 0.1),   # latency bounds reversed
    ((15.0, 15.0), (0.04, 0.14), (-0.1, 0.2), 0.1),  # negative stall
    ((15.0, 15.0), (0.04, 0.14), (0.1, 0.2), 1.5),   # probability outside [0, 1]
])
def test_stream_schedule_rejects_bad_bounds(rate, latency, stall, probability):
    with pytest.raises(ValueError):
        core.StreamSchedule(rate, latency, probability, stall, seed=0)


def test_bounds_pair_accepts_one_number_or_two():
    assert core.bounds_pair([15.0], "rate_hz") == (15.0, 15.0)
    assert core.bounds_pair((40.0, 140.0), "latency_ms") == (40.0, 140.0)
    assert core.bounds_pair(0.0, "stall_prob") == (0.0, 0.0)
    for bad in ([1.0, 2.0, 3.0], (-1.0, 2.0), (2.0, 1.0), float("nan")):
        with pytest.raises(ValueError):
            core.bounds_pair(bad, "x")


def test_maybe_emit_serves_the_drawn_latency_then_schedules_the_gap():
    """The node's own loop: capture every 5 ms, emit on the schedule, never fresher than drawn.

    This is the joint between `SampleRing` and `StreamSchedule`, and it is where a fixed-grid
    implementation would silently turn a latency range into one number.
    """
    import tennis_shadow_node as node_module

    node = object.__new__(node_module.ShadowBallNode)
    node._schedule = core.StreamSchedule((15.0, 15.0), (0.040, 0.140), 0.0, (0.1, 0.2), seed=0)
    node._max_latency_ns = 140_000_000
    node._ring = core.SampleRing(capacity=64)
    node._next_due_s = 0.0
    node._pending_latency_s = None
    node._pending_gap_s = None
    node._last_published_wall_ns = None
    node._out_of_order_window = 0
    emitted = []
    node._emit = lambda wall_ns, *rest: emitted.append(wall_ns)

    # 2 s of a 200 Hz capture, with a wall clock that advances in step.
    start_wall_ns = 1_700_000_000_000_000_000
    for tick in range(400):
        now_ns = 5_000_000 * tick
        node._ring.push(now_ns, (start_wall_ns + now_ns, None, None, None, 0.0))
        node._ring.prune_before(now_ns - node._max_latency_ns - 100_000_000)
        node._maybe_emit(now_ns)

    # 15 Hz over 2 s, minus the startup latency and minus the frames served out of order.
    assert 24 <= len(emitted) <= 28
    # The first emission carries the capture at t = 0: the ring had to grow a full latency first.
    assert emitted[0] == start_wall_ns
    # A jittered latency can return a frame OLDER than the one just published.  The controller
    # refuses such a stamp, so the publisher skips it instead of publishing a stamp it knows
    # would be refused.  Training instead keeps the three largest capture steps.
    assert node._out_of_order_window >= 1
    assert len(emitted) + node._out_of_order_window >= 27
    assert all(later > earlier for earlier, later in zip(emitted, emitted[1:]))


# ---------------------------------------------------------------- stamps --------------------

def test_stamp_split_is_valid():
    stamp_ns = 1_700_000_123_456_789_123
    sec, nanosec = core.stamp_sec_nanosec(stamp_ns)
    assert sec == 1_700_000_123
    assert nanosec == 456_789_123


def test_ball_state_packet_layout_matches_the_shim_header(tmp_path):
    # The publisher must agree with shim/include/x2_ball_state.h byte for byte: a drifted offset
    # would publish the pelvis position as if it were the ball.  Pack a packet by hand and read it
    # back through the reader the node uses.
    import struct

    import tennis_shadow_node as node_module

    packet_values = dict(
        step=12345,
        wall_ns=1_700_000_000_123_456_789,
        time=12.345,
        valid=0xF,
        ball=(0.5, -0.02, 1.48),
        pelvis_pos=(0.1, 0.2, 0.65),
        pelvis_quat=(0.999, 0.001, -0.02, -0.01),
        head_pos=(0.0, -0.01, 1.19),
        head_quat=(1.0, 0.0, 0.0, 0.0),
        racket_pos=(-0.12, -0.17, 0.70),
        racket_quat=(0.7, 0.7, 0.0, 0.0),
    )
    raw = struct.pack(
        node_module._BALL_STATE_FORMAT,
        0,
        packet_values["step"],
        packet_values["wall_ns"],
        packet_values["time"],
        node_module._BALL_STATE_MAGIC,
        packet_values["valid"],
        *packet_values["ball"],
        *packet_values["pelvis_pos"],
        *packet_values["pelvis_quat"],
        *packet_values["head_pos"],
        *packet_values["head_quat"],
        *packet_values["racket_pos"],
        *packet_values["racket_quat"],
    )
    assert len(raw) == node_module._BALL_STATE_SIZE
    # A packet the C compiler would emit for shim/include/x2_ball_state.h is 232 bytes.
    assert node_module._BALL_STATE_SIZE == 232

    path = tmp_path / "ball_state.bin"
    path.write_bytes(raw)
    packet = node_module.read_once(str(path))
    assert packet is not None
    assert packet.step == packet_values["step"]
    assert packet.wall_ns == packet_values["wall_ns"]
    assert packet.valid == packet_values["valid"]
    assert np.allclose(packet.ball, packet_values["ball"])
    assert np.allclose(packet.pelvis.position, packet_values["pelvis_pos"])
    assert np.allclose(packet.pelvis.orientation_wxyz, packet_values["pelvis_quat"])
    assert np.allclose(packet.racket.position, packet_values["racket_pos"])
    assert np.allclose(packet.racket.orientation_wxyz, packet_values["racket_quat"])


def test_ball_state_reader_rejects_a_file_that_is_not_a_packet(tmp_path):
    # A path that is not the simulator's packet must fail with an actionable message rather than a
    # bare ValueError from mmap.
    import pytest

    import tennis_shadow_node as node_module

    path = tmp_path / "short.bin"
    path.write_bytes(b"not a packet")
    with pytest.raises(RuntimeError, match="X2BallState packet is 232"):
        node_module.BallStateReader(str(path))


# ------------------------------------------------- motion-scaled lateral noise ----------------

def test_motion_lateral_sigma_is_linear_and_zero_when_still():
    """The measured relation is linear through the origin: extra sigma = gain * speed."""
    assert core.motion_sigma(0.0, 0.12) == 0.0
    assert math.isclose(core.motion_sigma(0.5, 0.12), 0.060, rel_tol=1e-12)
    # 0.42 m/s was the peak camera speed measured on `.234` in the a+t window.
    assert math.isclose(core.motion_sigma(0.42, 0.12), 0.0504, rel_tol=1e-12)
    # Doubling the gain is the 2026-11-08 magnitude change: 100 mm sigma at 0.42 m/s.
    assert math.isclose(core.motion_sigma(0.42, 0.24), 0.1008, rel_tol=1e-12)


def test_motion_lateral_sigma_refuses_negative_inputs():
    for speed, gain in ((-0.1, 0.12), (0.1, -0.12)):
        with pytest.raises(ValueError):
            core.motion_sigma(speed, gain)


def test_motion_noise_is_zero_when_the_camera_is_still():
    """A still camera must add nothing: the static floor belongs to the plate noise."""
    noise = core.MotionNoise(0.24, 0.15, 0.24, 0.15, seed=11)
    assert np.array_equal(noise.sample(0.0), np.zeros(3))
    assert noise.last_sigma_lateral_m == 0.0 and noise.last_sigma_depth_m == 0.0


def test_motion_noise_scales_with_speed_and_respects_the_cap():
    noise = core.MotionNoise(0.24, 0.15, 0.24, 0.15, seed=12)
    slow = np.array([noise.sample(0.05) for _ in range(400)])
    fast = np.array([noise.sample(0.40) for _ in range(400)])
    # 0.05 m/s -> 12 mm, 0.40 m/s -> 96 mm sigma, on all three axes now.
    assert slow.std() < fast.std() / 4.0
    for axis in range(3):
        assert 0.007 < slow[:, axis].std() < 0.017
        assert 0.070 < fast[:, axis].std() < 0.115
    # 0.24 m/(m/s) x 1.0 m/s = 240 mm saturates at the 150 mm cap.
    noise.sample(2.0)
    assert math.isclose(noise.last_sigma_lateral_m, 0.15, rel_tol=1e-12)
    assert math.isclose(noise.last_sigma_depth_m, 0.15, rel_tol=1e-12)


def test_motion_noise_seed_is_reproducible():
    a = core.MotionNoise(0.24, 0.15, 0.24, 0.15, seed=21)
    b = core.MotionNoise(0.24, 0.15, 0.24, 0.15, seed=21)
    assert np.array_equal(np.array([a.sample(0.3) for _ in range(20)]),
                          np.array([b.sample(0.3) for _ in range(20)]))


def test_camera_speed_comes_from_the_published_poses():
    """The speed that scales the noise is the camera's own world motion, not the pelvis's."""
    import tennis_shadow_node as node_module

    class Args:
        pass

    # Two packets 20 ms apart, pelvis translates 20 mm: the camera moves 1 m/s.
    def packet(x, wall_ns):
        pelvis = core.RigidPose(np.array([x, 0.0, 0.9]), np.array([1.0, 0.0, 0.0, 0.0]))
        head = core.RigidPose(np.array([0.0, 0.0, 0.4]), np.array([1.0, 0.0, 0.0, 0.0]))
        return node_module.SimBall(1, wall_ns, 0.0, np.zeros(3), pelvis, head,
                                   core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])), 1)

    stub = object.__new__(node_module.ShadowBallNode)
    stub._mount_xyz = np.array([0.067995, 0.029784, 0.0])
    stub._mount_rpy = np.array([-math.pi / 2, 0.0, 0.0])
    stub._last_camera = None
    stub._speed_sum = 0.0
    stub._speed_max = 0.0
    assert stub._camera_speed(packet(0.0, 0)) == 0.0        # first packet: no history
    speed = stub._camera_speed(packet(0.020, 20_000_000))
    assert math.isclose(speed, 1.0, rel_tol=1e-6)


def _publish_stub(gain, cap_mm=150.0, seed=0, depth_gain=0.0, bias_mm=(0.0, 0.0, 0.0)):
    """A node with only what `_emit` touches, so the motion term can be exercised."""
    import tennis_shadow_node as node_module

    stub = object.__new__(node_module.ShadowBallNode)
    stub._noise = core.PlateUniformNoise(np.zeros(3), seed)     # isolate the motion term
    stub._motion = core.MotionNoise(gain, cap_mm * 1e-3, depth_gain, cap_mm * 1e-3, seed + 2)
    stub._bias_m = np.asarray(bias_mm, dtype=float) * 1e-3
    stub._age_sum_ms = 0.0
    stub._age_min_ms = float("inf")
    stub._age_max_ms = 0.0
    stub._age_count = 0
    stub._nonfinite_window = 0
    stub._no_estimate_window = 0
    stub._published_total = 0
    stub._published_window = 0
    stub._motion_frames = 0
    stub._speed_sum = 0.0
    stub._speed_max = 0.0
    stub._truth_publisher = None
    stub._frame_id = core.TRUTH_FRAME_ID
    published = []

    class Publisher:
        def publish(self, message):
            published.append(np.array([message.point.x, message.point.y, message.point.z]))

    stub._publisher = Publisher()
    stub._message = lambda point, stamp_ns, frame_id: type(
        "M", (), {"point": type("P", (), {"x": point[0], "y": point[1], "z": point[2]})()}
    )()
    return stub, published


def _publish_once(stub, speed, point=(0.0, 0.0, 0.500)):
    """One emission: the capture instant, the camera point, no plate point, no rotation."""
    stub._emit(1_000_000_000, np.asarray(point, float), None, None, speed)


def test_publish_applies_no_motion_noise_to_a_still_camera():
    stub, published = _publish_stub(0.24)
    for _ in range(20):
        _publish_once(stub, 0.0)
    assert np.allclose(np.array(published), np.array([0.0, 0.0, 0.5]))
    assert stub._motion_frames == 0


def test_publish_adds_the_measured_bias_in_the_camera_frame_only():
    """The systematic term is a camera-frame ADD after the noise, and never on the truth topic.

    Source of the numbers, tennis window n=1,056 of
    /home/agiuser/data/robot162_runs/rec_20261123T204622/analysis/REPORT.md: ESS minus matched
    marker, camera optical frame mean +33/+28/+10 mm (x right, y down, z forward).  The truth
    topic carries the same sample with no measurement error, so it must stay unshifted.
    """
    stub, published = _publish_stub(0.0, bias_mm=(33.0, 28.0, 10.0))
    truth = []

    class TruthPublisher:
        def publish(self, message):
            truth.append(np.array([message.point.x, message.point.y, message.point.z]))

    stub._truth_publisher = TruthPublisher()
    point = np.array([0.200, -0.100, 0.500])
    plate_point = np.array([0.010, -0.020, 0.100])
    # A plate->camera rotation must NOT rotate a camera-frame bias: the term is stated in the
    # axes of the topic, so it is added after the rotation and not before it.
    plate_to_camera = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    stub._emit(1_000_000_000, point, plate_point, plate_to_camera, 0.0)

    np.testing.assert_allclose(published[0] - point, [0.033, 0.028, 0.010], atol=1e-12)
    np.testing.assert_array_equal(truth[0], plate_point)


def test_publish_adds_lateral_noise_that_grows_with_speed():
    slow_stub, slow = _publish_stub(0.24, seed=3)
    fast_stub, fast = _publish_stub(0.24, seed=3)
    for _ in range(30):
        _publish_once(slow_stub, 0.05)
        _publish_once(fast_stub, 0.40)
    slow = np.array(slow); fast = np.array(fast)
    # With no depth gain, camera z is depth and must stay untouched.
    assert np.allclose(slow[:, 2], 0.5) and np.allclose(fast[:, 2], 0.5)
    assert 0.004 < slow[:, :2].std() < 0.018      # 12 mm sigma
    assert 0.050 < fast[:, :2].std() < 0.130      # 96 mm sigma
    assert fast_stub._motion_frames == 30 and slow_stub._motion_frames == 30
    assert math.isclose(fast_stub._speed_max, 0.40)


def test_publish_can_also_move_the_depth():
    """The robot's >100 mm error was fore-aft, i.e. depth, so depth has its own gain."""
    stub, published = _publish_stub(0.24, seed=5, depth_gain=0.24)
    for _ in range(40):
        _publish_once(stub, 0.40)
    published = np.array(published)
    assert 0.050 < published[:, 2].std() < 0.130   # 96 mm sigma around 0.5 m
    assert published[:, 2].mean() > 0.45


# ------------------------------------------------------- fixed ball (perfect input)

def test_fixed_ball_camera_mode_is_constant_and_pose_independent():
    """A camera-frame constant is the whole point: no pose, no time, no motion can move it."""
    import shadow_core as core

    point = [0.1677, -0.3754, 0.3819]
    level = core.RigidPose((0.0, 0.0, 0.6), (1.0, 0.0, 0.0, 0.0))
    turned = core.RigidPose((0.3, -0.2, 0.5), (0.9239, 0.0, 0.0, 0.3827))
    for camera in (level, turned):
        got = core.fixed_ball_camera_point("camera", camera, (1, 0, 0, 0), [0, 0, 0],
                                          point_cam=point)
        assert got == pytest.approx(point)


def test_fixed_ball_pelvis_mode_is_constant_in_the_pelvis_frame():
    import shadow_core as core

    target = [0.5031, -0.0045, 0.9502]
    camera = core.RigidPose((0.077, 0.048, 0.599), (0.9686, -0.0064, 0.0178, -0.2742))
    got = core.fixed_ball_camera_point("pelvis", camera, (1, 0, 0, 0), target)
    assert got == pytest.approx(core.ball_camera_point(target, camera))


def test_fixed_ball_world_mode_is_fixed_in_the_room_not_the_body():
    """The defect the hardware run showed: an unlatch makes the ball turn with the robot."""
    import shadow_core as core

    target = np.array([0.5031, -0.0045, 0.9502])
    camera = core.RigidPose((0.077, 0.048, 0.599), (0.9686, -0.0064, 0.0178, -0.2742))
    yaw0 = core.urdf_rpy_to_quat(0.0, 0.0, math.radians(25.3))
    yaw1 = core.urdf_rpy_to_quat(0.0, 0.0, math.radians(9.5))
    # `ref_quat` IS the room frame, so the ball sits at R_ref * target there: a robot that starts
    # turned gets a ball above its own plate, not above the world's x axis
    room_target = core.quat_to_matrix(yaw0) @ target
    for quat in (yaw0, yaw1):
        point = core.fixed_ball_camera_point("world", camera, quat, target, ref_quat=yaw0)
        in_pelvis = core.point_to_parent(camera, point)
        in_room = core.quat_to_matrix(quat) @ in_pelvis
        assert in_room == pytest.approx(room_target, abs=1e-9)
    # and the room point is NOT the pelvis point once the body has turned, which is the whole
    # difference between the two modes
    point = core.fixed_ball_camera_point("world", camera, yaw1, target, ref_quat=yaw0)
    assert np.linalg.norm(core.point_to_parent(camera, point) - target) > 0.1


def _resolved(argv):
    """Parse, merge (no config file here), then validate - the order main() uses."""
    import tennis_shadow_node

    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(argv)
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, explicit)
    return args


def test_fixed_ball_refuses_to_mix_with_noise():
    """A perfect input with half a noise model applied is worse than refusing the launch."""
    args = _resolved(["--fixed-ball", "world"])
    # Declaring the mode alone is not a contradiction: the model is forced off, and stated so.
    assert args.noise_mm == (0.0, 0.0, 0.0)
    assert args.bias_mm == (0.0, 0.0, 0.0)
    assert args.stall_prob == 0.0
    assert args.motion_noise_gain == 0.0
    assert args.motion_depth_noise_gain == 0.0
    for noisy in (["--noise-mm", "5", "5", "8"], ["--stall-prob", "0.02"],
                  ["--motion-noise-gain", "0.24"], ["--motion-depth-noise-gain", "0.24"],
                  ["--bias-mm", "33", "28", "10"]):
        with pytest.raises(SystemExit):
            _resolved(["--fixed-ball", "world"] + noisy)


def test_capture_rate_must_exceed_the_publish_rate():
    """Below the publish rate, a drawn latency is quantised to the publish period: refuse it."""
    with pytest.raises(SystemExit):
        _resolved(["--capture-hz", "10"])
    args = _resolved(["--capture-hz", "50", "--rate-hz", "15"])
    assert args.capture_hz == 50.0 and args.rate_hz == (15.0, 15.0)


def test_fixed_ball_defaults_to_no_fixed_mode():
    args = _resolved([])
    assert args.fixed_ball == "none"
    assert args.fixed_geometry.endswith("fake_ball.json")


def test_bias_defaults_to_zero_and_is_taken_from_the_config_file(tmp_path):
    """`bias_mm` is a systematic offset in the camera optical frame, not a noise width."""
    import tennis_shadow_node

    assert _resolved([]).bias_mm == (0.0, 0.0, 0.0)
    # Either sign is meaningful: the measured offset points along +x/+y/+z here, not by rule.
    assert tuple(_resolved(["--bias-mm", "-5", "0", "3"]).bias_mm) == (-5.0, 0.0, 3.0)

    path = _write_config(tmp_path, {"bias_mm": [33.0, 28.0, 10.0]})
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, explicit)
    assert args.bias_mm == (33.0, 28.0, 10.0)
    assert "bias_mm" in explicit


# ------------------------------------------------------------ publisher config file --------

def _write_config(tmp_path, payload):
    path = tmp_path / "publisher.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


def test_config_file_supplies_the_parameters(tmp_path):
    """The file is the statement of the model; a key it omits keeps the built-in default."""
    import tennis_shadow_node

    path = _write_config(tmp_path, {"rate_hz": 50.0, "latency_ms": [20.0, 30.0],
                                    "noise_mm": [0, 0, 0], "debug_truth": False})
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    assert args.rate_hz == (50.0, 50.0)          # one number: a fixed rate
    assert args.latency_ms == (20.0, 30.0)       # two numbers: a range
    assert tuple(args.noise_mm) == (0.0, 0.0, 0.0)
    assert args.debug_truth is False
    # A key in neither source must be the built-in default, never the argparse None sentinel.
    assert args.stall_prob == 0.1
    assert args.capture_hz == 200.0
    assert args.motion_noise_cap_mm == 150.0
    assert args.topic == "/x2/tennis/ball_camera"
    assert explicit == {"rate_hz", "latency_ms", "noise_mm", "debug_truth"}


def test_command_line_wins_over_the_config_file(tmp_path):
    import tennis_shadow_node

    path = _write_config(tmp_path, {"rate_hz": 15.0, "latency_ms": [40.0, 140.0]})
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path), "--rate-hz", "50"])
    tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, set())
    assert args.rate_hz == (50.0, 50.0)      # typed on the command line
    assert args.latency_ms == (40.0, 140.0)  # from the file


@pytest.mark.parametrize("payload", [
    {"rate_hz": 19.0, "rate_hz_typo": 50.0},   # unknown key: a typo must not pass silently
    {"noise_mm": [5.0, 5.0]},                  # wrong width
    {"noise_mm": "5 5 8"},                    # wrong type
    {"latency_ms": [1.0, 2.0, 3.0]},           # a range is one number or two
    {"stall_ms": [200.0, 100.0]},             # reversed bounds
    {"dropout_prob": 0.02},                   # removed key: refuse, never ignore
    {"debug_truth": 1},                        # not a boolean
    {"fixed_ball": "everywhere"},              # not a mode
    {"rate_hz": "fast"},                      # not a number
    {"topic": ""},                            # empty topic
])
def test_config_file_mistakes_are_refused(tmp_path, payload):
    import tennis_shadow_node

    path = _write_config(tmp_path, payload)
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    # Load refuses a bad shape; validate refuses a bad value.  A config file is wrong either way,
    # and both run before the first ROS callback, so the launch fails instead of measuring wrong.
    with pytest.raises(SystemExit):
        explicit = tennis_shadow_node._apply_config(parser, args, args.config)
        tennis_shadow_node._validate(parser, args, explicit)


def test_fixed_ball_in_the_file_refuses_a_nonzero_noise_model(tmp_path):
    """Flipping the mode in the shipped file is a contradiction until the gains are zeroed."""
    import tennis_shadow_node

    path = _write_config(tmp_path, {"fixed_ball": "world", "motion_noise_gain": 0.24})
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    with pytest.raises(SystemExit):
        tennis_shadow_node._validate(parser, args, explicit)


def test_fixed_ball_in_the_file_accepts_an_explicitly_zeroed_noise_model(tmp_path):
    """Zero is how a file says "no noise on purpose"; only a nonzero value conflicts."""
    import tennis_shadow_node

    path = _write_config(tmp_path, {"fixed_ball": "world", "motion_noise_gain": 0.0,
                                    "motion_depth_noise_gain": 0.0, "noise_mm": [0, 0, 0],
                                    "stall_prob": 0.0})
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, explicit)
    assert args.fixed_ball == "world"


def test_the_shipped_config_is_the_p4bed30_training_condition():
    """The file states the ball stream of the training run, not a tuned one.

    Source: `~/data/x2_tennis_112_wide_20261116/p4-bed30/params/env.yaml`, the `ball_hist_pelvis`
    term.  A change here states a different test.
    """
    import tennis_shadow_node

    path = Path(__file__).resolve().parents[1] / "publisher.json"
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, set())
    assert args.rate_hz == (15.0, 15.0)                    # stream_rate_hz (15, 15)
    assert args.latency_ms == (40.0, 140.0)               # stream_latency_s (0.04, 0.14)
    assert args.stall_prob == 0.1                         # stall_prob 0.1
    assert args.stall_ms == (100.0, 200.0)                # stall_range_s (0.1, 0.2)
    assert tuple(args.noise_mm) == (10.0, 10.0, 15.0)     # position_noise_m (0.010, 0.010, 0.015)
    # Training has no motion-scaled noise term: the `.234` measurement is not in the env.yaml.
    assert args.motion_noise_gain == 0.0
    assert args.motion_depth_noise_gain == 0.0
    assert args.motion_noise_cap_mm == 150.0
    assert args.motion_depth_noise_cap_mm == 150.0
    assert args.capture_hz > args.rate_hz[1]              # else the latency is quantised
    assert args.seed == 0
    assert args.topic == "/x2/tennis/ball_camera"
    assert tuple(args.bias_mm) == (0.0, 0.0, 0.0)         # training has no systematic offset
    assert args.truth_topic == "/x2/tennis/ball_plate_truth"
    assert args.debug_truth is True
    assert args.fixed_ball == "none"


def test_the_ess_error_profile_adds_the_measured_bias_to_the_measured_stream():
    """One field run, not a tuning step: the `.162` ESS-minus-mocap error during tennis.

    Source: /home/agiuser/data/robot162_runs/rec_20261123T204622/analysis/REPORT.md, tennis
    window n=1,056: camera-frame mean +33/+28/+10 mm, SD 18/18/30 mm.  The file must stay the
    measured profile with only those two keys changed, so a run reproduces one stated error.
    """
    import tennis_shadow_node

    directory = Path(__file__).resolve().parents[1]
    measured = json.loads((directory / "publisher_162_measured.json").read_text())
    profile = json.loads((directory / "publisher_162_ess_error.json").read_text())
    assert set(profile) - set(measured) == {"bias_mm"}
    assert set(measured) <= set(profile)
    assert [key for key in measured if measured[key] != profile[key]] == ["noise_mm"]
    assert profile["noise_mm"] == [18.0, 18.0, 30.0]
    assert profile["bias_mm"] == [33.0, 28.0, 10.0]

    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(directory / "publisher_162_ess_error.json")])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, explicit)
    assert args.bias_mm == (33.0, 28.0, 10.0)
    assert args.debug_truth is True          # the truth topic stays available for comparison


# ------------------------------------------------------- mocap replay prototype ---------------

REPLAY_DIR = Path(__file__).resolve().parents[1] / "replay_data"
REPLAY_FIXTURE = REPLAY_DIR / "fixture.npz"
REPLAY_FIXTURE_SHA256 = \
    "3d91e63afcf31c79b48bc7787b28be1051ab9e52e0b48ad04a098626a629b950"


def _replay_fixture():
    from replay_data import fixture_format

    arrays, metadata = fixture_format.load(REPLAY_FIXTURE)
    errors = fixture_format.validate(arrays, metadata)
    assert errors == []
    return arrays, metadata


def _replay_packet(step: int, generation: int = 0, valid: int = 3):
    """Synthetic world truth whose ball and pelvis both name the same step."""
    import tennis_shadow_node

    yaw = 0.01 * step
    quat = np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)])
    return tennis_shadow_node.SimBall(
        step,
        0,
        step * 0.001,
        np.array([1.0 + 0.001 * step, 2.0 + 0.002 * step, 3.0 + 0.003 * step]),
        core.RigidPose(np.array([10.0 + 0.001 * step, 20.0 + 1000.0 * generation, 30.0]),
                       quat),
        core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])),
        core.RigidPose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])),
        valid,
    )


class _ReplayReader:
    """A readable packet source: one advancing step per 200 Hz tick by default."""

    def __init__(self):
        self.step = 0
        self.generation = 0
        self.increment = 5
        self.reads = 0
        self.torn = 0

    def read(self):
        self.reads += 1
        packet = _replay_packet(self.step, self.generation)
        self.step += self.increment
        return packet


class _PublishedStrings:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _String:
    def __init__(self):
        self.data = ""


class _ReplayClock:
    def __init__(self):
        self.ns = 0

    def monotonic_ns(self):
        return self.ns


class _QuietLogger:
    def info(self, *_args):
        pass


def _replay_node(monkeypatch, arrays, mode="scatter", delay_ms=0.0, noise_mm=(0.0, 0.0, 0.0),
                 reader=None):
    """Only the fields `_on_tick` and the replay path touch; no ROS and no simulator."""
    from types import SimpleNamespace

    import tennis_shadow_node

    node = object.__new__(tennis_shadow_node.ShadowBallNode)
    node._args = SimpleNamespace(
        mocap_replay=mode,
        mocap_replay_delay_ms=delay_ms,
        mocap_replay_catch_up_ms=250.0,
        mocap_noise_mm=noise_mm,
        mocap_robot_body="x2_pelvis",
        mocap_ball_body="x2_ball",
        capture_hz=200.0,
        ball_state="not-read",
        seed=0,
    )
    node._replay = core.MocapReplay(arrays, mode, 1e-3 * delay_ms)
    node._replay_capacity = 256
    node._replay_ring = core.SampleRing(256)
    node._replay_start_ns = None
    node._replay_last_advance_ns = None
    node._replay_resync = False
    node._replay_resync_count = 0
    node._replay_dropped_window = 0
    node._replay_dropped_total = 0
    node._replay_wraps_window = 0
    node._replay_epoch_seen = 0
    node._replay_stall_s = 0.1
    node._replay_noise = core.PlateUniformNoise(np.asarray(noise_mm) * 1e-3, seed=3)
    node._reader = reader or _ReplayReader()
    node._mocap_publisher = _PublishedStrings()
    node._String = _String
    node._publisher = None
    node._truth_publisher = None
    node._published_total = 0
    node._published_window = 0
    node._steps_window = 0
    node._no_estimate_window = 0
    node._nonfinite_window = 0
    node._stall_window = 0
    node._unreadable_window = 0
    node._out_of_order_total = 0
    node._age_sum_ms = 0.0
    node._age_min_ms = float("inf")
    node._age_max_ms = 0.0
    node._age_count = 0
    node._cpu_ticks = 0
    node._cpu_sum_s = 0.0
    node._cpu_max_s = 0.0
    node._cpu_window_start = 0.0
    node._cpu_log_period_s = 1e9
    node._last_step = None
    node._steps_total = 0
    node._stepped = False
    node._stamp_seen = False
    node.get_logger = lambda: _QuietLogger()

    clock = _ReplayClock()
    monkeypatch.setattr(tennis_shadow_node.time, "monotonic_ns", clock.monotonic_ns)
    return node, clock


def _tick(node, clock, seconds):
    clock.ns = int(round(seconds * 1e9))
    node._on_tick()


def test_replay_fixture_exists_and_matches_its_contract():
    import hashlib

    arrays, metadata = _replay_fixture()
    assert hashlib.sha256(REPLAY_FIXTURE.read_bytes()).hexdigest() == REPLAY_FIXTURE_SHA256
    assert metadata["schema"] == "x2-tennis-replay-scatter-v1"
    assert len(arrays["capture_s"]) == 1862
    assert np.sum(np.diff(arrays["frame_id"]) <= 0) == 1
    assert np.sum(~arrays["ball_valid"]) == 7
    assert np.all(arrays["residual_xyz_m"][~arrays["residual_supported"]] == 0.0)
    assert np.sum(arrays["residual_supported"]) == 1362


def test_replay_node_samples_one_packet_and_adds_scatter(monkeypatch):
    arrays, _ = _replay_fixture()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter")
    for tick in range(16):
        _tick(node, clock, 0.005 * tick)
    assert len(node._mocap_publisher.messages) >= 4

    first = json.loads(node._mocap_publisher.messages[0].data)
    assert first["schema_version"] == 1
    assert first["frame_id"] == int(arrays["frame_id"][0])
    assert [body["name"] for body in first["rigid_bodies"]] == ["x2_pelvis", "x2_ball"]
    robot, ball = first["rigid_bodies"]
    assert robot["tracking_valid"] and ball["tracking_valid"]
    # Both bodies came from the same packet: step 0 is encoded in both positions.
    step = int(round((robot["position_m"][0] - 10.0) / 0.001))
    assert step == 0
    expected = np.array([1.0, 2.0, 3.0]) + arrays["residual_xyz_m"][0]
    assert ball["position_m"] == pytest.approx(expected.tolist())

    second = json.loads(node._mocap_publisher.messages[1].data)
    robot2, ball2 = second["rigid_bodies"]
    step2 = int(round((robot2["position_m"][0] - 10.0) / 0.001))
    # The newest 200 Hz read at or before capture_s[1] = 8.333 ms is 5 ms, i.e. step 5.  A
    # later packet would be truth from the future.
    assert step2 == 5
    expected2 = np.array([1.0 + 0.001 * step2, 2.0 + 0.002 * step2, 3.0 + 0.003 * step2])
    expected2 += arrays["residual_xyz_m"][1]
    assert ball2["position_m"] == pytest.approx(expected2.tolist())
    # Shim stores wxyz; the payload takes Motive's xyzw.
    yaw = 0.01 * step2
    assert robot2["orientation_xyzw"] == pytest.approx(
        [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]
    )

    timing, timing_clock = _replay_node(monkeypatch, arrays, mode="timing")
    for tick in range(16):
        _tick(timing, timing_clock, 0.005 * tick)
    timing_ball = json.loads(timing._mocap_publisher.messages[0].data)["rigid_bodies"][1]
    assert timing_ball["position_m"] == pytest.approx([1.0, 2.0, 3.0])


def test_replay_node_preserves_recorded_order_flags_and_wraps(monkeypatch):
    arrays, _ = _replay_fixture()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter")
    for tick in range(int(19.30 * 200)):
        _tick(node, clock, 0.005 * tick)

    messages = [json.loads(message.data) for message in node._mocap_publisher.messages]
    assert len(messages) >= 1862
    first_epoch = messages[:1862]
    assert [message["frame_id"] for message in first_epoch] == \
        [int(value) for value in arrays["frame_id"]]

    # The one recorded inversion and the one invalid-ball row survive unchanged.
    inversion = int(np.where(np.diff(arrays["frame_id"]) <= 0)[0][0])
    assert first_epoch[inversion + 1]["frame_id"] < first_epoch[inversion]["frame_id"]
    row = int(np.where(~arrays["ball_valid"])[0][0])
    invalid = first_epoch[row]["rigid_bodies"]
    assert invalid[0]["tracking_valid"] is True
    assert invalid[1]["tracking_valid"] is False
    assert len(invalid) == 2

    # A wrapped trace restarts with a larger id and a later synthetic capture instant.
    stride = int(arrays["frame_id"].max()) - int(arrays["frame_id"].min()) + 1
    later = [message for message in messages if message["frame_id"] >= int(arrays["frame_id"][0]) + stride]
    assert later
    assert later[0]["frame_id"] == int(arrays["frame_id"][0]) + stride
    assert later[0]["rigid_bodies"][0]["position_m"][0] > \
        first_epoch[-1]["rigid_bodies"][0]["position_m"][0]
    assert node._replay_wraps_window >= 1


def test_replay_node_waits_for_uncaptured_truth_and_resyncs_after_a_pause(monkeypatch):
    arrays, _ = _replay_fixture()
    reader = _ReplayReader()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter", reader=reader)
    for tick in range(40):
        _tick(node, clock, 0.005 * tick)
    before_pause = len(node._mocap_publisher.messages)
    assert before_pause > 0

    reader.increment = 0                    # simulator paused: the same step repeats
    for tick in range(40, 240):
        _tick(node, clock, 0.005 * tick)
    after_settle = len(node._mocap_publisher.messages)
    for tick in range(240, 440):
        _tick(node, clock, 0.005 * tick)
    # No fresh truth exists, so the replay holds instead of publishing old positions as new.
    assert len(node._mocap_publisher.messages) == after_settle
    assert node._replay_resync is True

    reader.increment = 5                    # resume: one re-anchor, not a backlog release
    counts = []
    for tick in range(440, 460):
        _tick(node, clock, 0.005 * tick)
        counts.append(len(node._mocap_publisher.messages))
    per_tick = [counts[0] - after_settle] + [b - a for a, b in zip(counts, counts[1:])]
    assert max(per_tick) < 10
    assert len(node._mocap_publisher.messages) > after_settle


def test_replay_node_survives_a_sim_reset_without_stale_packets(monkeypatch):
    arrays, _ = _replay_fixture()
    reader = _ReplayReader()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter", reader=reader)
    for tick in range(40):
        _tick(node, clock, 0.005 * tick)
    before = len(node._mocap_publisher.messages)
    assert before > 0

    reader.step = 0                          # step goes backwards: the simulator restarted
    reader.generation = 1
    for tick in range(40, 80):
        _tick(node, clock, 0.005 * tick)
    assert node._replay_resync_count >= 1
    after = node._mocap_publisher.messages[before:]
    assert after
    # No packet from before the reset is used after it: every new robot y names the new
    # simulator generation, not the pre-reset ring.
    for message in after:
        payload = json.loads(message.data)
        assert payload["rigid_bodies"][0]["position_m"][1] == pytest.approx(1020.0)


def test_replay_periodic_line_matches_the_harness_startup_check(monkeypatch):
    import re

    arrays, _ = _replay_fixture()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter")
    for tick in range(16):
        _tick(node, clock, 0.005 * tick)
    lines = []

    class Logger:
        def info(self, message, *args):
            lines.append(message % args if args else message)

    node.get_logger = lambda: Logger()
    node._cpu_window_start = 0.0
    node._cpu_log_period_s = 0.0
    node._account_cpu(0.001)
    assert any(re.search(r"tennis ball: [1-9][0-9]* publishes", line) for line in lines)


def test_the_mocap_replay_config_is_a_separate_opt_in_file():
    import tennis_shadow_node

    path = Path(__file__).resolve().parents[1] / "publisher_mocap_replay.json"
    parser = tennis_shadow_node.build_parser()
    args = parser.parse_args(["--config", str(path)])
    explicit = tennis_shadow_node._apply_config(parser, args, args.config)
    tennis_shadow_node._validate(parser, args, explicit)
    assert args.mocap_replay == "scatter"
    assert args.mocap_topic == "/x2/sim/mocap/frames"
    assert (args.mocap_robot_body, args.mocap_ball_body) == ("x2_pelvis", "x2_ball")
    assert args.mocap_replay_delay_ms == 0.0
    assert args.latency_ms == (0.0, 0.0)
    assert args.stall_prob == 0.0
    assert args.noise_mm == (0.0, 0.0, 0.0)
    assert args.bias_mm == (0.0, 0.0, 0.0)   # a camera-frame offset cannot reach a world payload
    arrays, _ = tennis_shadow_node._load_replay_fixture(args.mocap_replay_fixture)
    assert len(arrays["capture_s"]) == 1862


def test_replay_does_not_release_a_backlog_after_a_node_stall(monkeypatch):
    arrays, _ = _replay_fixture()
    reader = _ReplayReader()
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter", reader=reader)
    for tick in range(40):
        _tick(node, clock, 0.005 * tick)
    before = len(node._mocap_publisher.messages)
    assert before > 0

    reader.step += 1000                    # the simulator kept stepping while the node did not
    _tick(node, clock, 1.205)
    assert node._replay_resync_count >= 1
    # The elapsed second is not one publish per recorded row: one re-anchor, then the normal lag.
    assert len(node._mocap_publisher.messages) - before < 10


def test_replay_invalid_robot_row_still_emits_both_bodies(monkeypatch):
    arrays, _ = _replay_fixture()
    arrays = {key: value.copy() for key, value in arrays.items()}
    arrays["robot_valid"][0] = False
    node, clock = _replay_node(monkeypatch, arrays, mode="scatter")
    for tick in range(16):
        _tick(node, clock, 0.005 * tick)
    payload = json.loads(node._mocap_publisher.messages[0].data)
    robot, ball = payload["rigid_bodies"]
    assert payload["frame_id"] == int(arrays["frame_id"][0])
    assert robot["tracking_valid"] is False
    assert ball["tracking_valid"] is True
    assert robot["position_m"] and ball["position_m"]
