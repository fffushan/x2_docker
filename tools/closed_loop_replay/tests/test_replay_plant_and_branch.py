"""Tests for the plant-gain injection, the target-delay FIFO and the branch metrics.

Each case is built so that the answer is known by construction, so a failure means the
code changed behaviour.  Nothing here reads a recorded run, builds a simulator or uses
a GPU: the gain injection is checked on a hand-built actuator table, and the delay and
the branch numbers on synthetic signals.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import deploy_policy  # noqa: E402
import lane  # noqa: E402
import run_replay  # noqa: E402
import sim_env  # noqa: E402
from deploy_policy import TargetMapper  # noqa: E402


class FakeArticulation:
    def __init__(self, actuators):
        self.actuators = tuple(actuators)


class FakeRobotCfg:
    def __init__(self, actuators):
        self.articulation = FakeArticulation(actuators)


def shipped_groups():
    """The tennis robot's actuator table, with a damping a per-joint table has to split."""
    actuator = pytest.importorskip("mjlab.actuator")
    return [
        actuator.BuiltinPositionActuatorCfg(
            target_names_expr=(pattern,), stiffness=kp, damping=kd, effort_limit=limit
        )
        for pattern, kp, kd, limit in (
            (".*_hip_pitch_joint", 120.0, 5.0, 120.0),
            (".*_knee_joint", 150.0, 5.0, 120.0),
            (".*_elbow_joint", 50.0, 3.0, 24.0),
            ("head_yaw_joint", 3.4, 0.114, 2.6),
        )
    ]


JOINTS = (
    "left_hip_pitch_joint",
    "right_hip_pitch_joint",
    "left_knee_joint",
    "right_knee_joint",
    "left_elbow_joint",
    "right_elbow_joint",
    "head_yaw_joint",
)
CONTRACT_DAMPING = {
    "left_hip_pitch_joint": 5.0,
    "right_hip_pitch_joint": 5.0,
    "left_knee_joint": 5.0,
    "right_knee_joint": 5.0,
    "left_elbow_joint": 3.0,
    "right_elbow_joint": 3.9,
    "head_yaw_joint": 0.114,
}


def test_apply_joint_damping_writes_the_table_and_keeps_kp():
    robot = FakeRobotCfg(shipped_groups())
    sim_env.apply_joint_damping(robot, CONTRACT_DAMPING)
    by_joint = {}
    for group in robot.articulation.actuators:
        assert len(group.target_names_expr) == 1
        by_joint[group.target_names_expr[0]] = group
    assert set(by_joint) == set(JOINTS)
    for name, damping in CONTRACT_DAMPING.items():
        assert by_joint[name].damping == pytest.approx(damping)
    # kp and the effort limit are copied through untouched.
    assert by_joint["right_elbow_joint"].stiffness == 50.0
    assert by_joint["right_elbow_joint"].effort_limit == 24.0
    assert by_joint["head_yaw_joint"].stiffness == 3.4


def test_apply_joint_damping_keeps_the_group_order_and_splits_only_where_needed():
    robot = FakeRobotCfg(shipped_groups())
    rows = sim_env.apply_joint_damping(robot, CONTRACT_DAMPING)
    order = [row[0][0] for row in rows]
    # The shipped order is hip pitch, knee, elbow, head; within a group the supplied order.
    assert order == [
        "left_hip_pitch_joint",
        "right_hip_pitch_joint",
        "left_knee_joint",
        "right_knee_joint",
        "left_elbow_joint",
        "right_elbow_joint",
        "head_yaw_joint",
    ]
    assert robot.articulation.actuators[0].stiffness == 120.0


def test_apply_joint_damping_refuses_an_unsourced_joint():
    robot = FakeRobotCfg(shipped_groups())
    with pytest.raises(ValueError, match="matches none"):
        sim_env.apply_joint_damping(robot, {"left_knee_joint": 5.0})


def test_target_delay_zero_is_a_passthrough():
    fifo = sim_env.TargetDelayFifo(0, np.zeros(3))
    target = np.array([1.0, 2.0, 3.0])
    assert fifo.push(target) is target


def test_target_delay_shift_is_exactly_the_tick_count():
    ticks = 2
    initial = np.array([-1.0, -1.0])
    fifo = sim_env.TargetDelayFifo(ticks, initial)
    computed = [np.array([float(k), float(k)]) for k in range(6)]
    applied = np.stack([fifo.push(target) for target in computed])
    # The first `ticks` ticks still move the actuator the engagement pose.
    assert np.allclose(applied[:ticks], np.stack([initial] * ticks))
    # After that, the target computed `ticks` ticks earlier is applied.
    assert np.allclose(applied[ticks:], np.stack(computed[: len(computed) - ticks]))
    # The queue holds copies, so a later edit of a computed target cannot reach it.
    assert applied is not computed


def test_target_delay_refuses_a_negative_count():
    with pytest.raises(ValueError, match="negative"):
        sim_env.TargetDelayFifo(-1, np.zeros(3))


def test_band_share_sees_a_sine_inside_the_band_and_not_one_below_it():
    dt = 0.02
    t = np.arange(35) * dt
    inside = np.sin(2.0 * np.pi * 6.0 * t)
    below = np.sin(2.0 * np.pi * 1.0 * t)
    assert run_replay._band_share(inside, dt) > 0.95
    assert run_replay._band_share(below, dt) < 0.05
    assert run_replay._band_share(np.ones(35), dt) == 0.0


def test_branch_metrics_report_the_windows_they_name():
    names = run_replay.BRANCH_JOINTS + ("waist_yaw_joint",)
    joint_vel = np.zeros((50, len(names)))
    knee = names.index("left_knee_joint")
    other_knee = names.index("right_knee_joint")
    joint_vel[:, knee] = 2.0  # constant left knee
    # right knee moves only inside the final 0.2 s (frames 40..49)
    joint_vel[40:, other_knee] = 0.5
    raw_action = np.zeros((50, 2))
    raw_action[7, 1] = -0.25
    metrics = run_replay._branch_metrics(joint_vel, raw_action, names, 0.02)
    assert metrics["left_knee_joint_vel_rms_0p3_1p0s"] == pytest.approx(2.0)
    assert metrics["left_knee_joint_vel_rms_final_0p2s"] == pytest.approx(2.0)
    # A constant signal has no AC power, so its in-band share is 0, not 1.
    assert metrics["left_knee_joint_share_4_12hz"] == 0.0
    assert metrics["right_knee_joint_vel_rms_final_0p2s"] == pytest.approx(0.5)
    # The final 0.2 s sits inside the 0.3-1.0 s window: 10 of its 35 samples are 0.5 rad/s.
    assert metrics["right_knee_joint_vel_rms_0p3_1p0s"] == pytest.approx(
        0.5 * np.sqrt(10.0 / 35.0)
    )
    assert metrics["max_abs_action"] == pytest.approx(0.25)


def test_branch_metrics_report_a_joint_the_state_does_not_carry():
    with pytest.raises(ValueError, match="carries no"):
        run_replay._branch_metrics(
            np.zeros((50, 1)), np.zeros((50, 1)), ("waist_yaw_joint",), 0.02
        )


def test_branch_metrics_cover_every_reported_joint_column():
    names = run_replay.BRANCH_JOINTS
    metrics = run_replay._branch_metrics(
        np.zeros((50, len(names))), np.zeros((50, 1)), names, 0.02
    )
    for joint in ("left_knee", "right_knee", "left_hip_roll", "right_hip_roll",
                  "left_hip_yaw", "right_hip_yaw", "left_ankle_roll", "right_ankle_roll"):
        for suffix in ("vel_rms_0p3_1p0s", "share_4_12hz", "vel_rms_final_0p2s"):
            assert f"{joint}_joint_{suffix}" in metrics
    assert set(metrics) >= {"max_abs_action"}


def test_right_knee_windows_split_the_branch_where_they_say():
    # A right knee that is quiet in the first 0.1 s, then ramps: each window's RMS is arithmetic.
    names = run_replay.BRANCH_JOINTS
    joint_vel = np.zeros((50, len(names)))
    knee = names.index("right_knee_joint")
    joint_vel[5:, knee] = 1.0  # frames 5..49
    metrics = run_replay._branch_metrics(
        joint_vel, np.zeros((50, 1)), names, 0.02
    )
    assert metrics["right_knee_joint_vel_rms_0_0p1s"] == pytest.approx(0.0)
    assert metrics["right_knee_joint_vel_rms_0p1_0p3s"] == pytest.approx(1.0)
    assert metrics["right_knee_joint_vel_rms_0p3_0p8s"] == pytest.approx(1.0)
    assert metrics["right_knee_joint_vel_rms_0p8_1p0s"] == pytest.approx(1.0)
    # A pulse confined to the first 0.1 s changes the first window only.
    joint_vel[:, knee] = 0.0
    joint_vel[:5, knee] = 2.0
    metrics = run_replay._branch_metrics(
        joint_vel, np.zeros((50, 1)), names, 0.02
    )
    assert metrics["right_knee_joint_vel_rms_0_0p1s"] == pytest.approx(2.0)
    assert metrics["right_knee_joint_vel_rms_0p1_0p3s"] == pytest.approx(0.0)
    assert metrics["right_knee_joint_vel_rms_0p3_1p0s"] == pytest.approx(0.0)


def test_gravity_direction_names_the_two_conventions():
    import mocap_frame

    plane = mocap_frame.load_floor_plane()
    rotation = mocap_frame.alignment_rotation(plane.normal)
    np.testing.assert_allclose(
        run_replay._gravity_direction(rotation, mocap_frame.GRAVITY_SIM_Z),
        [0.0, 0.0, -1.0],
    )
    tilted = run_replay._gravity_direction(rotation, mocap_frame.GRAVITY_MOCAP_VERTICAL)
    np.testing.assert_allclose(tilted, rotation @ np.array([0.0, 0.0, -1.0]))
    assert np.linalg.norm(tilted) == pytest.approx(1.0, abs=1e-12)
    # The two conventions differ by the fitted floor's tilt: 7.4e-3 here.  The difference is the
    # CHORD of the tilt angle (2 sin(a/2)) against the normal's horizontal part (sin a), so the two
    # agree to a/4 relative, which is 2e-6 of the value at 0.42 deg.
    assert np.linalg.norm(tilted - np.array([0.0, 0.0, -1.0])) == pytest.approx(
        np.linalg.norm(plane.normal[:2]), rel=1e-4
    )


def test_parse_span_reads_two_row_numbers():
    assert run_replay._parse_span("10:20") == (10, 20)
    with pytest.raises(SystemExit, match="START:END"):
        run_replay._parse_span("10-20")
    with pytest.raises(SystemExit, match="invalid literal"):
        run_replay._parse_span("a:b")


##
# The branch seed: engagement blend, previous action, base state, and the two residuals.
##


CONTRACT_JOINTS = ("left_hip_pitch_joint", "left_knee_joint", "head_yaw_joint")


def fake_contract():
    """A 3-joint export: two commanded joints and one held joint."""
    return deploy_policy.ExportContract(
        path="",
        sha256="",
        joint_names=CONTRACT_JOINTS,
        action_joint_names=CONTRACT_JOINTS[:2],
        default_joint_pos=np.array([0.10, 0.20, 0.30]),
        action_scale=np.array([0.5, 0.25]),
        kp=np.zeros(3),
        kd=np.zeros(3),
        observation_names=("obs",),
        input_name="obs",
        output_name="act",
        run_path="",
    )


def fake_deploy_config(max_rad_s: float = 1e6, exempt=()):
    """The deploy YAML, reduced to what changes the target: hold pose, slew limit, exemptions."""
    return deploy_policy.DeployTargetConfig(
        path="",
        hold_pose=np.array([1.0, 2.0, 3.0]),
        max_rad_s=max_rad_s,
        exempt_joints=tuple(exempt),
        gain_multiplier=1.0,
        inference_dt_s=0.02,
    )


def test_engagement_blend_zero_makes_the_first_target_the_direct_map():
    contract = fake_contract()
    config = fake_deploy_config()
    mapper = TargetMapper(
        contract, config, np.array([-1.0, -2.0, -3.0]), 0.02, blend_s=0.0
    )
    action = np.array([0.4, -0.8])
    emitted = mapper(action)
    assert not mapper.blending
    # The commanded joints are default + scale * action, exactly, with no pull to the seed pose.
    np.testing.assert_allclose(emitted[:2], np.array([0.10 + 0.4 * 0.5, 0.20 - 0.8 * 0.25]))
    # The held joint keeps the operator pose.
    assert emitted[2] == 3.0


def test_engagement_blend_half_a_second_starts_at_the_seeded_pose():
    contract = fake_contract()
    config = fake_deploy_config()
    seed = np.array([-1.0, -2.0, -3.0])
    mapper = TargetMapper(contract, config, seed, 0.02, blend_s=0.5)
    assert mapper.blending
    # s(0) = 0, so the first tick emits the seeded pose, not the action's target.
    np.testing.assert_allclose(mapper(np.array([0.4, -0.8])), seed)


def test_engagement_blend_leaves_the_slew_limiter_in_place():
    contract = fake_contract()
    config = fake_deploy_config(max_rad_s=1.0)
    mapper = TargetMapper(contract, config, np.zeros(3), 0.02, blend_s=0.0)
    # 1 rad/s over a 20 ms tick is 0.02 rad, and the limiter still starts from the seeded pose,
    # so a target of 0.10 and 0.20 is clipped to one step from zero on the first tick.
    emitted = mapper(np.array([0.0, 0.0]))
    np.testing.assert_allclose(emitted[:2], np.array([0.02, 0.02]), atol=1e-12)
    # The held joint is exempt from nothing in this config, so it is limited too.
    assert emitted[2] == pytest.approx(0.02)
    # The deployed config's own limit is 1e6 rad/s, which is 20000 rad per tick: inert.
    inert = TargetMapper(fake_contract(), fake_deploy_config(), np.zeros(3), 0.02, blend_s=0.0)
    np.testing.assert_allclose(inert(np.array([1.0, 1.0]))[:2], np.array([0.60, 0.45]))


def test_blend_s_defaults_to_zero_and_is_refused_off_the_branch_sweep():
    args = run_replay.parse_args(["--run-dir", "/tmp/does-not-exist"])
    assert args.blend_s is None  # main() turns it into 0.0 = already engaged
    with pytest.raises(SystemExit, match="only applies to --branch-sweep"):
        run_replay.main(
            [
                "--run-dir",
                "/tmp/does-not-exist",
                "--blend-s",
                "0.5",
                "--validation-only",
            ]
        )


def test_previous_action_seed_is_the_row_before_the_branch():
    # The actor's `actions` term at row k is row k-1's action, so a branch at row k seeds k-1.
    assert run_replay._previous_action_seed_row(0) == 0  # no row -1 in the lane
    assert run_replay._previous_action_seed_row(1) == 0
    assert run_replay._previous_action_seed_row(205) == 204


def test_position_velocity_is_the_difference_over_the_lane_clock_not_a_nominal_dt():
    # Uneven rows, as in the record (20.04-21.35 ms): a straight line still differentiates exactly.
    t = np.array([0.0, 0.020, 0.045, 0.060])
    velocity = np.array([1.0, -2.0, 0.5])
    pos = t[:, None] * velocity[None, :]
    out = run_replay._position_velocity(pos, t, np.ones(4, dtype=bool))
    np.testing.assert_allclose(out, np.tile(velocity, (4, 1)), atol=1e-12)


def test_position_velocity_drops_one_bad_neighbour_without_a_spike():
    t = np.arange(4) * 0.02
    pos = np.repeat(t[:, None], 3, axis=1)  # 1 m/s along every axis
    valid = np.array([True, False, True, True])
    out = run_replay._position_velocity(pos, t, valid)
    # The unusable row gets zero; its neighbours fall back to one-sided differences, and row 0
    # (whose only neighbour is the unusable one) gets zero rather than a two-row difference.
    np.testing.assert_allclose(out[[0, 1]], np.zeros((2, 3)))
    np.testing.assert_allclose(out[[2, 3]], np.ones((2, 3)), atol=1e-12)


def test_recorded_body_pose_flags_an_absent_or_non_finite_pose():
    names = lane.BODY_POS_COLUMNS + lane.BODY_QUAT_COLUMNS
    col = {name: i for i, name in enumerate(names)}
    quat = ["1", "0", "0", "0"]
    pos, att, valid = lane.recorded_body_pose(
        col,
        [
            ["0.1", "2.2", "0.67"] + quat,
            ["nan", "2.2", "0.67"] + quat,
            ["", "2.2", "0.67"] + quat,
            ["0.1", "2.2", "0.67", "0", "0", "0", "0"],
        ],
    )
    assert valid.tolist() == [True, False, False, False]
    np.testing.assert_allclose(pos[0], [0.1, 2.2, 0.67])
    np.testing.assert_allclose(pos[1:], np.zeros((3, 3)))
    # A quaternion that cannot be normalised is not an attitude.
    np.testing.assert_allclose(att[0], [1.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(att[1:], np.tile([1.0, 0.0, 0.0, 0.0], (3, 1)))
    # No columns at all: every row is a fallback row, not an error.
    pos, att, valid = lane.recorded_body_pose({}, [["x"], ["y"]])
    assert valid.tolist() == [False, False]
    assert pos.shape == (2, 3)
    assert att.shape == (2, 4)
    # The capture stamp column is optional in the same way, and an empty cell is not a stamp.
    np.testing.assert_allclose(
        lane.recorded_capture_stamp({"mocap_capture_stamp_us": 0}, [["10"], [""]]),
        [10.0, np.nan],
    )
    assert np.isnan(lane.recorded_capture_stamp({}, [["10"]])).all()


def test_peak_frequency_reads_the_bin_the_signal_sits_in():
    dt = 0.02
    t = np.arange(35) * dt
    peak, bin_hz = run_replay._peak_frequency(np.sin(2.0 * np.pi * 6.0 * t), dt)
    assert bin_hz == pytest.approx(1.0 / (35 * dt))  # 1.4286 Hz at 20 ms
    in_band = (peak >= 3.0) & (peak <= 15.0)
    assert in_band
    assert abs(peak - 6.0) <= bin_hz  # quantised by the window, and said so
    # A signal with nothing in the band reports 0 Hz, not a spurious peak.
    assert run_replay._peak_frequency(np.ones(35), dt)[0] == 0.0


def test_branch_metrics_report_peak_frequency_and_its_bin_width():
    names = run_replay.BRANCH_JOINTS
    joint_vel = np.zeros((50, len(names)))
    t = np.arange(50) * 0.02
    joint_vel[:, names.index("right_knee_joint")] = np.sin(2.0 * np.pi * 6.0 * t)
    metrics = run_replay._branch_metrics(joint_vel, np.zeros((50, 1)), names, 0.02)
    assert "right_knee_joint_peak_hz_3_15" in metrics
    assert metrics["right_knee_joint_peak_bin_hz"] == pytest.approx(1.42857, rel=1e-4)
    assert abs(metrics["right_knee_joint_peak_hz_3_15"] - 6.0) <= 1.5
    # The hip roll is a constant, so it has no in-band peak.
    assert metrics["right_hip_roll_joint_peak_hz_3_15"] == 0.0


def test_control_branch_groups_declare_the_control_lane_split_the_same_way():
    groups = {group["name"]: group for group in run_replay.control_branch_groups(16.71)}
    assert set(groups) == {"first_5s", "mid_5_12s", "after_12s", "last_0p5s"}
    assert groups["last_0p5s"]["role"] == "last_0p5s_divergence_check"
    assert groups["last_0p5s"]["definition"] == "t_start >= 16.210 s (last 0.5 s of the lane)"
    t = np.array([1.0, 6.0, 13.0, 16.3])
    resolved = {
        group["name"]: group
        for group in run_replay._branch_group_membership(
            tuple(groups.values()), [786, 800, 806, 810], t
        )
    }
    assert resolved["first_5s"]["start_frames"] == [786]
    assert resolved["mid_5_12s"]["start_frames"] == [800]
    assert resolved["after_12s"]["start_frames"] == [806, 810]
    # The last-0.5-s group is declared and kept, so an exclusion can only be a named row.
    assert resolved["last_0p5s"]["start_frames"] == [810]


def test_branch_groups_are_start_time_only_and_last_0p5s_is_its_own_group():
    groups = {group["name"]: group for group in run_replay.branch_groups(16.7)}
    # `select` sees the start times and nothing else: a simulated column cannot reach it.
    assert set(groups) == {
        "quiet", "contact", "post_loss", "engagement", "quiet_settled",
        "ring_seed", "late_seed", "last_0p5s",
    }
    assert groups["last_0p5s"]["role"] == "last_0p5s_divergence_check"
    assert groups["quiet"]["role"] == "start_time"
    assert groups["last_0p5s"]["definition"] == "t_start >= 16.200 s (last 0.5 s of the lane)"
    t = np.array([0.5, 1.5, 2.5, 3.9, 4.2, 16.3])
    resolved = {
        group["name"]: group
        for group in run_replay._branch_group_membership(
            tuple(groups.values()), [0, 10, 20, 30, 40, 50], t
        )
    }
    assert resolved["quiet"]["start_frames"] == [0, 10]
    assert resolved["quiet_settled"]["start_frames"] == [10]
    assert resolved["contact"]["start_frames"] == [20, 30, 40]
    assert resolved["ring_seed"]["start_frames"] == [30, 40, 50]
    assert resolved["late_seed"]["start_frames"] == [40, 50]
    assert resolved["post_loss"]["start_frames"] == [50]
    assert resolved["last_0p5s"]["start_frames"] == [50]


def test_branch_base_state_falls_back_only_where_the_record_has_no_pelvis_triple():
    base_pos = np.array([[0.0, 3.0, 0.677], [0.0, 0.0, 0.0]])
    base_vel = np.array([[0.1, 0.2, -0.3], [0.0, 0.0, 0.0]])
    recorded = np.array([True, False])
    pos, vel, flag, height_minus = run_replay._branch_base_state(
        0, 0.665, base_pos, base_vel, recorded
    )
    assert flag == 1
    np.testing.assert_allclose(pos, [0.0, 3.0, 0.677])
    np.testing.assert_allclose(vel, [0.1, 0.2, -0.3])
    assert height_minus == pytest.approx(0.665 - 0.677)
    # No usable triple: the old path -- FK height at (0, 0), zero velocity, and the flag set.
    pos, vel, flag, height_minus = run_replay._branch_base_state(
        1, 0.665, base_pos, base_vel, recorded
    )
    assert flag == 0
    np.testing.assert_allclose(pos, [0.0, 0.0, 0.665])
    np.testing.assert_allclose(vel, np.zeros(3))
    assert np.isnan(height_minus)


def test_distribution_ignores_a_row_the_fallback_invalidated():
    dist = run_replay._distribution([1.0, np.nan, 3.0])
    assert dist["n"] == 2
    assert dist["median"] == pytest.approx(2.0)
    assert run_replay._distribution([np.nan])["median"] is None


def test_gravity_residual_pairs_the_seeded_term_with_the_recorded_one():
    recorded = np.zeros(112)
    recorded[3:6] = [0.05, -0.02, -0.9985]
    seeded = np.array([-0.05, 0.02, -0.9985])
    out = run_replay._gravity_seed_residual(seeded, recorded)
    # The seeded attitude is 180 deg of yaw away from the logged observation frame here.
    assert out["seeded_gravity_residual_norm"] == pytest.approx(0.1077, rel=1e-3)
    assert out["seeded_gravity_residual_yaw180_norm"] == pytest.approx(0.0, abs=1e-12)


def test_target_seed_residual_is_reported_per_group():
    names = run_replay.FAITHFULNESS_LEG_JOINTS + run_replay.FAITHFULNESS_ARM_JOINTS
    recorded = np.zeros(len(names))
    emitted = recorded.copy()
    emitted[names.index("right_knee_joint")] = 0.004
    emitted[names.index("left_elbow_joint")] = 0.020
    out = run_replay._target_seed_residual(emitted, recorded, names)
    assert out["tgt0_residual_legs12_max"] == pytest.approx(0.004)
    assert out["tgt0_residual_arms_max"] == pytest.approx(0.020)
    # Median over 12 leg joints: one of them is 0.004, the rest are 0.
    assert out["tgt0_residual_legs12_median"] == pytest.approx(0.0)
    with pytest.raises(ValueError, match="carries no"):
        run_replay._target_seed_residual(np.zeros(2), np.zeros(2), ("left_knee_joint",))

