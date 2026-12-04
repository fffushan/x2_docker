"""Tests for the actuator torque ceiling the replay applies to the emitted target.

Two things are pinned here.  The local effort-limit table must equal the mjlab training-plant
table, because a stale copy would silently model a different robot.  And the projection must be
exact: the published (position, kp, kd) must reproduce the clamped torque, so every case is stated
in `kp*(p-q) - kd*qd`, not in the target.

Nothing here builds a simulator: the projection is plain numpy.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import deploy_policy  # noqa: E402
from deploy_policy import LOCAL_EFFORT_LIMITS, TorqueLimiter, project_torque_limit  # noqa: E402

KP = 100.0
KD = 4.0
Q = 0.20
QD = 0.5
LIMIT = 120.0


def torque(target: float, kp: float = KP, kd: float = KD, qd: float = QD) -> float:
    """The torque the published command produces, with the measurement fixed at Q / QD."""
    return kp * (target - Q) - kd * qd


def project(target, limit=LIMIT, kp=KP, kd=KD):
    """One joint through the projection; returns the emitted position."""
    return project_torque_limit(
        np.array([target], dtype=np.float64),
        np.array([Q], dtype=np.float64),
        np.array([QD], dtype=np.float64),
        np.array([kp], dtype=np.float64),
        np.array([kd], dtype=np.float64),
        np.array([limit], dtype=np.float64),
    )[0]


def test_local_table_equals_the_mjlab_training_plant():
    constants = pytest.importorskip(
        "mjlab.asset_zoo.robots.agibot_x2.x2_constants",
        reason="the mjlab interpreter is required to compare against the plant table",
    )
    resolved: dict[str, float] = {}
    for group, actuator in constants.X2_ACTUATOR_GROUPS.items():
        for expr in actuator.target_names_expr:
            matched = [name for name in LOCAL_EFFORT_LIMITS if re.fullmatch(expr, name)]
            assert matched, f"mjlab group {group} ({expr}) matches no X2 joint name"
            for name in matched:
                resolved[name] = float(actuator.effort_limit)
    assert resolved == LOCAL_EFFORT_LIMITS


def test_a_demand_below_the_limit_is_unchanged():
    # kp*(0.5-0.2) - 4*0.5 = 28 N.m, well inside 120 N.m.
    assert project(0.5) == 0.5


def test_a_demand_above_the_limit_projects_onto_it_exactly():
    assert torque(2.0) > LIMIT
    emitted = project(2.0)
    assert torque(emitted) == pytest.approx(LIMIT, abs=1e-12)
    # q + lim/kp would ignore -kd*qd and overshoot; the damping term is added back.
    assert emitted == pytest.approx(Q + (LIMIT + KD * QD) / KP, abs=1e-12)


def test_the_negative_direction_is_symmetric():
    assert torque(-2.0) < -LIMIT
    emitted = project(-2.0)
    assert torque(emitted) == pytest.approx(-LIMIT, abs=1e-12)
    assert emitted == pytest.approx(Q + (-LIMIT + KD * QD) / KP, abs=1e-12)


def test_the_projection_is_idempotent_at_the_limit():
    once = project(2.0)
    assert project(once) == pytest.approx(once, abs=1e-12)


def test_a_joint_without_a_position_loop_is_skipped():
    # kp 0 is a locked joint, damping mode or the latch: there is no torque to project, and
    # kp 0 would be a division by zero.
    assert project(3.0, kp=0.0) == 3.0


def test_a_joint_without_a_limit_is_skipped():
    # A NaN limit is the array form of "this joint has no entry in the limit map".
    assert project(3.0, limit=np.nan) == 3.0


def test_a_zero_limit_leaves_only_the_damping_term():
    # This is the plant's effort_limit = 0: the published torque is exactly zero while
    # p - q still carries kd*qd/kp, which proves the damping term moves with the setpoint.
    emitted = project(0.5, limit=0.0)
    assert torque(emitted) == pytest.approx(0.0, abs=1e-12)
    assert emitted == pytest.approx(Q + KD * QD / KP, abs=1e-12)


def test_a_negative_limit_is_skipped():
    # A ceiling is a magnitude: a negative table entry is skipped, not clipped onto, which is the
    # same rule as the C++ projection (command_composition.cc:ApplyTorqueLimit).
    assert project(2.0, limit=-LIMIT) == 2.0


def test_a_non_finite_demand_is_not_created_by_the_projection():
    assert np.isnan(project(np.nan))


def test_the_limiter_reads_the_limit_and_the_gains_in_the_export_order():
    contract = deploy_policy.ExportContract(
        path="unused",
        sha256="",
        joint_names=("first_joint", "second_joint"),
        action_joint_names=("first_joint",),
        default_joint_pos=np.zeros(2),
        action_scale=np.ones(1),
        kp=np.array([100.0, 100.0]),
        kd=np.array([4.0, 4.0]),
        observation_names=(),
        input_name="",
        output_name="",
        run_path="",
    )
    config = deploy_policy.DeployTargetConfig(
        path="unused",
        hold_pose=np.zeros(2),
        max_rad_s=0.0,
        exempt_joints=(),
        gain_multiplier=1.0,
        inference_dt_s=0.02,
    )
    limiter = TorqueLimiter(contract, config, limits={"first_joint": 20.0, "second_joint": 1000.0})
    emitted = limiter(np.array([1.0, 1.0]), np.array([0.0, 0.0]), np.array([0.0, 0.0]))
    # The 20 N.m joint is projected, the 1000 N.m joint is not: the limits follow the joint order
    # the export declares, and the gains come from the export too.
    assert emitted[0] == pytest.approx(20.0 / 100.0, abs=1e-12)
    assert emitted[1] == pytest.approx(1.0, abs=1e-12)
