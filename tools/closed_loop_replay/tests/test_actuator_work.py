"""Tests for the actuator-work analysis: the sign split, the crossing times, the cycle rule.

Each case is built so the answer is known by construction, so a failure means the predeclared
rule changed.  Nothing here builds a simulator or uses a GPU: these are the pure-numpy rules
that turn a substep trace into joules.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import actuator_work  # noqa: E402

DT = 0.001


def ramp_times(count: int) -> np.ndarray:
    return np.arange(1, count + 1) * DT


def test_sign_split_is_exact_for_a_linear_segment_that_crosses_zero():
    # P runs from -2 W at t=0 to +2 W at t=1 ms, so the crossing is at the midpoint.
    t = np.array([0.0, DT])
    p = np.array([-2.0, 2.0])
    work = actuator_work.integrate_interval(t, p, DT, 0.0, DT)
    assert work["w_pos"] == pytest.approx(0.5 * 2.0 * 0.5 * DT)
    assert work["w_neg"] == pytest.approx(0.5 * -2.0 * 0.5 * DT)
    assert work["w_net"] == pytest.approx(0.0, abs=1e-18)
    assert work["w_abs"] == pytest.approx(work["w_pos"] - work["w_neg"])


def test_whole_window_parts_add_up():
    # A 5 Hz square-free sine of P: W_pos and W_neg are both large and nearly cancel, and the
    # three reported numbers must stay consistent with each other.
    t = ramp_times(1000)
    p = np.sin(2.0 * np.pi * 5.0 * t)
    work = actuator_work.integrate_interval(t, p, DT, t[0], t[-1])
    assert work["w_net"] == pytest.approx(work["w_pos"] + work["w_neg"])
    assert work["w_abs"] == pytest.approx(work["w_pos"] - work["w_neg"])
    assert abs(work["w_net"]) < 0.01 * work["w_abs"]
    assert work["w_pos"] > 0.0
    assert work["w_neg"] < 0.0


def test_constant_positive_power_is_its_own_positive_work():
    t = ramp_times(11)
    p = np.full(t.shape, 3.0)
    work = actuator_work.integrate_interval(t, p, DT, t[0], t[-1])
    assert work["w_pos"] == pytest.approx(3.0 * 10 * DT)
    assert work["w_neg"] == pytest.approx(0.0)
    assert work["w_abs"] == pytest.approx(work["w_pos"])


def test_upward_crossing_time_is_interpolated():
    t = np.array([0.0, 0.001, 0.002, 0.003])
    qvel = np.array([-1.0, -0.5, 0.5, 1.0])
    crossings = actuator_work.upward_zero_crossings(t, qvel)
    assert crossings.shape == (1,)
    assert crossings[0] == pytest.approx(0.0015)


def test_downward_crossings_do_not_count():
    t = np.array([0.0, 0.001, 0.002, 0.003])
    qvel = np.array([1.0, 0.5, -0.5, -1.0])
    assert actuator_work.upward_zero_crossings(t, qvel).shape == (0,)


def test_cycle_rule_rejects_a_too_short_period_and_a_too_small_excursion():
    # A 10 Hz knee velocity over 0.5 s: four upward crossings, 0.1 s apart, every interval long
    # enough and every excursion well above 0.01 rad.
    t = ramp_times(500)
    qvel = np.sin(2.0 * np.pi * 10.0 * t)
    qpos = 0.1 * np.sin(2.0 * np.pi * 10.0 * t)
    cycles, crossings = actuator_work.complete_cycles(t, qpos, qvel, t[0], t[-1])
    assert len(crossings) == 4
    assert len(cycles) == 3
    for cycle in cycles:
        assert cycle["period_s"] == pytest.approx(0.1, abs=1e-2)
        assert cycle["excursion_rad"] > actuator_work.CYCLE_MIN_EXCURSION_RAD

    flat = np.full(t.shape, 0.004)  # 8 mrad peak to peak: below the 0.01 rad test
    cycles_flat, _ = actuator_work.complete_cycles(t, flat, qvel, t[0], t[-1])
    assert cycles_flat == []

    fast = np.sin(2.0 * np.pi * 40.0 * t)  # 25 ms period: below the 0.06 s test
    cycles_fast, _ = actuator_work.complete_cycles(t, 0.1 * fast, fast, t[0], t[-1])
    assert cycles_fast == []


def test_cycles_do_not_overlap_and_are_in_time_order():
    t = ramp_times(500)
    qvel = np.sin(2.0 * np.pi * 8.0 * t)
    qpos = 0.1 * np.sin(2.0 * np.pi * 8.0 * t)
    cycles, _ = actuator_work.complete_cycles(t, qpos, qvel, t[0], t[-1])
    assert cycles
    for earlier, later in zip(cycles, cycles[1:]):
        assert earlier["t_stop"] <= later["t_start"] + 1e-12



def test_no_upward_crossing_does_not_double_count_the_window():
    """A window with no upward crossing has no partials; the whole window is reported once."""
    import numpy as np

    from actuator_work import WorkDof, analyse_branch

    dt = 0.001
    t = np.arange(0.0, 1.0005, dt)
    qvel = -np.ones_like(t)  # never crosses upward
    qpos = np.cumsum(qvel) * dt
    qpos_pre = np.concatenate(([0.0], qpos[:-1]))
    qvel_pre = qvel.copy()
    dof = WorkDof(
        name="knee",
        joint_name_in_model="robot/knee",
        joint_id=0,
        qpos_adr=0,
        dof_adr=0,
        actuator_id=0,
        forcerange=(-120.0, 120.0),
        jnt_range=(0.0, 2.4),
        kp=150.0,
        kd=5.0,
    )
    values = {
        "t_s": t,
        "qpos_knee": qpos,
        "qpos_pre_knee": qpos_pre,
        "qvel_knee": qvel,
        "qvel_pre_knee": qvel_pre,
        "tau_qfrc_actuator_knee": np.full_like(t, 10.0),
        "ctrl_knee": np.zeros_like(t),
        "actuator_force_knee": np.full_like(t, 10.0),
        "qfrc_constraint_jointlimit_knee": np.zeros_like(t),
        "qfrc_constraint_total_knee": np.zeros_like(t),
        "nefc": np.zeros(t.shape, dtype=np.int32),
    }
    result = analyse_branch(values, dof, dt, window=(0.3, 1.0))
    assert result["n_upward_crossings"] == 0
    assert result["leading_partial"]["no_crossing"] is True
    assert result["trailing_partial"]["no_crossing"] is True
    assert result["whole_window"]["w_net"] < 0.0
