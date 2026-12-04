"""Robot-free recorder regressions. No ROS imports or publications."""
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import joint_step_test as step


ROS = 1_800_000_000_000_000_021
MONO = 12_345_678_901


def msg(name, stamp, seq=0, q=1.):
    def clock(t):
        s, ns = divmod(t, 10**9)
        return NS(sec=s, nanosec=ns)
    return NS(header=NS(stamp=clock(stamp), meas_stamp=clock(0), sequence=seq),
              joints=[NS(name=name, position=q, velocity=-q, effort=2*q)])


def fixture(monkeypatch):
    state = step.StateRows(dict.fromkeys(step.GROUPS, 0.))
    monkeypatch.setattr(step.time, 'monotonic_ns', lambda: MONO)
    for group in step.GROUPS:
        state.record(group, msg(group, ROS), ROS, MONO)
    return state


@pytest.mark.parametrize('source_age,callback_age,ok', [
    (20_000_000, 20_000_000, True), (20_000_001, 0, False),
    (0, 20_000_001, False), (100_000_000, 0, False), (-1, 0, False),
])
def test_use_time_boundaries(monkeypatch, source_age, callback_age, ok):
    state = fixture(monkeypatch)
    monkeypatch.setattr(step.time, 'monotonic_ns', lambda: MONO + callback_age)
    assert (state.snapshot(lambda: ROS + source_age)[0] is not None) == ok


def test_rows_keep_both_clocks_and_groups_are_replaced_not_merged(monkeypatch):
    state = fixture(monkeypatch)
    old_pose, _, mapping = state.snapshot(lambda: ROS)
    state.start_s = ROS * 1e-9
    t = ROS + 10_000_123
    state.record('leg', msg('leg', t, 4, 2.), t + 123, MONO)
    row = state.rows[-1]
    assert (row['cb_ros_ns'], row['cb_mono_ns'], row['header_stamp_ns'], row['header_meas_stamp_ns'],
            row['group'], row['header_sequence']) == (t + 123, MONO, t, 0, 'leg', 4)
    assert row['t_mono'] == (t + 123)*1e-9 and row['t_rel'] == row['t_mono'] - state.start_s
    pos, vel, _ = state.snapshot(lambda: t + 123, mapping)
    assert old_pose['leg'] == 1 and pos['leg'] == 2 and vel['leg'] == math.degrees(-2.)
    for bad in (0, t - 1, t + 1000):
        state.record('leg', msg('leg', bad), t, MONO)
        assert state.snapshot(lambda: t + 2000, mapping)[0] is None
    for partial in ([], [msg('arm', t).joints[0]], [msg('leg', t, q=math.nan).joints[0]]):
        m = msg('leg', t)
        m.joints = partial
        state.record('leg', m, t, MONO)
        assert state.snapshot(lambda: t, mapping)[0] is None
    assert sum(state.counts.values()) == len(state.rows)


def test_repeat_does_not_renew_freshness(monkeypatch):
    state = fixture(monkeypatch)
    for g in step.GROUPS:
        state.record(g, msg(g, ROS, 1), ROS, MONO+19_000_000)
    monkeypatch.setattr(step.time, 'monotonic_ns', lambda: MONO+20_000_001)
    assert state.snapshot(lambda: ROS)[0] is None


def test_edge_brackets_correct_group_not_cycle_end():
    now, sent, edges = [100], [], []
    clock = NS(now=lambda: NS(nanoseconds=now[0], to_msg=lambda: None))
    def sink(group, m):
        now[0] += 1
        j = m.joints[0]
        sent.append((group, now[0], j.position, j.stiffness, j.damping))
        now[0] += 100 if group == 'waist' else 1
    pubs = {g: NS(publish=lambda m, group=g: sink(group, m)) for g in step.GROUPS}
    names = {g: [g] for g in step.GROUPS}
    for i, (phase, joint, kp) in enumerate([('to', 'leg', 10.), ('back', 'leg', 10.),
                                           ('to', 'arm', 3.), ('damping', None, 0.)]):
        cmd = dict(mode='damping' if joint is None else 'step', phase=phase, step_index=i,
                   joint=joint, targets=dict.fromkeys(names, float(i)), gains=dict.fromkeys(names, (kp, 2.)))
        step.publish_groups(cmd, names, pubs, clock, lambda: NS(header=NS(), joints=[]), NS, edges,
                            edge=joint is not None)
        if joint:
            e = edges[-1]
            actual = next(val for val in sent[-4:] if val[0] == joint)
            assert e['publish_before_ros_ns'] < actual[1] < e['publish_after_ros_ns'] < now[0]
            assert (e['target'], e['kp'], e['kd']) == actual[2:]
    assert [e['phase'] for e in edges] == ['to', 'back', 'to']
    assert len(sent) == 16


@pytest.mark.parametrize('sign', [-1, 1])
def test_settled_and_commanded_overshoot_are_distinct(sign):
    vals = [0., 0., 10.712] + 19*[8.306]
    def summary(v):
        rows = [{'t_mono': i/10 - .2, 'pos:j': math.radians(sign*q)} for i, q in enumerate(v)]
        return step.summarise(rows, 'j', [(0, 10*sign, 0, 2., 2.)], settle_s=2.)[0]
    row = summary(vals)
    assert row['overshoot_pct'] == pytest.approx(7.12)
    assert row['overshoot_settled_pct'] == pytest.approx(28.97, abs=.01)
    assert summary([0.]*len(vals))['overshoot_settled_pct'] is None
    assert summary([0., 0.] + [-1.]*20)['overshoot_settled_pct'] is None


def test_check_is_ros_free():
    code = ("import sys, runpy; sys.modules.update(rclpy=None, aimdk_msgs=None); "
            "sys.argv = sys.argv[1:]; runpy.run_path(sys.argv[0], run_name='__main__')")
    subprocess.run([sys.executable, '-IS', '-c', code, step.__file__, '--check'], check=True, timeout=10)
