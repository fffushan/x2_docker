"""Checks for the servo integrator that every fit and every simulator number depends on.

The integrator had a real defect: the RK4 velocity stages `k3q` and `k4q` advanced from `q` instead
of from `q'`.  Nothing caught it, and it silently biased every fitted `omega_n`, every `zeta` and
every simulator comparison.  These tests pin the integrator to closed-form answers for the two cases
that expose it: the transient of a critically damped step, and an equilibrium that must not move.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import joint_step_fit as fit                                             # noqa: E402


def critically_damped(omega, t):
    """Closed-form unit step response of q'' = w^2 (1 - q) - 2 w q', q(0)=q'(0)=0."""
    return 1.0 - (1.0 + omega * t) * np.exp(-omega * t)


@pytest.mark.parametrize("omega", [5.0, 20.0, 60.0])
@pytest.mark.parametrize("t", [0.02, 0.1, 0.3, 1.0])
def test_critically_damped_step_matches_the_closed_form(omega, t):
    q = fit.simulate_coeff(omega * omega, 2.0 * omega, 0.0, 0.0, 1.0, 0.0, 0.0,
                           np.array([t]))[0]
    assert q == pytest.approx(critically_damped(omega, np.array([t]))[0], abs=2e-4)


def test_an_equilibrium_does_not_drift():
    """q = u with q' = 0 is a fixed point: any drift means the integrator is inconsistent."""
    for omega in (2.0, 20.0, 200.0):
        q = fit.simulate_coeff(omega * omega, 2.0 * omega, 0.0, 1.0, 1.0, 1.0, 0.0,
                               np.array([1.0]))[0]
        assert q == pytest.approx(1.0, abs=1e-9)


def test_an_overdamped_target_is_reached_monotonically():
    time = np.arange(0.0, 2.0, 1e-3)
    # zeta = 2, so the approach cannot overshoot and the trajectory must be monotone
    q = fit.simulate_coeff(1000.0, 2 * 2.0 * math.sqrt(1000.0), 0.0, 0.0, 0.25, 0.0, 0.0, time)
    assert q[0] == pytest.approx(0.0)
    assert q[-1] == pytest.approx(0.25, rel=1e-6)
    assert np.all(np.diff(q) >= -1e-12)


def test_overshoot_matches_the_damping_ratio():
    """Peak overshoot of a second-order step is exp(-pi zeta / sqrt(1 - zeta^2))."""
    for zeta in (0.2, 0.4, 0.7):
        omega = 30.0
        time = np.arange(0.0, 2.0, 2e-4)
        q = fit.simulate_coeff(omega * omega, 2 * zeta * omega, 0.0, 0.0, 1.0, 0.0, 0.0, time)
        expected = math.exp(-math.pi * zeta / math.sqrt(1 - zeta * zeta))
        assert float(np.max(q) - 1.0) == pytest.approx(expected, rel=0.02)


def test_a_stiff_guess_stays_stable():
    """The optimiser tries small inertias; the adaptive step must keep that bounded."""
    time = np.arange(0.0, 0.5, 2e-3)
    q = fit.simulate_coeff(2.0e4, 1000.0, 0.0, 0.0, 1.0, 0.0, 0.0, time)
    assert np.all(np.isfinite(q))
    assert float(np.max(np.abs(q))) < 3.0


# ------------------------------------------------------------------ clock alignment

def _synthetic_run(directory, omega_hz=3.0, zeta=0.9, amplitude_deg=5.0):
    """One joint, three steps, states on the same `t_rel` origin as the commands.

    The response is integrated here rather than through `simulate_coeff`, so the fixture is an
    independent ground truth for the whole read -> align -> fit path.
    """
    rate = 500.0
    t = np.arange(0.0, 20.0, 1.0 / rate)
    edges = {5.0: math.radians(amplitude_deg), 9.0: 0.0, 13.0: math.radians(-amplitude_deg)}
    a, b = (2 * math.pi * omega_hz) ** 2, 2 * zeta * 2 * math.pi * omega_hz

    q, qd, target = 0.0, 0.0, 0.0
    trace = np.empty_like(t)
    for k, now in enumerate(t):
        target = edges.get(round(float(now), 3), target)
        trace[k] = q
        h = 1.0 / rate
        k1q, k1v = qd, a * (target - q) - b * qd
        k2q, k2v = qd + 0.5 * h * k1v, a * (target - (q + 0.5 * h * k1q)) - b * (qd + 0.5 * h * k1v)
        k3q, k3v = qd + 0.5 * h * k2v, a * (target - (q + 0.5 * h * k2q)) - b * (qd + 0.5 * h * k2v)
        k4q, k4v = qd + h * k3v, a * (target - (q + h * k3q)) - b * (qd + h * k3v)
        q += h / 6.0 * (k1q + 2 * k2q + 2 * k3q + k4q)
        qd += h / 6.0 * (k1v + 2 * k2v + 2 * k3v + k4v)

    joint = "left_elbow_joint"
    (directory / "states.csv").write_text(
        "t_mono,t_rel,pos:%s\n" % joint
        + "".join("%.6f,%.6f,%.9f\n" % (now + 7.4, now, qv) for now, qv in zip(t, trace)))
    lines = ["t_rel,mode,phase,joint,target,kp,kd,amplitude_deg"]
    for now in np.arange(0.0, 20.0, 0.05):
        u = 0.0
        for edge in sorted(edges):
            if now >= edge:
                u = edges[edge]
        lines.append("%.3f,step,step,%s,%.9f,50.0,3.0,0.0" % (now, joint, u))
    (directory / "commands.csv").write_text("\n".join(lines) + "\n")
    return joint


def test_a_shared_t_rel_origin_is_not_shifted(tmp_path):
    """`t_rel` exists in both files, so the offset is zero and no search may move it.

    Regression for run 20261109T073458Z: the state rows carry `t_rel`, but `find_offset` was always
    given a fixed 5-10 s search.  The best correlation in that window was 0.05, so all 24 joints
    were fitted against a ~7 s shifted window and reported a travel of about -0.1x the command.
    """
    joint = _synthetic_run(tmp_path)
    report = fit.analyse(str(tmp_path), [joint])
    fitted = report["joints"][joint]
    assert fitted["clock_offset_s"] == 0.0
    assert report["clock_offset_source"] == "shared t_rel"
    assert fitted["identified"]["omega_n_hz"] == pytest.approx(3.0, rel=0.05)
    assert fitted["identified"]["zeta"] == pytest.approx(0.9, abs=0.1)
    # the bug symptom, stated as a number: a real step must travel most of its command
    assert abs(np.median([s["travel_deg"] for s in fitted["steps"]])) > 0.8 * 5.0


def test_the_old_fixed_search_window_finds_only_noise(tmp_path):
    """Discriminates the defect: the same fixture correlated inside 5-10 s is useless."""
    joint = _synthetic_run(tmp_path)
    series = fit.read_states(str(tmp_path / "states.csv"))
    cmd = fit.read_commands(str(tmp_path / "commands.csv"))
    lo, hi = fit.joint_blocks(cmd, [joint])[0][1:]
    good = fit.find_offset(cmd, series, joint, lo, hi, search=None)
    bad = fit.find_offset(cmd, series, joint, lo, hi, search=(5.0, 10.0))
    assert good["corr"] > 0.9
    assert bad["corr"] < 0.5
