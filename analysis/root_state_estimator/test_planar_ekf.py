#!/usr/bin/env python3
"""Synthetic-ground-truth tests for the planar EKF.

These tests exercise the implementation against a known truth, which the
recorded capture cannot provide.  Run directly, or under pytest:

    python3 test_planar_ekf.py
"""

from __future__ import annotations

import numpy as np

from planar_ekf import (G, NSTATE, PlanarEkfParams, horizontal_acceleration,
                        quat_to_matrix_wxyz, rot_z, run_filter)

RNG = np.random.default_rng(20261011)


def _rot_z3(yaw: float) -> np.ndarray:
    """3x3 rotation about z, for composing a body-to-world attitude."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _quat_from_matrix(R: np.ndarray) -> np.ndarray:
    """(w, x, y, z) quaternion from a rotation matrix."""
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def simulate(duration=60.0, rate=500.0, uwb_rate=1.0, roll_deg=2.0, pitch_deg=-1.0,
             psi_true=0.7, bias_world=(0.02, -0.015), accel_noise=0.007,
             uwb_noise=0.05, yaw_rate=0.0, seed=1, lever_arm=(0.0, 0.0, 0.0),
             pitch_amplitude_deg=0.0):
    """A level robot moving in the plane, observed by an IMU and a 1 Hz UWB."""
    rng = np.random.default_rng(seed)
    n = int(duration * rate)
    t = np.arange(n) / rate
    # ground-truth horizontal motion, world frame
    a_world = np.column_stack([0.8 * np.sin(0.7 * t), 0.5 * np.cos(0.5 * t)])
    v_world = np.cumsum(a_world, axis=0) / rate
    p_world = np.cumsum(v_world, axis=0) / rate
    yaw = yaw_rate * t
    tilt = np.radians(pitch_deg + pitch_amplitude_deg * np.sin(1.3 * t))
    roll = np.radians(roll_deg)
    R_roll = np.array([[1, 0, 0],
                       [0, np.cos(roll), -np.sin(roll)],
                       [0, np.sin(roll), np.cos(roll)]])
    R_tilt = np.array([np.array([[np.cos(p), 0, np.sin(p)],
                                 [0, 1, 0],
                                 [-np.sin(p), 0, np.cos(p)]]) for p in tilt]) @ R_roll
    R_wb = np.array([_rot_z3(y) for y in yaw]) @ R_tilt                        # body to world
    q_msg = np.array([_quat_from_matrix(R) for R in R_wb])
    # specific force in the body frame: f = R^T (a_world - g_world), plus bias and noise
    a_full = np.column_stack([a_world, np.zeros(n)])
    f_body = np.einsum('nji,nj->ni', R_wb, a_full + np.array([0, 0, G]))
    f_body += rng.normal(0, accel_noise, (n, 3))
    f_body += np.array([bias_world[0], bias_world[1], 0.0])                  # body == world here
    # UWB: planar position in its own frame, 1 Hz, plus a startup burst of stale samples
    stride = int(round(rate / uwb_rate))
    idx = np.arange(0, n, stride)
    offset = np.array([5.0, 5.4])
    lever = np.asarray(lever_arm, dtype=float)
    sensor_world = p_world + np.einsum('nij,j->ni', R_wb, lever)[:, :2] if np.any(lever) else p_world
    p_uwb_true = (rot_z(psi_true) @ sensor_world.T).T + offset     # all samples, UWB frame
    v_uwb_true = (rot_z(psi_true) @ v_world.T).T
    p_uwb = p_uwb_true[idx] + rng.normal(0, uwb_noise, (len(idx), 2))
    t_uwb = t[idx]
    stamps = t_uwb.copy()
    burst = 11
    burst_t = np.zeros(burst)
    burst_p = p_uwb_true[0] + rng.normal(0, uwb_noise, (burst, 2))
    burst_stamps = t_uwb[0] - np.arange(burst, 0, -1) / uwb_rate
    t_all = np.concatenate([burst_t, t_uwb])
    stamp_all = np.concatenate([burst_stamps, stamps])
    p_all = np.concatenate([burst_p, p_uwb])
    order = np.argsort(t_all, kind="stable")
    root_uwb = (rot_z(psi_true) @ p_world.T).T + offset            # root truth in the UWB frame
    return dict(t=t, f_body=f_body, q_msg=q_msg, root_uwb=root_uwb, t_uwb=t_all[order], stamp_uwb=stamp_all[order],
                p_uwb=p_all[order], p_true=p_uwb_true, v_true=v_uwb_true, psi_true=psi_true,
                bias_true=np.array(bias_world), t_uwb_live=t_uwb, uwb_stride=stride)


def _run_case(**kwargs):
    sim = simulate(**kwargs)
    params = PlanarEkfParams(sigma_acc=kwargs.get("sigma_acc", 0.05),
                             sigma_pos=kwargs.get("uwb_noise", 0.05))
    res = run_filter(sim["t"], sim["f_body"], sim["q_msg"], sim["t_uwb"], sim["stamp_uwb"],
                     sim["p_uwb"], params)
    # truth at the recorded sample times
    truth_p = sim.get("root_uwb", sim["p_true"])
    truth_v = sim["v_true"]
    p_err = res.x[:, :2] - truth_p
    v_err = res.x[:, 2:4] - truth_v
    return sim, res, p_err, v_err


def test_lever_arm_is_needed_and_corrected():
    """The UWB measures the sensor, not the root, so a chest-height lever arm
    must be removed.  Ignoring it must be measurably worse."""
    lever = (-0.16, 0.08, 0.45)
    sim = simulate(duration=60.0, lever_arm=lever, pitch_amplitude_deg=8.0)
    good = PlanarEkfParams(sigma_acc=0.05, lever_arm=lever)
    bad = PlanarEkfParams(sigma_acc=0.05, lever_arm=(0.0, 0.0, 0.0))
    res_good = run_filter(sim["t"], sim["f_body"], sim["q_msg"], sim["t_uwb"], sim["stamp_uwb"],
                          sim["p_uwb"], good)
    res_bad = run_filter(sim["t"], sim["f_body"], sim["q_msg"], sim["t_uwb"], sim["stamp_uwb"],
                         sim["p_uwb"], bad)
    m = res_good.t >= 20.0
    root = sim["root_uwb"]
    err_good = np.sqrt((((res_good.x[m, :2] - root[m]) ** 2).sum(axis=1)).mean())
    err_bad = np.sqrt((((res_bad.x[m, :2] - root[m]) ** 2).sum(axis=1)).mean())
    vel_good = np.sqrt((((res_good.x[m, 2:4] - sim["v_true"][m]) ** 2).sum(axis=1)).mean())
    vel_bad = np.sqrt((((res_bad.x[m, 2:4] - sim["v_true"][m]) ** 2).sum(axis=1)).mean())
    print(f"  root position error: lever arm applied {err_good:.4f} m, ignored {err_bad:.4f} m")
    print(f"  root velocity error: lever arm applied {vel_good:.4f} m/s, ignored {vel_bad:.4f} m/s")
    assert err_good < 0.05, f"position error {err_good:.4f} m with the lever arm applied"
    assert err_good < 0.6 * err_bad, "ignoring the lever arm did not make the estimate worse"
    assert vel_good < 0.03, f"velocity error {vel_good:.4f} m/s with the lever arm applied"


def test_gravity_removal_is_exact_on_synthetic_data():
    """The filter's gravity model must invert the simulator's forward model."""
    sim = simulate(duration=2.0, accel_noise=0.0, bias_world=(0.0, 0.0))
    h = np.array([horizontal_acceleration(sim["f_body"][i], sim["q_msg"][i])
                  for i in range(0, 1000, 5)])
    a_true = np.column_stack([0.8 * np.sin(0.7 * sim["t"]), 0.5 * np.cos(0.5 * sim["t"])])
    err = np.abs(h - a_true[::5]).max()
    assert err < 1e-9, f"gravity removal error {err:.3e} m/s^2"


def test_estimator_recovers_position_and_velocity():
    """Steady state, after the frame offset has converged."""
    sim, res, p_err, v_err = _run_case(duration=60.0, yaw_rate=0.0)
    m = res.t >= 20.0
    p_err, v_err = p_err[m], v_err[m]
    p_axis = np.sqrt((p_err ** 2).mean(axis=0))
    v_axis = np.sqrt((v_err ** 2).mean(axis=0))
    print(f"  per-axis position RMS {np.round(p_axis, 4)} m (2D {np.linalg.norm(p_axis):.4f}), "
          f"per-axis velocity RMS {np.round(v_axis, 4)} m/s (2D {np.linalg.norm(v_axis):.4f}), "
          f"max |p_err| {np.linalg.norm(p_err, axis=1).max():.4f} m")
    assert p_axis.max() < 0.04, f"per-axis position RMS {p_axis.max():.4f} m is worse than the 0.05 m measurement noise"
    assert v_axis.max() < 0.02, f"per-axis velocity RMS {v_axis.max():.4f} m/s is too large"


def test_estimator_recovers_the_frame_offset():
    sim, res, _, _ = _run_case(duration=60.0)
    psi_hat = res.x[-1, 6]
    print(f"  psi true {sim['psi_true']:.4f} rad, estimate {psi_hat:.4f} rad, "
          f"sigma {np.sqrt(res.p_diag[-1, 6]):.4f} rad")
    assert abs(psi_hat - sim["psi_true"]) < 0.05, "frame offset did not converge"
    assert np.sqrt(res.p_diag[-1, 6]) < 0.02, "frame offset uncertainty is too large"


def test_estimator_recovers_the_accelerometer_bias():
    sim, res, _, _ = _run_case(duration=60.0)
    b_hat = res.x[-1, 4:6]
    err = np.linalg.norm(b_hat - sim["bias_true"])
    print(f"  bias true {np.round(sim['bias_true'], 4)}, estimate {np.round(b_hat, 4)}, error {err:.4f}")
    assert err < 0.02, f"bias error {err:.4f} m/s^2"


def test_nis_is_consistent():
    sim, res, _, _ = _run_case(duration=60.0)
    nis = res.nis
    print(f"  {nis.size} accepted updates, mean NIS {nis.mean():.3f} (expect ~2), "
          f"rejected {res.nis_rejected.size}, median {np.median(nis):.3f}")
    assert 0.5 < nis.mean() < 6.0, f"mean NIS {nis.mean():.3f} is inconsistent"


def test_stale_startup_burst_is_rejected():
    sim, res, _, _ = _run_case(duration=20.0)
    print(f"  late-dropped {res.rejected_late}, stale-dropped {res.rejected_stale}, "
          f"accepted {res.accepted.size}")
    assert res.rejected_late >= 10, "the stale startup burst was accepted"
    assert res.accepted.size >= 18, "too few UWB samples were accepted"


def test_rotation_does_not_break_the_filter():
    sim, res, p_err, v_err = _run_case(duration=60.0, yaw_rate=0.5)
    m = res.t >= 20.0
    p_axis = np.sqrt((p_err[m] ** 2).mean(axis=0))
    v_axis = np.sqrt((v_err[m] ** 2).mean(axis=0))
    print(f"  rotating robot: per-axis position RMS {np.round(p_axis, 4)} m, "
          f"per-axis velocity RMS {np.round(v_axis, 4)} m/s, "
          f"frame offset estimate {res.x[-1, 6]:.4f} (true {sim['psi_true']:.4f})")
    assert p_axis.max() < 0.06, f"per-axis position RMS {p_axis.max():.4f} m with rotation"


def test_frame_offset_warmup_converges_and_transient_decays():
    """The frame offset is unobservable at rest, so it needs a motion warm-up.

    This test pins that behaviour: the uncertainty must fall quickly, and the
    position error must decay from the warm-up to the steady state.
    """
    sim, res, p_err, v_err = _run_case(duration=60.0)
    sigma = np.sqrt(res.p_diag[:, 6])
    t = res.t
    first_under = np.argmax(sigma < 0.05)
    t_under = t[first_under] if sigma[first_under] < 0.05 else np.inf
    early = np.sqrt((p_err[t < 10.0] ** 2).sum(axis=1).mean())
    late = np.sqrt((p_err[t >= 20.0] ** 2).sum(axis=1).mean())
    print(f"  frame offset sigma < 0.05 rad after {t_under:.2f} s; "
          f"2D position error {early:.4f} m (first 10 s) vs {late:.4f} m (after 20 s)")
    assert t_under < 10.0, "frame offset uncertainty did not converge within 10 s"
    assert late < 0.4 * early, "the warm-up transient did not decay"


def _main() -> int:
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    for fn in tests:
        print(f"[test] {fn.__name__}")
        try:
            fn()
            print("       PASS")
        except AssertionError as exc:
            failed += 1
            print(f"       FAIL: {exc}")
    print(f"\n{len(tests) - failed}/{len(tests)} synthetic tests passed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(_main())
