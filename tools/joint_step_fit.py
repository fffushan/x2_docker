#!/usr/bin/env python3
"""Fit the robot's joint servo from a `joint_step_test.py` run, and compare it with the simulator.

MODEL
    `joint_step_test.py` commands an MIT-mode target `u` with stiffness `kp` and damping `kd`; the
    vendor firmware closes the loop.  To first order the joint obeys

        J q'' = kp (u - q) - kd q' - tau,      i.e.      q'' = a (u - q) - b q' - c

    with `a = alpha kp / J`, `b = alpha kd / J`, `c = tau / J`, `J` the effective joint inertia, and
    `tau` the pose-dependent gravity plus friction torque.  `alpha` is a possible gain scale inside
    the firmware.  This tool fits `a` and `b` per joint from the step responses.

WHAT IS IDENTIFIABLE
    `alpha` and `J` appear only as `alpha/J`, so the fit gives `J/alpha`.  The datum is recovered
    twice -- `kp/a` and `kd/b` -- and the two agree only if the ODE form and the commanded gains are
    both right.  The static torque follows from the measured sag: `tau/alpha = kp (u - q_ss)`.

    The gains used here make the response close to critically damped, so the data pin the *slow*
    behaviour (which is `kd/kp` in the overdamped limit) much better than they pin `J` alone.  The
    report therefore lists the measured 63 % time and rise time next to the fitted parameters, and
    the overshoot, which bounds the damping ratio from below.

ALIGNMENT
    `states.csv` carries `t_rel` (same clock as `commands.csv`) in runs recorded after this tool was
    fixed.  Older runs carry only `t_mono`, whose origin precedes `t_rel`'s by several seconds
    because the subscriptions start before `t_start` is taken; for those the offset is recovered by
    correlating the commanded target with the measured position over the whole joint block.

USAGE
    python3 tools/joint_step_fit.py RUN_DIR [--sim] [--json OUT.json]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys

import numpy as np

PRE_S = 0.10        # seconds of pre-step baseline inside the fit window
POST_S = 0.60       # seconds after the step covered by the fit
GRID_S = 0.002      # residual grid

DEFAULT_JOINTS = ["right_shoulder_pitch_joint", "right_shoulder_roll_joint",
                  "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_yaw_joint",
                  "right_wrist_pitch_joint", "right_wrist_roll_joint"]


# ---------------------------------------------------------------- data loading


def read_states(path):
    """{joint: {"pos": (t, q), "vel": (t, v), "eff": (t, tau)}} plus the clock used for `t`."""
    with open(path) as handle:
        header = handle.readline().rstrip("\n").split(",")
    want = [i for i, name in enumerate(header)
            if name in ("t_rel", "t_mono") or name.startswith(("pos:", "vel:", "eff:"))]
    names = [header[i] for i in want]
    rows = []
    with open(path) as handle:
        handle.readline()
        for line in handle:
            parts = line.rstrip("\n").split(",")
            rows.append([float(parts[i]) if parts[i] else np.nan for i in want])
    data = np.array(rows)
    clock = "t_rel" if "t_rel" in names else "t_mono"
    time = data[:, names.index(clock)]
    series = {"clock": clock, "t0": float(time[0])}
    for prefix in ("pos:", "vel:", "eff:"):
        for index, name in enumerate(names):
            if not name.startswith(prefix):
                continue
            values = data[:, index]
            ok = np.isfinite(values)
            if ok.sum() < 10:
                continue
            series.setdefault(name[4:], {})[prefix[:3]] = (time[ok] - time[0], values[ok])
    return series


def read_commands(path):
    with open(path) as handle:
        rows = list(csv.DictReader(handle))
    return {
        "t": np.array([float(r["t_rel"]) for r in rows]),
        "joint": np.array([r["joint"] for r in rows]),
        "target": np.array([float(r["target"]) for r in rows]),
        "kp": np.array([float(r["kp"]) for r in rows]),
        "kd": np.array([float(r["kd"]) for r in rows]),
    }


# ---------------------------------------------------------------- alignment


def joint_blocks(cmd, joints):
    """[(joint, lo, hi)] -- the span of each joint's commanded block."""
    blocks = []
    for joint in joints:
        mask = cmd["joint"] == joint
        times, targets = cmd["t"][mask], cmd["target"][mask]
        if len(times) < 2:
            continue
        edges = [times[i] for i in range(1, len(times))
                 if abs(targets[i] - targets[i - 1]) > 1e-5]
        if edges:
            blocks.append((joint, min(edges) - 2.5, max(edges) + 2.5))
    blocks.sort(key=lambda b: b[1])
    return blocks


def find_offset(cmd, series, joint, lo, hi, search=(5.0, 10.0)):
    """Clock offset between `commands.csv` and the state rows, by plain correlation.

    No dynamical assumption is involved and the search range is narrower than the three-second step
    period, so the alternating +/- pattern cannot alias.  (Matching plateau levels instead lands
    about 0.3 s late: the rise is fast, the last of the creep is slow, and a plateau window is
    insensitive to a shift of a few tenths of a second.)

    `search=None` means the two files already share an origin, which is the case when the state rows
    carry `t_rel`: the offset is then 0 by construction, and any recovered value would be the servo
    lag masquerading as a clock difference.
    """
    mask = cmd["joint"] == joint
    ct, cu = cmd["t"][mask], cmd["target"][mask]
    t, q = series[joint]["pos"]
    sample = np.arange(lo, hi, 0.02)
    u = np.interp(sample, ct, cu)
    best = None
    offsets = [0.0] if search is None else np.arange(search[0], search[1], 0.005)
    for offset in offsets:
        qq = np.interp(sample + offset, t, q)
        ok = np.isfinite(u) & np.isfinite(qq)
        if ok.sum() < 50:
            continue
        corr = float(np.corrcoef(u[ok], qq[ok])[0, 1])
        if best is None or corr > best["corr"]:
            best = {"corr": corr, "offset": float(offset),
                    "sag": float(np.nanmedian(qq[ok] - u[ok]))}
    if best is not None:
        best["residual_deg"] = float(np.degrees(np.nanstd(
            np.interp(sample + best["offset"], t, q) - u)))
    return best


def steps_of(cmd, series, joint, offset):
    """Per step: the commanded levels, the gains, and the measured trajectory in its own frame.

    The time reference of each step is its own 50 % crossing, not a block-wide clock offset.  The
    crossing is unambiguous (the plateaus on both sides are three seconds long), so it cannot be
    dragged by a slow creep the way a plateau-fit offset is, and the results that matter -- rise
    time, 63 % time, overshoot -- are differences inside one transition.
    """
    mask = cmd["joint"] == joint
    ct, cu = cmd["t"][mask], cmd["target"][mask]
    kp_of, kd_of = cmd["kp"][mask], cmd["kd"][mask]
    t_meas, q_meas = series[joint]["pos"]
    edges = [(ct[i], cu[i - 1], cu[i], kp_of[i], kd_of[i])
             for i in range(1, len(ct)) if abs(cu[i] - cu[i - 1]) > 1e-5]
    out = []
    for k, (edge, u0, u1, kp, kd) in enumerate(edges):
        approx = edge + offset
        limit = edges[k + 1][0] + offset if k + 1 < len(edges) else approx + 3.0
        before = (t_meas > approx - 0.90) & (t_meas < approx - 0.55)
        after = (t_meas > approx + 1.50) & (t_meas < min(limit, approx + 2.45))
        if before.sum() < 3 or after.sum() < 3:
            continue
        q_before = float(np.median(q_meas[before]))
        q_after = float(np.median(q_meas[after]))
        span = q_after - q_before
        if abs(span) < 1e-5:
            continue
        window = (t_meas > approx - 0.60) & (t_meas < approx + 0.90)
        if window.sum() < 5:
            continue
        frac = (q_meas[window] - q_before) / span
        hit = np.where(frac >= 0.5)[0]
        if not len(hit):
            continue
        t50 = float(t_meas[window][hit[0]])
        out.append({
            "edge": edge, "t50": t50, "u0": u0, "u1": u1, "kp": kp, "kd": kd,
            "amplitude_deg": math.degrees(u1 - u0),
            "q0": q_before, "q_ss": q_after, "t_meas": t_meas, "q_meas": q_meas,
        })
    return out


# ---------------------------------------------------------------- the servo model


def simulate_coeff(a, b, c, u0, u1, q0, delay, time, dt=5e-4):
    """q(time) for `q'' = a (u - q) - b q' - c`, RK4, the target stepping to u1 at `delay`."""
    if delay < 0.0:
        raise ValueError("delay must be >= 0: the window before the step is the initial state")
    omega = math.sqrt(max(a, 1e-9))
    dt = min(dt, 0.2 / max(omega, 1.0))

    def accel(t, q, qd):
        u = u1 if t >= delay else u0
        return a * (u - q) - b * qd - c

    q, qd, t, k = q0, 0.0, 0.0, 0
    out = np.empty_like(time)
    # Samples before t = 0 hold the initial state: the model is defined to start there, and the
    # caller passes the pre-step window as negative times.
    while k < len(time):
        while k < len(time) and time[k] <= t:
            out[k] = q
            k += 1
        if k >= len(time):
            break
        h = min(dt, time[k] - t)
        k1q, k1v = qd, accel(t, q, qd)
        k2q, k2v = qd + 0.5 * h * k1v, accel(t + 0.5 * h, q + 0.5 * h * k1q, qd + 0.5 * h * k1v)
        # The first-order form is (q' = v, v' = a), so the *velocity* stages k3q and k4q advance
        # from qd, not from q.  Advancing them from q (as an earlier version did) makes the
        # integrator inconsistent: a critically damped unit step came out 0.34 instead of 0.59 at
        # t = 0.1 s, and a joint already at its equilibrium drifted away from it.
        k3q, k3v = qd + 0.5 * h * k2v, accel(t + 0.5 * h, q + 0.5 * h * k2q, qd + 0.5 * h * k2v)
        k4q, k4v = qd + h * k3v, accel(t + h, q + h * k3q, qd + h * k3v)
        q += h / 6.0 * (k1q + 2 * k2q + 2 * k3q + k4q)
        qd += h / 6.0 * (k1v + 2 * k2v + 2 * k3v + k4v)
        t += h
    return out


def crossings(frac, t):
    """(t10, t63, t90) of a normalised step response; NaN where the response never gets there.

    `frac` is (measured - baseline) / travel, so it approaches +1 whichever way the joint moved.
    """
    out = []
    for level in (0.10, 0.632, 0.90):
        hit = np.where(frac >= level)[0]
        out.append(float(t[hit[0]]) if len(hit) else float("nan"))
    return out


def step_metrics(steps, ident):
    """Per-step measured metrics, plus how well the identified shape reproduces each step.

    All the measured numbers are differences inside one transition (10-90 % rise, 50 %->63 %,
    overshoot), so no clock offset enters.  `shape_rms` is the normalised RMS of the identified
    shape over that step's transition, which is the honest per-step error of the model.
    """
    q_model, t50_model = (_model_shape(ident["omega_n_rad_s"], ident["zeta"])
                          if ident else (np.zeros_like(SHAPE_GRID), float("nan")))
    out = []
    for step in steps:
        span = step["q_ss"] - step["q0"]
        if abs(span) < 1e-6:
            continue
        rel = step["t_meas"] - step["t50"]
        keep = (rel > -0.10) & (rel < 0.50)
        frac = (step["q_meas"][keep] - step["q0"]) / span
        t10, t63, t90 = crossings(frac, rel[keep] * 1e3)
        overshoot = float(np.max(np.sign(span) * (step["q_meas"][keep] - step["q_ss"]))
                          / abs(span) * 100.0)
        rms = float("nan")
        if ident and np.isfinite(t50_model) and keep.sum() > 4:
            model = np.interp(rel[keep] + t50_model, SHAPE_GRID, q_model, left=0.0, right=1.0)
            rms = float(np.sqrt(np.mean((model - frac) ** 2)) * 100.0)
        out.append({
            "step_deg": float(np.degrees(step["u1"] - step["u0"])),
            "travel_deg": float(np.degrees(span)),
            "ratio": float(span / (step["u1"] - step["u0"])) if abs(step["u1"] - step["u0"]) > 1e-9
            else float("nan"),
            "tau_nm": float(step["kp"] * (step["u1"] - step["q_ss"])),
            "t10_ms": t10, "t50_to_t63_ms": t63, "t50_to_t90_ms": t90, "rise_ms": t90 - t10,
            "overshoot_pct": overshoot,
            "peak_speed_rad_s": float(np.max(np.abs(np.gradient(
                step["q_meas"][keep], step["t_meas"][keep])))),
            "shape_rms_pct": rms,
        })
    return out


SHAPE_GRID = np.arange(0.0, 1.2, 5e-4)


def bandwidth_hz(omega_n, zeta):
    """-3 dB bandwidth of `wn^2 / (s^2 + 2 zeta wn s + wn^2)`, in Hz.

    `omega_n` alone is NOT a bandwidth.  For zeta >> 1 the natural frequency rises while the
    dominant pole moves down, so two joints can differ 3.5x in `omega_n` and still pass the same
    band.  Bandwidth and rise time are the comparable quantities; `omega_n` is not.
    """
    if not np.isfinite(omega_n) or omega_n <= 0:
        return float("nan")
    q = 1.0 - 2.0 * zeta * zeta
    return omega_n * math.sqrt(q + math.sqrt(q * q + 1.0)) / (2 * math.pi)


def slow_pole_hz(omega_n, zeta):
    """Dominant pole magnitude in Hz: what actually sets the settling when zeta > 1."""
    if not np.isfinite(omega_n) or omega_n <= 0:
        return float("nan")
    if zeta <= 1.0:
        return omega_n / (2 * math.pi)
    return omega_n * (zeta - math.sqrt(zeta * zeta - 1.0)) / (2 * math.pi)


def _model_shape(omega, zeta):
    """Normalised step response and the time at which it reaches 50 %."""
    q = simulate_coeff(omega * omega, 2.0 * zeta * omega, 0.0, 0.0, 1.0, 0.0, 0.0, SHAPE_GRID)
    hit = np.where(q >= 0.5)[0]
    return q, (float(SHAPE_GRID[hit[0]]) if len(hit) else float("nan"))


def _shape_residual(steps, omega, zeta, half=0.50):
    """RMS of the normalised shapes, each step aligned on its own measured 50 % crossing.

    The onset of each step is therefore free, without being a fitted parameter: the model's 50 %
    crossing is put on the measured one.  Everything compared is a shape, so neither the clock
    offset nor the placement of the command edge enters.  All amplitudes count equally, because each
    residual is normalised by that step's travel.
    """
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        q, t50_model = _model_shape(omega, zeta)
    if not np.isfinite(t50_model):
        return float("inf")
    total, count = 0.0, 0
    # The ridge below probes stiff, lightly damped pairs, where the integrator overflows.  Those
    # cells are hopeless by construction, so the residual is allowed to reach infinity quietly
    # instead of printing one warning per cell into the middle of the report.
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        for step in steps:
            span = step["q_ss"] - step["q0"]
            if abs(span) < 1e-4:
                continue
            rel = step["t_meas"] - step["t50"]
            keep = (rel > -0.10) & (rel < half)
            if keep.sum() < 5:
                continue
            measured = (step["q_meas"][keep] - step["q0"]) / span
            model = np.interp(rel[keep] + t50_model, SHAPE_GRID, q, left=0.0, right=1.0)
            total += float(np.sum((model - measured) ** 2))
            count += int(keep.sum())
    if not np.isfinite(total):
        return float("inf")
    return math.sqrt(total / count) if count else float("inf")


def identify(steps, kp, kd, min_amplitude_deg=3.0, ridge_factor=1.15):
    """Shape-only identification of `omega_n` and `zeta`, with the residual ridge.

    A second-order response to a position step has one shape, fixed by two numbers.  Those two are
    identified here by minimising the normalised shape residual over all the steps of the block at
    once, with each step aligned on its own 50 % crossing.

    The ridge matters: with these gains the data do not pin a point.  `ridge` lists every
    `(zeta, omega_n)` whose residual is within `ridge_factor` of the best, so the spread is visible
    instead of one number pretending to be an estimate.

    `overshoot_pct` is the measured overshoot, and `model_overshoot_pct` is what the fitted pair
    predicts.  When the second is larger than the first, the real response has a slower final
    approach than a second-order system with that damping -- friction and creep, not more damping.
    """
    use = [s for s in steps if abs(s["amplitude_deg"]) >= min_amplitude_deg]
    if not use:
        return {}
    rows = []
    for zeta in np.geomspace(0.2, 20.0, 34):
        best = None
        for omega in np.geomspace(1.0, 400.0, 50):
            r = _shape_residual(use, omega, zeta)
            if best is None or r < best[0]:
                best = (r, omega)
        for omega in np.linspace(max(0.5, best[1] * 0.8), best[1] * 1.25, 19):
            r = _shape_residual(use, omega, zeta)
            if r < best[0]:
                best = (r, omega)
        rows.append((float(zeta), float(best[1]), float(best[0])))
    rms_min = min(r[2] for r in rows)
    zeta, omega, rms = min(rows, key=lambda r: r[2])
    ridge = [(z, w) for (z, w, e) in rows if e <= ridge_factor * rms_min]
    shape = _model_shape(omega, zeta)[0]
    return {
        "omega_n_rad_s": omega, "omega_n_hz": omega / (2 * math.pi), "zeta": zeta,
        "shape_rms": rms,
        "bandwidth_hz": bandwidth_hz(omega, zeta), "slow_pole_hz": slow_pole_hz(omega, zeta),
        "j_eff_kg_m2": kp / (omega * omega),
        "kd_eff_nm_s_rad": 2.0 * zeta * kp / omega,
        "ridge_zeta": [min(r[0] for r in ridge), max(r[0] for r in ridge)],
        "ridge_omega_n_hz": [min(r[1] for r in ridge) / (2 * math.pi),
                             max(r[1] for r in ridge) / (2 * math.pi)],
        "model_overshoot_pct": 100.0 * max(0.0, float(np.max(shape)) - 1.0),
        "ridge": [[r[0], r[1] / (2 * math.pi), r[2]] for r in rows],
    }


# ---------------------------------------------------------------- the simulator


def _group_armature(constants, joint):
    """Armature mjlab applies for this joint, from the actuator group that matches it."""
    try:
        import re
        for cfg in constants.X2_ACTUATOR_GROUPS.values():
            for pattern in getattr(cfg, "target_names_expr", ()) or ():
                if re.fullmatch(pattern.lstrip("^").rstrip("$"), joint):
                    return float(cfg.armature)
    except Exception:
        pass
    return None


def sim_reference(joints, carry_only=True, pose=None, gains=None):
    """The training simulator's servo, from the mjlab X2 model: J, omega_n, zeta, and its shape.

    Two provenance points matter and are printed with the numbers:

    * `mj_fullM` already returns the joint-space inertia **including armature**.  Adding
      `dof_armature` again inflates every joint: 0.208 -> 0.238 kg m2 at the shoulder, 0.035 -> 0.065
      at the wrist.  So `J` is taken from the mass matrix alone.
    * the armature that matters is the per-group one in `X2_ACTUATOR_GROUPS` (reflected rotor inertia:
      4.951e-3 kg m2 on the PFP-59 arm joints, 8.09e-4 on the PFP-41 wrist), because mjlab passes
      `cfg.armature` into the actuator when it builds a scene.  The asset XML carries a 0.03 kg m2
      placeholder on every joint; both variants are reported, and the group one is the estimate of
      the training model.

    `pose` overrides the joint configuration the inertia is taken at, and `gains` overrides the
    `(kp, kd)` pair per joint.  The defaults are the right-arm carry pose and the vendor arm gains,
    which is what the original right-arm comparison used.  For a whole-robot run, pass the carry pose
    from the config and the gains the robot was actually commanded with, so the two sides of the
    comparison differ only in the plant.

    The shape is integrated with the same `simulate_coeff`, and `t50_to_t63_ms` is measured from the
    actual 50 % crossing, not from a midpoint of the 10 % and 90 % crossings.
    """
    try:
        import mujoco
        from mjlab.asset_zoo.robots.agibot_x2 import x2_constants as constants
    except Exception as exc:                                     # pragma: no cover
        print("sim reference unavailable: %s" % exc)
        return {}
    carry = {"right_shoulder_pitch_joint": -1.0181, "right_shoulder_roll_joint": -0.3819,
             "right_shoulder_yaw_joint": -0.4637, "right_elbow_joint": -1.0509,
             "right_wrist_yaw_joint": 1.3, "right_wrist_pitch_joint": 0.0,
             "right_wrist_roll_joint": 0.3}
    if pose:
        carry = dict(pose)
    gains = dict(gains or {
        "right_shoulder_pitch_joint": (50.0, 3.0), "right_shoulder_roll_joint": (50.0, 3.0),
        "right_shoulder_yaw_joint": (50.0, 3.0), "right_elbow_joint": (50.0, 3.0),
        "right_wrist_yaw_joint": (20.0, 2.0), "right_wrist_pitch_joint": (20.0, 2.0),
        "right_wrist_roll_joint": (20.0, 2.0)})
    model = mujoco.MjModel.from_xml_path(str(constants.X2_XML))
    data = mujoco.MjData(model)
    if carry_only or pose:
        for name, value in carry.items():
            data.qpos[model.jnt_qposadr[
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]] = value
    mujoco.mj_forward(model, data)
    mass = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, mass)
    out = {}
    for name in joints:
        if name not in gains:
            continue
        kp, kd = gains[name]
        try:
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        except Exception:
            joint_id = -1
        if joint_id < 0:
            continue
        dof = model.jnt_dofadr[joint_id]
        xml_armature = float(model.dof_armature[dof])   # already inside the mass matrix
        group_armature = _group_armature(constants, name)
        inertia = float(mass[dof, dof])                 # XML variant
        inertia_group = inertia - xml_armature + (group_armature if group_armature
                                                 else xml_armature)
        a, b = kp / inertia_group, kd / inertia_group
        time = np.arange(0.0, 2.0, 5e-4)
        q = simulate_coeff(a, b, 0.0, 0.0, 1.0, 0.0, 0.0, time)
        frac = q
        t10, t63, t90 = crossings(frac, time * 1e3)
        t50 = float(time[np.where(frac >= 0.5)[0][0]] * 1e3)
        omega = math.sqrt(a)
        zeta = b / (2.0 * omega)
        out[name] = {
            "inertia_kg_m2": inertia_group,
            "inertia_xml_kg_m2": inertia,
            "armature_xml_kg_m2": xml_armature,
            "armature_group_kg_m2": group_armature,
            "omega_n_hz": omega / (2 * math.pi), "zeta": zeta,
            "bandwidth_hz": bandwidth_hz(omega, zeta), "slow_pole_hz": slow_pole_hz(omega, zeta),
            "t10_ms": t10, "t50_ms": t50, "t63_ms": t63, "t90_ms": t90,
            "rise_ms": t90 - t10, "t50_to_t63_ms": t63 - t50,
            "overshoot_pct": float(100.0 * max(0.0, np.max(frac) - 1.0)),
            "overshoot_analytic_pct": (float(100.0 * np.exp(-math.pi * zeta /
                                                           math.sqrt(1 - zeta * zeta)))
                                       if zeta < 1 else 0.0),
        }
    return out


# ---------------------------------------------------------------- the report


def analyse(run_dir, joints, min_amplitude_deg=0.9, with_sim=False):
    series = read_states(os.path.join(run_dir, "states.csv"))
    cmd = read_commands(os.path.join(run_dir, "commands.csv"))
    available = [j for j in joints if j in series and j in set(cmd["joint"])]
    report = {"run": os.path.abspath(run_dir), "clock": series["clock"], "joints": {}}
    # A run whose state rows carry `t_rel` needs no offset recovery: both files were stamped by one
    # process clock.  Searching anyway finds the servo lag (0.17 s on run 20261109T073458Z) as if it
    # were a clock difference, and the earlier fixed 5-10 s window did worse -- the best correlation
    # inside it was 0.05, so all 24 joints were fitted against a ~7 s shifted window, reported travel
    # of about -0.1x the command, and read as dead joints.  Keep the search for the older runs that
    # carry only `t_mono`.
    search = None if series["clock"] == "t_rel" else (5.0, 10.0)
    report["clock_offset_source"] = "shared t_rel" if search is None else "correlation search"
    for joint, lo, hi in joint_blocks(cmd, available):
        aligned = find_offset(cmd, series, joint, lo, hi, search=search)
        if aligned is None:
            continue
        steps = [s for s in steps_of(cmd, series, joint, aligned["offset"])
                 if abs(s["amplitude_deg"]) >= min_amplitude_deg]
        if not steps:
            continue
        kp = float(np.median([s["kp"] for s in steps]))
        kd = float(np.median([s["kd"] for s in steps]))
        ident = identify(steps, kp, kd)
        if not ident:
            continue
        per_step = step_metrics(steps, ident)
        big = [x for x in per_step if abs(x["step_deg"]) >= 3.0]
        rise_med = float(np.nanmedian([x["rise_ms"] for x in big])) if big else float("nan")
        over_med = float(np.nanmedian([x["overshoot_pct"] for x in big])) if big else float("nan")
        report["joints"][joint] = {
            "identified": ident,
            "clock_offset_s": aligned["offset"], "clock_corr": aligned["corr"],
            "sag_deg": math.degrees(aligned["sag"]),
            "offset_residual_deg": aligned.get("residual_deg", float("nan")),
            "kp": kp, "kd": kd,
            "kd_over_kp_ms": 1000.0 * kd / kp,
            "tau_static_nm": float(np.median([s["tau_nm"] for s in per_step])),
            "t50_to_t63_ms": float(np.nanmedian([s["t50_to_t63_ms"] for s in per_step])),
            "rise_ms": rise_med,
            "overshoot_pct": float(np.nanmedian([s["overshoot_pct"] for s in per_step])),
            "shape_rms_pct": float(np.nanmedian([s["shape_rms_pct"] for s in per_step])),
            "peak_speed_rad_s": float(np.median([s["peak_speed_rad_s"] for s in per_step]))
            if per_step else float("nan"),
            "effort_reported": bool("eff" in series[joint]
                                    and np.nanmax(np.abs(series[joint]["eff"][1])) > 1e-6),
            "steps": per_step,
        }
    if with_sim:
        report["sim"] = sim_reference(list(report["joints"]))
    return report


def print_report(report):
    print("run %s   (clock %s)" % (report["run"], report["clock"]))
    print("\nidentified shape of the servo   q'' = wn^2 (u-q) - 2 zeta wn q' - c")
    print("J and alpha appear only as J/alpha; the ridge gives every pair within 15 % of the best")
    head = ("%-26s %4s %4s %7s %6s %8s %8s %9s %8s %9s" %
            ("joint", "kp", "kd", "wn Hz", "zeta", "BW Hz", "slow Hz", "J/alpha", "shape RMS",
             "ridge zeta"))
    print(head)
    print("-" * len(head))
    for joint, r in report["joints"].items():
        x = r["identified"]
        print("%-26s %4.0f %4.1f %7.2f %6.2f %8.2f %8.2f %9.4f %7.2f%% %3.2f-%.2f" % (
            joint, r["kp"], r["kd"], x["omega_n_hz"], x["zeta"], x["bandwidth_hz"],
            x["slow_pole_hz"], x["j_eff_kg_m2"], 100 * x["shape_rms"], x["ridge_zeta"][0],
            x["ridge_zeta"][1]))
    print("\nridge in omega_n (Hz) for the same pairs")
    for joint, r in report["joints"].items():
        x = r["identified"]
        print("  %-26s %.2f - %.2f" % (joint, x["ridge_omega_n_hz"][0], x["ridge_omega_n_hz"][1]))
    print("\nmeasured, from the |step| >= 3 deg transitions (offset-free differences)")
    head2 = ("%-26s %10s %9s %11s %10s %10s %9s" %
             ("joint", "t50->t63", "rise ms", "peak speed", "overshoot", "model ov", "tau static"))
    print(head2)
    for joint, r in report["joints"].items():
        print("%-26s %10.1f %9.1f %8.2frad/s %9.1f%% %9.1f%% %8.2fNm" % (
            joint, r["t50_to_t63_ms"], r["rise_ms"], r["peak_speed_rad_s"], r["overshoot_pct"],
            r["identified"]["model_overshoot_pct"], r["tau_static_nm"]))
    if "sim" in report:
        print("\nsimulator, same gains and the same servo form (mjlab X2 mass matrix + armature)")
        print("%-26s %9s %9s %7s %6s %8s %8s %9s %10s %9s" %
              ("joint", "J group", "armature", "w Hz", "zeta", "BW Hz", "slow Hz", "rise ms",
               "overshoot", "J/alpha / J"))
        for joint, r in report["sim"].items():
            mine = report["joints"].get(joint, {}).get("identified", {}).get("j_eff_kg_m2")
            ratio = (mine / r["inertia_kg_m2"]) if mine else float("nan")
            print("%-26s %9.4f %9.4f %7.2f %6.2f %8.2f %8.2f %9.1f %9.1f%% %9.2f" % (
                joint, r["inertia_kg_m2"], r.get("armature_group_kg_m2") or float("nan"),
                r["omega_n_hz"], r["zeta"], r["bandwidth_hz"], r["slow_pole_hz"], r["rise_ms"],
                r["overshoot_pct"], ratio))
    print("\nper step (shape RMS is the normalised residual of the identified shape on that step)")
    for joint, r in report["joints"].items():
        print("  %s" % joint)
        for step in r["steps"]:
            print("    %+6.2f deg  travel %+6.2f (%5.2f x)  rise %6.1f ms  overshoot %6.1f%%"
                  "  tau %+6.3f Nm  rms %5.2f%%" % (
                      step["step_deg"], step["travel_deg"], step["ratio"], step["rise_ms"],
                      step["overshoot_pct"], step["tau_nm"], step["shape_rms_pct"]))


def load_pose(path):
    """`joint_default.pose` from a controller config, as the step tool read it on the robot."""
    import joint_step_test
    return joint_step_test.carry_pose_from_config(path)


def add_sim_block(path, pose_config, joints=None):
    """Refresh `sim` in an existing fit.json from one pose and the gains the run used.

    A whole-robot fit takes minutes, and the simulator reference does not depend on the fit: it needs
    the joint configuration, `kp`/`kd`, and the model.  So the block can be rebuilt from the stored
    report -- the gains come from the run's own commanded values, not from a hard-coded table.
    """
    report = json.load(open(path))
    wanted = list(joints or report["joints"])
    gains = {}
    for name in wanted:
        info = report["joints"].get(name)
        if info and info.get("kp") and info.get("kd"):
            gains[name] = (float(info["kp"]), float(info["kd"]))
    pose = load_pose(pose_config)
    sim = sim_reference(wanted, pose=pose, gains=gains)
    report["sim"] = sim
    report["sim_provenance"] = {
        "model": "mjlab X2 XML via x2_constants.X2_XML",
        "pose": str(pose_config), "pose_joints": len(pose),
        "gains": "this run's commanded kp/kd per joint",
        "armature": "per-group X2_ACTUATOR_GROUPS; mj_fullM already includes armature",
    }
    with open(path, "w") as handle:
        json.dump(report, handle, indent=1)
    header = "%-27s %8s %6s %8s %6s %7s %7s" % ("joint", "sim f_n", "sim z", "run f_n",
                                               "run z", "sim J", "run J/a")
    print("simulator against the fitted robot, same gains, same pose")
    print(header)
    for name in wanted:
        s = sim.get(name)
        r = report["joints"].get(name, {}).get("identified", {})
        if not s:
            print("%-27s  not in the model" % name)
            continue
        print("%-27s %8.2f %6.2f %8.2f %6.2f %7.4f %7.4f" % (
            name, s["omega_n_hz"], s["zeta"], r.get("omega_n_hz", float("nan")),
            r.get("zeta", float("nan")), s["inertia_kg_m2"], r.get("j_eff_kg_m2", float("nan"))))
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", help="directory with states.csv and commands.csv")
    parser.add_argument("--joints", nargs="*", default=None,
                        help="joints to fit (default: the seven right-arm joints of the first run)")
    parser.add_argument("--min-amplitude-deg", type=float, default=0.9,
                        help="ignore steps smaller than this: they sit inside stiction")
    parser.add_argument("--sim", action="store_true",
                        help="also integrate the training simulator's servo for the same gains")
    parser.add_argument("--json", help="write the report as JSON here")
    parser.add_argument("--sim-only", action="store_true",
                        help="refresh `sim` in an existing --json report; no refit")
    parser.add_argument("--pose-config",
                        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                             "x2_controller", "x2_rl_deploy_controller", "config",
                                             "hardware", "x2_tennis_hardware.yaml"),
                        help="controller config whose joint_default.pose is the tested posture")
    args = parser.parse_args(argv)
    if args.sim_only:
        path = args.json or os.path.join(args.run, "fit.json")
        add_sim_block(path, args.pose_config, args.joints or None)
        return 0
    report = analyse(args.run, args.joints or DEFAULT_JOINTS, args.min_amplitude_deg, args.sim)
    print_report(report)
    if args.json:
        with open(args.json, "w") as handle:
            json.dump(report, handle, indent=1)
        print("\nwrote %s" % args.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
