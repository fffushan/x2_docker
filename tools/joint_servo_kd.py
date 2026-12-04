#!/usr/bin/env python3
"""Choose a per-joint simulator ``kd`` from the measured step shapes.

The rule is the one `docs/reports/REPORT-joint-step-response.md` section 4c used for the
four proximal right-arm joints, applied to every joint: hold the simulator's closed-loop
frequency fixed (``kd`` cannot move it), sweep ``kd`` alone, and take the value whose
second-order step response matches the measured steps with the smallest normalised shape
residual. One free parameter, the same objective the two-parameter servo fit uses, so the
answer is the fit's own rather than a formula.

Three routes are reported per joint so the choice is visible:

* ``residual`` -- the sweep above, against the measured steps of that joint.
* ``zeta``     -- ``kd = 2 zeta_run sqrt(kp J_sim)``, i.e. the robot's damping ratio placed
                 on the simulator's inertia.
* ``ratio``    -- ``kd = kd_run_eff / kd_shipped`` times the shipped ``kd``, i.e. the
                 inertia-free ``kd / (2 kp)`` match.

The two formulas agree with the residual route only when the simulator's frequency is
right. Where it is not, they disagree with each other and the residual decides.

Inputs are the fit artefacts of ``tools/joint_step_fit.py``: ``fit.json`` supplies ``kp``,
the simulator inertia and the fitted ``(omega_n, zeta)`` of the robot; the raw run
directory supplies the measured steps, re-extracted here with the same functions, because
``fit.json`` stores only per-step summaries and the residual needs the trajectories.

Example::

    python3 tools/joint_servo_kd.py ~/data/robot234_step \\
        --fit ~/data/robot234_step/fit.json --cache /tmp/steps_right.npz \\
        --json /tmp/kd_right.json

The extraction is cached because reading a 570 MB ``states.csv`` takes minutes and the
sweep itself takes seconds.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import joint_step_fit as jsf  # noqa: E402  (same directory, not a package)

MIN_AMPLITUDE_DEG = 0.9
"""Steps below this are excluded from the block, as in ``analyse``."""

METRIC_AMPLITUDE_DEG = 3.0
"""Shape residual is scored on these steps only: the small ones sit inside stiction."""

_STEP_KEYS = ("q0", "q_ss", "t_meas", "q_meas", "t50", "amplitude_deg")


def extract_steps(run_dir: str, joints: list[str], cache: str | None) -> dict:
  """Per joint: the measured steps the residual needs, plus ``kp`` and shipped ``kd``."""
  if cache and os.path.exists(cache):
    return np.load(cache, allow_pickle=True).item()

  series = jsf.read_states(os.path.join(run_dir, "states.csv"))
  cmd = jsf.read_commands(os.path.join(run_dir, "commands.csv"))
  search = None if series["clock"] == "t_rel" else (5.0, 10.0)
  available = [j for j in joints if j in series and j in set(cmd["joint"])]
  out: dict[str, dict] = {}
  for joint, lo, hi in jsf.joint_blocks(cmd, available):
    aligned = jsf.find_offset(cmd, series, joint, lo, hi, search=search)
    if aligned is None:
      continue
    steps = [
      s
      for s in jsf.steps_of(cmd, series, joint, aligned["offset"])
      if abs(s["amplitude_deg"]) >= MIN_AMPLITUDE_DEG
    ]
    if not steps:
      continue
    big = [s for s in steps if abs(s["amplitude_deg"]) >= METRIC_AMPLITUDE_DEG]
    if not big:
      continue
    out[joint] = {
      "steps": [{k: s[k] for k in _STEP_KEYS} for s in big],
      "kp": float(np.median([s["kp"] for s in steps])),
      "kd_shipped": float(np.median([s["kd"] for s in steps])),
      "clock_offset_s": float(aligned["offset"]),
    }
  if cache:
    with open(cache, "wb") as handle:
      np.save(handle, np.array(out, dtype=object))
  return out


def _residual(steps: list[dict], omega: float, zeta: float) -> float:
  return jsf._shape_residual(steps, omega, zeta)


def sweep_kd(
  steps: list[dict],
  kp: float,
  inertia: float,
  kd_shipped: float,
  lo_factor: float = 0.05,
  hi_factor: float = 20.0,
  coarse: int = 200,
  refine: int = 4,
) -> dict:
  """Minimise the shape residual over ``kd`` alone, with the frequency held at the sim's."""
  omega = math.sqrt(kp / inertia)

  def residual_at(kd: float) -> float:
    zeta = kd / (2.0 * math.sqrt(kp * inertia))
    return _residual(steps, omega, zeta)

  best_kd, best_r = float("nan"), float("inf")
  lo, hi = lo_factor * kd_shipped, hi_factor * kd_shipped
  for _ in range(refine):
    grid = np.linspace(lo, hi, coarse)
    values = [residual_at(kd) for kd in grid]
    index = int(np.argmin(values))
    best_kd, best_r = float(grid[index]), float(values[index])
    step = grid[1] - grid[0]
    lo, hi = best_kd - 2 * step, best_kd + 2 * step
  at_shipped = residual_at(kd_shipped)
  return {
    "kd_opt": best_kd,
    "residual_opt_pct": 100.0 * best_r,
    "residual_shipped_pct": 100.0 * at_shipped,
    "residual_opt_plus10_pct": 100.0 * residual_at(1.10 * best_kd),
    "residual_opt_minus10_pct": 100.0 * residual_at(0.90 * best_kd),
    "saved_pct": (
      100.0 * (at_shipped - best_r) / at_shipped if at_shipped > 0 else float("nan")
    ),
    "omega_sim_rad_s": omega,
    "zeta_at_opt": best_kd / (2.0 * math.sqrt(kp * inertia)),
    "zeta_at_shipped": kd_shipped / (2.0 * math.sqrt(kp * inertia)),
  }


def routes(fit_joint: dict, sim_joint: dict, kp: float, inertia: float) -> dict:
  """The two formula routes, for comparison with the sweep."""
  run = fit_joint["identified"]
  omega_run = 2.0 * math.pi * float(run["omega_n_hz"])
  zeta_run = float(run["zeta"])
  # kd_eff = 2 zeta kp / omega_n, the damping that reproduces the measured ratio.
  kd_run_eff = 2.0 * zeta_run * kp / omega_run
  kd_ratio = kd_run_eff / float(fit_joint["kd"])
  return {
    "run_omega_hz": float(run["omega_n_hz"]),
    "run_zeta": zeta_run,
    "kd_run_eff": kd_run_eff,
    "kd_route_zeta": 2.0 * zeta_run * math.sqrt(kp * inertia),
    "kd_route_ratio": kd_ratio,
  }


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("run_dir", help="run directory holding states.csv and commands.csv")
  parser.add_argument("--fit", required=True, help="fit.json produced by joint_step_fit.py")
  parser.add_argument("--joints", nargs="*", default=None, help="default: every fitted joint")
  parser.add_argument("--cache", default=None, help="npz path to cache the extracted steps")
  parser.add_argument("--json", default=None, help="write the table here")
  parser.add_argument(
    "--inertia-json",
    default=None,
    help="override the simulator inertia per joint, e.g. the racket-held diagonals",
  )
  parser.add_argument(
    "--keep-below-pct",
    type=float,
    default=10.0,
    help="keep the shipped kd unless the sweep saves at least this share of the residual",
  )
  args = parser.parse_args(argv)

  fit = json.load(open(args.fit))
  inertia_override = json.load(open(args.inertia_json)) if args.inertia_json else {}
  joints = args.joints or list(fit["joints"])
  steps = extract_steps(args.run_dir, joints, args.cache)

  rows = {}
  print(
    f"{'joint':26s} {'kp':>6s} {'kd0':>5s} {'sim_hz':>6s} "
    f"{'res0%':>6s} {'kd_opt':>6s} {'res*%':>6s} {'save%':>6s} "
    f"{'zeta*':>6s} {'kd_zeta':>7s} {'kd_ratio':>8s} {'adopt':>6s}"
  )
  for joint in sorted(steps):
    if joint not in fit["joints"] or joint not in fit.get("sim", {}):
      continue
    extracted = steps[joint]
    kp = extracted["kp"]
    inertia = float(
      inertia_override.get(joint, fit["sim"][joint]["inertia_kg_m2"])
    )
    swept = sweep_kd(extracted["steps"], kp, inertia, extracted["kd_shipped"])
    other = routes(fit["joints"][joint], fit["sim"][joint], kp, inertia)
    adopt = (
      swept["kd_opt"]
      if swept["saved_pct"] >= args.keep_below_pct
      else extracted["kd_shipped"]
    )
    rows[joint] = {
      "kp": kp,
      "kd_shipped": extracted["kd_shipped"],
      "inertia_kg_m2": inertia,
      "sim_omega_hz": swept["omega_sim_rad_s"] / (2.0 * math.pi),
      **swept,
      **other,
      "kd_adopted": adopt,
      "n_steps": len(extracted["steps"]),
      "clock_offset_s": extracted["clock_offset_s"],
    }
    print(
      f"{joint:26s} {kp:6.1f} {extracted['kd_shipped']:5.2f} "
      f"{rows[joint]['sim_omega_hz']:6.2f} "
      f"{swept['residual_shipped_pct']:6.1f} {swept['kd_opt']:6.2f} "
      f"{swept['residual_opt_pct']:6.1f} {swept['saved_pct']:6.0f} "
      f"{swept['zeta_at_opt']:6.2f} {other['kd_route_zeta']:7.2f} "
      f"{other['kd_route_ratio']:8.2f} {adopt:6.2f}"
    )

  if args.json:
    with open(args.json, "w") as handle:
      json.dump({"run_dir": os.path.abspath(args.run_dir), "joints": rows}, handle, indent=1)
    print(f"\nwrote {args.json}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
