"""Pose scan: does moving the joints *after* j change ``M[j, j]``?

``M[j, j]`` is invariant under rotation about joint j's own axis: every downstream body keeps its
distance to that axis.  It changes only when a joint **downstream** of j moves.  A pose scan that
varies ``q_j`` therefore shows nothing, and only the seven-joint chain right_shoulder_pitch ->
right_wrist_roll has enough downstream joints for the pose route.

For each right-arm joint this file sweeps the joints after it over their ``jnt_range`` (staying
``MARGIN`` inside the limits, one grid of ``LEVELS`` values per downstream joint), evaluates
``M[j, j]`` by calling ``mj_rne`` with a unit acceleration on that dof only and gravity off, and
reports min / max / spread.  The sweep is repeated with the tennis ball's mass and inertia zeroed,
because the identification runs take the ball away.  The last joint, ``right_wrist_roll_joint``,
has nothing downstream, so its ``M[j, j]`` is a constant and no pose can separate the armature
from the link inertia; the table says so instead of inventing poses.

Three configurations maximise the spread and are written to ``schedule.json`` as patches on top of
``carry_pose``: the plain carry pose and the configurations with the smallest and the largest
``M[j, j]``.  ``spread % = 100 * (max - min) / min``.  ``spread < SEPARABLE_PCT`` means the pose
route cannot separate the armature: the step response sees only the sum of the inertia and the
armature, so moving the pose has to change the inertia by more than the armature is worth.

This file also holds the helpers both runners import: ``mass_diagonal`` / ``apparent_mass`` (the
inertia the joint actually sees with the base free), ``ring_report`` (the observed period and the
rest detection) and ``report_lines``.  One definition each, so the scan and the runners cannot
drift apart.  Run it in the container:

  python3 /work/x2_docker/tools/obs_compare/ident/scan_poses.py
"""

from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DEFAULT_SCENE = (REPO / "sim_model" / "x2tennis" / "robot" / "x2tennis" / "model_info"
                 / "scene.xml")
DEFAULT_INPUT = HERE.parent / "one_step_input.json"
DEFAULT_SCHEDULE = HERE / "schedule.json"

CHAIN = (
  "right_shoulder_pitch_joint",
  "right_shoulder_roll_joint",
  "right_shoulder_yaw_joint",
  "right_elbow_joint",
  "right_wrist_yaw_joint",
  "right_wrist_pitch_joint",
  "right_wrist_roll_joint",
)
BALL_BODY = "ball"

MARGIN = 0.05          # rad kept inside every jnt_range bound
LEVELS = 5             # grid points per swept downstream joint
SEPARABLE_PCT = 20.0   # spread below this cannot separate armature from link inertia
DELTA = 0.05
APPROACH = 0.10
HOLD_S = 1.2
REPS = 10
SETTLE_S = 0.3
REST_WINDOW_S = 0.1    # the resting value is the mean of the last REST_WINDOW_S
REST_QD = 1e-3         # rad/s; |qd| above this inside the window means it never rested


def joint_id(model, name: str) -> int:
  """Joint id for a bare name, accepting the ``robot/`` prefix mjlab adds."""
  jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
  if jid < 0:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + name)
  if jid < 0:
    raise ValueError(f"joint {name!r} not found in the model")
  return jid


def free_joint_ids(model) -> list[int]:
  return [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]


def write_pose(model, data, pose: dict, base_height: float) -> None:
  """Write the floating base and every named joint into qpos, and zero qvel/qacc.

  ``mj_forward`` is left to the caller: the pose scan overrides downstream joints after this.
  """
  base = free_joint_ids(model)[0]
  adr = int(model.jnt_qposadr[base])
  data.qpos[adr:adr + 7] = [0.0, 0.0, base_height, 1.0, 0.0, 0.0, 0.0]
  for name, value in pose.items():
    data.qpos[int(model.jnt_qposadr[joint_id(model, name)])] = value
  data.qvel[:] = 0.0
  data.qacc[:] = 0.0


def move_ball(model, data, position=(10.0, 0.0, 0.5)) -> bool:
  """Put the free ball 10 m away so it cannot touch the racket. False when there is no ball."""
  frees = free_joint_ids(model)
  if len(frees) < 2:
    return False
  adr = int(model.jnt_qposadr[frees[1]])
  data.qpos[adr:adr + 7] = [position[0], position[1], position[2], 1.0, 0.0, 0.0, 0.0]
  return True


def mass_diagonal(model, data, dof: int) -> float:
  """``M[dof, dof]`` from the equation of motion: RNE with unit acceleration on that dof only.

  The gravity/Coriolis term is measured with ``flg_acc=0`` and subtracted, so the result is the
  same whether or not gravity is on.  With ``qvel = 0`` the Coriolis term is zero.  The armature
  is not part of this number: MuJoCo adds it to the diagonal separately, which is why the step
  response measures the inertia *plus* the armature.
  """
  data.qvel[:] = 0.0
  data.qacc[:] = 0.0
  bias = np.zeros(model.nv)
  mujoco.mj_rne(model, data, 0, bias)
  data.qacc[dof] = 1.0
  tau = np.zeros(model.nv)
  mujoco.mj_rne(model, data, 1, tau)
  return float(tau[dof] - bias[dof])


def full_mass(model, data) -> np.ndarray:
  """The whole joint-space mass matrix, column by column with ``mj_rne``.

  MuJoCo 3.11 on the host has no ``data.qM``; 3.3.7 in the container does, so the column form is
  the one that works on both.  ``nv`` calls, cheap enough for three poses.
  """
  data.qvel[:] = 0.0
  data.qacc[:] = 0.0
  bias = np.zeros(model.nv)
  mujoco.mj_rne(model, data, 0, bias)
  mass = np.empty((model.nv, model.nv))
  tau = np.zeros(model.nv)
  for k in range(model.nv):
    data.qacc[:] = 0.0
    data.qacc[k] = 1.0
    mujoco.mj_rne(model, data, 1, tau)
    mass[:, k] = tau - bias
  data.qacc[:] = 0.0
  return mass


def apparent_mass(model, data, dof: int) -> float:
  """Inertia the joint sees with the floating base free: the 6 base dofs eliminated.

  ``A[j,j] = M[j,j] - M[j,B] inv(M[B,B]) M[B,j]``.  This is the inertia the per-step base lock
  actually leaves in the response: the lock rewrites qpos between 1 ms steps, so within a step the
  base is free and the joint accelerates against the free-floating apparent inertia, not the
  fixed-base one.  ``mass_diagonal`` reports the fixed-base value, which is the scan's quantity.
  """
  mass = full_mass(model, data)
  base = list(range(6))
  return float(mass[dof, dof]
               - mass[dof, base] @ np.linalg.solve(mass[np.ix_(base, base)], mass[base, dof]))


def ring_report(t: np.ndarray, q: np.ndarray, qd: np.ndarray, kp: float, mass: float,
                hold_s: float) -> dict:
  """Read one step response as ``q_inf + A exp(-sigma t) cos(omega_d t + phi)``.

  ``q_inf`` is the mean of the last ``REST_WINDOW_S`` of the hold, and ``rested`` says whether the
  joint was actually quiet there (``|qd| < REST_QD`` throughout).  The inertia comes from the
  **first overshoot**, which is where the signal is strongest and where friction has not yet eaten
  the oscillation:

    ``Mp = |q_peak - q_inf| / |q_inf - q_0|``, ``zeta = -ln(Mp) / sqrt(pi^2 + ln(Mp)^2)``,
    ``omega_d = pi / t_peak``, ``omega_n = omega_d / sqrt(1 - zeta^2)``,
    ``I_eff = kp / omega_n^2``, ``sigma = zeta * omega_n``, period ``= 2*pi/omega_d``.

  That is the same ``I_eff = kp / (omega_d^2 + sigma^2)`` as the ring formula, because
  ``omega_n^2 = omega_d^2 + sigma^2``; it just reads the ring from its first peak instead of from
  zero crossings, which a Coulomb deadband or a slow creep can swallow after one cycle.  A response
  with no overshoot (``Mp < 0.005``) has no usable frequency and returns NaNs.
  """
  t = np.asarray(t, dtype=float)
  q = np.asarray(q, dtype=float)
  qd = np.asarray(qd, dtype=float)
  window = t >= hold_s - REST_WINDOW_S
  q_inf = float(np.mean(q[window]))
  rested = bool(np.all(np.abs(qd[window]) < REST_QD))
  dev = q - q_inf

  at_ms = {}
  for ms in (0, 5, 20, 100):
    at_ms[ms] = float(q[int(np.argmin(np.abs(t - ms * 1e-3)))])

  crossings = []
  for k in range(1, len(t)):
    if dev[k - 1] * dev[k] < 0.0:
      frac = abs(dev[k - 1]) / (abs(dev[k - 1]) + abs(dev[k]))
      crossings.append(t[k - 1] + frac * (t[k] - t[k - 1]))

  # The first overshoot: the first local maximum of |dev| after the response has crossed q_inf.
  peak_t = peak_a = float("nan")
  if crossings:
    k_cross = int(np.argmin(np.abs(t - crossings[0])))
    for k in range(max(k_cross, 1), len(t) - 1):
      a = abs(dev[k])
      if a > 0.0 and a >= abs(dev[k - 1]) and a > abs(dev[k + 1]):
        peak_t, peak_a = t[k], a
        break

  period = sigma = omega = i_eff = armature = zeta = mp = float("nan")
  step = abs(q_inf - float(q[0]))
  if np.isfinite(peak_t) and step > 0.0:
    mp = peak_a / step
    if mp >= 0.005 and peak_t > 0.0:
      zeta = float(-np.log(mp) / np.sqrt(np.pi ** 2 + np.log(mp) ** 2))
      omega_d = float(np.pi / peak_t)
      omega_n = omega_d / float(np.sqrt(1.0 - zeta ** 2))
      period = 2.0 * np.pi / omega_d
      sigma = zeta * omega_n
      omega = omega_n
      i_eff = kp / omega_n ** 2
      armature = i_eff - mass

  return {
    "q0": at_ms[0], "q5": at_ms[5], "q20": at_ms[20], "q100": at_ms[100],
    "q_final": q_inf, "rested": rested, "crossings": len(crossings),
    "peaks": int(np.isfinite(peak_t)), "mp": mp, "zeta": zeta, "peak_ms": 1e3 * peak_t,
    "period_s": period, "sigma": sigma, "omega_d": omega,
    "i_eff": i_eff, "armature": armature,
  }


def summarise(groups: dict, kp: float, masses: list[float], hold_s: float) -> list[dict]:
  """Aggregate ``ring_report`` over the reps of every ``(pose, segment)`` group.

  ``groups`` maps ``(pose_idx, segment)`` to one ``(t, q, qd, base_mm)`` tuple per rep, where
  ``base_mm`` is the largest base displacement in that segment.  Reported values are the mean over
  reps; ``*_std`` is the standard deviation over reps; ``rings`` counts the reps with a period and
  ``n_rested`` the reps that came to rest (``q_final_rested`` is the mean over those alone).
  """
  table = []
  for key in sorted(groups):
    pose_idx, segment = key
    fits = [ring_report(t, q, qd, kp, masses[pose_idx], hold_s)
            for t, q, qd, _ in groups[key]]
    base_mm = [b for _, _, _, b in groups[key]]
    rested = [f["q_final"] for f in fits if f["rested"]]

    def mean(name: str) -> float:
      values = [f[name] for f in fits]
      return float(np.nanmean(values)) if np.any(np.isfinite(values)) else float("nan")

    def std(name: str) -> float:
      values = np.array([f[name] for f in fits], dtype=float)
      return float(np.nanstd(values)) if np.any(np.isfinite(values)) else float("nan")

    table.append({
      "pose": pose_idx, "segment": segment, "n": len(fits),
      "q0": mean("q0"), "q5": mean("q5"), "q20": mean("q20"), "q100": mean("q100"),
      "q_final": mean("q_final"), "q_final_std": std("q_final"),
      "q_final_rested": float(np.mean(rested)) if rested else float("nan"),
      "n_rested": len(rested),
      "xings": min(f["crossings"] for f in fits),
      "peak_ms": mean("peak_ms"), "zeta": mean("zeta"),
      "rings": sum(1 for f in fits if np.isfinite(f["period_s"])),
      "period_ms": 1e3 * mean("period_s"),
      "i_eff": mean("i_eff"), "i_eff_std": std("i_eff"),
      "armature": mean("armature"), "armature_std": std("armature"),
      "i_eff_all": [f["i_eff"] for f in fits],
      "base_mm": max(base_mm) if base_mm else 0.0,
    })
  return table


def report_lines(table: list[dict], kp: float, masses: list[float], n_poses: int) -> list[str]:
  """Formatted per-segment table, the resting offsets and the friction/armature per pose.

  The armature per pose is ``median(I_eff) - A[j,j]`` over every finite per-rep fit at that pose:
  the median because a single creeping segment must not move the answer.
  """
  lines = ["  per-segment response, mean over reps (q in rad, period in ms, base in mm):"]
  lines.append(f"    {'pose':>4s} {'seg':>3s} {'n':>2s} {'rest':>4s} {'q0':>10s} {'q5':>10s} "
               f"{'q20':>10s} {'q100':>10s} {'q_final':>10s} {'xing':>4s} {'peak':>7s} "
               f"{'period':>7s} {'zeta':>5s} {'I_eff':>10s} {'armature':>10s} {'base':>6s}")
  for r in table:
    lines.append(f"    {r['pose']:4d} {r['segment']:>3s} {r['n']:2d} {r['n_rested']:4d} "
                 f"{r['q0']:10.5f} {r['q5']:10.5f} {r['q20']:10.5f} {r['q100']:10.5f} "
                 f"{r['q_final']:10.5f} {r['xings']:4d} {r['peak_ms']:7.1f} "
                 f"{r['period_ms']:7.1f} {r['zeta']:5.2f} {r['i_eff']:10.5f} "
                 f"{r['armature']:10.5f} {r['base_mm']:6.2f}")
  by = {(r["pose"], r["segment"]): r for r in table}
  lines.append("  resting offsets and the gravity-free friction estimate kp*(q_D - q_C)/2 "
               "(rested segments only):")
  for p in range(n_poses):
    c, d = by.get((p, "C")), by.get((p, "D"))
    if c is None or d is None:
      friction = "not measured (free-base control run has no C/D segments)"
    elif np.isfinite(c["q_final_rested"]) and np.isfinite(d["q_final_rested"]):
      friction = f"{kp * (d['q_final_rested'] - c['q_final_rested']) / 2.0:.4f} N*m"
    else:
      friction = "excluded (C or D never rested)"
    fits = [v for r in table if r["pose"] == p for v in r["i_eff_all"] if np.isfinite(v)]
    armature = (f"{float(np.median(fits)) - masses[p]:.5f} (median I_eff {np.median(fits):.5f}"
                f" - A {masses[p]:.5f})") if fits else "not identifiable (no ring)"
    finals = "  ".join(f"{k} {by[(p, k)]['q_final']:.6f}" for k in ("A", "B", "C", "D")
                       if (p, k) in by)
    lines.append(f"    pose {p}: q_final {finals}  friction {friction}  armature {armature}")
  return lines


def sweep(model, data, pose: dict, joint: str, downstream: tuple, configs: list[dict],
          base_height: float) -> np.ndarray:
  """M[j,j] for every downstream configuration, carry pose elsewhere."""
  dof = int(model.jnt_dofadr[joint_id(model, joint)])
  qadr = {n: int(model.jnt_qposadr[joint_id(model, n)]) for n in downstream}
  out = np.empty(len(configs))
  for k, cfg in enumerate(configs):
    write_pose(model, data, pose, base_height)
    for name, value in cfg.items():
      data.qpos[qadr[name]] = value
    mujoco.mj_forward(model, data)
    out[k] = mass_diagonal(model, data, dof)
  return out


def choose_poses(mass: np.ndarray, configs: list[dict]) -> list[int]:
  """Carry pose first, then the smallest and the largest M[j,j]; three distinct indices."""
  i_carry = len(configs) - 1
  i_min = int(np.argmin(mass))
  i_max = int(np.argmax(mass))
  chosen = [i_carry]
  for idx in (i_min, i_max):
    if idx not in chosen:
      chosen.append(idx)
  if len(chosen) < 3:
    # M is flat (no downstream joint) or the carry pose is an extreme: take the configuration
    # closest to the middle of the observed range as the third sample.
    mid = 0.5 * (mass[i_min] + mass[i_max])
    for k in np.argsort(np.abs(mass - mid), kind="stable"):
      if int(k) not in chosen:
        chosen.append(int(k))
        break
  while len(chosen) < 3:
    chosen.append(i_carry)
  return chosen


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--scene", default=str(DEFAULT_SCENE))
  ap.add_argument("--input", default=str(DEFAULT_INPUT))
  ap.add_argument("--out", default=str(DEFAULT_SCHEDULE), help="schedule.json path")
  ap.add_argument("--margin", type=float, default=MARGIN)
  ap.add_argument("--levels", type=int, default=LEVELS)
  args = ap.parse_args()

  payload = json.load(open(args.input))
  pose = payload["carry_pose"]
  base_height = payload["base_height"]

  model = mujoco.MjModel.from_xml_path(args.scene)
  data = mujoco.MjData(model)
  model.opt.gravity[:] = 0.0  # the scan wants the mass matrix alone
  write_pose(model, data, pose, base_height)
  mujoco.mj_forward(model, data)

  ball_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, BALL_BODY)
  ball_mass = float(model.body_mass[ball_id]) if ball_id >= 0 else 0.0
  ball_inertia = model.body_inertia[ball_id].copy() if ball_id >= 0 else None

  print(f"scene {args.scene}")
  print(f"carry pose, base z {base_height:.6f} m, gravity off, margin {args.margin} rad, "
        f"{args.levels} grid points per swept joint")
  print(f"ball body {'found, mass %.4f kg' % ball_mass if ball_id >= 0 else 'not in this scene'}")
  print()

  rows, schedule = [], {}
  for index, joint in enumerate(CHAIN):
    downstream = CHAIN[index + 1:]
    levels = []
    for name in downstream:
      lo, hi = model.jnt_range[joint_id(model, name)]
      levels.append(np.linspace(lo + args.margin, hi - args.margin, args.levels))
    configs = [dict(zip(downstream, values, strict=True))
               for values in itertools.product(*levels)]
    if downstream:
      configs.append({})  # plain carry pose, always the last index

    mass = sweep(model, data, pose, joint, downstream, configs, base_height)
    if ball_id >= 0:
      model.body_mass[ball_id] = 0.0
      model.body_inertia[ball_id] = 0.0
      mass_nb = sweep(model, data, pose, joint, downstream, configs, base_height)
      model.body_mass[ball_id] = ball_mass
      model.body_inertia[ball_id] = ball_inertia
    else:
      mass_nb = mass.copy()

    spread = 100.0 * (mass.max() - mass.min()) / mass.min()
    spread_nb = 100.0 * (mass_nb.max() - mass_nb.min()) / mass_nb.min()
    separable = bool(spread >= SEPARABLE_PCT)
    dof = int(model.jnt_dofadr[joint_id(model, joint)])
    armature = float(model.dof_armature[dof])

    chosen = choose_poses(mass, configs)
    patches = []
    for idx in chosen:
      patch = {name: round(float(value), 6) for name, value in configs[idx].items()}
      patches.append(patch)

    schedule[joint] = {"separable": separable, "poses": patches}
    rows.append({
      "joint": joint, "downstream": downstream, "n_cfg": len(configs),
      "min": mass.min(), "max": mass.max(), "spread": spread,
      "min_nb": mass_nb.min(), "max_nb": mass_nb.max(), "spread_nb": spread_nb,
      "armature": armature, "separable": separable,
      "chosen": chosen, "chosen_mass": [float(mass[k]) for k in chosen],
    })

    note = ""
    if not downstream:
      note = "no joint downstream: M[j,j] is constant, pose route cannot separate armature"
    print(f"{joint}  ({len(downstream)} downstream, {len(configs)} configs)")
    print(f"  M[j,j] min {mass.min():.6f}  max {mass.max():.6f}  spread {spread:6.2f} %  "
          f"armature {armature:.6f}  separable {separable}")
    print(f"  ball removed: min {mass_nb.min():.6f}  max {mass_nb.max():.6f}  "
          f"spread {spread_nb:6.2f} %")
    if note:
      print(f"  NOTE {note}")
    for k, idx in enumerate(chosen):
      print(f"  pose[{k}] M={mass[idx]:.6f}  {json.dumps(patches[k])}")
    print()

  header = (f"{'joint':30s} {'n_cfg':>6s} {'M_min':>9s} {'M_max':>9s} {'spread%':>8s} "
            f"{'noBall_min':>10s} {'noBall_max':>10s} {'spread%':>8s} {'armature':>9s} "
            f"{'separable':>9s}")
  print(header)
  print("-" * len(header))
  for row in rows:
    print(f"{row['joint']:30s} {row['n_cfg']:6d} {row['min']:9.6f} {row['max']:9.6f} "
          f"{row['spread']:8.2f} {row['min_nb']:10.6f} {row['max_nb']:10.6f} "
          f"{row['spread_nb']:8.2f} {row['armature']:9.6f} {str(row['separable']):>9s}")
  print()
  print(f"spread % = 100*(max-min)/min; separable if spread >= {SEPARABLE_PCT:.0f} %; "
        f"armature is the model's dof_armature, which adds to M[j,j] in the step response")
  print("the ball columns equal the ball-present columns because the ball hangs off its own free "
        "joint, so zeroing its mass cannot change an arm M[j,j]; the check confirms that the "
        "runs' ball removal does not touch the quantity being identified")

  out = {
    "delta": DELTA, "approach": APPROACH, "hold_s": HOLD_S, "reps": REPS, "settle_s": SETTLE_S,
    "joints": schedule,
  }
  Path(args.out).write_text(json.dumps(out, indent=1) + "\n")
  print(f"wrote {args.out}")


if __name__ == "__main__":
  main()
