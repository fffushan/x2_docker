"""Torque-pulse identification of joint armature and friction, both models.

The position-step protocols produced overdamped or friction-dominated rings whose parameters were not
separable.  This excites with torque instead: with kp = kd = 0 the joint responds to a pure torque, so

    slope of qd over the pulse  =  (tau_pulse + tau_gravity -+ tau_friction) / I

Two torque levels T and 2T, each in both directions, separate inertia from friction and cancel gravity:

    D  = slope(+T) - slope(-T) = (2T  - 2f)/I
    D2 = slope(+2T) - slope(-2T) = (4T - 2f)/I
    I  = 2T / (D2 - D),      f = T - I*D/2

The reported armature is I minus the apparent inertia A[j,j] that the joint actually accelerates
(Schur complement with the 6 base dofs eliminated), because the runners hold the base with a per-step
kinematic lock rather than a solver constraint.

Usage (overlay, in the container):
  ./x2-dev.sh run 'python3 /work/x2_docker/tools/obs_compare/ident/torque_pulse.py --side overlay'
Usage (mjlab, on the host):
  PYTHONPATH=/home/agiuser/projects/mjlab/src /home/agiuser/projects/mjlab/.venv/bin/python \
      tools/obs_compare/ident/torque_pulse.py --side mjlab
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CARRY_JSON = HERE.parent / "one_step_input.json"
SCHEDULE = HERE / "schedule.json"
OUT = HERE / "out"

PULSE_S = 0.10       # torque on
SETTLE_S = 0.40      # back on position control
REPS = 5
# tau = ALPHA * A[j,j], so every joint reaches slope ~3 rad/s in 0.1 s and moves ~0.15 rad, on both
# models. ALPHA is a rate in 1/s, so the torque scales with whatever inertia the model actually has.
ALPHA = 60.0
TAU_MIN_SLOPE = 3.0  # rad/s reached during the pulse
PULSE_MAX_S = 0.10


def carry():
  payload = json.load(open(CARRY_JSON))
  names = payload["joint_names"]
  return (payload, names, dict(zip(names, payload["kp"], strict=True)),
          dict(zip(names, payload["kd"], strict=True)), payload["carry_pose"])


def apparent_inertia(mujoco, model, qadr, dofadr, base_dofs, joint, qpos_map):
  """A[j,j] = M[j,j] - M[j,B] inv(M[B,B]) M[B,j], M built column by column with RNE (unit qacc)."""
  nv = model.nv
  cols = np.zeros((nv, nv))
  data = mujoco.MjData(model)
  for name, value in qpos_map.items():
    data.qpos[qadr[name]] = value
  gravity = model.opt.gravity.copy()
  model.opt.gravity[:] = 0.0
  data.qvel[:] = 0.0
  mujoco.mj_forward(model, data)
  for dof in range(nv):
    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    data.qacc[dof] = 1.0
    tau = np.zeros(nv)
    mujoco.mj_rne(model, data, 1, tau)
    cols[:, dof] = tau
  model.opt.gravity[:] = gravity
  j = dofadr[joint]
  B = np.array(base_dofs)
  m_bb = cols[np.ix_(B, B)]
  m_jb = cols[j, B]
  return float(cols[j, j] - m_jb @ np.linalg.solve(m_bb, m_jb))


def run_side(args):
  import mujoco
  payload, names, kp, kd, pose = carry()
  schedule = json.load(open(SCHEDULE))

  if args.side == "overlay":
    scene = args.scene or "/work/x2_docker/sim_model/x2tennis/robot/x2tennis/model_info/scene.xml"
    model = mujoco.MjModel.from_xml_path(scene)
    run_warp = False
  else:
    sys.path.insert(0, str(Path("/home/agiuser/projects/mjlab/src")))
    import mjlab.tasks  # noqa: F401
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.tasks.registry import load_env_cfg
    cfg = load_env_cfg("Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle",
                       play=True)
    cfg.scene.num_envs = 1
    cfg.terminations = {}
    for key in list(cfg.events or {}):
      if key.startswith("randomize") or key in ("foot_friction", "encoder_bias", "base_com"):
        cfg.events.pop(key)
    env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
    model = env.sim.mj_model          # CPU model; stepped with plain mujoco, not Warp
    run_warp = False

  prefix = "robot/" if args.side == "mjlab" else ""
  base_joint = model.joint(prefix + "floating_base_joint")
  base_qadr = int(model.jnt_qposadr[base_joint.id])
  base_dofs = list(range(int(model.jnt_dofadr[base_joint.id]),
                         int(model.jnt_dofadr[base_joint.id]) + 6))
  qadr = {n: int(model.jnt_qposadr[model.joint(prefix + n).id]) for n in names}
  dofadr = {n: int(model.jnt_dofadr[model.joint(prefix + n).id]) for n in names}
  # actuator that would otherwise drive each joint
  act = {}
  for a in range(model.nu):
    jn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(model.actuator_trnid[a, 0]))
    if jn:
      act[jn.replace(prefix, "", 1)] = a

  rows = []
  table = []
  for joint in args.joints:
    a_joint = act[joint]
    f_model = float(model.dof_frictionloss[dofadr[joint]])
    apparent = apparent_inertia(mujoco, model, qadr, dofadr, base_dofs, joint, pose)
    # The overlay wrist roll carries 0.3 N.m of Coulomb friction: a purely inertia-scaled torque sits
    # below its own friction and the joint never moves.  Size the pulse above friction and shorten it
    # so the excursion stays near 0.15 rad.
    t_nom = max(5.0 * f_model, ALPHA * apparent)
    pulse_s = min(PULSE_MAX_S, TAU_MIN_SLOPE * apparent / t_nom)

    if args.side == "mjlab":
      model.actuator_gainprm[a_joint, 0] = 0.0
      model.actuator_biasprm[a_joint, 1] = 0.0
      model.actuator_biasprm[a_joint, 2] = 0.0

    def estimate(tag):
      """I_eff and friction per pose from the two torque levels, both directions."""
      i_by_pose, f_by_pose, slopes = [], [], {}
      for pose_idx, patch in enumerate(schedule["joints"][joint]["poses"]):
        target_pose = dict(pose)
        target_pose.update(patch or {})
        for rep in range(REPS):
          for level, tau_mag in ((1, t_nom), (2, 2 * t_nom)):
            for sign in (+1, -1):
              data = mujoco.MjData(model)
              data.qpos[base_qadr:base_qadr + 7] = [
                0.0, 0.0, payload["base_height"], 1.0, 0.0, 0.0, 0.0]
              for n, v in target_pose.items():
                data.qpos[qadr[n]] = v
              data.qvel[:] = 0.0
              mujoco.mj_forward(model, data)
              tau = sign * tau_mag
              ts, qds = [], []
              n_on = max(4, int(round(pulse_s / model.opt.timestep)))
              n_off = int(round(SETTLE_S / model.opt.timestep))
              for k in range(n_on + n_off):
                on = k < n_on
                for n, a in act.items():
                  if n == joint:
                    data.ctrl[a] = 0.0   # the pulse goes through qfrc_applied, once, on both sides
                    continue
                  if args.side == "overlay":
                    pd = kp[n] * (target_pose[n] - data.qpos[qadr[n]]) - kd[n] * data.qvel[dofadr[n]]
                    data.ctrl[a] = float(np.clip(pd, *model.actuator_ctrlrange[a]))
                  else:
                    data.ctrl[a] = float(target_pose[n])
                data.qfrc_applied[dofadr[joint]] = tau if on else 0.0
                mujoco.mj_step(model, data)
                data.qpos[base_qadr:base_qadr + 7] = [
                  0.0, 0.0, payload["base_height"], 1.0, 0.0, 0.0, 0.0]
                data.qvel[base_dofs] = 0.0
                if on:
                  ts.append(k * model.opt.timestep)
                  qds.append(float(data.qvel[dofadr[joint]]))
                  if tag == "meas":
                    rows.append([f"{k * model.opt.timestep:.4f}", rep, level, sign, pose_idx, joint,
                                 f"{data.qpos[qadr[joint]]:.6f}",
                                 f"{data.qvel[dofadr[joint]]:.6f}", f"{tau:.4f}"])
              slopes[(pose_idx, rep, level, sign)] = float(np.polyfit(ts, qds, 1)[0])
        d1 = statistics.median(slopes[(pose_idx, r, 1, +1)] - slopes[(pose_idx, r, 1, -1)]
                               for r in range(REPS))
        d2 = statistics.median(slopes[(pose_idx, r, 2, +1)] - slopes[(pose_idx, r, 2, -1)]
                               for r in range(REPS))
        i_pose = 2 * t_nom / (d2 - d1)
        i_by_pose.append(i_pose)
        f_by_pose.append(t_nom - i_pose * d1 / 2.0)
        if min(abs(v) for v in slopes.values()) < 0.5:
          print(f"  warning: {joint} pose {pose_idx} pulse barely moves the joint, tau {t_nom:.3f}")
      return i_by_pose, f_by_pose

    i_meas, f_meas = estimate("meas")
    # Same protocol with this joint's rotor inertia removed: whatever systematic effects remain (the
    # base lock, the held neighbours, gravity, the friction bookkeeping) are common to both runs and
    # cancel in the difference.  On hardware this is the model prediction the measurement is compared
    # against; here it also proves the subtraction is not hiding an error.
    saved = float(model.dof_armature[dofadr[joint]])
    model.dof_armature[dofadr[joint]] = 0.0
    i_kin, _ = estimate("kin")
    model.dof_armature[dofadr[joint]] = saved

    arm_by_pose = [a - b for a, b in zip(i_meas, i_kin, strict=True)]
    armature = statistics.median(arm_by_pose)
    spread = 100 * (max(arm_by_pose) - min(arm_by_pose)) / abs(armature)
    truth_arm, truth_fric = saved, f_model
    table.append((joint, statistics.median(i_meas), statistics.median(i_kin), armature, truth_arm,
                  100 * (armature - truth_arm) / truth_arm, statistics.median(f_meas), truth_fric,
                  100 * (statistics.median(f_meas) - truth_fric) / truth_fric, spread))
    if args.side == "mjlab":
      model.actuator_gainprm[a_joint, 0] = 1.0
      model.actuator_biasprm[a_joint, 1] = -kp[joint]
      model.actuator_biasprm[a_joint, 2] = -kd[joint]

  OUT.mkdir(parents=True, exist_ok=True)
  path = OUT / f"pulse_{args.side}.csv"
  with open(path, "w") as f:
    f.write(f"# {json.dumps({'side': args.side, 'pulse_s': PULSE_MAX_S, 'reps': REPS, 'alpha': ALPHA, 'tau_min_slope': TAU_MIN_SLOPE})}\n")
    f.write("t,rep,level,sign,pose_idx,joint,q,qd,tau\n")
    for row in rows:
      f.write(",".join(str(x) for x in row) + "\n")

  print(f"\n{args.side}: torque pulse, tau = max(5*friction, {ALPHA}*A[j,j]), "
        f"length capped at {PULSE_MAX_S*1000:.0f} ms for ~{TAU_MIN_SLOPE} rad/s")
  print(f"{'joint':26s} {'I_meas':>8s} {'I_kin':>8s} {'armature':>9s} {'truth':>9s} {'err%':>7s} "
        f"{'spread%':>8s} {'tau_f':>7s} {'truth':>7s} {'err%':>7s}")
  for row in table:
    joint, i_m, i_k, arm, t_arm, e_arm, tf, t_f, e_f, spread = row
    print(f"{joint:26s} {i_m:8.5f} {i_k:8.5f} {arm:9.5f} {t_arm:9.5f} {e_arm:+7.1f} "
          f"{spread:8.1f} {tf:7.4f} {t_f:7.4f} {e_f:+7.1f}")
  print(f"wrote {path}")


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("--side", choices=("overlay", "mjlab"), required=True)
  ap.add_argument("--joints", nargs="+",
                  default=["right_elbow_joint", "right_wrist_roll_joint"])
  ap.add_argument("--scene", default=None)
  run_side(ap.parse_args())
