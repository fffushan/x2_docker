"""Single-joint step response in mjlab: one joint moves, nothing else is disturbed.

Holds the carry pose with gravity off, steps one joint's target by ``--delta`` rad, and records the
joint angle every physics step.  Commanding the actuator directly (``data.ctrl``) instead of going
through ``env.step`` is what makes the intermediate times visible: the env only exposes whole control
frames of 20 substeps.
"""

from __future__ import annotations

import argparse
import json

import mujoco
import numpy as np
import torch

import mjlab.tasks
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

TASK = "Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle"


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--joint", default="right_elbow_joint")
  ap.add_argument("--delta", type=float, default=0.1)
  ap.add_argument("--steps", type=int, default=20)
  ap.add_argument("--out", default="/home/agiuser/projects/x2_docker/tools/obs_compare/step_mjlab.json")
  ap.add_argument("--input", default="/home/agiuser/projects/x2_docker/tools/obs_compare/one_step_input.json")
  args = ap.parse_args()

  pose = json.load(open(args.input))["carry_pose"]

  cfg = load_env_cfg(TASK, play=True)
  cfg.scene.num_envs = 1
  cfg.terminations = {}
  # Keep the reset terms that pin the carry pose; drop the startup randomisations, otherwise the PD
  # gains, inertia, armature and effort limits are not the ones the exported metadata describes.
  for key in list(cfg.events or {}):
    if key.startswith("randomize") or key in ("foot_friction", "encoder_bias", "base_com"):
      cfg.events.pop(key)
  cfg.sim.mujoco.gravity = (0.0, 0.0, 0.0)  # isolates the actuator from gravity and contact load
  env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
  env.reset()

  sim = env.sim
  model, data = sim.mj_model, sim.data
  # actuator -> joint name, and the target it should hold (carry pose, plus the step on one joint)
  actuators = {}
  for a in range(model.nu):
    name = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(model.actuator_trnid[a, 0]))
            or "").replace("robot/", "")
    if name:
      actuators[name] = a
  target = dict(pose)
  target[args.joint] = pose[args.joint] + args.delta

  ctrl = data.ctrl
  for name, a in actuators.items():
    ctrl[0, a] = float(target[name])
  joint = model.joint("robot/" + args.joint if mujoco.mj_name2id(
    model, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + args.joint) >= 0 else args.joint)
  qpos_adr = int(model.jnt_qposadr[joint.id])

  series = []
  others = [n for n in actuators if n != args.joint]
  for step in range(1, args.steps + 1):
    sim.step()
    q = data.qpos.cpu().numpy()[0]
    series.append({
      "step": step,
      "t_s": step * float(model.opt.timestep),
      "q": float(q[qpos_adr]),
      "others_max_abs": float(max(abs(q[int(model.jnt_qposadr[model.joint('robot/' + n).id])])
                                  if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + n) >= 0
                                  else abs(q[int(model.jnt_qposadr[model.joint(n).id])])
                                  for n in others)),
    })

  payload = {
    "side": "mjlab",
    "joint": args.joint,
    "delta": args.delta,
    "timestep": float(model.opt.timestep),
    "actuator": "implicit position servo (ctrl = q_des)",
    "kp": float(model.actuator_gainprm[actuators[args.joint], 0]),
    "kd": float(-model.actuator_biasprm[actuators[args.joint], 2]),
    "q0": float(pose[args.joint]),
    "series": series,
  }
  json.dump(payload, open(args.out, "w"), indent=1)
  print(f"mjlab {args.joint} {args.delta:+.3f} rad, kp {payload['kp']:.1f} kd {payload['kd']:.1f}")
  for row in series[:6] + series[-1:]:
    print(f"  t={row['t_s']*1000:5.1f} ms  dq={row['q']-payload['q0']:+.5f} rad")


if __name__ == "__main__":
  main()
