"""Effective joint inertia and per-body masses along the right arm, both models.

One joint's step response depends on ``M[j,j]`` at that configuration, so this prints the diagonal of
the mass matrix at the carry pose together with the masses of the bodies hanging off the chain.  Used
to attribute the 2x difference in the elbow step response between mjlab and the overlay.
"""

from __future__ import annotations

import argparse
import json
import sys

import mujoco
import numpy as np

CHAIN = (
  "right_shoulder_pitch_link",
  "right_shoulder_roll_link",
  "right_shoulder_yaw_link",
  "right_elbow_link",
  "right_wrist_yaw_link",
  "right_wrist_pitch_link",
  "right_wrist_roll_link",
  "racket_clamp",
  "tennis_racket",
  "ball",
)
JOINTS = (
  "right_shoulder_pitch_joint",
  "right_shoulder_roll_joint",
  "right_shoulder_yaw_joint",
  "right_elbow_joint",
  "right_wrist_yaw_joint",
  "right_wrist_pitch_joint",
  "right_wrist_roll_joint",
)


def report(model, pose, label: str) -> dict:
  data = mujoco.MjData(model)
  base = model.joint("robot/floating_base_joint" if mujoco.mj_name2id(
    model, mujoco.mjtObj.mjOBJ_JOINT, "robot/floating_base_joint") >= 0 else "floating_base_joint")
  data.qpos[model.jnt_qposadr[base.id] : model.jnt_qposadr[base.id] + 7] = [
    0.0, 0.0, 0.6698410651336125, 1.0, 0.0, 0.0, 0.0,
  ]
  for name, value in pose.items():
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
      jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + name)
    if jid >= 0:
      data.qpos[model.jnt_qposadr[jid]] = value
  data.qvel[:] = 0.0
  model.opt.gravity[:] = 0.0
  mujoco.mj_forward(model, data)

  def effective_inertia(dof: int) -> float:
    """M[j, j] through the equation of motion: RNE with unit acceleration on that dof only."""
    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    data.qacc[dof] = 1.0
    tau = np.zeros(model.nv)
    mujoco.mj_rne(model, data, 1, tau)
    return float(tau[dof])

  out = {"label": label, "mass_total": float(model.body_subtreemass[
    mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, CHAIN[3])]), "bodies": {}, "inertia": {}}
  for name in CHAIN:
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if bid < 0:
      bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "robot/" + name)
    if bid >= 0:
      out["bodies"][name] = round(float(model.body_mass[bid]), 5)
  for name in JOINTS:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
      jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + name)
    if jid < 0:
      continue
    dof = int(model.jnt_dofadr[jid])
    out["inertia"][name] = round(effective_inertia(dof), 6)
  return out


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--side", choices=("mjlab", "overlay"), required=True)
  ap.add_argument("--scene", default="/work/x2_docker/sim_model/x2tennis/robot/x2tennis"
                                      "/model_info/scene.xml")
  ap.add_argument("--input", default="/work/x2_docker/tools/obs_compare/one_step_input.json")
  ap.add_argument("--out", default="/work/x2_docker/tools/obs_compare/inertia.json")
  args = ap.parse_args()

  pose = json.load(open(args.input))["carry_pose"]
  if args.side == "overlay":
    model = mujoco.MjModel.from_xml_path(args.scene)
  else:
    import mjlab.tasks
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.tasks.registry import load_env_cfg
    cfg = load_env_cfg("Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle",
                       play=True)
    cfg.scene.num_envs = 1
    for key in list(cfg.events or {}):
      if key.startswith("randomize") or key in ("foot_friction", "encoder_bias", "base_com"):
        cfg.events.pop(key)
    model = ManagerBasedRlEnv(cfg=cfg, device="cuda:0").sim.mj_model

  out = report(model, pose, args.side)
  json.dump(out, open(args.out, "w"), indent=1)
  print("mass_total", out["mass_total"])
  for k, v in out["inertia"].items():
    print(f"  M[{k}] = {v}")


if __name__ == "__main__":
  main()
