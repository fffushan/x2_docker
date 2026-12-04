"""One control frame in mjlab, from the pinned carry pose with the shared action.

Loads the juggle env in play mode, resets (the robot is pinned at BAT_CARRY_POSE and the ball at
its spawn), records the joint angles, applies the action from one_step_input.json through the normal
env step, and records the joint angles one control frame later.  Terminations and events are cleared
so nothing resets or perturbs within the frame.
"""

from __future__ import annotations

import argparse
import json

import mujoco
import numpy as np
import torch

import mjlab.tasks
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg

TASK = "Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle"


def joint_positions(model, data) -> dict[str, float]:
  qpos = data.qpos.cpu().numpy()[0]
  out = {}
  for j in range(model.njnt):
    if int(model.jnt_type[j]) != int(mujoco.mjtJoint.mjJNT_HINGE):
      continue
    name = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) or "").replace("robot/", "")
    out[name] = float(qpos[int(model.jnt_qposadr[j])])
  return out


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--input", default="/home/agiuser/projects/x2_docker/tools/obs_compare/one_step_input.json")
  ap.add_argument("--out", default="/home/agiuser/projects/x2_docker/tools/obs_compare/one_step_mjlab.json")
  args = ap.parse_args()

  payload = json.load(open(args.input))
  action = torch.tensor(np.array(payload["action"], dtype=np.float32), device="cuda:0").reshape(1, -1)

  cfg = load_env_cfg(TASK, play=True)
  cfg.scene.num_envs = 1
  cfg.terminations = {}
  cfg.events = {}
  env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device="cuda:0"),
                           clip_actions=load_rl_cfg(TASK).clip_actions)

  env.reset()
  sim = env.unwrapped.sim if hasattr(env, "unwrapped") else env.env.sim
  model = sim.mj_model
  q0 = joint_positions(model, sim.data)
  base0 = sim.data.qpos.cpu().numpy()[0][:7].tolist()

  env.step(action)
  q1 = joint_positions(model, sim.data)
  base1 = sim.data.qpos.cpu().numpy()[0][:7].tolist()

  json.dump({"q0": q0, "q1": q1, "base0": base0, "base1": base1,
             "dt_s": float(cfg.sim.mujoco.timestep * cfg.decimation),
             "decimation": int(cfg.decimation),
             "timestep": float(cfg.sim.mujoco.timestep)}, open(args.out, "w"), indent=1)

  moved = {k: q1[k] - q0[k] for k in q0}
  worst = sorted(moved.items(), key=lambda kv: -abs(kv[1]))[:6]
  print(f"mjlab one frame ({cfg.decimation} x {cfg.sim.mujoco.timestep*1000:.1f} ms):")
  print("  largest joint moves:", [(k, round(v, 4)) for k, v in worst])
  print(f"  base drift {np.round(np.array(base1[:3]) - np.array(base0[:3]), 6)}")


if __name__ == "__main__":
  main()
