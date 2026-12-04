"""Record the mjlab juggle observation for the first control ticks of an episode.

Writes the actor observation (105 wide) plus the ball's plate-frame position and the plate tilt, so
the x2_docker evidence log can be compared term by term.  Uses the same checkpoint the deployed ONNX
was exported from, so a difference cannot come from the weights.
"""

from __future__ import annotations

import argparse
import json

from dataclasses import asdict

import mujoco
import numpy as np
import torch

import mjlab.tasks
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

TASK = "Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle"

TERMS = (
  ("base_ang_vel", 0, 3),
  ("projected_gravity", 3, 6),
  ("joint_pos", 6, 37),
  ("joint_vel", 37, 68),
  ("actions", 68, 99),
  ("command", 99, 102),
  ("ball_pos", 102, 105),
)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--checkpoint", required=True)
  ap.add_argument("--steps", type=int, default=60)
  ap.add_argument("--json-out", required=True)
  args = ap.parse_args()

  cfg = load_env_cfg(TASK, play=True)
  cfg.scene.num_envs = 1
  # A `ball_dropped` termination would reset the episode mid-log and the observation would snap back
  # to the spawn, which looks like a frame error.  The comparison wants one uninterrupted episode.
  cfg.terminations = {}
  cfg.episode_length_s = 30.0
  agent_cfg = load_rl_cfg(TASK)
  device = "cuda:0" if torch.cuda.is_available() else "cpu"
  base = ManagerBasedRlEnv(cfg=cfg, device=device)
  env = RslRlVecEnvWrapper(base, clip_actions=agent_cfg.clip_actions)

  runner_cls = load_runner_cls(TASK)
  runner = (runner_cls or __import__("mjlab.rl", fromlist=["MjlabOnPolicyRunner"]).MjlabOnPolicyRunner)(
    env, asdict(agent_cfg), device=device
  )
  runner.load(args.checkpoint, load_cfg={"actor": True}, strict=True, map_location=device)
  policy = runner.get_inference_policy(device=device)

  sim = base.sim
  model, data = sim.mj_model, sim.data
  site = [i for i in range(model.nsite)
          if "face_center" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, i) or "")][0]
  ball = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ball")

  def as_actor(value):
    """The wrapper returns a TensorDict of observation groups (or a tuple holding one)."""
    if isinstance(value, tuple):
      value = value[0]
    if hasattr(value, "keys") and "actor" in value.keys():
      return value["actor"]
    return value if torch.is_tensor(value) else torch.as_tensor(value, device=device)

  obs_td = env.reset()[0]
  obs = as_actor(obs_td)
  print("obs shape", tuple(obs.shape))

  records = []
  with torch.inference_mode():
    for step in range(args.steps):
      xm = data.site_xmat.cpu().numpy()[0, site].reshape(3, 3)
      xp = data.site_xpos.cpu().numpy()[0, site]
      bp = data.xpos.cpu().numpy()[0, ball]
      nrm = xm[:, 2]
      records.append({
        "step": step,
        "obs": [float(v) for v in np.asarray(obs[0].detach().cpu()).reshape(-1)],
        "ball_world": [float(v) for v in bp],
        "ball_plate": [float(v) for v in (xm.T @ (bp - xp))],
        "plate_tilt_deg": float(np.degrees(np.arccos(min(1.0, float(nrm[2]))))),
        "plate_centre": [float(v) for v in xp],
      })
      with torch.inference_mode():
        actions = policy(obs_td)
      out = env.step(actions)
      obs_td = out[0]
      obs = as_actor(obs_td)

  payload = {
    "task": TASK,
    "checkpoint": args.checkpoint,
    "obs_width": len(records[0]["obs"]),
    "terms": [{"name": n, "start": a, "end": b} for n, a, b in TERMS],
    "joint_names": list(getattr(cfg.scene, "_joint_names", []) or []),
    "step_dt_s": float(cfg.sim.mujoco.timestep * cfg.decimation),
    "records": records,
  }
  json.dump(payload, open(args.json_out, "w"), indent=1)

  first = records[0]
  print(f"steps {len(records)}  obs width {payload['obs_width']}  dt {payload['step_dt_s']*1000:.0f} ms")
  print(f"plate tilt  {', '.join(f'{r['plate_tilt_deg']:.2f}' for r in records[:6])} ...")
  print("ball in the plate frame (x, y, z) m:")
  for r in records[:8]:
    print(f"  step {r['step']:2d}  {np.round(r['ball_plate'], 4)}  tilt {r['plate_tilt_deg']:5.2f}")


if __name__ == "__main__":
  main()
