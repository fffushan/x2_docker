"""One control frame in the x2_docker overlay model, from the same state and action.

Kinematic start: the joint angles are written straight into qpos (no PD settling), which is what the
training reset does.  Then the action is applied the way the controller applies it: position target
``default + action_scale * action``, torques ``kp * (target - q) - kd * qd``, recomputed every 2 ms
(the controller's 500 Hz control loop, ``inertia``-free PD through the model's torque motors).

Runs inside the container, where MuJoCo 3.3.7 matches the vendor simulator.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np


def main() -> None:
  here = Path(__file__).resolve().parent
  ap = argparse.ArgumentParser()
  ap.add_argument("--input", default=str(here / "one_step_input.json"))
  ap.add_argument("--scene", default=str(here.parents[1] / "sim_model" / "x2tennis" / "robot"
                                          / "x2tennis" / "model_info" / "scene.xml"))
  ap.add_argument("--out", default=str(here / "one_step_overlay.json"))
  ap.add_argument("--control-period-s", type=float, default=0.002)
  args = ap.parse_args()

  payload = json.load(open(args.input))
  names = payload["joint_names"]
  target = {n: payload["default_joint"][i] + payload["action"][i] * payload["action_scale"][i]
            for i, n in enumerate(names)}
  kp = dict(zip(names, payload["kp"], strict=True))
  kd = dict(zip(names, payload["kd"], strict=True))
  carry = payload["carry_pose"]

  model = mujoco.MjModel.from_xml_path(args.scene)
  data = mujoco.MjData(model)

  base = model.joint("floating_base_joint").id
  data.qpos[model.jnt_qposadr[base] : model.jnt_qposadr[base] + 7] = [
    0.0, 0.0, payload["base_height"], 1.0, 0.0, 0.0, 0.0,
  ]
  qadr = {n: model.jnt_qposadr[model.joint(n).id] for n in names}
  for n, v in carry.items():
    data.qpos[qadr[n]] = v
  data.qvel[:] = 0.0
  mujoco.mj_forward(model, data)

  act = {}
  for a in range(model.nu):
    jn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(model.actuator_trnid[a, 0]))
    if jn in qadr:
      act[jn] = a

  q0 = {n: float(data.qpos[qadr[n]]) for n in names}
  base0 = data.qpos[:7].copy().tolist()

  dt = model.opt.timestep
  steps = int(round(0.020 / dt))
  every = max(1, int(round(args.control_period_s / dt)))
  for step in range(steps):
    if step % every == 0:
      for n, a in act.items():
        tau = kp[n] * (target[n] - data.qpos[qadr[n]]) - kd[n] * data.qvel[model.jnt_dofadr[model.joint(n).id]]
        data.ctrl[a] = float(np.clip(tau, *model.actuator_ctrlrange[a]))
    mujoco.mj_step(model, data)

  q1 = {n: float(data.qpos[qadr[n]]) for n in names}
  base1 = data.qpos[:7].copy().tolist()
  json.dump({"q0": q0, "q1": q1, "base0": base0, "base1": base1,
             "target": target, "timestep": dt, "control_period_s": args.control_period_s},
            open(args.out, "w"), indent=1)

  moved = {n: q1[n] - q0[n] for n in names}
  worst = sorted(moved.items(), key=lambda kv: -abs(kv[1]))[:6]
  print(f"overlay one frame ({steps} x {dt*1000:.1f} ms, PD every {every} steps):")
  print("  largest joint moves:", [(k, round(v, 4)) for k, v in worst])
  print(f"  base drift {np.round(np.array(base1[:3]) - np.array(base0[:3]), 6)}")


if __name__ == "__main__":
  main()
