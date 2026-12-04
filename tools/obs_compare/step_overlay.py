"""Single-joint step response in the x2_docker overlay model.

Same test as ``step_mjlab.py``: carry pose, gravity off, one joint's target stepped by ``--delta``,
everything else held.  The torques come from the controller's law (``kp * (target - q) - kd * qd``,
recomputed every 2 ms) applied through the model's torque motors, which is what the deployed stack
does, instead of MuJoCo's implicit position servo.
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
  ap.add_argument("--joint", default="right_elbow_joint")
  ap.add_argument("--delta", type=float, default=0.1)
  ap.add_argument("--steps", type=int, default=20)
  ap.add_argument("--control-period-s", type=float, default=0.002)
  ap.add_argument("--input", default=str(here / "one_step_input.json"))
  ap.add_argument("--scene", default=str(here.parents[1] / "sim_model" / "x2tennis" / "robot"
                                          / "x2tennis" / "model_info" / "scene.xml"))
  ap.add_argument("--out", default=str(here / "step_overlay.json"))
  ap.add_argument("--armature", type=float, default=None,
                  help="override dof armature (mjlab uses 0.00495, the vendor MJCF 0.03)")
  ap.add_argument("--frictionloss", type=float, default=None,
                  help="override dof frictionloss (mjlab 0.08, the vendor MJCF 0.3)")
  args = ap.parse_args()

  payload_in = json.load(open(args.input))
  names = payload_in["joint_names"]
  kp = dict(zip(names, payload_in["kp"], strict=True))
  kd = dict(zip(names, payload_in["kd"], strict=True))
  pose = payload_in["carry_pose"]
  target = dict(pose)
  target[args.joint] = pose[args.joint] + args.delta

  model = mujoco.MjModel.from_xml_path(args.scene)
  data = mujoco.MjData(model)
  base = model.joint("floating_base_joint").id
  data.qpos[model.jnt_qposadr[base] : model.jnt_qposadr[base] + 7] = [
    0.0, 0.0, payload_in["base_height"], 1.0, 0.0, 0.0, 0.0,
  ]
  qadr = {n: model.jnt_qposadr[model.joint(n).id] for n in names}
  for n, v in pose.items():
    data.qpos[qadr[n]] = v
  data.qvel[:] = 0.0
  model.opt.gravity[:] = 0.0  # same isolation as the mjlab side
  if args.armature is not None:
    model.dof_armature[:] = args.armature
  if args.frictionloss is not None:
    model.dof_frictionloss[:] = args.frictionloss
  mujoco.mj_forward(model, data)

  act = {}
  for a in range(model.nu):
    jn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(model.actuator_trnid[a, 0]))
    if jn in qadr:
      act[jn] = a

  dt = model.opt.timestep
  every = max(1, int(round(args.control_period_s / dt)))
  qpos_adr = qadr[args.joint]
  series = []
  for step in range(1, args.steps + 1):
    if (step - 1) % every == 0:
      for n, a in act.items():
        tau = kp[n] * (target[n] - data.qpos[qadr[n]]) - kd[n] * data.qvel[model.jnt_dofadr[model.joint(n).id]]
        data.ctrl[a] = float(np.clip(tau, *model.actuator_ctrlrange[a]))
    mujoco.mj_step(model, data)
    others = max(abs(data.qpos[qadr[n]] - pose[n]) for n in names if n != args.joint)
    series.append({"step": step, "t_s": step * dt, "q": float(data.qpos[qpos_adr]),
                   "others_max_abs": float(others)})

  payload = {
    "side": "overlay",
    "joint": args.joint,
    "delta": args.delta,
    "timestep": dt,
    "actuator": "explicit PD through torque motors, %.1f ms" % (args.control_period_s * 1000),
    "kp": kp[args.joint],
    "kd": kd[args.joint],
    "q0": pose[args.joint],
    "series": series,
  }
  json.dump(payload, open(args.out, "w"), indent=1)
  print(f"overlay {args.joint} {args.delta:+.3f} rad, kp {payload['kp']:.1f} kd {payload['kd']:.1f}")
  for row in series[:6] + series[-1:]:
    print(f"  t={row['t_s']*1000:5.1f} ms  dq={row['q']-payload['q0']:+.5f} rad")


if __name__ == "__main__":
  main()
