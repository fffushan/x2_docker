"""One control frame from the same state: build the shared input for both simulators.

Reads the mjlab reference observation at tick 0 (the initial tennis pose), runs the exported ONNX to
get the action, and writes everything both sides need into one JSON:

  action          31 values, the policy output for that observation
  default_joint   the ONNX metadata default (the controller's action anchor)
  action_scale    the ONNX metadata scale
  kp, kd          the ONNX metadata gains
  carry_pose      the mjlab BAT_CARRY_POSE, the initial joint angles for both sides
  base_height     BAT_CARRY_BASE_HEIGHT

Run on the host, where mjlab and onnxruntime are available.
"""

from __future__ import annotations

import argparse
import importlib.util
import json

import numpy as np
import onnxruntime as ort

TENNIS_CONSTANTS = ("/home/agiuser/projects/mjlab/src/mjlab/asset_zoo/robots/agibot_x2"
                    "/tennis_constants.py")


def load_constants_module():
  """mjlab must be importable: run with PYTHONPATH=<mjlab>/src."""
  from mjlab.asset_zoo.robots.agibot_x2 import tennis_constants as tc
  return tc


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--reference", default="/home/agiuser/projects/x2_docker/tools/obs_compare"
                                         "/mjlab_obs.json")
  ap.add_argument("--onnx", default="/home/agiuser/projects/x2_docker/x2_controller"
                                    "/x2_rl_deploy_controller/config/rl_model/x2_velocity_tennis.onnx")
  ap.add_argument("--out", default="/home/agiuser/projects/x2_docker/tools/obs_compare"
                                   "/one_step_input.json")
  args = ap.parse_args()

  tc = load_constants_module()
  obs = np.array(json.load(open(args.reference))["records"][0]["obs"], dtype=np.float32)

  session = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])
  meta = session.get_modelmeta().custom_metadata_map
  action = session.run(None, {session.get_inputs()[0].name: obs.reshape(1, -1)})[0][0]

  payload = {
    "observation": [float(v) for v in obs],
    "action": [float(v) for v in action],
    "joint_names": meta["joint_names"].split(","),
    "default_joint": [float(v) for v in meta["default_joint_pos"].split(",")],
    "action_scale": [float(v) for v in meta["action_scale"].split(",")],
    "kp": [float(v) for v in meta["joint_stiffness"].split(",")],
    "kd": [float(v) for v in meta["joint_damping"].split(",")],
    "carry_pose": {name: float(value) for name, value in tc.BAT_CARRY_POSE.items()},
    "base_height": float(tc.BAT_CARRY_BASE_HEIGHT),
  }
  json.dump(payload, open(args.out, "w"), indent=1)

  target = np.array(payload["default_joint"]) + np.array(payload["action"]) * np.array(payload["action_scale"])
  print(f"wrote {args.out}")
  print(f"  action  max |a| {np.abs(action).max():.3f}, first four {np.round(action[:4], 4)}")
  print(f"  target  max |q_target - carry| "
        f"{max(abs(target[i] - payload['carry_pose'][n]) for i, n in enumerate(payload['joint_names'])):.4f} rad")
  print(f"  base    {payload['base_height']:.6f} m")


if __name__ == "__main__":
  main()
