#!/usr/bin/env python3
"""Convert an X2 tracking npz to the deploy CSV layout (anchor pose + joints per frame).

Same column layout as the G1 converter (deploy/scripts/g1_npz_to_deploy_csv.py):
  [anchor_pos_xyz, anchor_quat_xyzw, joint_pos_N, joint_vel_N]

Note that the AimDK X2 deployment path does NOT need this file: the tracking ONNX embeds the
motion reference tables (joint_pos/joint_vel/body_* per frame, indexed by its time_step input),
so the controller reads the reference from the model itself. This converter exists for stacks
that load a motion file directly (the G1-style C++ deploy, or offline analysis), and for
inspecting the reference in a spreadsheet.

The anchor body is addressed by name; the npz stores bodies in the robot's model order without
names, so the order is read from the mjlab X2 model.

Usage (host, mjlab venv):
  uv run python analysis/tools/npz_to_deploy_csv.py \
    --npz ~/projects/mjlab/data/qianghuo_smplx_agibot_x2_tracking.npz \
    --out logs/x2_qianghuo_deploy.csv --body-name torso_link
"""
from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np

DEFAULT_MODEL = "/home/agiuser/projects/mjlab/src/mjlab/asset_zoo/robots/agibot_x2/xmls/x2_ultra.xml"


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--npz", required=True, type=Path)
  ap.add_argument("--out", required=True, type=Path)
  ap.add_argument("--model", default=DEFAULT_MODEL, help="mjlab X2 MJCF, for the body order")
  ap.add_argument("--body-name", default="torso_link", help="anchor body for the CSV")
  ap.add_argument("--body-index", type=int, default=None, help="override the body index directly")
  args = ap.parse_args()

  data = np.load(args.npz)
  joint_pos, joint_vel = data["joint_pos"], data["joint_vel"]
  body_pos_w, body_quat_w = data["body_pos_w"], data["body_quat_w"]
  num_frames, num_joints = joint_pos.shape

  if args.body_index is None:
    model = mujoco.MjModel.from_xml_path(args.model)
    # body 0 is the world in MuJoCo; the npz tables hold the robot bodies in model order.
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(1, model.nbody)]
    if body_pos_w.shape[1] != len(names):
      raise SystemExit(f"npz has {body_pos_w.shape[1]} bodies but the model has {len(names)} (excluding world)")
    if args.body_name not in names:
      raise SystemExit(f"body {args.body_name!r} not in the model: {names}")
    index = names.index(args.body_name)
  else:
    index = args.body_index

  anchor_pos = body_pos_w[:, index, :]
  anchor_quat_wxyz = body_quat_w[:, index, :]

  # [anchor_pos_xyz, anchor_quat_xyzw, joint_pos, joint_vel] - same layout as the G1 converter.
  rows = np.concatenate([anchor_pos, anchor_quat_wxyz[:, [1, 2, 3, 0]], joint_pos, joint_vel], axis=1)
  args.out.parent.mkdir(parents=True, exist_ok=True)
  np.savetxt(args.out, rows, delimiter=",", fmt="%.8f")

  fps = float(np.asarray(data["fps"]).reshape(-1)[0]) if "fps" in data.files else None
  print(f"wrote {args.out}")
  print(f"  {num_frames} frames, {rows.shape[1]} columns "
        f"(anchor {args.body_name} at body index {index}, {num_joints} joints)"
        + (f", source fps {fps:g}" if fps else ""))
  print(f"  anchor x/y/z range: {np.round(anchor_pos.min(axis=0), 3)} .. {np.round(anchor_pos.max(axis=0), 3)}")


if __name__ == "__main__":
  main()
