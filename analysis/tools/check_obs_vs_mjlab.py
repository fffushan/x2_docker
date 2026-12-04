#!/usr/bin/env python3
"""Verify the deploy observation layout against mjlab's own actor observations.

Builds the tracking environment, resets it, and reconstructs the 170-value actor vector the
way the AimDK controller does (pelvis + waist FK for the anchor, odom derivative for
base_lin_vel, mjlab's rot6d rows for the anchor orientation, no extra term scaling). The
reconstruction is compared block by block with what the training environment computes for the
same state, so a wrong frame, order, scale or quaternion convention shows up as a mismatch.

Run from the mjlab repo (host venv):
  CUDA_VISIBLE_DEVICES= uv run python ~/projects/x2_docker/analysis/tools/check_obs_vs_mjlab.py
"""
from __future__ import annotations

import numpy as np
import torch

from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg
from mjlab.tasks.tracking.mdp import observations as tob

TASK = "Mjlab-Tracking-Flat-AgiBot-X2"
MOTION = "data/qianghuo_smplx_agibot_x2_tracking.npz"


def rot(q: np.ndarray) -> np.ndarray:
  """Rotation matrix from a (w, x, y, z) quaternion."""
  w, x, y, z = q
  return np.array([
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ])


def main() -> None:
  cfg = load_env_cfg(TASK, play=True)
  cfg.scene.num_envs = 1
  cfg.commands["motion"].motion_file = MOTION
  env = ManagerBasedRlEnv(cfg=cfg, device="cpu")
  env.reset()

  om = env.unwrapped.observation_manager
  names = list(om.active_terms["actor"])
  dims = [int(np.prod(d)) for d in om.group_obs_term_dim["actor"]]
  true_obs = om.compute()["actor"][0].numpy()

  robot = env.scene["robot"]
  cmd = env.command_manager.get_term("motion")

  # --- raw state ---------------------------------------------------------------------------
  joint_pos = robot.data.joint_pos[0].numpy()
  joint_vel = robot.data.joint_vel[0].numpy()
  default_pos = robot.data.default_joint_pos[0].numpy()
  default_vel = robot.data.default_joint_vel[0].numpy()
  base_lin_vel = env.scene["robot/imu_lin_vel"].data[0].numpy()
  base_ang_vel = env.scene["robot/imu_ang_vel"].data[0].numpy()
  last_action = env.action_manager.action[0].numpy()

  robot_anchor_pos = cmd.robot_anchor_pos_w[0].numpy()
  robot_anchor_quat = cmd.robot_anchor_quat_w[0].numpy()
  ref_anchor_pos = cmd.anchor_pos_w[0].numpy()
  ref_anchor_quat = cmd.anchor_quat_w[0].numpy()
  ref_joint_pos = cmd.joint_pos[0].numpy()
  ref_joint_vel = cmd.joint_vel[0].numpy()

  # pelvis + waist FK, the way the deploy controller builds the torso pose
  body_names = robot.body_names
  pelvis = robot.data.body_link_pos_w[0, body_names.index("pelvis")].numpy()
  pelvis_quat = robot.data.body_link_quat_w[0, body_names.index("pelvis")].numpy()
  jn = list(robot.joint_names)
  wq = rot  # local helper alias
  quat_mul = lambda a, b: np.array([  # noqa: E731
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ])
  axis_angle = lambda axis, ang: np.concatenate([[np.cos(ang / 2)], np.sin(ang / 2) * np.array(axis)])  # noqa: E731
  q_yaw = axis_angle([0, 0, 1], joint_pos[jn.index("waist_yaw_joint")])
  q_pitch = axis_angle([0, 1, 0], joint_pos[jn.index("waist_pitch_joint")])
  q_roll = axis_angle([1, 0, 0], joint_pos[jn.index("waist_roll_joint")])
  fk_quat = quat_mul(quat_mul(quat_mul(pelvis_quat, q_yaw), q_pitch), q_roll)
  fk_pos = pelvis + rot(pelvis_quat) @ np.array([0.0, 0.0, 0.15507])

  # --- deploy-side reconstruction -----------------------------------------------------------
  R_ra = rot(robot_anchor_quat)
  anchor_pos_b = R_ra.T @ (ref_anchor_pos - robot_anchor_pos)
  # mjlab: matrix_from_quat(ori)[..., :2].reshape(...) -> first two columns, row-major.
  M = R_ra.T @ rot(ref_anchor_quat)
  anchor_ori_b = np.array([M[0, 0], M[0, 1], M[1, 0], M[1, 1], M[2, 0], M[2, 1]])

  # mjlab term name -> the values the deploy controller would put in that slot.
  blocks = {
    "command": np.concatenate([ref_joint_pos, ref_joint_vel]),  # the controller splits this
    "motion_lookahead": np.zeros(0),
    "motion_anchor_pos_b": anchor_pos_b,
    "motion_anchor_ori_b": anchor_ori_b,  # controller emits this ordering now
    "base_lin_vel": base_lin_vel,
    "base_ang_vel": base_ang_vel,
    "joint_pos": joint_pos - default_pos,   # the controller calls this dof_pos
    "joint_vel": joint_vel - default_vel,
    "actions": last_action,
  }
  mine = np.concatenate([blocks[n] for n in names])

  print(f"terms in order: {list(zip(names, dims, strict=True))}")
  print(f"actor obs {true_obs.shape[0]}, reconstruction {mine.shape[0]}")
  print(f"\nblock-by-block comparison (mjlab vs deploy reconstruction):")
  off = 0
  for name, dim in zip(names, dims, strict=True):
    if dim == 0:
      print(f"  {name:22s} dim   0  (empty)")
      continue
    a = true_obs[off:off + dim]
    b = mine[off:off + dim]
    print(f"  {name:22s} dim {dim:3d}  max|diff| {np.abs(a - b).max():.3e}  "
          f"mjlab|max| {np.abs(a).max():8.4f}  deploy|max| {np.abs(b).max():8.4f}")
    off += dim
  print(f"\ntotal max|diff| = {np.abs(true_obs - mine).max():.3e}")
  # The only residual difference is mjlab's simulated encoder bias (joint_pos_rel uses
  # joint_pos_biased): the deploy controller reads real encoders and has no such bias.
  bias = robot.data.encoder_bias[0].numpy() if hasattr(robot.data, "encoder_bias") else None
  biased = (robot.data.joint_pos_biased[0].numpy() - default_pos) if hasattr(robot.data, "joint_pos_biased") else None
  if bias is not None and biased is not None:
    print(f"encoder bias: max|bias| {np.abs(bias).max():.3e}; "
          f"max|(joint_pos+biased) diff| {np.abs(biased - (joint_pos - default_pos)).max():.3e}")
    raw_obs = true_obs.copy()
    off2 = sum(dims[:names.index("joint_pos")])
    raw_obs[off2:off2 + len(biased)] = biased
    print(f"max|diff| with the encoder bias applied: {np.abs(raw_obs - mine).max():.3e}")

  # --- anchor pose: true torso body vs the deploy FK ----------------------------------------
  torso_pos = robot.data.body_link_pos_w[0, body_names.index("torso_link")].numpy()
  torso_quat = robot.data.body_link_quat_w[0, body_names.index("torso_link")].numpy()
  print(f"\nanchor pose check (deploy FK vs mjlab torso_link):")
  print(f"  position error {(np.abs(torso_pos - fk_pos) * 1000).max():.3f} mm   "
        f"(mjlab {np.round(torso_pos, 4)}, fk {np.round(fk_pos, 4)})")
  q_dot = abs(float(np.dot(torso_quat, fk_quat)))
  print(f"  orientation error {np.degrees(2 * np.arccos(np.clip(q_dot, -1, 1))):.3f} deg")

  # --- policy response at reset --------------------------------------------------------------
  from mjlab.tasks.registry import load_rl_cfg

  print(f"\nraw values at reset: |dof_pos|max {np.abs(joint_pos - default_pos).max():.3f}, "
        f"|base_lin_vel| {np.linalg.norm(base_lin_vel):.3f}, |base_ang_vel| {np.linalg.norm(base_ang_vel):.3f}, "
        f"|anchor_pos_b| {np.linalg.norm(anchor_pos_b):.3f}")
  print(f"  reference vs default joint difference: {np.abs(ref_joint_pos - default_pos).max():.3f}")
  _ = load_rl_cfg


if __name__ == "__main__":
  torch.manual_seed(0)
  main()
