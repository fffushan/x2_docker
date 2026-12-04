"""Read the live rehearsal state and report where the ball is, in world coordinates.

Grabs one sample of the robot's odom, its four joint groups and the plate-frame ball truth from the
running simulator, replays forward kinematics in the overlay model, and prints the plate pose plus
the ball's world position.

Writes JSON to --json-out so the overlay builder can place the ball at that point.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from aimdk_msgs.msg import JointStateArray

# Resolve the overlay from this file, so the tool does not depend on where it is copied.
SCENE = str(Path(__file__).resolve().parents[2]
            / "sim_model" / "x2tennis_suspended" / "robot" / "x2tennis_suspended"
            / "model_info" / "scene.xml")
GROUPS = ("leg", "waist", "head", "arm")


class Reader(Node):
  def __init__(self) -> None:
    super().__init__("live_ball_world")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    self.joints: dict[str, float] = {}
    self.odom: Odometry | None = None
    self.truth: PointStamped | None = None
    for group in GROUPS:
      self.create_subscription(JointStateArray, f"/aima/hal/joint/{group}/state",
                               self._on_joints, qos)
    self.create_subscription(Odometry, "/aima/hal/odom/state", self._on_odom, qos)
    self.create_subscription(PointStamped, "/x2/tennis/ball_plate_truth", self._on_truth, qos)

  def _on_joints(self, msg: JointStateArray) -> None:
    for entry in msg.joints:
      self.joints[entry.name] = float(entry.position)

  def _on_odom(self, msg: Odometry) -> None:
    self.odom = msg

  def _on_truth(self, msg: PointStamped) -> None:
    self.truth = msg

  def ready(self) -> bool:
    return self.odom is not None and self.truth is not None and len(self.joints) >= 29


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--scene", default=SCENE)
  ap.add_argument("--json-out", default="")
  ap.add_argument("--newest-within-s", type=float, default=15.0)
  args = ap.parse_args()

  rclpy.init()
  node = Reader()
  deadline = time.monotonic() + args.newest_within_s
  try:
    while time.monotonic() < deadline and not node.ready():
      rclpy.spin_once(node, timeout_sec=0.2)
    if not node.ready():
      raise SystemExit(f"incomplete state after {args.newest_within_s:.0f} s: "
                       f"odom={node.odom is not None} truth={node.truth is not None} "
                       f"joints={len(node.joints)}")
    joints, odom, truth = dict(node.joints), node.odom, node.truth
  finally:
    node.destroy_node()
    rclpy.shutdown()

  model = mujoco.MjModel.from_xml_path(args.scene)
  data = mujoco.MjData(model)
  base = model.joint("floating_base_joint").id
  p = odom.pose.pose.position
  o = odom.pose.pose.orientation
  data.qpos[model.jnt_qposadr[base] : model.jnt_qposadr[base] + 7] = [
    p.x, p.y, p.z, o.w, o.x, o.y, o.z,
  ]
  applied, missing = 0, []
  for name, value in joints.items():
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
      missing.append(name)
      continue
    data.qpos[model.jnt_qposadr[jid]] = value
    applied += 1
  data.qvel[:] = 0.0
  mujoco.mj_forward(model, data)

  site = model.site("face_center").id
  R = data.site_xmat[site].reshape(3, 3)
  centre = data.site_xpos[site].copy()
  normal = R[:, 2].copy()
  local = np.array([truth.point.x, truth.point.y, truth.point.z])
  world = centre + R @ local
  tilt = float(np.degrees(np.arccos(min(1.0, float(normal[2])))))

  print(f"joints applied      : {applied} (missing in model: {missing or 'none'})")
  print(f"base                : {np.round([p.x, p.y, p.z], 4)} quat {np.round([o.w, o.x, o.y, o.z], 5)}")
  print(f"plate centre (world): {np.round(centre, 6)}")
  print(f"plate normal        : {np.round(normal, 6)}  tilt {tilt:.2f} deg")
  print(f"ball plate-frame    : {np.round(local, 6)} (stamp {truth.header.stamp.sec}.{truth.header.stamp.nanosec:09d})")
  print(f"ball world          : {np.round(world, 6)}")

  if args.json_out:
    json.dump({
      "ball_world": world.tolist(),
      "ball_plate_frame": local.tolist(),
      "plate_centre_world": centre.tolist(),
      "plate_normal": normal.tolist(),
      "plate_tilt_deg": tilt,
      "base_pos": [p.x, p.y, p.z],
      "base_quat_wxyz": [o.w, o.x, o.y, o.z],
      "joints_applied": applied,
    }, open(args.json_out, "w"), indent=1)


if __name__ == "__main__":
  main()
