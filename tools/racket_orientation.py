#!/usr/bin/env python3
"""Print the racket orientation the model expects, live from the joint encoders.

Reads the HAL joint-state topics at 1 Hz (the rate is plenty: this is a geometry readout, not a
timing measurement), runs forward kinematics over the chain baked out of the model by
`tools/racket_model_chain.py`, and reports the racket face against the floor.

The floor comes from the FEET, so the readout is only meaningful while both feet are flat on the
ground.  Two things therefore print with every line: the disagreement between the two sole planes,
and each sole's height.  If the soles disagree, the feet are not both flat and the number is not a
floor comparison, whatever it says.

Nothing here commands a joint: it subscribes and prints.

  python3 tools/racket_orientation.py --chain tools/racket_chain.json
  python3 tools/racket_orientation.py --chain tools/racket_chain.json --once
"""
from __future__ import annotations

import argparse
import json
import math

import numpy as np

GROUPS = ("leg", "waist", "arm", "head")


def quat_wxyz_to_matrix(q) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


class Chain:
    def __init__(self, path: str):
        baked = json.load(open(path))
        self.bodies = baked["bodies"]
        self.feet = baked["feet"]
        self.racket = baked["racket"]
        self.index = {rec["name"]: i for i, rec in enumerate(self.bodies)}

    def fk(self, joint_values):
        poses = {-1: (np.zeros(3), np.eye(3))}
        for i, rec in enumerate(self.bodies):
            parent_pos, parent_rot = poses[rec["parent"]]
            rot = parent_rot @ quat_wxyz_to_matrix(rec["quat"])
            pos = parent_pos + parent_rot @ np.asarray(rec["pos"], float)
            joint = rec["joint"]
            if joint and joint["name"] in joint_values:
                rot = rot @ axis_angle(np.asarray(joint["axis"], float), joint_values[joint["name"]])
            poses[i] = (pos, rot)
        return poses


def report(chain: Chain, values: dict) -> str | None:
    poses = chain.fk(values)
    soles = []
    for name, local in chain.feet.items():
        pos, rot = poses[chain.index[name]]
        normal = rot @ np.asarray(local["normal_local"], float)
        centre = pos + rot @ np.asarray(local["centre_local"], float)
        soles.append((name, normal / np.linalg.norm(normal), centre))
    if len(soles) != 2:
        return "the baked chain has fewer than two feet"
    (_, n_left, c_left), (_, n_right, c_right) = soles
    disagree = math.degrees(math.acos(min(1.0, max(-1.0, float(n_left @ n_right)))))
    floor = n_left + n_right
    floor /= np.linalg.norm(floor)

    rpos, rrot = poses[chain.index[chain.racket["body"]]]
    face_normal = rrot @ np.asarray(chain.racket["face_normal_local"], float)
    face_normal /= np.linalg.norm(face_normal)
    face_centre = rpos + rrot @ np.asarray(chain.racket["face_pos_local"], float)
    if face_normal @ floor < 0:
        face_normal = -face_normal

    tilt = math.degrees(math.acos(min(1.0, max(-1.0, float(face_normal @ floor)))))
    # The rotation that would take the model's face onto the floor, in the racket's own frame:
    # x is along the handle toward the head, y is lateral, z is the face normal.
    err = np.cross(face_normal, floor)
    sin_e = np.linalg.norm(err)
    rotvec = (err / sin_e * tilt) if sin_e > 1e-9 else np.zeros(3)
    body = rrot.T @ rotvec
    height = {name: float(floor @ centre) for name, _, centre in soles}
    baseline = sum(height.values()) / len(height)
    face_height = float(floor @ face_centre) - baseline
    head_offset = 0.582 * math.sin(math.radians(body[1]))

    lines = [
        f"racket face vs floor: {tilt:5.2f} deg"
        f"   |  feet: soles disagree {disagree:4.2f} deg,"
        f" left {1000*(height[soles[0][0]]-baseline):+5.1f} mm,"
        f" right {1000*(height[soles[1][0]]-baseline):+5.1f} mm",
        f"  decomposition in the racket frame: about the handle {body[0]:+5.2f} deg"
        f"   about the lateral axis {body[1]:+5.2f} deg (head end {1000*head_offset:+5.1f} mm,"
        f" + is down)",
        f"  face centre {1000*face_height:+5.0f} mm above the sole plane"
        f"   face normal [{face_normal[0]:+.3f} {face_normal[1]:+.3f} {face_normal[2]:+.3f}]",
    ]
    if disagree > 1.5:
        lines.append("  WARNING: the soles disagree by more than 1.5 deg, so the feet are not both"
                     " flat; this is not a floor comparison")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--chain", default="tools/racket_chain.json")
    ap.add_argument("--hz", type=float, default=1.0)
    ap.add_argument("--once", action="store_true", help="print one report and exit")
    args = ap.parse_args()

    chain = Chain(args.chain)
    joint_names = {rec["joint"]["name"] for rec in chain.bodies if rec["joint"]}
    values: dict[str, float] = {}

    try:
        import rclpy
        from aimdk_msgs.msg import JointStateArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    except Exception as error:                                    # pragma: no cover - robot only
        print(f"ROS is not available here ({error}); use --once with a JSON pose instead")
        return 1

    # The HAL joint publishers are BEST_EFFORT; a default (RELIABLE) subscription is refused with
    # "incompatible QoS" and then simply never delivers a message.
    hal_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)

    rclpy.init()
    node = rclpy.create_node("racket_orientation")
    missing_warned = False

    def make_cb():
        def cb(msg):
            for joint in msg.joints:
                if joint.name in joint_names:
                    values[joint.name] = float(joint.position)
        return cb

    for group in GROUPS:
        node.create_subscription(JointStateArray, f"/aima/hal/joint/{group}/state",
                                 make_cb(), hal_qos)

    finished = []

    def tick():
        nonlocal missing_warned
        if len(values) < len(joint_names):
            if not missing_warned:
                node.get_logger().warn(
                    f"only {len(values)}/{len(joint_names)} chain joints received so far")
                missing_warned = len(values) > 0
            return
        text = report(chain, values)
        if text:
            print(text, flush=True)
        if args.once:
            finished.append(True)

    node.create_timer(1.0 / max(args.hz, 0.05), tick)
    print(f"chain: {len(chain.bodies)} bodies, {len(joint_names)} hinge joints;"
          f" waiting for /aima/hal/joint/*/state", flush=True)

    # An explicit executor and a spin loop, not rclpy.spin: a SystemExit raised inside a timer
    # callback tears down the context while the executor still holds it.
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        while rclpy.ok() and not finished:
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
