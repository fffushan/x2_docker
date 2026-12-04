#!/usr/bin/env python3
"""Solve one yaw angle for a re-created motion-capture body, using a ball on the floor.

Background.  `mocap.rotation_body_to_pelvis_rpy_deg` maps the motion-capture rigid body into the
pelvis.  Deleting and re-creating that body in Motive changes its definition, so the stored
rotation is wrong even though the markers never moved.

Hypothesis under test.  A three-marker body is defined by its marker triangle: the origin is the
centroid and z is the plane normal.  If so, the re-created frame has the SAME origin and the SAME
z as the old frame, and the only difference is a rotation about z.  That is one unknown angle, and
a ball resting on the floor measures it: the ball's centre must land on the plane the soles define.

The equation.  With `n`, `d` the floor plane in the pelvis frame and `r` the ball radius,

    n . (R_yaw(psi) p_body + t) = d + r

which is `A cos(psi) + B sin(psi) = K`, so psi has a closed form, with TWO solutions.  One ball
therefore cannot decide the sign; a second ball position both disambiguates and tests the
hypothesis.  If every placement gives the same psi, the yaw-only model is right.  If the residual
stays large, the re-created body also moved its origin or its z, and the full fit is needed.

  python3 tools/mocap_yaw_align.py --config <hardware yaml>              # live, 1 Hz
  python3 tools/mocap_yaw_align.py --config <hardware yaml> --record yaw.csv
  python3 tools/mocap_yaw_align.py --fit yaw.csv

Nothing here commands a joint: it subscribes and prints.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

GROUPS = ("leg", "waist", "arm", "head")
BALL_RADIUS_M = 0.0335


# --- rotations -------------------------------------------------------------------------------

def rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_to_matrix(rpy_rad) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll), the convention the controller pins with a test."""
    roll, pitch, yaw = rpy_rad
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R: np.ndarray):
    """Inverse of rpy_to_matrix: [roll, pitch, yaw] in radians."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(pitch)) < 1e-9:                     # gimbal lock: roll and yaw are one angle
        return [math.atan2(-R[1, 2], R[1, 1]), pitch, 0.0]
    return [math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])]


def quat_xyzw_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n <= 0.0:
        raise ValueError("zero quaternion")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


# --- the one-DOF solve -----------------------------------------------------------------------

def solve_yaw(R_old: np.ndarray, t_old: np.ndarray, n: np.ndarray, target: float,
              p_body: np.ndarray):
    """All psi in [-pi, pi) with n . (R_old Rz(psi) p_body + t_old) = target.

    Returns [(psi, residual_m)] sorted by |psi|, or None when the ball cannot reach the plane.
    """
    a = R_old.T @ np.asarray(n, float)                  # so that n . R_old = a .
    p = np.asarray(p_body, float)
    # a . Rz(psi) p = (a_x x + a_y y) cos + (a_y x - a_x y) sin + a_z z
    A = a[0] * p[0] + a[1] * p[1]
    B = a[1] * p[0] - a[0] * p[1]
    K = target - float(n @ t_old) - a[2] * p[2]
    R = math.hypot(A, B)
    if R < 1e-12:
        return None
    ratio = K / R
    if abs(ratio) > 1.0 + 1e-9:
        return None                                     # this ball lies off the solvable band
    ratio = max(-1.0, min(1.0, ratio))
    phi = math.atan2(B, A)
    delta = math.acos(ratio)
    out = []
    for psi in (phi + delta, phi - delta):
        psi = (psi + math.pi) % (2.0 * math.pi) - math.pi
        p_pelvis = R_old @ (rot_z(psi) @ p) + t_old
        out.append((psi, abs(float(n @ p_pelvis) - target)))
    return sorted(out, key=lambda item: abs(item[0]))


def fit_yaw(samples, R_old, t_old):
    """Least squares over samples: each carries n, target and p_body."""
    grid = np.deg2rad(np.arange(-180.0, 180.0, 0.05))
    best = None
    for psi in grid:
        r2 = 0.0
        for s in samples:
            p_pelvis = R_old @ (rot_z(float(psi)) @ s["p_body"]) + t_old
            r2 += (float(s["n"] @ p_pelvis) - s["target"]) ** 2
        if best is None or r2 < best[1]:
            best = (float(psi), r2)
    return best[0], math.sqrt(best[1] / max(len(samples), 1))


def solve_from_samples(samples, R_old, t_old):
    """Per-sample analytic solutions, so an inconsistent hypothesis is visible, not averaged away."""
    rows = []
    for s in samples:
        sols = solve_yaw(R_old, t_old, s["n"], s["target"], s["p_body"])
        rows.append((s, sols))
    return rows


# --- inputs ----------------------------------------------------------------------------------


RECORD_COLUMNS = ["t", "px", "py", "pz", "nx", "ny", "nz", "offset",
                  "bwx", "bwy", "bwz", "bwu", "bpx", "bpy", "bpz",
                  "bqx", "bqy", "bqz", "bqw",
                  "body_valid", "ball_valid", "spread_deg", "ball_reach_mm", "still_mm"]


def open_recording(path: str, joint_names=()):
    """One header, written once.  Every column the fit might need, and the raw joints too."""
    handle = open(path, "w", newline="")
    writer = csv.writer(handle)
    writer.writerow(RECORD_COLUMNS + [f"j{i}" for i in range(len(joint_names))])
    handle.flush()
    return handle, writer


def record_row(writer, stamp, sample, joint_names=()):
    world = np.asarray(sample.get("p_world", np.zeros(3)), float)
    origin = np.asarray(sample.get("body_origin", np.zeros(3)), float)
    quat = np.asarray(sample.get("body_quat", [0.0, 0.0, 0.0, 1.0]), float)
    joints = sample.get("joints") or {}
    writer.writerow([f"{float(stamp):.3f}",
                     *[f"{v:.6f}" for v in sample.get("p_body", np.zeros(3))],
                     *[f"{v:.6f}" for v in sample["n"]], f"{sample['offset']:.6f}",
                     *[f"{v:.6f}" for v in world], f"{sample.get('height', 0.0):.6f}",
                     *[f"{v:.6f}" for v in origin],
                     *[f"{v:.6f}" for v in quat],
                     int(sample.get("body_valid", 1)), int(sample.get("ball_valid", 0)),
                     f"{sample.get('spread', 0.0):.4f}",
                     f"{1000*float(np.linalg.norm(sample.get('p_body', np.zeros(3)))):.1f}",
                     f"{1000*sample.get('still', 0.0):.2f}",
                     *[f"{joints.get(name, float('nan')):.6f}" for name in joint_names]])


def read_config(path: str):
    import yaml

    with open(path) as handle:
        root = yaml.safe_load(handle) or {}
    hardware = root.get("hardware") or root
    mocap = ((hardware.get("ball_observation") or {}).get("mocap") or {})
    if not mocap:
        raise SystemExit(f"{path} declares no hardware.ball_observation.mocap block")
    rpy = [math.radians(float(v)) for v in mocap["rotation_body_to_pelvis_rpy_deg"]]
    t = np.array([float(v) for v in mocap["translation_body_origin_in_pelvis_m"]], float)
    return (mocap.get("topic", "/optitrack/frames"), mocap.get("robot_body", "robot-234"),
            mocap.get("ball_body", "Tennis_10MK"), rpy, t)


def floor_plane(chain, joint_values):
    """The plane through both soles, in the pelvis frame.  Returns (normal, offset, spread_deg)."""
    poses = chain.fk(joint_values)
    normals, centres = [], []
    for name, local in chain.feet.items():
        pos, rot = poses[chain.index[name]]
        n = rot @ np.asarray(local["normal_local"], float)
        normals.append(n / np.linalg.norm(n))
        centres.append(pos + rot @ np.asarray(local["centre_local"], float))
    n = normals[0] + normals[1]
    n /= np.linalg.norm(n)
    spread = math.degrees(math.acos(max(-1.0, min(1.0, float(normals[0] @ normals[1])))))
    return n, 0.5 * (float(n @ centres[0]) + float(n @ centres[1])), spread


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", help="hardware yaml: topic, body names, and the old transform")
    ap.add_argument("--topic", default="/optitrack/frames")
    ap.add_argument("--robot-body", default="robot-234")
    ap.add_argument("--ball-body", default="Tennis_10MK")
    ap.add_argument("--old-rpy-deg", nargs=3, type=float)
    ap.add_argument("--old-t-m", nargs=3, type=float)
    ap.add_argument("--interval", type=float, default=1.0,
                    help="seconds between attempts to take a hold (default 1)")
    ap.add_argument("--min-tilt-deg", type=float, default=4.0,
                    help="a hold is taken when the sole plane has rotated this far from the last"
                         " (default 4)")
    ap.add_argument("--settle-deg", type=float, default=1.0,
                    help="the pose must hold still within this over the last ticks (default 1)")
    ap.add_argument("--up-axis", choices="XYZ", default="Z",
                    help="world vertical, recorded in bwu (default Z: this stream puts the floor"
                         " at z=0 although its metadata says Y)")
    ap.add_argument("--chain", default=None)
    ap.add_argument("--record", help="write every hold to this csv")
    args = ap.parse_args()

    chain_default = Path(__file__).with_name("racket_chain.json")
    if not chain_default.exists():
        chain_default = Path("tools/racket_chain.json")
    args.chain = args.chain or str(chain_default)

    if args.config:
        topic, robot_name, ball_name, rpy, t_old = read_config(args.config)
    else:
        if not (args.old_rpy_deg and args.old_t_m):
            ap.error("give --config, or both --old-rpy-deg and --old-t-m")
        topic, robot_name, ball_name = args.topic, args.robot_body, args.ball_body
        rpy = [math.radians(v) for v in args.old_rpy_deg]
        t_old = np.array(args.old_t_m, float)
    R_old = rpy_to_matrix(rpy)

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from racket_orientation import Chain
    chain = Chain(args.chain)
    joint_names = [rec["joint"]["name"] for rec in chain.bodies if rec["joint"]]

    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from aimdk_msgs.msg import JointStateArray
        from std_msgs.msg import String
    except Exception as error:
        print(f"ROS is not available here ({error}); run this on the robot")
        return 2

    up = "XYZ".index(args.up_axis)
    state = {"joints": {}, "body": None, "ball": None, "pose_hist": [], "used": [],
             "ball_hist": [], "metadata_warned": False}

    rclpy.init()
    node = rclpy.create_node("mocap_yaw_align")
    hal_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
    frame_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST)

    def joint_cb(msg):
        for joint in msg.joints:
            if joint.name in joint_names:
                state["joints"][joint.name] = float(joint.position)

    def metadata_cb(msg):
        try:
            axis = str((json.loads(msg.data).get("coordinates") or {}).get("up_axis", "")).upper()
        except Exception:
            return
        if axis and axis != args.up_axis and not state["metadata_warned"]:
            state["metadata_warned"] = True
            print(f"note: metadata claims up axis {axis}, recording {args.up_axis} as bwu",
                  flush=True)

    def frame_cb(msg):
        """Body and ball are stored independently: a ball that lost tracking must not hide the
        body pose, and a lost body must not hide the ball.  The flags say which is valid."""
        try:
            frame = json.loads(msg.data)
        except Exception:
            return
        bodies = {b.get("name"): b for b in (frame.get("rigid_bodies") or [])}
        robot, ball = bodies.get(robot_name), bodies.get(ball_name)
        if robot is not None:
            try:
                state["body"] = {"origin": np.asarray(robot["position_m"], float),
                                 "quat": np.asarray(robot["orientation_xyzw"], float),
                                 "valid": bool(robot.get("tracking_valid"))}
            except Exception:
                state["body"] = None
        if ball is not None:
            try:
                state["ball"] = {"world": np.asarray(ball["position_m"], float),
                                 "valid": bool(ball.get("tracking_valid"))}
            except Exception:
                state["ball"] = None

    for group in GROUPS:
        node.create_subscription(JointStateArray, f"/aima/hal/joint/{group}/state",
                                 joint_cb, hal_qos)
    node.create_subscription(String, topic, frame_cb, frame_qos)
    node.create_subscription(String, topic.rsplit("/", 1)[0] + "/metadata", metadata_cb, frame_qos)

    if not args.record:
        args.record = f"holds_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}.csv"
    handle, writer = open_recording(args.record, joint_names)
    print(f"writing holds to {args.record}", flush=True)

    print(f"body {robot_name!r}, ball {ball_name!r} from {topic}; old rpy "
          f"{[round(math.degrees(v), 3) for v in rpy]} deg", flush=True)
    print("tilt the pelvis in two different directions.  A hold is written every time the pose"
          " settles at a new tilt; the ball is recorded but not required.", flush=True)

    def step():
        if len(state["joints"]) < len(joint_names):
            return
        body = state["body"]
        if body is None:
            print("no body pose from the mocap yet; waiting", flush=True)
            return
        n, offset, spread = floor_plane(chain, state["joints"])
        state["pose_hist"].append(n)
        if len(state["pose_hist"]) > 3:
            state["pose_hist"].pop(0)
        settled = (len(state["pose_hist"]) < 3 or
                   max(math.degrees(math.acos(max(-1.0, min(1.0, float(a @ b)))))
                       for a in state["pose_hist"] for b in state["pose_hist"]) < args.settle_deg)
        if not settled:
            return
        tilt = 0.0
        if state["used"]:
            tilt = math.degrees(math.acos(max(-1.0, min(1.0,
                                                        float(n @ state["used"][-1]["n"])))))
            if tilt < args.min_tilt_deg:
                return
        ball = state["ball"]
        ball_valid = int(bool(ball and ball["valid"]))
        R_b = quat_xyzw_to_matrix(body["quat"])
        p_body = (R_b.T @ (ball["world"] - body["origin"]) if ball is not None else np.zeros(3))
        still = (max((float(np.linalg.norm(ball["world"] - w)) for w in state["ball_hist"]),
                     default=0.0) if ball is not None else 0.0)
        sample = {"joints": dict(state["joints"]), "n": n, "offset": offset, "spread": spread,
                  "p_body": p_body,
                  "p_world": (ball["world"] if ball is not None else np.zeros(3)),
                  "body_origin": body["origin"], "body_quat": body["quat"],
                  "height": (float(ball["world"][up]) if ball is not None else 0.0),
                  "body_valid": int(body["valid"]), "ball_valid": ball_valid, "still": still}
        state["used"].append(sample)
        if ball is not None:
            state["ball_hist"].append(ball["world"])
            if len(state["ball_hist"]) > 6:
                state["ball_hist"].pop(0)
        print(f"hold {len(state['used'])}: soles agree {spread:.2f} deg, plane offset"
              f" {1000*offset:+.1f} mm, tilt from the last {tilt:.1f} deg,"
              f" body valid {sample['body_valid']}, ball"
              f" {'valid' if ball_valid else 'missing'} at"
              f" {1000*float(np.linalg.norm(p_body)):.0f} mm", flush=True)
        record_row(writer, time.monotonic(), sample, joint_names)
        handle.flush()
        if len(state["used"]) >= 3:
            print(f"   {len(state['used'])} holds written; fit with:  python3"
                  f" mocap_floor_free_fit.py --csv {args.record or '<file>'} [--floor-nw ..."
                  f" --floor-dw ...]", flush=True)

    def tick():
        try:
            step()
        except Exception:
            import traceback
            traceback.print_exc(limit=3)
            print("   (logging continues)", flush=True)

    node.create_timer(args.interval, tick)
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        while rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception as error:
                if "context is not valid" in str(error) or "Destroyable" in str(error):
                    break
                raise
    except KeyboardInterrupt:
        pass
    finally:
        if handle:
            handle.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
