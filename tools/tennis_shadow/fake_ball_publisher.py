#!/usr/bin/env python3
"""Publish a fake ball estimate on the estimator's own topic, for a perfect-estimation test.

The point of this node: give the controller a ball input that has no estimator error and no
estimator lag, so a hardware run can be compared with a simulator run and the difference can be
attributed to the robot rather than to perception.

Same topic, same message, same frame as the real estimator:

  /x2/tennis/ball_camera    geometry_msgs/PointStamped
  frame_id                  ken_stereo_left_rectified_optical
  QoS                       sensor data (BEST_EFFORT, keep last 1), as the controller subscribes

The published point is the plate centre at the carry pose plus `above_plate_m` (0.4 m by default),
transformed into the camera optical frame.  `--mode` selects which frame that offset is fixed in:

  camera   constant in the camera frame.  The policy's ball input never moves: no motion coupling,
           no noise, no lag.  Needs no inputs at all.  Use it to ask "is the policy's own feedback
           loop the problem", because the ball cannot contribute any signal.
  pelvis   constant in the pelvis frame.  The ball turns with the waist.  Needs the joint states.
  world    fixed in the room (default).  This is what the simulator's welded ball is, so it is the
           mode that reproduces a simulator run.  Needs the joint states and the pelvis attitude.
           The room frame is the pelvis frame as the node found it at start, latched once: the
           robot may be standing at any yaw and the ball still goes above its plate.  Using the
           instantaneous attitude instead makes the ball turn with the robot (that is the defect
           the 2026-11-08T134824Z run showed).  The pelvis POSITION is not estimated, so body
           translation does not move the ball; rotation is tracked exactly.

Stop the real estimator first, or both will publish the same topic and the controller will take
whichever message arrives with the newer stamp.

Two timing details matter:

  * the stamp is `now - age_ms` (default 100 ms).  The controller differences the message stamp
    against its own clock, and training saw ball ages of 0.10-0.18 s.  Stamping `now` would give
    an age near zero, outside that band.
  * the point is evaluated with the joints of the CAPTURE stamp, not with the joints of this
    instant, because the controller converts it with the joint ring at the stamp.  Evaluating with
    fresh joints while stamping 100 ms in the past misplaces the ball by the head motion over that
    interval: 0.2 mm for a still robot, up to 18 mm mid-swing on the run above.
  * nothing is published until the inputs a mode needs have arrived.  A dropout is a dropout: no
    value, no fallback.

Usage on the robot, after `source <release>/bin/env.sh`:

  python3 fake_ball_publisher.py --json ~/ball_fake/fake_ball.json --mode world
  python3 fake_ball_publisher.py --mode camera --rate 18.6 --age-ms 100 --count 200   # smoke test
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import time
from pathlib import Path

JOINT_GROUPS = ("arm", "head", "leg", "waist")
IMU_PELVIS = "/aima/hal/imu/torso/state"
DEFAULT_JSON = Path.home() / "data/fake_ball/fake_ball.json"


def load_spec(path: Path) -> dict:
    """Read and check the derived geometry.  A missing key must fail now, not mid-run."""
    spec = json.loads(path.read_text())
    need = ["frame_id", "point_cam", "target_pelvis", "target_world", "pelvis_origin_world",
            "chain", "mount"]
    missing = [k for k in need if k not in spec]
    if missing:
        raise SystemExit(f"{path}: missing {', '.join(missing)}; regenerate it")
    for mode_key, want in (("point_cam", 3), ("target_pelvis", 3), ("target_world", 3),
                           ("pelvis_origin_world", 3)):
        if len(spec[mode_key]) != want:
            raise SystemExit(f"{path}: {mode_key} must have {want} elements")
    for link in spec["chain"]:
        for key in ("joint", "pos", "quat", "axis"):
            if key not in link:
                raise SystemExit(f"{path}: chain link {link!r} has no {key!r}")
    return spec


def stamp_ns_from_clock(node) -> int:
    now = node.get_clock().now()
    return int(now.nanoseconds)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--json", type=Path, default=DEFAULT_JSON)
    ap.add_argument("--mode", choices=("camera", "pelvis", "world"), default="world")
    ap.add_argument("--topic", default="/x2/tennis/ball_camera")
    ap.add_argument("--rate", type=float, default=18.6,
                    help="publish rate in Hz (default 18.6, the estimator's nominal rate)")
    ap.add_argument("--age-ms", type=float, default=100.0,
                    help="how far to backdate the capture stamp (default 100 ms, the middle of "
                         "the trained 0.10-0.18 s age window)")
    ap.add_argument("--count", type=int, default=0, help="stop after N messages (0 = forever)")
    ap.add_argument("--history-s", type=float, default=1.5,
                    help="how much joint/IMU history to keep so the point can be evaluated at the "
                         "capture stamp (default 1.5 s)")
    ap.add_argument("--ignore-imu", action="store_true",
                    help="world mode only: treat the pelvis as level instead of asking the IMU.  "
                         "Use it if the IMU's own roll/pitch is a mount offset rather than the "
                         "robot's attitude; a 7 deg tilt at a 0.7 m offset is 85 mm of ball shift")
    ap.add_argument("--quiet", action="store_true", help="no per-second summary line")
    args = ap.parse_args()
    if args.rate <= 0:
        raise SystemExit("--rate must be positive")
    if args.age_ms < 0:
        raise SystemExit("--age-ms must not be negative")

    spec = load_spec(args.json)
    needs_joints = args.mode in ("pelvis", "world")
    needs_imu = args.mode == "world"

    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.node import Node

    # The vendor message packages only exist where the robot's stack is installed, so they are
    # imported for the modes that need them and nowhere else: `--mode camera` runs anywhere ROS 2
    # and geometry_msgs exist, which is what makes an offline smoke test possible.
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Imu

    from fake_ball_kin import backdated_stamp_ns, euler_deg, point_for_mode

    class FakeBall(Node):
        def __init__(self) -> None:
            super().__init__("fake_ball_publisher")
            self.q = {}
            self.pelvis_quat = None
            self.started = False
            # (recv_ns, {joint: angle}, pelvis_quat) snapshots, so a publish can ask for the pose
            # of the capture stamp instead of the pose of this instant.
            self.history = collections.deque()
            self.ref_quat = None            # latched once, at the first complete sample
            self.history_miss = 0
            self.warned = False
            self.sent = 0
            self.last_report = time.monotonic()
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            self.pub = self.create_publisher(PointStamped, args.topic,
                                             QoSProfile(depth=1,
                                                        reliability=ReliabilityPolicy.BEST_EFFORT,
                                                        history=HistoryPolicy.KEEP_LAST))
            if needs_joints:
                try:
                    from aimdk_msgs.msg import JointStateArray
                except ModuleNotFoundError as exc:
                    raise SystemExit(
                        "aimdk_msgs is not importable: run inside the robot's environment "
                        "(source <release>/bin/env.sh) or use --mode camera, which needs only "
                        "geometry_msgs") from exc
                self.subs = [
                    self.create_subscription(JointStateArray,
                                             f"/aima/hal/joint/{group}/state",
                                             self.on_joints, qos)
                    for group in JOINT_GROUPS
                ]
            if needs_imu and not args.ignore_imu:
                from sensor_msgs.msg import Imu
                self.subs.append(self.create_subscription(Imu, IMU_PELVIS, self.on_imu, qos))
            elif needs_imu:
                self.get_logger().warn("--ignore-imu: the pelvis is treated as level; the ball "
                                       "offset then rides the joint-only attitude")
            period = 1.0 / args.rate
            self.timer = self.create_timer(period, self.tick)
            self.get_logger().info(
                f"publishing {args.mode} mode on {args.topic} at {args.rate:.1f} Hz, "
                f"stamp now-{args.age_ms:.0f} ms, frame {spec['frame_id']}")
            if args.mode == "camera":
                p = spec["point_cam"]
                self.get_logger().info(
                    f"constant camera-frame point {p[0]:+.4f} {p[1]:+.4f} {p[2]:+.4f} m "
                    f"(stand-off {math.dist((0, 0, 0), p):.3f} m)")
            else:
                self.get_logger().info(
                    "waiting for joint states" + (" and the pelvis IMU" if needs_imu else ""))

        def snapshot(self) -> None:
            """Keep the chain angles and the attitude together, with the receipt instant."""
            chain = {link["joint"]: self.q.get(link["joint"]) for link in spec["chain"]}
            if any(v is None for v in chain.values()):
                return
            now = stamp_ns_from_clock(self)
            # Cap the snapshot rate: the vendor streams can run at several hundred hertz, and 2 ms
            # is finer than the interpolation the controller itself does on a 50 Hz ring.
            if self.history and now - self.history[-1][0] < 2_000_000:
                return
            quat = self.pelvis_quat if needs_imu and not args.ignore_imu else (1.0, 0.0, 0.0, 0.0)
            self.history.append((now, chain, quat))
            horizon = int((args.history_s + 0.5) * 1e9)
            newest = self.history[-1][0]
            while self.history and newest - self.history[0][0] > horizon:
                self.history.popleft()

        def pose_at(self, t_ns: int):
            """Chain angles and attitude at `t_ns`, interpolated; None if the history is short."""
            if not self.history:
                return None
            oldest, newest = self.history[0][0], self.history[-1][0]
            if t_ns < oldest or t_ns > newest:
                # Ask for the nearest sample and count it: a gap here is a real gap, and it is
                # visible in the summary rather than silently interpolating past the buffer.
                self.history_miss += 1
                snap = self.history[0] if t_ns < oldest else self.history[-1]
                return snap[1], snap[2]
            lo = 0
            hi = len(self.history) - 1
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if self.history[mid][0] <= t_ns:
                    lo = mid
                else:
                    hi = mid
            t0, q0, u0 = self.history[lo]
            t1, q1, u1 = self.history[hi]
            span = t1 - t0
            if span <= 0:
                return q0, u0
            a = (t_ns - t0) / span
            q = {name: q0[name] + a * (q1[name] - q0[name]) for name in q0}
            u = tuple(u0[i] + a * (u1[i] - u0[i]) for i in range(4))
            return q, u

        def on_joints(self, msg) -> None:
            for joint in msg.joints:
                self.q[joint.name] = float(joint.position)
            self.started = True
            self.snapshot()

        def on_imu(self, msg) -> None:
            q = msg.orientation
            if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
                return                      # an all-zero quaternion is not an attitude
            self.pelvis_quat = (q.w, q.x, q.y, q.z)
            self.snapshot()

        def ready(self) -> bool:
            if needs_joints and not self.started:
                return False
            if needs_joints and any(j["joint"] not in self.q for j in spec["chain"]):
                return False
            if needs_imu and not args.ignore_imu and self.pelvis_quat is None:
                return False
            return True

        def tick(self) -> None:
            if not self.ready():
                if not self.warned:
                    missing = [j["joint"] for j in spec["chain"] if j["joint"] not in self.q]
                    need_imu = needs_imu and not args.ignore_imu and self.pelvis_quat is None
                    self.get_logger().warn(
                        "inputs not ready yet, publishing nothing; missing joints: "
                        + (", ".join(missing) if missing else "-")
                        + (", pelvis imu" if need_imu else ""))
                    self.warned = True
                return
            self.warned = False
            ns = backdated_stamp_ns(stamp_ns_from_clock(self), args.age_ms)
            if self.ref_quat is None:
                self.ref_quat = self.pelvis_quat or (1.0, 0.0, 0.0, 0.0)
                r, pitch, y = euler_deg(self.ref_quat)
                self.get_logger().info(
                    f"latched the room frame at pelvis roll {r:+.1f} pitch {pitch:+.1f} "
                    f"yaw {y:+.1f} deg; the ball is 0.4 m above the plate in THAT frame")
            if needs_joints:
                pose = self.pose_at(ns)
                if pose is None:
                    return
                angles, quat = pose
                joint_value = lambda name: angles[name]          # noqa: E731
            else:
                quat = self.ref_quat
                joint_value = lambda name: 0.0                    # noqa: E731
            point = point_for_mode(args.mode, spec, joint_value, quat or self.ref_quat,
                                   ref_quat=self.ref_quat)
            msg = PointStamped()
            msg.header.frame_id = spec["frame_id"]
            msg.header.stamp.sec = ns // 1_000_000_000
            msg.header.stamp.nanosec = ns % 1_000_000_000
            msg.point.x, msg.point.y, msg.point.z = (float(x) for x in point)
            self.pub.publish(msg)
            self.sent += 1
            if not args.quiet and time.monotonic() - self.last_report >= 1.0:
                self.last_report = time.monotonic()
                extra = ""
                if args.mode == "world" and self.pelvis_quat is not None:
                    r, pitch, y = euler_deg(self.pelvis_quat)
                    extra = f", pelvis roll {r:+.1f} pitch {pitch:+.1f} yaw {y:+.1f} deg"
                self.get_logger().info(
                    f"sent {self.sent}: point {msg.point.x:+.4f} {msg.point.y:+.4f} "
                    f"{msg.point.z:+.4f} m, stand-off {math.dist((0, 0, 0), point):.3f} m, "
                    f"age {args.age_ms:.0f} ms{extra}"
                    + (f", history misses {self.history_miss}" if self.history_miss else ""))
            if args.count and self.sent >= args.count:
                raise SystemExit(0)

    rclpy.init()
    node = FakeBall()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.get_logger().info(f"stopped after {node.sent} messages")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
