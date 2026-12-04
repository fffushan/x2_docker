#!/usr/bin/env python3
"""Report the tracking status of the motion-capture bodies the controller needs.

The controller refuses every frame unless BOTH the robot body and the ball body report
`tracking_valid: true` (`mocap_ball_adapter.cc`, `MocapBallToPelvis`).  When that happens the
console says only "no ball estimate yet", which does not distinguish a dead relay from a lost
rigid body.  This script says which body is missing, invalid, or frozen.

Reads the same topic with the same payload the controller reads.  Subscribes only.

  python3 tools/mocap_tracking_check.py                        # 1 Hz until Ctrl-C
  python3 tools/mocap_tracking_check.py --once                 # one line, exit 1 if unusable
  python3 tools/mocap_tracking_check.py --config <hardware yaml>
  python3 tools/mocap_tracking_check.py --duration 20 --interval 0.5
"""
from __future__ import annotations

import argparse
import json
import sys
import time

DEFAULT_TOPIC = "/optitrack/frames"
DEFAULT_ROBOT = "robot-234"
DEFAULT_BALL = "Tennis_10MK"


def read_config(path: str):
    """Topic and body names exactly as the controller will read them."""
    import yaml

    with open(path) as handle:
        root = yaml.safe_load(handle) or {}
    hardware = root.get("hardware") or root
    ball = (hardware.get("ball_observation") or {})
    mocap = (ball.get("mocap") or {})
    return (mocap.get("topic") or DEFAULT_TOPIC,
            mocap.get("robot_body") or DEFAULT_ROBOT,
            mocap.get("ball_body") or DEFAULT_BALL,
            bool(mocap))


class BodyStats:
    """Per-body counters over one reporting interval."""

    def __init__(self):
        self.frames = 0
        self.present = 0
        self.valid = 0
        self.errors = []
        self.last_pos = None
        self.last_change = time.monotonic()
        self.seen = 0
        self.seen_present = 0
        self.seen_valid = 0

    def feed(self, body):
        self.frames += 1
        self.seen += 1
        if body is None:
            return
        self.present += 1
        self.seen_present += 1
        if body.get("tracking_valid"):
            self.valid += 1
            self.seen_valid += 1
            self.errors.append(float(body.get("mean_error_m") or 0.0))
        pos = body.get("position_m")
        if pos and all(isinstance(v, (int, float)) for v in pos):
            pos = [float(v) for v in pos]
            if self.last_pos is None or max(abs(a - b) for a, b in zip(pos, self.last_pos)) > 1e-4:
                self.last_pos, self.last_change = pos, time.monotonic()

    def frozen_for(self) -> float:
        return time.monotonic() - self.last_change

    def new_window(self):
        """Clear the per-interval counters only: the last position and its age must survive, or a
        frozen body would look freshly moved at the start of every interval."""
        self.frames = self.present = self.valid = 0
        self.errors = []


def verdict(body: BodyStats, lifetime: bool = False) -> str:
    frames = body.seen if lifetime else body.frames
    present = body.seen_present if lifetime else body.present
    valid = body.seen_valid if lifetime else body.valid
    if frames == 0 or present == 0:
        return "ABSENT   (no frame carried this body)"
    if valid == 0:
        return "INVALID  (present, tracking_valid false - the solver has no fix)"
    if valid < frames:
        return f"PARTIAL  ({frames - valid}/{frames} frames invalid)"
    return "OK"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", help="hardware yaml: take the topic and both body names from it")
    ap.add_argument("--topic")
    ap.add_argument("--robot-body")
    ap.add_argument("--ball-body")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between reports (default 1)")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds")
    ap.add_argument("--once", action="store_true", help="one report, then exit non-zero if unusable")
    ap.add_argument("--quiet", action="store_true", help="print only warnings and the summary")
    ap.add_argument("--positions", action="store_true",
                    help="print every body's world position each interval: roll the ball on a"
                         " surface and the spread of its height gives the pivot offset and the"
                         " centre height")
    args = ap.parse_args()

    topic, robot_name, ball_name = args.topic, args.robot_body, args.ball_body
    if args.config:
        try:
            cfg_topic, cfg_robot, cfg_ball, present = read_config(args.config)
        except Exception as error:
            print(f"cannot read {args.config}: {error}")
            return 2
        if not present:
            print(f"{args.config} declares no hardware.ball_observation.mocap block")
            return 2
        topic, robot_name = topic or cfg_topic, robot_name or cfg_robot
        ball_name = ball_name or cfg_ball
    topic = topic or DEFAULT_TOPIC
    robot_name = robot_name or DEFAULT_ROBOT
    ball_name = ball_name or DEFAULT_BALL
    names = (robot_name, ball_name)

    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except Exception as error:
        print(f"ROS is not available here ({error}); run this on the robot")
        return 2

    rclpy.init()
    node = rclpy.create_node("mocap_tracking_check")
    stats = {name: BodyStats() for name in names}
    totals = {"frames": 0, "undecodable": 0, "frame_ids": [], "first_mono": None}
    last_id = [None]

    def cb(msg):
        totals["frames"] += 1
        try:
            frame = json.loads(msg.data)
        except Exception:
            totals["undecodable"] += 1
            return
        if len(totals["frame_ids"]) < 20000:
            totals["frame_ids"].append(frame.get("frame_id"))
        if totals["first_mono"] is None:
            totals["first_mono"] = time.monotonic()
        bodies = frame.get("rigid_bodies") or []
        found = {}
        for body in bodies:
            if isinstance(body, dict):
                found[body.get("name")] = body
        for name in names:
            stats[name].feed(found.get(name))

    node.create_subscription(String, topic, cb,
                             QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                                        history=HistoryPolicy.KEEP_LAST))
    print(f"topic {topic}, bodies {robot_name!r} and {ball_name!r}; waiting for a frame",
          flush=True)

    started = time.monotonic()
    next_report = started + args.interval
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    exit_code = 0
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
            now = time.monotonic()
            if now < next_report:
                continue
            next_report = now + args.interval
            span = now - started
            if args.once and totals["frames"] == 0 and span < 10.0:
                continue      # discovery is not instant; reporting before a frame proves nothing
            rate = totals["frames"] / span if span > 0 else 0.0
            lines, problems = [], []
            if args.positions:
                for name in names:
                    pos = stats[name].last_pos
                    if pos is None:
                        print(f"  {name:<12} no position yet", flush=True)
                    else:
                        print(f"  {name:<12} world [{pos[0]:+.4f} {pos[1]:+.4f} {pos[2]:+.4f}]",
                              flush=True)
                for body in stats.values():
                    body.new_window()
                continue
            for name in names:
                body = stats[name]
                state = verdict(body)
                error = (f"{1000 * min(body.errors):.1f}-{1000 * max(body.errors):.1f} mm"
                         if body.errors else "-")
                frozen = body.frozen_for()
                frozen_note = ""
                if body.valid and frozen > 5.0:
                    # A ball at rest does not move, so only a frozen ROBOT pose is a fault: that is
                    # how Motive reports a body it can no longer solve but still publishes.
                    if name == robot_name:
                        frozen_note = f"  FROZEN {frozen:.0f} s"
                        problems.append(f"{name} pose has not changed for {frozen:.0f} s")
                    else:
                        frozen_note = f"  still {frozen:.0f} s (expected for a ball at rest)"
                lines.append(f"  {name:<12} {state:<10} mean_error {error:<16}{frozen_note}")
                if state.startswith(("ABSENT", "INVALID")):
                    problems.append(f"{name} {state.split()[0].lower()}")
                elif state.startswith("PARTIAL"):
                    problems.append(f"{name} arrived invalid in some frames")
            header = (f"t={span:6.1f}s  {totals['frames']:5d} frames  {rate:5.1f} Hz"
                      f"  undecodable={totals['undecodable']}")
            if problems or not args.quiet:
                print(header, flush=True)
                print("\n".join(lines), flush=True)
                if problems:
                    print(f"  -> unusable: {'; '.join(sorted(set(problems)))}", flush=True)
            for body in stats.values():
                body.new_window()
            if args.once:
                ok = all(not p for p in problems)
                exit_code = 0 if ok else 1
                break
            if args.duration and span >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    ids = [i for i in totals["frame_ids"] if isinstance(i, int)]
    span = max(time.monotonic() - started, 1e-6)
    print(f"\nsummary: {totals['frames']} frames in {span:.1f} s"
          f" ({totals['frames']/span:.1f} Hz), undecodable={totals['undecodable']}")
    if len(ids) >= 2:
        gaps = [b - a for a, b in zip(ids, ids[1:])]
        missing = sum(g - 1 for g in gaps if g > 1)
        print(f"  frame_id range {min(ids)}..{max(ids)}, {missing} ids skipped"
              f" ({100.0 * missing / max(1, max(ids) - min(ids) + 1):.1f} % not delivered)")
        if any(g < 0 for g in gaps):
            print("  frame_id went backwards: the relay restarted")
    for name in names:
        print(f"  {name:<12} {verdict(stats[name], lifetime=True)}")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
