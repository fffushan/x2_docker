#!/usr/bin/env python3
"""Log motion capture and joint encoders on ONE clock, for a latency measurement.

Why this exists
---------------
The OptiTrack feed is precise (sub-millimetre rigid-body residuals) but its timestamps are not on
the robot's clock: `motive_timestamp_s` is Motive application uptime and `received_at_unix_ms` is
stamped on the upstream relay host, whose clock measured ~869 ms behind the robot's.  So the only
way to price the capture path is to observe one physical event in two channels that share a clock:

  * the joint encoders, whose sample time is the HAL's own `meas_stamp`;
  * the motion capture, whose only usable stamp is the moment the robot process received it.

Every row therefore carries `t_recv_ns`, taken as the FIRST statement of the ROS callback from
CLOCK_MONOTONIC_RAW.  That clock is system-wide, so streams captured by different threads are
comparable to the nanosecond, and it cannot step under NTP the way CLOCK_REALTIME can.  The wall
clock is recorded once in meta.json, only to anchor the file to a date.

What is recorded
----------------
  mocap.csv      t_recv_ns, frame_id, motive_timestamp_s, received_at_unix_ms, body count, and the
                 `robot-234` and `Tennis_10MK` poses with `mean_error_m` and `tracking_valid`
  mocap_raw.csv  t_recv_ns and the exact payload, so a later body or field is not lost
  joints.csv     t_recv_ns, group, header stamp, meas_stamp, sequence, DomainErrorState, then
                 one row per joint: position, velocity, effort, error_code

                 `--groups leg` logs one group only.  That matters for a latency measurement: the
                 receipt time is the only trustworthy stamp here, and its delivery jitter grows with
                 the number of streams (measured p95 10 ms with all four groups, see the run notes
                 below), so logging one group keeps the encoder channel sharp.

                 Both stamps live in `header`, not in the array message itself, and on .234
                 `header.meas_stamp` is (0, 0) — the vendor does not fill its own measurement
                 stamp.  `header.stamp` is filled on the robot clock, so it is the encoder event
                 time, and it is the column the latency test must use.
  imu.csv        t_recv_ns, header stamp, orientation, angular velocity, linear acceleration
  ball.csv       t_recv_ns, header stamp, frame_id, x, y, z, range -- the estimate from
                 /x2/tennis/ball_camera (geometry_msgs/PointStamped, in the stereo camera OPTICAL
                 frame), so `range` is the camera-to-ball distance itself
  status.csv     t_recv_ns and the `/optitrack/status` health JSON
  meta.json      argv, host, start/stop on both clocks, counts, rates, and every diagnostic

Both JSON payloads are written as JSON string literals, so a CSV reader returns the original text
after one unquoting step and no comma can break the file.

This script subscribes only.  It publishes nothing to the robot.

Usage (on the robot, after sourcing ROS and the vendor workspace)
-----------------------------------------------------------------
  python3 mocap_logger.py --probe               # 6 s rate/field check, writes no files
  python3 mocap_logger.py --duration 60
  python3 mocap_logger.py --duration 0          # until Ctrl-C, SIGHUP or SIGTERM

The output directory defaults to ~/mocap_log/<UTC stamp>.  A clean stop flushes and prints a
summary; SIGHUP is handled, so a dropped SSH session still closes the files.

Calibration placements
----------------------
`--tape 1.234` (alias `--tap`) records a tape distance from the reference point to the ball centre,
shortens the default run to 3 s, and writes the run into a numbered placement directory under a
session, so ten readings arrive as `calib_<date>/p01 ... p10` and can be fitted as one set:

  python3 mocap_logger.py --tape 1.234          # 3 s, then exits
  python3 mocap_logger.py --tape 1.234 --duration 5

The end summary prints the camera's own median |point| next to the tape value, which is an immediate
per-placement check on the estimate before anything is fitted.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import sys
import threading
import time

MOCAP_TOPIC = "/optitrack/frames"
STATUS_TOPIC = "/optitrack/status"
IMU_TOPIC = "/aima/hal/imu/torso/state"
BALL_TOPIC = "/x2/tennis/ball_camera"
BALL_TYPE = "geometry_msgs/msg/PointStamped"
ALL_GROUPS = ("leg", "waist", "arm", "head")
JOINT_GROUPS = ALL_GROUPS
ROBOT_BODY = "robot-234"
BALL_BODY = "Tennis_10MK"

# Measured on .234 with `ros2 topic info -v`: /optitrack/frames and /optitrack/status are RELIABLE,
# while every /aima/hal/joint/*/state and /aima/hal/imu/torso/state publisher is BEST_EFFORT with
# TRANSIENT_LOCAL durability.  A RELIABLE subscriber does not match a BEST_EFFORT publisher at all,
# so the HAL streams receive nothing unless we ask for BEST_EFFORT.  The mocap streams keep
# RELIABLE because that is what their publisher offers and it buffers for us.
HAL_RELIABILITY = "best_effort"
MOCAP_RELIABILITY = "reliable"

MOCAP_COLUMNS = (
    "t_recv_ns", "frame_id", "motive_s", "recv_unix_ms", "nbodies",
    "robot_valid", "robot_err", "robot_x", "robot_y", "robot_z",
    "robot_qx", "robot_qy", "robot_qz", "robot_qw",
    "ball_valid", "ball_err", "ball_x", "ball_y", "ball_z",
    "ball_qx", "ball_qy", "ball_qz", "ball_qw",
)
JOINT_COLUMNS = (
    "t_recv_ns", "group", "hdr_stamp_ns", "meas_stamp_ns", "seq", "dom_state",
    "joint", "pos", "vel", "eff", "err",
)
IMU_COLUMNS = ("t_recv_ns", "hdr_stamp_ns", "ox", "oy", "oz", "ow", "wx", "wy", "wz", "ax", "ay", "az")
BALL_COLUMNS = ("t_recv_ns", "hdr_stamp_ns", "frame_id", "x", "y", "z", "range")
RAW_COLUMNS = ("t_recv_ns", "json")
STATUS_COLUMNS = ("t_recv_ns", "json")


# --------------------------------------------------------------------------------------------
# pure helpers: no rclpy, so the tests run on a laptop
# --------------------------------------------------------------------------------------------
def now_ns() -> int:
    """CLOCK_MONOTONIC_RAW in NANOSECONDS.  `time.clock_gettime` returns float SECONDS, and mixing
    the two once cost a whole self-test: every receipt stamp collapsed to 1 s and the deadline
    never arrived."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


def deadline_ns(start_ns: int, duration_s: float):
    """Stop time on the same scale as `start_ns`; None means run until interrupted."""
    return None if duration_s <= 0 else int(start_ns) + int(duration_s * 1e9)


def elapsed_s(now_ns: int, start_ns: int) -> float:
    return (int(now_ns) - int(start_ns)) / 1e9


def stamp_ns(sec: int, nanosec: int) -> int:
    """A ROS builtin_interfaces/Time on the nanosecond scale."""
    return int(sec) * 1_000_000_000 + int(nanosec)


def parse_mocap(text: str):
    """Decode one /optitrack/frames payload. Returns None when the frame is not usable."""
    try:
        frame = json.loads(text)
    except (ValueError, TypeError):
        return None
    if not isinstance(frame, dict) or not isinstance(frame.get("rigid_bodies"), list):
        return None
    bodies = {}
    for body in frame.get("rigid_bodies") or []:
        name = body.get("name")
        if isinstance(name, str):
            bodies[name] = body
    return {
        "frame_id": frame.get("frame_id"),
        "motive_s": frame.get("motive_timestamp_s"),
        "recv_unix_ms": frame.get("received_at_unix_ms"),
        "bodies": bodies,
        "nbodies": len(frame.get("rigid_bodies") or []),
    }


def _f(value) -> str:
    """Fixed-point, no exponent, 1e-12 resolution: enough for a sub-millimetre residual in metres."""
    if value is None:
        return ""
    try:
        return f"{float(value):.12f}"
    except (TypeError, ValueError):
        return ""


def _s(value) -> str:
    return "" if value is None else str(value)


def _body_cells(body):
    """(valid, err, x, y, z, qx, qy, qz, qw) with empty cells for a missing or partial body."""
    if not body:
        return [""] * 9
    position = body.get("position_m") or []
    quat = body.get("orientation_xyzw") or []
    cells = ["1" if body.get("tracking_valid") else "0", _f(body.get("mean_error_m"))]
    cells += [_f(v) for v in position[:3]] + [""] * max(0, 3 - len(position))
    cells += [_f(v) for v in quat[:4]] + [""] * max(0, 4 - len(quat))
    return cells


def mocap_row(t_recv_ns: int, parsed) -> list:
    """One wide mocap row. A missing body leaves its cells empty rather than zero."""
    if parsed is None:
        return [str(t_recv_ns)] + [""] * (len(MOCAP_COLUMNS) - 1)
    cells = [str(t_recv_ns), _s(parsed.get("frame_id")), _f(parsed.get("motive_s")),
             _s(parsed.get("recv_unix_ms")), _s(parsed.get("nbodies"))]
    cells += _body_cells(parsed["bodies"].get(ROBOT_BODY))
    cells += _body_cells(parsed["bodies"].get(BALL_BODY))
    return cells


def joint_rows(group: str, t_recv_ns: int, hdr_ns: int, meas_ns: int, seq, dom_state, joints) -> list:
    """One row per joint. Each joint is (name, position, velocity, effort, error_code)."""
    head = [str(t_recv_ns), group, str(hdr_ns), str(meas_ns), _s(seq), _s(dom_state)]
    rows = []
    for joint in joints:
        name, pos, vel, eff, err = joint
        rows.append(head + [str(name), _f(pos), _f(vel), _f(eff), _s(err)])
    return rows


def ball_row(t_recv_ns: int, hdr_ns: int, frame_id: str, point, ) -> list:
    """One ball estimate. `range` is the norm of the point, which for a point in the camera optical
    frame IS the camera-to-ball distance, so it can be compared with a tape reading directly."""
    x, y, z = (float(v) for v in point)
    return [str(t_recv_ns), str(hdr_ns), str(frame_id), _f(x), _f(y), _f(z),
            _f((x * x + y * y + z * z) ** 0.5)]


def resolve_message_type(spec: str):
    """'geometry_msgs/msg/PointStamped' -> ('geometry_msgs', 'msg', 'PointStamped')."""
    package, _, rest = spec.partition("/")
    kind, _, name = rest.partition("/")
    if not (package and kind and name):
        raise ValueError(f"message type must look like pkg/msg/Type, got {spec!r}")
    return package, kind, name


def next_placement(root: str) -> str:
    """Next free p<NN> directory under a calibration session directory."""
    import re

    if not os.path.isdir(root):
        return os.path.join(root, "p01")
    used = [int(name[1:]) for name in os.listdir(root)
            if re.fullmatch(r"p\d+", name) and os.path.isdir(os.path.join(root, name))]
    return os.path.join(root, f"p{(max(used) + 1) if used else 1:02d}")


def describe_ranges(ranges):
    """Median/min/max of a list of ranges, or None. Kept pure so the summary can be tested."""
    if not ranges:
        return None
    ordered = sorted(ranges)
    return {"n": len(ordered), "median": ordered[len(ordered) // 2],
            "min": ordered[0], "max": ordered[-1]}


def imu_row(t_recv_ns: int, hdr_ns: int, orientation, angular_velocity, linear_acceleration) -> list:
    cells = [str(t_recv_ns), str(hdr_ns)]
    for vector in (orientation, angular_velocity, linear_acceleration):
        cells += [_f(v) for v in vector]
    return cells


def summarise(counts, span_s, frame_ids, delays, dom_states, groups, zero_meas, bad_mocap):
    """The numbers printed at the end. Separate from the run so it can be tested."""
    gaps = [b - a for a, b in zip(frame_ids, frame_ids[1:]) if b != a]
    out = {
        "duration_s": round(span_s, 3),
        "messages": dict(counts),
        "rates_hz": {k: round(v / span_s, 2) for k, v in counts.items()} if span_s > 0 else {},
        "joint_groups": dict(groups),
        "dom_state": {str(k): v for k, v in sorted(dom_states.items())},
        "zero_meas_stamp": dict(zero_meas),
        "mocap": {"frames": len(frame_ids), "bad": bad_mocap,
                  "frame_id_first": frame_ids[0] if frame_ids else None,
                  "frame_id_last": frame_ids[-1] if frame_ids else None,
                  "ids_skipped": sum(g - 1 for g in gaps if g > 1),
                  "id_gap_pairs": sum(1 for g in gaps if g > 1)},
        "meas_to_recv_ms": {},
    }
    for name, values in delays.items():
        if values:
            values = sorted(values)
            out["meas_to_recv_ms"][name] = {"median": round(values[len(values) // 2] / 1e6, 3),
                                            "max": round(values[-1] / 1e6, 3)}
    return out


# --------------------------------------------------------------------------------------------
# the run
# --------------------------------------------------------------------------------------------
class Streams:
    """Buffers one list per output file. The writer thread drains them under one lock."""

    FILES = ("mocap", "raw", "joints", "imu", "ball", "status")

    def __init__(self):
        self.lock = threading.Lock()
        self.mocap, self.raw, self.joints, self.imu, self.ball, self.status = [], [], [], [], [], []
        self.counts = {"mocap": 0, "joints": 0, "imu": 0, "ball": 0, "status": 0}
        self.ball_ranges = []
        self.frame_ids = []
        self.dom_states = {}
        self.groups = {}
        self.zero_meas = {}
        self.delays = {}
        self.bad_mocap = 0
        self.stopped = threading.Event()

    def drain(self):
        with self.lock:
            out = {name: getattr(self, name) for name in self.FILES}
            for name in self.FILES:
                setattr(self, name, [])
        return out


def lines_of(rows):
    """Join finished rows into terminated lines. The callbacks do this, so the writer thread holds
    the GIL for one C-level join and one write per drain instead of a Python loop per row."""
    return [",".join(row) + "\n" for row in rows]


def _open_writer(path, columns):
    handle = open(path, "w", encoding="utf-8", buffering=1 << 20)
    handle.write(",".join(columns) + "\n")
    return handle


def write_loop(streams: Streams, handles, interval_s: float):
    while not streams.stopped.wait(interval_s):
        _flush(streams.drain(), handles)


def _flush(buffers, handles):
    for name in Streams.FILES:
        handle = handles[name]
        if buffers[name]:
            handle.write("".join(buffers[name]))
            handle.flush()


def probe(args) -> int:
    """Report the type, rate and field layout of every stream, then exit. Writes no files."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    from aimdk_msgs.msg import JointStateArray
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = Node("mocap_probe")
    qos = QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    hal = QoSProfile(depth=400, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)
    counts, samples = {}, {}

    def see(name, sample=None):
        counts[name] = counts.get(name, 0) + 1
        if sample is not None and name not in samples:
            samples[name] = sample

    node.create_subscription(String, MOCAP_TOPIC,
                             lambda m: see("mocap", parse_mocap(m.data)), qos)
    node.create_subscription(String, STATUS_TOPIC, lambda m: see("status", m.data.strip()), qos)

    def make_joint_cb(group):
        def cb(msg):
            see(group, [(j.name, j.position, j.velocity, j.effort, j.error_code) for j in msg.joints]
                + [("__edges__", msg.header.meas_stamp.sec, msg.header.meas_stamp.nanosec,
                    msg.header.stamp.sec, msg.header.stamp.nanosec, msg.header.sequence,
                    msg.state.value)])
        return cb

    for group in JOINT_GROUPS:
        node.create_subscription(JointStateArray, f"/aima/hal/joint/{group}/state",
                                 make_joint_cb(group), hal)
    node.create_subscription(Imu, IMU_TOPIC, lambda m: see("imu", m.header.frame_id), hal)
    try:
        package, kind, name = resolve_message_type(args.ball_type)
        ball_class = getattr(__import__(f"{package}.{kind}", fromlist=[name]), name)

        def ball_cb(msg):
            point = msg.point
            see("ball", ((point.x ** 2 + point.y ** 2 + point.z ** 2) ** 0.5, msg.header.frame_id))
        node.create_subscription(ball_class, args.ball_topic, ball_cb, hal)
    except Exception as error:
        print(f"  ball probe unavailable: {error}")

    start = time.time()
    while time.time() - start < args.probe_s:
        rclpy.spin_once(node, timeout_sec=0.05)
    elapsed = time.time() - start
    print(f"probe over {elapsed:.2f} s")
    for name in sorted(counts):
        print(f"  {name:7s} {counts[name]:6d} msgs  {counts[name] / elapsed:7.1f} Hz")
    if samples.get("mocap"):
        print("  mocap:", "bodies", sorted(samples["mocap"]["bodies"]),
              "frame_id", samples["mocap"]["frame_id"])
    if samples.get("status"):
        print("  status:", samples["status"][:200])
    if samples.get("imu"):
        print("  imu frame_id:", samples["imu"])
    if isinstance(samples.get("ball"), tuple):
        print(f"  ball range {samples['ball'][0]:.3f} m in frame {samples['ball'][1]!r}")
    for group in JOINT_GROUPS:
        if group not in samples:
            continue
        joints = [row for row in samples[group] if row[0] != "__edges__"]
        edges = [row for row in samples[group] if row[0] == "__edges__"]
        print(f"  {group:6s} {len(joints)} joints: {[j[0] for j in joints]}")
        if edges:
            _, ms, mn, hs, hn, seq, state = edges[0]
            print(f"         meas_stamp {ms}.{mn:09d}  header {hs}.{hn:09d}  seq {seq}  state {state}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


def run(args) -> int:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    from aimdk_msgs.msg import JointStateArray
    from sensor_msgs.msg import Imu

    groups = tuple(part.strip() for part in args.groups.split(",") if part.strip())
    unknown = [g for g in groups if g not in ALL_GROUPS]
    if unknown or not groups:
        print(f"--groups must be a subset of {ALL_GROUPS}, got {args.groups!r}")
        return 2
    ball_topic = None if args.no_ball else args.ball_topic
    ball_type = args.ball_type
    if args.out:
        out_dir = args.out
    elif args.tape is not None:
        # a calibration session: keep the placements together as p01, p02, ... so they can be
        # fitted as one set instead of ten scattered directories
        session = args.session or os.path.join(
            os.path.expanduser("~"), "mocap_log",
            "calib_" + time.strftime("%Y%m%d", time.gmtime()))
        out_dir = next_placement(session)
    else:
        out_dir = os.path.join(os.path.expanduser("~"), "mocap_log",
                               time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
    os.makedirs(out_dir, exist_ok=True)
    streams = Streams()
    handles = {
        "mocap": _open_writer(os.path.join(out_dir, "mocap.csv"), MOCAP_COLUMNS),
        "raw": _open_writer(os.path.join(out_dir, "mocap_raw.csv"), RAW_COLUMNS),
        "joints": _open_writer(os.path.join(out_dir, "joints.csv"), JOINT_COLUMNS),
        "imu": _open_writer(os.path.join(out_dir, "imu.csv"), IMU_COLUMNS),
        "ball": _open_writer(os.path.join(out_dir, "ball.csv"), BALL_COLUMNS),
        "status": _open_writer(os.path.join(out_dir, "status.csv"), STATUS_COLUMNS),
    }

    rclpy.init()
    node = Node("mocap_logger")
    depth = max(1, int(args.depth))
    qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    hal = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)
    def mocap_cb(msg):
        t_ns = now_ns()                             # first statement: this is the receipt time
        text = msg.data
        parsed = parse_mocap(text)
        row = lines_of([mocap_row(t_ns, parsed)])[0]
        with streams.lock:
            streams.mocap.append(row)
            streams.raw.append(str(t_ns) + "," + json.dumps(text) + "\n")
            streams.counts["mocap"] += 1
            if parsed is None:
                streams.bad_mocap += 1
            elif parsed.get("frame_id") is not None:
                streams.frame_ids.append(int(parsed["frame_id"]))

    def status_cb(msg):
        t_ns = now_ns()
        with streams.lock:
            streams.status.append(str(t_ns) + "," + json.dumps(msg.data) + "\n")
            streams.counts["status"] += 1

    def make_joint_cb(group):
        def cb(msg):
            t_ns = now_ns()
            hdr_ns = stamp_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
            meas_ns = stamp_ns(msg.header.meas_stamp.sec, msg.header.meas_stamp.nanosec)
            joints = [(j.name, j.position, j.velocity, j.effort, j.error_code) for j in msg.joints]
            rows = lines_of(joint_rows(group, t_ns, hdr_ns, meas_ns, msg.header.sequence,
                                        msg.state.value, joints))
            with streams.lock:
                streams.joints.extend(rows)
                streams.counts["joints"] += 1
                streams.groups[group] = streams.groups.get(group, 0) + 1
                state = int(msg.state.value)
                streams.dom_states[state] = streams.dom_states.get(state, 0) + 1
                if meas_ns <= 0:
                    streams.zero_meas[group] = streams.zero_meas.get(group, 0) + 1
                else:
                    streams.delays.setdefault(group, []).append(t_ns - meas_ns)
        return cb

    def ball_cb(msg):
        t_ns = now_ns()
        hdr_ns = stamp_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
        point = msg.point
        row = lines_of([ball_row(t_ns, hdr_ns, msg.header.frame_id,
                                 (point.x, point.y, point.z))])[0]
        span = (point.x ** 2 + point.y ** 2 + point.z ** 2) ** 0.5
        with streams.lock:
            streams.ball.append(row)
            streams.counts["ball"] += 1
            streams.ball_ranges.append(span)

    def imu_cb(msg):
        t_ns = now_ns()
        hdr_ns = stamp_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
        q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        row = lines_of([imu_row(t_ns, hdr_ns, (q.x, q.y, q.z, q.w), (w.x, w.y, w.z),
                                (a.x, a.y, a.z))])[0]
        with streams.lock:
            streams.imu.append(row)
            streams.counts["imu"] += 1

    group = ReentrantCallbackGroup()
    node.create_subscription(String, MOCAP_TOPIC, mocap_cb, qos, callback_group=group)
    node.create_subscription(String, STATUS_TOPIC, status_cb, qos, callback_group=group)
    for name in groups:
        node.create_subscription(JointStateArray, f"/aima/hal/joint/{name}/state",
                                 make_joint_cb(name), hal, callback_group=group)
    node.create_subscription(Imu, IMU_TOPIC, imu_cb, hal, callback_group=group)
    if ball_topic:
        try:
            package, kind, name = resolve_message_type(ball_type)
            ball_class = getattr(__import__(f"{package}.{kind}", fromlist=[name]), name)
            node.create_subscription(ball_class, ball_topic, ball_cb, hal, callback_group=group)
            print(f"  ball estimate from {ball_topic} ({ball_type})")
        except Exception as error:                      # no ROS package, no subscription, still logs
            print(f"  WARNING no ball subscription ({ball_type} on {ball_topic}): {error}")
            ball_topic = None
    else:
        print("  ball estimate not recorded (--no-ball)")

    writer = threading.Thread(target=write_loop, args=(streams, handles, 2.0), daemon=True)
    writer.start()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    stop = threading.Event()
    reason = ["duration"]

    def on_signal(signum, _frame):
        reason[0] = signal.Signals(signum).name.lower()
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)

    print(f"logging to {out_dir}")
    print(f"  {MOCAP_TOPIC}, joint groups {groups}, {IMU_TOPIC}; publishes nothing")
    print(f"  reader depth {depth} per stream (a deep queue would add depth/rate seconds to every "
          f"receipt stamp)")
    if args.tape is not None:
        print(f"  placement {os.path.basename(out_dir)}: tape {args.tape:.3f} m "
              f"({args.tape_ref} to ball centre)")
    if args.tape2 is not None:
        print(f"  second tape {args.tape2:.3f} m ({args.tape2_ref} to the same ball centre)")
    print("  stop with Ctrl-C" if args.duration <= 0 else f"  stopping after {args.duration:.0f} s")
    t_start = now_ns()
    realtime_start = int(time.time() * 1e9)
    deadline = deadline_ns(t_start, args.duration)
    while not stop.is_set():
        if deadline is not None and now_ns() >= deadline:
            break
        # wait for a key press or up to 5 s, but never past the deadline: otherwise a 3 s run
        # silently records 5 s and the printed duration is not the duration that was asked for
        wait_s = 5.0 if deadline is None else max(0.01, min(5.0, elapsed_s(deadline, now_ns())))
        if stop.wait(wait_s):
            break
        with streams.lock:
            counts = dict(streams.counts)
        elapsed = elapsed_s(now_ns(), t_start)
        print(f"  {elapsed:6.1f} s  mocap {counts['mocap']:6d}  joints {counts['joints']:7d}  "
              f"imu {counts['imu']:6d}  status {counts['status']:4d}", flush=True)

    executor.shutdown(timeout_sec=2.0)
    executor.remove_node(node)
    # Destroy nothing while a spin thread can still touch the entities: on Humble that prints
    # "cannot use Destroyable because destruction was requested" once per thread.
    spin_thread.join(timeout=5.0)
    clean_shutdown = not spin_thread.is_alive()
    streams.stopped.set()
    writer.join(timeout=5.0)
    _flush(streams.drain(), handles)
    for handle in handles.values():
        handle.close()
    if clean_shutdown:
        node.destroy_node()
    rclpy.shutdown()

    t_end = now_ns()
    span = elapsed_s(t_end, t_start)
    with streams.lock:
        report = summarise(dict(streams.counts), span, list(streams.frame_ids),
                           dict(streams.delays), dict(streams.dom_states), dict(streams.groups),
                           dict(streams.zero_meas), streams.bad_mocap)
    report.update({"tape_m": args.tape, "tape_ref": args.tape_ref,
                   "tape2_m": args.tape2, "tape2_ref": args.tape2_ref,
                   "ball": {"topic": ball_topic, "type": ball_type,
                            "messages": dict(streams.counts).get("ball", 0),
                            "range": describe_ranges(list(streams.ball_ranges))},
                   "argv": sys.argv, "host": socket.gethostname(), "out_dir": out_dir,
                   "start_mono_ns": t_start, "end_mono_ns": t_end,
                   "start_realtime_ns": realtime_start, "stop_reason": reason[0],
                   "columns": {"mocap": list(MOCAP_COLUMNS), "joints": list(JOINT_COLUMNS),
                               "imu": list(IMU_COLUMNS)}})
    with open(os.path.join(out_dir, "meta.json"), "w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, sort_keys=True)
        handle.write("\n")

    print(f"\nstopped: {reason[0]} after {span:.1f} s")
    for name in ("mocap", "joints", "imu", "ball", "status"):
        print(f"  {name:7s} {report['messages'][name]:7d} msgs  {report['rates_hz'].get(name, 0):6.1f} Hz")
    mocap = report["mocap"]
    if mocap["frames"]:
        print(f"  frame_id {mocap['frame_id_first']} -> {mocap['frame_id_last']}, "
              f"{mocap['ids_skipped']} ids not delivered in {mocap['id_gap_pairs']} gaps")
    if report["zero_meas_stamp"]:
        print(f"  NOTE meas_stamp is zero in {report['zero_meas_stamp']} messages "
              f"(the vendor does not fill it); use hdr_stamp_ns as the encoder event time")
    if report["meas_to_recv_ms"]:
        print("  meas_stamp -> receipt ms (median/max): " +
              ", ".join(f"{k} {v['median']:.2f}/{v['max']:.1f}"
                        for k, v in report["meas_to_recv_ms"].items()))
    ball_summary = report.get("ball") or {}
    if ball_topic:
        ranges = ball_summary.get("range")
        if ranges:
            print(f"  ball {ball_summary['messages']} msgs, |point| median {ranges['median']:.3f} m "
                  f"(min {ranges['min']:.3f}, max {ranges['max']:.3f})")
            if args.tape is not None:
                delta = ranges["median"] - args.tape
                print(f"  camera range minus tape: {delta*1e3:+.1f} mm "
                      f"({delta/args.tape*100:+.2f} % of {args.tape:.3f} m)")
        else:
            print(f"  WARNING no ball messages arrived on {ball_topic}; the run still has mocap and "
                  f"joints, and the tape value is in meta.json")
    print(f"  wrote {out_dir}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--duration", type=float, default=None,
                        help="seconds to record, 0 = until interrupted (default 60, or 3 with "
                             "--tape)")
    parser.add_argument("--tape", "--tap", dest="tape", type=float, default=None,
                        help="tape distance in metres from --tape-ref to the ball centre. Implies a "
                             "3 s run and a numbered placement directory under a calibration session")
    parser.add_argument("--tape2", type=float, default=None,
                        help="second tape distance in metres, from --tape2-ref to the same ball. It "
                             "is the bearing that pins the marker body's yaw about the vertical, "
                             "which a camera-only distance cannot")
    parser.add_argument("--tape2-ref", default="wrist roll flange centre",
                        help="what the second tape was measured from (recorded in meta.json)")
    parser.add_argument("--tape-ref", default="stereo_head_front_left lens",
                        help="what the tape was measured from (recorded in meta.json)")
    parser.add_argument("--ball-topic", default=BALL_TOPIC,
                        help=f"ball estimate topic (default {BALL_TOPIC})")
    parser.add_argument("--ball-type", default=BALL_TYPE,
                        help=f"ball message type (default {BALL_TYPE})")
    parser.add_argument("--no-ball", action="store_true", help="do not subscribe to the ball topic")
    parser.add_argument("--session", default=None,
                        help="calibration session directory (default ~/mocap_log/calib_<UTC date>)")
    parser.add_argument("--out", default=None, help="output directory (default ~/mocap_log/<UTC>)")
    parser.add_argument("--depth", type=int, default=8,
                        help="reader history depth per stream (default 8). A deep queue is a trap: "
                             "with depth 400 at 500 Hz a slow consumer accumulates 0.8 s of backlog "
                             "and every receipt stamp then measures the dequeue, not the arrival")
    parser.add_argument("--groups", default=",".join(ALL_GROUPS),
                        help="comma list of joint groups to log (default all four); one group keeps "
                             "the receipt jitter low, which a latency measurement needs")
    parser.add_argument("--probe", action="store_true", help="report rates and fields, write nothing")
    parser.add_argument("--probe-s", type=float, default=6.0, help="probe duration (default 6 s)")
    args = parser.parse_args()
    if args.tape is not None and args.tape <= 0:
        parser.error("--tape must be a positive distance in metres")
    if args.tape2 is not None and args.tape2 <= 0:
        parser.error("--tape2 must be a positive distance in metres")
    if args.duration is None:
        args.duration = 3.0 if args.tape is not None else 60.0
    return probe(args) if args.probe else run(args)


if __name__ == "__main__":
    sys.exit(main())
