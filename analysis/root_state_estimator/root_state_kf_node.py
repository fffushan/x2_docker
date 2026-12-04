#!/usr/bin/env python3
"""Root-state Kalman filter node: 1 Hz UWB pose + 500 Hz torso IMU -> 50 Hz root state.

Subscribes:

    /aima/hal/imu/torso/state    sensor_msgs/msg/Imu     (best effort, 500 Hz)
    /aima/hal/imu/chest/state    sensor_msgs/msg/Imu     (best effort, 500 Hz, lever arm only)
    /aima/hal/sensor/uwb/pose    nav_msgs/msg/Odometry   (reliable + transient local, 1 Hz)

Publishes:

    /x2_root_state/odometry      nav_msgs/msg/Odometry   (50 Hz, position and velocity)
    /x2_root_state/diagnostics   std_msgs/msg/String     (1 Hz, JSON)

The filter itself is `planar_ekf.PlanarEkf`, the same code that the offline
validation exercises.

Design notes that the measurements forced:

- The UWB message is planar.  `position.z` is an unwrapped yaw in degrees, not a
  height, so it is never read as a position.
- The UWB sensor is not on the root.  The sensor offset is removed in the
  measurement model, and it is rotated with the chest attitude, because the chest
  tilts up to 67 deg from the pelvis in the recorded capture.
- The HAL streams are best-effort, so a reliable subscriber receives nothing.
- The first 11 UWB samples of a capture are a startup burst of stale history.
  Samples that arrive later than `max_latency` are dropped.
- `dt` comes from the message header stamps and is clamped, so a gap or a burst
  cannot integrate a bogus step.
- The IMU stream is classified before the filter sees it (`evaluate_imu_step`): a
  non-finite sample is never integrated and never moves the step reference or the
  published state stamp; the state stamp only advances on a step that was actually
  integrated, and the node never invents a clock time when none is measured.
- Fresh finite UWB x/y is the position reference. A disagreement with IMU
  prediction is diagnostic only; it never rejects the UWB correction.
- Readiness requires initialized finite state and an integrated IMU sample.
  Frame-offset covariance is reported, but does not block D5 preparation.
- The root height, roll, and pitch are not estimated here.  Height has no
  absolute source, and roll and pitch should come from the IMU attitude.

Run on the robot:

    source /opt/ros/humble/setup.bash
    python3 root_state_kf_node.py
"""

from __future__ import annotations

import argparse
import functools
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from planar_ekf import PlanarEkf, PlanarEkfParams

LARGE_VARIANCE = 1.0e6      # for channels this planar filter does not estimate


def quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def stamp_to_float(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def cov6(diag) -> list[float]:
    c = [0.0] * 36
    for i, v in enumerate(diag):
        c[i * 6 + i] = float(v)
    return c


def evaluate_imu_step(previous_stamp, stamp, accel_xyz, quat_wxyz, gyro_z, max_dt):
    """Classify one torso-IMU sample before the filter sees it.

    The node must never integrate an unusable sample, and it must never let one move the
    step reference or the published state stamp.  This pure function returns the decision and,
    for a measurable step, its size in seconds:

        ("invalid_stamp", None)  the header stamp is not finite
        ("invalid_value", None)  a field is not finite, or the quaternion has no norm
        ("first",         None)  no earlier usable sample: nothing to integrate
        ("duplicate",     dt)    the stamp is not newer than the reference
        ("gap",           dt)    the step exceeds max_dt (a gap or a burst)
        ("step",          dt)    a usable step of dt seconds

    "duplicate" covers both a repeated stamp and a reordered (older) sample.  A "gap"
    advances the step reference but is never integrated and never becomes the state's stamp.
    """
    if not math.isfinite(stamp):
        return "invalid_stamp", None
    if (not all(math.isfinite(float(v)) for v in accel_xyz)
            or not all(math.isfinite(float(v)) for v in quat_wxyz)
            or not math.isfinite(gyro_z)):
        return "invalid_value", None
    if sum(float(v) * float(v) for v in quat_wxyz) < 1e-12:
        return "invalid_value", None
    if previous_stamp is None:
        return "first", None
    dt = float(stamp) - float(previous_stamp)
    if dt <= 0.0:
        return "duplicate", dt
    if dt > max_dt:
        return "gap", dt
    return "step", dt


class EstimatorTiming:
    """Independent, bounded stderr log. Sensor callbacks only update small records.

    Header age uses the node ROS clock. Wall durations/gaps use monotonic time.
    The heartbeat also carries system time; it never uses that time for a safety decision.
    """
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.stats = {}
        self.segments = {}
        self.last_heartbeat = time.monotonic_ns()
        self.spin_started_ns = None
        self.last_callback_end_ns = None
        self.worker = {}
        self.active = None
        self.stage = "startup"
        self.stage_mono_ns = time.monotonic_ns()
        self.integrated_stamp_ns = None
        self.last_integrated_mono_ns = None
        self.decision = None
        self.pending = deque(maxlen=32)
        self.last_alert = {}
        self.dropped = 0
        self.bytes = 0
        self.records = 0
        self.disabled = False
        self.thread = threading.Thread(target=self.run, name="kf-timing", daemon=True)
        self.thread.start()

    def wrap(self, name, callback):
        @functools.wraps(callback)
        def measured(*args, **kwargs):
            begin = time.monotonic_ns()
            cpu_begin = time.thread_time_ns()
            stamp = None
            if args and hasattr(args[0], "header"):
                h = args[0].header.stamp
                stamp = int(h.sec) * 1_000_000_000 + int(h.nanosec)
            ros_now = callback.__self__.get_clock().now().nanoseconds
            with self.lock:
                previous = self.stats.get(name, {})
                gap = begin - previous["entry_mono_ns"] if previous else None
                old_stamp = previous.get("stamp_ns")
                stat = dict(previous)
                stat.update({
                    "count": previous.get("count", 0) + 1,
                    "done": previous.get("done", 0),
                    "entry_mono_ns": begin,
                    "stamp_ns": stamp,
                    "source_delta_ms": None if stamp is None or old_stamp is None else (stamp-old_stamp)/1e6,
                    "arrival_age_ms": None if stamp is None else (ros_now-stamp)/1e6,
                    "max_arrival_age_ms": max(previous.get("max_arrival_age_ms", 0),
                                              0 if stamp is None else (ros_now-stamp)/1e6),
                    "gap_ms": None if gap is None else gap/1e6,
                    "max_gap_ms": max(previous.get("max_gap_ms", 0), 0 if gap is None else gap/1e6),
                    "max_duration_ms": previous.get("max_duration_ms", 0),
                })
                self.stats[name] = stat
                self.active = {"name": name, "tid": threading.get_native_id(),
                               "entry_mono_ns": begin, "entry_cpu_ns": cpu_begin,
                               "spin_to_entry_ms": None if self.spin_started_ns is None else (begin-self.spin_started_ns)/1e6,
                               "since_last_callback_ms": None if self.last_callback_end_ns is None else (begin-self.last_callback_end_ns)/1e6}
                self.stage = name+"_entry"
                self.stage_cpu_ns = cpu_begin
                self.stage_mono_ns = begin
                if gap is not None and gap >= 50_000_000:
                    self.alert_locked(name+"_gap", begin, gap_ms=gap/1e6)
                if stat["arrival_age_ms"] is not None and stat["arrival_age_ms"] >= 50:
                    self.alert_locked(name+"_late", begin, arrival_age_ms=stat["arrival_age_ms"])
            failed = True
            try:
                result = callback(*args, **kwargs)
                failed = False
                return result
            finally:
                end = time.monotonic_ns()
                cpu_end = time.thread_time_ns()
                with self.lock:
                    self.segment_locked(self.stage, end-self.stage_mono_ns, cpu_end-self.stage_cpu_ns)
                    self.segment_locked(name+"_callback_total", end-begin, cpu_end-cpu_begin)
                    stat["done"] += 1
                    stat["duration_ms"] = (end-begin)/1e6
                    stat["cpu_ms"] = (cpu_end-cpu_begin)/1e6
                    stat["max_duration_ms"] = max(stat["max_duration_ms"], stat["duration_ms"])
                    if failed or end-begin >= 20_000_000:
                        self.alert_locked(name+"_slow_or_error", end, duration_ms=stat["duration_ms"], failed=failed)
                    self.last_callback_end_ns = end
                    self.active = None
                    self.stage = "idle" if not failed else name+"_exception"
                    self.stage_mono_ns = end
        return measured

    def segment_locked(self, name, wall_ns, cpu_ns):
        item = self.segments.setdefault(name, {"count": 0, "wall_sum_ms": 0., "wall_max_ms": 0.,
                                              "cpu_sum_ms": 0., "cpu_max_ms": 0.})
        item["count"] += 1
        item["wall_sum_ms"] += wall_ns/1e6
        item["wall_max_ms"] = max(item["wall_max_ms"], wall_ns/1e6)
        item["cpu_sum_ms"] += cpu_ns/1e6
        item["cpu_max_ms"] = max(item["cpu_max_ms"], cpu_ns/1e6)

    def record_segment(self, name, begin, cpu_begin, **fields):
        end = time.monotonic_ns()
        cpu_end = time.thread_time_ns()
        with self.lock:
            self.segment_locked(name, end-begin, cpu_end-cpu_begin)
            if end-begin >= 20_000_000 or fields.get("sensor_age_ms", 0) >= 80:
                self.alert_locked(name, end, wall_ms=(end-begin)/1e6,
                                  cpu_ms=(cpu_end-cpu_begin)/1e6, **fields)

    def mark(self, stage, **fields) -> None:
        if "nis" in fields and not math.isfinite(fields["nis"]):
            fields["nis"] = None
        now, cpu = time.monotonic_ns(), time.thread_time_ns()
        with self.lock:
            if self.active is not None:
                self.segment_locked(self.stage, now-self.stage_mono_ns, cpu-self.stage_cpu_ns)
            if stage == "spin_select":
                self.spin_started_ns = now
            self.stage = stage
            self.stage_mono_ns = now
            self.stage_cpu_ns = cpu
            if "decision" in fields:
                self.decision = fields["decision"]
            if "integrated_stamp_ns" in fields:
                self.integrated_stamp_ns = fields["integrated_stamp_ns"]
                self.last_integrated_mono_ns = time.monotonic_ns()
            if fields and self.active is not None:
                stat = self.stats[self.active["name"]]
                stat.update(fields)
                if "decision" in fields:
                    key = "decision_"+fields["decision"]
                    stat[key] = stat.get(key, 0)+1
                for key in ("output_sensor_age_ms", "publish_call_ms"):
                    value = fields.get(key)
                    if value is not None:
                        stat["max_"+key] = max(stat.get("max_"+key, 0), value)
                        if value >= (50 if key == "output_sensor_age_ms" else 20):
                            self.alert_locked(key, time.monotonic_ns(), **{key: value})

    def alert_locked(self, kind, now, **fields) -> None:
        # One event per kind per second; replace with the latest event in that window,
        # so a worsening 100+ ms delay is not hidden by the first 50 ms alert.
        if now-self.last_alert.get(kind, -1_000_000_000) < 1_000_000_000:
            for entry in reversed(self.pending):
                if entry["kind"] == kind:
                    entry.update(event_mono_ns=now, **fields)
                    break
            return
        self.last_alert[kind] = now
        if len(self.pending) == self.pending.maxlen:
            self.dropped += 1
        self.pending.append({"kind": kind, "event_mono_ns": now, **fields})

    def worker_mark(self, stage, **fields):
        with self.lock:
            self.worker.update(stage=stage, tid=threading.get_native_id(),
                               stage_mono_ns=time.monotonic_ns(), **fields)
            if "integrated_stamp_ns" in fields:
                self.integrated_stamp_ns = fields["integrated_stamp_ns"]
                self.last_integrated_mono_ns = time.monotonic_ns()

    def snapshot(self):
        now = time.monotonic_ns()
        with self.lock:
            events = list(self.pending)
            self.pending.clear()
            data = {"schema": 2, "pid": os.getpid(), "system_ns": time.time_ns(),
                    "interval_ms": (now-self.last_heartbeat)/1e6,
                    "segments": {k: dict(v) for k,v in self.segments.items()},
                    "mono_ns": now, "stage": self.stage, "stage_mono_ns": self.stage_mono_ns,
                    "stage_age_ms": max(0, now-self.stage_mono_ns)/1e6,
                    "active": None if self.active is None else dict(self.active),
                    "worker": dict(self.worker),
                    "callbacks": {k: dict(v) for k,v in self.stats.items()},
                    "integrated_stamp_ns": self.integrated_stamp_ns,
                    "last_integrated_mono_ns": self.last_integrated_mono_ns,
                    "integrated_receipt_age_ms": None if self.last_integrated_mono_ns is None else max(0, now-self.last_integrated_mono_ns)/1e6,
                    "last_imu_decision": self.decision, "alerts": events,
                    "alerts_dropped": self.dropped, "shutdown": self.stop.is_set()}
            self.segments.clear()
            self.last_heartbeat = now
        # Python stacks are sampled without pausing any thread. No debugger is attached.
        stacks = {}
        for ident, frame in sys._current_frames().items():
            stack = []
            while frame is not None and len(stack) < 12:
                stack.append(f"{frame.f_code.co_filename}:{frame.f_lineno}:{frame.f_code.co_name}")
                frame = frame.f_back
            stacks[str(ident)] = stack
        data["python_stacks"] = stacks
        data["python_threads"] = [{"ident": t.ident, "tid": t.native_id, "name": t.name}
                                  for t in threading.enumerate()]
        if data["active"] is not None:
            data["active"]["age_ms"] = (now-data["active"]["entry_mono_ns"])/1e6
        # Samples are separate kernel observations, not an atomic thread-stack capture.
        threads = []
        try:
            for p in sorted(Path("/proc/self/task").iterdir())[:96]:
                item = {"tid": p.name}
                for field in ("comm", "stat", "schedstat", "wchan", "syscall"):
                    try: item[field] = (p/field).read_text()[:1024].strip()
                    except OSError: item[field] = "unavailable"
                threads.append(item)
        except OSError:
            pass
        data["threads"] = threads
        data["collection_ms"] = (time.monotonic_ns()-now)/1e6
        return data

    def run(self) -> None:
        try:
            while True:
                data = self.snapshot()
                text = "[kf-timing] " + json.dumps(data, sort_keys=True, allow_nan=False)
                size = len(text.encode())+1
                if self.records >= 3600 or self.bytes+size > 16*1024*1024:
                    self.disabled = True
                    print("[kf-timing] limit reached; timing logging stopped", file=sys.stderr, flush=True)
                    return
                print(text, file=sys.stderr, flush=True)
                self.bytes += size
                self.records += 1
                if self.stop.is_set():
                    return
                self.stop.wait(1.0)
        except Exception as error:
            self.disabled = True
            print(f"[kf-timing] writer failed: {error}", file=sys.stderr, flush=True)

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=2.0)
        # Do not wait forever on a blocked logfile/terminal. The daemon never owns ROS state.


class TimingExecutor(SingleThreadedExecutor):
    """Same executor methods, with wall/CPU and message-age measurement around them."""
    def __init__(self, timing):
        super().__init__()
        self.timing = timing

    def wait_for_ready_callbacks(self, *args, **kwargs):
        begin, cpu = time.monotonic_ns(), time.thread_time_ns()
        try:
            return super().wait_for_ready_callbacks(*args, **kwargs)
        finally:
            self.timing.record_segment("executor_wait_select", begin, cpu)

    def _take_subscription(self, sub):
        begin, cpu = time.monotonic_ns(), time.thread_time_ns()
        msg = None
        try:
            msg = super()._take_subscription(sub)
            return msg
        finally:
            fields = {"topic": sub.topic_name}
            if msg is not None and hasattr(msg, "header"):
                stamp = int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
                fields.update(sensor_stamp_ns=stamp,
                              sensor_age_ms=(self.get_nodes()[0].get_clock().now().nanoseconds-stamp)/1e6)
            self.timing.record_segment("take_"+sub.topic_name, begin, cpu, **fields)


class RootStateKfNode(Node):
    def __init__(self, args) -> None:
        super().__init__("x2_root_state_kf")
        self.args = args
        params = PlanarEkfParams(
            sigma_pos=args.sigma_pos,
            sigma_acc=args.sigma_acc,
            lever_arm=tuple(args.lever_arm),
            lever_uses_chest_attitude=not args.lever_uses_pelvis_attitude,
            max_latency_s=args.max_latency,
        )
        self.ekf = PlanarEkf(params)
        self.params = params
        self.timing = EstimatorTiming()
        # One worker owns every filter field. ROS callbacks never run NumPy/filter work.
        self.input_condition = threading.Condition()
        self.input_pending = {}  # one replaceable slot per stream, never a history FIFO
        self.input_capacity_per_stream = 1
        self.input_enqueued = 0
        self.input_processed = 0
        self.input_high_water = 0
        self.input_replaced = {"imu": 0, "chest": 0, "uwb": 0}
        self.input_reordered = {"imu": 0, "chest": 0, "uwb": 0}
        self.worker_fault = None
        self.worker_stopping = False
        self.state_snapshot = None  # immutable replacement; never mutated after publication

        best_effort = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        uwb_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        out_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)

        self.create_subscription(Imu, args.imu_topic, self.timing.wrap("imu", self.on_imu), best_effort)
        if args.lever_attitude_topic:
            self.create_subscription(Imu, args.lever_attitude_topic, self.timing.wrap("chest", self.on_lever_imu), best_effort)
        self.create_subscription(Odometry, args.uwb_topic, self.timing.wrap("uwb", self.on_uwb), uwb_qos)
        self.pub = self.create_publisher(Odometry, args.output_topic, out_qos)
        self.pub_diag = self.create_publisher(String, args.diagnostics_topic, out_qos)

        self.state = np.zeros(4)
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.last_imu_stamp: float | None = None
        self.last_imu_stamp_msg = None
        self.last_publish_stamp = 0.0
        self.q_lever = None
        self.counts = {"imu": 0, "imu_skipped_dt": 0, "imu_skipped_invalid": 0,
                       "lever_imu": 0, "lever_imu_skipped": 0, "uwb": 0,
                       "uwb_late": 0, "uwb_stale": 0, "uwb_invalid": 0, "uwb_future": 0,
                       "updates": 0, "rejected": 0, "escapes": 0, "disagreements": 0}
        self.nis_recent: deque[float] = deque(maxlen=20)
        self.last_uwb_residual_m: float | None = None
        self.ready_since: float | None = None
        self.published = 0
        # Consumer watchdog.  A node left behind by a killed launcher must not keep
        # publishing to nobody.  Two separate limits are needed:
        #   * after a consumer has been seen and then lost, `--no-subscriber-timeout`
        #     (10 s) applies;
        #   * before any consumer exists, the controller is still loading its models,
        #     which can take minutes, so `--no-subscriber-grace` applies instead.  A
        #     10 s limit here would kill the node while the controller is starting.
        self._start_monotonic = time.monotonic()
        self._last_consumer_monotonic = self._start_monotonic
        self._consumer_seen = False
        self.stop_reason: str | None = None
        self.period = 1.0 / args.rate
        self.create_timer(self.period, self.timing.wrap("output", self.publish))
        self.create_timer(1.0, self.timing.wrap("diagnostics", self.publish_diagnostics))
        self.get_logger().info(
            f"root-state KF: {args.imu_topic} + {args.uwb_topic} -> {args.output_topic} "
            f"at {args.rate:.0f} Hz, lever arm {tuple(args.lever_arm)}, "
            f"sigma_acc {args.sigma_acc}; fresh UWB position is authoritative, "
            "frame uncertainty is diagnostic only; [kf-timing] records every second")
        self.timing.mark("running", numpy_version=np.__version__)
        print("[kf-timing-config] " + json.dumps({
            "pid": os.getpid(), "numpy": np.__version__, "cpu_count": os.cpu_count(),
            "thread_env": {k: os.getenv(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")},
            "cpu_affinity": sorted(os.sched_getaffinity(0)),
            "imu_depth": 1, "uwb_depth": 1, "output_depth": 1,
            "pending_per_stream": 1, "input_policy": "latest_sample_wins",
            "output_reliable": True,
        }), file=sys.stderr, flush=True)
        print("[kf-numpy-config]", file=sys.stderr, flush=True)
        # Print build/backend details once. Do not change thread limits or numeric behavior.
        np.__config__.show()
        sys.stdout.flush()
        self.worker_thread = threading.Thread(target=self._filter_loop, name="kf-filter")
        self.worker_thread.start()

    # ------------------------------------------------------------------ inputs
    def _enqueue(self, kind, stamp_ns, values):
        # Copy-only receive path. Replace pending history with the newest sample of
        # this stream. Streams have separate slots so chest traffic cannot erase UWB.
        packet = (kind, stamp_ns, values, time.monotonic_ns(),
                  self.get_clock().now().nanoseconds)
        with self.input_condition:
            if self.worker_stopping or self.worker_fault is not None:
                return
            previous = self.input_pending.get(kind)
            if previous is not None:
                if stamp_ns <= previous[1]:
                    self.input_reordered[kind] += 1
                    return
                self.input_replaced[kind] += 1
            self.input_pending[kind] = packet
            self.input_enqueued += 1
            self.input_high_water = max(self.input_high_water, len(self.input_pending))
            self.input_condition.notify()

    @staticmethod
    def _stamp_ns(msg):
        return int(msg.header.stamp.sec)*1_000_000_000 + int(msg.header.stamp.nanosec)

    def on_lever_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self._enqueue("chest", self._stamp_ns(msg), (q.w, q.x, q.y, q.z))

    def on_imu(self, msg: Imu) -> None:
        a, w, q = msg.linear_acceleration, msg.angular_velocity, msg.orientation
        self._enqueue("imu", self._stamp_ns(msg),
                      (a.x, a.y, a.z, q.w, q.x, q.y, q.z, w.z))

    def on_uwb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self._enqueue("uwb", self._stamp_ns(msg), (p.x, p.y))

    def _filter_loop(self):
        try:
            while True:
                with self.input_condition:
                    self.input_condition.wait_for(
                        lambda: self.worker_stopping or self.worker_fault is not None or self.input_pending)
                    if self.worker_stopping or self.worker_fault is not None:
                        return
                    # Consume the oldest of the latest stream slots, preserving relative
                    # arrival order without draining obsolete messages from any stream.
                    key = min(self.input_pending, key=lambda k: self.input_pending[k][3])
                    packet = self.input_pending.pop(key)
                    depth = len(self.input_pending)
                    replaced = dict(self.input_replaced)
                    reordered = dict(self.input_reordered)
                kind, stamp_ns, values, received_ns, arrival_ns = packet
                begin, cpu = time.monotonic_ns(), time.thread_time_ns()
                self.timing.worker_mark("process_"+kind, queue_depth=depth,
                                        queue_wait_ms=(begin-received_ns)/1e6,
                                        enqueued=self.input_enqueued, processed=self.input_processed,
                                        queue_high_water=self.input_high_water,
                                        pending_per_stream=1, replaced=replaced, reordered=reordered,
                                        sensor_stamp_ns=stamp_ns)
                if kind == "imu":
                    self._process_imu(stamp_ns, values)
                elif kind == "chest":
                    self._process_lever(values)
                else:
                    self._process_uwb(stamp_ns, values, arrival_ns)
                self.input_processed += 1
                self.timing.record_segment("worker_"+kind, begin, cpu)
                # Snapshot only at the 50 Hz output rate, not at every 500 Hz IMU step.
                now = time.monotonic_ns()
                if self.state_snapshot is None or now-self.state_snapshot["snapshot_mono_ns"] >= 20_000_000:
                    self._commit_snapshot(now)
                self.timing.worker_mark("idle", processed=self.input_processed)
        except Exception as error:
            with self.input_condition:
                self.worker_fault = "estimator worker failed: "+repr(error)
            self.timing.worker_mark("fault", fault=self.worker_fault)

    def _commit_snapshot(self, now):
        ready = self._filter_ready()
        self.state_snapshot = {
            "snapshot_mono_ns": now, "stamp": self.last_imu_stamp_msg,
            "state": tuple(float(x) for x in self.state),
            "yaw": float(self.yaw+self.ekf.x[6]), "yaw_rate": float(self.yaw_rate),
            "p_diag": tuple(float(x) for x in np.diag(self.ekf.P)),
            "ready": ready, "initialised": bool(self.ekf.initialised),
            "counts": dict(self.counts), "psi_deg": math.degrees(float(self.ekf.x[6])),
            "bias": (float(self.ekf.x[4]), float(self.ekf.x[5])),
            "residual": self.last_uwb_residual_m,
            "nis": float(np.mean(self.nis_recent)) if self.nis_recent else None,
            "first_stamp": getattr(self, "_first_stamp", None),
        }

    def close_worker(self):
        with self.input_condition:
            self.worker_stopping = True
            self.input_condition.notify_all()
        self.worker_thread.join()

    def _process_lever(self, values) -> None:
        self.counts["lever_imu"] += 1
        # A non-finite or zero lever quaternion would reach the filter and corrupt the
        # UWB update, which rotates the lever arm with this attitude.
        if (not all(math.isfinite(v) for v in values)
                or sum(v * v for v in values) < 1e-12):
            self.counts["lever_imu_skipped"] += 1
            return
        self.q_lever = np.array(values)

    def _process_imu(self, stamp_ns, values) -> None:
        self.counts["imu"] += 1
        stamp = stamp_ns*1e-9
        f_body = np.array(values[:3])
        q_msg = np.array(values[3:7])
        decision, dt = evaluate_imu_step(self.last_imu_stamp, stamp, f_body, q_msg,
                                         values[7], self.args.max_dt)
        self.timing.worker_mark("imu_classify", decision=decision, dt_ms=None if dt is None else dt*1000)
        if decision in ("invalid_stamp", "invalid_value"):
            # A sample the filter cannot use must move neither the step reference nor the
            # published state stamp.
            self.counts["imu_skipped_invalid"] += 1
            return
        if decision == "first":
            # The first sample cannot form a step.  Keep it as the reference, but do not
            # publish it as the state's stamp: no state was integrated from it.
            self.last_imu_stamp = float(stamp)
            return
        if decision == "duplicate":
            # Repeated or reordered stamp: keep the reference so the next real step is
            # measured from the last integrated sample, never backwards.
            self.counts["imu_skipped_dt"] += 1
            return
        if decision == "gap":
            # A gap or burst is not a valid step.  Advance the reference so the next sample is
            # measured from the newest one, but do not integrate it and do not let it become
            # the state's stamp.
            self.last_imu_stamp = float(stamp)
            self.counts["imu_skipped_dt"] += 1
            return

        # decision == "step": the only case that integrates and advances the state stamp.
        self.last_imu_stamp = float(stamp)
        wz = values[7] - self.args.gyro_bias_z
        self.timing.worker_mark("imu_predict")
        self.ekf.predict(dt, f_body, q_msg, self.q_lever)
        self.last_imu_stamp_msg = (stamp_ns//1_000_000_000, stamp_ns%1_000_000_000)
        self.timing.worker_mark("imu_commit", integrated_stamp_ns=stamp_ns)
        self.yaw += wz * dt
        self.yaw_rate = wz
        self.state = self.ekf.x[:4].copy()
        if self.ekf.initialised and self.ready_since is None and self._filter_ready():
            self.ready_since = stamp
            self.get_logger().info(
                f"root state initialized after {stamp - self.first_stamp():.1f} s; "
                f"frame offset {math.degrees(self.ekf.x[6]):+.2f} deg "
                "(uncertainty does not gate readiness)")

    def first_stamp(self) -> float:
        return self._first_stamp

    def _process_uwb(self, stamp_ns, values, arrival_ns) -> None:
        self.counts["uwb"] += 1
        stamp = stamp_ns*1e-9
        arrival = arrival_ns*1e-9
        if not hasattr(self, "_first_stamp"):
            self._first_stamp = arrival
        if not math.isfinite(stamp) or stamp <= 0.0:
            self.counts["uwb_invalid"] += 1
            return
        if stamp > arrival:
            self.counts["uwb_future"] += 1
            return
        if arrival - stamp > self.args.max_latency:
            self.counts["uwb_late"] += 1
            return
        if stamp <= self.ekf.last_stamp:
            self.counts["uwb_stale"] += 1
            return
        p = np.array(values)
        if not np.all(np.isfinite(p)):
            self.counts["uwb_invalid"] += 1
            return
        self.ekf.last_stamp = stamp
        if not self.ekf.initialised:
            self.ekf.initialise_position(p)
            self.state = self.ekf.x[:4].copy()
            return
        self.timing.worker_mark("uwb_update")
        nis, residual = self.ekf.update_position(p)
        self.timing.worker_mark("uwb_commit", nis=nis, residual_m=residual)
        self.counts["updates"] += 1
        self.nis_recent.append(nis)
        self.last_uwb_residual_m = residual
        if nis > self.params.gate_nis:
            # Diagnostic disagreement only. The UWB correction above is already applied.
            self.counts["disagreements"] += 1
        self.state = self.ekf.x[:4].copy()

    # ----------------------------------------------------------------- watchdog
    def consumer_count(self) -> int:
        """Subscribers that keep this node alive: the state itself, or its diagnostics."""
        return max(self.pub.get_subscription_count(), self.pub_diag.get_subscription_count())

    def check_consumers(self) -> None:
        """Stop the node when nothing is consuming it any more."""
        timeout = self.args.no_subscriber_timeout
        if timeout <= 0.0:
            return
        now = time.monotonic()
        if self.consumer_count() > 0:
            self._consumer_seen = True
            self._last_consumer_monotonic = now
            return
        if self._consumer_seen:
            idle = now - self._last_consumer_monotonic
            limit = timeout
            what = f"no subscriber for {idle:.1f} s"
        else:
            idle = now - self._start_monotonic
            limit = self.args.no_subscriber_grace
            what = f"no subscriber since start for {idle:.1f} s"
        if idle >= limit:
            self.stop_reason = f"{what} (limit {limit:.0f} s)"
            self.get_logger().warn(f"root-state KF: {self.stop_reason}: shutting down")

    # ----------------------------------------------------------------- outputs
    def _filter_ready(self) -> bool:
        # UWB is the position reference. Frame-alignment confidence remains diagnostic,
        # not an admission gate. Controller timestamp/receipt/diagnostic expiry checks remain.
        return bool(self.ekf.initialised and self.last_imu_stamp_msg is not None
                    and np.all(np.isfinite(self.ekf.x)) and np.all(np.isfinite(self.ekf.P)))

    def is_ready(self) -> bool:
        snapshot = self.state_snapshot
        return bool(snapshot and snapshot["ready"] and self.worker_fault is None)

    def publish(self) -> None:
        snapshot = self.state_snapshot
        if not snapshot or not snapshot["ready"] or self.worker_fault is not None:
            return
        px, py, vx, vy = snapshot["state"]
        yaw_uwb = snapshot["yaw"]
        msg = Odometry()
        # Stamp the state with the newest IMU sample that was actually integrated, so a
        # consumer can align the state with the sensor streams instead of with this node's
        # clock.  Repeated publishes use the same measured stamp.
        msg.header.stamp.sec, msg.header.stamp.nanosec = snapshot["stamp"]
        msg.header.frame_id = self.args.frame_id
        msg.child_frame_id = self.args.child_frame_id
        msg.pose.pose.position.x = float(px)
        msg.pose.pose.position.y = float(py)
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quat_from_yaw(yaw_uwb)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.z = snapshot["yaw_rate"]
        P = snapshot["p_diag"]
        msg.pose.covariance = cov6([P[0], P[1], LARGE_VARIANCE,
                                    LARGE_VARIANCE, LARGE_VARIANCE, P[6]])
        msg.twist.covariance = cov6([P[2], P[3], LARGE_VARIANCE,
                                     LARGE_VARIANCE, LARGE_VARIANCE,
                                     self.args.yaw_rate_variance])
        ros_now_ns = self.get_clock().now().nanoseconds
        stamp_ns = int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
        self.timing.mark("odom_publish", output_stamp_ns=stamp_ns,
                         output_sensor_age_ms=(ros_now_ns-stamp_ns)/1e6,
                         ros_now_ns=ros_now_ns)
        publish_begin = time.monotonic_ns()
        self.pub.publish(msg)
        self.timing.mark("odom_publish_done", publish_call_ms=(time.monotonic_ns()-publish_begin)/1e6)
        self.published += 1

    def publish_diagnostics(self) -> None:
        snapshot = self.state_snapshot
        first = snapshot["first_stamp"] if snapshot else None
        elapsed = 0.0 if first is None else self.get_clock().now().nanoseconds*1e-9-first
        P = snapshot["p_diag"] if snapshot else (0.,)*7
        with self.input_condition:
            queue_status = {"depth": len(self.input_pending), "capacity_per_stream": 1,
                            "policy": "latest_sample_wins", "enqueued": self.input_enqueued,
                            "processed": self.input_processed, "high_water": self.input_high_water,
                            "replaced": dict(self.input_replaced), "reordered": dict(self.input_reordered),
                            "fault": self.worker_fault}
        diag = {
            "elapsed_s": round(elapsed, 3),
            "initialised": bool(snapshot and snapshot["initialised"]),
            "ready": bool(snapshot and snapshot["ready"] and queue_status["fault"] is None),
            "ready_policy": "initialized_finite_state_with_integrated_imu",
            "position_reference": "fresh_uwb_sensor_offset_corrected",
            "frame_uncertainty_gates_ready": False,
            "last_uwb_residual_m": snapshot["residual"] if snapshot else None,
            "published": self.published,
            "counts": snapshot["counts"] if snapshot else {},
            "psi_deg": round(snapshot["psi_deg"], 3) if snapshot else 0.,
            "psi_sigma_deg": round(math.degrees(math.sqrt(max(0., P[6]))), 3),
            "bias": snapshot["bias"] if snapshot else (0., 0.),
            "nis_mean_20": snapshot["nis"] if snapshot else None,
            "state": snapshot["state"] if snapshot else (0.,)*4,
            "yaw_uwb_deg": round(math.degrees(snapshot["yaw"]), 3) if snapshot else 0.,
            "sigma_v": [math.sqrt(max(0., P[2])), math.sqrt(max(0., P[3]))],
            "consumers": self.consumer_count(),
            "worker_queue": queue_status,
        }
        msg = String()
        msg.data = json.dumps(diag, sort_keys=True)
        self.timing.mark("diagnostics_publish")
        self.pub_diag.publish(msg)
        self.timing.mark("consumer_check")
        self.check_consumers()

    def summary(self) -> str:
        c = self.counts
        return (f"published {self.published} messages at {self.args.rate:.0f} Hz; "
                f"imu {c['imu']} (skipped dt {c['imu_skipped_dt']}, invalid {c['imu_skipped_invalid']}), uwb {c['uwb']} "
                f"(late {c['uwb_late']}, stale {c['uwb_stale']}), updates {c['updates']} "
                f"(rejected {c['rejected']}, escapes {c['escapes']}, "
                f"diagnostic disagreements {c['disagreements']}); "
                f"psi {math.degrees(float(self.ekf.x[6])):+.2f} deg "
                f"+- {math.degrees(float(np.sqrt(self.ekf.P[6, 6]))):.2f} deg")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--imu-topic", default="/aima/hal/imu/torso/state")
    ap.add_argument("--lever-attitude-topic", default="/aima/hal/imu/chest/state",
                    help="IMU whose attitude rotates the lever arm; empty to use the main IMU")
    ap.add_argument("--uwb-topic", default="/aima/hal/sensor/uwb/pose")
    ap.add_argument("--output-topic", default="/x2_root_state/odometry")
    ap.add_argument("--diagnostics-topic", default="/x2_root_state/diagnostics")
    ap.add_argument("--rate", type=float, default=50.0, help="output rate [Hz]")
    ap.add_argument("--frame-id", default="world_uwb")
    ap.add_argument("--child-frame-id", default="pelvis")
    # Tuned 2026-10-13 on bag 20261013T115202Z_diffusionR9, the D5 engagement that ended in a
    # fall.  Operator requirement: after the fall the estimated velocity must be about zero, so the
    # 1 Hz UWB position must weigh more than the IMU process model.  Against the previous pair
    # (0.05 / 0.2), on that bag: post-fall (122.5-148.4 s) speed median 0.1715 -> 0.0534 m/s and
    # p95 0.7385 -> 0.1464; the 5 s after the tilt latch 0.8162 -> 0.1370 m/s; the motion-phase
    # velocity correlation with the raw UWB 0.542 -> 0.913 at a better tracking residual
    # (0.455 -> 0.374 m).  The raw UWB's own 1 Hz jitter implies about 0.088 m/s, so the tuned
    # value sits inside the input's floor.  Readiness improves, because a smaller sigma_pos speeds
    # the frame-offset observation: below the 3 deg gate at 106.7 s vs 98.7 s, which still precedes
    # a 116.5 s engagement.  Larger sigma_acc means "trust the IMU prediction less".
    # Chosen over (0.02 / 0.80), which is ready even earlier (91.7 s) but leaves the filter
    # over-confident: NIS median 6.91 vs 3.08 here (3.16 for the previous pair).
    # (0.04 / 1.60) has the best NIS (1.74) but is not ready until 118.7 s, after the engagement.
    # The library default in planar_ekf.py stays 0.30 as the offline validation baseline.
    ap.add_argument("--sigma-pos", type=float, default=0.03, help="UWB position noise [m]")
    ap.add_argument("--sigma-acc", type=float, default=1.2, help="unmodelled acceleration [m/s^2]")
    ap.add_argument("--lever-arm", type=float, nargs=3, default=(-0.16, 0.08, 0.45),
                    metavar=("X", "Y", "Z"), help="root to UWB sensor offset, body frame [m]")
    ap.add_argument("--lever-uses-pelvis-attitude", action="store_true",
                    help="rotate the lever arm with the main IMU instead of the chest IMU")
    ap.add_argument("--max-dt", type=float, default=0.1, help="largest integrated step [s]")
    ap.add_argument("--max-latency", type=float, default=0.1,
                    help="drop UWB samples that arrive later than this [s]")
    ap.add_argument("--ready-psi-sigma", type=float, default=math.radians(3.0),
                    help="deprecated compatibility option; frame uncertainty no longer gates readiness")
    ap.add_argument("--gyro-bias-z", type=float, default=0.0, help="yaw rate bias [rad/s]")
    ap.add_argument("--yaw-rate-variance", type=float, default=1e-4)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after this many seconds; 0 runs until interrupted")
    ap.add_argument("--no-subscriber-timeout", type=float, default=10.0,
                    help="stop this long after a seen consumer disappears [s]; 0 disables")
    ap.add_argument("--no-subscriber-grace", type=float, default=300.0,
                    help="stop this long after start if no consumer ever appears [s]; "
                         "larger than the controller's model-load time")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    rclpy.init()
    node = RootStateKfNode(args)
    stop = {"flag": False}

    def handler(signum, frame):
        stop["flag"] = True

    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)
    start = node.get_clock().now().nanoseconds * 1e-9
    executor = TimingExecutor(node.timing)
    try:
        # Keep membership for the entire run. rclpy.spin_once(node) adds/removes
        # the node and triggers wait-set rebuilding for every sensor callback.
        executor.add_node(node)
        while rclpy.ok() and not stop["flag"] and node.stop_reason is None and node.worker_fault is None:
            spin_begin, spin_cpu = time.monotonic_ns(), time.thread_time_ns()
            node.timing.mark("spin_select")
            executor.spin_once(timeout_sec=0.05)
            node.timing.record_segment("spin_total", spin_begin, spin_cpu)
            node.timing.mark("spin_return")
            if args.duration > 0.0:
                now = node.get_clock().now().nanoseconds * 1e-9
                if now - start >= args.duration:
                    break
    finally:
        executor.remove_node(node)
        executor.shutdown()
        if node.stop_reason is not None:
            print(f"[kf] shutdown: {node.stop_reason}", flush=True)
        node.close_worker()
        if node.worker_fault is not None:
            print(f"[kf] {node.worker_fault}", file=sys.stderr, flush=True)
        node.timing.close()
        print(f"[kf] {node.summary()}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 1 if node.worker_fault is not None else 0


if __name__ == "__main__":
    raise SystemExit(main())
