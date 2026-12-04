#!/usr/bin/env python3
"""Tennis ball measurement publisher: read the simulator, add the estimator model.

WHAT THIS IS
------------
The controller's tennis family consumes ONE ball position on
``/x2/tennis/ball_camera`` (geometry_msgs/msg/PointStamped), in the stereo camera OPTICAL
frame (+x right, +y down, +z forward).  In the loopback simulator no perception process
exists, so something has to stand in for one.  This node does, and it does it by reading the
simulator - never by simulating.

  system simulator (one robot, one racket, one ball)
        │  shim/bandhook.c, X2_BALL_SNAPSHOT: ball centre + pelvis/head/racket poses,
        │  written at every mj_step into a 232-byte seqlock packet
        ▼
  this node: compose the camera pose from the head pose and the fixed mount, rotate the ball
        into the optical frame, add latency + noise + stall, stamp it with the CAPTURE time
        ▼
  /x2/tennis/ball_camera  (and, with --debug-truth, the same sample in the plate frame)

There is no second MuJoCo model here.  The published ball cannot disagree with the ball in the
scene, because it *is* that ball: a mirror model that re-simulates the ball can be welded in
one copy and free in the other, and the published position then describes a ball that already
fell.  That failure existed until 2026-11-06; this design removes the possibility.

WHAT IS MODELLED, AND WHY
-------------------------
A real camera estimator is late, noisy and sometimes produces nothing.  Training models that
with one stream, and so does this node:

  * schedule: the node samples the simulator packet at ``--capture-hz`` and emits on the
    training acquisition schedule - one interval at the drawn rate, then, with probability
    ``--stall-prob``, a drawn stall before the next acquisition;
  * latency: each emitted sample is the true position at ``now - U(latency_min, latency_max)``
    and carries that capture instant as its stamp, so the receiver measures the real age;
  * noise: per-axis uniform half-widths drawn in the plate frame and rotated into the camera
    frame, one draw per emitted sample;
  * bias: an optional constant offset in the camera OPTICAL frame, added to the published point
    after the noise, one value per axis.  It is not noise: it does not average out.  It carries
    the measured mean ESS-minus-mocap error (see `bias_mm`), and it is NOT added to the debug
    truth, which stays the noise-free sample;
  * stall: a delayed acquisition, not a held value.  Nothing is published meanwhile, the
    receiver keeps its last sample and that sample's age grows, which is what a missing
    acquisition looks like in training.

The shipped values are the `p4-bed30` training condition, whose bias is zero.  The ball position
is exact before the noise and the bias.  This node does not model the rest of a real estimator's
error: it does not reproduce detection failures, depth fitting errors or calibration drift.

FIXED MODE (--fixed-ball)
-------------------------
For a "perfect estimation" comparison the ball input has to be the same on both sides, so this node
can publish a ball that does not come from the simulator's ball body at all:

  camera  the point is constant in the camera frame, so the policy's ball input never moves;
  pelvis  the ball is fixed in the pelvis frame: it turns with the body;
  world   the ball is fixed in the ROOM at the target the hardware tool uses, 0.4 m above the plate
          at the carry pose, with the room frame latched from the first packet.  Body ROTATION is
          tracked; body translation is not, because the hardware publisher cannot estimate it
          either.  Two fakes with the same rule are comparable; one that includes body translation
          and one that does not are not.

The target and the camera-frame point come from the geometry file that `derive_fake_ball.py`
writes (`--fixed-geometry`).  Fixed mode refuses noise, motion noise and stalls: the point of the
mode is an input with no estimator error, and quietly applying half of one would be worse than
refusing.  The latency stays: the sample is still old, and its stamp still says so.

MOCAP REPLAY (--mocap-replay)
-----------------------------
An opt-in research prototype.  The ball and pelvis are still the simulator's own world-frame
packets, but the delivery schedule is the measured motion-capture trace in
`replay_data/fixture.npz`: recorded capture/receipt order, recorded latency and stalls, recorded
source ids and validity flags, and (in `scatter` mode) the fixture's world-frame residual.  The
trace is sampled at the same packet instant for the ball and the pelvis; no camera mount, head,
racket or plate transform is used.  `timing` emits the base trajectory without the residual.
An optional constant delivery delay is labelled separately and defaults to zero.  The payload is
one std_msgs/String JSON frame on `--mocap-topic`, schema_version 1, with the two configured
bodies; the controller's `mocap` source consumes it.  A missing source id emits nothing; a row
whose recorded validity is false is still emitted with `tracking_valid: false`.
"""

from __future__ import annotations

import argparse
import json
import math
import mmap
import os
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

try:
    import rclpy
    from rclpy.node import Node as _RosNode
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
except ImportError:  # pragma: no cover - the CLI stays usable without ROS
    rclpy = None
    _RosNode = object
    QoSProfile = None
    HistoryPolicy = None
    ReliabilityPolicy = None
    DurabilityPolicy = None

import fake_ball_kin
import shadow_core as core

# Layout of shim/include/x2_ball_state.h.  Byte-for-byte: no implicit padding, so a C compiler
# and struct cannot disagree about an offset.
_BALL_STATE_FORMAT = "=QQQdII3d3d4d3d4d3d4d"
_BALL_STATE_SIZE = struct.calcsize(_BALL_STATE_FORMAT)
_BALL_STATE_MAGIC = 0x424C4C42

VALID_BALL = 1 << 0
VALID_PELVIS = 1 << 1
VALID_HEAD = 1 << 2
VALID_RACKET = 1 << 3


@dataclass
class SimBall:
    """One coherent read of the simulator's ball packet."""

    step: int
    wall_ns: int
    time: float
    ball: np.ndarray
    pelvis: core.RigidPose
    head: core.RigidPose
    racket: core.RigidPose
    valid: int


class BallStateReader:
    """Read the simulator's ball packet through a seqlock, without a lock.

    The writer marks the packet odd while it copies and even when it is stable, so comparing
    the sequence before and after a read proves the copy is coherent.  A failed attempt is not
    an error: at 1 kHz the odds of landing inside a 232-byte copy are small, and the next tick
    tries again.
    """

    def __init__(self, path: str):
        self._path = path
        self._file = open(path, "rb")
        size = os.fstat(self._file.fileno()).st_size
        if size < _BALL_STATE_SIZE:
            # The shim sizes the file before it maps it, so this is a path that is not the
            # simulator's packet, or one caught before the first write.  Say so plainly: mmap
            # would otherwise fail with a bare ValueError deep in the constructor.
            self._file.close()
            raise RuntimeError(
                "%s holds %d bytes, but an X2BallState packet is %d: is X2_BALL_SNAPSHOT set "
                "for the simulator (sim.sh) and has it stepped yet?"
                % (path, size, _BALL_STATE_SIZE)
            )
        self._map = mmap.mmap(self._file.fileno(), _BALL_STATE_SIZE, access=mmap.ACCESS_READ)
        self.reads = 0
        self.torn = 0

    def _sequence(self) -> int:
        return struct.unpack_from("=Q", self._map, 0)[0]

    def read(self) -> SimBall | None:
        for _ in range(4):
            before = self._sequence()
            if before & 1:
                continue
            raw = self._map[:]
            if self._sequence() != before:
                continue
            self.reads += 1
            fields = struct.unpack(_BALL_STATE_FORMAT, raw)
            (_, step, wall_ns, sim_time, magic, valid) = fields[:6]
            if magic != _BALL_STATE_MAGIC:
                return None
            rest = fields[6:]
            ball = np.array(rest[0:3], dtype=float)
            pelvis = core.RigidPose(np.array(rest[3:6]), np.array(rest[6:10]))
            head = core.RigidPose(np.array(rest[10:13]), np.array(rest[13:17]))
            racket = core.RigidPose(np.array(rest[17:20]), np.array(rest[20:24]))
            return SimBall(int(step), int(wall_ns), float(sim_time), ball, pelvis, head, racket,
                           int(valid))
        self.torn += 1
        return None

    def close(self) -> None:
        try:
            self._map.close()
            self._file.close()
        except (BufferError, ValueError):
            pass


def _load_fixed_geometry(path) -> dict:
    """The target and camera point written by `derive_fake_ball.py`, checked before publishing."""
    import json

    try:
        spec = json.loads(Path(path).read_text())
    except FileNotFoundError:
        raise SystemExit(
            f"--fixed-geometry {path}: not found.  Generate it on the analysis host with "
            "tools/tennis_shadow/derive_fake_ball.py --out <that path>"
        ) from None
    for key, size in (("point_cam", 3), ("target_pelvis", 3)):
        if key not in spec or len(spec[key]) != size:
            raise SystemExit(f"--fixed-geometry {path}: needs {key} with {size} values")
    return spec


def _load_replay_fixture(path):
    """Load the measured replay fixture and run its own contract check.

    The check is the one in `replay_data/fixture_format.py`, including the per-array checksums.
    It reads only the NPZ, so a consumer cannot accidentally depend on the build-time audit
    files.  A missing, stale or misshapen file stops the launch here, before ROS starts.  A
    relative path is resolved beside this script, where the fixture ships.
    """
    path = Path(path)
    if not path.is_absolute():
        path = Path(__file__).resolve().parent / path
    try:
        from replay_data import fixture_format
    except ImportError as exc:  # pragma: no cover - packaging mistake
        raise RuntimeError(
            "mocap_replay_fixture: cannot import replay_data.fixture_format beside this script "
            "(%s); keep tools/tennis_shadow/replay_data/ with the node" % exc
        ) from exc
    try:
        arrays, metadata = fixture_format.load(path)
    except (OSError, ValueError) as exc:
        raise RuntimeError("mocap_replay_fixture %s: %s" % (path, exc)) from exc
    errors = fixture_format.validate(arrays, metadata)
    if errors:
        raise RuntimeError("mocap_replay_fixture %s does not match its contract: %s"
                           % (path, "; ".join(errors)))
    return arrays, metadata


def read_once(path: str, attempts: int = 200) -> SimBall | None:
    """Block briefly for one packet; used by ``--check``."""
    reader = BallStateReader(path)
    try:
        for _ in range(attempts):
            packet = reader.read()
            if packet is not None:
                return packet
            time.sleep(0.01)
        return None
    finally:
        reader.close()


# ---------------------------------------------------------------- node ----------------------

class ShadowBallNode(_RosNode):
    def __init__(self, args):
        from geometry_msgs.msg import PointStamped

        super().__init__("tennis_shadow_ball")
        self._PointStamped = PointStamped
        self._args = args
        self._period_s = 1.0 / float(args.capture_hz)
        # The stream model.  Training draws a latency for each sample and a stall after each
        # acquisition, so the node samples the packet fast and emits on the schedule, instead of
        # publishing on a fixed grid through a fixed delay line.  A fixed grid cannot express a
        # latency range, and quantises the delay to the publish period.
        latency_s = tuple(1e-3 * value for value in args.latency_ms)
        self._schedule = core.StreamSchedule(
            args.rate_hz,
            latency_s,
            float(args.stall_prob),
            tuple(1e-3 * value for value in args.stall_ms),
            args.seed,
        )
        self._max_latency_ns = int(math.ceil(latency_s[1] * 1e9))
        self._ring = core.SampleRing(
            capacity=int(math.ceil(latency_s[1] * float(args.capture_hz))) + 8
        )
        self._last_published_wall_ns = None     # monotone-stamp guard, see _maybe_emit
        self._next_due_s = 0.0                 # first capture may emit, once the ring is deep
        self._pending_latency_s = None          # drawn but not yet served: see _maybe_emit
        self._pending_gap_s = None
        self._frame_id = str(args.frame_id)
        self._mount_xyz = np.asarray(args.camera_mount_xyz, dtype=float)
        self._mount_rpy = np.asarray(args.camera_mount_rpy, dtype=float)

        self._fixed_mode = str(args.fixed_ball)
        self._fixed = None
        self._fixed_ref_quat = None
        if self._fixed_mode != "none":
            self._fixed = _load_fixed_geometry(args.fixed_geometry)
        self._reader = BallStateReader(args.ball_state)
        self._noise = core.PlateUniformNoise(
            np.asarray(args.noise_mm, dtype=float) * 1e-3, args.seed
        )
        # Motion-scaled lateral noise.  The static plate noise above carries the floor; this
        # term adds only the part that grows with the camera's own speed, which is what the
        # `.234` measurement showed (report REPORT-ball-position-error-source.md, 3c).
        self._motion = core.MotionNoise(
            args.motion_noise_gain, args.motion_noise_cap_mm * 1e-3,
            args.motion_depth_noise_gain, args.motion_depth_noise_cap_mm * 1e-3,
            args.seed + 2,
        )
        # The measured systematic offset, in the camera optical frame (+x right, +y down, +z
        # forward).  Added to the published point and to nothing else: the debug truth stays the
        # error-free sample, so the difference between the two topics is the whole injected
        # measurement error.  Source of the shipped profile's numbers: the README section
        # "Systematic error of the ESS (bias_mm)".
        self._bias_m = np.asarray(args.bias_mm, dtype=float) * 1e-3
        self._last_camera = None            # (wall_ns, camera world position)
        self._motion_frames = 0
        self._speed_sum = 0.0
        self._speed_max = 0.0
        self._out_of_order_window = 0

        # The opt-in measured mocap replay.  It is a second delivery clock over the same packet,
        # not a second simulator: the ball and pelvis always come from one advancing packet.
        self._replay = None
        self._replay_ring = None
        self._mocap_publisher = None
        if args.mocap_replay != "none":
            arrays = getattr(args, "mocap_replay_arrays", None)
            if arrays is None:
                arrays, _ = _load_replay_fixture(args.mocap_replay_fixture)
            self._replay = core.MocapReplay(
                arrays, args.mocap_replay, 1e-3 * float(args.mocap_replay_delay_ms)
            )
            self._replay_capacity = int(
                math.ceil((self._replay.max_history_s + 0.25) * float(args.capture_hz))
            ) + 16
            self._replay_ring = core.SampleRing(capacity=self._replay_capacity)
            self._replay_start_ns = None
            self._replay_last_advance_ns = None
            self._replay_resync = False
            self._replay_resync_count = 0
            self._replay_dropped_window = 0
            self._replay_dropped_total = 0
            self._replay_wraps_window = 0
            self._replay_epoch_seen = 0
            self._replay_stall_s = 0.1
            self._replay_noise = core.PlateUniformNoise(
                np.asarray(args.mocap_noise_mm, dtype=float) * 1e-3, args.seed + 3
            )

        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = None
        self._truth_publisher = None
        if self._replay is not None:
            from std_msgs.msg import String

            self._String = String
            self._mocap_publisher = self.create_publisher(
                String, args.mocap_topic, qos
            )
        else:
            self._publisher = self.create_publisher(PointStamped, args.topic, qos)
            if args.debug_truth:
                self._truth_publisher = self.create_publisher(PointStamped, args.truth_topic, qos)

        self._cpu_log_period_s = float(args.cpu_log_period_s)
        self._published_total = 0
        self._published_window = 0
        self._steps_window = 0
        self._no_estimate_window = 0
        self._nonfinite_window = 0
        self._stall_window = 0
        self._unreadable_window = 0
        self._out_of_order_total = 0
        # Age of the published stamp, i.e. `now - header.stamp` as a receiver sees it.  It has to
        # sit at the configured delay; a stamp taken at the publish call would report about 0.
        self._age_sum_ms = 0.0
        self._age_min_ms = float("inf")
        self._age_max_ms = 0.0
        self._age_count = 0

        self._cpu_ticks = 0
        self._cpu_sum_s = 0.0
        self._cpu_max_s = 0.0
        self._cpu_window_start = time.monotonic()
        self._last_step = None
        self._steps_total = 0
        self._stepped = False
        self._stamp_seen = False

        self._timer = self.create_timer(self._period_s, self._on_tick)
        self._log_startup()

    # ------------------------------------------------------------ measurement

    def _camera_speed(self, packet: SimBall) -> float:
        """Speed of the camera in the world, from the poses the simulator publishes.

        The model is upstream of the delay: the noise a frame gets belongs to the instant the
        simulator captured it, so the speed is computed here and travels with the sample.
        """
        camera_in_pelvis = core.camera_pose_in_pelvis(packet.head, self._mount_xyz, self._mount_rpy)
        world = core.compose_pose(packet.pelvis, camera_in_pelvis).position
        speed = 0.0
        if self._last_camera is not None:
            previous_ns, previous = self._last_camera
            dt_s = (packet.wall_ns - previous_ns) * 1e-9
            if dt_s > 1e-6:
                speed = float(np.linalg.norm(world - previous)) / dt_s
        self._last_camera = (packet.wall_ns, world)
        return speed

    def _observation(self, packet: SimBall):
        """(ball in the camera optical frame, ball in the plate frame, plate->camera rotation).

        All three come from the poses the simulator publishes, so nothing here depends on a
        model of its own.  The mount is the fixed `stereo_head_front` transform off
        `head_pitch_link`; the plate frame is the `tennis_racket` body, whose top-surface centre
        is FACE_SITE_XYZ in that body's axes.
        """
        camera = core.camera_pose_in_pelvis(packet.head, self._mount_xyz, self._mount_rpy)
        camera_point = core.ball_camera_point(packet.ball, camera)
        plate_point = None
        plate_to_camera = None
        if packet.valid & VALID_RACKET:
            plate_point = core.ball_plate_point(packet.ball, packet.racket, core.FACE_SITE_XYZ)
            plate_to_camera = core.plate_to_camera_rotation(camera, packet.racket)
        return camera_point, plate_point, plate_to_camera

    def _fixed_camera_point(self, packet: SimBall):
        """The camera-frame point of the fake ball, for the mode this node was started in.

        `world` needs the pelvis attitude at the reference instant and nothing else: the same
        function the hardware publisher uses, so the two fakes cannot drift apart.
        """
        camera = core.camera_pose_in_pelvis(packet.head, self._mount_xyz, self._mount_rpy)
        if self._fixed_mode == "world" and self._fixed_ref_quat is None:
            self._fixed_ref_quat = np.asarray(packet.pelvis.orientation_wxyz, dtype=float)
            self.get_logger().info(
                "fixed ball: latched the room frame at pelvis quaternion "
                "%+.4f %+.4f %+.4f %+.4f; the ball is fixed in THAT frame"
                % tuple(self._fixed_ref_quat)
            )
        return core.fixed_ball_camera_point(
            self._fixed_mode,
            camera,
            np.asarray(packet.pelvis.orientation_wxyz, dtype=float),
            self._fixed["target_pelvis"],
            point_cam=self._fixed["point_cam"],
            ref_quat=self._fixed_ref_quat,
        )

    def _on_tick(self) -> None:
        started = time.perf_counter()
        try:
            packet = self._reader.read()
            if packet is None:
                self._unreadable_window += 1
                return
            now_ns = time.monotonic_ns()
            advanced = None
            if self._last_step is not None:
                advanced = packet.step - self._last_step
                if advanced > 0:
                    self._steps_total += advanced
                    self._steps_window += advanced
                else:
                    # A receiver that keeps reading the same packet has a paused simulator, not a
                    # frozen estimator; the age of what it would publish grows either way.
                    self._stall_window += 1
            self._last_step = packet.step
            self._stepped = True

            if self._replay is not None:
                self._replay_tick(packet, advanced, now_ns)
                return
            if self._fixed is None and not packet.valid & VALID_BALL:
                # The model this simulator steps has no ball body at all.
                self._no_estimate_window += 1
                return

            if self._fixed is None:
                camera_point, plate_point, plate_to_camera = self._observation(packet)
            else:
                camera_point = self._fixed_camera_point(packet)
                plate_point, plate_to_camera = None, None
            speed_mps = self._camera_speed(packet)
            for value in camera_point:
                if not math.isfinite(float(value)):
                    self._nonfinite_window += 1
                    return
            # One capture, indexed on the monotonic clock.  The wall clock travels with the
            # value and becomes the stamp, so a receiver measures the real age of the sample it
            # got rather than the age of the tick that emitted it.
            self._ring.push(
                now_ns,
                (packet.wall_ns, camera_point, plate_point, plate_to_camera, speed_mps),
            )
            self._ring.prune_before(now_ns - self._max_latency_ns - 100_000_000)
            self._maybe_emit(now_ns)
        finally:
            self._account_cpu(time.perf_counter() - started)

    # ------------------------------------------------------------ mocap replay

    def _replay_begin(self, packet: SimBall, now_ns: int) -> None:
        """Anchor the current fixture row's capture instant at this packet read.

        The ring is rebuilt so a reset or a long pause cannot replay a packet from the old
        simulator state.  The current row's due time is later by its recorded lag (and the
        optional constant delay), so the first emission after the anchor is still in the
        future.
        """
        capture_ns = int(round(self._replay.capture_s() * 1e9))
        self._replay_start_ns = now_ns - capture_ns
        self._replay_ring = core.SampleRing(capacity=self._replay_capacity)
        self._replay_ring.push(now_ns, packet)
        self._replay_resync = False

    def _replay_tick(self, packet: SimBall, advanced, now_ns: int) -> None:
        """One 200 Hz read: keep only advancing steps, then deliver every due fixture row."""
        if advanced is not None and advanced < 0:
            # The simulator restarted.  Do not pair the new state with an old capture: clear the
            # ring and re-anchor the fixture's current row on this packet.
            self._replay_resync_count += 1
            self._replay_last_advance_ns = now_ns
            self._replay_begin(packet, now_ns)
            self._replay_emit(now_ns)
            return
        if advanced == 0:
            # A paused simulator produces no new truth.  Once the pause is long enough, mark a
            # resync so the first advancing packet does not release a backlog of stale rows.
            if (self._replay_start_ns is not None
                    and self._replay_last_advance_ns is not None
                    and not self._replay_resync
                    and now_ns - self._replay_last_advance_ns
                    > int(self._replay_stall_s * 1e9)):
                self._replay_resync = True
                self._replay_resync_count += 1
            self._replay_emit(now_ns)
            return

        previous_advance_ns = self._replay_last_advance_ns
        self._replay_last_advance_ns = now_ns
        if (self._replay_start_ns is not None
                and previous_advance_ns is not None
                and now_ns - previous_advance_ns > int(self._replay_stall_s * 1e9)):
            # The node itself was stalled even though the simulator kept stepping.  Re-anchor
            # rather than release the whole backlog of fixture rows at once.
            self._replay_resync = True
            self._replay_resync_count += 1
        if self._replay_start_ns is None or self._replay_resync:
            self._replay_begin(packet, now_ns)
        else:
            self._replay_ring.push(now_ns, packet)
        self._replay_ring.prune_before(
            now_ns - int(round((self._replay.max_history_s + 0.25) * 1e9))
        )
        self._replay_emit(now_ns)

    def _replay_emit(self, now_ns: int) -> None:
        """Publish every due row, preserving fixture bursts up to a bounded catch-up."""
        if self._replay_start_ns is None or self._replay_ring is None:
            return
        catch_up_ns = int(round(float(self._args.mocap_replay_catch_up_ms) * 1e6))
        max_burst = 64
        published = 0
        attempts = 0
        while published < max_burst and attempts < 256:
            attempts += 1
            index = self._replay.index
            due_ns = self._replay_start_ns + int(round(self._replay.due_s(index) * 1e9))
            if due_ns > now_ns:
                return
            if now_ns - due_ns > catch_up_ns:
                # The node was paused or the simulator ran behind.  Drop the stale row instead
                # of releasing the whole backlog at once.
                self._replay.advance()
                self._replay_dropped_window += 1
                self._replay_dropped_total += 1
                continue
            target_ns = self._replay_start_ns + int(
                round(self._replay.capture_s(index) * 1e9)
            )
            sample = self._replay_ring.at_or_before(target_ns)
            if sample is None:
                newest = self._replay_ring.newest_ns
                if newest is None or target_ns > newest:
                    # Uncaptured truth.  Leave the row pending; a later tick may serve it.
                    return
                # The packet that belonged to this capture instant is already gone.
                self._replay.advance()
                self._replay_dropped_window += 1
                self._replay_dropped_total += 1
                continue
            packet = sample[1]
            if not self._publish_replay(packet, index):
                self._replay.advance()
                continue
            self._replay.advance()
            published += 1
            if self._replay.epoch != self._replay_epoch_seen:
                self._replay_epoch_seen = self._replay.epoch
                self._replay_wraps_window += 1

    def _publish_replay(self, packet: SimBall, index: int) -> bool:
        """One schema_version 1 frame with both configured bodies and the source id."""
        ball_valid, robot_valid = self._replay.valid(index)
        ball_valid = ball_valid and bool(packet.valid & VALID_BALL)
        robot_valid = robot_valid and bool(packet.valid & VALID_PELVIS)
        observed = np.asarray(packet.ball, dtype=float)
        residual = self._replay.residual_xyz_m(index)
        if residual.any():
            observed = observed + residual
        if ball_valid:
            # The replay's noise is an independent draw in the MOTION-CAPTURE WORLD frame, not
            # the stereo plate/camera frame.  `PlateUniformNoise` is just the uniform sampler.
            observed = observed + self._replay_noise.sample()
        try:
            payload = core.mocap_frame_json(
                self._replay.frame_id(index),
                self._args.mocap_robot_body,
                self._args.mocap_ball_body,
                packet.pelvis.position,
                packet.pelvis.orientation_wxyz,
                robot_valid,
                observed,
                ball_valid,
            )
        except ValueError:
            self._nonfinite_window += 1
            return False
        message = self._String()
        message.data = payload
        self._mocap_publisher.publish(message)
        self._published_total += 1
        self._published_window += 1
        return True

    def _maybe_emit(self, now_ns: int) -> None:
        """Publish one sample if the schedule is due and the ring holds the drawn latency.

        The latency is drawn when an emission is due and kept until it can be served.  At
        startup the ring holds less history than the draw asks for, and a short history must
        produce silence, not a sample that is fresher than the model says.
        """
        now_s = now_ns * 1e-9
        if now_s < self._next_due_s:
            return
        if self._pending_latency_s is None:
            self._pending_latency_s, self._pending_gap_s = self._schedule.acquisition()
        target_ns = now_ns - int(round(self._pending_latency_s * 1e9))
        sample = self._ring.nearest(target_ns)
        if sample is None:
            return
        _, (wall_ns, camera_point, plate_point, plate_to_camera, speed_mps) = sample
        self._next_due_s = now_s + self._pending_gap_s
        self._pending_latency_s = None
        self._pending_gap_s = None
        # A jittered latency can return a frame captured BEFORE the one just published.  The
        # controller's provider refuses a capture stamp that is not strictly newer than the last
        # it accepted, so publishing it would only produce a refusal there.  Skip it here and
        # count it: the stream then holds exactly what the controller would accept.  Training
        # instead keeps the three largest capture steps, so this is a real controller difference,
        # not a modelling choice (see the README).
        if self._last_published_wall_ns is not None and wall_ns <= self._last_published_wall_ns:
            self._out_of_order_window += 1
            return
        self._last_published_wall_ns = wall_ns
        self._emit(wall_ns, camera_point, plate_point, plate_to_camera, speed_mps)

    def _emit(self, wall_ns: int, camera_point, plate_point, plate_to_camera,
              speed_mps: float) -> None:
        # The stamp is the capture instant of the value it travels with, unmodified: the age a
        # receiver computes is then the sample's real age.  A stamp that does not advance is
        # never published (see `_maybe_emit`), so a receiver's monotone check is satisfied.
        stamp_ns = int(wall_ns)
        age_ms = (time.time_ns() - stamp_ns) / 1e6
        self._age_sum_ms += age_ms
        self._age_min_ms = min(self._age_min_ms, age_ms)
        self._age_max_ms = max(self._age_max_ms, age_ms)
        self._age_count += 1

        # Training redraws the uniform plate noise for every accepted acquisition, so a published
        # frame is one fresh draw around the clean value, drawn in the plate frame and rotated into
        # the camera frame of the sample.
        noise = self._noise.sample()
        if plate_to_camera is not None:
            value = np.asarray(camera_point, dtype=float) + np.asarray(plate_to_camera) @ noise
        else:
            value = np.asarray(camera_point, dtype=float) + noise
        # The motion term acts in the camera's image plane, which is where the `.234`
        # measurement put it: direction error grows with camera speed, depth does not.
        extra = self._motion.sample(speed_mps)
        if extra.any():
            value = np.array(value, dtype=float)
            value += extra
        if self._motion.last_sigma_lateral_m > 0.0 or self._motion.last_sigma_depth_m > 0.0:
            self._motion_frames += 1
            self._speed_sum += speed_mps
            self._speed_max = max(self._speed_max, speed_mps)
        # The systematic term, last and unrotated: `bias_mm` is stated in the camera optical
        # frame the topic uses, so rotating it by the plate->camera rotation would put a
        # systematic error in the wrong axes.  The plate-frame noise above is rotated; this is
        # not.  It deliberately does not reach the truth topic.
        value = np.asarray(value, dtype=float) + self._bias_m
        if not all(math.isfinite(float(v)) for v in value):
            self._nonfinite_window += 1
            return

        self._publisher.publish(self._message(value, stamp_ns, self._frame_id))
        self._published_total += 1
        self._published_window += 1
        if self._truth_publisher is not None and plate_point is not None:
            # Same sample, same stamp, no noise: comparing the two isolates the injected error,
            # and a constant offset means a frame error.
            self._truth_publisher.publish(
                self._message(plate_point, stamp_ns, core.TRUTH_FRAME_ID)
            )

    def _message(self, point, stamp_ns: int, frame_id: str):
        message = self._PointStamped()
        sec, nanosec = core.stamp_sec_nanosec(stamp_ns)
        message.header.stamp.sec = sec
        message.header.stamp.nanosec = nanosec
        message.header.frame_id = frame_id
        message.point.x = float(point[0])
        message.point.y = float(point[1])
        message.point.z = float(point[2])
        return message

    # ------------------------------------------------------------ logging

    def _account_cpu(self, elapsed_s: float) -> None:
        self._cpu_ticks += 1
        self._cpu_sum_s += elapsed_s
        self._cpu_max_s = max(self._cpu_max_s, elapsed_s)
        now = time.monotonic()
        window_s = now - self._cpu_window_start
        if window_s < self._cpu_log_period_s:
            return
        ticks = max(1, self._cpu_ticks)
        if self._replay is not None:
            if self._stepped:
                self.get_logger().info(
                    "tennis ball: %d publishes in %.1f s (%.1f Hz); mocap replay %s, epoch %d, "
                    "row %d/%d, delay %.1f ms, world noise %.1f/%.1f/%.1f mm; dropped %d, "
                    "resync %d, wraps %d, non-finite %d, unreadable %d; cpu %.3f ms per capture "
                    "mean, %.3f ms max over %d captures; %.2f sim steps/capture"
                    % (
                        self._published_window,
                        window_s,
                        self._published_window / window_s,
                        self._replay.mode,
                        self._replay.epoch,
                        self._replay.index,
                        self._replay.length,
                        self._args.mocap_replay_delay_ms,
                        self._args.mocap_noise_mm[0],
                        self._args.mocap_noise_mm[1],
                        self._args.mocap_noise_mm[2],
                        self._replay_dropped_window,
                        self._replay_resync_count,
                        self._replay_wraps_window,
                        self._nonfinite_window,
                        self._unreadable_window,
                        1e3 * self._cpu_sum_s / ticks,
                        1e3 * self._cpu_max_s,
                        self._cpu_ticks,
                        self._steps_window / ticks,
                    )
                )
            else:
                self.get_logger().info(
                    "tennis ball: waiting for the simulator - no ball packet at %s yet "
                    "(reads %d, torn %d)"
                    % (self._args.ball_state, self._reader.reads, self._reader.torn)
                )
            self._reset_cpu_window(now)
            return
        # What the motion term injected.  sigma = min(gain * camera speed, cap) on each emitted
        # frame, so these two numbers are the extra error this run added on top of the static
        # noise, and the only way to compare it with a measured robot error afterwards.
        motion_text = "off"
        if self._motion_frames:
            mean_speed = self._speed_sum / self._motion_frames
            gain_m = float(self._args.motion_noise_gain)
            cap_m = 1e-3 * float(self._args.motion_noise_cap_mm)
            motion_text = "%.3f/%.3f m/s mean/max, sigma %.1f/%.1f mm" % (
                mean_speed,
                self._speed_max,
                1e3 * min(gain_m * mean_speed, cap_m),
                1e3 * min(gain_m * self._speed_max, cap_m),
            )
        if self._stepped:
            self.get_logger().info(
                "tennis ball: %d publishes in %.1f s (%.1f Hz); capture %.0f Hz, cpu %.3f ms per "
                "capture mean, %.3f ms max over %d captures; %.2f sim steps/capture; stamp age "
                "%.1f/%.1f/%.1f ms min/mean/max; camera %s; no-estimate %d, non-finite %d, "
                "step-stall %d, late-frame %d, unreadable %d"
                % (
                    self._published_window,
                    window_s,
                    self._published_window / window_s,
                    self._args.capture_hz,
                    1e3 * self._cpu_sum_s / ticks,
                    1e3 * self._cpu_max_s,
                    self._cpu_ticks,
                    self._steps_window / ticks,
                    self._age_min_ms if self._age_count else float("nan"),
                    (self._age_sum_ms / self._age_count) if self._age_count else float("nan"),
                    self._age_max_ms if self._age_count else float("nan"),
                    motion_text,
                    self._no_estimate_window,
                    self._nonfinite_window,
                    self._stall_window,
                    self._out_of_order_window,
                    self._unreadable_window,
                )
            )
        else:
            self.get_logger().info(
                "tennis ball: waiting for the simulator - no ball packet at %s yet "
                "(reads %d, torn %d)"
                % (self._args.ball_state, self._reader.reads, self._reader.torn)
            )
        self._reset_cpu_window(now)

    def _reset_cpu_window(self, now: float) -> None:
        self._cpu_ticks = 0
        self._cpu_sum_s = 0.0
        self._cpu_max_s = 0.0
        self._cpu_window_start = now
        self._published_window = 0
        self._steps_window = 0
        self._no_estimate_window = 0
        self._nonfinite_window = 0
        self._stall_window = 0
        self._unreadable_window = 0
        self._out_of_order_window = 0
        self._age_sum_ms = 0.0
        self._age_min_ms = float("inf")
        self._age_max_ms = 0.0
        self._age_count = 0
        self._motion_frames = 0
        self._speed_sum = 0.0
        self._speed_max = 0.0
        if self._replay is not None:
            self._replay_dropped_window = 0
            self._replay_wraps_window = 0

    def _log_startup(self) -> None:
        args = self._args
        logger = self.get_logger()
        logger.info(
            "source: %s (%d-byte seqlock packet from the simulator's shim, ball + pelvis + "
            "head + racket poses); this node runs no physics"
            % (args.ball_state, _BALL_STATE_SIZE)
        )
        if self._replay is not None:
            logger.info(
                "MOCAP REPLAY (%s): fixture %s, %d delivered rows, starting epoch %d of ids/times.  "
                "base = the simulator's ball and pelvis from ONE advancing packet, world frame; "
                "no camera mount, head, racket or plate transform.  Recorded order, latency and "
                "stalls are replayed; the one recorded frame-id inversion is preserved.  "
                "constant delivery delay %.1f ms (capture and residual do not move); "
                "independent world-frame noise %.1f/%.1f/%.1f mm.  Bodies %s + %s, "
                "schema_version 1 std_msgs/String."
                % (
                    self._replay.mode,
                    args.mocap_replay_fixture,
                    self._replay.length,
                    self._replay.epoch,
                    args.mocap_replay_delay_ms,
                    args.mocap_noise_mm[0],
                    args.mocap_noise_mm[1],
                    args.mocap_noise_mm[2],
                    args.mocap_robot_body,
                    args.mocap_ball_body,
                )
            )
            logger.info(
                "publish %s at the fixture's recorded delivery times; capture %.0f Hz, "
                "catch-up %.1f ms, seed %d; debug truth off in replay mode"
                % (args.mocap_topic, args.capture_hz, args.mocap_replay_catch_up_ms, args.seed)
            )
            return
        logger.info(_mount_bias_text(args.camera_mount_xyz, args.camera_mount_rpy))
        if args.fixed_ball != "none":
            fixed = _load_fixed_geometry(args.fixed_geometry)
            logger.info(
                "FIXED BALL (%s): no simulator ball body is read.  target in the pelvis frame at "
                "the reference attitude %s m, camera-frame constant %s m, geometry %s.  Noise, "
                "motion noise and stalls are off by construction."
                % (
                    args.fixed_ball,
                    " ".join("%+.4f" % v for v in fixed["target_pelvis"]),
                    " ".join("%+.4f" % v for v in fixed["point_cam"]),
                    args.fixed_geometry,
                )
            )
        rate_text = ("%.1f Hz" % args.rate_hz[0] if args.rate_hz[0] == args.rate_hz[1]
                     else "%.1f-%.1f Hz" % args.rate_hz)
        latency_text = ("%.1f ms" % args.latency_ms[0] if args.latency_ms[0] == args.latency_ms[1]
                        else "%.1f-%.1f ms" % args.latency_ms)
        stall_text = ("%.0f%% of %.0f-%.0f ms" % (100.0 * args.stall_prob,
                                                  args.stall_ms[0], args.stall_ms[1])
                      if args.stall_prob > 0.0 else "off")
        logger.info(
            "publish %s at %s, latency %s per sample, noise half-widths "
            "%.1f/%.1f/%.1f mm (plate x/y/z), bias %+.1f/%+.1f/%+.1f mm (camera x/y/z), "
            "motion noise %s, stall %s, capture %.0f Hz, seed %d, frame_id=%s"
            % (
                args.topic,
                rate_text,
                latency_text,
                args.noise_mm[0],
                args.noise_mm[1],
                args.noise_mm[2],
                args.bias_mm[0],
                args.bias_mm[1],
                args.bias_mm[2],
                ("image plane %.3f m/mps (cap %.0f mm), depth %.3f m/mps (cap %.0f mm)"
                 % (args.motion_noise_gain, args.motion_noise_cap_mm,
                    args.motion_depth_noise_gain, args.motion_depth_noise_cap_mm)
                 if (args.motion_noise_gain > 0.0 or args.motion_depth_noise_gain > 0.0)
                 else "off"),
                stall_text,
                args.capture_hz,
                args.seed,
                args.frame_id,
            )
        )
        logger.info(
            "debug truth: %s"
            % (
                "%s (plate frame, same sample and stamp, noise-free)" % args.truth_topic
                if args.debug_truth
                else "off"
            )
        )


def _mount_bias_text(mount_xyz, mount_rpy) -> str:
    """The mount the node uses, and its distance from the mount training used."""
    _, norm_mm, angle_deg = core.mount_bias(mount_xyz, mount_rpy)
    return (
        "camera mount (%.6f, %.6f, %.6f) m rpy (%.6f, %.6f, %.6f) rad; vs training "
        "(%.6f, %.6f, %.6f) m rpy (%.6f, %.6f, %.6f): %.2f mm, %.3f deg apart.  The controller "
        "uses this same constant, so the bias cancels in the loopback and is invisible here; on "
        "hardware it would appear as a fixed offset."
        % (
            mount_xyz[0], mount_xyz[1], mount_xyz[2],
            mount_rpy[0], mount_rpy[1], mount_rpy[2],
            core.TRAINING_CAMERA_MOUNT_XYZ[0], core.TRAINING_CAMERA_MOUNT_XYZ[1],
            core.TRAINING_CAMERA_MOUNT_XYZ[2],
            core.TRAINING_CAMERA_MOUNT_RPY[0], core.TRAINING_CAMERA_MOUNT_RPY[1],
            core.TRAINING_CAMERA_MOUNT_RPY[2],
            norm_mm,
            angle_deg,
        )
    )


# ---------------------------------------------------------------- CLI ------------------------

class _HelpFormatter(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
    """Long description plus each option's default.

    An option whose default lives in the config file declares None here, so it prints no default:
    a "(default: None)" line would be a lie about a value that is really 19 Hz or 114 ms.
    """

    def _get_help_string(self, action):
        if action.default is None:
            return action.help
        return super()._get_help_string(action)


# ------------------------------------------------------------ publisher config file ---------
#
# The parameters of one perception run, in one JSON object.  `start_harness.sh --tennis` always
# passes --config, so a harness run states its whole measurement model in a file instead of in a
# shell string, and a parameter that is not in the file falls back to the built-in default below.
# A value TYPED on the command line wins over the file, which is how a one-off run or `--check`
# overrides one value without editing the file.
#
# The camera mount is deliberately NOT here.  It is the controller's own constant
# (tennis_frame.h): the publisher places the camera to match the controller, and the controller
# then inverts the publish chain with that same constant, so a file that disagreed would bias the
# ball silently.  Both mount options stay command-line-only, for a deliberate bias experiment.
#
# The defaults below, and the shipped publisher.json, are the BALL-STREAM CONDITION OF THE
# TRAINING RUN `p4-bed30` (`~/data/x2_tennis_112_wide_20261116/p4-bed30/params/env.yaml`, the
# `ball_hist_pelvis` term): 15 Hz, latency U(40, 140) ms per sample, a 10 % stall of 100-200 ms
# per acquisition, uniform +/-10/10/15 mm, no bias, no motion term.  Changing them states a
# different test, not a tuning step.
PUBLISHER_DEFAULTS = {
    "ball_state": "/tmp/x2_ball_state.bin",
    "fixed_ball": "none",
    "fixed_geometry": str(Path(__file__).with_name("fake_ball.json")),
    "rate_hz": (15.0, 15.0),
    "latency_ms": (40.0, 140.0),
    "stall_prob": 0.1,
    "stall_ms": (100.0, 200.0),
    "noise_mm": (10.0, 10.0, 15.0),
    # A systematic offset of the published point in the camera optical frame, NOT a noise width:
    # it does not average out over samples.  Zero is the training condition, which has no bias.
    "bias_mm": (0.0, 0.0, 0.0),
    "capture_hz": 200.0,
    "motion_noise_gain": 0.0,
    "motion_noise_cap_mm": 150.0,
    "motion_depth_noise_gain": 0.0,
    "motion_depth_noise_cap_mm": 150.0,
    "seed": 0,
    "topic": "/x2/tennis/ball_camera",
    "frame_id": "ken_stereo_left_rectified_optical",
    "truth_topic": "/x2/tennis/ball_plate_truth",
    "debug_truth": False,
    "cpu_log_period_s": 5.0,
    # Opt-in motion-capture replay.  `none` keeps the stereo publisher exactly as it was.  These
    # keys are inert in `none` mode; the replay fixture supplies its own latency and stalls.
    "mocap_replay": "none",
    "mocap_replay_fixture": str(Path(__file__).with_name("replay_data") / "fixture.npz"),
    # Extra constant DELIVERY delay on top of the recorded receipt time.  It does not move the
    # capture instant or the residual; the controller's own 0.020 s receipt offset is separate.
    "mocap_replay_delay_ms": 0.0,
    "mocap_replay_catch_up_ms": 250.0,
    "mocap_noise_mm": (0.0, 0.0, 0.0),
    "mocap_topic": "/x2/sim/mocap/frames",
    "mocap_robot_body": "x2_pelvis",
    "mocap_ball_body": "x2_ball",
}

# The keys that describe the measurement noise.  A fixed ball is the perfect-estimation input, so
# it conflicts with a nonzero value here; `_validate` states that rule once.
_NOISE_MODEL_KEYS = ("noise_mm", "bias_mm", "stall_prob", "motion_noise_gain",
                     "motion_depth_noise_gain")
# The old stream keys a replay bypasses.  The fixture already carries latency and stalls, so a
# nonzero value here would multiply the model rather than describe it.  `bias_mm` is stated in the
# camera optical frame, which replay mode does not use at all, so it cannot be applied there.
_OLD_STREAM_KEYS = ("latency_ms", "stall_prob", "stall_ms", "noise_mm", "bias_mm",
                    "motion_noise_gain", "motion_depth_noise_gain")

_STRING_KEYS = ("ball_state", "topic", "frame_id", "truth_topic", "fixed_geometry",
                "mocap_replay_fixture", "mocap_topic", "mocap_robot_body", "mocap_ball_body")
_LIST_WIDTHS = {"noise_mm": 3, "bias_mm": 3, "mocap_noise_mm": 3}
_RANGE_KEYS = ("rate_hz", "latency_ms", "stall_ms")


def _coerce_config_value(parser, path: str, key: str, value):
    """The file's value in the type the node already consumes.

    A shape mistake is refused HERE, where the message can name the file and the key.  Left to
    later, a bad list becomes a numpy error inside a 50 Hz callback, or worse, a silently zero.
    """
    if key in _LIST_WIDTHS:
        width = _LIST_WIDTHS[key]
        if not isinstance(value, (list, tuple)) or len(value) != width:
            parser.error("--config %s: '%s' must be a list of %d numbers" % (path, key, width))
        try:
            return tuple(float(item) for item in value)
        except (TypeError, ValueError):
            parser.error("--config %s: '%s' must be a list of %d numbers" % (path, key, width))
    if key in _RANGE_KEYS:
        if isinstance(value, bool):
            parser.error("--config %s: '%s' must be a number or a list of two numbers"
                         % (path, key))
        if isinstance(value, (int, float)):
            return (float(value), float(value))
        if isinstance(value, (list, tuple)) and len(value) == 2:
            try:
                return tuple(float(item) for item in value)
            except (TypeError, ValueError):
                pass
        parser.error("--config %s: '%s' must be a number or a list of two numbers"
                     % (path, key))
    if key == "debug_truth":
        if not isinstance(value, bool):
            parser.error("--config %s: '%s' must be true or false" % (path, key))
        return value
    if key == "seed":
        if isinstance(value, bool) or not isinstance(value, int):
            parser.error("--config %s: '%s' must be an integer" % (path, key))
        return value
    if key == "fixed_ball":
        if value not in ("none", "camera", "pelvis", "world"):
            parser.error("--config %s: '%s' must be one of none, camera, pelvis, world"
                         % (path, key))
        return value
    if key == "mocap_replay":
        if value not in ("none",) + core.MOCAP_REPLAY_MODES:
            parser.error("--config %s: '%s' must be one of none, timing, scatter"
                         % (path, key))
        return value
    if key in _STRING_KEYS:
        if not isinstance(value, str) or not value:
            parser.error("--config %s: '%s' must be a non-empty string" % (path, key))
        return value
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        parser.error("--config %s: '%s' must be a number" % (path, key))
    return float(value)


def _read_config(parser, path: str) -> dict:
    """One JSON object of publisher parameters.

    An unknown key is refused rather than ignored: a typo would otherwise leave the parameter at
    its built-in default while the file appears to set it, and the run would silently measure a
    different model than its own config file states.
    """
    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = json.load(handle)
    except OSError as exc:
        parser.error("--config %s: %s" % (path, exc))
    except ValueError as exc:
        parser.error("--config %s is not valid JSON: %s" % (path, exc))
    if not isinstance(raw, dict):
        parser.error("--config %s must hold one JSON object, not %s" % (path, type(raw).__name__))
    unknown = sorted(set(raw) - set(PUBLISHER_DEFAULTS))
    if unknown:
        parser.error("--config %s has unknown key(s) %s; known keys are %s"
                     % (path, ", ".join(unknown), ", ".join(sorted(PUBLISHER_DEFAULTS))))
    return {key: _coerce_config_value(parser, path, key, value) for key, value in raw.items()}


def _apply_config(parser, args, config_path) -> set:
    """Merge the three sources: built-in default, then the config file, then the command line.

    Returns the set of keys that were set explicitly, by either the file or the command line.  A
    key that was explicitly set to its default value is still explicit; the fixed-ball rule needs
    that difference, because "zero because nobody said" and "zero because the file said zero"
    are different statements about the noise model.
    """
    from_file = _read_config(parser, config_path) if config_path else {}
    typed = {key for key in PUBLISHER_DEFAULTS if getattr(args, key) is not None}
    for key, default in PUBLISHER_DEFAULTS.items():
        if key in typed:
            continue
        setattr(args, key, from_file.get(key, default))
    return typed | set(from_file)


def _nonzero(value) -> bool:
    if isinstance(value, (tuple, list)):
        return any(item != 0.0 for item in value)
    return value != 0.0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="tennis_shadow_node.py",
        description=__doc__,
        formatter_class=_HelpFormatter,
        epilog="Every option except --config, --check and the two camera-mount overrides can also "
               "be set in the JSON file named by --config; a value typed here wins over the file. "
               "`start_harness.sh --tennis` always passes tools/tennis_shadow/publisher.json.",
    )
    parser.add_argument(
        "--config",
        default=None,
        metavar="PATH",
        help="JSON file of publisher parameters; a key in neither the file nor the command line "
             "falls back to this option's own default",
    )
    parser.add_argument(
        "--ball-state",
        default=None,
        help="the simulator's ball packet (shim/bandhook.c, X2_BALL_SNAPSHOT); default %s"
             % PUBLISHER_DEFAULTS["ball_state"],
    )
    parser.add_argument(
        "--fixed-ball",
        choices=("none", "camera", "pelvis", "world"),
        default=None,
        help="publish a ball that does not come from the simulator's ball body: camera-frame "
             "constant, pelvis-frame constant, or fixed in the room at the hardware tool's target. "
             "Refuses a nonzero noise model; default %s" % PUBLISHER_DEFAULTS["fixed_ball"],
    )
    parser.add_argument(
        "--fixed-geometry",
        default=None,
        help="geometry written by derive_fake_ball.py (target_pelvis, point_cam); default "
             "fake_ball.json beside this script",
    )
    parser.add_argument(
        "--mocap-replay",
        choices=("none",) + core.MOCAP_REPLAY_MODES,
        default=None,
        help="opt-in measured mocap replay: `timing` follows the fixture's recorded delivery "
             "without its residual, `scatter` also adds the supported world-frame residual; "
             "`none` keeps the stereo publisher; default none",
    )
    parser.add_argument(
        "--mocap-replay-fixture",
        default=None,
        metavar="PATH",
        help="measured replay fixture (replay_data/fixture.npz beside this script)",
    )
    parser.add_argument(
        "--mocap-replay-delay-ms",
        type=float,
        default=None,
        help="extra constant DELIVERY delay on top of the recorded receipt time; the capture "
             "instant and residual do not move; default 0.0",
    )
    parser.add_argument(
        "--mocap-replay-catch-up-ms",
        type=float,
        default=None,
        help="drop replay rows older than this after a pause instead of flooding the topic; "
             "default 250.0",
    )
    parser.add_argument(
        "--mocap-noise-mm",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="independent world-frame uniform noise half-widths for replay mode; default 0 0 0",
    )
    parser.add_argument(
        "--mocap-topic", default=None,
        help="replay JSON output topic; default /x2/sim/mocap/frames",
    )
    parser.add_argument(
        "--mocap-robot-body", default=None,
        help="payload name of the configured robot body; default x2_pelvis",
    )
    parser.add_argument(
        "--mocap-ball-body", default=None,
        help="payload name of the configured ball body; default x2_ball",
    )
    parser.add_argument(
        "--rate-hz", type=float, nargs="+", default=None,
        metavar="HZ",
        help="acquisition rate, one number or MIN MAX drawn per acquisition; default 15",
    )
    parser.add_argument(
        "--latency-ms", type=float, nargs="+", default=None,
        metavar="MS",
        help="age of each published sample, uniformly drawn in MIN..MAX per sample; "
             "default 40 140",
    )
    parser.add_argument(
        "--noise-mm",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="uniform noise half-width in the plate frame; default 10 10 15",
    )
    parser.add_argument(
        "--bias-mm",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="systematic offset added to the published point, in the camera optical frame "
             "(x right, y down, z forward); not noise and not applied to the truth topic; "
             "default 0 0 0",
    )
    parser.add_argument(
        "--stall-prob", type=float, default=None,
        help="probability per acquisition that the next acquisition is delayed by a stall; "
             "default 0.1",
    )
    parser.add_argument(
        "--stall-ms",
        type=float,
        nargs="+",
        default=None,
        metavar="MS",
        help="stall length, uniformly drawn in MIN..MAX; default 100 200",
    )
    parser.add_argument(
        "--capture-hz", type=float, default=None,
        help="rate at which the simulator packet is sampled; must exceed the acquisition "
             "rate; default 200",
    )
    parser.add_argument(
        "--motion-noise-gain",
        type=float,
        default=None,
        metavar="M_PER_MPS",
        help="extra image-plane standard deviation per m/s of camera speed; 0 disables the term. "
             "Measured value about 0.12 m/(m/s); default 0.0",
    )
    parser.add_argument(
        "--motion-noise-cap-mm",
        type=float,
        default=None,
        metavar="MM",
        help="cap on that image-plane standard deviation, so one velocity spike cannot dominate; "
             "default 150.0",
    )
    parser.add_argument(
        "--motion-depth-noise-gain",
        type=float,
        default=None,
        metavar="M_PER_MPS",
        help="extra DEPTH standard deviation per m/s of camera speed.  The measured depth "
             "elevation (9.2 -> 23.4 mm) has no identified driver, so this is a magnitude "
             "match, not a mechanism; 0 disables it; default 0.0",
    )
    parser.add_argument(
        "--motion-depth-noise-cap-mm",
        type=float,
        default=None,
        metavar="MM",
        help="cap on that depth standard deviation; default 150.0",
    )
    parser.add_argument(
        "--seed", type=int, default=None,
        help="noise and stall seed; default 0",
    )
    parser.add_argument(
        "--camera-mount-xyz",
        type=float,
        nargs=3,
        default=core.CONTROLLER_CAMERA_MOUNT_XYZ,
        metavar=("X", "Y", "Z"),
        help="stereo_head_front offset in head_pitch_link",
    )
    parser.add_argument(
        "--camera-mount-rpy",
        type=float,
        nargs=3,
        default=core.CONTROLLER_CAMERA_MOUNT_RPY,
        metavar=("R", "P", "Y"),
        help="the same joint's URDF fixed-axis rpy",
    )
    parser.add_argument(
        "--topic", default=None, help="camera-frame topic; default /x2/tennis/ball_camera"
    )
    parser.add_argument(
        "--frame-id", default=None,
        help="header.frame_id; default ken_stereo_left_rectified_optical",
    )
    parser.add_argument(
        "--truth-topic", default=None,
        help="--debug-truth topic; default /x2/tennis/ball_plate_truth",
    )
    parser.add_argument(
        "--debug-truth",
        action="store_true",
        default=None,
        help="also publish the plate-frame position, delay-matched and noise-free; default off",
    )
    parser.add_argument(
        "--cpu-log-period-s", type=float, default=None,
        help="stats window length; default 5.0",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="read one packet, print it, and exit without starting ROS",
    )
    return parser


def _ordered_pair(parser, values, flag: str) -> tuple:
    """One number or two, as an ordered pair; the message names the flag that was wrong."""
    try:
        vals = tuple(float(value) for value in values)
    except (TypeError, ValueError):
        parser.error("%s takes one number or MIN MAX" % flag)
    if len(vals) == 1:
        vals = vals * 2
    if len(vals) != 2 or not all(math.isfinite(value) for value in vals):
        parser.error("%s takes one number or two finite numbers" % flag)
    if vals[0] > vals[1]:
        parser.error("%s MIN must not exceed MAX" % flag)
    return vals


def _validate(parser, args, explicit=()) -> None:
    args.rate_hz = _ordered_pair(parser, args.rate_hz, "--rate-hz")
    if args.rate_hz[0] <= 0.0:
        parser.error("--rate-hz must be positive")
    args.latency_ms = _ordered_pair(parser, args.latency_ms, "--latency-ms")
    if args.latency_ms[0] < 0.0:
        parser.error("--latency-ms must be non-negative")
    args.stall_ms = _ordered_pair(parser, args.stall_ms, "--stall-ms")
    if args.stall_ms[0] < 0.0:
        parser.error("--stall-ms must be non-negative")
    if args.capture_hz <= 0.0:
        parser.error("--capture-hz must be positive")
    replay = args.mocap_replay != "none"
    if not replay and args.capture_hz <= args.rate_hz[1]:
        parser.error("--capture-hz (%.1f) must exceed --rate-hz (%.1f): the latency would be "
                     "quantised to the publish period" % (args.capture_hz, args.rate_hz[1]))
    if any(value < 0.0 for value in args.noise_mm):
        parser.error("--noise-mm half-widths must be non-negative")
    if not all(math.isfinite(value) for value in args.bias_mm):
        parser.error("--bias-mm must be finite; a systematic offset may point either way")
    if any(value < 0.0 for value in args.mocap_noise_mm):
        parser.error("--mocap-noise-mm half-widths must be non-negative")
    if not math.isfinite(args.mocap_replay_delay_ms) or args.mocap_replay_delay_ms < 0.0:
        parser.error("--mocap-replay-delay-ms must be finite and non-negative")
    if not math.isfinite(args.mocap_replay_catch_up_ms) or args.mocap_replay_catch_up_ms < 0.0:
        parser.error("--mocap-replay-catch-up-ms must be finite and non-negative")
    if replay:
        if args.fixed_ball != "none":
            parser.error("mocap_replay '%s' and fixed_ball '%s' both replace the ball source; "
                         "choose one" % (args.mocap_replay, args.fixed_ball))
        if not args.mocap_robot_body or not args.mocap_ball_body:
            parser.error("--mocap-robot-body and --mocap-ball-body must be non-empty")
        if args.mocap_robot_body == args.mocap_ball_body:
            parser.error("--mocap-robot-body and --mocap-ball-body must be different names")
        if args.debug_truth:
            parser.error("debug_truth uses the plate/racket transform, which mocap_replay "
                         "bypasses; set debug_truth to false in replay mode")
        # The fixture already carries the measured latency, stalls and delivery order.  A
        # nonzero old-model value would multiply the stream rather than describe it, so refuse an
        # explicitly declared one and force the whole old model off.  `bias_mm` is in the camera
        # optical frame, which this mode does not use: applying it to a world-frame payload would
        # be a different error.
        given = [key for key in _OLD_STREAM_KEYS
                 if key in explicit and _nonzero(getattr(args, key))]
        if given:
            parser.error("mocap_replay '%s' replays the measured stream and publishes world-frame "
                         "bodies, so the stereo stream model is not applied; set %s to 0 "
                         "(or remove %s)"
                         % (args.mocap_replay, ", ".join(given),
                            "them" if len(given) > 1 else "it"))
        args.latency_ms = (0.0, 0.0)
        args.stall_prob = 0.0
        args.stall_ms = (0.0, 0.0)
        args.noise_mm = (0.0, 0.0, 0.0)
        args.motion_noise_gain = 0.0
        args.motion_depth_noise_gain = 0.0
        args.bias_mm = (0.0, 0.0, 0.0)
    elif any(value != 0.0 for value in args.mocap_noise_mm):
        parser.error("--mocap-noise-mm only applies to --mocap-replay")
    if args.motion_noise_gain < 0.0:
        parser.error("--motion-noise-gain must be non-negative")
    if args.motion_noise_cap_mm < 0.0:
        parser.error("--motion-noise-cap-mm must be non-negative")
    if args.motion_depth_noise_gain < 0.0:
        parser.error("--motion-depth-noise-gain must be non-negative")
    if args.motion_depth_noise_cap_mm < 0.0:
        parser.error("--motion-depth-noise-cap-mm must be non-negative")
    if not 0.0 <= args.stall_prob <= 1.0:
        parser.error("--stall-prob must be in [0, 1]")
    if args.fixed_ball != "none":
        # A fixed ball is the "perfect estimation" input, so the noise model is forced OFF below.
        # Declaring both is a contradiction: refuse rather than guess which statement was meant.
        # A key counts as declared when the command line typed it or the config file named it, and
        # only a NONZERO value conflicts - zero is how a file says "no noise" on purpose.
        given = [key for key in _NOISE_MODEL_KEYS
                 if key in explicit and _nonzero(getattr(args, key))]
        if given:
            parser.error("fixed_ball '%s' refuses a noise model: %s set; set %s to 0 (or remove "
                         "%s) for a perfect-estimation run"
                         % (args.fixed_ball, ", ".join(given),
                            "them" if len(given) > 1 else "it",
                            "them" if len(given) > 1 else "it"))
        # Force the model off here, so no later code path can apply half of it.
        args.noise_mm = (0.0, 0.0, 0.0)
        args.bias_mm = (0.0, 0.0, 0.0)
        args.stall_prob = 0.0
        args.motion_noise_gain = 0.0
        args.motion_depth_noise_gain = 0.0


def _run_check(args) -> int:
    packet = read_once(args.ball_state)
    if packet is None:
        print("no coherent packet at %s" % args.ball_state, file=sys.stderr)
        return 1
    print(
        "step=%d sim_time=%.4f wall_ns=%d valid=0x%x\n"
        "  ball     = (%.6f, %.6f, %.6f)\n"
        "  pelvis   = (%.6f, %.6f, %.6f) quat (%.6f, %.6f, %.6f, %.6f)\n"
        "  head     = (%.6f, %.6f, %.6f)\n"
        "  racket   = (%.6f, %.6f, %.6f)"
        % (
            packet.step,
            packet.time,
            packet.wall_ns,
            packet.valid,
            packet.ball[0], packet.ball[1], packet.ball[2],
            packet.pelvis.position[0], packet.pelvis.position[1], packet.pelvis.position[2],
            packet.pelvis.orientation_wxyz[0], packet.pelvis.orientation_wxyz[1],
            packet.pelvis.orientation_wxyz[2], packet.pelvis.orientation_wxyz[3],
            packet.head.position[0], packet.head.position[1], packet.head.position[2],
            packet.racket.position[0], packet.racket.position[1], packet.racket.position[2],
        )
    )
    return 0


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    explicit = _apply_config(parser, args, args.config)
    _validate(parser, args, explicit)
    if args.mocap_replay != "none":
        try:
            args.mocap_replay_arrays, _ = _load_replay_fixture(args.mocap_replay_fixture)
        except RuntimeError as exc:
            print("error: %s" % exc, file=sys.stderr)
            return 2
    if args.check:
        return _run_check(args)
    if rclpy is None:
        print(
            "error: rclpy is not importable; run this inside the x2-humble container "
            "(`./x2-dev.sh run ...`)",
            file=sys.stderr,
        )
        return 2

    rclpy.init()
    node = None
    try:
        node = ShadowBallNode(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
