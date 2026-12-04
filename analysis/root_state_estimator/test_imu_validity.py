#!/usr/bin/env python3
"""Input-validity tests for the root-state KF node.

The node imports rclpy, so run this inside the x2-humble container:

    docker exec x2-humble bash -lc \
      'source /opt/ros/humble/setup.bash && \
       cd /work/x2_docker/analysis/root_state_estimator && python3 test_imu_validity.py'

The tests need no ROS graph: they exercise the pure step classifier and drive `on_imu` on an
instance built with `__new__`, so no node, publisher or timer is created.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
from builtin_interfaces.msg import Time

from planar_ekf import PlanarEkf, PlanarEkfParams
from root_state_kf_node import RootStateKfNode, evaluate_imu_step

CHECKS = 0
FAILURES = 0


def check(condition: bool, what: str) -> None:
    global CHECKS, FAILURES
    CHECKS += 1
    print(f"  [{'PASS' if condition else 'FAIL'}] {what}")
    if not condition:
        FAILURES += 1


def stamp_msg(seconds: float) -> SimpleNamespace:
    """A builtin_interfaces/Time-shaped stamp from seconds."""
    if not math.isfinite(seconds):
        return SimpleNamespace(sec=float("nan"), nanosec=0)
    sec = int(math.floor(seconds))
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    return SimpleNamespace(sec=sec, nanosec=nanosec)


def make_imu(stamp_seconds: float, ax: float = 0.0, ay: float = 0.0, az: float = 9.81,
             gz: float = 0.0, qw: float = 1.0, qx: float = 0.0, qy: float = 0.0,
             qz: float = 0.0) -> SimpleNamespace:
    """A sensor_msgs/Imu-shaped message with only the fields the node reads."""
    return SimpleNamespace(
        header=SimpleNamespace(stamp=stamp_msg(stamp_seconds)),
        linear_acceleration=SimpleNamespace(x=ax, y=ay, z=az),
        angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=gz),
        orientation=SimpleNamespace(w=qw, x=qx, y=qy, z=qz),
    )


class FakePub:
    def __init__(self) -> None:
        self.messages: list[object] = []

    def publish(self, message: object) -> None:
        self.messages.append(message)


def make_node() -> RootStateKfNode:
    """A node instance with only the attributes `on_imu`, `on_lever_imu` and `publish` use."""
    node = RootStateKfNode.__new__(RootStateKfNode)
    node.args = SimpleNamespace(max_dt=0.1, gyro_bias_z=0.0, frame_id="world_uwb",
                                child_frame_id="pelvis", yaw_rate_variance=1e-4)
    node.ekf = PlanarEkf(PlanarEkfParams())
    node.counts = {"imu": 0, "imu_skipped_dt": 0, "imu_skipped_invalid": 0,
                   "lever_imu": 0, "lever_imu_skipped": 0}
    node.last_imu_stamp = None
    node.last_imu_stamp_msg = None
    node.q_lever = None
    node.yaw = 0.0
    node.yaw_rate = 0.0
    node.state = np.zeros(4)
    node.ready_since = None
    node.published = 0
    node.pub = FakePub()
    return node


def test_classifier() -> None:
    print("evaluate_imu_step classification")
    accel = [0.0, 0.0, 9.81]
    quat = [1.0, 0.0, 0.0, 0.0]

    decision, dt = evaluate_imu_step(None, 10.0, accel, quat, 0.0, 0.1)
    check(decision == "first" and dt is None, "no reference stamp is the first sample")

    decision, dt = evaluate_imu_step(10.0, 10.002, accel, quat, 0.0, 0.1)
    check(decision == "step" and dt is not None and abs(dt - 0.002) < 1e-9,
          "a small increasing step is a usable step")

    decision, dt = evaluate_imu_step(10.0, 10.0, accel, quat, 0.0, 0.1)
    check(decision == "duplicate" and dt == 0.0, "a repeated stamp is a duplicate")

    decision, dt = evaluate_imu_step(10.0, 9.998, accel, quat, 0.0, 0.1)
    check(decision == "duplicate" and dt is not None and dt < 0.0,
          "a reordered (older) stamp is a duplicate, not a step")

    decision, dt = evaluate_imu_step(10.0, 10.5, accel, quat, 0.0, 0.1)
    check(decision == "gap" and dt is not None and abs(dt - 0.5) < 1e-9,
          "a step larger than max_dt is a gap")

    decision, dt = evaluate_imu_step(10.0, float("nan"), accel, quat, 0.0, 0.1)
    check(decision == "invalid_stamp" and dt is None, "a non-finite stamp is invalid")

    decision, dt = evaluate_imu_step(10.0, 10.002, [float("nan"), 0.0, 9.81], quat, 0.0, 0.1)
    check(decision == "invalid_value" and dt is None, "a non-finite acceleration is invalid")

    decision, dt = evaluate_imu_step(10.0, 10.002, accel, [0.0, 0.0, 0.0, 0.0], 0.0, 0.1)
    check(decision == "invalid_value" and dt is None, "a zero quaternion is invalid")

    decision, dt = evaluate_imu_step(10.0, 10.002, accel, quat, float("nan"), 0.1)
    check(decision == "invalid_value" and dt is None, "a non-finite gyro z is invalid")


def test_on_imu_state_machine() -> None:
    print("on_imu: only an integrated step advances the state stamp")
    node = make_node()

    node.on_imu(make_imu(10.0))
    check(node.last_imu_stamp is not None and node.last_imu_stamp_msg is None,
          "the first sample is a reference, not a state stamp")
    check(node.counts["imu_skipped_invalid"] == 0 and node.counts["imu_skipped_dt"] == 0,
          "the first sample is not counted as skipped")

    node.on_imu(make_imu(10.002))
    integrated_stamp = node.last_imu_stamp_msg
    check(integrated_stamp is not None, "a valid step sets the state stamp")
    check(node.last_imu_stamp is not None and abs(node.last_imu_stamp - 10.002) < 1e-9,
          "a valid step advances the step reference")
    check(node.counts["imu_skipped_dt"] == 0, "a valid step is not skipped")

    node.on_imu(make_imu(10.001))
    check(node.last_imu_stamp_msg is integrated_stamp, "a reordered sample does not move the state stamp")
    check(abs(node.last_imu_stamp - 10.002) < 1e-9, "a reordered sample does not move the step reference backwards")
    check(node.counts["imu_skipped_dt"] == 1, "a reordered sample is counted as skipped")

    node.on_imu(make_imu(10.002))
    check(node.last_imu_stamp_msg is integrated_stamp, "a duplicate does not move the state stamp")
    check(node.counts["imu_skipped_dt"] == 2, "a duplicate is counted as skipped")

    node.on_imu(make_imu(10.5))
    check(node.last_imu_stamp_msg is integrated_stamp, "a gap does not become the state stamp")
    check(abs(node.last_imu_stamp - 10.5) < 1e-9, "a gap advances the step reference")
    check(node.counts["imu_skipped_dt"] == 3, "a gap is counted as skipped")

    node.on_imu(make_imu(10.502))
    check(node.last_imu_stamp_msg is not integrated_stamp,
          "the step after a gap integrates and moves the state stamp again")
    check(node.counts["imu_skipped_dt"] == 3, "the recovery step is not skipped")

    recovered_stamp = node.last_imu_stamp_msg
    node.on_imu(make_imu(10.504, ax=float("nan")))
    check(node.last_imu_stamp_msg is recovered_stamp, "a non-finite sample does not move the state stamp")
    check(node.counts["imu_skipped_invalid"] == 1, "a non-finite sample is counted as invalid")

    node.on_imu(make_imu(10.506, qw=0.0))
    check(node.last_imu_stamp_msg is recovered_stamp, "a zero quaternion does not move the state stamp")
    check(node.counts["imu_skipped_invalid"] == 2, "a zero quaternion is counted as invalid")

    nan_stamp = make_imu(10.508)
    nan_stamp.header.stamp = SimpleNamespace(sec=float("nan"), nanosec=0)
    node.on_imu(nan_stamp)
    check(node.last_imu_stamp_msg is recovered_stamp, "a non-finite stamp does not move the state stamp")
    check(node.counts["imu_skipped_invalid"] == 3, "a non-finite stamp is counted as invalid")


def test_lever_imu_validity() -> None:
    print("on_lever_imu: a non-finite or zero attitude is never stored")
    node = make_node()

    node.on_lever_imu(make_imu(10.0, qw=float("nan")))
    check(node.q_lever is None and node.counts["lever_imu_skipped"] == 1,
          "a non-finite lever quaternion is skipped")

    node.on_lever_imu(make_imu(10.0))
    check(node.q_lever is not None and node.counts["lever_imu_skipped"] == 1,
          "a valid lever quaternion is stored")

    node.on_lever_imu(make_imu(10.0, qw=0.0))
    check(node.counts["lever_imu_skipped"] == 2, "a zero lever quaternion is skipped")


def test_publish_stamp() -> None:
    print("publish: no invented fallback time after initialization")
    node = make_node()
    node.ekf.initialised = True

    node.publish()
    check(len(node.pub.messages) == 0,
          "an initialised state with no integrated IMU sample publishes nothing")

    node.last_imu_stamp_msg = Time(sec=10, nanosec=2000000)
    node.publish()
    check(len(node.pub.messages) == 1, "an integrated state publishes one message")
    stamp = node.pub.messages[0].header.stamp
    check(stamp.sec == 10 and stamp.nanosec == 2000000,
          "the published stamp is the integrated sensor stamp, not the node clock")


def main() -> int:
    test_classifier()
    test_on_imu_state_machine()
    test_lever_imu_validity()
    test_publish_stamp()
    if FAILURES == 0:
        print(f"imu validity tests: all {CHECKS} checks passed")
        return 0
    print(f"imu validity tests: {FAILURES} of {CHECKS} checks failed")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
