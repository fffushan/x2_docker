#!/usr/bin/env python3
"""Extract estimator input streams from a native capture.

Writes one `.npz` holding the two streams the planar EKF consumes:

    t_imu, f_imu, q_imu   torso IMU, 500 Hz, quaternion as (w, x, y, z)
    t_uwb, stamp_uwb      UWB pose arrival time and header stamp
    p_uwb                 planar position (x, y) from `nav_msgs/Odometry`
    yaw_deg_uwb           `position.z`, which is an unwrapped yaw in degrees

Run inside a ROS 2 environment that has `nav_msgs` and `sensor_msgs` (the
`x2-humble` container, or the robot):

    python3 extract_bag_streams.py --bag <dir-with-bag_0.db3> --out streams.npz
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

UWb_TOPIC = "/aima/hal/sensor/uwb/pose"
IMU_TOPIC = "/aima/hal/imu/torso/state"
CHEST_TOPIC = "/aima/hal/imu/chest/state"


def extract(bag: Path) -> dict:
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"),
                ConverterOptions(input_serialization_format="cdr",
                                 output_serialization_format="cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in (UWb_TOPIC, IMU_TOPIC) if t not in types]
    if missing:
        raise SystemExit(f"bag does not contain {missing}; it has {sorted(types)}")
    imu_cls = get_message(types[IMU_TOPIC])
    uwb_cls = get_message(types[UWb_TOPIC])
    chest_cls = get_message(types[CHEST_TOPIC]) if CHEST_TOPIC in types else None

    t_imu, f_imu, q_imu, w_imu = [], [], [], []
    t_chest, f_chest, q_chest = [], [], []
    t_uwb, stamp_uwb, p_uwb, yaw_uwb = [], [], [], []
    while reader.has_next():
        topic, raw, bag_ns = reader.read_next()
        if topic == IMU_TOPIC:
            msg = deserialize_message(raw, imu_cls)
            a = msg.linear_acceleration
            q = msg.orientation
            t_imu.append(bag_ns * 1e-9)
            w = msg.angular_velocity
            f_imu.append((a.x, a.y, a.z))
            q_imu.append((q.w, q.x, q.y, q.z))
            w_imu.append((w.x, w.y, w.z))
        elif topic == CHEST_TOPIC and chest_cls is not None:
            msg = deserialize_message(raw, chest_cls)
            a = msg.linear_acceleration
            q = msg.orientation
            t_chest.append(bag_ns * 1e-9)
            f_chest.append((a.x, a.y, a.z))
            q_chest.append((q.w, q.x, q.y, q.z))
        elif topic == UWb_TOPIC:
            msg = deserialize_message(raw, uwb_cls)
            p = msg.pose.pose.position
            s = msg.header.stamp
            t_uwb.append(bag_ns * 1e-9)
            stamp_uwb.append(s.sec + s.nanosec * 1e-9)
            p_uwb.append((p.x, p.y))
            yaw_uwb.append(p.z)
    if not t_imu or not t_uwb:
        raise SystemExit("one of the streams is empty")

    t0 = min(t_imu[0], t_uwb[0])
    out = dict(
        t_imu=np.array(t_imu) - t0,
        f_imu=np.array(f_imu),
        w_imu=np.array(w_imu),
        q_imu=np.array(q_imu),
        t_uwb=np.array(t_uwb) - t0,
        stamp_uwb=np.array(stamp_uwb) - t0,
        p_uwb=np.array(p_uwb),
        yaw_deg_uwb=np.array(yaw_uwb),
        t_chest=(np.array(t_chest) - t0) if t_chest else np.zeros(0),
        f_chest=np.array(f_chest) if f_chest else np.zeros((0, 3)),
        q_chest=np.array(q_chest) if q_chest else np.zeros((0, 4)),
        imu_topic=IMU_TOPIC,
        uwb_topic=UWb_TOPIC,
    )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bag", required=True, help="capture directory or a directory holding bag_0.db3")
    ap.add_argument("--out", required=True, help="output .npz path")
    args = ap.parse_args()
    bag = Path(args.bag)
    if not (bag / "bag_0.db3").exists() and list(bag.rglob("bag_0.db3")):
        bag = next(bag.rglob("bag_0.db3")).parent
    data = extract(bag)
    np.savez_compressed(args.out, **data)
    n, m = len(data["t_imu"]), len(data["t_uwb"])
    print(f"[extract] IMU {n} samples at {(n - 1) / (data['t_imu'][-1] - data['t_imu'][0]):.2f} Hz")
    print(f"[extract] UWB {m} samples at {(m - 1) / (data['t_uwb'][-1] - data['t_uwb'][0]):.3f} Hz")
    print(f"[extract] window {data['t_imu'][-1]:.3f} s -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
