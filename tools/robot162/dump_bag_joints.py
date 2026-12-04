#!/usr/bin/env python3
"""Dump the joint/imu/mocap contents of one rosbag2 mcap into plain CSVs.

Runs on the robot: it needs the release's env.sh for the aimdk_msgs typesupport, which is the
reason plain ros2 bag tooling is not enough.  Reads only; does not start or touch a controller.

    source <release>/bin/env.sh
    python3 dump_bag_joints.py <bag dir> <out dir>

Writes, in long format (one row per joint per message, so no joint-order assumption):
    state.csv        t_recv  stamp_s  seq  chain  joint  position  velocity  effort  error_code
    cmd.csv          t_recv  stamp_s  seq  chain  joint  position  velocity  effort  stiffness  damping
    imu.csv          t_recv  stamp_s  topic  qx qy qz qw  gx gy gz  ax ay az
    frames.jsonl     {"t_recv":..,"stamp_s":..,"payload":..}
"""
import json
import os
import sys

from rclpy.serialization import deserialize_message
from aimdk_msgs.msg import JointCommandArray, JointStateArray
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

JOINT_STATE = ("/aima/hal/joint/leg/state", "/aima/hal/joint/arm/state",
               "/aima/hal/joint/waist/state", "/aima/hal/joint/head/state")
JOINT_CMD = ("/aima/hal/joint/leg/command", "/aima/hal/joint/arm/command",
             "/aima/hal/joint/waist/command", "/aima/hal/joint/head/command")
IMUS = ("/aima/hal/imu/torso/state", "/aima/hal/imu/chest/state")


def stamp_s(msg):
    s = getattr(msg, "header", None)
    if s is None:
        return ""
    return f"{s.stamp.sec}.{s.stamp.nanosec:09d}"


def main():
    bag, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id="mcap"),
                ConverterOptions(input_serialization_format="cdr",
                                 output_serialization_format="cdr"))

    fs = open(os.path.join(out, "state.csv"), "w", newline="")
    fc = open(os.path.join(out, "cmd.csv"), "w", newline="")
    fi = open(os.path.join(out, "imu.csv"), "w", newline="")
    ff = open(os.path.join(out, "frames.jsonl"), "w")
    ws = fs.write
    wc = fc.write
    wi = fi.write
    counts = {}
    ws("t_recv,stamp_s,seq,chain,joint,position,velocity,effort,error_code\n")
    wc("t_recv,stamp_s,seq,chain,joint,position,velocity,effort,stiffness,damping\n")
    wi("t_recv,stamp_s,topic,qx,qy,qz,qw,gx,gy,gz,ax,ay,az\n")

    while reader.has_next():
        topic, data, t = reader.read_next()
        counts[topic] = counts.get(topic, 0) + 1
        if topic in JOINT_STATE:
            msg = deserialize_message(data, JointStateArray)
            chain = topic.split("/")[4]
            st, sq = stamp_s(msg), msg.header.sequence
            for j in msg.joints:
                ws(f"{t},{st},{sq},{chain},{j.name},{j.position!r},{j.velocity!r},"
                   f"{j.effort!r},{j.error_code}\n")
        elif topic in JOINT_CMD:
            msg = deserialize_message(data, JointCommandArray)
            chain = topic.split("/")[4]
            st, sq = stamp_s(msg), msg.header.sequence
            for j in msg.joints:
                wc(f"{t},{st},{sq},{chain},{j.name},{j.position!r},{j.velocity!r},"
                   f"{j.effort!r},{j.stiffness!r},{j.damping!r}\n")
        elif topic in IMUS:
            msg = deserialize_message(data, Imu)
            o, a, g = msg.orientation, msg.linear_acceleration, msg.angular_velocity
            wi(f"{t},{stamp_s(msg)},{topic},{o.x!r},{o.y!r},{o.z!r},{o.w!r},"
               f"{g.x!r},{g.y!r},{g.z!r},{a.x!r},{a.y!r},{a.z!r}\n")
        elif topic == "/optitrack/frames":
            msg = deserialize_message(data, String)
            ff.write(json.dumps({"t_recv": t, "payload": msg.data}) + "\n")

    fs.close(); fc.close(); fi.close(); ff.close()
    for k in sorted(counts):
        print(f"{counts[k]:7d}  {k}")


if __name__ == "__main__":
    main()
