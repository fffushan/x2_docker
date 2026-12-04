"""Extract all joint positions from a step-test MCAP bag, one CSV per group.

Run on the robot, with the aimdk messages on the path:

    source /opt/ros/humble/setup.bash
    source ~/aimdk/install/setup.bash
    python extract_joint_step.py <bag dir> <out dir>

Writes, per group present in the bag:
    <group>_state.csv  recv_ns,stamp_ns,meas_ns,seq,p0..pN
    <group>_cmd.csv    recv_ns,stamp_ns,meas_ns,seq,p0..pN
and `joints_<group>.json` with the index -> name order taken from the first
message of each stream.  Positions are rad, written with 7 significant digits,
which is finer than the encoder's own step.
"""

import csv
import json
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

GROUPS = ("leg", "waist", "arm", "head")


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    bag, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    writers, files, order = {}, {}, {}
    counts = {}
    while reader.has_next():
        topic, data, recv = reader.read_next()
        parts = [p for p in topic.split("/") if p]
        if len(parts) != 5 or parts[0] != "aima" or parts[2] != "joint":
            continue
        group, kind = parts[3], parts[4]
        if group not in GROUPS or kind not in ("state", "command"):
            continue
        short = "cmd" if kind == "command" else "state"
        key = f"{group}_{short}"
        msg = deserialize_message(data, get_message(types[topic]))
        names = [j.name for j in msg.joints]
        if key not in writers:
            order[key] = names
            with open(os.path.join(out, f"joints_{key}.json"), "w") as f:
                json.dump(names, f, indent=1)
            fh = open(os.path.join(out, f"{key}.csv"), "w", newline="")
            w = csv.writer(fh)
            w.writerow(["recv_ns", "stamp_ns", "meas_ns", "seq"] + [f"p{i}" for i in range(len(names))])
            writers[key], files[key], counts[key] = w, fh, 0
        elif names != order[key]:
            print(f"WARNING: joint order changed on {topic}", file=sys.stderr)
        h = msg.header
        stamp = h.stamp.sec * 10**9 + h.stamp.nanosec
        meas = h.meas_stamp.sec * 10**9 + h.meas_stamp.nanosec
        writers[key].writerow([recv, stamp, meas, h.sequence] + [f"{j.position:.7g}" for j in msg.joints])
        counts[key] += 1
        if sum(counts.values()) % 200000 == 0:
            print("rows", sum(counts.values()), flush=True)

    for fh in files.values():
        fh.close()
    for key in sorted(counts):
        print(f"{key}: {counts[key]} rows, {len(order[key])} joints")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
