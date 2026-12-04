"""Local (no ROS) version of tools/robot162/extract_joint_step.py.

Reads the MCAP with `rosbags` and writes the same CSV layout:
    <group>_state.csv  recv_ns,stamp_ns,meas_ns,seq,p0..pN
    <group>_cmd.csv    ...
    joints_<group>_<kind>.json

Usage: python extract_joint_step_local.py <bag dir> <out dir> [--limit N]
"""

from __future__ import annotations

import csv
import json
import os
import sys

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

GROUPS = ("leg", "waist", "arm", "head")


def main() -> int:
    bag, out = sys.argv[1], sys.argv[2]
    limit = None
    if "--limit" in sys.argv:
        limit = int(sys.argv[sys.argv.index("--limit") + 1])
    os.makedirs(out, exist_ok=True)

    store = get_typestore(Stores.ROS2_HUMBLE)

    writers, files, order, counts = {}, {}, {}, {}

    with Reader(bag) as reader:
        # register any message type the stock store does not carry
        for conn in reader.connections:
            if conn.msgtype in store.types:
                continue
            try:
                types = get_types_from_msg(conn.msgdef.data, conn.msgtype)
                store.register(types)
            except Exception as exc:  # noqa: BLE001
                print(f"WARN cannot register {conn.msgtype}: {exc}", file=sys.stderr)

        topics = {}
        for conn in reader.connections:
            parts = [p for p in conn.topic.split("/") if p]
            if len(parts) != 5 or parts[0] != "aima" or parts[2] != "joint":
                continue
            group, kind = parts[3], parts[4]
            if group not in GROUPS or kind not in ("state", "command"):
                continue
            short = "cmd" if kind == "command" else "state"
            topics[conn.id] = (group, short, conn.msgtype)

        print("connections:", {k: (v[0], v[1]) for k, v in topics.items()}, flush=True)

        n = 0
        for conn, _ts, raw in reader.messages():
            if conn.id not in topics:
                continue
            group, short, msgtype = topics[conn.id]
            key = f"{group}_{short}"
            msg = store.deserialize_cdr(raw, msgtype)
            names = [j.name for j in msg.joints]
            if key not in writers:
                order[key] = names
                with open(os.path.join(out, f"joints_{key}.json"), "w") as f:
                    json.dump(names, f, indent=1)
                fh = open(os.path.join(out, f"{key}.csv"), "w", newline="")
                w = csv.writer(fh)
                w.writerow(["recv_ns", "stamp_ns", "meas_ns", "seq"] +
                           [f"p{i}" for i in range(len(names))])
                writers[key], files[key], counts[key] = w, fh, 0
            h = msg.header
            stamp = h.stamp.sec * 10**9 + h.stamp.nanosec
            meas = h.meas_stamp.sec * 10**9 + h.meas_stamp.nanosec
            writers[key].writerow([_ts, stamp, meas, h.sequence] +
                                  [f"{j.position:.7g}" for j in msg.joints])
            counts[key] += 1
            n += 1
            if n % 200000 == 0:
                print("rows", n, flush=True)
            if limit is not None and n >= limit:
                print("limit reached", flush=True)
                break

    for fh in files.values():
        fh.close()
    for key in sorted(counts):
        print(f"{key}: {counts[key]} rows, {len(order[key])} joints")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
