#!/usr/bin/env python3
"""Offline inspection of one native capture for localization / velocity sources.

Reads a rosbag2 sqlite3 bag without launching ROS nodes. Decodes only the
message types whose python package is importable in this environment.
"""
import math
import sys
from pathlib import Path

import numpy as np

from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rclpy.serialization import deserialize_message

BAG = Path("/work/tmp-uwb-analysis/bag")
OUT = Path("/work/tmp-uwb-analysis/out")
OUT.mkdir(parents=True, exist_ok=True)

try:
    from rosidl_runtime_py.utilities import get_message
except Exception:  # pragma: no cover
    from rosidl_runtime_py.utilities import get_message  # type: ignore


def quat_to_rpy(x, y, z, w):
    # roll (x), pitch (y), yaw (z), ZYX order
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def stats(x):
    x = np.asarray(x, dtype=float)
    if x.size == 0:
        return "empty"
    return (f"n={x.size} min={x.min():.4f} max={x.max():.4f} mean={x.mean():.4f} "
            f"std={x.std(ddof=1) if x.size > 1 else 0.0:.6f} rms={np.sqrt((x**2).mean()):.4f}")


reader = SequentialReader()
reader.open(StorageOptions(uri=str(BAG), storage_id="sqlite3"),
            ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
classes = {}
unavailable = {}
for name, ty in types.items():
    try:
        classes[name] = get_message(ty)
    except Exception as exc:
        unavailable[name] = f"{ty}: {type(exc).__name__}: {exc}"

print("=== topics and message counts (recorded) ===")
meta = reader.get_metadata()
counts = {}
for t in meta.topics_with_message_count:
    counts[t.topic_metadata.name] = t.message_count
for name in sorted(types):
    ok = "decodable" if name in classes else "TYPE UNAVAILABLE"
    print(f"  {counts.get(name, 0):>8}  {types[name]:<38} {name:<40} {ok}")

print("\n=== unavailable types ===")
for name, why in sorted(unavailable.items()):
    print(f"  {name}: {why}")

uwb = {"bag_t": [], "hdr_t": [], "frame": None, "child": None, "p": [], "q": [],
       "lin": [], "ang": [], "cov": [], "q_cov": []}
imu = {"t": [], "ang": [], "acc": []}
markers = []
sysstate = []

while reader.has_next():
    topic, raw, bag_t = reader.read_next()
    if topic not in classes:
        continue
    msg = deserialize_message(raw, classes[topic])
    if topic == "/aima/hal/sensor/uwb/pose":
        uwb["bag_t"].append(bag_t * 1e-9)
        uwb["hdr_t"].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        uwb["frame"] = msg.header.frame_id
        uwb["child"] = msg.child_frame_id
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        uwb["p"].append((p.x, p.y, p.z))
        uwb["q"].append((q.x, q.y, q.z, q.w))
        uwb["lin"].append((msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z))
        uwb["ang"].append((msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z))
        uwb["cov"].append(tuple(msg.pose.covariance))
        uwb["q_cov"].append(tuple(msg.twist.covariance))
    elif topic == "/aima/hal/imu/torso/state":
        imu["t"].append(bag_t * 1e-9)
        imu["ang"].append((msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z))
        imu["acc"].append((msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z))
    elif topic == "/x2_capture/event":
        markers.append((bag_t * 1e-9, msg.data))
    elif topic == "/x2_capture/system_state":
        sysstate.append((bag_t * 1e-9, msg.data))

print("\n=== capture context ===")
for t, m in markers:
    print(f"  marker @ {t:.3f}: {m}")
print(f"  system_state samples: {len(sysstate)}")
for t, s in sysstate[:3]:
    print(f"    @ {t:.3f}: {s[:160]}")

# ---------------------------------------------------------------- UWB pose
print("\n=== /aima/hal/sensor/uwb/pose ===")
if uwb["bag_t"]:
    bt = np.array(uwb["bag_t"])
    ht = np.array(uwb["hdr_t"])
    p = np.array(uwb["p"])
    q = np.array(uwb["q"])
    lin = np.array(uwb["lin"])
    ang = np.array(uwb["ang"])
    print(f"  frames: header.frame_id={uwb['frame']!r} child_frame_id={uwb['child']!r}")
    print(f"  messages: {len(bt)}  span={bt[-1]-bt[0]:.3f} s  mean rate={len(bt)/(bt[-1]-bt[0]):.4f} Hz")
    dt = np.diff(bt)
    print(f"  inter-message dt: {stats(dt)}  min={dt.min():.4f} max={dt.max():.4f}")
    print(f"  quantiles dt: p05={np.quantile(dt,0.05):.4f} p50={np.quantile(dt,0.5):.4f} "
          f"p95={np.quantile(dt,0.95):.4f}")
    lat = bt - ht
    print(f"  header->arrival latency (bag_time - header_stamp): {stats(lat)}")
    hdt = np.diff(ht)
    print(f"  header stamp dt: min={hdt.min():.6f} max={hdt.max():.6f} mean={hdt.mean():.6f}")
    for i, ax in enumerate("xyz"):
        col = p[:, i]
        print(f"  p{ax}: min={col.min():+.4f} max={col.max():+.4f} range={col.max()-col.min():.4f} "
              f"std={col.std(ddof=1):.4f}")
    print(f"  displacement start->end: {np.linalg.norm(p[-1]-p[0]):.4f} m")
    path = np.linalg.norm(np.diff(p, axis=0), axis=1)
    print(f"  path length (sum |dp|): {path.sum():.4f} m")
    rpy = np.array([quat_to_rpy(*qq) for qq in q])
    for i, ax in enumerate("rpy"):
        print(f"  {ax}: min={np.degrees(rpy[:,i].min()):+.3f} max={np.degrees(rpy[:,i].max()):+.3f} "
              f"deg  range={np.degrees(rpy[:,i].max()-rpy[:,i].min()):.3f} deg")
    print(f"  twist linear: all-zero={bool(np.allclose(lin,0.0))} max|v|={np.abs(lin).max():.6g}")
    print(f"  twist angular: all-zero={bool(np.allclose(ang,0.0))} max|w|={np.abs(ang).max():.6g}")
    cov = np.array(uwb["cov"])
    print(f"  pose covariance: all-zero={bool(np.allclose(cov,0.0))} "
          f"max={np.abs(cov).max():.6g} diag0-5={np.diag(cov.reshape(-1,6,6)[0]) if cov.size else 'n/a'}")
    qcov = np.array(uwb["q_cov"])
    print(f"  twist covariance: all-zero={bool(np.allclose(qcov,0.0))}")
    # finite-difference velocity on the raw 1 Hz stream
    v = np.diff(p, axis=0) / dt[:, None]
    speed = np.linalg.norm(v, axis=1)
    print(f"  |finite-difference velocity|: {stats(speed)}")
    print(f"  FD velocity components: "
          f"vx[{v[:,0].min():+.3f},{v[:,0].max():+.3f}] "
          f"vy[{v[:,1].min():+.3f},{v[:,1].max():+.3f}] "
          f"vz[{v[:,2].min():+.3f},{v[:,2].max():+.3f}]")
    # quantisation of the source
    for i, ax in enumerate("xyz"):
        u = np.unique(np.round(p[:, i], 6))
        d = np.diff(u)
        print(f"  p{ax}: distinct values={u.size}, smallest nonzero step="
              f"{d[d > 1e-9].min() if (d > 1e-9).any() else float('nan'):.6f}")
    np.savetxt(OUT / "uwb_pose.csv",
               np.column_stack([bt, ht, p, q, lin, ang]),
               delimiter=",", fmt="%.9f",
               header="bag_t,hdr_t,px,py,pz,qx,qy,qz,qw,lx,ly,lz,ax,ay,az", comments="")
else:
    print("  no messages")

# ---------------------------------------------------------------- IMU context
print("\n=== /aima/hal/imu/torso/state ===")
if imu["t"]:
    t = np.array(imu["t"])
    a = np.array(imu["ang"])
    acc = np.array(imu["acc"])
    print(f"  messages={len(t)} span={t[-1]-t[0]:.3f} s rate={len(t)/(t[-1]-t[0]):.2f} Hz")
    for i, ax in enumerate("xyz"):
        print(f"  |ang| {ax}: max={np.abs(a[:,i]).max():.3f} rad/s std={a[:,i].std(ddof=1):.4f}")
    print(f"  |ang| norm max={np.linalg.norm(a,axis=1).max():.3f} rad/s")
    for i, ax in enumerate("xyz"):
        print(f"  acc {ax}: mean={acc[:,i].mean():+.3f} std={acc[:,i].std(ddof=1):.3f} "
              f"min={acc[:,i].min():+.2f} max={acc[:,i].max():+.2f}")
    print("\n=== motion windows (torso |angular velocity| > 0.2 rad/s) ===")
    mag = np.linalg.norm(a, axis=1)
    hot = mag > 0.2
    if hot.any():
        idx = np.where(hot)[0]
        splits = np.split(idx, np.where(np.diff(idx) > int(5.0 / np.mean(np.diff(t))))[0] + 1)
        for s in splits:
            print(f"  {t[s[0]] - t[0]:7.3f} .. {t[s[-1]] - t[0]:7.3f} s  "
                  f"({t[s[-1]]-t[s[0]]:6.3f} s) peak |w|={mag[s].max():.2f} rad/s")
    else:
        print("  no window exceeded 0.2 rad/s: the torso barely rotated")
    print(f"  fraction of samples with |w|>0.2: {hot.mean()*100:.1f}%")
systemexit_ok = True
print("\nEXTRACT OK")
