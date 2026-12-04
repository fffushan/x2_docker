#!/usr/bin/env python3
"""Verify that a chest-IMU robot variant really publishes a torso IMU.

Run after `make_chest_imu_variant.sh` and a simulator run that recorded the IMU and waist
topics.  Checks:

  1. |a| is about 9.81 m/s^2, not 1.0, and linear_acceleration is not a copy of
     angular_velocity.  This alone separates a real sensor from the broken fallback.
  2. The mean accelerometer is consistent with gravity given the reported orientation:
     mean(a - R(q)^T (0,0,g)) is small.  The instantaneous value is not zero while the robot
     is moving, so only the mean is meaningful here.
  3. The chest sensor follows the waist joints.  Two forms, because the pose form is vacuous
     at the zero pose:
     a. POSE: the rotation from the torso-mount topic to the chest topic equals the waist
        rotation Rz(yaw) Ry(pitch) Rx(roll).  Vacuous if the waist is at its zero pose.
     b. RATE (the robust one): the difference of the two gyros equals J(waist) . qdot, which
        near the zero pose is (roll_rate, pitch_rate, yaw_rate).  This works while the waist
        pose is zero, as long as the waist moves.

Usage:
  uv run --with rosbags --with numpy python3 verify_chest_imu_variant.py <bag dir or db3>
"""
import glob
import sqlite3
import sys
from pathlib import Path

import numpy as np

from rosbags.typesys import Stores, get_typestore, get_types_from_msg

typestore = get_typestore(Stores.ROS2_HUMBLE)
try:
    from rosbags.serde import deserialize_cdr as _decode
except Exception:  # noqa: BLE001
    _decode = None

VENDOR_MSGS = Path("/home/agiuser/projects/x2_references/aimdk-aarch64-artifacts/extra/"
                   "x2_rl_deploy/aimdk_msgs/prebuilt_x86_64/share/aimdk_msgs/msg")
TORSO = "/aima/hal/imu/torso/state"
CHEST = "/aima/hal/imu/chest/state"
WAIST = "/aima/hal/joint/waist/state"


def register_vendor_types():
    """The HAL joint topics use vendor types the rosbags Humble store does not know."""
    if not VENDOR_MSGS.is_dir():
        print(f"WARNING: vendor message directory not found: {VENDOR_MSGS}")
        return 0
    registered = 0
    for path in sorted(VENDOR_MSGS.glob("*.msg")):
        name = f"aimdk_msgs/msg/{path.stem}"
        try:
            typestore.register(get_types_from_msg(path.read_text(), name))
            registered += 1
        except Exception:  # noqa: BLE001  (a definition whose dependencies are elsewhere)
            continue
    print(f"registered {registered} vendor message types from {VENDOR_MSGS}")
    return registered


def decode(raw, msgtype):
    return _decode(raw, msgtype, typestore) if _decode else typestore.deserialize_cdr(raw, msgtype)


def read(con, topic, limit=None):
    row = con.execute("select t.id, t.type, count(*) from topics t, messages m "
                      "where t.name=? and m.topic_id=t.id", (topic,)).fetchone()
    if row is None:
        return None, []
    sql = "select m.timestamp, m.data from messages m where m.topic_id=? order by m.timestamp"
    if limit:
        sql += f" limit {limit}"
    return row[1], [(t, decode(bytes(b), row[1])) for t, b in con.execute(sql, (row[0],))]


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def quat_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def axis_quat(axis, angle):
    v = np.zeros(3)
    v["xyz".index(axis)] = 1.0
    s = np.sin(angle / 2)
    return np.array([v[0] * s, v[1] * s, v[2] * s, np.cos(angle / 2)])


def rotate(q, v):
    """Rotate a 3-vector by an xyzw quaternion."""
    qv = np.array([q[0], q[1], q[2]])
    return v + 2 * np.cross(qv, np.cross(qv, v) + q[3] * v)


def euler_deg(q):
    x, y, z, w = q
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees([roll, pitch, yaw])


def quat_angle(qa, qb):
    return float(np.degrees(2 * np.arccos(abs(float(np.clip(np.dot(qa, qb), -1.0, 1.0))))))


register_vendor_types()
paths = glob.glob(sys.argv[1])
if not paths:
    raise SystemExit("no bag found")
db = paths[0] if paths[0].endswith(".db3") else glob.glob(f"{paths[0]}/*.db3")[0]
con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
print(f"bag: {db}")

imu = {}
for topic in (TORSO, CHEST):
    msgtype, msgs = read(con, topic)
    if not msgs:
        print(f"\n{topic}: ABSENT")
        continue
    a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]
                  for _, m in msgs])
    w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
                  for _, m in msgs])
    q = np.array([[m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w]
                  for _, m in msgs])
    t = np.array([ts for ts, _ in msgs], dtype=np.int64)
    imu[topic] = {"q": q, "a": a, "w": w, "t": t, "n": len(msgs), "msgtype": msgtype}
    rate = (len(msgs) - 1) / ((t[-1] - t[0]) * 1e-9)
    norm = np.linalg.norm(a, axis=1)
    copied = int(np.sum(np.all(np.isclose(a, w, atol=1e-6), axis=1)))
    gravity = np.array([0.0, 0.0, 9.80665])
    resid = np.array([a[i] - rotate(quat_conj(q[i] / np.linalg.norm(q[i])), gravity)
                      for i in range(0, len(msgs), max(1, len(msgs) // 400))])
    print(f"\n{topic}  ({msgtype}, {len(msgs)} msgs, {rate:.1f} Hz, "
          f"frame_id='{msgs[0][1].header.frame_id}')")
    print(f"  |a| mean {norm.mean():.4f} min {norm.min():.4f} max {norm.max():.4f}")
    print(f"  messages where a == w: {copied} of {len(msgs)}   <- all of them means the "
          f"vendor fallback, not a sensor")
    print(f"  mean(a - gravity_in_body) = {np.round(np.abs(resid.mean(axis=0)), 5).tolist()} m/s^2 "
          f"(the robot oscillates, so this is not zero instantaneously)")
    print(f"  gyro: mean {np.round(w.mean(axis=0), 5).tolist()} sd {np.round(w.std(axis=0), 5).tolist()} rad/s")

# --- the waist joints
waist = {}
msgtype, msgs = read(con, WAIST)
if msgs:
    names = [j.name for j in msgs[0][1].joints]
    pos = np.array([[j.position for j in m.joints] for _, m in msgs])
    vel = np.array([[j.velocity for j in m.joints] for _, m in msgs])
    t = np.array([ts for ts, _ in msgs], dtype=np.int64)
    waist = {"names": names, "pos": pos, "vel": vel, "t": t}
    print(f"\n{WAIST}: {len(msgs)} msgs, joints={names}")
    for i, n in enumerate(names):
        print(f"  {n:22s} pos mean {pos[:, i].mean():+.5f} span {pos[:, i].max() - pos[:, i].min():.5f} rad, "
              f"vel sd {vel[:, i].std(ddof=1):.5f} rad/s")
else:
    print(f"\n{WAIST}: could not be read")

print("\n=== check 3a: pose form (vacuous at the zero pose)")
if TORSO in imu and CHEST in imu and waist:
    qt = imu[TORSO]["q"][len(imu[TORSO]["q"]) // 2]
    qc = imu[CHEST]["q"][len(imu[CHEST]["q"]) // 2]
    qt /= np.linalg.norm(qt)
    qc /= np.linalg.norm(qc)
    iy = {n: i for i, n in enumerate(waist["names"])}
    y = waist["pos"][:, iy["waist_yaw_joint"]].mean()
    p = waist["pos"][:, iy["waist_pitch_joint"]].mean()
    r = waist["pos"][:, iy["waist_roll_joint"]].mean()
    pred = quat_mul(quat_mul(axis_quat("z", y), axis_quat("y", p)), axis_quat("x", r))
    rel = quat_mul(quat_conj(qt), np.array([-0.0, -0.0, -0.0, 1.0]))
    rel = quat_mul(quat_conj(qt), qc)
    print(f"  waist pose (yaw, pitch, roll) = ({y:+.5f}, {p:+.5f}, {r:+.5f}) rad "
          f"= {np.round(np.degrees([y, p, r]), 2).tolist()} deg")
    print(f"  measured chest relative to torso mount: euler {np.round(euler_deg(rel), 3).tolist()} deg")
    print(f"  predicted from the waist pose:         euler {np.round(euler_deg(pred), 3).tolist()} deg")
    print(f"  disagreement {quat_angle(rel, pred):.3f} deg "
          f"({'VACUOUS: the waist pose is at zero' if np.abs([y, p, r]).max() < np.radians(0.5) else 'meaningful'})")

print("\n=== check 3b: rate form, the robust one")
if TORSO in imu and CHEST in imu and waist:
    # Resample the gyros onto the waist timeline, then compare the difference with J . qdot.
    # Near the zero pose J . qdot is (roll_rate, pitch_rate, yaw_rate).
    iy = {n: i for i, n in enumerate(waist["names"])}
    tw = (waist["t"] - waist["t"][0]) * 1e-9
    dt = np.median(np.diff(tw))
    n = int(tw[-1] / dt) + 1
    grid = np.arange(n) * dt
    chan = {}
    for name, topic in (("chest", CHEST), ("torso", TORSO)):
        ti = (imu[topic]["t"] - waist["t"][0]) * 1e-9
        for ax, axis in enumerate("xyz"):
            chan[f"{name}_{axis}"] = np.interp(grid, ti, imu[topic]["w"][:, ax])
    rates = {}
    for joint, axis in (("waist_roll_joint", "x"), ("waist_pitch_joint", "y"), ("waist_yaw_joint", "z")):
        rates[axis] = np.interp(grid, tw, waist["vel"][:, iy[joint]])
    print(f"  {n} samples at {dt * 1e3:.2f} ms")
    for axis in "xyz":
        diff = chan[f"chest_{axis}"] - chan[f"torso_{axis}"]
        rat = rates[axis]
        if rat.std() < 1e-6:
            print(f"  {axis}: waist rate is static (sd {rat.std():.2e} rad/s) -> nothing to compare")
            continue
        corr = float(np.corrcoef(diff, rat)[0, 1])
        scale = float(diff @ rat / (rat @ rat)) if rat @ rat > 0 else float("nan")
        print(f"  {axis}: chest-torso gyro sd {diff.std():.5f} vs waist rate sd {rat.std():.5f} rad/s, "
              f"correlation {corr:+.3f}, ratio {scale:+.3f}")
con.close()
