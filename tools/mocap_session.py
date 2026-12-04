#!/usr/bin/env python3
"""Drive one multi-posture pelvis-calibration session on the robot.

The logger itself is `~/xyfff/mocap_logger/mocap_logger.py`. It records one directory per call and
overwrites an existing directory without a warning. This wrapper removes the two mistakes that cost
a session: a reused output path, and a dropped or wrong manifest row.

It also encodes the measurement plan's record list, so a run has fixed names, durations and
purposes. The analysis on the laptop reads `manifest.csv`; `plan.csv` is this wrapper's own state.

Usage
-----
    python3 mocap_session.py start --block 1
    python3 mocap_session.py next                       # record the next pending entry
    python3 mocap_session.py next --dry-run             # print the command, record nothing
    python3 mocap_session.py next --skip                # skip the next pending entry
    python3 mocap_session.py record pilot_n0            # record one named entry
    python3 mocap_session.py record repeat2_n0 --repeat # refuse a duplicate under a new name
    python3 mocap_session.py status

    python3 mocap_session.py start --block 2 --session <dir from block 1>

Requirements
------------
Source ROS and the vendor workspace in the same shell before a real record:

    source /opt/ros/humble/setup.bash
    source ~/aimdk/install/setup.bash 2>/dev/null || source ~/ws/install/setup.bash

Do not set `RMW_IMPLEMENTATION` here.  The vendor nodes run on the default middleware, so the
logger must run on the default too.  A mismatch does not raise an error: the topics still appear
and simply deliver nothing.  `robot-162` does not even install Cyclone DDS, so naming it there
aborts every ROS process.

`--dry-run` and `status` work without that environment. A real record checks for `rclpy` and
`aimdk_msgs` first and refuses if either is missing.

Ground rules, from docs/operator/RUN-MOCAP-PELVIS-SESSION.md:
- both soles flat on the one floor surface for every record, including the floor survey
- nobody touches the robot or the ball during a record
- never reuse an output directory
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import subprocess
import sys
import time
from datetime import datetime, timedelta, timezone

CST = timezone(timedelta(hours=8))
DEFAULT_ROOT = os.path.expanduser("~/mocap_log")
DEFAULT_LOGGER = os.path.expanduser("~/xyfff/mocap_logger/mocap_logger.py")

# Floor placements record for 10 s, not 8: the logger starts before the first frame arrives, so an
# 8 s record yields about 7.03 s of mocap and the 2 s trims at both ends leave 3.03 s, which sits on
# the interval gate. Ten seconds leaves about 5 s after the trim.
FLOOR_DURATION_S = 10
POSE_DURATION_S = 12

# Leg joints give the sole plane.  The waist is recorded as well so the torso IMU, whose gravity
# direction is measured in the chest frame, can be referred to the pelvis frame through the model's
# waist chain.  That gives an absolute vertical that does not depend on the marker body, which is
# what tells us which of the two feet is misaligned.
JOINT_GROUPS = "leg,waist"

PLAN_COLUMNS = ("seq", "record_id", "purpose", "repeat_id", "pose_label", "duration_s",
                "ball_location_label", "target", "status", "reject_note")
MANIFEST_COLUMNS = ("record_id", "purpose", "repeat_id", "pose_label", "ball_location_label",
                    "operator_contact_ok", "notes")
REQUIRED_FILES = ("mocap.csv", "joints.csv", "imu.csv", "status.csv", "meta.json")
LEG_JOINT_COUNT = 12

POSE_TARGETS = {
    "neutral": "both feet flat and parallel, weight even, knees slightly bent. Do not squat.",
    "pitch_fwd": "push the pelvis forward until the torso is over the toes, both heels down. "
                 "Stop if a heel lifts. Target 6-10 deg.",
    "pitch_back": "lean the pelvis back until the weight is on the heels, both toes down. "
                  "Stop if a toe lifts. Target 6-10 deg.",
    "roll_left": "shift the pelvis over the left foot, both soles flat. Stop if the right foot "
                 "unloads or slides. Target 5-8 deg.",
    "roll_right": "shift the pelvis over the right foot, both soles flat. Target 5-8 deg.",
    "pitch_mid": "a medium forward pitch, different from the pilot angles. Target 4-6 deg.",
    "roll_mid": "a medium roll, different from the pilot angles. Target 4-6 deg.",
    "pitch_roll_a": "combined forward pitch and left roll. Target 6 deg pitch, 5 deg roll.",
    "pitch_roll_b": "combined backward pitch and right roll. Target 6 deg pitch, 5 deg roll.",
}


def _utc8_stamp() -> str:
    return datetime.now(CST).strftime("%Y%m%dT%H%M%S%z")


def _short_stamp() -> str:
    return datetime.now(CST).strftime("%H%M%S")


def _plan_rows(block: int) -> list[dict]:
    rows: list[dict] = []

    def add(record_id, purpose, repeat_id, pose_label, duration, ball_label, target):
        rows.append({
            "seq": len(rows) + 1, "record_id": record_id, "purpose": purpose,
            "repeat_id": repeat_id, "pose_label": pose_label, "duration_s": duration,
            "ball_location_label": ball_label, "target": target, "status": "pending",
        })

    if block == 1:
        for index in range(1, 13):
            label = f"p{index:02d}"
            add(f"floor_fit_{index:02d}", "floor_fit", "1", "neutral", FLOOR_DURATION_S, label,
                f"ball at placement {label}, resting unsupported, hand removed, both soles flat")
        for index in range(1, 7):
            label = f"c{index:02d}"
            add(f"floor_check_{index:02d}", "floor_check", "1", "neutral", FLOOR_DURATION_S, label,
                f"reserved placement {label}, same surface, hand removed")
        add("pilot_n0", "pose_fit", "pilot", "neutral", 12, "ref",
            "neutral stance, ball left at one visible floor reference: " + POSE_TARGETS["neutral"])
        for pose in ("pitch_fwd", "pitch_back", "roll_left", "roll_right"):
            add(f"pilot_{pose}", "pose_fit", "pilot", pose, 12, "ref",
                f"{pose}: {POSE_TARGETS[pose]}")
        return rows

    if block == 2:
        for pose in ("n0", "pitch_fwd", "pitch_back", "roll_left", "roll_right"):
            label = "neutral" if pose == "n0" else pose
            add(f"repeat2_{pose}", "pose_fit", "repeat2", label, 12, "ref",
                f"second visit, {label}: {POSE_TARGETS[label]}")
        for pose in ("roll_right", "roll_left", "pitch_back", "pitch_fwd", "n0"):
            label = "neutral" if pose == "n0" else pose
            add(f"repeat3_{pose}", "pose_fit", "repeat3", label, 12, "ref",
                f"third visit in reverse order, {label}: {POSE_TARGETS[label]}")
        checks = (("neutral", "a new visit to the initial pose"),
                  ("pitch_mid", "an intermediate forward pitch"), ("roll_mid", "an intermediate roll"),
                  ("pitch_roll_a", "combined pitch and roll, first direction"),
                  ("pitch_roll_b", "combined pitch and roll, opposite direction"))
        for index, (label, note) in enumerate(checks, start=1):
            add(f"pose_check_{index:02d}", "pose_check", "check", label, 12, "ref",
                f"held out, never used in the fit: {note}. {POSE_TARGETS[label]}")
        for index in range(1, 7):
            label = f"e{index:02d}"
            add(f"floor_end_{index:02d}", "floor_end", "1", "neutral", FLOOR_DURATION_S, label,
                f"end check placement {label}, back at the initial posture")
        return rows

    raise SystemExit(f"block must be 1 or 2, got {block}")


def _read_csv(path) -> list[dict]:
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _write_csv(path, columns, rows) -> None:
    temporary = path + ".tmp"
    with open(temporary, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(columns))
        writer.writeheader()
        for row in rows:
            writer.writerow({column: row.get(column, "") for column in columns})
    os.replace(temporary, path)


def _session_path(session, root) -> str:
    if session:
        return os.path.abspath(os.path.expanduser(session))
    return os.path.join(os.path.expanduser(root), "floor6d_" + _utc8_stamp())


def _latest_session(root) -> str | None:
    """Newest session directory under ``root`` that already holds a plan."""
    root = os.path.expanduser(root)
    if not os.path.isdir(root):
        return None
    candidates = [os.path.join(root, name) for name in os.listdir(root)
                  if name.startswith("floor6d_")
                  and os.path.exists(os.path.join(root, name, "plan.csv"))]
    return max(candidates) if candidates else None


def _current_session(args) -> str:
    """The session named by --session, or the newest one under --root."""
    if getattr(args, "session", None):
        return os.path.abspath(os.path.expanduser(args.session))
    latest = _latest_session(args.root)
    if latest is None:
        raise SystemExit(f"no session under {args.root}; run 'start --block 1' first")
    return latest


def _load_plan(session) -> list[dict]:
    plan = _read_csv(os.path.join(session, "plan.csv"))
    if not plan:
        raise SystemExit(f"no plan.csv under {session}; run 'start --block 1' first")
    for row in plan:
        row["seq"] = int(row["seq"])
        row["duration_s"] = int(row["duration_s"])
    return plan


def command_start(args) -> int:
    if args.session:
        session = os.path.abspath(os.path.expanduser(args.session))
    elif args.block == 2 and _latest_session(args.root):
        session = _latest_session(args.root)
        print(f"block 2 appends to the newest session: {session}")
    else:
        session = _session_path(None, args.root)
    os.makedirs(session, exist_ok=True)
    manifest = os.path.join(session, "manifest.csv")
    if not os.path.exists(manifest):
        _write_csv(manifest, MANIFEST_COLUMNS, [])
    plan_path = os.path.join(session, "plan.csv")
    rows = _read_csv(plan_path)
    existing = {row["record_id"] for row in rows}
    added = 0
    for row in _plan_rows(args.block):
        if row["record_id"] in existing:
            continue
        row["seq"] = len(rows) + 1
        rows.append(row)
        added += 1
    _write_csv(plan_path, PLAN_COLUMNS, rows)
    print(f"session : {session}")
    print(f"block   : {args.block}, {added} records added, {len(rows)} in the plan")
    print(f"manifest: {manifest}")
    totals = sum(int(row["duration_s"]) for row in rows if row.get("status") == "pending")
    print(f"raw data still pending: {totals} s plus placement and transitions")
    return 0


def command_status(args) -> int:
    session = _current_session(args)
    plan = _load_plan(session)
    counts = {}
    for row in plan:
        counts[row.get("status", "pending")] = counts.get(row.get("status", "pending"), 0) + 1
    print(f"session: {session}")
    for row in plan:
        mark = {"done": "ok  ", "skipped": "skip", "failed": "FAIL",
                "retried": "retry", "dropped": "drop"}.get(row["status"], "    ")
        print(f"  {mark} {row['seq']:2d} {row['record_id']:20s} {row['purpose']:11s} "
              f"{row['duration_s']:2d}s  {row.get('reject_note', '')}")
    print(f"counts: {counts}")
    manifest = _read_csv(os.path.join(session, "manifest.csv"))
    print(f"manifest rows: {len(manifest)}")
    return 0


def _set_status(session, plan, target, status, note="") -> None:
    for row in plan:
        if row["record_id"] == target:
            row["status"] = status
            row["reject_note"] = note
            break
    _write_csv(os.path.join(session, "plan.csv"), PLAN_COLUMNS, plan)


def _next_pending(plan):
    for row in plan:
        if row.get("status", "pending") == "pending":
            return row
    return None


def _check_environment() -> str | None:
    missing = []
    for module in ("rclpy", "aimdk_msgs"):
        result = subprocess.run([sys.executable, "-c", f"import {module}"],
                                capture_output=True, text=True)
        if result.returncode != 0:
            missing.append(module)
    if missing:
        return ", ".join(missing)
    return None



def _gravity_vector(record_dir):
    """Unit gravity direction in the IMU frame, from the median accelerometer sample."""
    path = os.path.join(record_dir, "imu.csv")
    if not os.path.exists(path):
        return None
    ax, ay, az = [], [], []
    for row in _read_csv(path):
        try:
            ax.append(float(row["ax"])); ay.append(float(row["ay"])); az.append(float(row["az"]))
        except (KeyError, TypeError, ValueError):
            continue
    if len(ax) < 10:
        return None
    vector = [sorted(values)[len(values) // 2] for values in (ax, ay, az)]
    norm = sum(value * value for value in vector) ** 0.5
    if norm < 1e-6:
        return None
    return [value / norm for value in vector]


def _tilt_from(record_dir, reference_dir):
    """Tilt of this hold relative to a reference hold, as (t1, t2, total) in degrees.

    The accelerometer measures gravity at rest, so comparing a pose with the neutral pose gives the
    pelvis tilt without forward kinematics. The two components are rotations about the IMU x and y
    axes; the sign of a mounting offset cancels because both records use the same sensor.
    """
    current = _gravity_vector(record_dir)
    reference = _gravity_vector(reference_dir) if reference_dir else None
    if current is None or reference is None:
        return None
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(current, reference))))
    angle = math.degrees(math.acos(dot))
    if angle < 1e-6:
        return (0.0, 0.0, 0.0)
    cross = [reference[1] * current[2] - reference[2] * current[1],
             reference[2] * current[0] - reference[0] * current[2],
             reference[0] * current[1] - reference[1] * current[0]]
    scale = math.radians(angle) / math.sin(math.radians(angle))
    return (cross[0] * scale * 180.0 / math.pi, cross[1] * scale * 180.0 / math.pi, angle)


def _record_stats(record_dir) -> dict:
    mc_path = os.path.join(record_dir, "mocap.csv")
    rows = _read_csv(mc_path)
    frames = len(rows)
    robot_valid = sum(1 for row in rows if row.get("robot_valid") == "1")
    ball_valid = sum(1 for row in rows if row.get("ball_valid") == "1")
    span = 0.0
    ids = set()
    if frames:
        span = (int(rows[-1]["t_recv_ns"]) - int(rows[0]["t_recv_ns"])) * 1e-9
        ids = {row.get("frame_id") for row in rows}
    joint_rows = _read_csv(os.path.join(record_dir, "joints.csv"))
    groups = {}
    for row in joint_rows:
        key = (row.get("t_recv_ns"), row.get("seq"))
        groups.setdefault(key, set()).add(row.get("joint"))
    complete = sum(1 for names in groups.values() if len(names) >= LEG_JOINT_COUNT)
    return {
        "frames": frames, "distinct_frame_ids": len(ids), "span_s": span,
        "robot_valid": robot_valid, "ball_valid": ball_valid,
        "fraction": robot_valid / frames if frames else 0.0,
        "leg_groups": len(groups), "complete_leg_groups": complete,
    }


FLOOR_PURPOSES = ("floor_fit", "floor_check", "floor_end")
POSE_PURPOSES = ("pose_fit", "pose_check")


def _verify(record_dir, purpose="") -> tuple[bool, list[str], dict]:
    problems = []
    for name in REQUIRED_FILES:
        path = os.path.join(record_dir, name)
        if not os.path.exists(path):
            problems.append(f"missing {name}")
        elif os.path.getsize(path) == 0:
            problems.append(f"empty {name}")
    if problems:
        return False, problems, {}
    stats = _record_stats(record_dir)
    if stats["frames"] < 200:
        problems.append(f"only {stats['frames']} mocap frames")
    if stats["span_s"] < 4.0:
        problems.append(f"only {stats['span_s']:.1f} s of mocap")
    if stats["fraction"] < 0.9:
        problems.append(f"robot valid fraction {stats['fraction']:.3f}")
    if stats["complete_leg_groups"] < 100:
        problems.append(f"only {stats['complete_leg_groups']} complete leg samples")
    if purpose in FLOOR_PURPOSES:
        ball_fraction = stats["ball_valid"] / stats["frames"] if stats["frames"] else 0.0
        if ball_fraction < 0.9:
            problems.append(f"ball tracked in only {ball_fraction:.2f} of frames; "
                            "move the placement into the capture volume")
    return not problems, problems, stats


def _record_one(session, plan, row, args) -> int:
    record_id = row["record_id"]
    record_dir = os.path.join(session, record_id)
    command = [sys.executable, os.path.expanduser(args.logger),
               "--duration", str(row["duration_s"]), "--groups", JOINT_GROUPS, "--depth", "1",
               "--no-ball", "--out", record_dir]
    print(f"record  : {record_id}")
    print(f"purpose : {row['purpose']}  repeat {row['repeat_id']}  pose {row['pose_label']}  "
          f"ball {row['ball_location_label']}")
    print(f"target  : {row['target']}")
    print(f"command : {' '.join(command)}")
    if args.dry_run:
        print("dry run : nothing recorded")
        return 0
    problem = _check_environment()
    if problem:
        print(f"REFUSED : missing environment: {problem}")
        print("  source /opt/ros/humble/setup.bash")
        print("  source ~/aimdk/install/setup.bash 2>/dev/null || source ~/ws/install/setup.bash")
        print("  leave RMW_IMPLEMENTATION unset: the vendor nodes use the default middleware")
        return 2
    if os.path.exists(record_dir):
        print(f"REFUSED : output already exists: {record_dir}")
        print("  use 'next --skip' or 'record <id> --repeat' to record under a new name")
        return 2
    print("recording ...")
    result = subprocess.run(command)
    if result.returncode != 0:
        print(f"FAILED  : logger exit {result.returncode}; the directory is kept, inspect it")
        _set_status(session, plan, record_id, "failed", f"logger exit {result.returncode}")
        return result.returncode
    ok, problems, stats = _verify(record_dir, row["purpose"])
    if stats:
        print(f"  frames {stats['frames']}, {stats['span_s']:.2f} s, distinct ids "
              f"{stats['distinct_frame_ids']}, robot valid {stats['fraction']:.3f}, "
              f"ball valid {stats['ball_valid']}, complete leg samples "
              f"{stats['complete_leg_groups']}")
    if ok and row["purpose"] in POSE_PURPOSES:
        reference = os.path.join(session, "pilot_n0")
        tilt = _tilt_from(record_dir, reference) if os.path.isdir(reference) else None
        if tilt is not None:
            print(f"  tilt from pilot_n0: axis1 {tilt[0]:+5.1f} deg, axis2 {tilt[1]:+5.1f} deg "
                  f"(total {tilt[2]:.1f} deg)")
        else:
            print("  tilt from pilot_n0: unavailable (no IMU samples or no pilot_n0 record)")
    if not ok:
        # Keep the directory as evidence but do NOT add it to the manifest: the analysis treats a
        # rejected manifest record as a session-level rejection.
        _set_status(session, plan, record_id, "failed", "; ".join(problems))
        print(f"CHECK   : {'; '.join(problems)}")
        print("          the directory is kept and the entry is FAIL; no manifest row was written.")
        print(f"          re-record it with: python3 mocap_session.py record {record_id} --repeat")
        return 1
    manifest_path = os.path.join(session, "manifest.csv")
    manifest = _read_csv(manifest_path)
    manifest = [item for item in manifest if item["record_id"] != record_id]
    manifest.append({
        "record_id": record_id, "purpose": row["purpose"], "repeat_id": row["repeat_id"],
        "pose_label": row["pose_label"], "ball_location_label": row["ball_location_label"],
        "operator_contact_ok": args.contact, "notes": args.note or "",
    })
    _write_csv(manifest_path, MANIFEST_COLUMNS, manifest)
    _set_status(session, plan, record_id, "done", "")
    print(f"done    : manifest row added, {len(manifest)} rows")
    return 0


def command_next(args) -> int:
    session = _current_session(args)
    plan = _load_plan(session)
    row = _next_pending(plan)
    if row is None:
        print("no pending entry; run 'start --block 2' or 'status'")
        return 0
    if args.skip:
        _set_status(session, plan, row["record_id"], "skipped", args.note or "operator skip")
        print(f"skipped : {row['record_id']}")
        return 0
    original = row["record_id"]
    if args.repeat:
        row = dict(row)
        row["record_id"] = row["record_id"] + "_r" + _short_stamp()
        print("repeat  : recording under a new name so nothing is overwritten")
    status = _record_one(session, plan, row, args)
    if status == 0 and args.repeat:
        _set_status(session, plan, original, "retried", f"re-recorded as {row['record_id']}")
    return status


def command_drop(args) -> int:
    """Remove one record from the manifest, keeping its directory as evidence."""
    session = _current_session(args)
    plan = _load_plan(session)
    manifest_path = os.path.join(session, "manifest.csv")
    manifest = _read_csv(manifest_path)
    kept = [item for item in manifest if item["record_id"] != args.record_id]
    if len(kept) == len(manifest):
        print(f"not in the manifest: {args.record_id}")
    else:
        _write_csv(manifest_path, MANIFEST_COLUMNS, kept)
        print(f"dropped from the manifest: {args.record_id} ({len(kept)} rows remain)")
    _set_status(session, plan, args.record_id, "dropped", args.note or "operator drop")
    return 0


def command_record(args) -> int:
    session = _current_session(args)
    plan = _load_plan(session)
    row = next((item for item in plan if item["record_id"] == args.record_id), None)
    if row is None:
        raise SystemExit(f"{args.record_id} is not in the plan; check 'status'")
    original = row["record_id"]
    if args.repeat:
        row = dict(row)
        row["record_id"] = row["record_id"] + "_r" + _short_stamp()
        plan.append(dict(row, seq=len(plan) + 1, status="pending"))
        _write_csv(os.path.join(session, "plan.csv"), PLAN_COLUMNS, plan)
    status = _record_one(session, plan, row, args)
    if status == 0 and args.repeat:
        _set_status(session, plan, original, "retried", f"re-recorded as {row['record_id']}")
    return status


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session", default=None, help="session directory")
    parser.add_argument("--root", default=DEFAULT_ROOT, help="parent of a new session directory")
    parser.add_argument("--logger", default=DEFAULT_LOGGER, help="path to mocap_logger.py")
    sub = parser.add_subparsers(dest="command", required=True)

    def add_globals(target):
        # ``SUPPRESS`` keeps a value given before the subcommand instead of overwriting it
        # with the default.
        target.add_argument("--session", default=argparse.SUPPRESS, help=argparse.SUPPRESS)
        target.add_argument("--root", default=argparse.SUPPRESS, help=argparse.SUPPRESS)
        target.add_argument("--logger", default=argparse.SUPPRESS, help=argparse.SUPPRESS)

    start = sub.add_parser("start", help="create a session and its plan")
    start.add_argument("--block", type=int, choices=(1, 2), required=True)
    start.set_defaults(handler=command_start)
    add_globals(start)

    status = sub.add_parser("status", help="show plan progress")
    status.set_defaults(handler=command_status)
    add_globals(status)

    nxt = sub.add_parser("next", help="record the next pending entry")
    nxt.add_argument("--dry-run", action="store_true")
    nxt.add_argument("--skip", action="store_true")
    nxt.add_argument("--repeat", action="store_true")
    nxt.add_argument("--contact", default="yes", choices=("yes", "no", "unsure"))
    nxt.add_argument("--note", default="")
    nxt.set_defaults(handler=command_next)
    add_globals(nxt)

    drop = sub.add_parser("drop", help="remove one record from the manifest")
    drop.add_argument("record_id")
    drop.add_argument("--note", default="")
    drop.set_defaults(handler=command_drop)
    add_globals(drop)

    one = sub.add_parser("record", help="record one named entry")
    one.add_argument("record_id")
    one.add_argument("--dry-run", action="store_true")
    one.add_argument("--repeat", action="store_true")
    one.add_argument("--contact", default="yes", choices=("yes", "no", "unsure"))
    one.add_argument("--note", default="")
    one.set_defaults(handler=command_record)
    add_globals(one)

    args = parser.parse_args(argv)
    return args.handler(args)


if __name__ == "__main__":
    sys.exit(main())
