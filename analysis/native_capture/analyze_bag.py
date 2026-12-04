#!/usr/bin/env python3
"""Analyze an X2 native-capture rosbag (Stage A of the hardware controller plan).

Reads a capture produced by ``x2_capture.sh`` and writes, into the capture's
``analysis/`` directory (override with ``--out``):

  report.md               human-readable findings, tables and WARN flags
  summary.json            machine-readable key results
  x2_native_profile.yaml  native damping/standing command profiles and joint order
  series.npz              full-rate float32 time series (unless --no-npz)
  csv/*.csv               decimated wide tables for quick inspection

It reports facts and flags anomalies. It deliberately does not decide pass/fail: the
operator judges, per the agreed workflow in HARDWARE_CONTROLLER_DESIGN.md.

What it answers, and why each matters:

  * joint names and order, and whether the HAL populates ``JointState.name`` — decides
    whether the controller maps by name or by fixed index (design §4.2);
  * the native damping and standing command profiles — the source for our latched
    software-stop profile and JOINT_DEFAULT gains (design §6);
  * commanded versus measured tracking error — separates "our commands arrive" from
    "the actuators track";
  * reported joint velocity versus a position derivative — validates using the HAL
    velocity directly (design §4.2);
  * torso IMU quaternion validity and its agreement with the accelerometer — validates
    deriving ``projected_gravity`` from the quaternion rather than the accelerometer,
    and detects an IMU that reports no orientation at all (design §4.1);
  * the system-mode and joint error-code timelines — context for every other number.

Environment: needs ROS 2 Humble python (``rosbag2_py``, ``rclpy``) plus the AimDK
message python package. The script finds a usable environment and re-executes itself
with it, so ``python3 analyze_bag.py <capture_dir>`` works on the robot and inside the
``x2-humble`` container. Use ``--selftest`` to exercise every analysis path on
synthetic data without ROS, a bag, or the robot.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

GROUPS = ("leg", "waist", "arm", "head")
STATE_TOPICS = {g: f"/aima/hal/joint/{g}/state" for g in GROUPS}
COMMAND_TOPICS = {g: f"/aima/hal/joint/{g}/command" for g in GROUPS}
IMU_TOPICS = {"torso": "/aima/hal/imu/torso/state", "chest": "/aima/hal/imu/chest/state"}
MARKER_TOPIC = "/x2_capture/event"
SYSSTATE_TOPIC = "/x2_capture/system_state"
MC_COMMON_TOPIC = "/aima/mc/common/state"

STATE_FIELDS = ("position", "velocity", "effort", "error_code")
COMMAND_FIELDS = ("position", "velocity", "effort", "stiffness", "damping")

# Candidate AimDK prebuilt prefixes, robot first, then the workstation/container copies.
PREBUILT_CANDIDATES = (
    "/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64",
    "/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64",
    str(Path.home() / "projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64"),
    "/home/agi/aimdk/extra/x2_rl_deploy/aimdk_msgs/prebuilt_aarch64",
)
ROS_PREFIX = "/opt/ros/humble"


# --------------------------------------------------------------------------- env


def _module_available(name: str) -> bool:
    try:
        __import__(name)
        return True
    except Exception:
        return False


def bootstrap_environment(explicit_prebuilt: str | None) -> None:
    """Re-exec with ROS + AimDK message paths when the current interpreter lacks them.

    Sourcing the ROS setup script is preferred over hand-building the variables: this robot
    installs the ROS python packages under ``local/lib/python3.10/dist-packages`` *and*
    ``lib/python3.10/site-packages``, and only the environment from ``setup.bash`` gets both.
    """
    if os.environ.get("X2_ANALYZE_ENV_READY") == "1":
        return
    if _module_available("aimdk_msgs") and _module_available("rosbag2_py"):
        return

    prebuilt = None
    for candidate in (explicit_prebuilt, os.environ.get("X2_AIMDK_PREBUILT")):
        if candidate and Path(candidate).is_dir():
            prebuilt = candidate
            break
    if prebuilt is None:
        for candidate in PREBUILT_CANDIDATES:
            if Path(candidate).is_dir():
                prebuilt = candidate
                break

    import shlex

    script = shlex.quote(os.path.abspath(__file__))
    arg_line = " ".join(shlex.quote(a) for a in sys.argv[1:])
    env = dict(os.environ)
    env["X2_ANALYZE_ENV_READY"] = "1"

    setup_bash = f"{ROS_PREFIX}/setup.bash"
    if Path(setup_bash).is_file():
        # ROS's setup.bash is not nounset-safe; do not add `set -u` here.
        commands = [f"source {shlex.quote(setup_bash)}"]
        if prebuilt:
            commands += [
                f'export AMENT_PREFIX_PATH="{prebuilt}:${{AMENT_PREFIX_PATH:-}}"',
                f'export LD_LIBRARY_PATH="{prebuilt}/lib:${{LD_LIBRARY_PATH:-}}"',
                f'export PYTHONPATH="{prebuilt}/local/lib/python3.10/dist-packages:${{PYTHONPATH:-}}"',
            ]
        commands.append(f"exec {shlex.quote(sys.executable)} {script} {arg_line}")
        note = f"aimdk prebuilt: {prebuilt}" if prebuilt else "aimdk prebuilt: not found"
        print(f"[analyze] re-executing via ROS setup ({note})", file=sys.stderr)
        os.execve("/bin/bash", ["/bin/bash", "-c", " && ".join(commands)], env)

    # Fallback: no ROS setup script (unusual). Build the paths by hand, covering both python
    # layouts, so this still works somewhere ROS is installed differently.
    for rel in ("local/lib/python3.10/dist-packages", "lib/python3.10/site-packages"):
        candidate = f"{ROS_PREFIX}/{rel}"
        if Path(candidate).is_dir():
            env["PYTHONPATH"] = f"{candidate}:{env.get('PYTHONPATH', '')}".rstrip(":")
    env["AMENT_PREFIX_PATH"] = f"{ROS_PREFIX}:{env.get('AMENT_PREFIX_PATH', '')}".rstrip(":")
    env["LD_LIBRARY_PATH"] = f"{ROS_PREFIX}/lib:{env.get('LD_LIBRARY_PATH', '')}".rstrip(":")
    if prebuilt:
        env["AMENT_PREFIX_PATH"] = f"{prebuilt}:{env['AMENT_PREFIX_PATH']}"
        env["LD_LIBRARY_PATH"] = f"{prebuilt}/lib:{env['LD_LIBRARY_PATH']}"
        env["PYTHONPATH"] = (
            f"{prebuilt}/local/lib/python3.10/dist-packages:{env.get('PYTHONPATH', '')}"
        ).rstrip(":")
    note = f"aimdk prebuilt: {prebuilt}" if prebuilt else "aimdk prebuilt: not found (AimDK topics will be skipped)"
    print(f"[analyze] re-executing with ROS/AimDK environment ({note})", file=sys.stderr)
    os.execve(sys.executable, [sys.executable, os.path.abspath(__file__), *sys.argv[1:]], env)


# ------------------------------------------------------------------ ingest types


@dataclass
class JointStream:
    """One joint-state or joint-command topic, sampled into flat arrays."""

    topic: str
    group: str
    kind: str  # "state" | "command"
    t: np.ndarray
    stamp: np.ndarray
    names: list[str]
    fields: dict[str, np.ndarray]

    @property
    def names_populated(self) -> bool:
        return bool(self.names) and all(n.strip() for n in self.names)

    def window(self, t0: float, t1: float) -> np.ndarray:
        return (self.t >= t0) & (self.t <= t1)


@dataclass
class CaptureData:
    path: Path
    storage_id: str
    manifest: dict = field(default_factory=dict)
    joint: dict[tuple[str, str], JointStream] = field(default_factory=dict)
    imu: dict[str, dict] = field(default_factory=dict)
    markers: list[tuple[float, str]] = field(default_factory=list)
    system_state: list[tuple[float, dict]] = field(default_factory=list)
    mc_common: list[tuple[float, dict]] = field(default_factory=list)
    topic_counts: dict[str, int] = field(default_factory=dict)
    topic_types: dict[str, str] = field(default_factory=dict)
    # Per-topic receive timestamps for every decoded message, so the inventory can report rates
    # and gaps for IMU and mode topics as well as joints.
    topic_times: dict[str, list[float]] = field(default_factory=dict)
    undecoded: dict[str, str] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def stream(self, kind: str, group: str) -> JointStream | None:
        return self.joint.get((kind, group))

    @property
    def time_range(self) -> tuple[float, float]:
        starts, ends = [], []
        for s in self.joint.values():
            if len(s.t):
                starts.append(float(s.t[0]))
                ends.append(float(s.t[-1]))
        for arrays in self.imu.values():
            if len(arrays["t"]):
                starts.append(float(arrays["t"][0]))
                ends.append(float(arrays["t"][-1]))
        if not starts:
            return (0.0, 0.0)
        return (min(starts), max(ends))


def resolve_bag(path: Path) -> Path:
    """Accept either a capture directory (containing bag/) or a bag directory."""
    if (path / "metadata.yaml").is_file():
        return path
    nested = path / "bag"
    if (nested / "metadata.yaml").is_file():
        return nested
    raise SystemExit(f"error: no rosbag2 metadata.yaml under {path}")


def _storage_id(bag: Path) -> str:
    try:
        text = (bag / "metadata.yaml").read_text()
    except OSError:
        return "sqlite3"
    match = re.search(r"storage_identifier:\s*(\S+)", text)
    return match.group(1) if match else "sqlite3"


def _resolve_type(type_string: str, cache: dict) -> object | None:
    """Map 'pkg/msg/Type' to the python class, or None when unavailable."""
    if type_string in cache:
        return cache[type_string]
    cls = None
    try:
        parts = type_string.split("/")
        if len(parts) == 3:
            module = __import__(f"{parts[0]}.{parts[1]}", fromlist=[parts[2]])
            cls = getattr(module, parts[2], None)
    except Exception:
        cls = None
    cache[type_string] = cls
    return cls


def _stamp_seconds(msg) -> float:
    header = getattr(msg, "header", None)
    if header is None or not hasattr(header, "stamp"):
        return float("nan")
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def ingest(bag: Path, stride: int) -> CaptureData:
    """Read the bag into memory, decoding only the topics this analysis understands."""
    try:
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    except Exception as exc:
        raise SystemExit(
            f"error: rosbag2_py is unavailable ({exc}).\n"
            "  Source ROS 2 Humble first (source /opt/ros/humble/setup.bash) or run this inside\n"
            "  the x2-humble container."
        ) from exc

    data = CaptureData(path=bag, storage_id=_storage_id(bag))
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id=data.storage_id),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )

    try:
        from rclpy.serialization import deserialize_message
    except Exception as exc:  # pragma: no cover - environment failure
        raise SystemExit(f"error: rclpy.serialization unavailable: {exc}") from exc

    type_cache: dict = {}
    # Accumulators: lists of small arrays, concatenated once at the end.
    joint_acc: dict[tuple[str, str], dict] = {}
    imu_acc: dict[str, dict] = {}
    counts: dict[str, int] = {}

    def acc_for(key: tuple[str, str], topic: str, group: str, kind: str) -> dict:
        if key not in joint_acc:
            joint_acc[key] = {
                "topic": topic,
                "group": group,
                "kind": kind,
                "t": [],
                "stamp": [],
                "names": [],
                "joint_count": None,
                "fields": {f: [] for f in (STATE_FIELDS if kind == "state" else COMMAND_FIELDS)},
            }
        return joint_acc[key]

    def imu_for(name: str) -> dict:
        if name not in imu_acc:
            imu_acc[name] = {"t": [], "stamp": [], "q": [], "w": [], "a": [], "frame": ""}
        return imu_acc[name]

    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t = t_ns * 1e-9
        counts[topic] = counts.get(topic, 0) + 1
        if counts[topic] % stride != 0:
            continue
        data.topic_times.setdefault(topic, []).append(t)

        group_of = None
        kind_of = None
        for g in GROUPS:
            if topic == STATE_TOPICS[g]:
                group_of, kind_of = g, "state"
            elif topic == COMMAND_TOPICS[g]:
                group_of, kind_of = g, "command"
        imu_of = next((n for n, tp in IMU_TOPICS.items() if tp == topic), None)

        if topic == MARKER_TOPIC:
            if _module_available("std_msgs"):
                from std_msgs.msg import String

                try:
                    msg = deserialize_message(raw, String)
                    data.markers.append((t, msg.data))
                except Exception as exc:
                    data.warnings.append(f"marker decode failed at t={t:.3f}: {exc}")
            continue

        if topic in (SYSSTATE_TOPIC, MC_COMMON_TOPIC):
            if not _module_available("std_msgs") and topic == SYSSTATE_TOPIC:
                continue
            if topic == SYSSTATE_TOPIC:
                from std_msgs.msg import String

                try:
                    msg = deserialize_message(raw, String)
                    data.system_state.append((t, json.loads(msg.data)))
                except Exception as exc:
                    data.warnings.append(f"system_state decode failed at t={t:.3f}: {exc}")
            else:
                cls = _resolve_type("aimdk_msgs/msg/McCommonState", type_cache)
                if cls is None:
                    data.undecoded[topic] = "aimdk_msgs/msg/McCommonState"
                    continue
                try:
                    data.mc_common.append((t, _dump_message(deserialize_message(raw, cls), type_cache)))
                except Exception as exc:
                    data.warnings.append(f"mc/common/state decode failed at t={t:.3f}: {exc}")
            continue

        if group_of is None and imu_of is None:
            continue

        if imu_of is not None:
            if not _module_available("sensor_msgs"):
                continue
            from sensor_msgs.msg import Imu

            try:
                msg = deserialize_message(raw, Imu)
            except Exception as exc:
                data.warnings.append(f"imu {imu_of} decode failed at t={t:.3f}: {exc}")
                continue
            entry = imu_for(imu_of)
            entry["t"].append(t)
            entry["stamp"].append(_stamp_seconds(msg))
            entry["q"].append([msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z])
            entry["w"].append(
                [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
            )
            entry["a"].append(
                [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
            )
            entry["frame"] = msg.header.frame_id if hasattr(msg, "header") else ""
            entry["orientation_valid"] = getattr(msg, "orientation_covariance", [0.0])[0] >= 0.0
            continue

        type_string = f"aimdk_msgs/msg/{'JointStateArray' if kind_of == 'state' else 'JointCommandArray'}"
        cls = _resolve_type(type_string, type_cache)
        if cls is None:
            data.undecoded[topic] = type_string
            continue
        try:
            msg = deserialize_message(raw, cls)
        except Exception as exc:
            data.warnings.append(f"{topic} decode failed at t={t:.3f}: {exc}")
            continue

        entry = acc_for((kind_of, group_of), topic, group_of, kind_of)
        joint_count = len(msg.joints)
        # A group whose array length changes mid-capture would make every field array ragged;
        # report it and skip that message instead of failing the whole analysis.
        if entry["joint_count"] is None:
            entry["joint_count"] = joint_count
        elif joint_count != entry["joint_count"]:
            data.warnings.append(
                f"{topic}: joint count changed from {entry['joint_count']} to {joint_count} "
                f"at t={t:.3f}s; message skipped"
            )
            continue
        entry["t"].append(t)
        entry["stamp"].append(_stamp_seconds(msg))
        entry["names"] = [j.name for j in msg.joints]
        if kind_of == "state":
            entry["fields"]["position"].append([j.position for j in msg.joints])
            entry["fields"]["velocity"].append([j.velocity for j in msg.joints])
            entry["fields"]["effort"].append([j.effort for j in msg.joints])
            entry["fields"]["error_code"].append([j.error_code for j in msg.joints])
        else:
            entry["fields"]["position"].append([j.position for j in msg.joints])
            entry["fields"]["velocity"].append([j.velocity for j in msg.joints])
            entry["fields"]["effort"].append([j.effort for j in msg.joints])
            entry["fields"]["stiffness"].append([j.stiffness for j in msg.joints])
            entry["fields"]["damping"].append([j.damping for j in msg.joints])

    data.topic_counts = counts
    for key, entry in joint_acc.items():
        fields = {}
        for name, values in entry["fields"].items():
            fields[name] = np.asarray(values, dtype=np.float64) if values else np.zeros((0, 0))
        data.joint[key] = JointStream(
            topic=entry["topic"],
            group=entry["group"],
            kind=entry["kind"],
            t=np.asarray(entry["t"], dtype=np.float64),
            stamp=np.asarray(entry["stamp"], dtype=np.float64),
            names=list(entry["names"]),
            fields=fields,
        )
    for name, entry in imu_acc.items():
        data.imu[name] = {
            "t": np.asarray(entry["t"], dtype=np.float64),
            "stamp": np.asarray(entry["stamp"], dtype=np.float64),
            "q": np.asarray(entry["q"], dtype=np.float64).reshape(-1, 4),
            "w": np.asarray(entry["w"], dtype=np.float64).reshape(-1, 3),
            "a": np.asarray(entry["a"], dtype=np.float64).reshape(-1, 3),
            "frame": entry.get("frame", ""),
            "orientation_valid": bool(entry.get("orientation_valid", True)),
        }
    return data


def _dump_message(msg, type_cache: dict) -> dict:
    try:
        from rosidl_runtime_py.convert import message_to_ordereddict

        return _jsonable(message_to_ordereddict(msg))
    except Exception as exc:
        return {"<dump failed>": f"{type(exc).__name__}: {exc}"}


def _jsonable(value):
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    if isinstance(value, (bytes, bytearray)):
        return f"<{len(value)} bytes>"
    return str(value)


# ------------------------------------------------------------------- statistics


def time_stats(t: np.ndarray, gap_rank: int = 3) -> dict:
    if len(t) < 2:
        return {"samples": int(len(t)), "duration_s": 0.0, "rate_hz": None, "jitter_ms": None,
                "max_gap_ms": None, "gaps": 0, "top_gaps": []}
    dt = np.diff(t)
    dt = dt[dt > 0]
    if len(dt) == 0:
        return {"samples": int(len(t)), "duration_s": 0.0, "rate_hz": None, "jitter_ms": None,
                "max_gap_ms": None, "gaps": 0, "top_gaps": []}
    median = float(np.median(dt))
    # A "gap" must be clearly beyond normal jitter; a 3x-median rule alone flags thousands of
    # ordinary samples on a 500 Hz topic whose receive times jitter by a couple of ms.
    gap_threshold = max(10e-3, 3.0 * median)
    order = np.argsort(dt)[::-1][:gap_rank]
    top_gaps = [
        {
            "at_s": round(float(t[i + 1] - t[0]), 3),
            "gap_ms": round(float(dt[i] * 1e3), 1),
            "missed_est": int(round(float(dt[i] / median) - 1)) if median > 0 else 0,
        }
        for i in order
        if dt[i] > gap_threshold
    ]
    return {
        "samples": int(len(t)),
        "duration_s": float(t[-1] - t[0]),
        "rate_hz": 1.0 / median if median > 0 else None,
        "jitter_ms": float(np.std(dt) * 1e3),
        "max_gap_ms": float(np.max(dt) * 1e3),
        "gaps": int(np.sum(dt > gap_threshold)),
        "top_gaps": top_gaps,
    }


def series_stats(x: np.ndarray) -> dict:
    if x.size == 0:
        return {"n": 0}
    return {
        "n": int(x.size),
        "mean": float(np.mean(x)),
        "std": float(np.std(x)),
        "min": float(np.min(x)),
        "max": float(np.max(x)),
        "p05": float(np.percentile(x, 5)),
        "p50": float(np.percentile(x, 50)),
        "p95": float(np.percentile(x, 95)),
    }


def segments_from_markers(markers: list[tuple[float, str]], t0: float, t1: float) -> list[dict]:
    """Split the capture at marker timestamps; the label of a segment is its start marker."""
    ordered = sorted((t, text) for t, text in markers if t0 <= t <= t1)
    out = []
    if not ordered:
        return [{"label": "unmarked (whole capture)", "t0": t0, "t1": t1, "marked": False}]
    if ordered[0][0] > t0:
        out.append({"label": "start (before first marker)", "t0": t0, "t1": ordered[0][0], "marked": False})
    for i, (t, text) in enumerate(ordered):
        end = ordered[i + 1][0] if i + 1 < len(ordered) else t1
        out.append({"label": text, "t0": t, "t1": end, "marked": True})
    return out


def segments_from_mode_timeline(timeline: dict, t0: float, t1: float) -> list[dict]:
    """Segments derived from the recorded mode timeline, for windows no marker covers.

    The poller republishes `GetMcAction` at 1 Hz, and that transition list survives even when a
    marker is dropped (a publisher loses its first message to the discovery race), so this makes
    marker coverage a convenience rather than a requirement.
    """
    if not isinstance(timeline, dict):
        return []
    entries = None
    for key in ("mc_action.info.action_desc", "action_desc"):
        if timeline.get(key):
            entries = timeline[key]
            break
    if not entries:
        return []

    ordered = sorted((t, str(v)) for t, v in entries if v and t0 <= t <= t1)
    if not ordered:
        return []
    out: list[dict] = []
    if ordered[0][0] > t0:
        out.append({"label": "before first mode entry", "t0": t0, "t1": ordered[0][0],
                    "marked": False})
    for i, (t, text) in enumerate(ordered):
        end = ordered[i + 1][0] if i + 1 < len(ordered) else t1
        out.append({"label": f"mode:{text}", "t0": t, "t1": end, "marked": False,
                    "from_mode_timeline": True})
    return out


def segment_stats(stream: JointStream, t0: float, t1: float) -> dict:
    """Per-joint statistics of every command/state field inside one time window."""
    mask = stream.window(t0, t1)
    if not mask.any():
        return {"samples": 0}
    result: dict = {"samples": int(mask.sum()), "fields": {}}
    for name, values in stream.fields.items():
        if mask.sum() == 0 or values.shape[1] == 0:
            continue
        windowed = values[mask]
        result["fields"][name] = {
            "per_joint_median": [float(v) for v in np.median(windowed, axis=0)],
            "per_joint_std": [float(v) for v in np.std(windowed, axis=0)],
            "per_joint_min": [float(v) for v in np.min(windowed, axis=0)],
            "per_joint_max": [float(v) for v in np.max(windowed, axis=0)],
        }
    return result


def tracking_error(command: JointStream, state: JointStream, t0: float, t1: float) -> dict | None:
    """Commanded minus measured joint position, command interpolated onto state times."""
    if command.t.size == 0 or state.t.size == 0:
        return None
    if command.fields["position"].shape[1] != state.fields["position"].shape[1]:
        return None
    mask = (state.t >= t0) & (state.t <= t1)
    if mask.sum() < 2:
        return None
    t_state = state.t[mask]
    cmd_pos = command.fields["position"]
    meas_pos = state.fields["position"][mask]
    per_joint = []
    for j in range(cmd_pos.shape[1]):
        interp = np.interp(t_state, command.t, cmd_pos[:, j])
        err = interp - meas_pos[:, j]
        per_joint.append(
            {
                "mean": float(np.mean(err)),
                "std": float(np.std(err)),
                "max_abs": float(np.max(np.abs(err))),
                "p95_abs": float(np.percentile(np.abs(err), 95)),
            }
        )
    return {"samples": int(mask.sum()), "per_joint": per_joint}


def velocity_check(state: JointStream) -> dict | None:
    """Compare HAL-reported joint velocity against a position derivative."""
    if state.t.size < 3:
        return None
    t = state.t
    keep = np.concatenate(([True], np.diff(t) > 0))
    t, pos, vel = t[keep], state.fields["position"][keep], state.fields["velocity"][keep]
    if t.size < 3:
        return None
    per_joint = []
    for j in range(pos.shape[1]):
        derived = np.gradient(pos[:, j], t)
        reported = vel[:, j]
        if np.std(derived) < 1e-9 and np.std(reported) < 1e-9:
            per_joint.append({"corr": None, "slope": None, "residual_std": None, "best_lag_ms": None})
            continue
        corr = None
        slope = None
        if np.std(derived) > 1e-9 and np.std(reported) > 1e-9:
            # corrcoef warns (and divides by zero) on a constant channel, e.g. an idle joint.
            corr = float(np.corrcoef(derived, reported)[0, 1])
            slope = float(np.polyfit(derived, reported, 1)[0])
        residual = reported - (slope or 0.0) * derived
        # Small lag search on the derived signal.
        best = (None, -2.0)
        max_lag = 10
        for lag in range(-max_lag, max_lag + 1):
            if lag < 0:
                a, b = derived[:lag], reported[-lag:]
            elif lag > 0:
                a, b = derived[lag:], reported[:-lag]
            else:
                a, b = derived, reported
            if a.size < 10 or np.std(a) == 0 or np.std(b) == 0:
                continue
            c = float(np.corrcoef(a, b)[0, 1])
            if c > best[1]:
                best = (lag, c)
        dt = float(np.median(np.diff(t)))
        per_joint.append(
            {
                "corr": corr,
                "slope": slope,
                "residual_std": float(np.std(residual)),
                "best_lag_ms": None if best[0] is None else float(best[0] * dt * 1e3),
            }
        )
    return {"per_joint": per_joint}


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """(w,x,y,z) -> rotation matrix; normalizes first."""
    q = np.asarray(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm <= 1e-12:
        return np.eye(3)
    w, x, y, z = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def imu_analysis(imu: dict, gravity: float = 9.80665) -> dict:
    """Quaternion validity, and agreement between quaternion gravity and accelerometer."""
    q, a, w = imu["q"], imu["a"], imu["w"]
    if q.size == 0:
        return {"samples": 0}
    norms = np.linalg.norm(q, axis=1)
    # mjlab projected_gravity = R^T [0, 0, -1]; an accelerometer at rest measures
    # specific force, i.e. -that direction (up in the body frame).
    proj = np.einsum("nij,j->ni", np.transpose(np.array([quat_to_matrix(row) for row in q]), (0, 2, 1)), np.array([0.0, 0.0, -1.0]))
    a_norm = np.linalg.norm(a, axis=1)
    static = (np.abs(a_norm - gravity) < 0.3) & (np.linalg.norm(w, axis=1) < 0.2)
    angles = []
    for i in np.nonzero(static)[0]:
        if a_norm[i] <= 1e-9:
            continue
        up_measured = -a[i] / a_norm[i]
        cos = float(np.clip(np.dot(up_measured, proj[i]), -1.0, 1.0))
        angles.append(math.degrees(math.acos(cos)))
    tilt = np.degrees(np.arccos(np.clip(-proj[:, 2], -1.0, 1.0)))
    return {
        "samples": int(q.shape[0]),
        "frame_id": imu.get("frame", ""),
        "orientation_field_valid": bool(imu.get("orientation_valid", True)),
        "quat_norm_mean": float(np.mean(norms)),
        "quat_norm_max_dev": float(np.max(np.abs(norms - 1.0))),
        "static_samples": int(static.sum()),
        "gravity_agreement_deg": series_stats(np.asarray(angles)) if angles else None,
        "tilt_from_upright_deg": series_stats(tilt),
        "angular_velocity_rms": [float(v) for v in np.sqrt(np.mean(w**2, axis=0))],
    }


def mode_entries(dumped: dict) -> dict:
    """Collect leaf values whose key looks mode-related, keyed by dotted path."""
    hints = ("state", "status", "action", "mode")
    out: dict = {}

    def walk(node, prefix=""):
        for key, value in node.items():
            path = f"{prefix}{key}"
            if isinstance(value, dict):
                walk(value, f"{path}.")
            elif any(h in key.lower() for h in hints):
                out[path] = value

    if isinstance(dumped, dict):
        walk(dumped)
    return out


def mode_timeline(entries: list[tuple[float, dict]], limit: int = 40) -> dict:
    """Transition list for the first few mode-like fields seen in a dumped message."""
    transitions: dict[str, list] = {}
    for t, dumped in entries:
        for path, value in mode_entries(dumped).items():
            bucket = transitions.setdefault(path, [])
            if not bucket or bucket[-1][1] != value:
                bucket.append([round(t, 3), value])
    trimmed = {k: v[:limit] for k, v in transitions.items() if v}
    return trimmed


# ----------------------------------------------------------------------- output


def fmt(value, digits: int = 4) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        if math.isnan(value):
            return "-"
        if abs(value) >= 1e4 or (0 < abs(value) < 1e-3):
            return f"{value:.3g}"
        return f"{value:.{digits}f}"
    return str(value)


def joint_names_for(stream: JointStream | None, fallback_count: int) -> list[str]:
    if stream is not None and stream.names:
        return list(stream.names)
    return [f"joint_{i}" for i in range(fallback_count)]


def build_profile(data: CaptureData, segments: list[dict], warnings: list[str],
                  extra_segments: list[dict] = ()) -> dict:
    """Native command profiles, keyed by joint name in HAL group order.

    A profile is filled from every segment whose label matches one of its keys, unioning the
    windows, so hand markers (`native:damping`), automatic markers
    (`native:auto:JOINT_DEFAULT`) and mode-timeline segments (`mode:STAND_DEFAULT`) all work.
    """
    profile: dict = {
        "schema": "x2_native_profile/1",
        "source": {
            "bag": str(data.path),
            "manifest": data.manifest,
            "storage_id": data.storage_id,
        },
        "joint_groups": {},
        "native_damping_profile": {},
        "native_standing_profile": {},
        "native_joint_default_profile": {},
        "notes": [],
    }
    for group in GROUPS:
        state = data.stream("state", group)
        command = data.stream("command", group)
        names = joint_names_for(state or command, 0)
        profile["joint_groups"][group] = {
            "count": len(names),
            "names": names,
            "names_populated": bool(state.names_populated) if state else None,
        }

    candidates = list(segments) + list(extra_segments)
    for label_keys, profile_key, how_to in (
        (("damping",), "native_damping_profile", "x2_capture.sh damping"),
        (("standing", "stand_default"), "native_standing_profile", "x2_capture.sh standing"),
        (("joint_default", "joint"), "native_joint_default_profile", "x2_mode_switch.py joint"),
    ):
        picked = [s for s in candidates if any(k in s["label"].lower() for k in label_keys)]
        if not picked:
            profile["notes"].append(
                f"no segment matching {'/'.join(label_keys)}: record that native mode "
                f"(e.g. `{how_to}`) and re-analyze"
            )
            continue
        for group in GROUPS:
            command = data.stream("command", group)
            if command is None:
                continue
            mask = np.zeros(command.t.shape, dtype=bool)
            for seg in picked:
                mask |= command.window(seg["t0"], seg["t1"])
            if not mask.any():
                continue
            names = joint_names_for(command, command.fields["position"].shape[1])
            for j, name in enumerate(names):
                entry = profile[profile_key].setdefault(name, {"group": group})
                entry["samples"] = int(mask.sum())
                for fname in COMMAND_FIELDS:
                    values = command.fields[fname][mask]
                    if values.shape[1] <= j:
                        continue
                    entry[fname] = round(float(np.median(values[:, j])), 6)
                    entry[f"{fname}_std"] = round(float(np.std(values[:, j])), 6)
    if len(profile["native_damping_profile"]) == 0 and "native_damping_profile" not in warnings:
        warnings.append("native damping profile is empty: the latched-stop profile has no source data yet")
    return profile


def write_csvs(data: CaptureData, out_dir: Path, csv_hz: float) -> list[str]:
    """Write decimated wide CSVs: one row per sample, one column per joint and field."""
    (out_dir / "csv").mkdir(parents=True, exist_ok=True)
    written = []
    for (kind, group), stream in sorted(data.joint.items()):
        if stream.t.size == 0:
            continue
        median_dt = float(np.median(np.diff(stream.t))) if stream.t.size > 1 else 0.0
        step = max(1, int(round((1.0 / csv_hz) / median_dt))) if median_dt > 0 else 1
        names = joint_names_for(stream, stream.fields["position"].shape[1])
        header = ["t"] + [f"{name}.{f}" for f in stream.fields for name in names]
        path = out_dir / "csv" / f"{kind}_{group}.csv"
        with path.open("w") as fh:
            fh.write(",".join(header) + "\n")
            for i in range(0, stream.t.size, step):
                row = [f"{stream.t[i]:.6f}"]
                for fname in stream.fields:
                    values = stream.fields[fname][i]
                    row.extend(f"{v:.6f}" if np.isfinite(v) else "nan" for v in values)
                fh.write(",".join(row) + "\n")
        written.append(str(path.relative_to(out_dir)))
    return written


def write_npz(data: CaptureData, path: Path) -> None:
    """Write the full-rate series.

    Times and stamps stay float64: these are absolute epoch seconds, and float32 spacing at
    ~1.79e9 s is 128 s, which would collapse every timestamp onto three values and make offline
    timing work impossible. Signal data stays float32.
    """
    arrays = {}
    for (kind, group), stream in data.joint.items():
        arrays[f"{kind}_{group}_t"] = stream.t.astype(np.float64)
        arrays[f"{kind}_{group}_stamp"] = stream.stamp.astype(np.float64)
        for fname, values in stream.fields.items():
            arrays[f"{kind}_{group}_{fname}"] = values.astype(np.float32)
    for name, imu in data.imu.items():
        arrays[f"imu_{name}_t"] = imu["t"].astype(np.float64)
        arrays[f"imu_{name}_q"] = imu["q"].astype(np.float32)
        arrays[f"imu_{name}_w"] = imu["w"].astype(np.float32)
        arrays[f"imu_{name}_a"] = imu["a"].astype(np.float32)
    if data.markers:
        arrays["marker_t"] = np.asarray([t for t, _ in data.markers], dtype=np.float64)
        with path.with_suffix(".markers.txt").open("w") as fh:
            for t, text in data.markers:
                fh.write(f"{t:.6f}\t{text}\n")
    np.savez_compressed(path, **arrays)


# ------------------------------------------------------------------- selftest

def synthetic_capture(seed: int = 7) -> CaptureData:
    """Build a plausible capture in memory so the analysis paths can be tested."""
    rng = np.random.default_rng(seed)
    data = CaptureData(path=Path("<synthetic>"), storage_id="none")
    names = [
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
        "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
        "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
        "right_ankle_pitch_joint", "right_ankle_roll_joint",
    ]
    waist_names = ["waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"]
    n_joints = len(names)
    duration = 12.0
    for group, rate, group_names in (("leg", 1000.0, names), ("waist", 1000.0, waist_names)):
        joint_count = len(group_names)
        t = np.arange(0.0, duration, 1.0 / rate)
        pos = 0.02 * np.sin(2 * math.pi * 0.5 * t)[:, None] * np.ones((1, joint_count))
        vel = np.gradient(pos, t, axis=0)
        data.joint[("state", group)] = JointStream(
            topic=STATE_TOPICS[group],
            group=group,
            kind="state",
            t=t,
            stamp=t,
            names=list(group_names),
            fields={
                "position": pos,
                "velocity": vel,
                "effort": np.zeros_like(pos),
                "error_code": np.zeros_like(pos),
            },
        )
    for group, rate, group_names, stiffness, damping in (
        ("leg", 500.0, names, 170.785, 10.872),
        ("waist", 500.0, waist_names, 48.312, 3.076),
    ):
        joint_count = len(group_names)
        t = np.arange(0.0, duration, 1.0 / rate)
        pos = np.where(
            t[:, None] < 6.0,
            0.0,
            0.05 * np.sin(2 * math.pi * 0.3 * t)[:, None] * np.ones((1, joint_count)),
        )
        ones = np.ones((t.size, joint_count))
        data.joint[("command", group)] = JointStream(
            topic=COMMAND_TOPICS[group],
            group=group,
            kind="command",
            t=t,
            stamp=t,
            names=list(group_names),
            fields={
                "position": pos,
                "velocity": np.zeros_like(ones),
                "effort": np.zeros_like(ones),
                "stiffness": (stiffness * ones),
                "damping": (damping * ones),
            },
        )
    t = np.arange(0.0, duration, 1.0 / 500.0)
    tilt_deg = np.where(t < 6.0, 3.0, 25.0)
    tilt = np.radians(tilt_deg)
    q = np.stack(
        [
            np.cos(tilt / 2),
            np.sin(tilt / 2),
            np.zeros_like(t),
            np.zeros_like(t),
        ],
        axis=1,
    )
    proj = np.einsum(
        "nij,j->ni",
        np.transpose(np.array([quat_to_matrix(row) for row in q]), (0, 2, 1)),
        np.array([0.0, 0.0, -1.0]),
    )
    a = -proj * 9.80665 + rng.normal(0.0, 0.01, size=proj.shape)
    data.imu["torso"] = {
        "t": t,
        "stamp": t,
        "q": q,
        "w": rng.normal(0.0, 0.01, size=(t.size, 3)),
        "a": a,
        "frame": "base_link",
        "orientation_valid": True,
    }
    data.markers = [(0.1, "native:damping"), (6.0, "native:standing")]
    # A realistic poller timeline (nested exactly as `GetMcAction` dumps, so `mode_entries` finds
    # `mc_action.info.action_desc`). Covers all three profiles and exercises the mode-timeline
    # attribution path, which must work without any markers.
    data.system_state = [
        (0.5, {"system_state": {"cur_state": "Business", "curr_status": {"value": 1}},
               "mc_action": {"info": {"action_desc": "DAMPING_DEFAULT", "status": {"value": 100}}}}),
        (4.0, {"system_state": {"cur_state": "Business", "curr_status": {"value": 1}},
               "mc_action": {"info": {"action_desc": "JOINT_DEFAULT", "status": {"value": 100}}}}),
        (8.0, {"system_state": {"cur_state": "Business", "curr_status": {"value": 1}},
               "mc_action": {"info": {"action_desc": "STAND_DEFAULT", "status": {"value": 100}}}}),
    ]
    return data


def analyze(data: CaptureData, out_dir: Path, expected_rates: dict[str, float], policy_onnx: Path | None,
            write_npz_file: bool, csv_hz: float) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    warnings = list(data.warnings)
    t0, t1 = data.time_range
    segments = segments_from_markers(data.markers, t0, t1)

    # --- topic inventory (every decoded topic, including IMU and mode sources)
    inventory = []
    for topic, count in sorted(data.topic_counts.items()):
        times = np.asarray(data.topic_times.get(topic, []), dtype=np.float64)
        stats = time_stats(times) if times.size else None
        inventory.append(
            {
                "topic": topic,
                "messages": count,
                "decoded": topic not in data.undecoded,
                "rate_hz": stats["rate_hz"] if stats else None,
                "jitter_ms": stats["jitter_ms"] if stats else None,
                "max_gap_ms": stats["max_gap_ms"] if stats else None,
                "gaps": stats["gaps"] if stats else None,
                "top_gaps": stats["top_gaps"] if stats else [],
                "expected_rate_hz": expected_rates.get(topic),
            }
        )
    # A gap on every firmware topic at the same instant is a recording-side stall (rosbag2
    # creating its database, subscriptions matching, disk warm-up), not a firmware one. Our own
    # capture topics are excluded: the poller's cadence says nothing about the robot.
    fw_gap_windows = [
        (g["at_s"], g)
        for row in inventory
        if not row["topic"].startswith("/x2_capture")
        for g in row["top_gaps"]
        if g["gap_ms"] > 100.0
    ]
    if fw_gap_windows:
        starts = [t for t, _ in fw_gap_windows]
        spread = max(starts) - min(starts)
        gap_diagnosis = {
            "large_gaps": len(fw_gap_windows),
            "earliest_s": round(min(starts), 3),
            "latest_s": round(max(starts), 3),
            "spread_s": round(spread, 3),
            "coincident": bool(spread < 1.0),
            "note": (
                f"all {len(fw_gap_windows)} gaps above 100 ms land within {spread:.2f} s of each "
                "other, at the start of recording: consistent with a recording-side startup stall "
                "rather than a firmware stall"
                if spread < 1.0
                else "gaps above 100 ms are spread over time: treat as possible real publisher stalls"
            ),
        }
    else:
        gap_diagnosis = {
            "large_gaps": 0,
            "note": "no gap over 100 ms on any firmware topic",
        }
    missing = [t for t in expected_rates if t not in data.topic_counts]
    for topic in missing:
        warnings.append(f"expected topic absent from the bag: {topic}")
    for topic, type_string in data.undecoded.items():
        warnings.append(f"topic not decodable with this AimDK message package: {topic} ({type_string})")

    # --- joint identity
    joint_identity = {}
    for group in GROUPS:
        stream = data.stream("state", group) or data.stream("command", group)
        if stream is None:
            continue
        count = stream.fields["position"].shape[1] if stream.fields["position"].size else 0
        joint_identity[group] = {
            "count": count,
            "names_populated": stream.names_populated,
            "names": stream.names,
        }
        if not stream.names_populated:
            warnings.append(
                f"{group}: JointState.name is empty — the controller must map by fixed group index"
            )
    all_names = [n for info in joint_identity.values() for n in info["names"] if n]
    if len(all_names) != len(set(all_names)):
        warnings.append("duplicate joint names across groups")

    # Field-shape consistency: a ragged or single-column field silently drops joints in the
    # profile tables, so surface it instead.
    for (kind, group), stream in data.joint.items():
        counts = {name: values.shape[1] for name, values in stream.fields.items() if values.size}
        distinct = set(counts.values())
        if len(distinct) > 1:
            detail = ", ".join(f"{k}={v}" for k, v in sorted(counts.items()))
            warnings.append(f"{kind}/{group}: field shapes disagree ({detail})")
        joint_count = len(joint_identity.get(group, {}).get("names", []) or [])
        if joint_count and any(v != joint_count for v in counts.values()):
            warnings.append(
                f"{kind}/{group}: some fields carry {sorted(distinct)} columns but the group has "
                f"{joint_count} joints"
            )

    policy_check = None
    if policy_onnx is not None:
        policy_check = compare_policy_joints(policy_onnx, all_names, warnings)

    # --- per-segment command/state statistics
    segment_report = []
    for seg in segments:
        entry = {"label": seg["label"], "t0": round(seg["t0"], 3), "duration_s": round(seg["t1"] - seg["t0"], 3),
                 "groups": {}}
        for group in GROUPS:
            command = data.stream("command", group)
            state = data.stream("state", group)
            block = {}
            if command is not None:
                block["command"] = segment_stats(command, seg["t0"], seg["t1"])
                err = tracking_error(command, state, seg["t0"], seg["t1"]) if state is not None else None
                if err is not None:
                    block["tracking_error"] = err
            if state is not None:
                block["state"] = segment_stats(state, seg["t0"], seg["t1"])
            entry["groups"][group] = block
        segment_report.append(entry)

    # Publisher timing versus recorder timing. The inventory above uses bag receive timestamps,
    # which include recording overhead on a shared machine; the message header stamps are the
    # publisher's own clock. Only the robot-side (observe-only) measurement can size the sensor
    # watchdog, but the comparison shows whether the jitter belongs to the robot or the recorder.
    timing_sources = {}
    for (kind, group), stream in data.joint.items():
        if stream.t.size < 3:
            continue
        recv = time_stats(stream.t, gap_rank=1)
        entry = {
            "recv_rate_hz": recv["rate_hz"],
            "recv_jitter_ms": recv["jitter_ms"],
            "header_usable": False,
            "header_rate_hz": None,
            "header_jitter_ms": None,
        }
        stamps = stream.stamp
        if (
            stamps.size == stream.t.size
            and np.isfinite(stamps).all()
            and stamps.size > 2
            and float(stamps[-1] - stamps[0]) > 0.0
            and bool(np.all(np.diff(stamps) >= 0))
        ):
            hdr = time_stats(stamps, gap_rank=1)
            entry.update(
                header_usable=True,
                header_rate_hz=hdr["rate_hz"],
                header_jitter_ms=hdr["jitter_ms"],
            )
        timing_sources[f"{kind}_{group}"] = entry

    velocity = {}
    for group in GROUPS:
        state = data.stream("state", group)
        if state is not None:
            check = velocity_check(state)
            if check:
                velocity[group] = check

    imu_report = {name: imu_analysis(imu) for name, imu in data.imu.items()}
    for name, report in imu_report.items():
        if report.get("samples") and not report.get("orientation_field_valid", True):
            warnings.append(f"imu {name}: orientation_covariance[0] < 0 — orientation field is invalid")
        agreement = report.get("gravity_agreement_deg")
        if agreement and agreement.get("p95", 0.0) > 5.0:
            warnings.append(
                f"imu {name}: quaternion gravity disagrees with the accelerometer by "
                f"{agreement['p95']:.1f}° (p95) in quasi-static samples"
            )

    error_codes = {}
    for group in GROUPS:
        state = data.stream("state", group)
        if state is None or "error_code" not in state.fields:
            continue
        codes = state.fields["error_code"]
        if codes.size == 0:
            continue
        nonzero = np.argwhere(codes > 0)
        if nonzero.size:
            names = joint_names_for(state, codes.shape[1])
            error_codes[group] = [
                {
                    "joint": names[j] if j < len(names) else f"joint_{j}",
                    "code": int(codes[i, j]),
                    "t": round(float(state.t[i]), 3),
                }
                for i, j in nonzero[:50]
            ]

    modes = {
        "capture_system_state": mode_timeline(data.system_state),
        "mc_common_state": mode_timeline(data.mc_common),
    }
    if not data.system_state:
        warnings.append("no /x2_capture/system_state samples: mode timeline comes from mc/common/state only")

    # Windows from the recorded mode timeline, so a dropped marker cannot hide a mode. Prefer the
    # poller's own JSON (decodable everywhere) over the firmware topic (needs the full message set).
    mode_segments = segments_from_mode_timeline(modes["capture_system_state"], t0, t1)
    if not mode_segments:
        mode_segments = segments_from_mode_timeline(modes["mc_common_state"], t0, t1)
    if not mode_segments:
        warnings.append("no mode timeline: mode windows can only be attributed by markers")

    profile = build_profile(data, segments, warnings, mode_segments)

    summary = {
        "capture": {
            "path": str(data.path),
            "storage_id": data.storage_id,
            "manifest": data.manifest,
            "t0": t0,
            "t1": t1,
            "duration_s": t1 - t0,
            "markers": [{"t": round(t, 3), "label": text} for t, text in data.markers],
        },
        "inventory": inventory,
        "gap_diagnosis": gap_diagnosis,
        "missing_topics": missing,
        "joint_identity": joint_identity,
        "policy_joint_check": policy_check,
        "segments": segment_report,
        "mode_segments": [
            {"label": s["label"], "t": round(s["t0"], 3), "duration_s": round(s["t1"] - s["t0"], 3)}
            for s in mode_segments
        ],
        "timing_sources": timing_sources,
        "velocity_check": velocity,
        "imu": imu_report,
        "error_codes": error_codes,
        "modes": modes,
        "warnings": warnings,
    }

    if write_npz_file:
        write_npz(data, out_dir / "series.npz")
    summary["csv"] = write_csvs(data, out_dir, csv_hz)
    summary["profile_counts"] = {
        "damping_joints": len(profile["native_damping_profile"]),
        "standing_joints": len(profile["native_standing_profile"]),
        "joint_default_joints": len(profile["native_joint_default_profile"]),
        "notes": profile["notes"],
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, default=str))
    (out_dir / "x2_native_profile.yaml").write_text(to_yaml(profile))
    (out_dir / "report.md").write_text(render_report(summary, profile))
    return summary


def compare_policy_joints(policy_onnx: Path, hal_names: list[str], warnings: list[str]) -> dict | None:
    """Compare the HAL joint order against an exported policy's joint_names metadata."""
    try:
        import onnx
    except Exception:
        warnings.append("policy check skipped: the 'onnx' python package is not installed here")
        return None
    try:
        model = onnx.load(str(policy_onnx))
        props = {p.key: p.value for p in model.metadata_props}
        policy_names = [n for n in props.get("joint_names", "").split(",") if n]
    except Exception as exc:
        warnings.append(f"policy check failed to read {policy_onnx}: {exc}")
        return None
    if not policy_names:
        warnings.append(f"policy check: {policy_onnx} has no joint_names metadata")
        return None
    missing = [n for n in policy_names if n not in hal_names]
    extra = [n for n in hal_names if n not in policy_names]
    order_matches = [n for n in hal_names if n in policy_names] == [n for n in policy_names if n in hal_names]
    if missing:
        warnings.append(f"policy joints missing from the HAL capture: {missing}")
    if not order_matches:
        warnings.append("HAL joint order differs from the policy metadata order (mapping must be explicit)")
    return {
        "policy": str(policy_onnx),
        "policy_joint_count": len(policy_names),
        "hal_joint_count": len(hal_names),
        "missing_from_hal": missing,
        "extra_in_hal": extra,
        "order_matches": order_matches,
    }


def to_yaml(obj, indent: int = 0) -> str:
    """Minimal YAML writer (no external dependency, enough for our flat structures)."""
    pad = "  " * indent
    lines = []
    if isinstance(obj, dict):
        for key, value in obj.items():
            if isinstance(value, (dict, list)) and value:
                lines.append(f"{pad}{key}:")
                lines.append(to_yaml(value, indent + 1))
            elif isinstance(value, (dict, list)):
                lines.append(f"{pad}{key}: {{}}" if isinstance(value, dict) else f"{pad}{key}: []")
            else:
                lines.append(f"{pad}{key}: {yaml_scalar(value)}")
    elif isinstance(obj, list):
        for item in obj:
            if isinstance(item, (dict, list)):
                lines.append(f"{pad}-")
                lines.append(to_yaml(item, indent + 1))
            else:
                lines.append(f"{pad}- {yaml_scalar(item)}")
    else:
        lines.append(f"{pad}{yaml_scalar(obj)}")
    return "\n".join(lines)


def yaml_scalar(value) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return repr(value)
    text = str(value)
    if text == "" or any(c in text for c in ":#[]{}&*!|>'\"%@`,") or text.strip() != text:
        return json.dumps(text)
    return text


def render_report(summary: dict, profile: dict) -> str:
    cap = summary["capture"]
    manifest = cap.get("manifest") or {}
    out = []
    out.append("# X2 native capture analysis\n")
    out.append("Reported facts only: this tool does not decide pass/fail (see HARDWARE_CONTROLLER_DESIGN.md).\n")
    out.append("## Capture\n")
    out.append(f"- bag: `{cap['path']}` ({cap['storage_id']})")
    out.append(f"- duration: {fmt(cap['duration_s'], 2)} s")
    if manifest:
        for key in ("label", "host", "firmware", "aimdk_version", "aimdk_prebuilt", "started_at_utc", "stopped_at_utc"):
            if manifest.get(key):
                out.append(f"- {key}: {manifest[key]}")
    out.append("\n### Topic inventory\n")
    out.append("| topic | messages | rate (Hz) | expected | jitter (ms) | max gap (ms) | gaps | decoded |")
    out.append("|---|---:|---:|---:|---:|---:|---:|:--:|")
    for row in summary["inventory"]:
        out.append(
            f"| `{row['topic']}` | {row['messages']} | {fmt(row['rate_hz'], 1)} | "
            f"{fmt(row['expected_rate_hz'], 0)} | {fmt(row['jitter_ms'], 2)} | {fmt(row['max_gap_ms'], 1)} | "
            f"{row['gaps'] if row['gaps'] is not None else '-'} | {'yes' if row['decoded'] else 'no'} |"
        )

    gap = summary.get("gap_diagnosis") or {}
    if gap:
        out.append("\n**Largest gaps (bag receive times)**\n")
        out.append(f"- {gap.get('note', '')}")
        for row in summary["inventory"]:
            for g in row.get("top_gaps", []):
                if g["gap_ms"] >= 50.0:
                    out.append(
                        f"- `{row['topic']}`: {g['gap_ms']} ms at t=+{g['at_s']}s "
                        f"(≈{g['missed_est']} samples missed)"
                    )

    timing = summary.get("timing_sources") or {}
    if timing:
        out.append("\n**Publisher timing vs recorder timing**\n")
        out.append(
            "Bag receive times include recording overhead on a shared machine; header stamps are "
            "the publisher's own clock. The controller's watchdog sees receive times in *its* "
            "process, so only a robot-side observe-only run can size it — this table only shows "
            "where the jitter comes from.\n"
        )
        out.append("| stream | recv rate (Hz) | recv jitter (ms) | header rate (Hz) | header jitter (ms) |")
        out.append("|---|---:|---:|---:|---:|")
        for key, entry in sorted(timing.items()):
            out.append(
                f"| {key} | {fmt(entry['recv_rate_hz'], 1)} | {fmt(entry['recv_jitter_ms'], 2)} | "
                f"{fmt(entry['header_rate_hz'], 1)} | {fmt(entry['header_jitter_ms'], 2)} |"
            )

    out.append("\n### Joint identity\n")
    out.append("| group | joints | names populated |")
    out.append("|---|---:|:--:|")
    for group, info in summary["joint_identity"].items():
        out.append(f"| {group} | {info['count']} | {'yes' if info['names_populated'] else 'no'} |")
    policy = summary.get("policy_joint_check")
    if policy:
        out.append(
            f"\nPolicy `{policy['policy']}`: {policy['policy_joint_count']} joints, "
            f"HAL {policy['hal_joint_count']}, order matches: {'yes' if policy['order_matches'] else 'no'}, "
            f"missing from HAL: {policy['missing_from_hal'] or 'none'}"
        )

    out.append("\n### Markers and segments\n")
    if cap["markers"]:
        out.append("| t (s) | relative (s) | label |")
        out.append("|---:|---:|---|")
        for marker in cap["markers"]:
            out.append(f"| {marker['t']:.3f} | {marker['t'] - cap['t0']:+.3f} | {marker['label']} |")
    else:
        out.append("_no markers recorded_")

    out.append("\n### Native command profiles (median per joint)\n")
    for key, title in (("native_damping_profile", "damping (latched stop source)"),
                       ("native_joint_default_profile", "joint default (position-control stand)"),
                       ("native_standing_profile", "stable stand (active balance)")):
        block = profile.get(key) or {}
        out.append(f"\n**{title}**\n")
        if not block:
            out.append("_empty — record the corresponding native mode with a marker_")
            continue
        out.append("| joint | group | position | velocity | effort | stiffness | damping | samples |")
        out.append("|---|---|---:|---:|---:|---:|---:|---:|")
        for name, entry in block.items():
            out.append(
                f"| {name} | {entry.get('group', '')} | {fmt(entry.get('position'))} | "
                f"{fmt(entry.get('velocity'))} | {fmt(entry.get('effort'))} | "
                f"{fmt(entry.get('stiffness'))} | {fmt(entry.get('damping'))} | {entry.get('samples', 0)} |"
            )

    out.append("\n### Commanded versus measured position (per segment)\n")
    for seg in summary["segments"]:
        out.append(f"\n**{seg['label']}** ({seg['duration_s']} s)\n")
        rows = []
        for group, block in seg["groups"].items():
            err = block.get("tracking_error")
            if not err:
                continue
            names = summary["joint_identity"].get(group, {}).get("names") or []
            for j, stats in enumerate(err["per_joint"]):
                rows.append((group, names[j] if j < len(names) else f"joint_{j}", stats))
        if not rows:
            out.append("_no aligned command/state pairs_")
            continue
        out.append("| group | joint | mean err | std | p95 abs | max abs |")
        out.append("|---|---|---:|---:|---:|---:|")
        for group, name, stats in rows:
            out.append(
                f"| {group} | {name} | {fmt(stats['mean'])} | {fmt(stats['std'])} | "
                f"{fmt(stats['p95_abs'])} | {fmt(stats['max_abs'])} |"
            )

    out.append("\n### Reported velocity versus position derivative\n")
    out.append("| group | joint | corr | slope | residual std | best lag (ms) |")
    out.append("|---|---|---:|---:|---:|---:|")
    for group, check in summary["velocity_check"].items():
        names = summary["joint_identity"].get(group, {}).get("names") or []
        for j, stats in enumerate(check["per_joint"]):
            out.append(
                f"| {group} | {names[j] if j < len(names) else f'joint_{j}'} | {fmt(stats['corr'], 3)} | "
                f"{fmt(stats['slope'], 3)} | {fmt(stats['residual_std'], 4)} | {fmt(stats['best_lag_ms'], 1)} |"
            )

    out.append("\n### IMU\n")
    for name, report in summary["imu"].items():
        out.append(f"\n**{name}**\n")
        if not report.get("samples"):
            out.append("_no samples_")
            continue
        out.append(f"- frame_id: `{report['frame_id']}`")
        out.append(f"- orientation field valid: {report['orientation_field_valid']}")
        out.append(f"- quaternion norm: mean {fmt(report['quat_norm_mean'])}, max deviation {fmt(report['quat_norm_max_dev'])}")
        tilt = report.get("tilt_from_upright_deg") or {}
        out.append(f"- tilt from upright: mean {fmt(tilt.get('mean'), 1)}°, p95 {fmt(tilt.get('p95'), 1)}°")
        agreement = report.get("gravity_agreement_deg")
        if agreement:
            out.append(
                f"- quaternion gravity vs accelerometer ({report['static_samples']} quasi-static samples): "
                f"mean {fmt(agreement.get('mean'), 2)}°, p95 {fmt(agreement.get('p95'), 2)}°"
            )
        else:
            out.append("- gravity agreement: no quasi-static samples found")

    out.append("\n### Mode timeline\n")
    for source, timeline in summary["modes"].items():
        out.append(f"\n**{source}**\n")
        if not timeline:
            out.append("_no mode data_")
            continue
        for path, transitions in timeline.items():
            rendered = ", ".join(f"{t}: {v}" for t, v in transitions[:8])
            out.append(f"- `{path}`: {rendered}")

    out.append("\n### Joint error codes\n")
    if summary["error_codes"]:
        for group, entries in summary["error_codes"].items():
            out.append(f"- {group}: " + ", ".join(f"{e['joint']}={e['code']}@{e['t']}s" for e in entries[:10]))
    else:
        out.append("_no nonzero error codes recorded_")

    out.append("\n## WARN flags\n")
    if summary["warnings"]:
        for warning in summary["warnings"]:
            out.append(f"- {warning}")
    else:
        out.append("- none")
    out.append("")
    return "\n".join(out)


# ------------------------------------------------------------------------ main


def load_expected_rates(topics_file: Path | None) -> dict[str, float]:
    rates: dict[str, float] = {}
    if topics_file is None or not topics_file.is_file():
        return rates
    for line in topics_file.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) >= 3 and parts[2] not in ("-", ""):
            try:
                rates[parts[0]] = float(parts[2])
            except ValueError:
                pass
    return rates


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("capture", nargs="?", help="capture directory (containing bag/) or a bag directory")
    ap.add_argument("--out", help="output directory (default: <capture>/analysis)")
    ap.add_argument("--aimdk-prebuilt", help="AimDK prebuilt message package to use")
    ap.add_argument("--policy-onnx", help="exported policy to compare joint order against")
    ap.add_argument("--topics", help="topics.txt used for the expected-rate column")
    ap.add_argument("--stride", type=int, default=1, help="read every Nth message (default: every message)")
    ap.add_argument("--csv-hz", type=float, default=100.0, help="decimated CSV rate (default 100 Hz)")
    ap.add_argument("--no-npz", action="store_true", help="skip writing series.npz")
    ap.add_argument("--selftest", action="store_true", help="run the analysis paths on synthetic data and exit")
    args = ap.parse_args()

    if args.selftest:
        out_dir = Path(args.out) if args.out else Path(tempfile.mkdtemp(prefix="x2_analyze_selftest_"))
        data = synthetic_capture()
        summary = analyze(data, out_dir, {}, None, not args.no_npz, args.csv_hz)
        counts = summary["profile_counts"]
        print(f"selftest OK: {len(summary['csv'])} csv file(s), {len(summary['warnings'])} warning(s) -> {out_dir}")
        print(f"  damping profile joints:  {counts['damping_joints']}")
        print(f"  standing profile joints: {counts['standing_joints']}")
        print(f"  joint-default joints:    {counts['joint_default_joints']}")
        print(f"  segments: {[s['label'] for s in summary['segments']]}")
        print(f"  mode-timeline windows: {[s['label'] for s in summary.get('mode_segments', [])]}")
        print(f"  imu gravity agreement p95: "
              f"{summary['imu']['torso']['gravity_agreement_deg']['p95']:.2f} deg")
        print(f"  warnings: {summary['warnings']}")
        return 0

    if not args.capture:
        ap.error("a capture directory is required (or use --selftest)")

    bootstrap_environment(args.aimdk_prebuilt)

    capture_path = Path(args.capture).expanduser()
    if not capture_path.exists():
        raise SystemExit(f"error: {capture_path} does not exist")
    bag = resolve_bag(capture_path)
    out_dir = Path(args.out) if args.out else (capture_path / "analysis")

    manifest = {}
    for candidate in (capture_path / "manifest.json", bag.parent / "manifest.json"):
        if candidate.is_file():
            try:
                manifest = json.loads(candidate.read_text())
            except json.JSONDecodeError:
                manifest = {}
            break

    topics_file = Path(args.topics) if args.topics else Path(__file__).with_name("topics.txt")
    expected_rates = load_expected_rates(topics_file)

    print(f"[analyze] reading {bag}", file=sys.stderr)
    data = ingest(bag, max(1, args.stride))
    data.manifest = manifest
    if data.markers:
        print(
            f"[analyze] {len(data.markers)} marker(s), {sum(data.topic_counts.values())} messages",
            file=sys.stderr,
        )
    summary = analyze(
        data,
        out_dir,
        expected_rates,
        Path(args.policy_onnx) if args.policy_onnx else None,
        not args.no_npz,
        args.csv_hz,
    )
    print(f"[analyze] wrote {out_dir}/report.md, summary.json, x2_native_profile.yaml")
    if summary["warnings"]:
        print(f"[analyze] {len(summary['warnings'])} WARN flag(s):")
        for warning in summary["warnings"]:
            print(f"  - {warning}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
