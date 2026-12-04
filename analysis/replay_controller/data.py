"""Recorded-capture data access for the open-loop X2 replay tool.

This module owns the shared data contract of
``docs/plan/PLAN-replay-controller.md``. It reads either a prepared analysis
(``analysis/series.npz`` plus ``summary.json``) or a raw native-capture bag.

Time origin
    Every time in this module is seconds from ``summary.json``
    ``capture.t0``, which is the first bag message. The prepared series store
    absolute epoch seconds; this loader subtracts ``t0`` once, at load time.
    Individual sample times are kept, so each group has its own sample grid.

Joint groups
    Command and state series use the group keys ``leg``, ``waist``, ``arm`` and
    ``head``, present only when the capture has that group. Joint names come from
    ``summary.json`` ``joint_identity`` for prepared data. For a raw bag they
    come from the ``JointState``/``JointCommand`` names in each message.

Sampling
    ``sample_joint`` and ``sample_imu`` return the latest sample at or before the
    requested time (zero-order hold). Before the first sample they return an
    empty dict, so the caller sees a missing input instead of an inferred value.

ROS
    Prepared data needs no ROS import. A raw bag is decoded through a lazy import
    of ``analysis/native_capture/analyze_bag.py``, so that path needs a ROS 2
    Humble environment that can import ``rosbag2_py`` and the AimDK messages.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Group keys in the order the capture topics use them. A capture may hold fewer.
GROUP_ORDER = ("leg", "waist", "arm", "head")
IMU_NAMES = ("torso", "chest")
REQUIRED_FIELDS = ("position", "velocity", "effort")
OPTIONAL_FIELDS = ("stiffness", "damping")

ANALYZER_PATH = Path(__file__).resolve().parent.parent / "native_capture" / "analyze_bag.py"


@dataclass
class JointSeries:
    """One joint topic, sampled into flat arrays.

    ``names`` may be empty when the capture does not record joint names.
    ``stiffness`` and ``damping`` are command-only fields and stay ``None`` when
    the capture has no such field.
    """

    names: list[str]
    t: np.ndarray
    position: np.ndarray
    velocity: np.ndarray
    effort: np.ndarray
    stiffness: np.ndarray | None = None
    damping: np.ndarray | None = None

    def __post_init__(self) -> None:
        self.names = [str(name) for name in self.names]
        self.t = np.asarray(self.t, dtype=np.float64)
        if self.t.ndim != 1:
            raise ValueError("t must be 1-D seconds")
        for name in REQUIRED_FIELDS + OPTIONAL_FIELDS:
            values = getattr(self, name)
            if values is None:
                continue
            values = np.asarray(values, dtype=np.float32)
            if values.ndim != 2:
                raise ValueError(f"{name} must be 2-D (samples, joints)")
            if len(values) != len(self.t):
                raise ValueError(
                    f"{name} has {len(values)} rows but t has {len(self.t)} samples"
                )
            if len(values) and self.names and values.shape[1] != len(self.names):
                raise ValueError(
                    f"{name} has {values.shape[1]} columns but {len(self.names)} names"
                )
            setattr(self, name, values)

    @property
    def samples(self) -> int:
        return int(len(self.t))


@dataclass
class ReplayData:
    """One capture, ready for simulation.

    ``commands`` and ``states`` map a group key to a ``JointSeries``. ``imu``
    maps an IMU name to a dict with ``t``, ``q`` in ``[w, x, y, z]`` and ``w``
    when the capture records angular velocity. ``duration`` is seconds from the
    capture time origin to the last recorded sample.
    """

    commands: dict[str, JointSeries]
    states: dict[str, JointSeries]
    imu: dict[str, dict]
    duration: float
    metadata: dict = field(default_factory=dict)

    @property
    def groups(self) -> tuple[str, ...]:
        return tuple(g for g in GROUP_ORDER if g in self.states or g in self.commands)


def _hold_index(times: np.ndarray, t: float) -> int:
    """Index of the latest sample at or before ``t``, or -1 before the first sample."""
    return int(np.searchsorted(times, t, side="right")) - 1


def sample_joint(series: JointSeries, t: float) -> dict:
    """Held command or state values at time ``t``.

    Returns an empty dict before the first sample. After the last sample the last
    sample stays held. Optional fields are omitted when the series has no such
    field. Returned rows are copies, so a caller cannot modify the recording.
    """
    idx = _hold_index(series.t, t)
    if idx < 0:
        return {}
    out = {name: np.array(getattr(series, name)[idx], dtype=np.float64) for name in REQUIRED_FIELDS}
    for name in OPTIONAL_FIELDS:
        values = getattr(series, name)
        if values is not None:
            out[name] = np.array(values[idx], dtype=np.float64)
    return out


def sample_imu(imu_entry: dict, t: float) -> dict:
    """Held IMU orientation, and angular velocity when recorded, at time ``t``.

    Returns an empty dict before the first sample. ``q`` keeps the
    ``[w, x, y, z]`` order of the recorded message.
    """
    idx = _hold_index(np.asarray(imu_entry["t"], dtype=np.float64), t)
    if idx < 0:
        return {}
    out = {"q": np.array(imu_entry["q"][idx], dtype=np.float64)}
    w = imu_entry.get("w")
    if w is not None and len(w):
        out["w"] = np.array(w[idx], dtype=np.float64)
    return out


# ------------------------------------------------------------------- loading


def load_capture(path) -> ReplayData:
    """Load a capture directory, a prepared analysis directory, or a series.npz path.

    A directory that holds ``series.npz`` (directly or in ``analysis/``) is read
    as prepared data. Any other directory is treated as a raw bag and decoded
    through the native analyzer.
    """
    path = Path(path).expanduser()
    if path.is_file():
        if path.suffix != ".npz":
            raise ValueError(f"not a series.npz file: {path}")
        return _load_prepared(path)
    if not path.is_dir():
        raise FileNotFoundError(f"no such capture or analysis path: {path}")

    prepared = path / "series.npz"
    if not prepared.is_file():
        prepared = path / "analysis" / "series.npz"
    if prepared.is_file():
        return _load_prepared(prepared)
    return _load_bag(path)


def _read_summary(path: Path) -> dict:
    if not path.is_file():
        return {}
    with path.open() as fh:
        return json.load(fh)


def _prepared_time_origin(npz, summary: dict,
                          warnings: list[str]) -> tuple[float, float, str]:
    """Return (t0_abs, t1_abs, source) for a prepared series.npz.

    ``summary.json`` ``capture.t0`` is the first bag message and is the contract
    value. Without a summary, the earliest recorded stream sample is the origin
    and the difference is recorded as a warning.
    """
    capture = summary.get("capture") or {}
    t0 = capture.get("t0")
    t1 = capture.get("t1")
    if isinstance(t0, (int, float)) and isinstance(t1, (int, float)) and t1 > t0:
        return float(t0), float(t1), "summary.json capture.t0 (first bag message)"

    firsts, lasts = [], []
    for key in npz.files:
        if key.endswith("_t"):
            times = np.asarray(npz[key], dtype=np.float64)
            if len(times):
                firsts.append(float(times[0]))
                lasts.append(float(times[-1]))
    if not firsts:
        raise ValueError("series.npz holds no time series")
    warnings.append(
        "summary.json capture.t0 is unavailable: using the earliest series sample as time origin"
    )
    return min(firsts), max(lasts), "earliest series sample (summary.json capture.t0 missing)"


def _prepared_names(summary: dict, warnings: list[str]) -> tuple[dict[str, list[str]], str]:
    """Joint names per group from ``summary.json`` ``joint_identity``."""
    identity = summary.get("joint_identity") or {}
    names: dict[str, list[str]] = {}
    for group in GROUP_ORDER:
        entry = identity.get(group) or {}
        group_names = [str(name) for name in entry.get("names") or []]
        if group_names:
            names[group] = group_names
    if not names:
        warnings.append(
            "joint_identity is unavailable: joint names are empty, use column order from the capture"
        )
        return {}, "unavailable"
    return names, "summary.json joint_identity"


def _prepared_series(npz, kind: str, group: str, names: dict[str, list[str]],
                     warnings: list[str], t0: float) -> JointSeries | None:
    prefix = f"{kind}_{group}"
    missing = [f for f in REQUIRED_FIELDS if f"{prefix}_{f}" not in npz.files]
    if missing:
        warnings.append(f"{prefix}: missing field(s) {', '.join(missing)}: group skipped")
        return None
    series_names = list(names.get(group, []))
    optional = {}
    for name in OPTIONAL_FIELDS:
        key = f"{prefix}_{name}"
        if key in npz.files:
            optional[name] = npz[key]
    if series_names:
        width = int(np.asarray(npz[f"{prefix}_position"]).shape[1])
        if width != len(series_names):
            warnings.append(
                f"{prefix}: summary names {len(series_names)} != series width {width}: names dropped"
            )
            series_names = []
    times = np.asarray(npz[f"{prefix}_t"], dtype=np.float64)
    if not np.all(np.diff(times) >= 0):
        raise ValueError(f"{prefix}: sample times are not non-decreasing")
    return JointSeries(
        names=series_names,
        t=times - t0,
        position=npz[f"{prefix}_position"],
        velocity=npz[f"{prefix}_velocity"],
        effort=npz[f"{prefix}_effort"],
        **optional,
    )


def _load_prepared(npz_path: Path) -> ReplayData:
    """Read ``series.npz`` and its neighbouring ``summary.json`` when present."""
    warnings: list[str] = []
    summary = _read_summary(npz_path.with_name("summary.json"))
    with np.load(npz_path, allow_pickle=False) as npz:
        t0, t1, t0_source = _prepared_time_origin(npz, summary, warnings)
        names, names_source = _prepared_names(summary, warnings)
        commands: dict[str, JointSeries] = {}
        states: dict[str, JointSeries] = {}
        for kind, out in (("command", commands), ("state", states)):
            for group in GROUP_ORDER:
                if f"{kind}_{group}_t" not in npz.files:
                    continue
                series = _prepared_series(npz, kind, group, names, warnings, t0)
                if series is not None:
                    out[group] = series
        imu: dict[str, dict] = {}
        for name in IMU_NAMES:
            if f"imu_{name}_t" not in npz.files:
                continue
            entry = {
                "t": np.asarray(npz[f"imu_{name}_t"], dtype=np.float64) - t0,
                "q": np.asarray(npz[f"imu_{name}_q"], dtype=np.float32),
            }
            if f"imu_{name}_w" in npz.files:
                entry["w"] = np.asarray(npz[f"imu_{name}_w"], dtype=np.float32)
            imu[name] = entry

    imu_frames = {}
    for name, report in (summary.get("imu") or {}).items():
        frame = (report or {}).get("frame_id")
        if frame:
            imu_frames[str(name)] = str(frame)

    metadata = {
        "source": str(npz_path),
        "kind": "prepared",
        "t0_source": t0_source,
        "t0_abs": float(t0),
        "timing": "bag receive timestamps",
        "joint_names_source": names_source,
        "imu_frames": imu_frames,
        "warnings": warnings,
    }
    if not commands:
        raise ValueError(f"{npz_path}: no command series found")
    if not states:
        raise ValueError(f"{npz_path}: no state series found")
    return ReplayData(commands=commands, states=states, imu=imu, duration=float(t1 - t0),
                      metadata=metadata)


def _import_analyzer():
    """Import the native analyzer by path so the prepared path never needs ROS."""
    import importlib.util
    import sys

    if not ANALYZER_PATH.is_file():
        raise RuntimeError(f"native analyzer not found at {ANALYZER_PATH}")
    spec = importlib.util.spec_from_file_location("x2_native_analyze_bag", ANALYZER_PATH)
    module = importlib.util.module_from_spec(spec)
    # dataclasses resolves its annotations through sys.modules, so register first.
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _raw_series(stream, t0: float, warnings: list[str]) -> JointSeries:
    names = list(stream.names) if stream.names_populated else []
    if not names:
        warnings.append(f"{stream.topic}: message joint names are not populated: names left empty")
    times = np.asarray(stream.t, dtype=np.float64)
    if not np.all(np.diff(times) >= 0):
        raise ValueError(f"{stream.topic}: sample times are not non-decreasing")
    return JointSeries(
        names=names,
        t=times - t0,
        position=stream.fields["position"],
        velocity=stream.fields["velocity"],
        effort=stream.fields["effort"],
        stiffness=stream.fields.get("stiffness"),
        damping=stream.fields.get("damping"),
    )


def _load_bag(path: Path) -> ReplayData:
    """Decode a raw native-capture bag through ``analyze_bag.py``.

    ``t0`` comes from bag metadata starting_time, including messages outside the
    joint/IMU streams. Without metadata timing, use the earliest decoded sample.
    """
    analyzer = _import_analyzer()
    try:
        bag = analyzer.resolve_bag(path)
    except SystemExit as exc:
        raise ValueError(str(exc)) from None
    try:
        capture = analyzer.ingest(bag, stride=1)
    except SystemExit as exc:
        raise RuntimeError(
            "raw bag decoding needs a ROS 2 environment with rosbag2_py and the "
            f"AimDK messages; analyze_bag reported: {exc}"
        ) from None

    t0, t1 = capture.time_range
    if not (np.isfinite(t0) and np.isfinite(t1)) or t1 <= t0:
        raise RuntimeError(f"no decodable joint or IMU samples in {bag}")

    # Metadata includes the first BAG message, which may not be a joint/IMU sample.
    import re
    metadata_text = (bag / "metadata.yaml").read_text()
    start_match = re.search(r"nanoseconds_since_epoch:\s*(\d+)", metadata_text)
    duration_match = re.search(r"duration:\s*\n\s*nanoseconds:\s*(\d+)", metadata_text)
    if start_match and duration_match:
        t0 = int(start_match[1]) * 1e-9
        duration = int(duration_match[1]) * 1e-9
        t0_source = "bag metadata starting_time (first bag message)"
    else:
        duration = t1 - t0
        t0_source = "earliest decoded joint/IMU sample (bag metadata timing missing)"

    warnings = list(capture.warnings)
    commands: dict[str, JointSeries] = {}
    states: dict[str, JointSeries] = {}
    for kind, out in (("command", commands), ("state", states)):
        for group in GROUP_ORDER:
            stream = capture.joint.get((kind, group))
            if stream is not None:
                out[group] = _raw_series(stream, t0, warnings)
    imu = {}
    for name, entry in capture.imu.items():
        item = {"t": np.asarray(entry["t"], dtype=np.float64) - t0,
                "q": np.asarray(entry["q"], dtype=np.float32)}
        if len(entry["w"]):
            item["w"] = np.asarray(entry["w"], dtype=np.float32)
        imu[name] = item
    if not commands or not states:
        raise RuntimeError(
            f"{bag}: no joint command or state stream decoded; check that the AimDK "
            "messages are importable in this environment"
        )

    metadata = {
        "source": str(bag),
        "kind": "raw-bag",
        "t0_source": t0_source,
        "t0_abs": float(t0),
        "timing": "bag receive timestamps",
        "joint_names_source": "bag message joint names",
        "imu_frames": {name: str(entry.get("frame", "")) for name, entry in capture.imu.items()},
        "warnings": warnings,
    }
    return ReplayData(commands=commands, states=states, imu=imu, duration=float(duration),
                      metadata=metadata)
