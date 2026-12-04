"""Smoke checks for analysis/replay_controller/data.py.

Two small checks, no test framework:

1. synthetic series: zero-order hold before, at and between samples, plus
   optional command fields;
2. the prepared capture: load paths, time origin, joint names, and one held
   sample compared against the raw ``series.npz`` arrays.

Run: ``python3 analysis/replay_controller/test_data.py``
Set ``X2_REPLAY_CAPTURE`` to point at another prepared capture directory.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import data  # noqa: E402

CAPTURE = Path(
    os.environ.get("X2_REPLAY_CAPTURE", "/home/agiuser/data/20261007T062252Z_12-teacher")
)
# 2.701925671 s is the inc009_first episode start in the plan, relative to capture.t0.
EPISODE_START_S = 2.701925671


def test_sample_hold_synthetic() -> None:
    series = data.JointSeries(
        names=["a", "b"],
        t=[0.0, 1.0, 2.0],
        position=[[0.0, 1.0], [1.0, 2.0], [2.0, 3.0]],
        velocity=[[0.0, 0.0], [0.1, 0.1], [0.2, 0.2]],
        effort=[[0.0, 0.0], [0.5, 0.5], [1.0, 1.0]],
    )
    assert data.sample_joint(series, -0.5) == {}, "before the first sample must give no sample"
    assert np.allclose(data.sample_joint(series, 0.0)["position"], [0.0, 1.0])
    assert np.allclose(data.sample_joint(series, 0.5)["position"], [0.0, 1.0])
    assert np.allclose(data.sample_joint(series, 1.0)["position"], [1.0, 2.0])
    held = data.sample_joint(series, 1.999)
    assert np.allclose(held["position"], [1.0, 2.0])
    assert np.allclose(held["effort"], [0.5, 0.5])
    assert np.allclose(data.sample_joint(series, 5.0)["position"], [2.0, 3.0])
    assert "stiffness" not in held and "damping" not in held, "absent fields must be omitted"

    with_gains = data.JointSeries(
        names=["a"],
        t=[0.0, 1.0],
        position=[[0.0], [1.0]],
        velocity=[[0.0], [0.0]],
        effort=[[0.0], [0.0]],
        stiffness=[[20.0], [20.0]],
        damping=[[1.0], [1.0]],
    )
    gains = data.sample_joint(with_gains, 0.5)
    assert np.allclose(gains["stiffness"], [20.0]) and np.allclose(gains["damping"], [1.0])

    # A returned row is a copy: caller writes must not reach the recording.
    held["position"][0] = 99.0
    assert series.position[1][0] == 1.0


def test_sample_imu_hold() -> None:
    entry = {
        "t": np.array([1.0, 2.0]),
        "q": np.array([[1.0, 0.0, 0.0, 0.0], [0.5, 0.5, 0.5, 0.5]]),
        "w": np.array([[0.0, 0.0, 0.0], [0.1, 0.2, 0.3]]),
    }
    assert data.sample_imu(entry, 0.9) == {}
    assert np.allclose(data.sample_imu(entry, 1.0)["q"], [1.0, 0.0, 0.0, 0.0])
    assert np.allclose(data.sample_imu(entry, 3.0)["q"], [0.5, 0.5, 0.5, 0.5])
    assert np.allclose(data.sample_imu(entry, 1.5)["w"], [0.0, 0.0, 0.0])
    no_w = {"t": entry["t"], "q": entry["q"]}
    assert "w" not in data.sample_imu(no_w, 2.5)


def test_raw_stream_conversion() -> None:
    """The raw-bag mapping, checked on the analyzer's synthetic capture (no ROS needed)."""
    analyzer = data._import_analyzer()
    capture = analyzer.synthetic_capture()
    t0, _ = capture.time_range
    warnings: list[str] = []
    for kind, group, has_gains in (("command", "leg", True), ("state", "leg", False)):
        stream = capture.joint[(kind, group)]
        series = data._raw_series(stream, t0, warnings)
        assert series.names == stream.names
        assert abs(series.t[0] - (stream.t[0] - t0)) < 1e-12
        assert series.samples == len(stream.t)
        assert (series.stiffness is not None) == has_gains
        row = len(stream.t) // 2
        held = data.sample_joint(series, float(stream.t[row] - t0))
        assert np.allclose(held["position"], stream.fields["position"][row], atol=1e-6)
    assert warnings == [], warnings


def test_prepared_capture() -> None:
    if not (CAPTURE / "analysis" / "series.npz").is_file():
        print(f"SKIP prepared capture: {CAPTURE}/analysis/series.npz is absent")
        return
    analysis_dir = CAPTURE / "analysis"
    capture = data.load_capture(CAPTURE)
    assert capture.groups == ("leg", "waist", "arm", "head"), capture.groups
    for other in (analysis_dir, analysis_dir / "series.npz"):
        again = data.load_capture(other)
        assert again.metadata["t0_abs"] == capture.metadata["t0_abs"]
        assert again.groups == capture.groups
    assert capture.metadata["kind"] == "prepared"
    assert capture.metadata["t0_source"].startswith("summary.json capture.t0")

    expected_names = {"leg": 12, "waist": 3, "arm": 14, "head": 2}
    for group, count in expected_names.items():
        assert len(capture.states[group].names) == count, group
        assert len(capture.commands[group].names) == count, group
    assert capture.duration > 269.0 and capture.duration < 271.0, capture.duration
    assert set(capture.imu) == {"torso", "chest"}

    # Times are relative to summary capture.t0, so the leg state starts after t0.
    leg = capture.states["leg"]
    assert 0.0 < leg.t[0] < 0.03, leg.t[0]
    assert abs(leg.t[-1] - 269.7343661785126) < 1e-6

    # One held sample, compared against the raw npz arrays.
    npz = np.load(analysis_dir / "series.npz")
    t0 = capture.metadata["t0_abs"]
    ref_t = npz["state_leg_t"] - t0
    idx = int(np.searchsorted(ref_t, EPISODE_START_S, side="right")) - 1
    assert idx > 0
    sample = data.sample_joint(leg, EPISODE_START_S)
    assert np.allclose(sample["position"], npz["state_leg_position"][idx], atol=1e-6)
    assert np.allclose(sample["velocity"], npz["state_leg_velocity"][idx], atol=1e-6)
    assert np.allclose(sample["effort"], npz["state_leg_effort"][idx], atol=1e-6)
    assert sample["position"].shape == (12,)

    command = capture.commands["leg"]
    command_t0 = float(npz["command_leg_t"][0] - t0)
    assert abs(command.t[0] - command_t0) < 1e-9
    held_command = data.sample_joint(command, EPISODE_START_S)
    assert "stiffness" in held_command and "damping" in held_command
    assert np.isfinite(held_command["position"]).all()
    assert data.sample_joint(command, command_t0 - 0.001) == {}

    imu = data.sample_imu(capture.imu["torso"], EPISODE_START_S)
    assert abs(float(np.linalg.norm(imu["q"])) - 1.0) < 1e-4
    print(
        f"prepared capture: t0_abs={t0:.6f} duration={capture.duration:.3f}s "
        f"leg_state_t0={leg.t[0]:.6f}s sample@[{EPISODE_START_S}] "
        f"position0={sample['position'][0]:+.5f} "
        f"command_position0={held_command['position'][0]:+.5f}"
    )


def main() -> int:
    tests = [
        ("sample hold (synthetic)", test_sample_hold_synthetic),
        ("sample imu hold (synthetic)", test_sample_imu_hold),
        ("raw stream conversion (synthetic capture, no ROS)", test_raw_stream_conversion),
        ("prepared capture", test_prepared_capture),
    ]
    failed = 0
    for name, fn in tests:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001 - smoke script reports and continues
            failed += 1
            print(f"FAIL {name}: {type(exc).__name__}: {exc}")
        else:
            print(f"PASS {name}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
