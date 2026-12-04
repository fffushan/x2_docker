#!/usr/bin/env python3
"""Convert a closed-loop simulation trace into a run CSV the Viser viewer can play.

`tools/closed_loop_replay/run_replay.py` writes `trajectories.npz`; it has no viewer.  The viewer
is `tools/replay_run.py`, and it reads a *hardware run*: `state`, `pos0..30`, `quat_w..z`, the
ball term `obs100..103` and `true_observation_width`.  This script writes those columns from the
simulation trace, so the same viewer shows simulated motion.

What is copied and what is rebuilt
----------------------------------
* `pos*`       the simulated joint positions, in the npz's own `joint_names` order.  A
               `manifest_<stamp>.json` carrying that order is written beside the CSV, because the
               viewer resolves the order from the manifest when one is present and would otherwise
               fall back to the model order.
* `quat_*`     the simulated pelvis attitude.
* `obs100..103` the simulated ball, expressed in the PELVIS frame, plus an age of 0.
               `sim_ball_pos` is a world position and the simulated pelvis is a world position
               too, so the pair is converted with `R(q)^T (p_ball - p_pelvis)` using the same
               rotation convention as the viewer.  The viewer then rebuilds the ball as
               `pelvis_anchored + R q @ ball_pelvis`, which is exact relative to the robot but
               does NOT reproduce the simulated world translation: the viewer plants the feet at
               one fixed point by design, so lateral travel is dropped in both the hardware and
               the simulation path.  For a one-second window of a standing robot this is the
               intended behaviour, and it keeps the two paths comparable.
* channel columns `tgt*/pub*/eff*/cmd_eff*/kp*/kd*` are filled when the npz carries them, so the
               viewer's interactive readout shows simulated numbers.  A missing channel is written
               as `nan`, which is what the viewer expects for "not recorded".

State and honesty
-----------------
Every row is written with `state=5` (an RL state) so the viewer's default `--state rl` keeps it,
`true_observation_width=112` because the actor observation in these traces IS 112 wide, and
`active_policy_identity="sim"` so no row can be mistaken for a hardware identity.

Usage
-----
    python3 tools/sim_npz_to_run_csv.py --npz <dir>/trajectories.npz [--out DIR] [--stamp NAME]
    python3 tools/sim_npz_to_run_csv.py --npz ... --self-check

Then:

    python3 tools/replay_run.py --run <out>/samples_<stamp>.csv --viewer viser --speed 0.25
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

BALL_TERM = ("obs100", "obs101", "obs102", "obs103")
RL_STATE = 5
OBS_WIDTH = 112
CHANNEL_SOURCES = {
    "tgt": "emitted_target",
    "pub": "applied_target",
    "eff": "applied_ctrl",
    "cmd_eff": "applied_ctrl",
}


def quat_to_matrix(w: np.ndarray, x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
    """Active rotation matrix from a wxyz quaternion, identical to the viewer's convention."""
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    out = np.empty((len(w), 3, 3))
    out[:, 0, 0] = 1 - 2 * (y * y + z * z)
    out[:, 0, 1] = 2 * (x * y - w * z)
    out[:, 0, 2] = 2 * (x * z + w * y)
    out[:, 1, 0] = 2 * (x * y + w * z)
    out[:, 1, 1] = 1 - 2 * (x * x + z * z)
    out[:, 1, 2] = 2 * (y * z - w * x)
    out[:, 2, 0] = 2 * (x * z - w * y)
    out[:, 2, 1] = 2 * (y * z + w * x)
    out[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return out


def expand_to_joints(values: np.ndarray, source_names: list[str], joint_names: list[str]) -> np.ndarray:
    """(n, k) columns named by `source_names` -> (n, len(joint_names)), `nan` where unnamed."""
    values = np.asarray(values, dtype=np.float64)
    if values.ndim != 2:
        raise SystemExit(f"channel array has shape {values.shape}, expected (n, k)")
    if values.shape[1] == len(joint_names) and list(source_names) == list(joint_names):
        return values
    out = np.full((values.shape[0], len(joint_names)), np.nan)
    for column, name in enumerate(source_names):
        if name in joint_names and column < values.shape[1]:
            out[:, joint_names.index(name)] = values[:, column]
    return out


def load_trace(npz_path: Path) -> dict:
    with np.load(npz_path, allow_pickle=False) as data:
        trace = {key: data[key] for key in data.files}
    required = ("joint_names", "sim_joint_pos", "sim_base_pos", "sim_base_quat_wxyz", "sim_ball_pos")
    missing = [key for key in required if key not in trace]
    if missing:
        raise SystemExit(f"{npz_path}: missing {missing}; found {sorted(trace)}")
    trace["joint_names"] = [str(name) for name in trace["joint_names"]]
    if "action_joint_names" in trace:
        trace["action_joint_names"] = [str(name) for name in trace["action_joint_names"]]
    return trace


def sim_ball_is_real(trace: dict) -> bool:
    """True when the simulated ball body is the ball, not a parked placeholder.

    In the default ``ball_loop: log`` the actor is fed the recorded ball term and the MuJoCo ball
    body is parked at ``[100, 0, 5]``; a converter that trusted `sim_ball_pos` there would put the
    ball a hundred metres away.
    """
    if str(trace.get("ball_loop", "")) != "sim":
        return False
    ball = np.asarray(trace["sim_ball_pos"], dtype=np.float64)
    base = np.asarray(trace["sim_base_pos"], dtype=np.float64)
    return bool(np.isfinite(ball).all() and np.linalg.norm(ball - base, axis=1).max() < 3.0)


def ball_in_pelvis(trace: dict) -> np.ndarray:
    quat = np.asarray(trace["sim_base_quat_wxyz"], dtype=np.float64)
    rot = quat_to_matrix(quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3])
    offset = np.asarray(trace["sim_ball_pos"], dtype=np.float64) - np.asarray(trace["sim_base_pos"], dtype=np.float64)
    return np.einsum("nji,nj->ni", rot, offset)


def build_rows(trace: dict) -> tuple[list[str], list[list[str]], dict]:
    joints = trace["joint_names"]
    n_joints = len(joints)
    qpos = np.asarray(trace["sim_joint_pos"], dtype=np.float64)
    if qpos.shape[1] != n_joints:
        raise SystemExit(f"sim_joint_pos has {qpos.shape[1]} columns, joint_names has {n_joints}")
    n = qpos.shape[0]
    quat = np.asarray(trace["sim_base_quat_wxyz"], dtype=np.float64)
    if quat.shape != (n, 4):
        raise SystemExit(f"sim_base_quat_wxyz has shape {quat.shape}, expected ({n}, 4)")
    if not np.isfinite(quat).all() or not np.isfinite(qpos).all():
        raise SystemExit("the trace carries non-finite joint positions or quaternions")
    ball_pelvis = ball_in_pelvis(trace)

    t_mono = np.asarray(trace.get("t_mono", np.arange(n) * 0.02), dtype=np.float64)
    t_wall = np.asarray(trace.get("t_wall", t_mono), dtype=np.float64)

    columns: list[str] = ["t_mono", "t_wall", "state", "true_observation_width", "control_tick",
                          "active_policy_identity", "inference_seq"]
    data: dict[str, np.ndarray] = {
        "t_mono": t_mono,
        "t_wall": t_wall,
        "state": np.full(n, RL_STATE, dtype=np.int64),
        "true_observation_width": np.full(n, OBS_WIDTH, dtype=np.int64),
        "control_tick": np.arange(n, dtype=np.int64),
        "active_policy_identity": np.array(["sim"] * n, dtype=object),
        "inference_seq": np.arange(n, dtype=np.int64),
    }
    for j in range(n_joints):
        columns.append(f"pos{j}")
        data[f"pos{j}"] = qpos[:, j]
    for k, key in enumerate(("quat_w", "quat_x", "quat_y", "quat_z")):
        columns.append(key)
        data[key] = quat[:, k]

    observation = trace.get("observation")
    has_observation = (observation is not None and np.asarray(observation).ndim == 2
                       and np.asarray(observation).shape[1] >= OBS_WIDTH)
    if has_observation:
        observation = np.asarray(observation, dtype=np.float64)[:, :OBS_WIDTH]
        for i in range(OBS_WIDTH):
            columns.append(f"obs{i}")
            data[f"obs{i}"] = observation[:, i]
        ball_source = "observation (the actor's own ball term)"
    else:
        for i in range(OBS_WIDTH):
            columns.append(f"obs{i}")
            data[f"obs{i}"] = np.full(n, np.nan)
        if sim_ball_is_real(trace):
            for k, key in enumerate(BALL_TERM[:3]):
                data[key] = ball_pelvis[:, k]
            ball_source = "simulated ball body, converted to the pelvis frame"
        else:
            ball_source = "none (no observation term and no simulated ball)"
        data["obs103"] = np.zeros(n)

    # Joint velocity and the raw action, so the same scorers that read a hardware run
    # (`vel*`, `act*`) can read a simulation trace without a second code path.
    if "sim_joint_vel" in trace:
        vel = np.asarray(trace["sim_joint_vel"], dtype=np.float64)
        if vel.shape[1] == n_joints:
            for j in range(n_joints):
                columns.append(f"vel{j}")
                data[f"vel{j}"] = vel[:, j]
    if "raw_action" in trace:
        act_names = trace.get("action_joint_names", joints)
        act = expand_to_joints(trace["raw_action"], act_names, joints)
        for j in range(n_joints):
            columns.append(f"act{j}")
            data[f"act{j}"] = act[:, j]

    channels_written: dict[str, str] = {}
    source_names = trace.get("action_joint_names", joints)
    for channel, source in CHANNEL_SOURCES.items():
        if source in trace:
            expanded = expand_to_joints(trace[source], source_names, joints)
            for j in range(n_joints):
                columns.append(f"{channel}{j}")
                data[f"{channel}{j}"] = expanded[:, j]
            channels_written[channel] = source
    for channel, key in (("kp", "expected_kp"), ("kd", "expected_kd")):
        if key in trace:
            values = np.asarray(trace[key], dtype=np.float64).reshape(-1)
            for j in range(n_joints):
                columns.append(f"{channel}{j}")
                data[f"{channel}{j}"] = np.full(n, float(values[j]) if j < len(values) else np.nan)
            channels_written[channel] = key

    rows: list[list[str]] = []
    for i in range(n):
        row = []
        for name in columns:
            value = data[name][i]
            if isinstance(value, str):
                row.append(value)
            elif name in ("state", "true_observation_width", "control_tick", "inference_seq"):
                row.append(str(int(value)))
            else:
                row.append("nan" if not np.isfinite(value) else f"{float(value):.9g}")
        rows.append(row)
    meta = {
        "rows": n,
        "joints": n_joints,
        "channels": channels_written,
        "ball_loop": str(trace.get("ball_loop", "")),
        "duration_s": float(t_mono[-1] - t_mono[0]) if n > 1 else 0.0,
        "span_mono": [float(t_mono[0]), float(t_mono[-1])],
        "ball_source": ball_source,
    }
    return columns, rows, meta


def write_csv(path: Path, columns: list[str], rows: list[list[str]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as stream:
        stream.write(",".join(columns) + "\n")
        for row in rows:
            stream.write(",".join(row) + "\n")


def write_manifest(path: Path, joints: list[str], meta: dict, source: Path) -> None:
    manifest = {
        "converted_from": str(source),
        "note": "synthetic run CSV for tools/replay_run.py; not a hardware record",
        "policy_contracts": [{"name": "sim", "family": "velocity", "joint_order": joints}],
        "conversion": meta,
    }
    path.write_text(json.dumps(manifest, indent=1) + "\n")


def self_check(trace: dict, csv_path: Path, meta: dict) -> int:
    """Every ball value the viewer will read must equal the trace's own ball term, to the digit.

    The invariants that matter: (1) the written ball is the trace's ball term, not a parked body,
    (2) the written joint columns are the trace's joint positions in the manifest's order, and
    (3) the quaternions are unit.  A world-frame round trip is NOT an invariant here, because in
    the default log-ball mode the simulated ball body is parked far away.
    """
    rows = csv_path.read_text().splitlines()
    header = rows[0].split(",")
    index = {name: i for i, name in enumerate(header)}
    written = np.array([[float(r.split(",")[index[f"obs{100 + k}"]]) for k in range(3)]
                        for r in rows[1:]])
    observation = trace.get("observation")
    ok = True
    if observation is not None and np.asarray(observation).shape[1] >= OBS_WIDTH:
        expected = np.asarray(observation, dtype=np.float64)[:, 100:103]
        ball_error = float(np.abs(written - expected).max())
        print(f"self-check: ball term vs the trace's observation, max |error| {ball_error:.3e}")
        ok = ok and ball_error < 1e-12
    joints = trace["joint_names"]
    qpos = np.asarray(trace["sim_joint_pos"], dtype=np.float64)
    joint_written = np.array([[float(r.split(",")[index[f"pos{j}"]]) for j in range(len(joints))]
                              for r in rows[1:]])
    joint_error = float(np.abs(joint_written - qpos).max())
    quat = np.asarray(trace["sim_base_quat_wxyz"], dtype=np.float64)
    norm_error = float(np.abs(np.linalg.norm(quat, axis=1) - 1.0).max())
    print(f"self-check: joints max |error| {joint_error:.3e} rad (manifest order: {joints[0]}, .. "
          f"{joints[-1]}); quaternion norm max |error| {norm_error:.3e}; rows {len(joint_written)}")
    print(f"self-check: ball source in this CSV: {meta['ball_source']}")
    ok = ok and joint_error < 1e-9 and norm_error < 1e-6
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--npz", required=True, type=Path, help="trajectories.npz, or the directory holding it")
    parser.add_argument("--out", type=Path, default=None, help="output directory (default: <npz dir>/view)")
    parser.add_argument("--stamp", default=None, help="samples_<stamp>.csv stem (default: the npz's parent name)")
    parser.add_argument("--self-check", action="store_true", help="verify the ball round-trip and exit")
    args = parser.parse_args()

    npz_path = args.npz
    if npz_path.is_dir():
        candidate = npz_path / "trajectories.npz"
        if not candidate.is_file():
            raise SystemExit(f"{npz_path}: no trajectories.npz in that directory")
        npz_path = candidate
    if not npz_path.is_file():
        raise SystemExit(f"{npz_path}: no such file")

    out_dir = args.out or (npz_path.parent / "view")
    stamp = args.stamp or npz_path.parent.name
    trace = load_trace(npz_path)
    columns, rows, meta = build_rows(trace)
    csv_path = out_dir / f"samples_{stamp}.csv"
    write_csv(csv_path, columns, rows)
    write_manifest(out_dir / f"manifest_{stamp}.json", trace["joint_names"], meta, npz_path)
    print(f"wrote {csv_path} ({len(rows)} rows, {len(columns)} columns, "
          f"{meta['duration_s']:.2f} s) and manifest_{stamp}.json")
    print(f"  ball loop in the trace: {meta['ball_loop'] or 'unstated'}")
    print(f"  ball source: {meta['ball_source']}")
    print(f"  channels written: {', '.join(sorted(meta['channels'])) or 'none'}")
    print(f"  view with: python3 tools/replay_run.py --run {csv_path} --viewer viser --speed 0.25")
    return self_check(trace, csv_path, meta) if args.self_check else 0


if __name__ == "__main__":
    sys.exit(main())
