"""One recorded state-to-state transition with a frozen command packet; no GUI."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import mujoco
import numpy as np

try:
    from .data import JointSeries, ReplayData, sample_imu, sample_joint
    from .sim import DEFAULT_MODEL_PATH, ReplaySim
except ImportError:
    from data import JointSeries, ReplayData, sample_imu, sample_joint
    from sim import DEFAULT_MODEL_PATH, ReplaySim


def run_single_frame(capture, *, start=0., frame=0, frame_group="leg", end=None,
                     model_path=DEFAULT_MODEL_PATH, command_delay=0., base_height=None,
                     initial_base_velocity=None, imu_name="torso"):
    """Frame is a zero-based offset from the first anchor state at/after start.

    Freeze one command sample per group at the initial state time minus delay.
    Keep PD feedback active during physics substeps. Compare at the next strictly
    later anchor-state timestamp, with other group states held on that clock.
    """
    anchor = capture.states[frame_group]
    index = int(np.searchsorted(anchor.t, start, side="left")) + frame
    if frame < 0 or index >= len(anchor.t):
        raise ValueError("frame is outside the recorded state stream")
    t0 = float(anchor.t[index])
    next_index = int(np.searchsorted(anchor.t, t0, side="right"))
    if next_index >= len(anchor.t):
        raise ValueError("selected frame has no later recorded state")
    t1 = float(anchor.t[next_index])
    if end is not None and t1 > end:
        raise ValueError("selected transition ends outside the episode/window")
    if command_delay < 0:
        raise ValueError("command delay must be nonnegative")

    commands, command_info = {}, {}
    for group, series in capture.commands.items():
        row = sample_joint(series, t0 - command_delay)
        if not row or "stiffness" not in row or "damping" not in row:
            raise ValueError(f"{group}: no complete command at selected frame")
        ci = int(np.searchsorted(series.t, t0 - command_delay, side="right")) - 1
        # A single row prevents later bag commands from changing this experiment.
        commands[group] = JointSeries(series.names, [series.t[ci]],
                                      **{k: v[None, :] for k, v in row.items()})
        command_info[group] = {
            "index": ci, "capture_time_s": float(series.t[ci]),
            "age_at_start_s": t0 - float(series.t[ci]),
            "later_commands_ignored": int(np.searchsorted(series.t, t1 - command_delay, side="right") - ci - 1),
        }
    frozen = ReplayData(commands, capture.states, capture.imu, capture.duration, capture.metadata)
    velocity_source = "explicit" if initial_base_velocity is not None else "zero (no gyro sample)"
    if initial_base_velocity is None and imu_name in capture.imu:
        imu = sample_imu(capture.imu[imu_name], t0)
        if "w" in imu:
            initial_base_velocity = np.concatenate([np.zeros(3), imu["w"]])
            velocity_source = "zero world linear velocity; recorded pelvis-frame gyro for angular velocity"
    sim = ReplaySim(frozen, model_path=model_path, start=t0, end=t1,
                    command_delay=command_delay, base_height=base_height,
                    initial_base_velocity=initial_base_velocity, imu_name=imu_name)
    before = sim.snapshot(t0)
    sim._apply_pd()
    initial_torque = sim.data.ctrl[sim.act_ids].copy()
    dt = t1 - t0
    full_steps = int(np.floor(dt / sim.dt))
    for _ in range(full_steps):
        sim.step()
    remainder = dt - full_steps * sim.dt
    if remainder > 1e-12:
        # Match recorded endpoint exactly; report this fractional physics step.
        sim.model.opt.timestep = remainder
        sim._apply_pd()
        mujoco.mj_step(sim.model, sim.data)
        sim.model.opt.timestep = sim.dt
        sim.sim_time += remainder
    after = sim.snapshot(t1)

    state_info = {}
    for group, series in capture.states.items():
        indices = [int(np.searchsorted(series.t, t, side="right")) - 1 for t in (t0, t1)]
        times = [float(series.t[i]) if i >= 0 else None for i in indices]
        state_info[group] = {
            "initial_index": indices[0], "next_index": indices[1],
            "initial_capture_time_s": times[0], "next_capture_time_s": times[1],
            "initial_age_s": t0 - times[0] if times[0] is not None else None,
            "next_age_s": t1 - times[1] if times[1] is not None else None,
            "updated": indices[1] > indices[0],
        }
    rows = []
    for j, name in enumerate(sim.joint_names):
        group = next((g for g, series in capture.states.items() if name in series.names), None)
        row = {"joint": name, "group": group, "recorded_state_updated": state_info[group]["updated"] if group else False}
        for field, unit in (("position", "rad"), ("velocity", "rad_s")):
            q0 = float(before[f"sim_{field}"][j])
            predicted = float(after[f"sim_{field}"][j])
            recorded = float(after[f"measured_{field}"][j])
            row.update({f"initial_{field}_{unit}": q0,
                        f"sim_next_{field}_{unit}": predicted,
                        f"recorded_next_{field}_{unit}": recorded,
                        f"sim_change_{field}_{unit}": predicted - q0,
                        f"recorded_change_{field}_{unit}": recorded - q0,
                        f"error_{field}_{unit}": predicted - recorded})
        for group, series in commands.items():
            if name in series.names:
                col = series.names.index(name)
                for field in ("position", "velocity", "effort", "stiffness", "damping"):
                    row[f"command_{field}"] = float(getattr(series, field)[0, col])
                break
        row["initial_sim_motor_torque_nm"] = float(initial_torque[j])
        rows.append(row)
    return {
        "mode": "single_frame", "scope": "one frozen-command transition; diagnosis only",
        "capture": capture.metadata,
        "frame": {"anchor_group": frame_group, "offset": frame, "index": index,
                  "next_index": next_index, "start_capture_s": t0, "end_capture_s": t1,
                  "recorded_interval_s": dt, "simulated_interval_s": sim.sim_time,
                  "full_physics_steps": full_steps, "physics_timestep_s": sim.dt,
                  "fractional_final_step_s": remainder if remainder > 1e-12 else 0.},
        "initialization": {**sim.init_metadata(), "base_velocity_source": velocity_source},
        "command_samples": command_info, "state_samples": state_info,
        "joint_position_rmse_rad": float(np.sqrt(np.mean([r["error_position_rad"]**2 for r in rows]))),
        "joint_velocity_rmse_rad_s": float(np.sqrt(np.mean([r["error_velocity_rad_s"]**2 for r in rows]))),
        "sim_initial_root_position": before["root_position"].tolist(),
        "sim_next_root_position": after["root_position"].tolist(),
        "sim_next_root_quaternion": after["root_quaternion"].tolist(),
        "recorded_next_root_quaternion": after["recorded_root_quaternion"].tolist() if sim.imu is not None else None,
        "joints": rows,
        "limitations": [
            "Frame means a state message, not a policy or motion-reference frame.",
            "Other state/command groups are asynchronous; inspect sample ages and updated flags.",
            "The command packet is frozen even if hardware published another command before the endpoint.",
            "Base height/linear velocity and actuator internal state are not fully measured.",
            "Bag receive timing and IMU-to-body alignment are assumptions, not actuator application timing.",
        ],
    }


def save_single_frame(result, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    # JSON null preserves visibly missing/non-finite observations without invalid JSON.
    def clean(value):
        if isinstance(value, dict):
            return {k: clean(v) for k, v in value.items()}
        if isinstance(value, list):
            return [clean(v) for v in value]
        if isinstance(value, float) and not np.isfinite(value):
            return None
        return value
    (out / "single_frame.json").write_text(json.dumps(clean(result), indent=2, allow_nan=False) + "\n")
    rows = result["joints"]
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (out / "single_frame.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    frame = result["frame"]
    print(f"Single frame: {frame['anchor_group']}[{frame['index']}] -> [{frame['next_index']}]; "
          f"{frame['start_capture_s']:.9f} -> {frame['end_capture_s']:.9f}s; dt={frame['recorded_interval_s']*1000:.6f}ms")
    print(f"Physics: {frame['full_physics_steps']} full steps at {frame['physics_timestep_s']*1000:g}ms; "
          f"final fractional step {frame['fractional_final_step_s']*1000:.6f}ms")
    for group, info in result["command_samples"].items():
        state = result["state_samples"].get(group, {})
        print(f"{group}: command age {info['age_at_start_s']*1000:.3f}ms; "
              f"later commands ignored {info['later_commands_ignored']}; "
              f"recorded state updated={state.get('updated', False)}")
    print(f"Base velocity: {result['initialization']['base_velocity_source']}")
    print("joint                              initial_q    sim_next_q   recorded_q   q_error(rad)   dq_error(rad/s)")
    for row in rows:
        print(f"{row['joint']:<34} {row['initial_position_rad']: .7f}  {row['sim_next_position_rad']: .7f}  "
              f"{row['recorded_next_position_rad']: .7f}  {row['error_position_rad']: .7f}  {row['error_velocity_rad_s']: .7f}")
    print(f"Position RMSE={result['joint_position_rmse_rad']:.8f}rad; velocity RMSE={result['joint_velocity_rmse_rad_s']:.8f}rad/s")
    print(f"Saved {out / 'single_frame.json'} and single_frame.csv")
    print("One command sample held per group. Inspect sample ages and base-state assumptions in JSON.")
