#!/usr/bin/env python3
"""Replay every transition of one controller lane and aggregate the joint response.

The driver converts one controller evidence CSV once (``x2_run_npz.py``), then
calls the replay tool's ``run_single_frame`` in-process for each recorded
transition: frame ``i`` starts at the recorded leg state ``i``, holds the command
sample from ``t_i - delay``, simulates to state ``i+1``, and compares simulated
joint position and velocity with the recorded next state.

The zero-order-hold (ZOH) baseline predicts ``next = current``. Its errors use the
same recorded endpoints, so a joint whose simulated root-mean-square error (RMSE)
exceeds the baseline moved the wrong way under the frozen command.

Window selection
    ``--lane tennis`` uses the ``policy_switch`` event (``standing->tennis``) to
    the next ``latch`` event. ``--lane standing`` uses the first recorded sample
    (or the ``startup`` event, whichever is later) to that switch. ``--from`` and
    ``--to`` are absolute ``t_wall`` epoch seconds and replace ``--lane``.

Model
    The default is the unchanged vendor model. Do not pass the tennis overlay
    scene: its ball falls into the robot and changes the physics. Base height and
    base velocity use the tool defaults: a per-frame foot-geometry height estimate
    and zero world linear velocity with the recorded torso gyro for angular
    velocity.

Run::

    python3 analysis/replay_controller/replay_window.py \\
        --run ~/data/robot234_runs/RUN/samples_RUN.csv --lane tennis \\
        --out ~/data/replay_tennis_RUN
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

try:
    from .data import load_capture
    from .sim import DEFAULT_MODEL_PATH
    from .single_frame import run_single_frame
    from .x2_run_npz import JOINT_GROUPS, convert_run
except ImportError:
    from data import load_capture
    from sim import DEFAULT_MODEL_PATH
    from single_frame import run_single_frame
    from x2_run_npz import JOINT_GROUPS, convert_run

SUMMARY_NAME = "summary.json"


# --------------------------------------------------------------------- inputs


def read_summary(prepared) -> dict:
    """Read the prepared ``summary.json`` beside a prepared directory or npz."""
    path = Path(prepared).expanduser()
    if path.is_file():
        path = path.parent
    summary = path / SUMMARY_NAME
    if not summary.is_file():
        raise FileNotFoundError(f"prepared summary.json is missing: {summary}")
    with summary.open() as handle:
        return json.load(handle)


def find_events(source_csv: Path) -> Path:
    """Return the events_<run>.jsonl beside a samples_<run>.csv."""
    run = source_csv.stem.removeprefix("samples_")
    events = source_csv.with_name(f"events_{run}.jsonl")
    if not events.is_file():
        raise FileNotFoundError(
            f"events file is missing: {events}; pass --from/--to instead of --lane"
        )
    return events


def read_events(path: Path) -> list[dict]:
    events = []
    with path.open() as handle:
        for line in handle:
            line = line.strip()
            if line:
                events.append(json.loads(line))
    return events


def lane_window(events: list[dict], lane: str, data_start: float, data_end: float):
    """Absolute t_wall window for one lane, from the controller events file.

    ``tennis`` is the first ``standing->tennis`` switch to the next ``latch``.
    ``standing`` is the start of the recording (or the ``startup`` event) to that
    switch. The returned values are clamped to the recorded sample range.
    """
    switch = next(
        (
            event
            for event in events
            if event.get("event") == "policy_switch"
            and "standing->tennis" in str(event.get("detail", ""))
        ),
        None,
    )
    if switch is None:
        raise ValueError("events file has no 'standing->tennis' policy_switch")
    switch_t = float(switch["t"])
    if lane == "tennis":
        latch = next(
            (
                event
                for event in events
                if event.get("event") == "latch" and float(event["t"]) > switch_t
            ),
            None,
        )
        if latch is None:
            raise ValueError("events file has no latch event after the tennis switch")
        start, end = switch_t, float(latch["t"])
    elif lane == "standing":
        startup = next(
            (event for event in events if event.get("event") == "startup"), None
        )
        start = max(float(startup["t"]), data_start) if startup else data_start
        end = switch_t
    else:
        raise ValueError(f"unknown lane {lane!r}")
    return max(start, data_start), min(end, data_end)


def grouped_joint_index() -> dict[str, str]:
    return {name: group for group, names in JOINT_GROUPS.items() for name in names}


# ---------------------------------------------------------------- model cache


def cache_parsed_models() -> None:
    """Reuse one parsed vendor model across the in-process single-frame calls.

    ``run_single_frame`` builds a ``ReplaySim`` per transition, and ``ReplaySim``
    parses the model XML in its constructor (about 1 s for the vendor scene).
    A whole window is hundreds of calls. One ``MjModel`` can back many sequential
    ``MjData`` objects, and the tool only changes ``model.opt.timestep`` for the
    fractional final step and restores it. The cache is local to this process.
    """
    import mujoco

    original = mujoco.MjModel.from_xml_path
    cache: dict[str, object] = {}

    def cached(path):
        key = str(Path(path).expanduser().resolve())
        if key not in cache:
            cache[key] = original(key)
        return cache[key]

    mujoco.MjModel.from_xml_path = staticmethod(cached)


# --------------------------------------------------------------- aggregation


def _jsonable(value):
    if isinstance(value, dict):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    if isinstance(value, np.ndarray):
        return _jsonable(value.tolist())
    if isinstance(value, (np.floating, float)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, (np.integer, int)):
        return int(value)
    return value


def run_window(capture, *, start: float, end: float, frame_group: str, model: str,
               command_delay: float, progress_every: int = 50) -> dict:
    """Call ``run_single_frame`` for every transition inside ``[start, end]``."""
    if frame_group not in capture.states:
        raise ValueError(f"frame group {frame_group!r} is not in the prepared capture")
    anchor = capture.states[frame_group]
    first = int(np.searchsorted(anchor.t, start, side="left"))
    last = int(np.searchsorted(anchor.t, end, side="right")) - 1
    if first >= len(anchor.t) or last <= first:
        raise ValueError(
            f"window [{start:.6f}, {end:.6f}]s holds fewer than two recorded "
            f"{frame_group} states"
        )
    transition_count = last - first
    # A positive command delay moves the sample before the first transition. The tool
    # requires a command at t0 - delay; report that clearly instead of its per-group error.
    earliest = max(series.t[0] for series in capture.commands.values()) + command_delay
    if float(anchor.t[first]) < earliest - 1e-12:
        raise ValueError(
            f"the first {frame_group} transition at {anchor.t[first]:.6f}s is earlier "
            f"than the first command sample plus the {command_delay * 1000.0:g}ms delay "
            f"({earliest:.6f}s); start the window later or reduce --delay-ms"
        )
    # Pass the anchor times themselves so the tool's strict endpoint check cannot
    # fail on a last-bit difference between the window bound and the sample time.
    sim_start = float(anchor.t[first])
    sim_end = float(anchor.t[last])

    joint_names: list[str] | None = None
    initial_pos, initial_vel = [], []
    real_next_pos, real_next_vel = [], []
    sim_next_pos, sim_next_vel = [], []
    frame_rows = []
    base_heights = []
    for offset in range(transition_count):
        result = run_single_frame(
            capture,
            start=sim_start,
            end=sim_end,
            frame=offset,
            frame_group=frame_group,
            model_path=model,
            command_delay=command_delay,
            base_height=None,
            initial_base_velocity=None,
            imu_name="torso",
        )
        rows = result["joints"]
        names = [row["joint"] for row in rows]
        if joint_names is None:
            joint_names = names
        elif names != joint_names:
            raise RuntimeError("the simulated joint order changed between frames")
        initial_pos.append([row["initial_position_rad"] for row in rows])
        initial_vel.append([row["initial_velocity_rad_s"] for row in rows])
        sim_next_pos.append([row["sim_next_position_rad"] for row in rows])
        sim_next_vel.append([row["sim_next_velocity_rad_s"] for row in rows])
        real_next_pos.append([row["recorded_next_position_rad"] for row in rows])
        real_next_vel.append([row["recorded_next_velocity_rad_s"] for row in rows])
        frame = result["frame"]
        base_heights.append(float(result["initialization"]["base_height_m"]))
        frame_rows.append(
            {
                "frame": offset,
                "frame_index": frame["index"],
                "next_frame_index": frame["next_index"],
                "start_s": frame["start_capture_s"],
                "end_s": frame["end_capture_s"],
                "interval_ms": frame["recorded_interval_s"] * 1000.0,
                "full_physics_steps": frame["full_physics_steps"],
                "fractional_final_step_ms": frame["fractional_final_step_s"] * 1000.0,
                "base_height_m": base_heights[-1],
                "command_age_max_ms": max(
                    info["age_at_start_s"] for info in result["command_samples"].values()
                ) * 1000.0,
            }
        )
        if progress_every and (offset + 1) % progress_every == 0:
            print(f"  replayed {offset + 1}/{transition_count} transitions", flush=True)

    arrays = {
        "joint_names": np.asarray(joint_names),
        "initial_position": np.asarray(initial_pos),
        "initial_velocity": np.asarray(initial_vel),
        "sim_next_position": np.asarray(sim_next_pos),
        "sim_next_velocity": np.asarray(sim_next_vel),
        "recorded_next_position": np.asarray(real_next_pos),
        "recorded_next_velocity": np.asarray(real_next_vel),
        "start_s": np.asarray([row["start_s"] for row in frame_rows]),
        "end_s": np.asarray([row["end_s"] for row in frame_rows]),
        "interval_s": np.asarray([row["interval_ms"] for row in frame_rows]) / 1000.0,
        "base_height_m": np.asarray(base_heights),
    }
    arrays["position_error"] = arrays["sim_next_position"] - arrays["recorded_next_position"]
    arrays["velocity_error"] = arrays["sim_next_velocity"] - arrays["recorded_next_velocity"]
    arrays["zoh_position_error"] = arrays["initial_position"] - arrays["recorded_next_position"]
    arrays["zoh_velocity_error"] = arrays["initial_velocity"] - arrays["recorded_next_velocity"]

    for row, index in zip(frame_rows, range(len(frame_rows))):
        pos_error = arrays["position_error"][index]
        vel_error = arrays["velocity_error"][index]
        row["position_rmse_rad"] = float(np.sqrt(np.mean(pos_error**2)))
        row["velocity_rmse_rad_s"] = float(np.sqrt(np.mean(vel_error**2)))
        row["zoh_position_rmse_rad"] = float(
            np.sqrt(np.mean(arrays["zoh_position_error"][index] ** 2))
        )
        row["zoh_velocity_rmse_rad_s"] = float(
            np.sqrt(np.mean(arrays["zoh_velocity_error"][index] ** 2))
        )
        row["max_abs_position_error_rad"] = float(np.max(np.abs(pos_error)))

    # Per-joint aggregates over the transitions of this window.
    group_of = grouped_joint_index()
    per_joint = []
    for column, name in enumerate(joint_names):
        err_pos = arrays["position_error"][:, column]
        err_vel = arrays["velocity_error"][:, column]
        zoh_pos = arrays["zoh_position_error"][:, column]
        zoh_vel = arrays["zoh_velocity_error"][:, column]
        pos_rmse = float(np.sqrt(np.mean(err_pos**2)))
        pos_zoh = float(np.sqrt(np.mean(zoh_pos**2)))
        vel_rmse = float(np.sqrt(np.mean(err_vel**2)))
        vel_zoh = float(np.sqrt(np.mean(zoh_vel**2)))
        per_joint.append(
            {
                "joint": name,
                "group": group_of.get(name, ""),
                "transitions": len(err_pos),
                "position_rmse_rad": pos_rmse,
                "position_zoh_rmse_rad": pos_zoh,
                "position_rmse_ratio": pos_rmse / pos_zoh if pos_zoh > 0 else None,
                "velocity_rmse_rad_s": vel_rmse,
                "velocity_zoh_rmse_rad_s": vel_zoh,
                "velocity_rmse_ratio": vel_rmse / vel_zoh if vel_zoh > 0 else None,
                "position_mean_error_rad": float(np.mean(err_pos)),
                "position_std_error_rad": float(np.std(err_pos)),
                "velocity_mean_error_rad_s": float(np.mean(err_vel)),
                "velocity_std_error_rad_s": float(np.std(err_vel)),
                "max_abs_position_error_rad": float(np.max(np.abs(err_pos))),
            }
        )

    sim_rms = np.sqrt(np.mean(arrays["position_error"] ** 2, axis=1))
    zoh_rms = np.sqrt(np.mean(arrays["zoh_position_error"] ** 2, axis=1))
    speed = np.mean(np.abs(arrays["initial_velocity"]), axis=1)
    correlation = (
        float(np.corrcoef(sim_rms, speed)[0, 1]) if len(sim_rms) > 2 else None
    )
    aggregate = {
        "position_rmse_rad": float(np.sqrt(np.mean(arrays["position_error"] ** 2))),
        "velocity_rmse_rad_s": float(np.sqrt(np.mean(arrays["velocity_error"] ** 2))),
        "position_zoh_rmse_rad": float(
            np.sqrt(np.mean(arrays["zoh_position_error"] ** 2))
        ),
        "velocity_zoh_rmse_rad_s": float(
            np.sqrt(np.mean(arrays["zoh_velocity_error"] ** 2))
        ),
        "position_mean_abs_error_rad": float(np.mean(np.abs(arrays["position_error"]))),
        "position_max_abs_error_rad": float(np.max(np.abs(arrays["position_error"]))),
        "per_frame_position_rms_rad": {
            "mean": float(np.mean(sim_rms)),
            "max": float(np.max(sim_rms)),
            "at_frame": int(np.argmax(sim_rms)),
        },
        "per_frame_zoh_position_rms_rad": {
            "mean": float(np.mean(zoh_rms)),
            "max": float(np.max(zoh_rms)),
            "at_frame": int(np.argmax(zoh_rms)),
        },
        "per_frame_correlation": {
            "position_rms_vs_mean_abs_recorded_velocity": correlation,
            "note": "Pearson correlation over frames; descriptive, not causal",
        },
        "base_height_m": {
            "min": float(np.min(base_heights)),
            "max": float(np.max(base_heights)),
            "mean": float(np.mean(base_heights)),
        },
        "intervals_ms": {
            "min": float(np.min(arrays["interval_s"]) * 1000.0),
            "max": float(np.max(arrays["interval_s"]) * 1000.0),
            "mean": float(np.mean(arrays["interval_s"]) * 1000.0),
        },
    }
    aggregate["position_rmse_ratio"] = (
        aggregate["position_rmse_rad"] / aggregate["position_zoh_rmse_rad"]
        if aggregate["position_zoh_rmse_rad"] > 0 else None
    )
    aggregate["velocity_rmse_ratio"] = (
        aggregate["velocity_rmse_rad_s"] / aggregate["velocity_zoh_rmse_rad_s"]
        if aggregate["velocity_zoh_rmse_rad_s"] > 0 else None
    )
    return {
        "arrays": arrays,
        "per_joint": per_joint,
        "per_frame": frame_rows,
        "aggregate": aggregate,
        "frame_count": transition_count,
        "anchor_frames": transition_count + 1,
        "first_index": first,
        "last_index": last,
    }


# --------------------------------------------------------------------- output


def write_outputs(result: dict, summary: dict, out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    arrays = result["arrays"]
    np.savez_compressed(out / "frames.npz", **arrays)

    with (out / "per_frame.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(result["per_frame"][0]))
        writer.writeheader()
        writer.writerows(result["per_frame"])
    with (out / "per_joint.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(result["per_joint"][0]))
        writer.writeheader()
        writer.writerows(result["per_joint"])
    (out / SUMMARY_NAME).write_text(
        json.dumps(_jsonable(summary), indent=2, allow_nan=False) + "\n"
    )
    plot_response(out / "response.png", result["per_joint"], result["per_frame"],
                  arrays, summary["window"])


def plot_response(path: Path, per_joint: list[dict], per_frame: list[dict],
                  arrays: dict, window: dict) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = [row["joint"] for row in per_joint]
    sim = np.array([row["position_rmse_rad"] for row in per_joint])
    zoh = np.array([row["position_zoh_rmse_rad"] for row in per_joint])
    order = np.argsort(sim)  # ascending: largest at the top of a horizontal chart
    y = np.arange(len(names))

    fig, (ax_bar, ax_time) = plt.subplots(
        1, 2, figsize=(15, 10), gridspec_kw={"width_ratios": [1.35, 1]}
    )
    ax_bar.barh(y - 0.2, sim[order], height=0.4, label="simulated", color="#2f6fbf")
    ax_bar.barh(y + 0.2, zoh[order], height=0.4,
                label="zero-order hold (next = current)", color="#b0b0b0")
    ax_bar.set_yticks(y)
    ax_bar.set_yticklabels([names[i] for i in order], fontsize=7)
    ax_bar.set_xlabel("position RMSE over the window (rad)")
    ax_bar.set_title("Per-joint response error, simulated vs zero-order hold")
    ax_bar.grid(axis="x", alpha=0.25)
    ax_bar.legend(fontsize=8, loc="lower right")

    time_s = np.array([row["start_s"] for row in per_frame]) - window["from_s"]
    sim_rms = np.array([row["position_rmse_rad"] for row in per_frame])
    zoh_rms = np.array([row["zoh_position_rmse_rad"] for row in per_frame])
    ax_time.plot(time_s, sim_rms, color="#2f6fbf", lw=1.4, label="simulated RMS")
    ax_time.plot(time_s, zoh_rms, color="#8a8a8a", lw=1.2, ls="--",
                 label="zero-order hold RMS")
    ax_time.set_xlabel("seconds from window start")
    ax_time.set_ylabel("joint position RMS (rad)")
    ax_time.set_title("Per-frame RMS error over the window")
    ax_time.grid(alpha=0.25)
    speed = np.mean(np.abs(arrays["initial_velocity"]), axis=1)
    speed_axis = ax_time.twinx()
    speed_axis.plot(time_s, speed, color="#d07a20", lw=0.9, alpha=0.7,
                    label="mean |recorded dq|")
    speed_axis.set_ylabel("mean |recorded dq| (rad/s)", color="#d07a20")
    speed_axis.tick_params(axis="y", colors="#d07a20")
    lines = ax_time.get_lines() + speed_axis.get_lines()
    ax_time.legend(lines, [line.get_label() for line in lines], fontsize=8, loc="upper left")

    fig.suptitle(
        "Frozen-command single-frame replay: simulated minus recorded joint response"
    )
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ----------------------------------------------------------------------- main


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--run", type=Path, help="controller samples_<run>.csv")
    source.add_argument("--npz", type=Path, help="prepared directory or series.npz")
    window = parser.add_mutually_exclusive_group(required=True)
    window.add_argument("--lane", choices=("tennis", "standing"),
                        help="window from the events file beside the run CSV")
    window.add_argument("--from", dest="from_t_wall", type=float,
                        help="window start as absolute t_wall seconds")
    parser.add_argument("--to", dest="to_t_wall", type=float,
                        help="window end as absolute t_wall seconds (with --from)")
    parser.add_argument("--events", type=Path,
                        help="events_<run>.jsonl; default beside the run CSV")
    parser.add_argument("--delay-ms", type=float, default=0.0,
                        help="command path delay in milliseconds; default zero")
    parser.add_argument("--model", default=DEFAULT_MODEL_PATH,
                        help="MuJoCo scene; default is the unchanged vendor scene")
    parser.add_argument("--frame-group", choices=("leg", "waist", "arm", "head"),
                        default="leg", help="state stream that defines frame times")
    parser.add_argument("--no-command-effort", action="store_true",
                        help="zero the recorded command effort so the PD law is applied once, as on the robot")
    parser.add_argument("--out", type=Path, required=True, help="output directory")
    args = parser.parse_args()
    if args.to_t_wall is None and args.from_t_wall is not None:
        parser.error("--to is required with --from")
    if args.to_t_wall is not None and args.from_t_wall is None:
        parser.error("--from is required with --to")
    if args.lane and args.to_t_wall is not None:
        parser.error("--to cannot be combined with --lane")
    if args.to_t_wall is None and not args.lane:
        parser.error("select --lane or --from/--to")
    if args.delay_ms < 0:
        parser.error("--delay-ms must be nonnegative")

    out = args.out.expanduser()
    if args.run:
        prepared = out / "prepared"
        print(f"Converting {args.run} -> {prepared}", flush=True)
        _, prepared_summary = convert_run(args.run, prepared,
                                          zero_command_effort=args.no_command_effort)
        source_csv = Path(prepared_summary["capture"]["source"])
    else:
        prepared = args.npz.expanduser()
        prepared_summary = read_summary(prepared)
        source_csv = Path(prepared_summary["capture"]["source"])
    capture = load_capture(prepared)
    for warning in capture.metadata.get("warnings", []):
        print(f"warning: {warning}")
    capture_meta = prepared_summary.get("capture") or {}
    if "source_t_wall0" not in capture_meta or "source_t_wall1" not in capture_meta:
        raise SystemExit(
            f"{prepared}: summary.json lacks source_t_wall0/source_t_wall1; "
            "prepare the run with x2_run_npz.py so the wall-clock window can be mapped"
        )
    if args.model == DEFAULT_MODEL_PATH:
        print(f"Model: vendor default {args.model}")
    else:
        print(f"Model: {args.model} (not the vendor default)")

    data_start = float(capture_meta["source_t_wall0"])
    data_end = float(capture_meta["source_t_wall1"])
    requested = None
    if args.lane:
        events_path = args.events or find_events(source_csv)
        from_t_wall, to_t_wall = lane_window(
            read_events(events_path), args.lane, data_start, data_end
        )
        requested = (args.lane, from_t_wall, to_t_wall, str(events_path))
    else:
        from_t_wall, to_t_wall = args.from_t_wall, args.to_t_wall
    if not data_start <= from_t_wall < to_t_wall <= data_end:
        parser.error(
            f"window [{from_t_wall}, {to_t_wall}] is outside the recorded t_wall "
            f"range [{data_start}, {data_end}]; --from/--to are absolute epoch seconds"
        )
    if args.lane and requested:
        print(
            f"Lane {args.lane}: {requested[1]:.3f} .. {requested[2]:.3f} "
            f"(effective {from_t_wall:.3f} .. {to_t_wall:.3f} after clamping)"
        )

    zero = data_start
    start = from_t_wall - zero
    end = to_t_wall - zero
    cache_parsed_models()
    print(
        f"Window {from_t_wall:.6f} .. {to_t_wall:.6f} t_wall "
        f"= {start:.6f} .. {end:.6f}s from the CSV first row",
        flush=True,
    )
    try:
        result = run_window(
            capture,
            start=start,
            end=end,
            frame_group=args.frame_group,
            model=str(args.model),
            command_delay=args.delay_ms / 1000.0,
        )
    except ValueError as exc:
        parser.error(str(exc))
    summary = {
        "scope": "frozen-command single-frame replay; diagnosis only, no policy verdict",
        "model_path": str(args.model),
        "model_is_vendor_default": args.model == DEFAULT_MODEL_PATH,
        "prepared": str(Path(prepared).expanduser()),
        "source_csv": str(source_csv),
        "capture": capture.metadata,
        "window": {
            "lane": args.lane,
            "requested_lane_window_t_wall": (
                None if requested is None else [requested[1], requested[2]]
            ),
            "events_file": None if requested is None else requested[3],
            "from_t_wall": from_t_wall,
            "to_t_wall": to_t_wall,
            "from_s": start,
            "to_s": end,
            "duration_s": end - start,
        },
        "frame_group": args.frame_group,
        "imu": "torso",
        "command_delay_ms": args.delay_ms,
        "frame_count": result["frame_count"],
        "anchor_frames": result["anchor_frames"],
        "anchor_index_range": [result["first_index"], result["last_index"]],
        "initialization": {
            "base_height": "tool default: foot-geometry estimate from each frame's measured pose",
            "base_velocity": "zero world linear; recorded torso pelvis-frame gyro angular",
            "joint_state": "measured state at each frame",
            "command": "one published sample per group at t - delay, held frozen",
        },
        "aggregate": result["aggregate"],
        "per_joint": result["per_joint"],
        "per_frame": "per_frame.csv; per-transition arrays in frames.npz",
        "limitations": [
            "Base height is estimated, not measured. Zero world linear base velocity is assumed.",
            "Recorded commands do not respond to the simulated state after divergence.",
            "The 50 Hz command sample is held across the transition; the firmware loop is 500 Hz.",
            "The requested command_effort=cmd_eff mapping adds the controller's evidence-computed "
            "PD torque to the tool's simulated PD; the published command effort is zero. This "
            "adds a second PD term to the replay physics.",
            "Model, actuator and transport differences from the vendor application are not reproduced.",
            "The zero-order-hold baseline is a reference, not a model of the hardware.",
        ],
    }
    write_outputs(result, summary, out)
    aggregate = result["aggregate"]
    print(
        f"{result['frame_count']} transitions; "
        f"position RMSE {aggregate['position_rmse_rad']:.6f} rad "
        f"(ZOH {aggregate['position_zoh_rmse_rad']:.6f}); "
        f"velocity RMSE {aggregate['velocity_rmse_rad_s']:.6f} rad/s "
        f"(ZOH {aggregate['velocity_zoh_rmse_rad_s']:.6f})"
    )
    print(f"Wrote {out / 'per_joint.csv'}, per_frame.csv, frames.npz, summary.json, response.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
