#!/usr/bin/env python3
"""Standalone X2 recorded-command replay; no live ROS publishers or policy inference."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

try:
    from .data import load_capture
    from .sim import DEFAULT_MODEL_PATH, run_replay
except ImportError:
    from data import load_capture
    from sim import DEFAULT_MODEL_PATH, run_replay

HERE = Path(__file__).resolve().parent


def save_results(result, capture, out: Path, plots=False):
    out.mkdir(parents=True, exist_ok=True)
    arrays = {k: v for k, v in result.items() if isinstance(v, np.ndarray)}
    arrays["joint_names"] = np.asarray(result["joint_names"])
    arrays["capture_t"] = result["t"] + result["init"]["start_s"]
    np.savez_compressed(out / "replay.npz", **arrays)
    rows = []
    for j, name in enumerate(result["joint_names"]):
        row = {"joint": name}
        for field, unit in (("position", "rad"), ("velocity", "rad_s")):
            error = result[f"sim_{field}"][:, j] - result[f"measured_{field}"][:, j]
            error = error[np.isfinite(error)]
            row[f"{field}_samples"] = len(error)
            row[f"{field}_rmse_{unit}"] = float(np.sqrt(np.mean(error**2))) if len(error) else None
            row[f"{field}_mae_{unit}"] = float(np.mean(abs(error))) if len(error) else None
        rows.append(row)
    with (out / "joint_errors.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        "scope": "open-loop diagnosis; no causal verdict; vendor-application parity unmeasured",
        "capture": capture.metadata,
        "initialization": result["init"],
        "samples": len(result["t"]),
        "replayed_duration_s": float(result["t"][-1]),
        "completed_window": bool(result["t"][-1] >= result["init"]["duration_s"] - 1e-9),
        "ghost_drawn": result["ghost_drawn"],
        "missing_command_steps": result["missing_command_steps"],
        "metrics": "simulated minus measured; held measured samples; no time shift",
        "joints": rows,
        "limitations": [
            "Base height, translation and initial base velocity are assumed, not recorded ground truth.",
            "Pelvis IMU-to-body alignment is assumed. Ghost position is fixed, not measured global travel.",
            "Recorded commands do not respond to the simulated state after divergence.",
        ],
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    if plots:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = len(rows)
        fig, axes = plt.subplots(int(np.ceil(n / 4)), 4, figsize=(18, 2.5 * int(np.ceil(n / 4))), squeeze=False, sharex=True)
        for j, row in enumerate(rows):
            ax = axes.flat[j]
            ax.plot(result["t"], result["sim_position"][:, j], label="simulated", lw=1)
            ax.step(result["t"], result["measured_position"][:, j], where="post", label="recorded", lw=1, alpha=.8)
            ax.set_title(row["joint"], fontsize=8)
            ax.set_ylabel("rad")
            ax.grid(alpha=.2)
        for ax in axes.flat[n:]:
            ax.axis("off")
        axes.flat[0].legend(fontsize=8)
        fig.supxlabel("seconds from replay start")
        fig.suptitle("Recorded-command replay: simulated vs measured joints (base state partly assumed)")
        fig.tight_layout()
        fig.savefig(out / "joints.png", dpi=140)
        plt.close(fig)
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path, help="capture root, analysis directory, series.npz, or raw ROS bag directory")
    p.add_argument("--episode", help="named window from --episodes; start/end can override it")
    p.add_argument("--episodes", type=Path, default=HERE / "episodes_12_teacher.json")
    p.add_argument("--start", type=float, help="seconds from first bag message; default earliest complete initial state/command")
    p.add_argument("--end", type=float, help="seconds from first bag message; default capture end")
    p.add_argument("--single-frame", action="store_true", help="headless: freeze one command and compare with the next recorded state frame")
    p.add_argument("--frame", type=int, default=0, help="zero-based state-frame offset at/after --start or episode start (single-frame mode)")
    p.add_argument("--frame-group", choices=("leg", "waist", "arm", "head"), default="leg", help="state stream that defines frame times; other groups are held on this clock")
    p.add_argument("--model", default=DEFAULT_MODEL_PATH)
    p.add_argument("--headless", action="store_true", help="run without viewer")
    p.add_argument("--overlay", action="store_true", help="overlay the blue ghost instead of offsetting it")
    p.add_argument("--speed", type=float, default=1., help="GUI display speed; does not change physics timestep")
    p.add_argument("--delay-ms", type=float, default=0., help="additional command delay; default zero")
    p.add_argument("--base-height", type=float, help="assumed initial pelvis height in metres; default foot geometry estimate")
    p.add_argument("--base-velocity", type=float, nargs=6, metavar=("VX", "VY", "VZ", "WX", "WY", "WZ"), help="initial MuJoCo free-joint velocity: world linear and body angular; default zeros")
    p.add_argument("--imu", choices=("torso", "none"), default="torso", help="pelvis IMU source; do not use chest as pelvis")
    p.add_argument("--output-hz", type=float, default=100., help="saved sample rate, not physics rate")
    p.add_argument("--out", type=Path, help="output directory; files with the same names are replaced")
    p.add_argument("--plots", action="store_true", help="also save an all-joint comparison PNG; needs matplotlib")
    args = p.parse_args()
    if args.output_hz <= 0:
        p.error("--output-hz must be positive")
    capture = load_capture(args.capture)
    start, end = args.start, args.end
    if args.episode:
        episodes = json.loads(args.episodes.read_text())["episodes"]
        if args.episode not in episodes:
            p.error(f"unknown episode {args.episode}; choose from {', '.join(episodes)}")
        window = episodes[args.episode]
        start = window["start"] if start is None else start
        end = window["end"] if end is None else end
    if start is None:
        start = max([float(s.t[0]) for s in capture.states.values()] +
                    [float(s.t[0]) + args.delay_ms / 1000 for s in capture.commands.values()])
    end = capture.duration if end is None else end
    if not 0 <= start < end <= capture.duration:
        p.error(f"window must satisfy 0 <= start < end <= capture duration {capture.duration:.6f}s")
    out = args.out or HERE.parents[1] / "logs" / "replay" / (args.episode or "window")
    for warning in capture.metadata.get("warnings", []):
        print(f"warning: {warning}")
    if args.single_frame:
        try:
            from .single_frame import run_single_frame, save_single_frame
        except ImportError:
            from single_frame import run_single_frame, save_single_frame
        result = run_single_frame(capture, start=start, end=end, frame=args.frame,
                                  frame_group=args.frame_group, model_path=args.model,
                                  command_delay=args.delay_ms / 1000, base_height=args.base_height,
                                  initial_base_velocity=args.base_velocity, imu_name=args.imu)
        save_single_frame(result, out)
        return
    print(f"Replay {start:.6f}–{end:.6f}s; {'headless' if args.headless else 'GUI'}; delay {args.delay_ms:g}ms", flush=True)
    if not args.headless:
        print("Space: pause/resume | R: restart | O: overlay | [ / ]: speed | close window: save and exit", flush=True)
    result = run_replay(capture, model_path=args.model, start=start, end=end,
                        command_delay=args.delay_ms / 1000, base_height=args.base_height,
                        initial_base_velocity=args.base_velocity, imu_name=args.imu,
                        output_dt=1 / args.output_hz, gui=not args.headless,
                        overlay=args.overlay, display_speed=args.speed)
    summary = save_results(result, capture, out, args.plots)
    print(f"Saved {summary['samples']} samples, {len(result['joint_names'])} joints to {out}")
    print(f"Assumed base height: {result['init']['base_height_m']:.4f}m ({result['init']['base_height_method']}); base velocity: {result['init']['initial_base_velocity']}")
    print("Diagnosis only. Base state is partly assumed; no policy/model causal verdict.")


if __name__ == "__main__":
    main()
