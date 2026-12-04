#!/usr/bin/env python3
"""Compare the replayed joint trajectory with the recorded one.

Both trajectories are joint *positions* in the export's joint order, one sample per
control frame.  The recorded sample is what the HAL published; the replayed one is
the simulator's state at the moment the frame's observation was built.

Three numbers per joint, plus one frame-level number:

* ``rmse`` -- root mean square of ``sim - real`` over the lane;
* ``correlation`` -- Pearson correlation of the two series.  Undefined (reported as
  0) when either is constant, which is the case for a joint that never moves;
* ``amplitude_ratio`` -- ``std(sim) / std(real)``, so 1.0 means the replay moves as
  far as the robot did and 0.5 means it moves half as far;
* ``first_divergence_frame`` -- the first frame from which the joint's absolute
  error stays above ``threshold`` for ``hold`` consecutive frames.

The frame-level series uses the RMS error over the twelve most active joints, where
"active" is the largest recorded standard deviation over the lane.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

DIVERGENCE_THRESHOLD_RAD = 0.05
DIVERGENCE_HOLD_FRAMES = 25
ACTIVE_JOINT_COUNT = 12


def _correlation(a: np.ndarray, b: np.ndarray) -> float:
    if a.std() == 0.0 or b.std() == 0.0:
        return 0.0
    return float(np.corrcoef(a, b)[0, 1])


def _first_sustained_crossing(
    error: np.ndarray, threshold: float, hold: int
) -> int:
    """First frame after which ``error`` stays above ``threshold`` for ``hold``."""
    above = error > threshold
    if not above.any():
        return -1
    run = 0
    for index, flag in enumerate(above):
        run = run + 1 if flag else 0
        if run >= hold:
            return index - hold + 1
    # No sustained crossing: report the first crossing instead, labelled by the
    # caller, rather than pretending the joint never diverged.
    return int(np.argmax(above))


def per_joint_table(
    sim: np.ndarray,
    real: np.ndarray,
    joint_names: tuple[str, ...],
    action_joint_names: tuple[str, ...],
    threshold: float = DIVERGENCE_THRESHOLD_RAD,
    hold: int = DIVERGENCE_HOLD_FRAMES,
) -> list[dict]:
    action_index = {name: i for i, name in enumerate(action_joint_names)}
    rows = []
    for j, name in enumerate(joint_names):
        error = sim[:, j] - real[:, j]
        rows.append(
            {
                "joint": name,
                "action_index": action_index.get(name, -1),
                "real_std": float(real[:, j].std()),
                "sim_std": float(sim[:, j].std()),
                "real_range": float(real[:, j].max() - real[:, j].min()),
                "amplitude_ratio": (
                    float(sim[:, j].std() / real[:, j].std())
                    if real[:, j].std() > 0.0
                    else float("nan")
                ),
                "correlation": _correlation(sim[:, j], real[:, j]),
                "rmse": float(np.sqrt(np.mean(error**2))),
                "mean_error": float(error.mean()),
                "max_abs_error": float(np.abs(error).max()),
                "first_divergence_frame": _first_sustained_crossing(
                    np.abs(error), threshold, hold
                ),
            }
        )
    return rows


def frame_series(
    sim: np.ndarray,
    real: np.ndarray,
    active: np.ndarray,
    threshold: float = DIVERGENCE_THRESHOLD_RAD,
    hold: int = DIVERGENCE_HOLD_FRAMES,
) -> dict:
    error = sim[:, active] - real[:, active]
    rms = np.sqrt(np.mean(error**2, axis=1))
    peak = np.abs(error).max(axis=1)
    return {
        "active_joint_indices": active.tolist(),
        "rms": rms,
        "peak": peak,
        "first_divergence_frame": _first_sustained_crossing(rms, threshold, hold),
        "threshold_rad": threshold,
        "hold_frames": hold,
        "mean_rms": float(rms.mean()),
        "final_rms": float(rms[-1]),
        "max_rms": float(rms.max()),
        "frame_of_max_rms": int(np.argmax(rms)),
    }


def best_lag(
    sim: np.ndarray, real: np.ndarray, active: np.ndarray, max_lag: int = 50
) -> dict:
    """Frame shift that minimises the active-joint RMS error.

    Zero lag is the physical answer -- both series are indexed by control frame --
    so a non-zero minimiser would mean the comparison is measuring a time offset
    rather than a state difference.
    """
    best = (0, float("inf"))
    scanned = []
    for lag in range(-max_lag, max_lag + 1):
        if lag >= 0:
            left, right = sim[lag:], real[: len(real) - lag]
        else:
            left, right = sim[: len(sim) + lag], real[-lag:]
        rms = float(np.sqrt(np.mean((left[:, active] - right[:, active]) ** 2)))
        scanned.append((lag, rms))
        if rms < best[1]:
            best = (lag, rms)
    zero = dict(scanned)[0]
    return {
        "best_lag_frames": int(best[0]),
        "best_lag_seconds": float(best[0] * 0.02),
        "rms_at_best_lag_rad": float(best[1]),
        "rms_at_zero_lag_rad": float(zero),
        "search_half_width_frames": int(max_lag),
    }


def aggregate(rows: list[dict], active: np.ndarray) -> dict:
    rmse = np.array([row["rmse"] for row in rows])
    corr = np.array([row["correlation"] for row in rows])
    ratio = np.array([row["amplitude_ratio"] for row in rows])
    active_rows = [rows[j] for j in active]
    return {
        "all_joint_rmse_rad": float(np.sqrt(np.mean(rmse**2))),
        "all_joint_rmse_median_rad": float(np.median(rmse)),
        "all_joint_rmse_max_rad": float(rmse.max()),
        "all_joint_rmse_max_joint": rows[int(np.argmax(rmse))]["joint"],
        "mean_correlation": float(corr.mean()),
        "median_correlation": float(np.median(corr)),
        "mean_amplitude_ratio": float(np.nanmean(ratio)),
        "active_joint_rmse_rad": float(
            np.sqrt(np.mean([row["rmse"] ** 2 for row in active_rows]))
        ),
        "active_joint_mean_correlation": float(
            np.mean([row["correlation"] for row in active_rows])
        ),
    }


def write_per_joint(path: Path, rows: list[dict], active: np.ndarray) -> None:
    active_set = set(int(j) for j in active)
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(
            handle, fieldnames=["active"] + list(rows[0].keys()), lineterminator="\n"
        )
        writer.writeheader()
        for index, row in enumerate(rows):
            writer.writerow({"active": int(index in active_set), **row})


def write_per_frame(
    path: Path,
    frames: dict,
    joint_names: tuple[str, ...],
    sim: np.ndarray,
    real: np.ndarray,
    base_pos: np.ndarray,
    base_quat: np.ndarray,
) -> None:
    error = sim - real
    # Angle between the pelvis body z axis and world z, as ``TiltFromQuat`` computes it.
    tilt = np.degrees(
        np.arccos(np.clip(1.0 - 2.0 * (base_quat[:, 1] ** 2 + base_quat[:, 2] ** 2), -1.0, 1.0))
    )
    header = [
        "frame",
        "rms_active_rad",
        "peak_active_rad",
        "max_abs_error_all_rad",
        "sim_base_z",
        "sim_base_tilt_deg",
    ]
    header += [f"err_{name}" for name in joint_names]
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(header)
        for frame in range(len(sim)):
            writer.writerow(
                [
                    frame,
                    f"{frames['rms'][frame]:.9g}",
                    f"{frames['peak'][frame]:.9g}",
                    f"{np.abs(error[frame]).max():.9g}",
                    f"{base_pos[frame, 2]:.9g}",
                    f"{tilt[frame]:.9g}",
                ]
                + [f"{value:.9g}" for value in error[frame]]
            )


def plot_joint_compare(
    path: Path,
    sim: np.ndarray,
    real: np.ndarray,
    joint_names: tuple[str, ...],
    active: np.ndarray,
    dt: float,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    count = len(active)
    rows = (count + 1) // 2
    figure, axes = plt.subplots(rows, 2, figsize=(13.0, 2.2 * rows), sharex=True)
    axes = np.atleast_1d(axes).ravel()
    time_axis = np.arange(len(sim)) * dt
    for panel, joint in enumerate(active):
        axis = axes[panel]
        axis.plot(time_axis, sim[:, joint], "-", color="#1f4e79", linewidth=1.2)
        axis.plot(
            time_axis,
            real[:, joint],
            "--",
            color="#c00000",
            linewidth=1.2,
            alpha=0.9,
        )
        axis.set_ylabel("rad", fontsize=8)
        axis.set_title(
            f"{joint_names[joint].removesuffix('_joint')}"
            f"  rmse={np.sqrt(np.mean((sim[:, joint] - real[:, joint]) ** 2)):.3f}"
            f"  r={_correlation(sim[:, joint], real[:, joint]):.2f}"
            f"  amp={sim[:, joint].std() / max(real[:, joint].std(), 1e-9):.2f}",
            fontsize=8,
        )
        axis.grid(alpha=0.3)
        axis.tick_params(labelsize=7)
    for axis in axes[len(active) :]:
        axis.set_visible(False)
    for axis in axes[max(0, len(active) - 2) : len(active)]:
        axis.set_xlabel("time since the first frame, s", fontsize=8)
    axes[0].plot([], [], "-", color="#1f4e79", label="simulated (solid)")
    axes[0].plot([], [], "--", color="#c00000", label="real robot (dashed)")
    axes[0].legend(fontsize=7, loc="best")
    figure.suptitle(
        "X2 tennis a+t lane: closed-loop replay in the training simulator, "
        "ball observation injected from the log",
        fontsize=9,
    )
    figure.tight_layout(rect=(0, 0, 1, 0.97))
    figure.savefig(path, dpi=140)
    plt.close(figure)


def save_trajectories(path: Path, payload: dict) -> None:
    np.savez_compressed(path, **payload)


def _json_default(value):
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (set, tuple)):
        return list(value)
    raise TypeError(f"not JSON serialisable: {type(value).__name__}")


def save_report(path: Path, payload: dict) -> None:
    with open(path, "w") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True, default=_json_default)
        handle.write("\n")
