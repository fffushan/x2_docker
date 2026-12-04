#!/usr/bin/env python3
"""Level 1 validation of the planar root-state EKF on a recorded capture.

Level 1 means internal consistency only, because the capture has no ground truth
for root velocity:

  1. preflight: gravity removal residual, and the two IMUs compared
  2. the UWB lever arm, which must be removed because the sensor is not on the root
  3. a process-noise scan, tuned so the innovations are consistent
  4. the filter stays bounded while the robot stands still
  5. the 50 Hz output is smooth, unlike a raw finite difference of the UWB pose
  6. the frame offset and the accelerometer bias converge

Level 1 does not measure accuracy.  That needs synthetic ground truth (see
`test_planar_ekf.py`) and a simulation twin.

    python3 validate_level1.py --streams streams.npz --out level1
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from planar_ekf import (CHI2_2DOF_999, G, PlanarEkfParams, horizontal_acceleration,
                        quat_to_matrix_wxyz, run_filter)


def gyro_integrated_attitude(streams: dict) -> np.ndarray:
    """Attitude from integrating the gyro, seeded by the first recorded attitude.

    The recorded attitude is verified not to lag (best lag 0 ms, agreement 0.02 deg
    at rest).  Under dynamic motion it differs from the gyro integral by 1.24 deg
    (median) and up to 4.59 deg, and using the gyro integral lowers the UWB
    innovations, so both are worth comparing.
    """
    q, w, t = streams["q_imu"], streams["w_imu"], streams["t_imu"]

    def qmul(a, b):
        w1, x1, y1, z1 = a
        w2, x2, y2, z2 = b
        return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                         w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                         w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                         w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])

    out = np.zeros_like(q)
    out[0] = q[0] / np.linalg.norm(q[0])
    for i in range(1, len(q)):
        d = w[i - 1] * (t[i] - t[i - 1])
        ang = np.linalg.norm(d)
        dq = np.r_[np.cos(ang / 2), np.sin(ang / 2) * d / ang] if ang > 1e-12 else np.array([1.0, 0, 0, 0])
        out[i] = qmul(out[i - 1], dq)
        out[i] /= np.linalg.norm(out[i])
    return out


def chest_attitude_on_imu_grid(streams: dict) -> np.ndarray | None:
    """Nearest-neighbour the chest IMU attitude onto the pelvis IMU timestamps."""
    if not len(streams.get("q_chest", [])):
        return None
    idx = np.searchsorted(streams["t_chest"], streams["t_imu"])
    idx = np.clip(idx, 0, len(streams["t_chest"]) - 1)
    return streams["q_chest"][idx]

# Geometric candidates for the UWB sensor, in the body frame, metres.
# The model puts torso_link 0.155 m above the pelvis, and the chest mesh
# (torso_plus_link.STL) spans x [-0.180, +0.108], z [-0.018, +0.374] in that
# frame.  The sensor sits at the top rear edge of the chest.
LEVER_CANDIDATES = [
    ("none (sensor treated as the root)", (0.0, 0.0, 0.0)),
    ("torso_link only, chest attitude", (0.0, 0.0, 0.155)),
    ("torso_link only", (0.0, 0.0, 0.155)),
    ("chest top edge", (-0.16, 0.08, 0.45)),
    ("chest meshes low", (-0.16, 0.08, 0.35)),
    ("chest meshes high", (-0.16, 0.08, 0.50)),
    ("chest, no lateral", (-0.16, 0.0, 0.45)),
]


def preflight(streams: dict) -> dict:
    t = streams["t_imu"]
    f = streams["f_imu"]
    q = streams["q_imu"]
    window = t < min(13.0, 0.25 * t[-1])
    rest = np.array([horizontal_acceleration(f[i], q[i]) for i in np.flatnonzero(window)[::5]])
    out = {
        "stationary_samples": int(window.sum()),
        "stationary_seconds": float(t[window][-1] - t[window][0]),
        "horiz_accel_mean": [float(rest[:, 0].mean()), float(rest[:, 1].mean())],
        "horiz_accel_std": [float(rest[:, 0].std(ddof=1)), float(rest[:, 1].std(ddof=1))],
        "horiz_accel_rms": float(np.sqrt((rest ** 2).sum(axis=1).mean())),
        "specific_force_mean_norm": float(np.linalg.norm(f[window].mean(axis=0))),
    }
    if streams.get("q_chest") is not None and len(streams["q_chest"]) > 10:
        tc, fc, qc = streams["t_chest"], streams["f_chest"], streams["q_chest"]
        idx = np.searchsorted(tc, t[::50])
        idx = idx[idx < len(tc)]
        chest = np.array([horizontal_acceleration(fc[i], qc[i]) for i in idx])
        pelvis = np.array([horizontal_acceleration(f[i], q[i]) for i in np.flatnonzero(t[::50])[:len(idx)]])
        diff = chest - pelvis
        out["chest_vs_pelvis_horiz_accel_rms"] = float(np.sqrt((diff ** 2).sum(axis=1).mean()))
        out["chest_vs_pelvis_horiz_accel_max"] = float(np.linalg.norm(diff, axis=1).max())
        # gravity direction in each body frame: the angle between them is the tilt
        def up(qq):
            return quat_to_matrix_wxyz(qq).T @ np.array([0.0, 0.0, -1.0])
        upc = np.array([up(qq) for qq in qc[idx]])
        upp = np.array([up(qq) for qq in q[idx]])
        ang = np.degrees(np.arccos(np.clip((upc * upp).sum(axis=1), -1.0, 1.0)))
        out["chest_vs_pelvis_tilt_deg"] = {"p50": float(np.median(ang)),
                                           "p95": float(np.quantile(ang, 0.95)),
                                           "max": float(ang.max())}
    return out


def raw_fd_velocity(streams: dict) -> dict:
    t, p = streams["t_uwb"], streams["p_uwb"]
    dt = np.diff(t)
    ok = dt > 0.2
    v = np.diff(p, axis=0)[ok] / dt[ok][:, None]
    return {"samples": int(ok.sum()), "speed_p50": float(np.median(np.linalg.norm(v, axis=1))),
            "speed_p95": float(np.quantile(np.linalg.norm(v, axis=1), 0.95)),
            "speed_max": float(np.linalg.norm(v, axis=1).max()),
            "step_jump_p50": float(np.median(np.linalg.norm(np.diff(v, axis=0), axis=1))),
            "step_jump_max": float(np.linalg.norm(np.diff(v, axis=0), axis=1).max())}


def run_case(streams: dict, sigma_acc: float, lever_arm=(0.0, 0.0, 0.0),
             sigma_pos: float = 0.05):
    params = PlanarEkfParams(sigma_acc=sigma_acc, sigma_pos=sigma_pos, lever_arm=tuple(lever_arm))
    res = run_filter(streams["t_imu"], streams["f_imu"], streams["q_imu"],
                     streams["t_uwb"], streams["stamp_uwb"], streams["p_uwb"], params,
                     q_lever=chest_attitude_on_imu_grid(streams))
    return res, params


def summarise(name: str, res, params: PlanarEkfParams, streams: dict) -> dict:
    t = res.t
    speed = np.linalg.norm(res.x[:, 2:4], axis=1)
    rest = t < min(13.0, 0.25 * t[-1])
    nis = res.nis
    decim = np.linspace(t[0], t[-1], int((t[-1] - t[0]) * 50) + 1)
    v50 = np.column_stack([np.interp(decim, t, res.x[:, 2]), np.interp(decim, t, res.x[:, 3])])
    dv50 = np.linalg.norm(np.diff(v50, axis=0), axis=1)
    return {
        "case": name,
        "sigma_acc": params.sigma_acc,
        "lever_arm": list(params.lever_arm),
        "accepted_updates": int(res.accepted.size),
        "rejected_late": int(res.rejected_late),
        "rejected_stale": int(res.rejected_stale),
        "gate_rejections": int(res.nis_rejected.size),
        "escapes": int(res.escapes),
        "nis_mean": float(nis.mean()) if nis.size else None,
        "nis_median": float(np.median(nis)) if nis.size else None,
        "rest_speed_mean": float(speed[rest].mean()),
        "rest_speed_p95": float(np.quantile(speed[rest], 0.95)),
        "rest_speed_max": float(speed[rest].max()),
        "speed_p50": float(np.median(speed)), "speed_p95": float(np.quantile(speed, 0.95)),
        "speed_max": float(speed.max()),
        "v50_step_p50": float(np.median(dv50)), "v50_step_max": float(dv50.max()),
        "v50_samples": int(v50.shape[0]),
        "psi_rad": float(res.x[-1, 6]), "psi_sigma_rad": float(np.sqrt(res.p_diag[-1, 6])),
        "psi_converged_s": _convergence_time(t, np.sqrt(res.p_diag[:, 6]), 0.05),
        "bias": [float(res.x[-1, 4]), float(res.x[-1, 5])],
        "bias_sigma": [float(np.sqrt(res.p_diag[-1, 4])), float(np.sqrt(res.p_diag[-1, 5]))],
        "position_vs_uwb_rms": float(np.sqrt((res.residual_m ** 2).mean())),
        "position_vs_uwb_max": float(res.residual_m.max()),
    }


def _convergence_time(t: np.ndarray, sigma: np.ndarray, level: float) -> float | None:
    idx = np.flatnonzero(sigma < level)
    return float(t[idx[0]]) if idx.size else None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--streams", required=True)
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--sigma-acc", type=float, default=None)
    ap.add_argument("--lever-arm", type=float, nargs=3, default=None,
                    metavar=("X", "Y", "Z"))
    ap.add_argument("--attitude", choices=("recorded", "gyro"), default="recorded")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    raw = np.load(args.streams)
    streams = {k: raw[k] for k in raw.files}
    if args.attitude == "gyro":
        streams["q_imu"] = gyro_integrated_attitude(streams)

    report: dict = {"inputs": {"streams": str(args.streams),
                               "imu_samples": int(len(streams["t_imu"])),
                               "uwb_samples": int(len(streams["t_uwb"])),
                               "duration_s": float(streams["t_imu"][-1]),
                               "attitude": args.attitude,
                               "gate_nis": CHI2_2DOF_999}}
    report["preflight"] = preflight(streams)
    report["raw_uwb_finite_difference"] = raw_fd_velocity(streams)

    scan = []
    for sigma_acc in (0.02, 0.05, 0.1, 0.2, 0.35, 0.6, 1.0):
        res, params = run_case(streams, sigma_acc)
        scan.append(summarise(f"sigma_acc={sigma_acc}", res, params, streams))
    report["scan"] = scan

    chosen_sigma = args.sigma_acc
    if chosen_sigma is None:
        consistent = [row for row in scan if row["nis_mean"] is not None and row["nis_mean"] <= 2.2]
        chosen_sigma = (consistent[-1] if consistent else scan[len(scan) // 2])["sigma_acc"]
    report["chosen_sigma_acc"] = chosen_sigma

    lever_rows = []
    for name, lever in LEVER_CANDIDATES:
        res, params = run_case(streams, chosen_sigma, lever)
        row = summarise(name, res, params, streams)
        lever_rows.append(row)
    report["lever_scan"] = lever_rows

    primary = ([row for row in lever_rows if row["case"] == "chest top edge"] or lever_rows)[0]
    report["primary_case"] = primary
    baseline = [row for row in lever_rows if row["case"].startswith("none")][0]
    report["lever_effect"] = {
        "case": primary["case"],
        "position_x_m": primary["bias"] and None,
    }
    # quantify how much the lever arm changes the reported root state
    res_primary, _ = run_case(streams, chosen_sigma, LEVER_CANDIDATES[2][1])
    res_none, _ = run_case(streams, chosen_sigma, (0.0, 0.0, 0.0))
    dp = res_primary.x[:, :2] - res_none.x[:, :2]
    dv = res_primary.x[:, 2:4] - res_none.x[:, 2:4]
    report["lever_effect"] = {
        "case": LEVER_CANDIDATES[2][0],
        "root_position_shift_rms_m": float(np.sqrt((dp ** 2).sum(axis=1).mean())),
        "root_position_shift_max_m": float(np.linalg.norm(dp, axis=1).max()),
        "root_velocity_difference_rms_ms": float(np.sqrt((dv ** 2).sum(axis=1).mean())),
        "root_velocity_difference_max_ms": float(np.linalg.norm(dv, axis=1).max()),
        "steady_state_position_difference_m": float(np.linalg.norm(dp[res_primary.t > 40].mean(axis=0))),
    }

    with (out / "level1-report.json").open("w") as fh:
        json.dump(report, fh, indent=2, sort_keys=True)
    text = render(report)
    print(text)
    (out / "level1-report.txt").write_text(text)
    for name, lever in LEVER_CANDIDATES:
        res, _ = run_case(streams, chosen_sigma, lever)
        tag = name.split()[0]
        np.savez_compressed(out / f"level1-state-{tag}.npz", t=res.t, x=res.x, p_diag=res.p_diag,
                            accepted=res.accepted, nis=res.nis, residual_m=res.residual_m)
    print(f"\n[level1] wrote {out}/level1-report.json, level1-report.txt and per-case states")
    return 0


def render(report: dict) -> str:
    lines = []
    inp = report["inputs"]
    lines.append("Level 1 validation of the planar root-state EKF")
    lines.append(f"  input: {inp['imu_samples']} IMU samples, {inp['uwb_samples']} UWB samples, "
                 f"{inp['duration_s']:.3f} s")
    pf = report["preflight"]
    lines.append("")
    lines.append("1. Preflight (stationary segment)")
    lines.append(f"   horizontal acceleration after gravity removal: mean "
                 f"[{pf['horiz_accel_mean'][0]:+.5f}, {pf['horiz_accel_mean'][1]:+.5f}] m/s^2, "
                 f"std [{pf['horiz_accel_std'][0]:.5f}, {pf['horiz_accel_std'][1]:.5f}], "
                 f"RMS {pf['horiz_accel_rms']:.5f} m/s^2")
    lines.append(f"   |mean specific force| {pf['specific_force_mean_norm']:.4f} m/s^2 vs g = {G:.4f}")
    if "chest_vs_pelvis_tilt_deg" in pf:
        til = pf["chest_vs_pelvis_tilt_deg"]
        lines.append(f"   chest vs pelvis IMU: tilt p50 {til['p50']:.3f} deg, p95 {til['p95']:.3f} deg, "
                     f"max {til['max']:.3f} deg")
        lines.append(f"   chest vs pelvis horizontal acceleration difference RMS "
                     f"{pf['chest_vs_pelvis_horiz_accel_rms']:.5f} m/s^2")
    fd = report["raw_uwb_finite_difference"]
    lines.append("")
    lines.append("2. Raw UWB finite difference, for comparison")
    lines.append(f"   {fd['samples']} intervals: speed p50 {fd['speed_p50']:.4f}, p95 {fd['speed_p95']:.4f}, "
                 f"max {fd['speed_max']:.4f} m/s")
    lines.append(f"   sample-to-sample speed jump: p50 {fd['step_jump_p50']:.4f}, "
                 f"max {fd['step_jump_max']:.4f} m/s")
    lines.append("")
    lines.append("3. Process-noise scan, lever arm ignored (mean NIS should be near 2)")
    lines.append(f"   {'sigma_acc':>9} {'mean NIS':>9} {'gate rej':>9} {'escapes':>8} "
                 f"{'rest |v| p95':>12} {'speed max':>10} {'psi rad':>8}")
    for row in report["scan"]:
        nis = row["nis_mean"]
        lines.append(f"   {row['sigma_acc']:>9.3f} {nis if nis is None else round(nis, 3):>9} "
                     f"{row['gate_rejections']:>9} {row['escapes']:>8} {row['rest_speed_p95']:>12.4f} "
                     f"{row['speed_max']:>10.3f} {row['psi_rad']:>8.4f}")
    lines.append("")
    lines.append(f"4. Lever-arm scan at sigma_acc {report['chosen_sigma_acc']} m/s^2")
    lines.append(f"   {'case':<34} {'rest |v| p95':>12} {'speed max':>10} {'NIS':>7} {'esc':>4} "
                 f"{'resid RMS':>10} {'psi rad':>8}")
    for row in report["lever_scan"]:
        lines.append(f"   {row['case']:<34} {row['rest_speed_p95']:>12.4f} {row['speed_max']:>10.3f} "
                     f"{row['nis_mean']:>7.3f} {row['escapes']:>4} "
                     f"{row['position_vs_uwb_rms']:>10.4f} {row['psi_rad']:>8.4f}")
    le = report["lever_effect"]
    lines.append(f"   effect of removing the chest-height lever arm ({le['case']}):")
    lines.append(f"     root position changes by RMS {le['root_position_shift_rms_m']:.4f} m, "
                 f"max {le['root_position_shift_max_m']:.4f} m")
    lines.append(f"     root velocity changes by RMS {le['root_velocity_difference_rms_ms']:.4f} m/s, "
                 f"max {le['root_velocity_difference_max_ms']:.4f} m/s")
    lines.append(f"     steady-state position difference "
                 f"{le['steady_state_position_difference_m']:.4f} m")
    c = report["primary_case"]
    lines.append("")
    lines.append(f"5. Primary case: {c['case']}, sigma_acc {c['sigma_acc']}, lever arm {c['lever_arm']}")
    lines.append(f"   UWB updates accepted {c['accepted_updates']}, stale {c['rejected_stale']}, "
                 f"late {c['rejected_late']}, gate rejections {c['gate_rejections']}, escapes {c['escapes']}")
    lines.append(f"   NIS: mean {c['nis_mean']:.3f}, median {c['nis_median']:.3f}")
    lines.append(f"   filter position against the UWB samples: RMS {c['position_vs_uwb_rms']:.4f} m, "
                 f"max {c['position_vs_uwb_max']:.4f} m")
    lines.append("")
    lines.append("6. Boundedness at rest (the robot is standing)")
    lines.append(f"   estimated root speed: mean {c['rest_speed_mean']:.4f}, p95 {c['rest_speed_p95']:.4f}, "
                 f"max {c['rest_speed_max']:.4f} m/s")
    lines.append(f"   over the whole capture: p50 {c['speed_p50']:.3f}, p95 {c['speed_p95']:.3f}, "
                 f"max {c['speed_max']:.3f} m/s")
    lines.append("")
    lines.append("7. 50 Hz output smoothness")
    lines.append(f"   {c['v50_samples']} resampled samples: step p50 {c['v50_step_p50']:.6f} m/s, "
                 f"max {c['v50_step_max']:.6f} m/s")
    lines.append(f"   the raw UWB finite difference jumps {fd['step_jump_p50']:.4f} m/s at each 1 Hz update")
    lines.append("")
    lines.append("8. Estimated constants")
    lines.append(f"   frame offset psi {c['psi_rad']:+.4f} rad ({np.degrees(c['psi_rad']):+.2f} deg), "
                 f"sigma {c['psi_sigma_rad']:.4f} rad, below 0.05 rad after {c['psi_converged_s']} s")
    lines.append(f"   accelerometer bias [{c['bias'][0]:+.5f}, {c['bias'][1]:+.5f}] m/s^2, "
                 f"sigma [{c['bias_sigma'][0]:.5f}, {c['bias_sigma'][1]:.5f}]")
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
