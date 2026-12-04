#!/usr/bin/env python3
"""Fit the full body-to-pelvis transform from balls resting on the floor.

Each sample is one scalar equation.  The ball is at rest on the floor, so its centre is one ball
radius above the plane the SOLES define in the pelvis frame:

    n_i . (R p_body_i + t) = d_i + r

`n_i`, `d_i` come from the joint encoders through the baked model, `p_body_i` from the motion
capture, and `R`, `t` are the six unknowns.  One equation per sample means six samples are a
minimum, and the samples must carry at least three linearly independent floor normals: with a
single posture the equations only see the vector `R^T n`, which leaves a rotation about `n` and a
translation across the floor undetermined.

The tool reports what the data actually constrain, not only the fit: the rank of the Jacobian, the
weakest direction, the 1-sigma uncertainties, a leave-one-out error, and the same fit with the
one-DOF yaw-only model for comparison.

  python3 tools/mocap_yaw_align.py --config <yaml> --record yaw.csv     # collect
  python3 tools/mocap_body_fit.py --csv yaw.csv --config <yaml>         # fit
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

BALL_RADIUS_M = 0.0335
OLD_RPY_DEG = (-9.463005, 4.868461, 104.660342)
OLD_T_M = (0.038219, 0.001777, 0.023853)


def rotvec_to_matrix(w) -> np.ndarray:
    """Rodrigues, without scipy."""
    w = np.asarray(w, float)
    theta = float(np.linalg.norm(w))
    if theta < 1e-12:
        return np.eye(3)
    k = w / theta
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * (K @ K)


def matrix_to_rotvec(R: np.ndarray) -> np.ndarray:
    cos_theta = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    theta = math.acos(cos_theta)
    if theta < 1e-9:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(theta))
    return axis * theta


def rpy_to_matrix(rpy_rad) -> np.ndarray:
    roll, pitch, yaw = rpy_rad
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R: np.ndarray):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(pitch)) < 1e-9:
        return [math.atan2(-R[1, 2], R[1, 1]), pitch, 0.0]
    return [math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])]


def residuals(params, samples):
    R = rotvec_to_matrix(params[:3])
    t = params[3:]
    return np.array([float(s["n"] @ (R @ s["p_body"] + t)) - s["target"] for s in samples])


def jacobian(params, samples, step=1e-6):
    """Finite differences, so the reported conditioning and rank use the same model as the fit."""
    base = residuals(params, samples)
    J = np.zeros((len(samples), 6))
    for k in range(6):
        bumped = np.array(params, float)
        bumped[k] += step
        J[:, k] = (residuals(bumped, samples) - base) / step
    return J


def residuals3(params, samples, t_fixed):
    """Rotation only: the translation is held at the value already in the config."""
    R = rotvec_to_matrix(params[:3])
    t = np.asarray(t_fixed, float)
    return np.array([float(s["n"] @ (R @ s["p_body"] + t)) - s["target"] for s in samples])


def jacobian3(params, samples, t_fixed, step=1e-6):
    base = residuals3(params, samples, t_fixed)
    J = np.zeros((len(samples), 3))
    for k in range(3):
        bumped = np.array(params, float)
        bumped[k] += step
        J[:, k] = (residuals3(bumped, samples, t_fixed) - base) / step
    return J


def fit3(samples, R0, t_fixed, robust=False):
    from scipy.optimize import least_squares

    result = least_squares(residuals3, matrix_to_rotvec(R0), args=(samples, t_fixed),
                           method="trf", x_scale=[0.05, 0.05, 0.05],
                           loss="soft_l1" if robust else "linear",
                           f_scale=0.02 if robust else 1.0, max_nfev=20000)
    return result.x, result


def fit(samples, R0, t0, robust=False):
    from scipy.optimize import least_squares

    x0 = np.concatenate([matrix_to_rotvec(R0), np.asarray(t0, float)])
    result = least_squares(residuals, x0, args=(samples,), method="trf",
                           x_scale=[0.05, 0.05, 0.05, 0.01, 0.01, 0.01],
                           loss="soft_l1" if robust else "linear",
                           f_scale=0.02 if robust else 1.0, max_nfev=20000)
    return result.x, result


def yaw_only_fit(samples, R_old, t_old):
    """The hypothesis that only a rotation about the body z changed, as a nested model."""
    best = None
    for deg in np.arange(-180.0, 180.0, 0.02):
        psi = math.radians(float(deg))
        R = R_old @ np.array([[math.cos(psi), -math.sin(psi), 0.0],
                              [math.sin(psi), math.cos(psi), 0.0],
                              [0.0, 0.0, 1.0]])
        r = np.array([float(s["n"] @ (R @ s["p_body"] + t_old)) - s["target"] for s in samples])
        ss = float(r @ r)
        if best is None or ss < best[1]:
            best = (psi, ss)
    return best[0], math.sqrt(best[1] / max(len(samples), 1))


def geometry(samples):
    """What the sample set can and cannot see: reach drives the rotation, spread breaks the
    yaw-versus-translation degeneracy, and normal diversity drives the translation along the
    normal."""
    reach = [float(np.linalg.norm(s["p_body"])) for s in samples]
    pts = np.array([s["p_body"] for s in samples])
    lateral = max((float(np.linalg.norm((a - b)[:2])) for i, a in enumerate(pts)
                   for b in pts[i + 1:]), default=0.0)
    return {"reach_median": float(np.median(reach)), "reach_min": min(reach), "reach_max": max(reach),
            "lateral_spread": lateral}


def angular_equivalent_deg(samples, distance_m):
    """A residual in metres divided by the ball reach is an angle.  Comparing raw millimetres
    between collections at different distances is meaningless: the same rotation error makes a
    bigger residual on a far ball."""
    g = geometry(samples)
    return math.degrees(distance_m / max(g["reach_median"], 1e-6))


def rounding_angles(samples):
    """Distinct sole normals, clustered at 5 degrees, to show how much excitation there is."""
    clusters = []
    for s in samples:
        if not any(math.degrees(math.acos(max(-1.0, min(1.0, float(s["n"] @ c))))) < 5.0
                   for c in clusters):
            clusters.append(s["n"])
    return clusters


def load_csv(path: str, radius: float):
    samples = []
    skipped = 0
    with open(path) as handle:
        for row in csv.DictReader(handle):
            try:
                sample = {
                    "p_body": np.array([float(row["px"]), float(row["py"]), float(row["pz"])]),
                    "n": np.array([float(row["nx"]), float(row["ny"]), float(row["nz"])]),
                    "target": float(row["offset"]) + radius,
                }
                if row.get("body_valid") not in (None, "", "1"):
                    skipped += 1
                    continue                      # the mocap had no fix for that hold
                if row.get("bwu"):
                    sample["world_z"] = float(row["bwu"])          # component along the UP axis
                elif row.get("bwz"):
                    sample["world_z"] = float(row["bwz"])
                samples.append(sample)
            except (KeyError, ValueError) as error:
                raise SystemExit(f"{path}: bad row {row}: {error}")
    if skipped:
        print(f"{skipped} rows skipped: the mocap body was not tracking")
    return samples


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True, help="samples written by mocap_yaw_align.py --record")
    ap.add_argument("--config", help="hardware yaml: gives the old transform to start from")
    ap.add_argument("--old-rpy-deg", nargs=3, type=float, default=list(OLD_RPY_DEG))
    ap.add_argument("--old-t-m", nargs=3, type=float, default=list(OLD_T_M))
    ap.add_argument("--ball-radius", type=float, default=BALL_RADIUS_M)
    ap.add_argument("--fix-translation", action="store_true",
                    help="fit the three angles only, holding the configured translation: this is"
                         " the mode for a re-created body whose origin is still the marker"
                         " centroid")
    ap.add_argument("--robust", action="store_true", help="soft-L1 loss, for one bad placement")
    ap.add_argument("--json")
    args = ap.parse_args()

    if args.config:
        import yaml

        with open(args.config) as handle:
            root = yaml.safe_load(handle) or {}
        mocap = (((root.get("hardware") or root).get("ball_observation") or {}).get("mocap") or {})
        old_rpy = [math.radians(float(v)) for v in mocap["rotation_body_to_pelvis_rpy_deg"]]
        old_t = np.array([float(v) for v in mocap["translation_body_origin_in_pelvis_m"]])
    else:
        old_rpy = [math.radians(v) for v in args.old_rpy_deg]
        old_t = np.array(args.old_t_m, float)
    R_old, t_old = rpy_to_matrix(old_rpy), old_t

    samples = load_csv(args.csv, args.ball_radius)
    if len(samples) < 6:
        print(f"{len(samples)} samples: six are the minimum for six unknowns. Collect more.")
    clusters = rounding_angles(samples)
    print(f"{len(samples)} samples, {len(clusters)} distinct sole normals")
    if len(clusters) < 3:
        print("  WARNING: fewer than three distinct normals.  One posture leaves a rotation about"
              " the normal and a translation across the floor undetermined.")

    if args.fix_translation:
        params, result = fit3(samples, R_old, t_old, robust=args.robust)
        R = rotvec_to_matrix(params[:3])
        t = np.asarray(t_old, float)
        resid = residuals3(params, samples, t_old)
        rms = float(np.sqrt(np.mean(resid ** 2)))
        J = jacobian3(params, samples, t_old)
        print("\nmode: 3 angles, translation held at the configured value")
        print(f"fit: rms {1000*rms:.2f} mm, worst {1000*np.abs(resid).max():.2f} mm"
              f" (sample {int(np.argmax(np.abs(resid)))+1})")
        S = np.linalg.svd(J, compute_uv=False)
        rank = int(np.sum(S > max(S[0], 1e-12) * 1e-6)) if S.size else 0
        print(f"rank of the information: {rank}/3   singular values "
              f"{', '.join(f'{s:.3g}' for s in S)}")
        if rank < 3:
            print("  WARNING: one floor normal cannot fix all three angles.  Two tilts with"
                  " different normals are the minimum.")
        dof = max(len(samples) - 3, 1)
        cov = (float(resid @ resid) / dof) * np.linalg.pinv(J.T @ J)
        rot_sigma = np.degrees(np.sqrt(np.clip(np.diag(cov), 0, None)))
        worst_rot = math.degrees(float(np.sqrt(max(np.linalg.eigvalsh(cov).max(), 0.0))))
        print(f"1-sigma rotation {np.round(rot_sigma, 3)} deg (rotvec axes),"
              f" worst direction {worst_rot:.2f} deg")
        psi, yaw_rms = yaw_only_fit(samples, R_old, t_old)
        print(f"yaw-only model on the same samples: yaw {math.degrees(psi):+.2f} deg,"
              f" rms {1000*yaw_rms:.2f} mm")
        loo = []
        for i in range(len(samples)):
            rest = samples[:i] + samples[i+1:]
            if len(rest) < 4:
                break
            p_i, _ = fit3(rest, R_old, t_old)
            loo.append(float(residuals3(p_i, [samples[i]], t_old)[0]))
        if loo:
            print(f"leave-one-out: rms {1000*float(np.sqrt(np.mean(np.square(loo)))):.2f} mm,"
                  f" worst {1000*max(abs(v) for v in loo):.2f} mm")
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(R_old.T @ R)) - 1) / 2))))
        print(f"rotation change from the configured value: {angle:.2f} deg")
        if 1000 * rms > 8.0:
            print("  the residual is too large for rotation only: the translation probably changed"
                  " as well, so run again without --fix-translation")
        else:
            print("  note: rotation-only cannot SEE a translation change.  A 50 mm single-axis"
                  " origin shift leaves only ~3 mm of residual and biases these angles by ~2 deg;"
                  " a two-axis shift of the same size shows as ~10 mm")
        rpy = [math.degrees(v) for v in matrix_to_rpy(R)]
        print("\nrotation_body_to_pelvis_rpy_deg:"
              f" [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]   # order is [roll, pitch, yaw]")
        print("translation_body_origin_in_pelvis_m: unchanged"
              f" [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]")
        verdict_ok = (rank == 3 and 1000 * rms <= 5.0 and worst_rot <= 1.0
                      and (not loo or 1000 * float(np.sqrt(np.mean(np.square(loo)))) <= 10.0))
        print("VERDICT: " + ("ADOPTABLE" if verdict_ok else
                             "NOT ADOPTABLE - see the numbers above"))
        if args.json:
            Path(args.json).write_text(json.dumps({
                "mode": "rotation_only", "samples": len(samples),
                "distinct_normals": len(clusters), "rms_m": rms, "rank": rank,
                "singular_values": S.tolist(), "rotation_rpy_deg": rpy,
                "translation_m": t.tolist(), "rotation_sigma_deg": rot_sigma.tolist(),
                "worst_rotation_sigma_deg": worst_rot,
                "yaw_only": {"yaw_deg": math.degrees(psi), "rms_m": yaw_rms},
                "leave_one_out_rms_m": (float(np.sqrt(np.mean(np.square(loo)))) if loo else None),
                "adoptable": verdict_ok,
            }, indent=1))
            print(f"wrote {args.json}")
        return 0

    params, result = fit(samples, R_old, t_old, robust=args.robust)
    R, t = rotvec_to_matrix(params[:3]), params[3:]
    resid = residuals(params, samples)
    rms = float(np.sqrt(np.mean(resid ** 2)))
    print(f"\nfit: rms {1000*rms:.2f} mm, worst {1000*np.abs(resid).max():.2f} mm"
          f" (sample {int(np.argmax(np.abs(resid)))+1})")

    J = jacobian(params, samples)
    U, S, Vt = np.linalg.svd(J, full_matrices=False)
    rank = int(np.sum(S > max(S[0], 1e-12) * 1e-6)) if S.size else 0
    print(f"rank of the information: {rank}/6   singular values "
          f"{', '.join(f'{s:.3g}' for s in S)}")
    if rank < 6:
        weak = Vt[-1]
        print(f"  the least-constrained direction is rotation {np.round(weak[:3], 3)} rad and"
              f" translation {np.round(weak[3:]*1000, 1)} mm; the data cannot see it")

    # Uncertainties: sigma^2 (J^T J)^+ with sigma from the residual, only meaningful when rank 6.
    dof = max(len(samples) - 6, 1)
    sigma2 = float(resid @ resid) / dof
    cov = sigma2 * np.linalg.pinv(J.T @ J)
    rot_sigma = np.degrees(np.sqrt(np.clip(np.diag(cov)[:3], 0, None)))
    t_sigma = 1000 * np.sqrt(np.clip(np.diag(cov)[3:], 0, None))
    # The per-axis numbers hide the worst case, which is what decides usability: report the
    # largest 1-sigma over any direction, not over the coordinate axes.
    worst_rot = math.degrees(float(np.sqrt(max(np.linalg.eigvalsh(cov[:3, :3]).max(), 0.0))))
    worst_t = 1000 * float(np.sqrt(max(np.linalg.eigvalsh(cov[3:, 3:]).max(), 0.0)))
    print(f"1-sigma rotation {np.round(rot_sigma, 3)} deg (rotvec axes),"
          f" translation {np.round(t_sigma, 1)} mm" + ("  [rank deficient: lower bound only]"
                                                       if rank < 6 else ""))
    print(f"worst direction: {worst_rot:.2f} deg of rotation, {worst_t:.1f} mm of translation"
          f"  (dof {len(samples) - 6})")
    if rank == 6:
        v = Vt[-1]
        rot_part, t_part = v[:3], v[3:]
        print(f"  least-constrained combination: rotate about {np.round(rot_part / max(np.linalg.norm(rot_part), 1e-12), 2)}"
              f" and translate along {np.round(t_part / max(np.linalg.norm(t_part), 1e-12), 2)}"
              f" together; it costs {1000*S[-1]/max(len(samples),1):.1f} mm per unit step")

    psi, yaw_rms = yaw_only_fit(samples, R_old, t_old)
    print(f"yaw-only model on the same samples: yaw {math.degrees(psi):+.2f} deg,"
          f" rms {1000*yaw_rms:.2f} mm")
    verdict = ("the yaw-only model is enough" if yaw_rms <= max(2.0 * rms, rms + 0.003)
               else "the yaw-only model is NOT enough")
    print(f"  {verdict}")

    loo = []
    for i in range(len(samples)):
        rest = samples[:i] + samples[i+1:]
        if len(rest) < 6:
            break
        p_i, _ = fit(rest, R_old, t_old)
        loo.append(float(residuals(p_i, [samples[i]])[0]))
    if loo:
        print(f"leave-one-out: rms {1000*float(np.sqrt(np.mean(np.square(loo)))):.2f} mm,"
              f" worst {1000*max(abs(v) for v in loo):.2f} mm")

    # Adoptability is a decision, not a number to eyeball.  The thresholds are the ones the
    # earlier tape and floor calibrations held, so a fit that cannot match them is not shipped.
    problems = []
    if rank < 6:
        problems.append("rank below 6: the data do not determine six parameters")
    if angular_equivalent_deg(samples, rms) > 0.5:
        problems.append(f"residual is {angular_equivalent_deg(samples, rms):.2f} deg of equivalent"
                        f" angle, above 0.5 deg")
    if worst_rot > 1.0:
        problems.append(f"rotation uncertainty {worst_rot:.1f} deg is above 1 deg")
    if worst_t > 20.0:
        problems.append(f"translation uncertainty {worst_t:.0f} mm is above 20 mm")
    loo_rms = float(np.sqrt(np.mean(np.square(loo)))) if loo else None
    if loo_rms is not None and angular_equivalent_deg(samples, loo_rms) > 0.75:
        problems.append(f"leave-one-out error is"
                        f" {angular_equivalent_deg(samples, loo_rms):.2f} deg of equivalent angle,"
                        f" above 0.75 deg")
    norms = [math.degrees(math.acos(max(-1.0, min(1.0, float(a @ b)))))
             for i, a in enumerate(clusters) for b in clusters[i + 1:]]
    g = geometry(samples)
    widest = f", widest pair {max(norms):.1f} deg" if norms else ", only one normal"
    heights = [s["world_z"] for s in samples if "world_z" in s]
    print(f"\nexcitation: {len(samples)} samples, {len(clusters)} distinct normals{widest};"
          f" ball reach {g['reach_min']:.2f}-{g['reach_max']:.2f} m (median {g['reach_median']:.2f});"
          f" lateral spread {g['lateral_spread']:.2f} m")
    print(f"  the residual is {angular_equivalent_deg(samples, rms):.2f} deg of equivalent angle"
          f" at that reach")
    if heights:
        span = max(heights) - min(heights)
        print(f"  ball height in the mocap world spanned {1000*span:.0f} mm"
              f" ({'one floor' if span <= 0.05 else 'NOT one floor'})")
        if span > 0.05:
            problems.append(f"the ball's world height spanned {1000*span:.0f} mm: these samples are"
                            f" not a ball resting on one floor")
    if g["reach_median"] > 4.0:
        problems.append(f"the ball was {g['reach_median']:.1f} m away; that is outside the useful"
                        f" range and not on the robot's floor")
    if problems:
        print("VERDICT: NOT ADOPTABLE - " + "; ".join(problems))
        print("  collect again with more excitation: tilts of 15-25 deg in at least two axes,"
              " balls FAR (1.5-2.5 m, a far ball turns a rotation error into a larger residual),"
              " spread laterally over 1.5 m or more, and 12-16 samples")
    else:
        print("VERDICT: ADOPTABLE")
    if problems:
        print("  collect again with more excitation: tilts of 15-25 deg in at least two axes,"
              " balls FAR (1.5-2.5 m), spread laterally over 1.5 m or more, 12-16 samples")

    rpy = [math.degrees(v) for v in matrix_to_rpy(R)]
    print("\nrotation_body_to_pelvis_rpy_deg:"
          f" [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]   # order is [roll, pitch, yaw]")
    print("translation_body_origin_in_pelvis_m:"
          f" [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]")

    if args.json:
        Path(args.json).write_text(json.dumps({
            "samples": len(samples), "distinct_normals": len(clusters),
            "rms_m": rms, "rank": rank, "singular_values": S.tolist(),
            "rotation_rpy_deg": rpy, "translation_m": t.tolist(),
            "rotation_sigma_deg": rot_sigma.tolist(), "translation_sigma_mm": t_sigma.tolist(),
            "yaw_only": {"yaw_deg": math.degrees(psi), "rms_m": yaw_rms, "sufficient": verdict},
            "leave_one_out_rms_m": (float(np.sqrt(np.mean(np.square(loo)))) if loo else None),
        }, indent=1))
        print(f"wrote {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
