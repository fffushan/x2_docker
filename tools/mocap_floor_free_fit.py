#!/usr/bin/env python3
"""Fit the body-to-pelvis transform and the mocap floor together, from standing holds.

No tape and no ball.  Each hold gives four equations: three from the sole-plane normal measured
through the joint encoders, one from that plane's offset.  Nine unknowns are fitted at once:

    n_W, d_W   the mocap's floor plane in the WORLD  (3 dof: two for the normal, one offset)
    R, t       the rigid body->pelvis transform      (6 dof)

The world floor is an unknown on purpose.  The measured floor normal is 0.42 deg off world +Z, and
forcing it horizontal costs 0.52 deg of azimuth, so assuming it is not free.  Fitting it is what
keeps the answer independent of any single earlier survey.

Per hold, with `R_b` the body orientation from the mocap and `c` its world position:

    normal   R R_b n_W = n_P          (the sole normal in the pelvis frame, from FK)
    offset   d_W - n_W . c + n_P . t = d_P

  python3 tools/mocap_floor_free_fit.py --csv holds.csv
  python3 tools/mocap_floor_free_fit.py --csv holds.csv --config <hardware yaml> --json fit.json

The CSV comes from `mocap_yaw_align.py --record`, which stores the sole plane, the body position
and the body quaternion per hold.  The ball is irrelevant to this fit.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

OLD_RPY_DEG = (-9.463005, 4.868461, 104.660342)
OLD_T_M = (0.038219, 0.001777, 0.023853)
UP_WORLD = np.array([0.0, 0.0, 1.0])


def rotvec_to_matrix(w) -> np.ndarray:
    w = np.asarray(w, float)
    theta = float(np.linalg.norm(w))
    if theta < 1e-12:
        return np.eye(3)
    k = w / theta
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * (K @ K)


def matrix_to_rotvec(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    theta = math.acos(c)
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


def quat_xyzw_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def normal_from_polar(theta_phi):
    theta, phi = theta_phi
    return np.array([math.sin(theta) * math.cos(phi), math.sin(theta) * math.sin(phi),
                     math.cos(theta)])


def wahba(pairs):
    """R that maps each body-frame vector a onto its measured pelvis-frame vector b."""
    H = np.zeros((3, 3))
    for a, b in pairs:
        H += a[:, None] * b[None, :]
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


def residuals(params, holds, fixed_floor=None):
    """Nine parameters, or six when the floor is taken from an earlier fit.

    With `fixed_floor = (n_W, d_W)` the floor is body-independent and can be reused from any
    earlier survey in the same room; then only R and t are unknowns.
    """
    # Three modes.  The floor NORMAL comes from a survey of spread ball placements, which is far
    # better conditioned than fitting it here; the floor OFFSET is biased by whatever the ball
    # body's pivot is, so it is usually better fitted than reused.
    if fixed_floor is None:                       # 9: floor free
        n_world = normal_from_polar((params[0], params[1]))
        d_world = params[2]
        R = rotvec_to_matrix(params[3:6])
        t = params[6:9]
    elif fixed_floor[1] is None:                  # 7: normal reused, offset fitted
        n_world = np.asarray(fixed_floor[0], float)
        d_world = params[6]
        R = rotvec_to_matrix(params[0:3])
        t = params[3:6]
    else:                                         # 6: floor fully reused
        n_world, d_world = fixed_floor
        R = rotvec_to_matrix(params[0:3])
        t = params[3:6]
    out = []
    for h in holds:
        # R_body maps body -> world, and R maps body -> pelvis, so a world vector reaches the
        # pelvis as R * R_body^T.  Using R * R_body leaves a systematic tilt error of degrees.
        R_p = R @ h["R_bodyT"]                      # world -> pelvis for this hold
        out.extend(list(R_p @ n_world - h["n"]))    # three
        out.append(d_world - float(n_world @ h["c"]) + float(h["n"] @ t) - h["d"])   # one
    return np.array(out)


def initial_guess(holds):
    pairs = [(h["R_bodyT"] @ UP_WORLD, h["n"]) for h in holds]   # body-frame up, pelvis-frame normal
    R0 = wahba(pairs)
    # with n_W ~ up, the offset equations are linear in t given d_W; solve them together
    A = np.zeros((len(holds), 4))
    b = np.zeros(len(holds))
    for i, h in enumerate(holds):
        A[i, :3] = h["n"]
        A[i, 3] = 1.0
        b[i] = h["d"] + float(UP_WORLD @ h["c"])
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    return np.concatenate([[0.0, 0.0, 0.0], matrix_to_rotvec(R0), sol[:3]]), sol[3]


def load_csv(path: str, max_spread_deg: float = 2.0):
    """Holds whose two soles disagree by more than `max_spread_deg` are dropped with their index
    printed: the sole plane is then not the floor, and no fit can repair that.  They are dropped
    here, at analysis time, and never at recording time - the logger keeps everything."""
    holds = []
    skipped = 0
    dropped = []
    for row in csv.DictReader(open(path)):
        try:
            hold = {
                "n": np.array([float(row["nx"]), float(row["ny"]), float(row["nz"])]),
                "d": float(row["offset"]),
                "c": np.array([float(row["bpx"]), float(row["bpy"]), float(row["bpz"])]),
            }
            quat = [float(row["bqx"]), float(row["bqy"]), float(row["bqz"]), float(row["bqw"])]
        except (KeyError, ValueError) as error:
            raise SystemExit(f"{path}: this file lacks the body pose columns ({error}).  Record"
                             f" again with the current mocap_yaw_align.py.")
        if row.get("body_valid") not in (None, "", "1"):
            skipped += 1
            continue
        if row.get("spread_deg") not in (None, "") and float(row["spread_deg"]) > max_spread_deg:
            dropped.append((len(holds) + len(dropped) + 1, float(row["spread_deg"])))
            continue
        hold["R_body"] = quat_xyzw_to_matrix(quat)      # body -> world
        hold["R_bodyT"] = hold["R_body"].T
        holds.append(hold)
    if skipped:
        print(f"{skipped} holds skipped: the mocap body was not tracking")
    if dropped:
        print(f"{len(dropped)} holds dropped, the two soles disagreed by more than"
              f" {max_spread_deg:.1f} deg: "
              + ", ".join(f"hold {i} ({s:.1f} deg)" for i, s in dropped))
    return holds


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True, help="holds written by mocap_yaw_align.py --record")
    ap.add_argument("--config", help="hardware yaml: for the old transform, as a cross-check")
    ap.add_argument("--floor-nw", nargs=3, type=float,
                    help="reuse a floor normal from an earlier survey (world frame)")
    ap.add_argument("--floor-dw", type=float,
                    help="reuse a floor offset from an earlier survey (m, metres above world z=0)")
    ap.add_argument("--max-sole-spread", type=float, default=2.0,
                    help="drop a hold whose two soles disagree by more than this (default 2 deg):"
                         " its sole plane is not the floor")
    ap.add_argument("--json")
    args = ap.parse_args()

    holds = load_csv(args.csv, args.max_sole_spread)
    if len(holds) < 3:
        print(f"{len(holds)} holds: three is the minimum (9 unknowns, 4 equations each)")
    normals = [h["n"] for h in holds]
    spread = max((math.degrees(math.acos(max(-1.0, min(1.0, float(a @ b)))))
                  for i, a in enumerate(normals) for b in normals[i + 1:]), default=0.0)
    print(f"{len(holds)} holds, sole normals spread over {spread:.1f} deg")

    from scipy.optimize import least_squares

    fixed_floor = None
    if args.floor_nw is not None:
        n_prev = np.array(args.floor_nw, float)
        n_prev = n_prev / np.linalg.norm(n_prev)
        if args.floor_dw is None:
            fixed_floor = (n_prev, None)
            print("reusing the measured floor NORMAL, fitting its offset: 7 unknowns."
                  "  The offset from a ball survey is biased by the ball body's pivot.")
        else:
            fixed_floor = (n_prev, float(args.floor_dw))
            print(f"reusing the floor measured earlier: n_W {np.round(n_prev, 6)},"
                  f" offset {1000*args.floor_dw:.2f} mm  -> 6 unknowns, not 9")

    start, d_guess = initial_guess(holds)
    start[2] = d_guess
    # Two modes, and the whole fit must respect which one is active: the floor is either fitted
    # (nine parameters) or taken from an earlier survey (six).  The yaw about the vertical is the
    # weak direction, so both modes start from a sweep of yaw values.
    if fixed_floor is None:
        base = np.array([0.0, 0.0, d_guess, *matrix_to_rotvec(rotvec_to_matrix(start[3:6])),
                         *start[6:9]], float)
        rot_slice, t_slice = slice(3, 6), slice(6, 9)
        x_scale = [0.01, 0.01, 0.01, 0.05, 0.05, 0.05, 0.01, 0.01, 0.01]
    elif fixed_floor[1] is None:
        base = np.array([*matrix_to_rotvec(rotvec_to_matrix(start[3:6])), *start[6:9], d_guess],
                        float)
        rot_slice, t_slice = slice(0, 3), slice(3, 6)
        x_scale = [0.05, 0.05, 0.05, 0.01, 0.01, 0.01, 0.01]
    else:
        base = np.array([*matrix_to_rotvec(rotvec_to_matrix(start[3:6])), *start[6:9]], float)
        rot_slice, t_slice = slice(0, 3), slice(3, 6)
        x_scale = [0.05, 0.05, 0.05, 0.01, 0.01, 0.01]
    best = None
    for yaw_deg in range(0, 360, 15):
        x0 = base.copy()
        x0[rot_slice] = matrix_to_rotvec(
            rotvec_to_matrix(base[rot_slice])
            @ rotvec_to_matrix(np.array([0.0, 0.0, math.radians(yaw_deg)])))
        try:
            sol = least_squares(residuals, x0, args=(holds, fixed_floor), method="trf",
                                x_scale=x_scale, max_nfev=20000)
        except Exception:
            continue
        cost = float(np.sum(sol.fun ** 2))
        if best is None or cost < best[0]:
            best = (cost, sol.x)
    params = best[1]

    R = rotvec_to_matrix(params[rot_slice])
    t = np.asarray(params[t_slice], float)
    if fixed_floor is None:
        n_world = normal_from_polar((params[0], params[1]))
        d_fit = params[2]
    elif fixed_floor[1] is None:
        n_world = np.asarray(fixed_floor[0], float)
        d_fit = params[6]
    else:
        n_world, d_fit = fixed_floor
    res = residuals(params, holds, fixed_floor)
    normal_res = np.array([res[4 * i:4 * i + 3] for i in range(len(holds))])
    offset_res = np.array([res[4 * i + 3] for i in range(len(holds))])
    angles = np.degrees(np.arccos(np.clip(
        [1.0 - 0.5 * float(r @ r) for r in normal_res], -1.0, 1.0)))
    print(f"\nnormal residual: rms {np.sqrt(np.mean(angles**2)):.3f} deg,"
          f" worst {angles.max():.3f} deg")
    print(f"offset residual: rms {1000*np.sqrt(np.mean(offset_res**2)):.2f} mm,"
          f" worst {1000*np.abs(offset_res).max():.2f} mm")

    J = np.zeros((4 * len(holds), len(params)))
    base = residuals(params, holds, fixed_floor)
    for k in range(len(params)):
        bumped = np.array(params, float)
        bumped[k] += 1e-6
        J[:, k] = (residuals(bumped, holds, fixed_floor) - base) / 1e-6
    S = np.linalg.svd(J, compute_uv=False)
    rank = int(np.sum(S > max(S[0], 1e-12) * 1e-6)) if S.size else 0
    print(f"rank of the information: {rank}/{len(params)}   singular values "
          f"{', '.join(f'{s:.3g}' for s in S)}")
    if rank < len(params):
        print(f"  WARNING: the holds do not determine all {len(params)} parameters.  Tilt in more than one"
              " axis: a single tilt axis leaves a rotation free.")

    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(n_world @ UP_WORLD)))))
    print(f"\nmocap floor: n_W [{n_world[0]:+.5f} {n_world[1]:+.5f} {n_world[2]:+.5f}],"
          f" {tilt:.3f} deg off world +Z, offset {1000*d_fit:+.2f} mm"
          + ("   (normal reused, offset fitted)" if fixed_floor and fixed_floor[1] is None
             else "   (reused, not fitted)" if fixed_floor is not None else ""))
    rpy = [math.degrees(v) for v in matrix_to_rpy(R)]
    print("rotation_body_to_pelvis_rpy_deg:"
          f" [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]   # order is [roll, pitch, yaw]")
    print("translation_body_origin_in_pelvis_m:"
          f" [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]")

    if args.config:
        import yaml

        with open(args.config) as handle:
            root = yaml.safe_load(handle) or {}
        mocap = (((root.get("hardware") or root).get("ball_observation") or {}).get("mocap") or {})
        R_old = rpy_to_matrix([math.radians(float(v))
                               for v in mocap["rotation_body_to_pelvis_rpy_deg"]])
        t_old = np.array([float(v) for v in mocap["translation_body_origin_in_pelvis_m"]])
        change = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(R_old.T @ R)) - 1) / 2))))
        print(f"\nchange from the configured value: {change:.2f} deg of rotation,"
              f" {1000*float(np.linalg.norm(t - t_old)):.1f} mm of translation")

    if args.json:
        Path(args.json).write_text(json.dumps({
            "holds": len(holds), "normal_spread_deg": spread, "rank": rank,
            "normal_rms_deg": float(np.sqrt(np.mean(angles ** 2))),
            "offset_rms_m": float(np.sqrt(np.mean(offset_res ** 2))),
            "floor_normal_world": n_world.tolist(), "floor_offset_m": float(d_fit),
            "floor_fitted": fixed_floor is None,
            "floor_tilt_deg": tilt, "rotation_rpy_deg": rpy, "translation_m": t.tolist(),
            "singular_values": S.tolist(),
        }, indent=1))
        print(f"wrote {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
