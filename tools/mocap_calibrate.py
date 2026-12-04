#!/usr/bin/env python3
"""Calibrate the OptiTrack rigid body frame against the robot pelvis frame from tape placements.

What the data determines
------------------------
Each placement gives three things on the mocap side -- the rigid body pose, the ball position, and
the joint angles -- plus one number from a tape measure: the distance from the left camera lens to
the ball centre.  The camera sits on a known kinematic chain, so with the robot still every placement
is a sphere centred on the ball and the camera position in the mocap volume is where the spheres
meet.  That is a 3-parameter fit, and a common range bias is fitted as a fourth parameter: a bias
near +33 mm means the tape was taken to the ball surface rather than its centre, a bias of a few mm
is the lens-to-optical-centre offset.

What it cannot determine
------------------------
The robot did not move between placements, so the marker body and the pelvis have one relative
orientation to observe.  Gravity fixes two of its three degrees of freedom (both frames see the same
vertical, and the torso IMU says where "up" is in the pelvis frame).  The third, rotation about the
vertical, is NOT observable from tape distances alone: a bearing measurement would be needed, either
the camera's own ball estimate or a second tape from a point far from the head.

This tool therefore adopts the minimal-misalignment prior: the mounting rotation is the SMALLEST
rotation that maps the body's vertical to the pelvis vertical, i.e. the marker set is assumed to be
mounted without extra yaw.  That convention is stated in the report, and the sensitivity to it is
printed, because a mounting yaw error psi moves the pelvis position by |camera - body origin| * psi.

Usage
    mocap_calibrate.py <session dir>                     # e.g. ~/mocap_log/calib_20261109
    mocap_calibrate.py <session dir> --json out.json
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import re
import sys
from collections import defaultdict

import numpy as np

DEFAULT_TABLE = ("x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/"
                 "x2_body_table_generated.h")

# The fixed bracelets between the wrist and the plate, from tennis_frame.h (mjlab tennis_constants).
# They let the second tape be measured from a point that is exact in the model: the centre of the
# plate's top surface, 0.515 m along the racket's own x from its origin.
CLAMP_XYZ_M = (-0.0143531, -0.0252336, -0.0375)
CLAMP_QUAT_WXYZ = (0.0, 0.707107, 0.707107, 0.0)
RACKET_XYZ_M = (0.0252336, -0.0756469, 0.05)
RACKET_QUAT_WXYZ = (0.5, -0.5, -0.5, 0.5)
FACE_SITE_XYZ_M = (0.515, 0.0, 0.0015)

# The tape reference point: the centre of the wrist roll output flange.  It is a face of the
# `right_wrist_pitch_link` housing (a vendor part, unlike the sim's tennis connector), centred on the
# roll axis.  Measured from the mesh: the flat face lies within 0.4 mm of a plane normal to the roll
# axis at +34.98 mm, its centroid is 0.043 mm off the axis, face radius 14.27 mm.  In the pitch link
# frame that is (0.03493, 0, 0): y and z are zero, which is what places it exactly on the axis.
FLANGE_INNER_LOCAL_XYZ_M = (0.03493, 0.0, 0.0)

# Which face is which is NOT a matter of taste: at the calibration pose the roll axis points back
# toward the torso -- (wrist - torso) . axis = -220 mm -- and the +34.93 mm face is 15 mm closer to
# the shoulder and 9 mm closer to the elbow than the -35.43 mm one.  So +34.93 is the INNER face
# (toward the body, the one with the pocket and the two bosses) and -35.43 is the OUTER face (a
# circle of twelve small holes, away from the body).  The inner face's geometric centre sits within
# 0.6 mm of the axis; the outer face's within 0.6 mm too (its area centroid is 1.5 mm off only
# because the mesh sampling is uneven).
FLANGE_OUTER_LOCAL_XYZ_M = (-0.03543, 0.0, 0.0)

# The three camera mounts that exist for this camera.  The controller's own value is used by default
# because that is the frame the tennis policy's ball observation is expressed in.
MOUNTS = {
    "controller": ((0.067995, 0.029784, 0.05), (-1.5708, 0.0, -1.574)),
    "vendor_urdf": ((0.066348, -0.002750, 0.05), (-1.5708, 0.0, -1.5708)),
    "vendor_162": ((0.05058, 0.03013, 0.032504), (-1.5903, 0.0087267, -1.5709)),
}


# --------------------------------------------------------------------------------------------
# small rotation helpers (wxyz for the body table, xyzw for the mocap)
# --------------------------------------------------------------------------------------------
def quat_wxyz_to_matrix(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_xyzw_to_matrix(q):
    x, y, z, w = q
    return quat_wxyz_to_matrix((w, x, y, z))


def rpy_to_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(m):
    pitch = np.arcsin(np.clip(-m[2, 0], -1.0, 1.0))
    roll = np.arctan2(m[2, 1], m[2, 2])
    yaw = np.arctan2(m[1, 0], m[0, 0])
    return np.array([roll, pitch, yaw])


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def minimal_rotation(a, b):
    """The smallest rotation taking unit vector a onto unit vector b. Handles the antiparallel case."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    axis = np.cross(a, b)
    sine = np.linalg.norm(axis)
    cosine = float(np.dot(a, b))
    if sine < 1e-12:
        if cosine > 0:
            return np.eye(3)
        # antiparallel: any perpendicular axis gives a 180 deg rotation
        perpendicular = np.array([1.0, 0.0, 0.0])
        if abs(a[0]) > 0.9:
            perpendicular = np.array([0.0, 1.0, 0.0])
        axis = np.cross(a, perpendicular)
        return axis_angle(axis, np.pi)
    return axis_angle(axis, np.arctan2(sine, cosine))


# --------------------------------------------------------------------------------------------
# the controller's own kinematic table
# --------------------------------------------------------------------------------------------
BODY_RE = re.compile(
    r'\{"(?P<name>[a-z0-9_]+)",\s*(?P<parent>\d+),\s*'
    r'\{(?P<px>[-0-9.e+]+)f?,\s*(?P<py>[-0-9.e+]+)f?,\s*(?P<pz>[-0-9.e+]+)f?\},\s*'
    r'\{(?P<qw>[-0-9.e+]+)f?,\s*(?P<qx>[-0-9.e+]+)f?,\s*(?P<qy>[-0-9.e+]+)f?,\s*'
    r'(?P<qz>[-0-9.e+]+)f?\},\s*(?P<joint>-?\d+)\}')
JOINT_RE = re.compile(r'\{"(?P<name>[a-z0-9_]+)",\s*'
                      r'\{(?P<ax>[-0-9.e+]+)f?,\s*(?P<ay>[-0-9.e+]+)f?,\s*(?P<az>[-0-9.e+]+)f?\},'
                      r'\s*(?P<body>\d+)\}')


def parse_body_table(text):
    """(bodies, joints) from the generated C++ header. Bodies are dicts in table order."""
    bodies = []
    for match in BODY_RE.finditer(text):
        bodies.append({
            "name": match["name"],
            "parent": int(match["parent"]),
            "pos": np.array([float(match["px"]), float(match["py"]), float(match["pz"])]),
            "quat": np.array([float(match["qw"]), float(match["qx"]), float(match["qy"]),
                              float(match["qz"])]),
            "joint": int(match["joint"]),
        })
    joints = []
    for match in JOINT_RE.finditer(text):
        joints.append({"name": match["name"],
                       "axis": np.array([float(match["ax"]), float(match["ay"]),
                                         float(match["az"])]),
                       "body": int(match["body"])})
    if not bodies or not joints:
        raise SystemExit("the body table did not parse; is the path right?")
    return bodies, joints


def index_of(bodies, name):
    for i, body in enumerate(bodies):
        if body["name"] == name:
            return i
    raise KeyError(name)


def body_pose_in_root(bodies, joints, angles_rad, target_index, root_index=1):
    """Pose of `target_index` in the root body frame. The root's own pos/quat are not applied: the
    caller supplies the root pose, exactly as the controller does."""
    if target_index == root_index:
        return np.eye(3), np.zeros(3)
    chain = []
    index = target_index
    while index != root_index:
        chain.append(index)
        index = bodies[index]["parent"]
        if len(chain) > len(bodies):
            raise SystemExit("the body table has a cycle")
    rotation = np.eye(3)
    position = np.zeros(3)
    for index in reversed(chain):
        body = bodies[index]
        parent_rotation = rotation
        parent_position = position
        fixed_rotation = quat_wxyz_to_matrix(body["quat"])
        rotation = parent_rotation @ fixed_rotation
        position = parent_position + parent_rotation @ body["pos"]
        if body["joint"] >= 0:
            joint = joints[body["joint"]]
            angle = angles_rad.get(joint["name"], 0.0)
            rotation = rotation @ axis_angle(joint["axis"], angle)
    return rotation, position


def camera_pose_in_root(bodies, joints, angles_rad, mount=MOUNTS["controller"], root_index=1):
    head_index = index_of(bodies, "head_pitch_link")
    head_rotation, head_position = body_pose_in_root(bodies, joints, angles_rad, head_index,
                                                     root_index)
    xyz, rpy = mount
    rotation = head_rotation @ rpy_to_matrix(rpy)
    position = head_position + head_rotation @ np.asarray(xyz, dtype=float)
    return rotation, position


def plate_centre_in_pelvis(bodies, joints, angles_rad):
    """The centre of the plate's top surface in the pelvis frame, from the wrist chain.

    wrist_roll_link -> racket_clamp -> tennis_racket -> FACE_SITE: the three fixed transforms the
    controller composes in `plate_pose_in_pelvis`. Cross-checked against the model's string-bed
    mesh, whose bounding-box centre agrees to 1.5 mm.
    """
    wrist_rotation, wrist_position = body_pose_in_root(bodies, joints, angles_rad,
                                                       index_of(bodies, "right_wrist_roll_link"))
    clamp_rotation = wrist_rotation @ quat_wxyz_to_matrix(CLAMP_QUAT_WXYZ)
    clamp_position = wrist_position + wrist_rotation @ np.asarray(CLAMP_XYZ_M)
    racket_rotation = clamp_rotation @ quat_wxyz_to_matrix(RACKET_QUAT_WXYZ)
    racket_position = clamp_position + clamp_rotation @ np.asarray(RACKET_XYZ_M)
    return racket_rotation, racket_position + racket_rotation @ np.asarray(FACE_SITE_XYZ_M)


def second_reference_in_pelvis(bodies, joints, angles_rad, reference):
    """The point the second tape is measured from, in the pelvis frame."""
    if reference in ("flange", "flange_inner", "flange_outer"):
        local = FLANGE_OUTER_LOCAL_XYZ_M if reference == "flange_outer" else FLANGE_INNER_LOCAL_XYZ_M
        rotation, position = body_pose_in_root(bodies, joints, angles_rad,
                                              index_of(bodies, "right_wrist_pitch_link"))
        return rotation, position + rotation @ np.asarray(local)
    if reference == "plate":
        return plate_centre_in_pelvis(bodies, joints, angles_rad)
    if reference == "wrist":
        rotation, position = body_pose_in_root(bodies, joints, angles_rad,
                                              index_of(bodies, "right_wrist_roll_link"))
        return rotation, position
    raise SystemExit(f"unknown --tape2-ref {reference!r}; use flange_inner, flange_outer, plate or wrist")


def solve_yaw(ball_points, distances2, camera_world, camera_in_pelvis, second_in_pelvis,
              body_rotation, up_body, up_pelvis, search_deg=180.0, step_deg=0.2):
    """Find the mounting yaw that makes the second tape agree.

    The pelvis position follows from the camera: p_pelvis = c - R_body R_X(psi)^T v. So for each psi
    the second reference's world position is known, and its distance to every ball is a prediction
    the second tape tests. Returns (psi_deg, residuals, curve).
    """
    grid = np.arange(-search_deg, search_deg + 1e-9, step_deg)
    base = minimal_rotation(up_body, up_pelvis)
    curve = []
    for yaw in grid:
        rotation = base @ axis_angle(up_body, np.radians(yaw))
        pelvis_world = camera_world - body_rotation @ (rotation.T @ camera_in_pelvis)
        reference_world = pelvis_world + body_rotation @ (rotation.T @ second_in_pelvis)
        predicted = np.linalg.norm(np.asarray(ball_points) - reference_world, axis=1)
        curve.append(np.sqrt(np.mean((predicted - np.asarray(distances2)) ** 2)))
    curve = np.array(curve)
    best = int(np.argmin(curve))
    yaw = grid[best]
    if 0 < best < grid.size - 1:                       # parabola through the three best samples
        left, centre, right = curve[best - 1], curve[best], curve[best + 1]
        denominator = left - 2 * centre + right
        if denominator != 0:
            yaw = yaw + 0.5 * (left - right) / denominator * step_deg
    rotation = base @ axis_angle(up_body, np.radians(yaw))
    pelvis_world = camera_world - body_rotation @ (rotation.T @ camera_in_pelvis)
    reference_world = pelvis_world + body_rotation @ (rotation.T @ second_in_pelvis)
    predicted = np.linalg.norm(np.asarray(ball_points) - reference_world, axis=1)
    return float(yaw), np.asarray(distances2) - predicted, float(curve[best])


# --------------------------------------------------------------------------------------------
# placements
# --------------------------------------------------------------------------------------------
def load_placement(directory):
    meta = json.load(open(os.path.join(directory, "meta.json"), encoding="utf-8"))
    if meta.get("tape_m") is None:
        raise SystemExit(f"{directory} has no tape_m; was it recorded with --tape?")
    frames = list(csv.DictReader(open(os.path.join(directory, "mocap.csv"), encoding="utf-8")))
    usable = [row for row in frames
              if row.get("robot_valid") == "1" and row.get("ball_valid") == "1"]
    if not usable:
        raise SystemExit(f"{directory} has no frame with both bodies tracked")
    # means over the placement are the right estimator: within a placement nothing should move
    body_positions = np.array([[float(row[f"robot_{axis}"]) for axis in "xyz"] for row in usable])
    ball_positions = np.array([[float(row[f"ball_{axis}"]) for axis in "xyz"] for row in usable])
    quats = np.array([[float(row[f"robot_q{axis}"]) for axis in "xyzw"] for row in usable])
    angles = defaultdict(list)
    for row in csv.DictReader(open(os.path.join(directory, "joints.csv"), encoding="utf-8")):
        angles[row["joint"]].append(float(row["pos"]))
    imu_rows = list(csv.DictReader(open(os.path.join(directory, "imu.csv"), encoding="utf-8")))
    accel = np.array([[float(row[f"a{axis}"]) for axis in "xyz"] for row in imu_rows])
    return {
        "dir": directory,
        "tape": float(meta["tape_m"]),
        "tape2": None if meta.get("tape2_m") is None else float(meta["tape2_m"]),
        "body_p": body_positions.mean(axis=0),
        "body_q": quats.mean(axis=0) / np.linalg.norm(quats.mean(axis=0)),
        "ball_p": ball_positions.mean(axis=0),
        "ball_spread_m": max(float(np.ptp(ball_positions, axis=0).max()), 0.0),
        "body_spread_m": float(np.ptp(body_positions, axis=0).max()),
        "angles": {name: float(np.mean(values)) for name, values in angles.items()},
        "accel": accel.mean(axis=0),
        "frames": len(usable),
    }


# --------------------------------------------------------------------------------------------
# trilateration with a common range bias
# --------------------------------------------------------------------------------------------
def solve_camera(ball_points, distances, camera0=None, bias0=0.0, iterations=60, fix_bias=None):
    """Least squares for |w_i - c| = d_i + bias. Returns (c, bias, residual per i).

    `fix_bias` holds the common range bias at a physical value instead of fitting it; that removes
    the one weak direction in which the bias and the camera distance trade against each other."""
    points = np.asarray(ball_points, dtype=float)
    measured = np.asarray(distances, dtype=float)
    camera = points.mean(axis=0) if camera0 is None else np.asarray(camera0, dtype=float).copy()
    bias = float(bias0)
    for _ in range(iterations):
        delta = points - camera
        ranges = np.linalg.norm(delta, axis=1)
        predicted = ranges + bias
        residual = measured - predicted
        jacobian = np.hstack([-delta / ranges[:, None], np.ones((points.shape[0], 1))])
        if fix_bias is None:
            step, *_ = np.linalg.lstsq(jacobian, residual, rcond=None)
            camera = camera + step[:3]
            bias = bias + step[3]
        else:
            step, *_ = np.linalg.lstsq(jacobian[:, :3], residual, rcond=None)
            camera = camera + step[:3]
            bias = float(fix_bias)
        if np.linalg.norm(step) < 1e-9:
            break
    delta = points - camera
    ranges = np.linalg.norm(delta, axis=1)
    return camera, bias, measured - (ranges + bias)


def covariance(ball_points, distances, camera, bias, sigma, fix_bias=None):
    """Standard errors of (camera, bias) from the final Jacobian: sigma^2 (J^T J)^-1.

    The bias is nearly degenerate with the radial component of the camera position, so this is where
    the answer is weak.  Reporting the standard errors is more honest than reporting the residual.
    """
    points = np.asarray(ball_points, dtype=float)
    delta = points - camera
    ranges = np.linalg.norm(delta, axis=1)
    jacobian = np.hstack([-delta / ranges[:, None], np.ones((points.shape[0], 1))])
    if fix_bias is not None:
        jacobian = jacobian[:, :3]
    normal = jacobian.T @ jacobian
    try:
        inverse = np.linalg.inv(normal)
    except np.linalg.LinAlgError:
        return None, None, None
    cov = sigma ** 2 * inverse
    errors = np.sqrt(np.diag(cov))
    return errors, cov, float(np.linalg.cond(normal))


def leave_one_out(ball_points, distances, fix_bias=None):
    """Refit without each placement in turn: how much the answer depends on any single reading.

    Pass `fix_bias` whenever the bias is not being fitted.  With a free bias the camera position has
    one nearly flat direction, so every refit slides along it and the spread reports the ridge, not
    the sensitivity to a placement.
    """
    out = []
    for drop in range(len(distances)):
        keep = [i for i in range(len(distances)) if i != drop]
        camera, bias, _ = solve_camera(np.asarray(ball_points)[keep], np.asarray(distances)[keep],
                                       fix_bias=fix_bias)
        out.append((camera, bias))
    return out


# --------------------------------------------------------------------------------------------
# the run
# --------------------------------------------------------------------------------------------
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("session", help="calibration session directory holding p01, p02, ...")
    parser.add_argument("--table", default=DEFAULT_TABLE)
    parser.add_argument("--mount", default="controller", choices=sorted(MOUNTS),
                        help="camera mount to use (the ambiguity is reported for the other two)")
    parser.add_argument("--tape2-offset-mm", type=float, default=0.0,
                        help="slide the tape2 reference along the roll axis by this many mm "
                             "(negative = outboard, away from the torso). Use it when the operator "
                             "measured from a face that the model does not name, e.g. a gripper end")
    parser.add_argument("--tape2-ref", default="flange_inner",
                        choices=("flange_inner", "flange_outer", "plate", "wrist"),
                        help="point the second tape was measured from. Default 'flange_inner': the "
                             "centre of the wrist roll flange's inner face, a vendor part, on the "
                             "roll axis and reachable with a tape. 'flange_outer' is the face away from the torso, "
                             "'plate' the racket (not precisely mounted), 'wrist' the roll joint "
                             "centre (inside the mechanism)")
    parser.add_argument("--bias", type=float, default=None,
                        help="hold the common range bias at this many mm instead of fitting it")
    parser.add_argument("--yaw-deg", type=float, default=None,
                        help="set the mounting yaw about the vertical explicitly instead of the "
                             "minimal-rotation prior. Only this input can place the pelvis "
                             "horizontally; see the sensitivity table")
    parser.add_argument("--json", default=None, help="write the result as JSON here")
    args = parser.parse_args()

    bodies, joints = parse_body_table(open(args.table, encoding="utf-8").read())
    print(f"body table: {len(bodies)} bodies, {len(joints)} joints, root "
          f"{bodies[1]['name'] if len(bodies) > 1 else '?'}, camera chain via head_pitch_link")

    dirs = sorted(glob.glob(os.path.join(args.session, "p[0-9]*")))
    if len(dirs) < 4:
        raise SystemExit(f"need at least 4 placements, found {len(dirs)} in {args.session}")
    placements = [load_placement(d) for d in dirs]
    print(f"placements: {len(placements)}")
    print(f"  {'dir':>5s} {'tape m':>7s} {'ball p-p mm':>11s} {'robot p-p mm':>12s} {'frames':>7s}")
    for placement in placements:
        print(f"  {os.path.basename(placement['dir']):>5s} {placement['tape']:7.3f} "
              f"{placement['ball_spread_m']*1e3:11.2f} {placement['body_spread_m']*1e3:12.3f} "
              f"{placement['frames']:7d}")

    # per-placement camera position in the pelvis frame, from the controller's own chain
    cameras_in_root = []
    for placement in placements:
        rotation, position = camera_pose_in_root(bodies, joints, placement["angles"],
                                                 MOUNTS[args.mount])
        cameras_in_root.append(position)
    spread = np.ptp(np.array(cameras_in_root), axis=0)
    print(f"\ncamera in the pelvis frame across placements: p-p "
          f"{np.round(spread*1e3, 2).tolist()} mm "
          f"(small means the robot and its head really did hold still)")

    ball_points = np.array([p["ball_p"] for p in placements])
    distances = np.array([p["tape"] for p in placements])
    if args.bias is not None:
        camera_world, bias, residuals = solve_camera(ball_points, distances,
                                                    fix_bias=args.bias * 1e-3)
    else:
        camera_world, bias, residuals = solve_camera(ball_points, distances)
    rms = float(np.sqrt(np.mean(residuals ** 2)))
    sigma = float(np.sqrt(np.sum(residuals ** 2) / max(1, len(distances) - 4)))
    errors, cov, condition = covariance(ball_points, distances, camera_world, bias, sigma,
                                       None if args.bias is None else args.bias * 1e-3)
    print(f"\ntrilateration from {len(distances)} tape distances")
    print(f"  camera in the mocap world {np.round(camera_world, 4).tolist()} m")
    print(f"  common range bias {bias*1e3:+.2f} mm  (a surface instead of a centre reading would be "
          f"about +33 mm)")
    print(f"  residual rms {rms*1e3:.2f} mm, max {float(np.abs(residuals).max())*1e3:.2f} mm")
    if errors is not None:
        bias_error = "" if errors.size < 4 else f", bias {errors[3]*1e3:.1f} mm"
        print(f"  standard error: camera {np.round(errors[:3]*1e3, 1).tolist()} mm{bias_error}, "
              f"condition {condition:.1f}")
        spread = np.linalg.eigvalsh(cov[:3, :3])
        print(f"  camera uncertainty 1-sigma ellipsoid axes "
              f"{np.round(np.sqrt(np.maximum(spread, 0))*1e3, 1).tolist()} mm "
              f"(one axis is weak: the range bias trades against distance)")
    print(f"  {'dir':>5s} {'tape m':>7s} {'fit m':>7s} {'resid mm':>9s}")
    for placement, residual in zip(placements, residuals):
        fit = np.linalg.norm(placement["ball_p"] - camera_world) + bias
        print(f"  {os.path.basename(placement['dir']):>5s} {placement['tape']:7.3f} {fit:7.3f} "
              f"{residual*1e3:9.2f}")

    # geometry: camera in the body frame (this is what the data determines, convention-free)
    body_rotation = quat_xyzw_to_matrix(placements[0]["body_q"])
    camera_in_body = body_rotation.T @ (camera_world - placements[0]["body_p"])
    print(f"\ncamera in the rigid-body frame {np.round(camera_in_body, 4).tolist()} m "
          f"|{np.linalg.norm(camera_in_body):.4f}| m -- this needs no convention at all")

    # rotation: gravity gives two of three degrees of freedom
    up_world = np.array([0.0, 0.0, 1.0])
    up_body = body_rotation.T @ up_world
    accel = np.mean([p["accel"] for p in placements], axis=0)
    up_pelvis = accel / np.linalg.norm(accel)
    body_to_pelvis = minimal_rotation(up_body, up_pelvis)
    if args.yaw_deg is not None:
        # Rotate in the BODY frame first, then align: R_X = R_min . Rz_body(psi) leaves the body's
        # vertical mapped onto the pelvis vertical, because Rz_body fixes up_body.
        body_to_pelvis = body_to_pelvis @ axis_angle(up_body, np.radians(args.yaw_deg))
        residual_up = np.linalg.norm(body_to_pelvis @ up_body - up_pelvis)
        print(f"  gravity check after the yaw: |R*up_body - up_pelvis| = {residual_up:.2e}")
        print(f"\n  mounting yaw set explicitly to {args.yaw_deg:+.2f} deg")
    print(f"\ngravity: up in the body frame {np.round(up_body, 4).tolist()}, "
          f"up in the pelvis frame {np.round(up_pelvis, 4).tolist()}, "
          f"|accel| {np.linalg.norm(accel):.3f} m/s2")
    print(f"  mounting rotation (minimal-yaw prior) rpy deg "
          f"{np.round(np.degrees(matrix_to_rpy(body_to_pelvis)), 2).tolist()}")

    # translation: the camera must land where the chain says it is
    offset = np.mean(np.array(cameras_in_root), axis=0) - body_to_pelvis @ camera_in_body
    print(f"\nbody origin in the pelvis frame {np.round(offset*1e3, 1).tolist()} mm "
          f"|{np.linalg.norm(offset)*1e3:.1f}| mm  (the markers sit ON the pelvis, so this should be "
          f"a few centimetres, not decimetres)")

    # sensitivity: the mount ambiguity and the unobservable mounting yaw
    print("\nsensitivity")
    for name, mount in MOUNTS.items():
        _, position = camera_pose_in_root(bodies, joints, placements[0]["angles"], mount)
        candidate = position - body_to_pelvis @ camera_in_body
        print(f"  mount {name:11s} -> body origin {np.round(candidate*1e3, 1).tolist()} mm, "
              f"moves {np.linalg.norm(candidate - offset)*1e3:5.1f} mm from the chosen one")
    # The lever that matters is the part of the camera vector PERPENDICULAR to gravity: a rotation
    # about the vertical leaves the parallel part alone.  Here the camera sits almost straight above
    # the body origin (0.596 of 0.600 m is vertical), so the unobservable yaw is cheap.
    parallel = float(np.dot(camera_in_body, up_body))
    lever = float(np.sqrt(max(np.linalg.norm(camera_in_body) ** 2 - parallel ** 2, 0.0)))
    print(f"  camera vector: {parallel*1e3:.0f} mm along gravity, {lever*1e3:.0f} mm across it")
    print(f"  the mounting yaw about the vertical is NOT observable here; the across-gravity lever is "
          f"{lever*1e3:.0f} mm, so 1 deg of unseen yaw moves the body origin by "
          f"{np.radians(1)*lever*1e3:.2f} mm")
    # The pelvis position in the world is the camera position minus the camera vector rotated into
    # the world: p_pelvis = c - R_world<-body * R_body<-pelvis * v, with v = camera in the pelvis.
    camera_in_root_mean = np.asarray(cameras_in_root).mean(axis=0)
    sweep = []
    for yaw in (-30, -20, -10, 0, 10, 20, 30):
        rotated = minimal_rotation(up_body, up_pelvis) @ axis_angle(up_body, np.radians(yaw))
        sweep.append(camera_world - body_rotation @ (rotated.T @ camera_in_root_mean))
    sweep = np.array(sweep)
    print(f"  pelvis origin in the mocap world {np.round(sweep[len(sweep)//2], 4).tolist()} m")
    print(f"  pelvis position across a +-30 deg yaw sweep: "
          f"{np.round(np.ptp(sweep, axis=0)*1e3, 1).tolist()} mm p-p, vertical part "
          f"{np.ptp(sweep[:, 2])*1e3:.3f} mm (must be zero: a rotation about the vertical cannot "
          f"move it)")
    print(f"  yaw sweep, body origin in the pelvis frame:")
    for yaw in (-20, -10, 0, 10, 20):
        rotated = minimal_rotation(up_body, up_pelvis) @ axis_angle(up_body, np.radians(yaw))
        candidate = np.mean(np.array(cameras_in_root), axis=0) - rotated @ camera_in_body
        print(f"    {yaw:+4d} deg -> {np.round(candidate*1e3, 1).tolist()} mm")

    have_tape2 = all(p["tape2"] is not None for p in placements)
    if have_tape2:
        second_rotation, second_pelvis = second_reference_in_pelvis(bodies, joints,
                                                                    placements[0]["angles"],
                                                                    args.tape2_ref)
        if args.tape2_offset_mm:
            axis_pelvis = second_rotation @ np.array([1.0, 0.0, 0.0])
            axis_pelvis /= np.linalg.norm(axis_pelvis)
            second_pelvis = second_pelvis + axis_pelvis * args.tape2_offset_mm * 1e-3
        distances2 = np.array([p["tape2"] for p in placements])
        yaw_deg, residuals2, rms2 = solve_yaw(ball_points, distances2, camera_world,
                                              camera_in_root_mean, second_pelvis, body_rotation,
                                              up_body, up_pelvis)
        print(f"\nsecond tape from the {args.tape2_ref} point ({np.round(second_pelvis*1e3,1).tolist()}"
              f" mm in the pelvis frame)")
        print(f"  mounting yaw solved from it: {yaw_deg:+.2f} deg   residual rms {rms2*1e3:.2f} mm, "
              f"max {np.abs(residuals2).max()*1e3:.2f} mm")
        print(f"  {'dir':>5s} {'tape2 m':>8s} {'resid mm':>9s}")
        for placement, residual in zip(placements, residuals2):
            print(f"  {os.path.basename(placement['dir']):>5s} {placement['tape2']:8.3f} "
                  f"{residual*1e3:9.2f}")
        body_to_pelvis = minimal_rotation(up_body, up_pelvis) @ axis_angle(up_body,
                                                                         np.radians(yaw_deg))
        offset = camera_in_root_mean - body_to_pelvis @ camera_in_body
        pelvis_world = camera_world - body_rotation @ (body_to_pelvis.T @ camera_in_root_mean)
        print(f"  with that yaw: body origin in the pelvis frame {np.round(offset*1e3,1).tolist()} mm, "
              f"pelvis origin {np.round(pelvis_world,4).tolist()} m")
        print(f"  mounting rotation rpy deg {np.round(np.degrees(matrix_to_rpy(body_to_pelvis)),2).tolist()}")
    else:
        print("\nno second tape in this session: the mounting yaw stays unobservable "
              "(pass --tape2-ref and record with --tape2 to fix it)")

    loo = leave_one_out(ball_points, distances, None if args.bias is None else args.bias * 1e-3)
    loo_offsets = []
    for camera_loo, bias_loo in loo:
        camera_body_loo = body_rotation.T @ (camera_loo - placements[0]["body_p"])
        loo_offsets.append(np.mean(np.array(cameras_in_root), axis=0) - body_to_pelvis
                           @ camera_body_loo)
    loo_offsets = np.array(loo_offsets)
    print(f"\nleave one out: body origin moves {np.round(np.ptp(loo_offsets, axis=0)*1e3, 2).tolist()} "
          f"mm across the {len(loo)} refits, bias {np.round([p[1]*1e3 for p in loo], 1).tolist()} mm")

    result = {
        "session": os.path.abspath(args.session),
        "placements": len(placements),
        "table": os.path.abspath(args.table),
        "mount": args.mount,
        "tape2_offset_mm": args.tape2_offset_mm,
        "camera_world_m": camera_world.tolist(),
        "range_bias_m": bias,
        "residual_rms_m": rms,
        "residuals_m": residuals.tolist(),
        "camera_in_body_m": camera_in_body.tolist(),
        "up_body": up_body.tolist(),
        "up_pelvis": up_pelvis.tolist(),
        "rotation_body_to_pelvis_rpy_deg": np.degrees(matrix_to_rpy(body_to_pelvis)).tolist(),
        "rotation_body_to_pelvis_matrix": body_to_pelvis.tolist(),
        "pelvis_origin_in_mocap_world_m": pelvis_world.tolist(),
        "translation_body_origin_in_pelvis_m": offset.tolist(),
        "yaw_observable": False,
        "lever_arm_m": lever,
        "leave_one_out_spread_m": np.ptp(loo_offsets, axis=0).tolist(),
        "tape": [p["tape"] for p in placements],
    }
    if args.json:
        json.dump(result, open(args.json, "w", encoding="utf-8"), indent=2)
        print(f"\nwrote {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
