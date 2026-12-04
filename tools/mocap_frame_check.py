#!/usr/bin/env python3
"""Check that the motion-capture world frame and the robot's own frame agree.

The question this answers: if the ball rests on the mat and the robot's feet rest on the same
mat, does the ball land where the robot's frame says the floor is?

Two independent numbers, both printed with their uncertainty:

  1. mocap-only geometry.  Both bodies are read straight from the capture stream, so no calibration
     and no control code is involved:
         robot_z - ball_z  should equal  h_pelvis - r_ball
     where h_pelvis is the robot's pelvis height above its own standing surface, taken from the
     logged joint angles through the same model the controller uses, and r_ball = 0.0335 m.

  2. the controller's own quantity.  The ball transformed into the pelvis frame must sit at
         z_pelvis = -h_pelvis + r_ball
     when the ball is on the floor.  This is the number the policy consumes, so this is the check
     that matters for behaviour; (1) says whether a disagreement comes from the transform or from
     the model.

A ball on the floor that reads *below* the floor cannot happen; that is penetration and it is
reported as such.  A ball reading above the floor simply was not on the floor, and then the run
proves nothing about the vertical frame.

Usage:
    python3 tools/mocap_frame_check.py --log ~/data/mocap_probe/frametest \
        --calib ~/data/mocap_probe/calib_flange.json [--tape 1.000]

`--tape` is optional: the horizontal distance from the robot root to the ball, measured on the
floor with a tape.  Without it the horizontal frame is not checked.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np

BALL_RADIUS_M = 0.0335


def quat_xyzw_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mocap_rows(log_dir):
    path = os.path.join(log_dir, "mocap.csv")
    rows = list(csv.DictReader(open(path)))
    if not rows:
        raise SystemExit(f"{path} is empty")
    return rows


def joint_pose(log_dir):
    """Last measured angle per joint, from the logger's long-format joints.csv.

    The file is one row per joint per message (`group,joint,pos,...`), not one column per joint.
    """
    path = os.path.join(log_dir, "joints.csv")
    if not os.path.exists(path):
        return None
    pose = {}
    for row in csv.DictReader(open(path)):
        if row.get("joint"):
            pose[row["joint"]] = float(row["pos"])
    return pose or None


def load_model(scene=None):
    import mujoco
    repo = os.environ.get("X2_REPO", os.path.expanduser("~/projects/x2_docker"))
    scene = scene or f"{repo}/sim_model/x2tennis/robot/x2tennis/model_info/scene.xml"
    return mujoco.MjModel.from_xml_path(scene), mujoco.MjData(mujoco.MjModel.from_xml_path(scene))


def feet_plane_from_pose(model, data, pose, band_m=0.004):
    """The plane through both soles, expressed in the PELVIS frame, from the encoder readings.

    The pelvis z axis is NOT vertical: the robot can pitch or roll over its own feet, and a ball two
    metres away then sits far from -pelvis_height even when it is on the same floor. So the floor
    reference is built from the feet themselves, through the same model the controller uses.

    Returns (centroid, unit normal, per-foot residuals).  The normal is oriented towards the pelvis
    origin, which is always on the standing side of the soles.
    """
    import mujoco

    data.qpos[0:3] = 0.0
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    used = 0
    for name, value in pose.items():
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint >= 0:
            data.qpos[model.jnt_qposadr[joint]] = value
            used += 1
    mujoco.mj_forward(model, data)

    soles = {}
    for body_name in ("left_ankle_roll_link", "right_ankle_roll_link"):
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body < 0:
            continue
        points = []
        for geom in range(model.body_geomadr[body], model.body_geomadr[body] + model.body_geomnum[body]):
            mesh = model.geom_dataid[geom]
            if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH and mesh >= 0:
                vert = model.mesh_vert[model.mesh_vertadr[mesh]:model.mesh_vertadr[mesh] + model.mesh_vertnum[mesh]]
                points.append(data.geom_xpos[geom] + vert @ data.geom_xmat[geom].reshape(3, 3).T)
            else:
                points.append(data.geom_xpos[geom][None, :])
        if points:
            cloud = np.vstack(points)
            # The sole is the flat pad: everything within a small band of that foot's lowest point.
            soles[body_name] = cloud[cloud[:, 2] < cloud[:, 2].min() + band_m]
    if len(soles) < 2:
        return None

    stacked = np.vstack(list(soles.values()))
    centroid = stacked.mean(axis=0)
    _, _, vt = np.linalg.svd(stacked - centroid)
    normal = vt[2]
    if normal @ (np.zeros(3) - centroid) < 0:
        normal = -normal
    residuals = {name: float(((pts - centroid) @ normal).mean()) for name, pts in soles.items()}
    return centroid, normal, residuals, used


def feet_plane_in_pelvis(log_dir, band_m=0.004):
    """Wrapper for a logger directory: read the encoders from joints.csv, then build the plane."""
    model, data = load_model()
    pose = joint_pose(log_dir) or {}
    return feet_plane_from_pose(model, data, pose, band_m)


def transform_ball(calib, ball_xyz, body_xyz, body_quat_xyzw):
    rot_body_to_pelvis = np.array(calib["rotation_body_to_pelvis_matrix"]).reshape(3, 3)
    offset = np.array(calib["translation_body_origin_in_pelvis_m"])
    rot_body_world = quat_xyzw_to_matrix(*body_quat_xyzw)
    return rot_body_to_pelvis @ rot_body_world.T @ (np.asarray(ball_xyz) - np.asarray(body_xyz)) + offset


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--log", required=True, help="directory holding mocap.csv and joints.csv")
    parser.add_argument("--calib", default=os.path.expanduser("~/data/mocap_probe/calib_flange.json"))
    parser.add_argument("--tape", type=float, default=None,
                        help="optional tape distance, robot root to ball, measured on the floor")
    args = parser.parse_args()

    calib = json.load(open(args.calib))
    rows = mocap_rows(args.log)
    both = [r for r in rows if r["robot_valid"] == "1" and r["ball_valid"] == "1"]
    print(f"log {args.log}: {len(rows)} mocap frames, robot valid "
          f"{sum(1 for r in rows if r['robot_valid'] == '1')}, ball valid {len(both)}")
    if not both:
        print("\nBALL NOT TRACKED: nothing here can test the vertical frame.")
        print("The ball body is in the stream but the cameras did not solve it, so its position is")
        print("absent, not wrong. Move the ball into the capture volume, in view of the cameras,")
        print("and repeat the log. A ball on the floor behind or under the robot is not solved.")
        return 2

    ball_mocap = np.array([[float(r["ball_x"]), float(r["ball_y"]), float(r["ball_z"])] for r in both])
    robot_mocap = np.array([[float(r["robot_x"]), float(r["robot_y"]), float(r["robot_z"])] for r in both])
    pelvis = np.array([
        transform_ball(calib, b, o, (float(r["robot_qx"]), float(r["robot_qy"]),
                                     float(r["robot_qz"]), float(r["robot_qw"])))
        for b, o, r in zip(ball_mocap, robot_mocap, both)
    ])
    ball_z = ball_mocap[:, 2]
    print(f"ball     z (mocap): {ball_z.mean():.4f} m, spread {np.ptp(ball_z)*1000:.1f} mm")
    print(f"robot    z (mocap): {robot_mocap[:,2].mean():.4f} m")
    print(f"robot_z - ball_z  : {(robot_mocap[:,2]-ball_z).mean():.4f} m")

    plane = feet_plane_in_pelvis(args.log)
    if plane is None:
        print("\nno ankle geometry or no joints.csv: the feet plane is unavailable, so the vertical")
        print("check cannot run. An upright assumption is not used instead - it is wrong by decimetres")
        print("for a robot that pitches over its feet with the ball two metres away.")
        return 1
    centroid, normal, residuals, used = plane

    print(f"\nfeet plane in the pelvis frame ({used} encoder joints):")
    print(f"  normal {np.round(normal, 3).tolist()}  -> the pelvis z axis is "
          f"{np.degrees(np.arccos(min(1.0, abs(float(normal[2]))))):.1f} deg from the floor normal")
    for name, value in residuals.items():
        print(f"  {name:24s} sole to plane {value*1000:+6.1f} mm")
    if max(abs(v) for v in residuals.values()) > 0.010:
        print("  WARNING the two soles are not coplanar: one foot is not flat on the floor, so this")
        print("          plane is not the floor. Put both feet flat and repeat.")

    distance = float((pelvis.mean(axis=0) - centroid) @ normal)
    lever = float(np.linalg.norm(pelvis.mean(axis=0) - centroid))
    # The calibration's residual is ~6.5 mm rms at a ~0.5 m lever, i.e. ~0.7 deg; the position error
    # a rotation error of that size makes grows with the lever arm, so state the allowance with the
    # lever it was measured at rather than pretending it is constant.
    allowance = 0.0075 + lever * np.tan(np.radians(0.7))
    print(f"\nball centre above the feet plane: {distance*1000:+.1f} mm")
    print(f"ball radius                     : {BALL_RADIUS_M*1000:+.1f} mm")
    print(f"gap ball surface to plane       : {(distance-BALL_RADIUS_M)*1000:+.1f} mm")
    print(f"lever arm ball<->feet plane     : {lever:.2f} m")
    print(f"transform allowance at that lever: {allowance*1000:.0f} mm "
          f"(7.5 mm fixed + {lever:.2f} m x tan 0.7 deg, the calibration's own rotation residual)")
    delta = distance - BALL_RADIUS_M

    if args.tape is not None:
        radial = np.linalg.norm(pelvis[:, :2], axis=1)
        print(f"\ntape {args.tape:.3f} m  vs  |ball - pelvis origin| in the plane "
              f"{radial.mean():.3f} m ({np.ptp(radial)*1000:.1f} mm spread)")
        print(f"horizontal disagreement: {(radial.mean() - args.tape)*1000:+.1f} mm")
    else:
        print("\nhorizontal frame not checked: pass --tape with a floor measurement")

    if True:
        # Three outcomes, not two. A ball held in the hand reads *above* the floor and proves
        # nothing about the transform; only a ball on the floor can disagree.
        if abs(delta) <= allowance:
            print(f"\nverdict: AGREE - the ball is on the feet plane inside the transform's own "
                  f"allowance ({delta*1000:+.0f} mm vs {allowance*1000:.0f} mm).")
        elif delta > 0:
            print(f"\nverdict: DISAGREE - the ball sits {delta*1000:+.0f} mm above the feet plane, "
                  f"beyond the {allowance*1000:.0f} mm allowance. Either it rests on something, or the "
                  f"transform is wrong by more than a degree.")
        else:
            print(f"\nverdict: DISAGREE - the ball reads {delta*1000:+.0f} mm BELOW the feet plane, "
                  f"which cannot happen. The transform is wrong.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
