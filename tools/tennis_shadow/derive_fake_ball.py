#!/usr/bin/env python3
"""Derive the constants a fake ball publisher needs, from the carry pose and the model.

Runs where MuJoCo exists (the analysis host, not the robot).  It reads:

  * `--config`  the hardware config the controller will launch with, so `joint_default.pose`
                is the pose the robot is actually holding, not a copy of it;
  * `--model`   the simulator model, for the plate site, the body chain pelvis -> head and the
                foot contact spheres.

and writes one JSON file that `fake_ball_publisher.py` consumes on the robot:

  point_cam        the point in the camera optical frame for `--mode camera`
  target_pelvis    the point in the pelvis frame for `--mode pelvis`
  target_world     the point in the stance frame for `--mode world`
  chain, mount     the kinematics the two joint-driven modes compose
  report           stand-off, bearing and elevation, so the geometry can be checked at a glance

The point itself is always the same rule: the plate centre at the carry pose, plus
`--above-plate-m` metres along the stance +z, which is the simulator's held-ball position when
`start_harness.sh --ball-gap-mm 400` is used.
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = (REPO / "x2_controller/x2_rl_deploy_controller/config/hardware/"
                  "x2_tennis_hardware.yaml")
DEFAULT_MODEL = REPO / "sim_model/x2tennis/robot/x2tennis/model_info/scene.xml"
FRAME = "ken_stereo_left_rectified_optical"
MOUNT = {"xyz": [0.067995, 0.029784, 0.05], "rpy": [-1.5708, 0.0, -1.574]}


def load_carry_pose(config_path: Path) -> dict:
    cfg = yaml.safe_load(open(config_path))
    # `joint_default` is a top-level block; accept it nested under `hardware:` as well, so a
    # config excerpt works for a quick check.
    pose = cfg.get("joint_default", cfg.get("hardware", {}).get("joint_default"))["pose"]
    print(f"carry pose: {len(pose)} joints from {config_path.name}")
    return {k: float(v) for k, v in pose.items()}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    ap.add_argument("--above-plate-m", type=float, default=0.4,
                    help="how far above the plate centre the ball sits (default 0.4)")
    ap.add_argument("--out", type=Path, default=Path.home() / "data/fake_ball/fake_ball.json")
    args = ap.parse_args()

    import mujoco
    import numpy as np

    from fake_ball_kin import camera_in_pelvis, rpy_to_mat

    carry = load_carry_pose(args.config)
    m = mujoco.MjModel.from_xml_path(str(args.model))
    d = mujoco.MjData(m)
    qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j]
            for j in range(m.njnt)}

    # The chain the publisher composes at runtime: pelvis -> ... -> head_pitch_link.
    chain = []
    body = m.body("head_pitch_link").id
    while body > 0 and m.body(body).name != "pelvis":
        if m.body_jntnum[body] != 1:
            raise SystemExit(f"body {m.body(body).name} has {m.body_jntnum[body]} joints; "
                             "the chain is expected to be one hinge per body")
        jid = m.body_jntadr[body]
        if m.jnt_type[jid] != mujoco.mjtJoint.mjJNT_HINGE:
            raise SystemExit(f"joint {m.joint(jid).name} is not a hinge")
        chain.append({"joint": m.joint(jid).name,
                      "pos": [float(x) for x in m.body_pos[body]],
                      "quat": [float(x) for x in m.body_quat[body]],
                      "axis": [float(x) for x in m.jnt_axis[jid]]})
        body = m.body_parentid[body]
    chain.reverse()
    if not chain:
        raise SystemExit("could not walk pelvis -> head_pitch_link")
    print("chain: " + " -> ".join(link["joint"] for link in chain))

    # Camera pose in the pelvis frame at the carry pose, from the chain the publisher will use, so
    # a mismatch between this file and the runtime FK cannot hide.
    d.qpos[:] = m.qpos0
    d.qpos[2] = 0.0
    for name, value in carry.items():
        d.qpos[qadr[name]] = value
    mujoco.mj_forward(m, d)
    head = m.body("head_pitch_link").id
    r_head = d.xmat[head].reshape(3, 3).copy()
    t_head = d.xpos[head].copy()
    r_cam = r_head @ np.array(rpy_to_mat(*MOUNT["rpy"]))
    t_cam = t_head + r_head @ np.array(MOUNT["xyz"])
    r_chk, t_chk = (np.array(x) for x in
                    camera_in_pelvis(chain, MOUNT, lambda n: carry[n]))
    drift_r = float(np.abs(r_cam - r_chk).max())
    drift_t = float(np.abs(t_cam - t_chk).max())
    if drift_r > 1e-9 or drift_t > 1e-9:
        raise SystemExit(f"runtime FK disagrees with MuJoCo: dR {drift_r:.2e} dt {drift_t:.2e}")

    # The plate centre at the carry pose, in the pelvis frame and in the stance frame.  The stance
    # frame puts the feet on z = 0, the same anchoring the replay and analysis tools use.
    face = d.site_xpos[m.site("face_center").id].copy()
    feet = [g for g in range(m.ngeom)
            if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
            and (m.geom_contype[g] or m.geom_conaffinity[g])]
    radii = np.array([m.geom_size[g][0] for g in feet])
    pelvis_z = -float((d.geom_xpos[feet][:, 2] - radii).min())
    target_pelvis = face + np.array([0.0, 0.0, args.above_plate_m])
    target_world = target_pelvis + np.array([0.0, 0.0, pelvis_z])
    point_cam = r_cam.T @ (target_pelvis - t_cam)

    out = {
        "about": "generated by tools/tennis_shadow/derive_fake_ball.py; do not edit by hand",
        "created": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "frame_id": FRAME,
        "config": str(args.config),
        "model": str(args.model),
        "above_plate_m": args.above_plate_m,
        "point_cam": [float(x) for x in point_cam],
        "target_pelvis": [float(x) for x in target_pelvis],
        "target_world": [float(x) for x in target_world],
        "pelvis_origin_world": [0.0, 0.0, float(pelvis_z)],
        "chain": chain,
        "mount": MOUNT,
        "carry": carry,
        "report": {
            "pelvis_z_stance_m": pelvis_z,
            "plate_centre_pelvis_m": [float(x) for x in face],
            "camera_pelvis_m": [float(x) for x in t_cam],
            "standoff_m": float(np.linalg.norm(point_cam)),
            "bearing_deg": float(np.degrees(np.arctan2(point_cam[0], point_cam[2]))),
            "elevation_deg": float(np.degrees(np.arctan2(-point_cam[1],
                                                        np.hypot(point_cam[0], point_cam[2])))),
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1) + "\n")
    rep = out["report"]
    print(f"\nplate centre (pelvis frame) {np.round(face, 4)} m")
    print(f"target {args.above_plate_m:.3f} m above it  ->  pelvis {np.round(target_pelvis, 4)} m")
    print(f"camera-frame point        {np.round(point_cam, 4)} m")
    print(f"stand-off {rep['standoff_m']:.3f} m, bearing {rep['bearing_deg']:+.1f} deg right of the "
          f"optical axis, elevation {rep['elevation_deg']:+.1f} deg above it")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
