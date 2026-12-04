#!/usr/bin/env python3
"""Bake the kinematic chain the racket check needs out of the model we use.

The robot has no MuJoCo, so the model is reduced to what a plain forward-kinematics pass needs:
one record per body (parent, static pos/quat, optional hinge), the sole plane of each foot in that
foot's own frame, and the racket face frame.  Nothing about meshes or contacts survives.

The output is checked against MuJoCo on the pose it was baked from: if a body position or the face
normal disagrees, this script fails instead of writing a plausible-looking file.

  python3 tools/racket_model_chain.py --out tools/racket_chain.json
"""
from __future__ import annotations

import argparse
import json

import mujoco
import numpy as np

SCENE = "sim_model/x2tennis/robot/x2tennis/model_info/scene.xml"
FEET = ("left_ankle_roll_link", "right_ankle_roll_link")
RACKET = "tennis_racket"


def quat_wxyz_to_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def mesh_vertices(model, data, body_name):
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    out = []
    for geom in range(model.body_geomadr[body], model.body_geomadr[body] + model.body_geomnum[body]):
        mesh = model.geom_dataid[geom]
        if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH and mesh >= 0:
            vert = model.mesh_vert[model.mesh_vertadr[mesh]:model.mesh_vertadr[mesh] + model.mesh_vertnum[mesh]]
            out.append(data.geom_xpos[geom] + vert @ data.geom_xmat[geom].reshape(3, 3).T)
    return np.vstack(out)


def sole_plane_local(model, data, body_name):
    """The flat part of one foot, selected ONCE in that foot's own frame.

    Selecting by lowest world z is pose-dependent: at a different ankle angle the lowest patch is a
    different piece of mesh, and the plane then carries the pose into the constant.  Selecting by
    lowest LOCAL z is the same patch in every pose, which is what a constant has to be.
    """
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    rot, origin = data.xmat[body].reshape(3, 3), data.xpos[body]
    local = (mesh_vertices(model, data, body_name) - origin) @ rot
    near = local[local[:, 2] < local[:, 2].min() + 0.004]
    centre = near.mean(0)
    normal = np.linalg.svd(near - centre)[2][-1]
    return normal * np.sign(normal[2]), centre, len(near)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="tools/racket_chain.json")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(SCENE)
    data = mujoco.MjData(model)
    data.qpos[0:3] = 0.0
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    mujoco.mj_forward(model, data)

    # Walk the robot subtree only.  The model also carries a free-floating tennis ball and mocap
    # markers; a body whose own joint is not a hinge cannot be positioned by joint angles, so it and
    # its subtree are not part of this chain.
    children = {}
    for b in range(1, model.nbody):
        children.setdefault(model.body_parentid[b], []).append(b)
    pelvis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")

    def usable(b):
        if model.body_jntnum[b] == 0:
            return True
        return (model.body_jntnum[b] == 1
                and model.jnt_type[model.body_jntadr[b]] == mujoco.mjtJoint.mjJNT_HINGE)

    order, stack = [], [pelvis]
    while stack:
        b = stack.pop()
        order.append(b)
        stack.extend(c for c in reversed(children.get(b, [])) if usable(c))

    bodies = []
    index = {}
    for b in order:
        index[b] = len(bodies)
        joint = model.body_jntadr[b] if model.body_jntnum[b] else -1
        # A body moved by a free joint has its pose in qpos, not in body_pos: the pelvis carries
        # body_pos z=0.6698 that MuJoCo ignores because floating_base_joint supplies the pose.
        free = joint >= 0 and model.jnt_type[joint] == mujoco.mjtJoint.mjJNT_FREE
        bodies.append({
            "name": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b),
            "parent": index.get(model.body_parentid[b], -1),
            "pos": [0.0, 0.0, 0.0] if free else [float(v) for v in model.body_pos[b]],
            "quat": [1.0, 0.0, 0.0, 0.0] if free else [float(v) for v in model.body_quat[b]],
            # A free joint is not a chain input: its pose comes from qpos, which the encoder
            # stream does not carry.  Bake it as absent so the runtime waits only on hinges.
            "joint": None if (joint < 0 or free) else {
                "name": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint),
                "axis": [float(v) for v in model.jnt_axis[joint]],
                "pos": [float(v) for v in model.jnt_pos[joint]],
            },
        })

    feet = {}
    for name in FEET:
        normal_local, centre_local, count = sole_plane_local(model, data, name)
        tilt = np.degrees(np.arccos(abs(float(normal_local[2]))))
        print(f"{name}: sole patch {count} vertices, {tilt:.2f} deg off that link's own z axis")
        feet[name] = {"normal_local": [float(v) for v in normal_local],
                      "centre_local": [float(v) for v in centre_local]}

    racket = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, RACKET)
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "face_center")
    R_racket = data.xmat[racket].reshape(3, 3)
    face_pos_local = R_racket.T @ (data.site_xpos[site] - data.xpos[racket])
    face_normal_local = R_racket.T @ data.site_xmat[site].reshape(3, 3)[:, 2]

    baked = {
        "source": SCENE,
        "bodies": bodies,
        "feet": feet,
        "racket": {
            "body": RACKET,
            "face_pos_local": [float(v) for v in face_pos_local],
            "face_normal_local": [float(v) for v in face_normal_local],
        },
    }

    # ---- self-check: the numpy pass below must reproduce MuJoCo on this very pose -----------
    def fk(chain, values):
        # index -1 is the model world: the baked chain starts at its first body, whose parent it is.
        poses = {-1: (np.zeros(3), np.eye(3))}
        for position, rec in enumerate(chain):
            parent_pos, parent_R = poses[rec["parent"]]
            pos = np.array(rec["pos"], float)
            R = quat_wxyz_to_matrix(rec["quat"])
            jnt = rec["joint"]
            if jnt is not None and jnt["name"] in values:
                axis = np.array(jnt["axis"], float)
                axis /= np.linalg.norm(axis)
                q = values[jnt["name"]]
                K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                R = R @ (np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K)
            poses[position] = (parent_pos + parent_R @ pos, parent_R @ R)
        return poses

    values = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j): float(data.qpos[model.jnt_qposadr[j]])
              for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE}
    poses = fk(bodies, values)
    worst = 0.0
    for b in order:
        pos, R = poses[index[b]]
        worst = max(worst, float(np.abs(pos - data.xpos[b]).max()),
                    float(np.abs(R - data.xmat[b].reshape(3, 3)).max()))
    face_pos = poses[index[racket]][0] + poses[index[racket]][1] @ np.array(face_pos_local)
    face_n = poses[index[racket]][1] @ np.array(face_normal_local)
    worst = max(worst, float(np.abs(face_pos - data.site_xpos[site]).max()),
                float(np.abs(face_n - data.site_xmat[site].reshape(3, 3)[:, 2]).max()))
    print(f"baked {len(bodies)} bodies, {len(feet)} feet; numpy FK vs MuJoCo worst error {worst:.2e}")
    if worst > 1e-9:
        print("REFUSING: the baked chain does not reproduce the model")
        return 1

    with open(args.out, "w") as handle:
        json.dump(baked, handle, indent=1)
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
