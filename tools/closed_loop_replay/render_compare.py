#!/usr/bin/env python3
"""Side-by-side video: the real robot (left) and the simulated robot (right), same a+t lane.

Both robots are drawn in their OWN pelvis frame: the floating base is forced to the identity
pose, and each panel is translated so that panel's lowest foot point sits on the floor.  That
makes the comparison about joint motion, which is what the replay measured, and it lets the same
logged pelvis-frame ball be drawn in both panels - the ball is an input, not a result.

    MUJOCO_GL=egl python3 tools/closed_loop_replay/render_compare.py
"""
import csv
import importlib.util
import json
import os
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = "/home/agiuser/projects/x2_docker"
RUN = "/home/agiuser/data/robot234_runs/20261111T041336Z"
CSV = f"{RUN}/samples_20261111T041336Z.csv"
NPZ = f"{RUN}/closed_loop_replay/trajectories.npz"
OUT = f"{RUN}/closed_loop_replay"
PANEL = 780
FPS = 25

spec = importlib.util.spec_from_file_location(
    "rev", "/home/agiuser/data/rl_runs/render_engagement_video.py")
rev = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rev)
JOINTS = rev.JOINTS


def load_frames():
    rows = [r for r in csv.DictReader(open(CSV)) if r["true_observation_width"] == "112"]
    real = np.array([[float(r[f"pos{i}"]) for i in range(len(JOINTS))] for r in rows])
    ball = np.array([[float(r["obs100"]), float(r["obs101"]), float(r["obs102"])] for r in rows])
    t = np.array([float(r["t_wall"]) for r in rows])
    t -= t[0]
    z = np.load(NPZ)
    names = [str(n) for n in z["joint_names"]]
    order = [names.index(n) for n in JOINTS]
    sim = np.asarray(z["sim_joint_pos"])[:, order]
    if len(sim) != len(real):
        raise SystemExit(f"frame count differs: real {len(real)}, sim {len(sim)}")
    return real, sim, ball, t, rows


def main():
    real, sim, ball, t, rows = load_frames()
    model = rev.load_model()
    ball_mid = model.body("ball_mark").mocapid[0]
    qadr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                     for n in JOINTS])
    feet = [g for g in range(model.ngeom) if "foot" in (mujoco.mj_id2name(
        model, mujoco.mjtObj.mjOBJ_GEOM, g) or "")] or None

    renderer = mujoco.Renderer(model, PANEL, PANEL)
    data = mujoco.MjData(model)
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.0, 0.0, 0.55]
    cam.distance = 2.7
    cam.azimuth = 133.0
    cam.elevation = -14.0

    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 17)

    os.makedirs(OUT, exist_ok=True)
    frames = []
    n = len(real)
    print(f"{n} frames", flush=True)
    for i in range(n):
        panels = []
        for q in (real[i], sim[i]):
            mujoco.mj_resetData(model, data)
            data.qpos[0:3] = [0.0, 0.0, 0.80]
            data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            data.qpos[qadr] = q
            mujoco.mj_forward(model, data)
            # lowest vertex of the foot geoms, in world coordinates
            lowest = np.inf
            for g in range(model.ngeom):
                if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                if not model.geom_contype[g]:
                    continue
                mid = model.geom_dataid[g]
                vadr, vnum = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
                verts = model.mesh_vert[vadr:vadr + vnum]
                world = (data.geom_xpos[g] + verts @ data.geom_xmat[g].reshape(3, 3).T)
                lowest = min(lowest, float(world[:, 2].min()))
            if np.isfinite(lowest):
                data.qpos[2] -= lowest
                mujoco.mj_forward(model, data)
            # The ball is logged in the PELVIS frame, but this panel's pelvis sits at z = qpos[2]
            # after the floor shift, not at the world origin.  Place the marker relative to the
            # pelvis, or it is drawn one pelvis height too low.
            data.mocap_pos[ball_mid] = ball[i] + np.array([0.0, 0.0, float(data.qpos[2])])
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=cam)
            panels.append(renderer.render())

        err = float(np.sqrt(np.mean((sim[i] - real[i]) ** 2)))
        img = Image.new("RGB", (PANEL * 2 + 4, PANEL + 34), (12, 12, 14))
        img.paste(Image.fromarray(panels[0]), (0, 34))
        img.paste(Image.fromarray(panels[1]), (PANEL + 4, 34))
        d = ImageDraw.Draw(img)
        d.text((8, 6), "REAL  (run 20261111T041336Z, a+t lane)", font=font, fill=(235, 235, 235))
        d.text((PANEL + 12, 6), "SIM  (same policy, ball from log)", font=font, fill=(120, 200, 255))
        d.text((8, PANEL + 12),
               f"frame {i}/{n-1}   t {t[i]:6.2f} s   ball (pelvis) "
               f"{ball[i][0]:+.2f} {ball[i][1]:+.2f} {ball[i][2]:+.2f} m   "
               f"joint RMS sim-real {err*1000:5.1f} mrad",
               font=small, fill=(200, 200, 200))
        img.save(f"/tmp/cmp_{i:05d}.png")
        frames.append(img)
        if i % 100 == 0:
            print(f"  frame {i}/{n}", flush=True)

    cmd = ["ffmpeg", "-y", "-v", "error", "-framerate", str(FPS),
           "-i", "/tmp/cmp_%05d.png", "-c:v", "libx264", "-pix_fmt", "yuv420p",
           "-crf", "20", f"{OUT}/compare_real_sim.mp4"]
    subprocess.run(cmd, check=True)

    picks = [0, n // 5, 2 * n // 5, 3 * n // 5, 4 * n // 5, n - 1]
    w, h = frames[0].size
    scale = 0.34
    tw, th = int(w * scale), int(h * scale)
    sheet = Image.new("RGB", (tw * len(picks), th), (0, 0, 0))
    for j, k in enumerate(picks):
        sheet.paste(frames[k].resize((tw, th)), (j * tw, 0))
    sheet.save(f"{OUT}/compare_contact.png")
    for k in range(n):
        try:
            os.remove(f"/tmp/cmp_{k:05d}.png")
        except OSError:
            pass
    print(f"wrote {OUT}/compare_real_sim.mp4 and compare_contact.png", flush=True)


if __name__ == "__main__":
    main()
