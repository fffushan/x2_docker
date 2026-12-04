#!/usr/bin/env python3
"""Replay one recorded hardware run in 3D: robot, racket and ball.

The record carries the joint positions, the pelvis attitude and the ball, but **not** the
pelvis position in the world.  The feet are therefore the world anchor: on every frame the
leg joints give the pelvis height (lowest foot sphere on the ground) and the pelvis x/y offset
that keeps the mean foot contact point at one fixed place -- the feet were planted, so a replay
that pins the pelvis instead makes them slide.  Robot travel is still not reproduced.

The ball is the actor's own observation (`obs100..103`, the newest `ball_hist_pelvis` slot),
placed where the controller placed it.  A frame whose ball sample is older than `--stale-s` is
reported, because the provider then repeats an old sample rather than measuring.

Before engagement the controller builds no observation at all -- `obs100..111` are zeros and
`true_observation_width` is not 112 -- so the ball has no recorded position.  `--pre-roll S`
shows the S seconds before engagement anyway and hides the ball there, rather than draw a ball
at the pelvis origin that the policy never saw.

Three outputs, same data:

    python3 tools/replay_run.py --run <samples.csv> --viewer viser [--port 8080]
    python3 tools/replay_run.py --run <samples.csv> --viewer gui      # MuJoCo window
    python3 tools/replay_run.py --run <samples.csv> --video out.mp4   # offscreen render

`--viewer viser` opens the interactive player in `tools/replay_viewer.py`: it starts paused, steps
one retained row per click, scrubs, loops a selected range, and drives the scene, the readout and
the plot markers from one row cursor without running a physics step.  It serves localhost only.
`--video` and `--viewer gui` still play straight through and are unaffected.

The model is the standing tennis overlay (`sim_model/x2tennis`), the same geometry the rehearsal
uses, so the racket, the string bed and the ball are the ones the policy was served.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
# The recorder's evidence tools need mujoco + viser + mjviser, which live in mjlab's venv.  A plain
# `python3` on this host is a different venv that has mujoco but neither viewer, so re-exec there
# once instead of failing on an import deep inside a viewer.
VENV_PYTHON = Path("/home/agiuser/projects/mjlab/.venv/bin/python")
REEXEC_ENV = "X2_REPLAY_REEXEC"
DEFAULT_MODEL = REPO / "sim_model/x2tennis/robot/x2tennis/model_info/scene.xml"

JOINTS = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
    "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint", "waist_yaw_joint", "waist_pitch_joint",
    "waist_roll_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_yaw_joint",
    "left_wrist_pitch_joint", "left_wrist_roll_joint", "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_yaw_joint", "right_wrist_pitch_joint", "right_wrist_roll_joint",
    "head_yaw_joint", "head_pitch_joint",
]
RL_STATES = (4, 5)
# Per-joint columns the interactive viewer reads per row; `pos` is repeated from qpos on purpose so
# the readout has one table with one spelling per channel.
CHANNEL_COLUMNS = ("pos", "tgt", "pub", "eff", "cmd_eff", "kp", "kd")


def quat_to_matrix(qw, qx, qy, qz) -> np.ndarray:
    n = np.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    w, x, y, z = qw / n, qx / n, qy / n, qz / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_matrix(roll, pitch, yaw) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw, the convention `urdf_rpy_to_quaternion` uses."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class Frames:
    """The replay: one qpos per recorded sample, with the ball in the pelvis frame."""

    def __init__(self, csv_path: Path, model_path: Path, *, state: str, start: float,
                 end: float | None, pre_roll: float = 0.0,
                 raw_points: Path | None = None, ball_always: bool = False,
                 stale_s: float = 0.5, channels: bool = False) -> None:
        import mujoco

        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        m, d = self.model, self.data
        self.qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j]
                     for j in range(m.njnt)}
        self.ball_q = m.jnt_qposadr[m.joint("ball_free").id]
        self.face = m.site("face_center").id
        # The mount the controller uses: tennis_frame.h kCameraMountXyzM / kCameraMountRpyRad.
        self.head_pitch = m.body("head_pitch_link").id
        self.mount_t = np.array([0.067995, 0.029784, 0.05])
        self.mount_r = rpy_to_matrix(-1.5708, 0.0, -1.574)
        self.foot_geoms = [
            g for g in range(m.ngeom)
            if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
            and (m.geom_contype[g] or m.geom_conaffinity[g])
        ]
        # No harness weld in this overlay's replay: the ball is a free body we place each frame.
        self.ball_hold = next((i for i in range(m.neq)
                               if (m.eq(i).name or "") == "ball_hold"), None)

        self.joint_names = list(JOINTS)
        if channels:
            from replay_viewer import manifest_joint_order
            order = manifest_joint_order(csv_path)
            if order is not None:
                if sorted(order) != sorted(JOINTS):
                    raise ValueError(f"{csv_path}: manifest joint names do not match the X2 model")
                self.joint_names = order
        with open(csv_path, newline="") as stream:
            rows = list(csv.DictReader(stream))
        states = np.array([int(r["state"]) for r in rows])
        times = np.array([float(r["t_mono"]) for r in rows])
        # The estimator stamps and the ages are in the ROS/wall (epoch) domain, not t_mono.
        wall = np.array([float(r["t_wall"]) for r in rows])
        keep = np.isin(states, RL_STATES) if state == "rl" else np.ones(len(rows), bool)
        idx = np.nonzero(keep)[0]
        if pre_roll > 0.0 and len(idx):
            # Extend the window backwards from the first RL row; the ball is hidden in it.
            first = idx[0]
            back = idx[0]
            while back > 0 and times[first] - times[back - 1] <= pre_roll:
                back -= 1
            idx = np.arange(back, idx[-1] + 1)
        if end is not None and len(idx):
            idx = idx[(times[idx] - times[idx[0]]) <= end]
        if start > 0.0 and len(idx):
            idx = idx[(times[idx] - times[idx[0]]) >= start]
        if not len(idx):
            raise SystemExit(f"{csv_path}: no samples for state={state} in that window")

        radii = np.array([m.geom_size[g][0] for g in self.foot_geoms])
        self.radii = radii

        def probe(q):
            """Feet in the pelvis frame and the camera pose in the pelvis frame."""
            d.qpos[:] = m.qpos0
            d.qpos[2] = 0.0                       # pelvis at the origin for the FK probe
            for name, value in zip(self.joint_names, q, strict=True):
                d.qpos[self.qadr[name]] = value
            mujoco.mj_forward(m, d)
            head = d.xmat[self.head_pitch].reshape(3, 3).copy()
            camera_r = head @ self.mount_r
            camera_t = d.xpos[self.head_pitch] + head @ self.mount_t
            return d.geom_xpos[self.foot_geoms].copy(), camera_r, camera_t

        def pelvis_from_feet(feet_local, rot):
            feet_world = feet_local @ rot.T
            pelvis = np.empty(3)
            pelvis[:2] = anchor[:2] - feet_world.mean(0)[:2]
            pelvis[2] = -float((feet_world[:, 2] - radii).min())
            return pelvis

        # Pass 1: the foot contact spheres in the pelvis frame, with the pelvis at the origin
        # and its attitude set aside.  The attitude is applied afterwards, in pass 2, because a
        # pelvis rotation also swings the planted feet around the origin.
        poses: list[tuple[np.ndarray, np.ndarray]] = []
        for i in idx:
            r = rows[i]
            q = np.array([float(r[f"pos{j}"]) for j in range(31)])
            feet_local, _, _ = probe(q)
            poses.append((q, feet_local))

        # Anchor: one fixed ground contact point for the whole window, at the median stance.
        anchor = np.median(np.array([feet.mean(0) for _, feet in poses]), axis=0)
        anchor[2] = 0.0

        # Reference row index per frame: the row in the CSV (0-based, after the header), so a
        # window row can be located in the file, and `control_tick` so a skipped tick is visible.
        self.playhead: list[int] = []
        self.control_tick: list[int | None] = []
        self.identity: list[str] = []
        self.t: list[float] = []
        self.ball_age: list[float] = []
        self.ball_height: list[float] = []
        self.ball_shown: list[bool] = []
        self.ball_pelvis: list[np.ndarray] = []
        self.state: list[int] = []
        self.width: list[int] = []
        self.qpos: list[np.ndarray] = []
        self.pelvis_offset: list[float] = []
        self.ball_source: list[str] = []
        self.stale_s = stale_s
        # Per-joint channels, only for the interactive viewer; the video path does not need them.
        self.channels: dict[str, np.ndarray] = {}
        t0 = times[idx[0]]

        raw: list[tuple[float, np.ndarray]] = []
        if raw_points is not None:
            for r in csv.DictReader(open(raw_points)):
                raw.append((int(r["stamp_ns"]) / 1e9,
                            np.array([float(r["x"]), float(r["y"]), float(r["z"])])))
            raw.sort(key=lambda item: item[0])
        raw_t = np.array([item[0] for item in raw]) if raw else np.zeros(0)
        joints_all = np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])

        for i, (q, feet_local) in zip(idx, poses):
            r = rows[i]
            qw, qx, qy, qz = (float(r["quat_w"]), float(r["quat_x"]),
                              float(r["quat_y"]), float(r["quat_z"]))
            rot = quat_to_matrix(qw, qx, qy, qz)
            ball_pelvis = np.array([float(r["obs100"]), float(r["obs101"]), float(r["obs102"])])
            # Zeros mean "no observation", not "a ball at the pelvis origin".
            width = int(r.get("true_observation_width") or 0)
            observed = width == 112 and np.isfinite(ball_pelvis).all() and bool(ball_pelvis.any())
            shown = observed
            feet_world = feet_local @ rot.T                 # same feet, pelvis attitude applied
            pelvis = np.empty(3)
            pelvis[:2] = anchor[:2] - feet_world.mean(0)[:2]  # keep the stance under the anchor
            pelvis[2] = -float((feet_world[:, 2] - radii).min())   # lowest contact on the ground
            self.pelvis_offset.append(float(np.linalg.norm(pelvis[:2] - anchor[:2])))

            frame = m.qpos0.copy()
            frame[0], frame[1], frame[2] = pelvis
            frame[3:7] = [qw, qx, qy, qz]
            for name, value in zip(self.joint_names, q, strict=True):
                frame[self.qadr[name]] = value
            ball_world = pelvis + rot @ ball_pelvis
            source = "observation"
            ball_age_s = float(r["obs103"])
            if not shown and raw_points is not None and ball_always and len(raw_t) > 0:
                # The standing lane's export has no ball term, so the observation carries no
                # position.  The estimator stream does.  Place the newest sample at or before
                # this tick, converted with the joints and attitude of ITS OWN instant: that is
                # where the ball was, and the lane simply does not read it.
                k = int(np.searchsorted(raw_t, wall[i], side="right")) - 1
                if k >= 0 and wall[i] - raw_t[k] <= stale_s:
                    q_tau = np.array([np.interp(raw_t[k], wall, joints_all[:, j])
                                      for j in range(31)])
                    j = int(np.argmin(np.abs(wall - raw_t[k])))
                    rot_tau = quat_to_matrix(float(rows[j]["quat_w"]), float(rows[j]["quat_x"]),
                                             float(rows[j]["quat_y"]), float(rows[j]["quat_z"]))
                    feet_tau, camera_r, camera_t = probe(q_tau)
                    pelvis_tau = pelvis_from_feet(feet_tau, rot_tau)
                    ball_world = pelvis_tau + rot_tau @ (camera_t + camera_r @ raw[k][1])
                    shown = True
                    source = "raw, standing lane (no ball term)"
                    ball_age_s = wall[i] - raw_t[k]
            if len(raw_t) and observed:
                # Time-matched: the sample the controller held was captured `obs103` seconds
                # before this tick.  Convert it with the joints, the attitude and the stance of
                # ITS OWN instant, then place it in the world directly -- that is where the ball
                # was, and it is what the controller's conversion drops.
                captured = wall[i] - float(r["obs103"])
                k = int(np.argmin(np.abs(raw_t - captured)))
                if abs(raw_t[k] - captured) <= 0.03:
                    q_tau = np.array([np.interp(captured, wall, joints_all[:, j])
                                      for j in range(31)])
                    j = int(np.argmin(np.abs(wall - captured)))
                    rot_tau = quat_to_matrix(float(rows[j]["quat_w"]), float(rows[j]["quat_x"]),
                                             float(rows[j]["quat_y"]), float(rows[j]["quat_z"]))
                    feet_tau, camera_r, camera_t = probe(q_tau)
                    pelvis_tau = pelvis_from_feet(feet_tau, rot_tau)
                    ball_world = pelvis_tau + rot_tau @ (camera_t + camera_r @ raw[k][1])
                    source = "raw, time matched"
                else:
                    source = "observation (no raw sample at that instant)"
            self.ball_source.append(source)
            if not shown:
                ball_world = np.array([0.0, 0.0, -10.0])   # out of every camera's view
            frame[self.ball_q:self.ball_q + 3] = ball_world
            frame[self.ball_q + 3:self.ball_q + 7] = [1.0, 0.0, 0.0, 0.0]

            self.qpos.append(frame)
            self.playhead.append(i)
            self.control_tick.append(int(r["control_tick"]) if r.get("control_tick") else None)
            self.identity.append(r.get("active_policy_identity", "") or "")
            self.t.append(times[i] - t0)
            self.ball_shown.append(shown)
            self.ball_pelvis.append(ball_pelvis if observed else np.full(3, np.nan))
            self.width.append(width)
            self.state.append(int(r["state"]))
            # In the standing lane the observation carries no age: the number is how old the
            # estimator sample was when the frame was drawn, not a policy input.
            self.ball_age.append(ball_age_s if shown else float("nan"))
            self.ball_height.append(float(ball_world[2]) if shown else float("nan"))

        if channels:
            for name in CHANNEL_COLUMNS:
                self.channels[name] = np.array(
                    [[float(rows[i].get(f"{name}{j}") or "nan") for j in range(len(JOINTS))]
                     for i in idx])

    def apply(self, index: int) -> None:
        self.data.qpos[:] = self.qpos[index]
        if self.ball_hold is not None:
            self.data.eq_active[self.ball_hold] = 0
        import mujoco
        mujoco.mj_forward(self.model, self.data)

    def __len__(self) -> int:
        return len(self.qpos)


def replay_viser(frames: Frames, host: str, port: int, speed: float) -> None:
    """Open the interactive player from `tools/replay_viewer.py`.

    It shares the one FK and the one CSV read above; it runs no physics step, and it keeps the
    cursor on whole recorded rows.  See that module for the transport, the camera and the two
    derived markers.
    """
    sys.path.insert(0, str(HERE))
    import replay_viewer

    replay_viewer.open_viewer(frames, host=host, port=port, speed=speed)


def replay_gui(frames: Frames, speed: float) -> None:
    import time
    import mujoco
    import mujoco.viewer

    n = len(frames)
    with mujoco.viewer.launch_passive(frames.model, frames.data) as viewer:
        viewer.cam.distance = 2.4
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -12.0
        viewer.cam.lookat[:] = [0.35, 0.0, 1.0]
        i, t_start = 0, time.monotonic()
        while viewer.is_running() and i < n:
            target = (time.monotonic() - t_start) * speed
            while i < n and frames.t[i] <= target:
                frames.apply(i)
                i += 1
            viewer.sync()
            time.sleep(0.004)
        # hold the last frame until the window is closed
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.02)


def _set_free_camera(cam, look, eye) -> None:
    """Place a free camera at `eye` looking at `look`, in MuJoCo's lookat/distance/azimuth form."""
    import mujoco
    vec = np.asarray(eye) - np.asarray(look)
    distance = float(np.linalg.norm(vec))
    cam.lookat[:] = look
    cam.distance = distance
    cam.azimuth = float(np.degrees(np.arctan2(vec[1], vec[0])))
    cam.elevation = float(np.degrees(np.arcsin(vec[2] / max(distance, 1e-9))))
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE


def _chase_camera(frames: Frames, cam, back: float, side: float, up: float) -> None:
    """Follow the pelvis position and heading, but keep the horizon level.

    The pelvis of this record tilts up to 19 degrees, so a camera locked to the pelvis frame
    swings the horizon with it.  This variant keeps the robot's own geometry in view while the
    world stays upright: behind the robot along its heading, offset to its left, looking slightly
    ahead and above the pelvis.
    """
    pelvis = frames.model.body("pelvis").id
    rot = frames.data.xmat[pelvis].reshape(3, 3)
    origin = frames.data.xpos[pelvis]
    forward = rot @ np.array([1.0, 0.0, 0.0])
    yaw = float(np.arctan2(forward[1], forward[0]))
    heading = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    left = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    eye = origin - heading * back + left * side + np.array([0.0, 0.0, up])
    look = origin + heading * 0.25 + np.array([0.0, 0.0, 0.20])
    _set_free_camera(cam, look, eye)


def _pelvis_camera(frames: Frames, cam, eye_local, look_local) -> None:
    """Point a free camera at a pose fixed in the pelvis frame.

    The ball in this record is placed at the vector the policy received, expressed in the pelvis
    frame, so a camera fixed in that frame reproduces exactly what the policy saw: the ball keeps
    its recorded bearing and range while the robot moves and re-orients around it.
    """
    pelvis = frames.model.body("pelvis").id
    rot = frames.data.xmat[pelvis].reshape(3, 3)
    origin = frames.data.xpos[pelvis]
    eye = origin + rot @ np.asarray(eye_local)
    look = origin + rot @ np.asarray(look_local)
    _set_free_camera(cam, look, eye)


def replay_video(frames: Frames, out: Path, fps: float, width: int, height: int,
                 camera: str) -> None:
    import imageio.v2 as imageio
    import mujoco

    # The model's offscreen framebuffer defaults to 640x480; MuJoCo refuses a larger render.
    frames.model.vis.global_.offwidth = max(int(frames.model.vis.global_.offwidth), width)
    frames.model.vis.global_.offheight = max(int(frames.model.vis.global_.offheight), height)
    n = len(frames)
    duration = frames.t[-1]
    n_out = max(1, int(round(duration * fps)))
    renderer = mujoco.Renderer(frames.model, height=height, width=width)
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.distance, cam.azimuth, cam.elevation = 2.4, 135.0, -12.0
    cam.lookat[:] = [0.35, 0.0, 1.0]
    # `pelvis`: behind and above the robot's own frame, looking along it.  `chase`: same idea with
    # the horizon kept level, because the pelvis of this record tilts up to 19 degrees.
    pelvis_eye = (-2.60, 1.15, 0.80)
    pelvis_look = (0.10, 0.0, 0.15)
    writer = imageio.get_writer(str(out), fps=fps, macro_block_size=1)
    try:
        try:
            from PIL import Image, ImageDraw, ImageFont
            font = ImageFont.load_default(size=max(16, height // 34))
        except Exception:                      # no PIL: the frames are still correct
            Image = None
        for k in range(n_out):
            target = duration * k / max(1, n_out - 1)
            i = int(np.searchsorted(frames.t, target))
            i = min(i, n - 1)
            frames.apply(i)
            if camera == "pelvis":
                _pelvis_camera(frames, cam, pelvis_eye, pelvis_look)
            elif camera == "chase":
                _chase_camera(frames, cam, 2.15, 0.95, 0.95)
            renderer.update_scene(frames.data, camera=cam)
            image = renderer.render()
            if Image is not None:
                # Which lane is running, and what the ball is doing, on the frame itself: the
                # record switches lanes mid-run and the pose alone does not say which one it is.
                lane = {102: "a+3 standing", 112: "a+t tennis"}.get(
                    frames.width[i] if i < len(frames.width) else 0, "hold / blend")
                height_m = frames.ball_height[i]
                age = frames.ball_age[i]
                vector = frames.ball_pelvis[i] if i < len(frames.ball_pelvis) else np.full(3, np.nan)
                lines = [f"{lane}   t={frames.t[i]:5.1f} s" + ("   [pelvis frame]" if camera == "pelvis" else ""),                         (f"ball {vector[0]:+.2f} {vector[1]:+.2f} {vector[2]:+.2f} m in pelvis"
                          f"   z_world={height_m:.3f} m   age={age * 1000:.0f} ms"
                          if np.isfinite(height_m) else "ball: no sample")]
                canvas = Image.fromarray(image)
                draw = ImageDraw.Draw(canvas)
                for row, text in enumerate(lines):
                    draw.text((14, 12 + row * (font.size + 6)), text, fill=(255, 255, 255), font=font)
                image = np.asarray(canvas)
            writer.append_data(image)
    finally:
        writer.close()
        renderer.close()
    print(f"wrote {out}  ({n_out} frames, {duration:.2f} s at {fps:.0f} fps, {width}x{height})")


def ensure_environment(modules: tuple[str, ...]) -> None:
    """Run under mjlab's interpreter, which is the one with the viewers and MuJoCo 3.11."""
    me = Path(sys.executable).resolve()
    if (VENV_PYTHON.is_file() and me != VENV_PYTHON.resolve()
            and os.environ.get(REEXEC_ENV) != "1"):
        os.environ[REEXEC_ENV] = "1"
        os.execv(str(VENV_PYTHON), [str(VENV_PYTHON), str(Path(__file__).resolve()),
                                    *sys.argv[1:]])
    missing = []
    for name in modules:
        try:
            __import__(name)
        except ImportError:
            missing.append(name)
    if missing:
        raise SystemExit(
            f"missing module(s): {', '.join(missing)}.\n"
            f"This python is {sys.executable}; run with {VENV_PYTHON} "
            f"(mjlab's venv has mujoco, viser and mjviser)."
        )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True, help="samples_<run>.csv")
    ap.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    ap.add_argument("--state", choices=("rl", "any"), default="rl",
                    help="replay only the RL window (default) or the whole file")
    ap.add_argument("--pre-roll", type=float, default=0.0,
                    help="with --state rl, also show this many seconds before engagement "
                         "(the ball is hidden there, because no observation exists)")
    ap.add_argument("--start", type=float, default=0.0, help="skip this many seconds of the window")
    ap.add_argument("--end", type=float, default=None, help="stop after this many seconds")
    ap.add_argument("--viewer", choices=("viser", "gui", "none"), default="viser")
    ap.add_argument("--host", default="127.0.0.1",
                    help="address the viser viewer binds to (default: localhost only)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (viser viewer and GUI)")
    ap.add_argument("--video", type=Path, default=None, help="write an mp4 instead of a viewer")
    ap.add_argument("--fps", type=float, default=48.0)
    ap.add_argument("--size", type=str, default="1280x720")
    ap.add_argument("--ball-always", action="store_true",
                    help="draw the ball from the raw estimator stream even where the observation "
                         "has no ball term, i.e. in the standing lane; needs --raw-points")
    ap.add_argument("--raw-points", type=Path, default=None,
                    help="estimator stream (points.csv).  Place the ball from the sample the "
                         "controller held, converted with the joints, attitude and stance of "
                         "ITS capture instant instead of this tick's")
    ap.add_argument("--stale-s", type=float, default=0.5)
    ap.add_argument("--camera", choices=("free", "pelvis", "chase"), default="free",
                    help="free: fixed viewpoint in the world; pelvis: fixed pose in the robot's "
                         "pelvis frame, i.e. the frame the policy's ball vector is expressed in; "
                         "chase: follows the pelvis position and heading with a level horizon")
    args = ap.parse_args()

    needed = ("mujoco",) if args.video is not None else (
        ("mujoco", "viser", "mjviser") if args.viewer == "viser" else ("mujoco",))
    ensure_environment(needed)

    frames = Frames(args.run, args.model, state=args.state, start=args.start, end=args.end,
                    pre_roll=args.pre_roll, raw_points=args.raw_points,
                    ball_always=args.ball_always, stale_s=args.stale_s,
                    channels=args.video is None and args.viewer == "viser")
    shown = [h for h in frames.ball_height if not np.isnan(h)]
    stale = sum(1 for a in frames.ball_age if a > args.stale_s)
    hidden = len(frames) - len(shown)
    # A window outside the tennis lane has no ball observation at all; report that instead of
    # failing on an empty height list.
    heights = (f"ball height {min(shown):.3f}-{max(shown):.3f} m, " if shown
               else "no ball observation in this window, ")
    print(f"{args.run.name}: {len(frames)} frames, {frames.t[-1]:.2f} s, "
          f"{heights}"
          f"{stale} frames ({100 * stale / max(1, len(shown)):.0f} %) with a ball sample older "
          f"than {args.stale_s:.1f} s, {hidden} frames with no ball observation")
    print(f"  feet anchored: the middle of the stance stays put; the pelvis wanders "
          f"{min(frames.pelvis_offset) * 1000:.0f}-{max(frames.pelvis_offset) * 1000:.0f} mm from it "
          f"(that is the measured body sway, not foot slide)")
    if args.raw_points is not None:
        used = sum(1 for s in frames.ball_source if s == "raw, time matched")
        print(f"  ball source: {used} frames use the estimator sample at its own capture instant, "
              f"{hidden - 48 if hidden >= 48 else 0} fall back to the observation")

    if args.video is not None:
        w, h = (int(v) for v in args.size.lower().split("x"))
        replay_video(frames, args.video, args.fps, w, h, args.camera)
        return 0
    if args.viewer == "viser":
        replay_viser(frames, args.host, args.port, args.speed)
    elif args.viewer == "gui":
        replay_gui(frames, args.speed)
    return 0


if __name__ == "__main__":
    sys.exit(main())
