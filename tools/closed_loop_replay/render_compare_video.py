#!/usr/bin/env python3
"""Side-by-side video: the REAL robot and the SIMULATED robot on one a+t lane.

Both panels are the same MuJoCo scene, the same free camera and the same
headlight.  Each panel is posed in its own pelvis frame: the floating base is put
at the origin with that stream's attitude, the 31 joints are written by NAME, and
the base is lifted until the lowest foot vertex sits on the floor plane.  The two
streams are:

* REAL -- ``real_joint_pos`` from ``trajectories.npz`` and the pelvis IMU
  ``quat_w,x,y,z`` of the run's evidence CSV.
* SIM  -- ``sim_joint_pos`` and ``sim_base_quat_wxyz`` from ``trajectories.npz``.

The ball is NOT simulated and is not a result of either stream.  It is the
recorded ``ball_hist_pelvis`` term the policy was given (three pelvis-frame
samples, each ``x,y,z,age``, newest first).  The newest sample is drawn at the same
pelvis-frame coordinates in both panels, so the red sphere is an input to the
comparison.

The marker scene (red ball, green racket-face marker, model ball hidden) and the
lowest-foot/floor rule are reused from ``~/data/rl_runs/render_engagement_video.py``;
that file is imported read-only and is not modified.
"""
from __future__ import annotations

import argparse
import functools
import importlib.util
import os
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FPS = 25
PANEL = 800
HEADER = 84
FOOTER = 50
INSET = 240
ACTIVE_JOINT_COUNT = 12
JOINT_COUNT = 31
ENGAGEMENT_RENDERER = Path("~/data/rl_runs/render_engagement_video.py").expanduser()
DEFAULT_RUN_DIR = Path("/home/agiuser/data/robot234_runs/20261111T041336Z")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


@dataclass(frozen=True)
class Comparison:
    """Both streams, row-aligned, with the joint column order given by name."""

    joint_names: tuple[str, ...]
    real_joint_pos: np.ndarray
    sim_joint_pos: np.ndarray
    real_quat_wxyz: np.ndarray
    sim_quat_wxyz: np.ndarray
    ball_term: np.ndarray
    t_wall: np.ndarray
    sim_ball_pos: np.ndarray | None = None
    sim_base_pos: np.ndarray | None = None
    sim_base_quat: np.ndarray | None = None
    ball_loop: str = "log"

    def sim_ball_pelvis(self, frame: int) -> np.ndarray | None:
        """The SIMULATED ball in the simulator's own pelvis frame, or None when absent."""
        if self.sim_ball_pos is None or self.sim_base_pos is None or self.sim_base_quat is None:
            return None
        q = self.sim_base_quat[frame]
        return _quat_matrix(q).T @ (self.sim_ball_pos[frame] - self.sim_base_pos[frame])

    @property
    def frames(self) -> int:
        return len(self.t_wall)

    def ball_pelvis(self, frame: int) -> np.ndarray:
        """Newest of the three logged samples, in the pelvis frame."""
        return self.ball_term[frame, 0:3]

    def ball_age_s(self, frame: int) -> float:
        return float(self.ball_term[frame, 3])

    def has_ball(self, frame: int) -> bool:
        """The first two rows of this lane are zero-filled: no ball estimate."""
        return bool(np.any(self.ball_pelvis(frame) != 0.0))


@functools.lru_cache(maxsize=1)
def _engagement_renderer():
    if not ENGAGEMENT_RENDERER.is_file():
        raise FileNotFoundError(
            "the single-robot renderer this tool reuses is not present: "
            f"{ENGAGEMENT_RENDERER}"
        )
    spec = importlib.util.spec_from_file_location(
        "render_engagement_video", ENGAGEMENT_RENDERER
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_scene_model() -> mujoco.MjModel:
    """The engagement renderer's model: scene + markers, model ball hidden."""
    return _engagement_renderer().load_model()


def joint_qpos_addresses(model: mujoco.MjModel, joint_names: tuple[str, ...]) -> np.ndarray:
    """Qpos address of each joint, in the order of ``joint_names``.

    The lookup is by NAME.  A positional mapping would pass silently on this
    model because the model's joint order happens to match the export's order, so
    an unknown, duplicated or wrongly typed name raises instead.
    """
    addresses = []
    for name in joint_names:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, str(name))
        if joint < 0:
            raise ValueError(f"joint {name!r} from joint_names is not in the model")
        if model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE:
            raise ValueError(f"joint {name!r} from joint_names is not a hinge joint")
        addresses.append(int(model.jnt_qposadr[joint]))
    if len(set(addresses)) != len(addresses):
        raise ValueError("joint_names maps two names to one qpos address")
    if len(addresses) != JOINT_COUNT:
        raise ValueError(
            f"expected {JOINT_COUNT} joint names, got {len(addresses)}: {joint_names}"
        )
    return np.asarray(addresses, dtype=int)


def load_comparison(run_dir: Path) -> Comparison:
    """Read both streams and check that their row and column alignment is real."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import lane as lane_module

    # Either the canonical ``<run>/closed_loop_replay`` or a replay written straight into the
    # directory that was passed.
    trajectory_path = run_dir / "closed_loop_replay" / "trajectories.npz"
    if not trajectory_path.is_file() and (run_dir / "trajectories.npz").is_file():
        trajectory_path = run_dir / "trajectories.npz"
    if not trajectory_path.is_file():
        raise FileNotFoundError(f"no replay trajectories: {trajectory_path}")
    with np.load(trajectory_path) as npz:
        joint_names = tuple(str(name) for name in npz["joint_names"])
        real_joint_pos = np.array(npz["real_joint_pos"], dtype=float)
        sim_joint_pos = np.array(npz["sim_joint_pos"], dtype=float)
        sim_quat_wxyz = np.array(npz["sim_base_quat_wxyz"], dtype=float)
        ball_term = np.array(npz["ball_term"], dtype=float)
        sim_ball_pos = np.array(npz["sim_ball_pos"], dtype=float) if "sim_ball_pos" in npz else None
        sim_base_pos = np.array(npz["sim_base_pos"], dtype=float) if "sim_base_pos" in npz else None
        sim_base_quat = (
            np.array(npz["sim_base_quat_wxyz"], dtype=float)
            if "sim_base_quat_wxyz" in npz else None
        )
        ball_loop = str(npz["ball_loop"]) if "ball_loop" in npz else "log"
        t_wall = np.array(npz["t_wall"], dtype=float)

    lane_dir = run_dir
    if not any(run_dir.glob("samples_*.csv")):
        # Passed a replay directory: the recorded lane lives in its parent run directory.
        lane_dir = run_dir.parent
    recorded = lane_module.load_lane(lane_dir)
    # A ball-seeded replay drops the leading frames whose recorded ball term is zero-filled, so
    # the trajectory can be SHORTER than the lane.  Align on the tail: the replay always starts at
    # a lane row and runs forward, so the offset is the length difference, and the time check below
    # proves the alignment instead of assuming it.
    offset = len(recorded.t_wall) - len(t_wall)
    if offset > 0:
        print(f"[compare] the replay starts {offset} lane row(s) in; aligning on the tail", flush=True)
        recorded = _trim_recorded(recorded, offset)
    if not (
        len(recorded.t_wall)
        == len(real_joint_pos)
        == len(sim_joint_pos)
        == len(sim_quat_wxyz)
        == len(ball_term)
        == len(t_wall)
    ):
        raise ValueError(
            "the lane CSV and trajectories.npz have different row counts: "
            f"{len(recorded.t_wall)} vs {len(t_wall)}"
        )
    if np.abs(recorded.t_wall - t_wall).max() > 1e-6:
        raise ValueError("the lane CSV and trajectories.npz are not row-aligned in time")
    # This is the loud version of the column-order assumption: real_joint_pos is
    # indexed by joint_names, the recorder writes pos0..30 in the export's order,
    # so the two must agree value for value.  A shuffled joint_names vector fails
    # here instead of rendering a permuted robot.
    if not np.array_equal(recorded.joint_pos, real_joint_pos):
        raise ValueError(
            "trajectories.npz real_joint_pos columns are not in the recorder's "
            "pos0..30 order; joint_names cannot be trusted for this file"
        )
    if len(joint_names) != JOINT_COUNT:
        raise ValueError(f"joint_names has {len(joint_names)} entries, expected {JOINT_COUNT}")

    return Comparison(
        joint_names=joint_names,
        real_joint_pos=real_joint_pos,
        sim_joint_pos=sim_joint_pos,
        real_quat_wxyz=np.array(recorded.quat_wxyz, dtype=float),
        sim_quat_wxyz=sim_quat_wxyz,
        ball_term=ball_term,
        t_wall=t_wall,
        sim_ball_pos=sim_ball_pos,
        sim_base_pos=sim_base_pos,
        sim_base_quat=sim_base_quat,
        ball_loop=ball_loop,
    )


def active_joint_indices(real_joint_pos: np.ndarray) -> np.ndarray:
    """Twelve most active joints of the lane, by recorded standard deviation.

    Same definition as ``compare.ACTIVE_JOINT_COUNT``; sorted so the RMS is over
    a fixed set for the whole clip.
    """
    return np.sort(np.argsort(-real_joint_pos.std(axis=0))[:ACTIVE_JOINT_COUNT])


def build_camera() -> mujoco.MjvCamera:
    """One camera for the whole clip, framed on the lane's working volume.

    The volume was measured over this lane: the feet are on z = 0, the racket face
    stays inside x 0.42..0.65 / y -0.36..0.14 / z 1.02..1.18, and the logged ball
    reaches z = 1.45 and |y| = 0.44.  The header and footer cover the top 84 and
    bottom 50 pixels, so the distance keeps that volume inside the visible band.
    """
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = (0.35, -0.05, 0.62)
    camera.distance = 2.9
    camera.azimuth, camera.elevation = 135.0, -13.0
    return camera


def place_panel(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    qpos_addresses: np.ndarray,
    joint_pos: np.ndarray,
    quat_wxyz: np.ndarray,
    ball_pelvis: np.ndarray | None,
) -> tuple[float, np.ndarray | None]:
    """Pose one stream in its pelvis frame and stand it on the shared floor.

    Returns the base lift and the ball position in model world (``None`` when the
    logged slot is zero-filled).
    """
    renderer = _engagement_renderer()
    norm = float(np.linalg.norm(quat_wxyz))
    if not np.isfinite(norm) or norm == 0.0:
        raise ValueError(f"degenerate pelvis quaternion: {quat_wxyz}")
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = 0.0
    data.qpos[3:7] = quat_wxyz / norm
    data.qpos[qpos_addresses] = joint_pos
    mujoco.mj_forward(model, data)
    # Stand the robot on the floor: lift the base until the lowest foot vertex is
    # at z = 0.  The floor plane is not moved, so both panels share it.
    lift = -renderer.lowest_foot_point(model, data)
    data.qpos[2] += lift
    mujoco.mj_forward(model, data)

    pelvis = model.body("pelvis").id
    rotation = data.xmat[pelvis].reshape(3, 3)
    ball_world = None
    if ball_pelvis is not None:
        ball_world = data.xpos[pelvis] + rotation @ ball_pelvis
    ball_marker = model.body("ball_mark").mocapid[0]
    face_marker = model.body("face_mark").mocapid[0]
    data.mocap_pos[ball_marker] = (
        ball_world if ball_world is not None else np.array([0.0, 0.0, -50.0])
    )
    data.mocap_pos[face_marker] = data.site_xpos[model.site("face_center").id]
    mujoco.mj_forward(model, data)
    return float(lift), ball_world


def _hud(
    image: Image.Image,
    label: str,
    accent: tuple[int, int, int],
    frame: int,
    total: int,
    lane_seconds: float,
    error: np.ndarray,
    joint_names: tuple[str, ...],
    active: np.ndarray,
    ball: np.ndarray | None,
    ball_age: float,
    video_speed: float,
    ball_is_sim: bool,
) -> None:
    draw = ImageDraw.Draw(image)
    title = ImageFont.truetype(FONT_BOLD, 24)
    body = ImageFont.truetype(FONT, 17)
    small = ImageFont.truetype(FONT, 15)
    tiny = ImageFont.truetype(FONT, 14)

    worst = int(np.argmax(np.abs(error)))
    draw.rectangle([0, 0, PANEL, HEADER], fill=(0, 0, 0))
    draw.rectangle([0, 0, 6, HEADER], fill=accent)
    draw.text((16, 8), label, font=title, fill=accent)
    draw.text(
        (16, 40),
        f"frame {frame:4d}/{total}   lane t+{lane_seconds:6.2f} s",
        font=body,
        fill=(235, 235, 235),
    )
    draw.text(
        (16, 62),
        f"worst joint |sim-real| {abs(error[worst]):.3f} rad  "
        f"({joint_names[worst].removesuffix('_joint')})",
        font=small,
        fill=(235, 235, 235),
    )

    rms = float(np.sqrt(np.mean(error[active] ** 2)))
    draw.rectangle([0, PANEL - FOOTER, PANEL, PANEL], fill=(0, 0, 0))
    if ball is None:
        ball_text = "ball (pelvis frame) no sample: zero-filled slot, marker hidden"
    else:
        ball_text = (
            f"ball (pelvis frame) x={ball[0]:+.3f} y={ball[1]:+.3f} z={ball[2]:+.3f} m"
            f"  age {ball_age * 1000:4.0f} ms  - "
            + ("SIMULATED ball, fed back to the policy" if ball_is_sim
               else "logged INPUT, not a result")
        )
    draw.text((10, PANEL - FOOTER + 3), ball_text, font=tiny, fill=(255, 190, 190))
    draw.text(
        (10, PANEL - FOOTER + 24),
        f"12-joint RMS (most active) {rms:.3f} rad   |   "
        f"video {FPS} fps = {video_speed:.2f}x lane time   |   same camera, "
        f"lighting and ball",
        font=tiny,
        fill=(190, 210, 235),
    )


def render(run_dir: Path, out_dir: Path, limit: int | None = None) -> dict:
    started = time.time()
    comparison = load_comparison(run_dir)
    frames = comparison.frames if limit is None else min(limit, comparison.frames)
    if frames < 2:
        raise ValueError(f"need at least two frames, got {frames}")

    model = load_scene_model()
    qpos_addresses = joint_qpos_addresses(model, comparison.joint_names)
    active = active_joint_indices(comparison.real_joint_pos)
    camera = build_camera()
    error = comparison.sim_joint_pos - comparison.real_joint_pos
    lane_span = float(comparison.t_wall[frames - 1] - comparison.t_wall[0])
    video_span = (frames - 1) / FPS
    video_speed = lane_span / video_span if video_span > 0 else 1.0

    out_dir.mkdir(parents=True, exist_ok=True)
    video_path = out_dir / "compare_real_sim.mp4"
    contact_path = out_dir / "compare_contact.png"

    renderer = mujoco.Renderer(model, PANEL, PANEL)
    inset_renderer = mujoco.Renderer(model, INSET, INSET)
    real_data = mujoco.MjData(model)
    sim_data = mujoco.MjData(model)
    contact_indices = [
        round(fraction * (frames - 1)) for fraction in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0)
    ]
    contact_frames: dict[int, Image.Image] = {}

    canvas_size = (2 * PANEL, PANEL)
    writer = subprocess.Popen(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{canvas_size[0]}x{canvas_size[1]}", "-r", str(FPS), "-i", "-",
            "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
            "-pix_fmt", "yuv420p", "-threads", "1", "-movflags", "+faststart",
            str(video_path),
        ],
        stdin=subprocess.PIPE,
    )
    try:
        for frame in range(frames):
            # REAL panel: the logged pelvis-frame sample.  SIM panel: the simulated ball, put
            # into the SIMULATOR's own pelvis frame - the same quantity the policy consumed when
            # the ball loop was closed.  In a log-ball run both panels get the logged sample.
            real_ball = comparison.ball_pelvis(frame) if comparison.has_ball(frame) else None
            sim_ball = real_ball
            if comparison.ball_loop == "sim":
                candidate = comparison.sim_ball_pelvis(frame)
                if candidate is not None:
                    sim_ball = candidate
            place_panel(
                model,
                real_data,
                qpos_addresses,
                comparison.real_joint_pos[frame],
                comparison.real_quat_wxyz[frame],
                real_ball,
            )
            place_panel(
                model,
                sim_data,
                qpos_addresses,
                comparison.sim_joint_pos[frame],
                comparison.sim_quat_wxyz[frame],
                sim_ball,
            )

            canvas = Image.new("RGB", canvas_size, (0, 0, 0))
            lane_seconds = float(comparison.t_wall[frame] - comparison.t_wall[0])
            for column, (data, label, accent) in enumerate(
                (
                    (real_data, "REAL ROBOT", (255, 176, 60)),
                    (sim_data, "SIMULATOR", (90, 200, 255)),
                )
            ):
                renderer.update_scene(data, camera=camera)
                panel = Image.fromarray(renderer.render())
                top_view = mujoco.MjvCamera()
                top_view.type = mujoco.mjtCamera.mjCAMERA_FREE
                top_view.lookat[:] = camera.lookat
                top_view.distance = camera.distance
                top_view.azimuth, top_view.elevation = 90.0, -89.0
                inset_renderer.update_scene(data, camera=top_view)
                inset = Image.fromarray(inset_renderer.render())
                panel.paste(inset, (PANEL - INSET - 8, PANEL - FOOTER - INSET - 8))
                _hud(
                    panel,
                    label,
                    accent,
                    frame,
                    frames,
                    lane_seconds,
                    error[frame],
                    comparison.joint_names,
                    active,
                    sim_ball if column == 1 else real_ball,
                    comparison.ball_age_s(frame),
                    video_speed,
                    ball_is_sim=(column == 1 and comparison.ball_loop == "sim"),
                )
                canvas.paste(panel, (column * PANEL, 0))
            draw = ImageDraw.Draw(canvas)
            draw.rectangle([PANEL - 1, 0, PANEL, PANEL], fill=(255, 255, 255))
            if frame in contact_indices:
                contact_frames[frame] = canvas.copy()

            writer.stdin.write(np.asarray(canvas, dtype=np.uint8).tobytes())
            if frame % 100 == 0 or frame == frames - 1:
                elapsed = time.time() - started
                rate = (frame + 1) / elapsed if elapsed > 0 else 0.0
                remaining = (frames - frame - 1) / rate if rate > 0 else float("nan")
                print(
                    f"[compare] frame {frame + 1}/{frames}  elapsed {elapsed:6.1f} s  "
                    f"{rate:5.1f} fps  eta {remaining:5.1f} s",
                    flush=True,
                )
    finally:
        if writer.stdin is not None:
            writer.stdin.close()
        returncode = writer.wait()
        renderer.close()
        inset_renderer.close()
    if returncode != 0:
        raise RuntimeError(f"ffmpeg exited with {returncode}")

    _write_contact_sheet(contact_path, contact_frames, contact_indices)
    elapsed = time.time() - started
    print(
        f"[compare] wrote {video_path} ({frames} frames, {video_span:.2f} s at {FPS} fps, "
        f"lane span {lane_span:.2f} s) and {contact_path} in {elapsed:.1f} s",
        flush=True,
    )
    return {
        "video": str(video_path),
        "contact_sheet": str(contact_path),
        "frames": frames,
        "video_seconds": video_span,
        "lane_seconds": lane_span,
        "contact_frames": contact_indices,
    }


def _write_contact_sheet(
    path: Path, frames: dict[int, Image.Image], indices: list[int]
) -> None:
    """Six full frames, two columns by three rows."""
    scale = 0.6
    cell_width = round(2 * PANEL * scale)
    cell_height = round(PANEL * scale)
    sheet = Image.new("RGB", (2 * cell_width + 6, 3 * cell_height + 8), (20, 20, 20))
    for slot, frame in enumerate(indices):
        if frame not in frames:
            raise KeyError(f"contact frame {frame} was not rendered")
        image = frames[frame].resize((cell_width, cell_height), Image.LANCZOS)
        column = slot % 2
        row = slot // 2
        sheet.paste(image, (column * (cell_width + 6), row * (cell_height + 4)))
    sheet.save(path)


def _quat_matrix(q_wxyz) -> np.ndarray:
    """Rotation matrix of a (w, x, y, z) quaternion, normalised first."""
    q = np.asarray(q_wxyz, dtype=float)
    q = q / np.linalg.norm(q)
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def _trim_recorded(recorded, offset: int):
    """The lane object with every per-row array dropped by `offset` leading rows."""
    import dataclasses

    values = {}
    for field in dataclasses.fields(recorded):
        value = getattr(recorded, field.name)
        values[field.name] = value[offset:] if hasattr(value, "__getitem__") and not isinstance(value, str) else value
    return type(recorded)(**values)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, default=DEFAULT_RUN_DIR)
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="default: <run-dir>/closed_loop_replay",
    )
    parser.add_argument(
        "--frames", type=int, default=None, help="render only a prefix (debugging)."
    )
    args = parser.parse_args(argv)
    out_dir = args.out_dir or (args.run_dir / "closed_loop_replay")
    print(
        f"[compare] run {args.run_dir}  out {out_dir}  MUJOCO_GL="
        f"{os.environ.get('MUJOCO_GL')}",
        flush=True,
    )
    render(args.run_dir, out_dir, limit=args.frames)
    return 0


if __name__ == "__main__":
    sys.exit(main())
