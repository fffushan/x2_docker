"""Row-exact interactive replay of one recorded run, served on localhost by viser.

Companion to ``tools/replay_run.py --viewer viser``.  The record is replayed by moving a single
row cursor: the viewer runs no physics step, it only applies the logged joints (:meth:`Frames.apply`
-> ``mj_forward``) and hands that ``MjData`` to ``mjviser.ViserMujocoScene.update_from_mjdata``.
Every scene update, readout line and plot marker therefore describes exactly one CSV row.

The cursor is an index into the retained rows of one window.  Rows are not ticks: the record is
written at 48.5 Hz while the policy runs at 50 Hz, so 2.7 % of the ticks are absent and
``control_tick`` jumps by 2 at those places.  Stepping moves one row and the readout shows the
row's own ``control_tick``; a skipped tick stays visible as a gap instead of being filled in.

Playback time is ``t_mono``; ``t_wall`` is a different clock and is never used for the cursor.

The two derived markers reuse the operator definitions from the analysis scripts in
``~/data/robot162_runs`` (``rank_bounces.py``, ``racket_vs_body.py``) without importing them or any
other file outside this checkout.  They are measurements of this tool on the current window, not
recorded fields, and are labelled ``derived`` everywhere.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

STANDING_WIDTH = 102
TENNIS_WIDTH = 112
LANE_BY_WIDTH = {STANDING_WIDTH: "a+3 standing", TENNIS_WIDTH: "a+t tennis"}

# `rank_bounces.py`: a ball sample older than this is not a contact candidate.
BALL_STALE_S = 0.5
# Thresholds from the operator's bounce definition.
BOUNCE_FALL_M = 0.02
BOUNCE_WINDOW_S = 0.3
BOUNCE_LATERAL_MAX_M = 0.5
BOUNCE_HEIGHT_MIN_M = -0.05
BOUNCE_HEIGHT_MAX_M = 0.15
BOUNCE_DISTANCE_MAX_M = 0.3
BOUNCE_SPACING_S = 0.15

# A stalled render loop must not teleport the cursor.
MAX_PLAY_DT_S = 0.25
# uPlot sends a whole series; update the scene and all charts at the same rate.
RENDER_PERIOD_S = 1.0 / 20.0


def lane_label(width: int) -> str:
    """The engagement lane of one row, from `true_observation_width`."""
    return LANE_BY_WIDTH.get(int(width), "hold / blend")


class Player:
    """One row cursor over the retained rows of a window, driven by ``t_mono``.

    The cursor only ever holds a row index of the window.  There is no interpolation, no
    millisecond step and no tick synthesis: a step is exactly one retained row, whatever
    ``control_tick`` does across it.
    """

    def __init__(self, times, *, speed: float = 1.0) -> None:
        self.times = np.asarray(times, dtype=float)
        if self.times.ndim != 1 or self.times.size == 0:
            raise ValueError("Player needs the non-empty per-row time base")
        self.index = 0
        self.loop_start = 0
        self.loop_end = self.times.size - 1
        self.playing = False
        self.speed = float(np.clip(speed, 0.05, 4.0))
        self._play_time = float(self.times[0])
        self._last_now = time.monotonic()

    def __len__(self) -> int:
        return int(self.times.size)

    @property
    def time(self) -> float:
        """Playback time of the cursor, in seconds from the window start."""
        return float(self.times[self.index])

    def set_loop(self, start_s: float, end_s: float) -> tuple[int, int]:
        """Loop endpoints in seconds, snapped to retained rows."""
        last = self.times.size - 1
        start = int(np.searchsorted(self.times, float(start_s), side="left"))
        end = int(np.searchsorted(self.times, float(end_s), side="right")) - 1
        start = min(max(start, 0), last)
        end = min(max(end, 0), last)
        if end < start:
            start, end = end, start
        self.loop_start, self.loop_end = start, end
        self.set_cursor(min(max(self.index, start), end), pause=False)
        return self.loop_start, self.loop_end

    def set_cursor(self, index: int, *, pause: bool = True) -> int:
        """Put the cursor on one retained row.  Manual moves stop playback by default."""
        self.index = min(max(int(index), 0), self.times.size - 1)
        self._play_time = float(self.times[self.index])
        self._last_now = time.monotonic()
        if pause:
            self.playing = False
        return self.index

    def step(self, rows: int) -> int:
        """Manual stepping always inspects adjacent rows, independent of the playback loop."""
        return self.set_cursor(self.index + int(rows))

    def play(self) -> None:
        if not self.loop_start <= self.index <= self.loop_end:
            self.set_cursor(self.loop_start)
        self.playing = True
        self._play_time = float(self.times[self.index])
        self._last_now = time.monotonic()

    def pause(self) -> None:
        self.playing = False
        self._last_now = time.monotonic()

    def toggle(self) -> bool:
        self.pause() if self.playing else self.play()
        return self.playing

    def tick(self, now: float) -> int:
        """Advance the cursor on the record's own clock; returns the row index."""
        dt = min(max(float(now) - self._last_now, 0.0), MAX_PLAY_DT_S)
        self._last_now = float(now)
        return self.advance(dt)

    def advance(self, dt: float) -> int:
        """Advance by ``dt`` seconds of record time, wrapping inside the loop range."""
        if not self.playing:
            return self.index
        start, end = self.loop_start, self.loop_end
        span = float(self.times[end] - self.times[start])
        if span <= 0.0:
            return self.index
        self._play_time += max(float(dt), 0.0) * self.speed
        if self._play_time > self.times[end]:
            # Wrap inside the loop range, so a speed change or a stall never skips the range.
            self._play_time = float(self.times[start]) + (
                self._play_time - float(self.times[start])) % span
        index = int(np.searchsorted(self.times, self._play_time, side="right")) - 1
        self.index = min(max(index, start), end)
        return self.index


@dataclass(frozen=True)
class DerivedMarkers:
    """Values this tool measured on the tennis rows of the current window.

    The arrays are window-length and NaN outside the tennis lane.  Nothing here is a recorded
    field, so every use of it says `derived`.
    """

    tennis_rows: int
    bounce: tuple[int, ...]
    head_clearance: np.ndarray
    height: np.ndarray
    lateral: np.ndarray
    distance: np.ndarray
    note: str = ""

    @property
    def last_bounce(self) -> int | None:
        return self.bounce[-1] if self.bounce else None

    @property
    def head_min(self) -> int | None:
        rows = np.flatnonzero(np.isfinite(self.head_clearance))
        return int(rows[np.argmin(self.head_clearance[rows])]) if rows.size else None

    @property
    def head_min_m(self) -> float | None:
        row = self.head_min
        return None if row is None else float(self.head_clearance[row])


def _window_max(values: np.ndarray) -> float:
    finite = values[np.isfinite(values)]
    return float(finite.max()) if finite.size else -np.inf


def bounce_rows(times, height, lateral, distance, valid) -> tuple[int, ...]:
    """Contact ticks by the operator gate in ``rank_bounces.py``.

    A local minimum of the height along the plate normal that falls and rises by at least 2 cm
    within 0.3 s on each side, lies within 0.5 m laterally, sits in -0.05..0.15 m of the plate
    plane and within 0.3 m of the plate centre, with accepted contacts 0.15 s apart.

    Rows without a usable observation are not candidates. Each side uses a bounded window.
    """
    times = np.asarray(times, dtype=float)
    height = np.asarray(height, dtype=float)
    lateral = np.asarray(lateral, dtype=float)
    distance = np.asarray(distance, dtype=float)
    valid = np.asarray(valid, dtype=bool)
    keep: list[int] = []
    for k in range(1, times.size - 1):
        if not valid[k]:
            continue
        if not (height[k] <= height[k - 1] and height[k] < height[k + 1]):
            continue
        back = (times >= times[k] - BOUNCE_WINDOW_S) & (times <= times[k])
        ahead = (times >= times[k]) & (times <= times[k] + BOUNCE_WINDOW_S)
        if _window_max(height[back]) - height[k] < BOUNCE_FALL_M:
            continue
        if _window_max(height[ahead]) - height[k] < BOUNCE_FALL_M:
            continue
        if not np.isfinite(lateral[k]) or lateral[k] > BOUNCE_LATERAL_MAX_M:
            continue
        if not BOUNCE_HEIGHT_MIN_M <= height[k] <= BOUNCE_HEIGHT_MAX_M:
            continue
        if not np.isfinite(distance[k]) or distance[k] > BOUNCE_DISTANCE_MAX_M:
            continue
        if keep and times[k] - times[keep[-1]] < BOUNCE_SPACING_S:
            continue
        keep.append(k)
    return tuple(keep)


def _head_collision_geoms(model) -> list[int]:
    """The model's head collision geometry: the `head_pitch_link` cylinder, per the handover."""
    head = model.body("head_pitch_link").id
    return [g for g in range(model.ngeom)
            if int(model.geom_bodyid[g]) == head
            and (int(model.geom_contype[g]) or int(model.geom_conaffinity[g]))]


def _plate_in_pelvis(model, data) -> tuple[np.ndarray, np.ndarray]:
    """Plate centre and plate normal in the pelvis frame, exactly as `rank_bounces.plate`."""
    pelvis = model.body("pelvis").id
    racket = model.body("tennis_racket").id
    pelvis_rot = data.xmat[pelvis].reshape(3, 3)
    plate_rot = pelvis_rot.T @ data.xmat[racket].reshape(3, 3)
    centre = pelvis_rot.T @ (data.site_xpos[model.site("face_center").id] - data.xpos[pelvis])
    return centre, plate_rot[:, 2]


def measure_markers(frames) -> DerivedMarkers:
    """Measure the derived markers on the tennis rows of ``frames``' window.

    Reuses the one FK in :meth:`Frames.apply`; the distances and the normal projection are the
    same in the pelvis frame and in the replay's feet-anchored world frame.  Leaves
    ``frames.data`` on the last tennis row, so the caller must render again.
    """
    import mujoco

    n = len(frames)
    lane = [i for i in range(n) if frames.width[i] == TENNIS_WIDTH]
    height = np.full(n, np.nan)
    lateral = np.full(n, np.nan)
    distance = np.full(n, np.nan)
    head_clearance = np.full(n, np.nan)
    if not lane:
        return DerivedMarkers(tennis_rows=0, bounce=(), head_clearance=head_clearance,
                              height=height, lateral=lateral, distance=distance,
                              note="no tennis-lane row (true_observation_width 112) in this window")

    model = frames.model
    bed = model.geom("string_bed").id
    head = _head_collision_geoms(model)
    for i in lane:
        frames.apply(i)
        centre, normal = _plate_in_pelvis(model, frames.data)
        ball = frames.ball_pelvis[i]
        if np.isfinite(ball).all():
            rel = ball - centre
            height[i] = float(rel @ normal)
            lateral[i] = float(np.linalg.norm(rel - height[i] * normal))
            distance[i] = float(np.linalg.norm(rel))
        head_clearance[i] = min(
            float(mujoco.mj_geomDistance(model, frames.data, bed, g, 1.0, None)) for g in head)

    age = np.asarray(frames.ball_age)
    valid = np.isfinite(height) & (age >= 0) & (age < BALL_STALE_S)
    times = np.asarray(frames.t, dtype=float)
    return DerivedMarkers(
        tennis_rows=len(lane),
        bounce=bounce_rows(times, height, lateral, distance, valid),
        head_clearance=head_clearance, height=height, lateral=lateral, distance=distance)


def manifest_joint_order(run_csv: Path) -> list[str] | None:
    """`policy_contracts[0].joint_order` from the run's manifest, or None if absent."""
    run_csv = Path(run_csv)
    run = run_csv.stem.split("_", 1)[-1] if run_csv.stem.startswith("samples_") else run_csv.stem
    manifest = run_csv.with_name(f"manifest_{run}.json")
    if not manifest.is_file():
        return None
    try:
        order = json.loads(manifest.read_text())["policy_contracts"][0]["joint_order"]
    except (KeyError, IndexError, TypeError, ValueError) as exc:
        raise ValueError(f"{manifest}: invalid joint order") from exc
    return [str(name) for name in order]


def readout_lines(frames, index: int, markers: DerivedMarkers | None = None) -> list[str]:
    """Plain-text facts about the cursor row, one per line."""
    index = int(index)
    source_row = frames.playhead[index] if index < len(frames.playhead) else -1
    identity = frames.identity[index] if index < len(frames.identity) else ""
    lines = [
        f"row {index}/{len(frames) - 1} · csv data row {source_row} · "
        f"control_tick {frames.control_tick[index]} · {lane_label(frames.width[index])} · "
        f"identity {identity or '(not recorded)'}",
        f"t = {frames.t[index]:.3f} s from the window start · state {frames.state[index]} · "
        f"true_observation_width {frames.width[index]}",
    ]
    ball = frames.ball_pelvis[index]
    age = frames.ball_age[index]
    if np.isfinite(ball).all():
        stale = f" · STALE (older than {frames.stale_s * 1000:.0f} ms)" if age > frames.stale_s else ""
        lines.append(f"ball in pelvis ({ball[0]:+.2f} {ball[1]:+.2f} {ball[2]:+.2f}) m · "
                     f"age {age * 1000:.0f} ms · z_world {frames.ball_height[index]:.3f} m{stale}")
    else:
        lines.append("ball: no observation at this row (the record holds zeros, not a position)")
    if frames.ball_shown[index] and frames.ball_source[index] != "observation":
        lines.append(f"3D ball source: {frames.ball_source[index]}")
    lines.append(f"pose: feet-anchored reconstruction · "
                 f"pelvis {frames.pelvis_offset[index] * 1000:.0f} mm from the stance anchor")
    if markers is not None:
        lines.extend(_marker_lines(frames, index, markers))
    return lines


def _marker_lines(frames, index: int, markers: DerivedMarkers) -> list[str]:
    if markers.tennis_rows == 0:
        return [f"derived markers: unavailable — {markers.note}"]
    lines = []
    last = markers.last_bounce
    if last is None:
        lines.append("derived · last bounce: none detected in this window")
    else:
        lines.append(f"derived · last bounce: row {last} (control_tick {frames.control_tick[last]}, "
                     f"t {frames.t[last]:.3f} s), {len(markers.bounce)} detected"
                     f"{' — cursor' if index == last else ''}")
    head = markers.head_min
    if head is None:
        lines.append("derived · plate–head clearance: unavailable in this window")
    else:
        lines.append(f"derived · plate–head minimum: row {head} (control_tick "
                     f"{frames.control_tick[head]}, t {frames.t[head]:.3f} s) = "
                     f"{markers.head_min_m * 100:.2f} cm, against the model head cylinder"
                     f"{' — cursor' if index == head else ''}")
    return lines


def joint_lines(frames, names: list[str], name: str, index: int) -> list[str]:
    """The selected joint's channels at the cursor row."""
    index = int(index)
    if name not in names:
        return [f"joint: {name} is not in this run's joint order"]
    j = names.index(name)
    channels = getattr(frames, "channels", {})
    if not channels:
        return [f"{name} (index {j})", "channels not loaded: build Frames with channels=True"]
    pos, tgt, pub = (channels[k][index, j] for k in ("pos", "tgt", "pub"))
    eff, cmd_eff = (channels[k][index, j] for k in ("eff", "cmd_eff"))
    kp, kd = (channels[k][index, j] for k in ("kp", "kd"))
    return [
        f"{name} (index {j})",
        f"pos {pos:+.4f} · tgt {tgt:+.4f} · pub {pub:+.4f}  [rad]",
        f"eff {eff:+.3f} N·m (device reported) · "
        f"cmd_eff {cmd_eff:+.3f} N·m (calculated, unclipped)",
        f"kp {kp:.2f} · kd {kd:.3f}",
    ]


def _html(lines: list[str]) -> str:
    escaped = [line.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
               for line in lines]
    return ('<div style="font-family: ui-monospace, monospace; font-size: 0.82em; '
            'line-height: 1.35; padding: 0 0.6em 0.3em 0.6em;">' + "<br>".join(escaped) + "</div>")


def _line(label: str, stroke: str) -> dict:
    return {"label": label, "stroke": stroke, "width": 1.6}


def _points(label: str, fill: str, size: float) -> dict:
    # Width 0 hides the connecting line, so only the marker points are drawn.
    return {"label": label, "stroke": fill, "fill": fill, "width": 0,
            "points": {"show": True, "size": size, "fill": fill, "stroke": fill, "width": 0}}


class _Plot:
    """A uPlot chart whose last series is a marker at the cursor row.

    uPlot data is one aligned block per update, so the marker is a series that is NaN everywhere
    except the cursor row.  At the cursor row it repeats a real value of one of the plotted
    channels; no number is invented.
    """

    def __init__(self, gui, title: str, times: np.ndarray, channels: list[tuple[str, str, np.ndarray]],
                 static: list[tuple[str, str, np.ndarray]], height: int) -> None:
        self.times = np.asarray(times, dtype=float)
        self.channels = channels
        self.static = static
        self.handle = gui.add_uplot(
            data=self._data(np.full(self.times.size, np.nan)),
            series=(({},)
                    + tuple(_line(label, stroke) for label, stroke, _ in channels)
                    + tuple(_points(label, stroke, 7.0) for label, stroke, _ in static)
                    + (_points("cursor", "#ff4444", 9.0),)),
            title=title,
            height=height,
            scales={"x": {"time": False}},
            axes=({"label": "t [s] from window start"}, {"label": ""}),
        )

    def _data(self, cursor: np.ndarray) -> tuple[np.ndarray, ...]:
        return ((self.times,)
                + tuple(values for _, _, values in self.channels)
                + tuple(values for _, _, values in self.static)
                + (cursor,))

    def set_channels(self, title: str, channels: list[tuple[str, str, np.ndarray]]) -> None:
        self.channels = channels
        self.handle.title = title
        self.handle.series = (({},)
                              + tuple(_line(label, stroke) for label, stroke, _ in channels)
                              + tuple(_points(label, stroke, 7.0) for label, stroke, _ in self.static)
                              + (_points("cursor", "#ff4444", 9.0),))

    def publish(self, index: int) -> None:
        marker = np.full(self.times.size, np.nan)
        for _, _, values in self.channels + self.static:
            if np.isfinite(values[index]):
                marker[index] = float(values[index])
                break
        self.handle.data = self._data(marker)


def marker_summary(frames, markers: DerivedMarkers) -> str:
    """One line naming both derived markers, for the console and the operator log."""
    if markers.last_bounce is None:
        bounce = "none detected"
    else:
        row = markers.last_bounce
        bounce = (f"{len(markers.bounce)} detected, last row {row} "
                  f"(control_tick {frames.control_tick[row]})")
    if markers.head_min is None:
        head = "unavailable"
    else:
        row = markers.head_min
        head = (f"{markers.head_min_m * 100:.2f} cm at row {row} "
                f"(control_tick {frames.control_tick[row]})")
    return (f"{markers.tennis_rows} tennis rows in this window; derived bounce: {bounce}; "
            f"derived plate–head minimum: {head}")


def open_viewer(frames, *, host: str = "127.0.0.1", port: int = 8080,
                speed: float = 1.0) -> None:
    """Serve the viewer on ``host:port`` and block until Ctrl-C.  Runs no physics step."""
    import mjviser
    import viser

    names = frames.joint_names
    player = Player(frames.t, speed=speed)
    markers = measure_markers(frames)
    times = np.asarray(frames.t, dtype=float)
    pelvis_body = frames.model.body("pelvis").id
    default_joint = names.index("right_elbow_joint") if "right_elbow_joint" in names else 0

    print(f"  derived markers: {marker_summary(frames, markers)}")

    server = viser.ViserServer(host=host, port=port, label="X2 replay")
    # Free orbit by default: every client opens on one fixed world viewpoint, which is also the
    # target of "Reset View" in the client.  Following moves the camera, never the geometry.
    server.initial_camera.position = video_eye()
    server.initial_camera.look_at = _VIDEO_LOOKAT
    server.initial_camera.up = (0.0, 0.0, 1.0)
    scene = mjviser.ViserMujocoScene(server, frames.model, num_envs=1)
    # The world is the feet-anchored reconstruction, so it stays fixed in the scene; following
    # the pelvis moves the camera instead of shifting the geometry under it.
    scene.camera_tracking_enabled = False

    state = {"shown": -1, "dirty": True, "rendered": 0.0, "joint": names[default_joint]}

    gui = server.gui
    readout = gui.add_html(_html(readout_lines(frames, 0, markers)), order=0)
    scrub = gui.add_slider("row", 0, max(1, len(frames) - 1), 1, 0, order=1)

    with gui.add_folder("transport"):
        play = gui.add_button("play", icon=viser.Icon.PLAYER_PLAY)
        previous = gui.add_button("previous row", icon=viser.Icon.CARET_LEFT)
        following = gui.add_button("next row", icon=viser.Icon.CARET_RIGHT)
        speed_slider = gui.add_slider("speed", 0.05, 4.0, 0.05,
                                      min(max(float(speed), 0.05), 4.0))
        loop_start = gui.add_number("loop start [s]", float(times[0]), step=0.01)
        loop_end = gui.add_number("loop end [s]", float(times[-1]), step=0.01)
        follow = gui.add_checkbox("pelvis-frame camera", False)

    with gui.add_folder("Geometry (G3: collision shapes)", expand_by_default=False):
        scene.create_groups_gui()

    with gui.add_folder("joint"):
        joint_choice = gui.add_dropdown("joint", tuple(names),
                                        initial_value=state["joint"] if names else None)
        joint_readout = gui.add_html(_html(joint_lines(frames, names, state["joint"], 0)))

    with gui.add_folder("derived markers"):
        bounce_button = gui.add_button(
            bounce_button_label(frames, markers),
            disabled=markers.last_bounce is None)
        head_button = gui.add_button(
            head_button_label(frames, markers),
            disabled=markers.head_min is None)
        gui.add_html(_html([
            "derived: measured by this tool, not recorded fields.",
            f"bounce: rank_bounces gate, {BOUNCE_FALL_M * 100:.0f} cm fall and rise within "
            f"{BOUNCE_WINDOW_S:.1f} s each side, lateral ≤ {BOUNCE_LATERAL_MAX_M:.1f} m, "
            f"{BOUNCE_HEIGHT_MIN_M:+.2f}..{BOUNCE_HEIGHT_MAX_M:+.2f} m, "
            f"≤ {BOUNCE_DISTANCE_MAX_M:.1f} m from the plate centre, "
            f"{BOUNCE_SPACING_S * 1000:.0f} ms apart.",
            "head clearance: mj_geomDistance(string_bed, head_pitch_link cylinder) in the FK "
            "pose of the row; none of the model's contact exclusions apply.",
            "Both markers are computed on the tennis rows of this window only.",
        ]))

    gui.add_html(_html([
        "Replay only: no physics step runs. One cursor row drives the scene, the readout and "
        "the plot markers.",
        "Rows are not ticks: step by row, and read control_tick to see a skipped tick.",
        "The ball is the recorded observation in the pelvis frame; the age is shown, and a "
        "row without an observation is reported instead of drawn at zero.",
        "World pose uses a feet-anchored reconstruction, not a motion-capture pose.",
    ]), order=100)

    plots = (
        _Plot(gui, "ball and plate (derived)", times,
              [("ball·normal height h [m]", "#4e9cff", markers.height),
               ("ball–plate distance [m]", "#43c59e", markers.distance),
               ("plate–head clearance [m]", "#f2a541", markers.head_clearance)],
              [("derived bounce", "#ffd166", _rows_only(markers.bounce, markers.height)),
               ("derived plate–head min", "#ff7b7b",
                _rows_only((() if markers.head_min is None else (markers.head_min,)),
                           markers.head_clearance))],
              height=170),
        _Plot(gui, f"joint {state['joint']} angle [rad]", times,
              _joint_angle_channels(frames, names, state["joint"]), [], height=150),
        _Plot(gui, f"joint {state['joint']} effort [N·m]", times,
              _joint_effort_channels(frames, names, state["joint"]), [], height=150),
    )

    def show(index: int) -> None:
        frames.apply(index)
        scene.update_from_mjdata(frames.data)

    def follow_pelvis() -> None:
        origin = frames.data.xpos[pelvis_body]
        rotation = frames.data.xmat[pelvis_body].reshape(3, 3)
        for client in server.get_clients().values():
            try:
                with client.atomic():
                    client.camera.position = origin + rotation @ [-2.60, 1.15, 0.80]
                    client.camera.look_at = origin + rotation @ [0.10, 0.0, 0.15]
                    client.camera.up_direction = rotation[:, 2]
            except AssertionError:  # first camera message has not arrived yet
                continue

    def publish(state_index: int) -> None:
        readout.content = _html(readout_lines(frames, state_index, markers))
        joint_readout.content = _html(joint_lines(frames, names, state["joint"], state_index))
        scrub.value = state_index
        for plot in plots:
            plot.publish(state_index)

    @play.on_click
    def _(_) -> None:
        playing = player.toggle()
        play.label = "pause" if playing else "play"
        play.icon = viser.Icon.PLAYER_PAUSE if playing else viser.Icon.PLAYER_PLAY
        state["dirty"] = True

    @previous.on_click
    def _(_) -> None:
        player.pause()
        play.label, play.icon = "play", viser.Icon.PLAYER_PLAY
        player.step(-1)
        state["dirty"] = True

    @following.on_click
    def _(_) -> None:
        player.pause()
        play.label, play.icon = "play", viser.Icon.PLAYER_PLAY
        player.step(+1)
        state["dirty"] = True

    @speed_slider.on_update
    def _(_) -> None:
        player.speed = float(speed_slider.value)

    @scrub.on_update
    def _(event) -> None:
        if event.client_id is None:  # server-side cursor sync, not a drag
            return
        index = int(scrub.value)
        if index == player.index:
            return          # the slider echoing the cursor back is not a scrub
        player.set_cursor(index)
        play.label, play.icon = "play", viser.Icon.PLAYER_PLAY
        state["dirty"] = True

    @loop_start.on_update
    @loop_end.on_update
    def _(event) -> None:
        if event.client_id is not None:
            start, end = player.set_loop(loop_start.value, loop_end.value)
            loop_start.value, loop_end.value = float(times[start]), float(times[end])
            state["dirty"] = True

    @follow.on_update
    def _(_) -> None:
        if not follow.value:
            for client in server.get_clients().values():
                with client.atomic():
                    client.camera.position = video_eye()
                    client.camera.look_at = _VIDEO_LOOKAT
                    client.camera.up_direction = (0., 0., 1.)
        state["dirty"] = True

    @joint_choice.on_update
    def _(_) -> None:
        state["joint"] = joint_choice.value
        plots[1].set_channels(f"joint {state['joint']} angle [rad]",
                              _joint_angle_channels(frames, names, state["joint"]))
        plots[2].set_channels(f"joint {state['joint']} effort [N·m]",
                              _joint_effort_channels(frames, names, state["joint"]))
        joint_readout.content = _html(joint_lines(frames, names, state["joint"], player.index))
        state["dirty"] = True

    @bounce_button.on_click
    def _(_) -> None:
        if markers.last_bounce is not None:
            # A marker jump is a lookup, not a step: it ignores the loop range.
            player.set_cursor(markers.last_bounce)
            play.label, play.icon = "play", viser.Icon.PLAYER_PLAY
            state["dirty"] = True

    @head_button.on_click
    def _(_) -> None:
        if markers.head_min is not None:
            player.set_cursor(markers.head_min)
            play.label, play.icon = "play", viser.Icon.PLAYER_PLAY
            state["dirty"] = True

    @server.on_client_connect
    def _(client: viser.ClientHandle) -> None:
        state["dirty"] = True

    print(f"  viewer: http://localhost:{server.get_port()}  (Ctrl-C stops it; the cursor starts paused)",
          flush=True)

    try:
        while True:
            now = time.monotonic()
            index = player.tick(now)
            due = now - state["rendered"] >= RENDER_PERIOD_S
            if (index != state["shown"] or state["dirty"]) and (due or not player.playing):
                state["rendered"] = now
                state["dirty"] = False
                state["shown"] = index
                with server.atomic():
                    show(index)
                    publish(index)
                if follow.value:
                    follow_pelvis()
            time.sleep(0.002 if player.playing else 0.02)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


def _rows_only(rows: tuple[int, ...], values: np.ndarray) -> np.ndarray:
    """A series that is NaN everywhere except at the given rows."""
    out = np.full(values.size, np.nan)
    for row in rows:
        out[row] = values[row]
    return out


def _channel(frames, column: str, names: list[str], name: str) -> np.ndarray | None:
    channels = getattr(frames, "channels", {})
    if not channels or column not in channels or name not in names:
        return None
    return channels[column][:, names.index(name)]


def _joint_angle_channels(frames, names: list[str], name: str) -> list[tuple[str, str, np.ndarray]]:
    spec = (("pos", "pos [rad]", "#4e9cff"),
            ("tgt", "tgt [rad]", "#f2a541"),
            ("pub", "pub [rad]", "#43c59e"))
    return [(label, stroke, values) for column, label, stroke in spec
            if (values := _channel(frames, column, names, name)) is not None]


def _joint_effort_channels(frames, names: list[str], name: str) -> list[tuple[str, str, np.ndarray]]:
    spec = (("eff", "eff [N·m] device reported", "#4e9cff"),
            ("cmd_eff", "cmd_eff [N·m] calculated, unclipped", "#f2a541"))
    return [(label, stroke, values) for column, label, stroke in spec
            if (values := _channel(frames, column, names, name)) is not None]


def bounce_button_label(frames, markers: DerivedMarkers) -> str:
    if markers.last_bounce is None:
        return "derived · last bounce: unavailable in this window"
    row = markers.last_bounce
    return (f"derived · last bounce → row {row} "
            f"(control_tick {frames.control_tick[row]}, t {frames.t[row]:.2f} s)")


def head_button_label(frames, markers: DerivedMarkers) -> str:
    if markers.head_min is None:
        return "derived · plate–head minimum: unavailable in this window"
    row = markers.head_min
    return (f"derived · plate–head minimum → row {row} "
            f"(control_tick {frames.control_tick[row]}, {markers.head_min_m * 100:.2f} cm)")


# The free camera of `--video` (`replay_video`): lookat, distance, azimuth, elevation.  The
# viewer opens in the same place, so the operator recognises the view the renders show.
_VIDEO_LOOKAT = np.array([0.35, 0.0, 1.0])
_VIDEO_DISTANCE = 2.4
_VIDEO_AZIMUTH_DEG = 135.0
_VIDEO_ELEVATION_DEG = -12.0


def video_eye() -> np.ndarray:
    """Eye position of the `--video` free camera, in MuJoCo's lookat/distance/azimuth form."""
    azimuth = np.radians(_VIDEO_AZIMUTH_DEG)
    elevation = np.radians(_VIDEO_ELEVATION_DEG)
    return _VIDEO_LOOKAT - _VIDEO_DISTANCE * np.array([
        np.cos(elevation) * np.cos(azimuth),
        np.cos(elevation) * np.sin(azimuth),
        np.sin(elevation),
    ])
