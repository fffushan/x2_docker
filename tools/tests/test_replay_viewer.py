"""Checks for the interactive replay viewer: row-exact transport and the derived markers.

Run with mjlab's interpreter, which has mujoco, viser and mjviser::

    /home/agiuser/projects/mjlab/.venv/bin/python -m pytest tools/tests/test_replay_viewer.py

The run-specific tests read the reference run `20261120T064044Z` in `~/data/robot162_runs` and
skip when it is absent.  Their expected numbers are the operator's own measurements of that run:
10 contacts in the tennis lane, the last at `control_tick` 3007, and a plate-to-head clearance of
-2.1 cm four rows earlier at `control_tick` 3002.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import replay_viewer as viewer                                       # noqa: E402

REFERENCE_RUN = Path.home() / "data/robot162_runs/20261120T064044Z"
REFERENCE_CSV = REFERENCE_RUN / "samples_20261120T064044Z.csv"
needs_reference = pytest.mark.skipif(not REFERENCE_CSV.is_file(),
                                     reason="reference run 20261120T064044Z not present")


@pytest.fixture(scope="module")
def reference_frames():
    import replay_run

    return replay_run.Frames(REFERENCE_CSV, replay_run.DEFAULT_MODEL, state="rl",
                             start=29.95, end=35.41, channels=True)


# -- transport -------------------------------------------------------------------------------

def test_the_player_starts_paused_on_the_first_row():
    player = viewer.Player([0.0, 0.02, 0.041, 0.062])
    assert player.playing is False
    assert (player.index, player.time) == (0, 0.0)
    assert player.advance(1.0) == 0


def test_step_moves_exactly_one_retained_row():
    times = [0.0, 0.021, 0.041, 0.062, 0.082]
    player = viewer.Player(times)
    assert player.step(+1) == 1
    assert player.time == pytest.approx(times[1])
    assert player.step(+2) == 3
    assert player.step(-1) == 2
    # The range ends are hard stops: no row outside the window is reachable.
    assert player.step(+99) == 4
    assert player.step(-99) == 0


def test_playback_follows_the_record_clock_and_wraps_inside_the_loop():
    times = np.array([0.0, 0.02, 0.04, 0.06, 0.08, 0.10])
    player = viewer.Player(times)
    player.set_loop(times[1], times[4])
    assert (player.loop_start, player.loop_end) == (1, 4)
    player.set_cursor(1)
    player.play()
    assert player.advance(0.019) == 1         # 0.039 s of record: still the first loop row
    assert player.advance(0.001) == 2         # 0.040 s: the third row
    assert player.advance(0.040) == 4         # the loop end
    assert player.advance(0.001) == 1         # wrapped to the loop start, not the window start
    player.pause()
    assert player.advance(0.5) == 1           # paused: nothing moves


def test_speed_scales_the_playback_time():
    times = np.linspace(0.0, 1.0, 11)
    player = viewer.Player(times, speed=2.0)
    player.play()
    assert player.advance(0.16) == 3          # 0.32 s of record in 0.16 s of wall time


def test_manual_moves_stop_playback_and_can_inspect_outside_loop():
    times = np.linspace(0.0, 1.0, 11)
    player = viewer.Player(times)
    player.play()
    player.step(+1)
    assert player.playing is False
    assert player.set_loop(0.26, 0.79) == (3, 7)
    player.set_cursor(0)
    assert player.index == 0
    assert player.step(+1) == 1               # still one row, even outside the loop
    player.play()
    assert player.index == 3                  # playback starts inside the loop


# -- contact gate (rank_bounces.py definitions) ----------------------------------------------

def _contact_shaped_contact():
    """0.5 m/s V around one row: 15 cm of fall and rise within 0.3 s each side."""
    times = np.arange(0.0, 1.0, 0.02)
    k = 25
    height = np.abs(times - times[k]) * 0.5
    lateral = np.full(times.size, 0.05)
    distance = np.full(times.size, 0.08)
    return times, height, lateral, distance, np.ones(times.size, bool), k


def test_the_gate_accepts_one_contact():
    times, height, lateral, distance, valid, k = _contact_shaped_contact()
    assert viewer.bounce_rows(times, height, lateral, distance, valid) == (k,)


def test_the_gate_rejects_an_out_of_range_contact():
    times, height, lateral, distance, valid, k = _contact_shaped_contact()
    too_far = lateral.copy()
    too_far[k] = 0.6
    assert viewer.bounce_rows(times, height, too_far, distance, valid) == ()
    too_high = height.copy()
    too_high += 0.4
    assert viewer.bounce_rows(times, too_high, lateral, distance, valid) == ()
    out_of_reach = distance.copy()
    out_of_reach[k] = 0.31
    assert viewer.bounce_rows(times, height, lateral, out_of_reach, valid) == ()
    assert viewer.bounce_rows(times, height, lateral, distance, ~valid) == ()


def test_the_gate_rejects_a_contact_without_a_fall_and_rise():
    times, height, _, distance, valid, _ = _contact_shaped_contact()
    flat = np.zeros(times.size)
    assert viewer.bounce_rows(times, flat, np.zeros(times.size), distance, valid) == ()


def test_contacts_closer_than_150_ms_keep_only_the_first():
    times = np.arange(0.0, 1.0, 0.02)
    first, second = 20, 25                       # 0.10 s apart
    height = np.minimum(np.abs(times - times[first]), np.abs(times - times[second])) * 0.5
    lateral = np.zeros(times.size)
    distance = np.zeros(times.size)
    assert viewer.bounce_rows(times, height, lateral, distance, np.ones(times.size, bool)) == (first,)


# -- derived markers on the reference run ----------------------------------------------------

@needs_reference
def test_rows_are_retained_rows_and_a_skipped_tick_stays_a_gap(reference_frames):
    frames = reference_frames
    ticks = frames.control_tick
    row = ticks.index(2813)
    assert ticks[row + 1] == 2815            # the record jumps a tick here
    assert 2814 not in ticks                 # and no row reports it
    player = viewer.Player(frames.t)
    player.set_cursor(row)
    player.step(+1)
    assert ticks[player.index] == 2815       # one row forward, no invented 2814
    assert player.index == row + 1


@needs_reference
def test_derived_markers_reproduce_the_operator_measurements(reference_frames):
    frames = reference_frames
    markers = viewer.measure_markers(frames)

    assert markers.tennis_rows == 232
    assert len(markers.bounce) == 10
    assert frames.control_tick[markers.last_bounce] == 3007
    # Four rows back from the last contact, in the model's head collision geometry.
    assert markers.last_bounce - markers.head_min == 4
    assert frames.control_tick[markers.head_min] == 3002
    assert markers.head_min_m == pytest.approx(-0.0214, abs=5e-4)
    assert "control_tick 3002" in viewer.marker_summary(frames, markers)


@needs_reference
def test_stale_observation_is_not_a_bounce(reference_frames, monkeypatch):
    frames = reference_frames
    row = frames.control_tick.index(3007)
    age = frames.ball_age.copy()
    age[row] = 0.5  # the detector uses a strict upper bound
    monkeypatch.setattr(frames, "ball_age", age)
    assert row not in viewer.measure_markers(frames).bounce


@needs_reference
def test_the_readout_names_the_row_tick_lane_ball_and_markers(reference_frames):
    frames = reference_frames
    markers = viewer.measure_markers(frames)
    lines = viewer.readout_lines(frames, markers.head_min, markers)
    text = "\n".join(lines)
    assert f"csv data row {frames.playhead[markers.head_min]}" in text
    assert "control_tick 3002" in text
    assert "a+t tennis" in text and "identity tennis" in text
    assert "age" in text and "feet-anchored reconstruction" in text
    assert "derived · plate–head minimum" in text
    assert "ball in pelvis" in text


@needs_reference
def test_a_row_without_a_ball_observation_reports_it_instead_of_showing_zeros():
    import replay_run

    frames = replay_run.Frames(REFERENCE_CSV, replay_run.DEFAULT_MODEL, state="any",
                               start=0.0, end=3.0, channels=True)
    assert all(width != viewer.TENNIS_WIDTH for width in frames.width)
    lines = viewer.readout_lines(frames, 0)
    assert "no observation at this row" in "\n".join(lines)


def test_standing_raw_point_is_not_a_policy_observation(tmp_path):
    import csv
    import replay_run

    row = {f"pos{j}": 0 for j in range(31)}
    row.update(t_mono=1, t_wall=3, state=5, quat_w=1, quat_x=0, quat_y=0, quat_z=0,
               true_observation_width=102, obs100=0, obs101=0, obs102=0, obs103=0)
    sample = tmp_path / "samples_test.csv"
    with sample.open("w") as f:
        writer = csv.DictWriter(f, row)
        writer.writeheader()
        writer.writerow(row)
    points = tmp_path / "points.csv"
    points.write_text("stamp_ns,x,y,z\n3000000000,1,0,0\n")
    frames = replay_run.Frames(sample, replay_run.DEFAULT_MODEL, state="any", start=0, end=None,
                               raw_points=points, ball_always=True, channels=True)
    assert frames.ball_shown[0] and np.isnan(frames.ball_pelvis[0]).all()
    assert np.isnan(frames.channels["cmd_eff"]).all()  # optional in older recordings
    text = " ".join(viewer.readout_lines(frames, 0))
    assert "no observation" in text and "3D ball source: raw" in text


@needs_reference
def test_joint_channels_follow_the_manifest_order_and_the_fk_order(reference_frames):
    frames = reference_frames
    names = frames.joint_names
    order = viewer.manifest_joint_order(REFERENCE_CSV)
    assert order == names
    assert names == frames.joint_names
    assert len(names) == 31
    for column in ("pos", "tgt", "pub", "eff", "cmd_eff", "kp", "kd"):
        assert frames.channels[column].shape == (len(frames), 31)
    lines = viewer.joint_lines(frames, names, "right_elbow_joint", 0)
    assert lines[0].startswith("right_elbow_joint (index 25)")
    assert "tgt" in lines[1] and "pub" in lines[1] and "pos" in lines[1]
    assert "device reported" in lines[2] and "calculated, unclipped" in lines[2]
    assert "kp" in lines[3] and "kd" in lines[3]


# -- the viser/uplot API the viewer actually calls -------------------------------------------

@needs_reference
def test_the_plot_readout_and_marker_widgets_build_against_the_viser_api(reference_frames):
    """The plot builder is the only code that touches the uplot API; exercise it end to end."""
    import viser

    frames = reference_frames
    markers = viewer.measure_markers(frames)
    server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
    try:
        gui = server.gui
        plot = viewer._Plot(
            gui, "geometry", np.asarray(frames.t),
            [("h [m]", "#4e9cff", markers.height),
             ("plate–head [m]", "#f2a541", markers.head_clearance)],
            [("derived bounce", "#ffd166", viewer._rows_only(markers.bounce, markers.height))],
            height=120)
        for index in (0, frames.playhead.index(2465), len(frames) - 1):
            plot.publish(index)
        plot.set_channels("joint pos [rad]",
                          viewer._joint_angle_channels(frames, frames.joint_names,
                                                       "right_elbow_joint"))
        plot.publish(0)
        gui.add_button(viewer.bounce_button_label(frames, markers),
                       disabled=markers.last_bounce is None)
        gui.add_button(viewer.head_button_label(frames, markers),
                       disabled=markers.head_min is None)
        gui.add_html(viewer._html(viewer.readout_lines(frames, 0, markers)))
    finally:
        server.stop()

    assert "control_tick 3007" in viewer.bounce_button_label(frames, markers)
    assert "control_tick 3002" in viewer.head_button_label(frames, markers)


@needs_reference
def test_marker_buttons_are_unavailable_outside_the_tennis_lane():
    import replay_run

    frames = replay_run.Frames(REFERENCE_CSV, replay_run.DEFAULT_MODEL, state="any",
                               start=0.0, end=3.0, channels=True)
    markers = viewer.measure_markers(frames)
    assert markers.last_bounce is None and markers.head_min is None
    assert "unavailable" in viewer.bounce_button_label(frames, markers)
    assert "unavailable" in viewer.head_button_label(frames, markers)
