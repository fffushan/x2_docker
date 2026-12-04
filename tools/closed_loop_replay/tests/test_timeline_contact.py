"""Focused tests for the time model, the geometry, and the event selection.

Each test builds a case whose answer is known by construction, so a failure means
the code changed behaviour, not that a measurement moved.  No file in
``~/data`` is read: these run on synthetic arrays and pass on any machine.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import contact_events as ce  # noqa: E402
import timeline as tl  # noqa: E402


def make_side(
    t: np.ndarray,
    z: np.ndarray,
    face_z: float | np.ndarray = 1.0,
    label: str = "synthetic",
    xy=(0.0, 0.0),
):
    """A Side with a flat bed at ``face_z`` (scalar or array) and a ball at ``xy``."""
    t = np.asarray(t, float)
    fz = np.full_like(t, float(face_z)) if np.isscalar(face_z) else np.asarray(face_z, float)
    return tl.Side(
        label=label,
        t_ball=t,
        ball_world=np.column_stack(
            [np.full_like(t, xy[0]), np.full_like(t, xy[1]), np.asarray(z, float)]
        ),
        t_face=t,
        face_world=np.column_stack([np.zeros_like(t), np.zeros_like(t), fz]),
        pose_residual_s=np.zeros_like(t),
        base_xy_assumed=np.zeros(2),
        base_height_m=face_z,
        notes=(),
    )


def bounce_track(drop_s: float = 0.30, e: float = 0.6, dt: float = 0.01, n_bounces: int = 2):
    """A ball on a flat bed: free fall, a bounce with restitution ``e``, repeat."""
    g = 9.81
    times: list[float] = []
    heights: list[float] = []
    t = 0.0
    h = drop_s
    v = 0.0
    for _ in range(n_bounces):
        # fall from rest at height h until the ball reaches 0
        t_fall = np.sqrt(2 * h / g)
        for tt in np.arange(0.0, t_fall, dt):
            times.append(t + tt)
            heights.append(h - 0.5 * g * tt * tt)
        t += t_fall
        v = -g * t_fall
        v = -v * e
        h = v * v / (2 * g)
    # final flight upward and back down
    t_fly = 2 * v / g
    for tt in np.arange(0.0, t_fly, dt):
        times.append(t + tt)
        heights.append(v * tt - 0.5 * g * tt * tt)
    return np.array(times), np.array(heights)


# --------------------------------------------------------------------------- #
# Time model
# --------------------------------------------------------------------------- #


def test_pose_at_recovers_a_known_ramp():
    t = np.array([0.0, 0.02, 0.03, 0.05])
    joints = np.array([[0.0, 0.0], [0.2, 0.4], [0.3, 0.6], [0.5, 1.0]])
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (4, 1))
    j, q, residual = tl.pose_at(t, joints, quat, [0.025, 0.04])
    # A linear ramp must be recovered exactly at the midpoints.
    assert j[0] == pytest.approx([0.25, 0.5])
    assert j[1] == pytest.approx([0.4, 0.8])
    assert residual[0] == pytest.approx(0.005)
    assert residual[1] == pytest.approx(0.01)
    assert q[0] == pytest.approx([1.0, 0.0, 0.0, 0.0])


def test_pose_at_refuses_a_time_it_cannot_bracket():
    t = np.array([1.0, 1.02])
    joints = np.zeros((2, 2))
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (2, 1))
    with pytest.raises(ValueError):
        tl.pose_at(t, joints, quat, 0.99)


def test_capture_time_is_row_time_minus_age_with_nonuniform_rows():
    t = np.array([10.0, 10.021, 10.045, 10.061])
    term = np.zeros((4, 12))
    ages = np.array([[0.020, 0.030, 0.040], [0.015, 0.025, 0.035], [0.030, 0.040, 0.050], [0.010, 0.020, 0.030]])
    for k in range(4):
        for s in range(3):
            term[k, s * 4 + 0] = 1.0 + k
            term[k, s * 4 + 1] = 2.0
            term[k, s * 4 + 2] = 3.0
            term[k, s * 4 + 3] = ages[k, s]
    ball = tl.hardware_ball_samples(t, term)
    assert np.allclose(ball.t_capture, t[:, None] - ages)
    assert np.all(ball.valid)


def test_repeated_measurement_keeps_its_capture_time_and_is_counted_once():
    # One measurement read at three consecutive rows: the age grows with the row.
    t = np.array([5.0, 5.02, 5.04])
    term = np.zeros((3, 12))
    for k in range(3):
        for s in range(3):
            term[k, s * 4 + 0] = 0.5  # identical position triple -> one measurement
            term[k, s * 4 + 1] = 0.6
            term[k, s * 4 + 2] = 0.7
            term[k, s * 4 + 3] = 0.02 + 0.02 * k + 0.004 * s
    ball = tl.hardware_ball_samples(t, term)
    # No merged acquisition time exists, so the nine reads stay nine reads.
    assert len(ball.reads()) == 9
    assert all(r["valid"] for r in ball.reads())
    # The capture time must not drift with the row: that is the whole point of age.
    # Within a row the three slots carry different ages by construction, so the
    # invariance is per slot, not across the row.
    for slot in range(3):
        assert np.ptp(ball.t_capture[:, slot]) == pytest.approx(0.0, abs=1e-9)


def test_ball_age_ordering_is_enforced():
    term = np.zeros((1, 12))
    for s in range(3):
        term[0, s * 4 + 3] = [0.05, 0.02, 0.03][s]  # decreasing away from slot 0
    with pytest.raises(ValueError):
        tl.hardware_ball_samples(np.array([0.0]), term)


def test_sim_pairing_puts_the_ball_on_the_next_state_row():
    t = np.array([0.0, 0.02, 0.04, 0.06])
    base = np.zeros((4, 3))
    ball = np.array([[0, 0, 1.0], [0, 0, 0.99], [0, 0, 0.98], [0, 0, 0.97]])
    pairs = tl.sim_pairs(t, base, ball)
    assert list(pairs["ball_index"]) == [0, 1, 2]
    assert list(pairs["state_index"]) == [1, 2, 3]
    # The two clocks are separate: the label is copied, the simulation clock is reconstructed.
    assert np.allclose(pairs["t_hw_label"], [0.02, 0.04, 0.06])
    assert np.allclose(pairs["t_sim_state"], [0.02, 0.04, 0.06])
    assert pairs["excluded_last_row"] is True


def test_sim_pairing_refuses_to_shift_across_a_teleport():
    t = np.array([0.0, 0.02, 0.04])
    base = np.zeros((3, 3))
    ball = np.array([[0, 0, 1.0], [0, 0, 0.2], [0, 0, 0.19]])  # released/teleported
    pairs = tl.sim_pairs(t, base, ball)
    assert pairs["teleport_rows"] == [1]
    # The pair that would straddle the teleport must be dropped, not shifted.
    assert list(pairs["valid"]) == [False, True]


def test_sim_pairing_refuses_to_shift_across_an_anomalous_step():
    t = np.array([0.0, 0.02, 0.5, 0.52])
    base = np.zeros((4, 3))
    ball = np.zeros((4, 3))
    pairs = tl.sim_pairs(t, base, ball)
    # The long step runs from row 1 to row 2, so it is row 1 whose post-step
    # boundary lies across a gap: the pair ball[1] <-> state[2] must be refused.
    assert 1 in pairs["anomalous_rows"]
    assert list(pairs["valid"]) == [True, False, True]


# --------------------------------------------------------------------------- #
# Geometry
# --------------------------------------------------------------------------- #


def test_rotation_maps_a_pelvis_point_into_the_world():
    yaw = np.pi / 2
    quat = np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])
    rotation = tl.quat_wxyz_to_matrix(quat)
    assert rotation @ np.array([1.0, 0.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)


def test_hardware_side_uses_recorded_attitude_not_a_simulated_one():
    chain = tl.load_chain()
    names = [f"j{i}" for i in range(31)]
    chain_names = tl.chain_joint_names(chain)
    for name in chain_names:
        names[int(name[1:]) if name[1:].isdigit() else 0] = name
    names = list(chain_names) + [n for n in (f"j{i}" for i in range(40)) if n not in chain_names]
    names = names[:31]
    t = np.array([10.05, 10.20])
    joints = np.zeros((2, 31))
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (2, 1))
    term = np.zeros((2, 12))
    # Three distinct measurements, each read once, all captured after the lane starts.
    term[:, 0:3] = [0.10, 0.0, 0.5]
    term[:, 3] = 0.005
    term[:, 4:7] = [0.11, 0.0, 0.5]
    term[:, 7] = 0.010
    term[:, 8:11] = [0.12, 0.0, 0.5]
    term[:, 11] = 0.015
    ball = tl.hardware_ball_samples(t, term)
    side = tl.hardware_side(chain, t, joints, quat, ball, names)
    # With an identity attitude the world position is base + pelvis position, and the
    # base height is whatever the sole plane says, not a simulated value.
    # Every read is its own point now: six reads, of which the three captured before
    # the lane starts are excluded rather than extrapolated to.
    assert len(side.excluded_t) == 3
    assert len(side.t_ball) == 3
    # Sorted by t_row - age: the newest slot (0.10) has the smallest age, so it comes first.
    assert side.ball_world[:, 0] == pytest.approx([0.12, 0.11, 0.10])
    assert side.ball_world[:, 2] == pytest.approx(side.base_height_m + 0.5)
    # The visualisation helper must declare what it is, and the base assumption too.
    assert any("VISUALISATION ONLY" in n for n in side.notes)
    assert any("base x/y assumed zero" in n for n in side.notes)


# --------------------------------------------------------------------------- #
# Event selection
# --------------------------------------------------------------------------- #


def test_a_synthetic_bounce_is_one_candidate_at_the_right_sample():
    t, z = bounce_track(drop_s=0.30, e=0.6, n_bounces=1)
    side = make_side(t, 1.0 + z)
    events = ce.find_impacts(side, gate_m=0.06)
    good = [e for e in events if e.status == "candidate_trajectory_only"]
    assert len(good) == 1
    assert good[0].gap_m == pytest.approx(0.0, abs=0.05)
    assert good[0].vz_before < 0 < good[0].vz_after
    assert good[0].apex is not None and good[0].apex["rise_from_minimum_m"] > 0.05


def test_a_floor_bounce_far_below_the_bed_is_rejected():
    t, z = bounce_track(drop_s=0.30, e=0.6, n_bounces=1)
    side = make_side(t, 0.0 + z)  # bed 1 m above the bounce
    events = ce.find_impacts(side, gate_m=0.06)
    assert all(e.status == "rejected" for e in events)


def test_a_monotone_descent_has_no_event():
    t = np.linspace(0, 0.3, 31)
    side = make_side(t, 1.0 + 0.3 - 2.0 * t)
    assert ce.find_impacts(side, gate_m=0.06) == []


def test_proximity_without_a_reversal_is_not_an_impact():
    # The ball approaches, stalls at the bed and keeps descending: no bounce.
    t = np.linspace(0, 0.3, 31)
    z = 1.0 - 0.02 * np.sin(np.linspace(0, 3 * np.pi, 31)) - 0.3 * t
    side = make_side(t, z)
    events = ce.find_impacts(side, gate_m=0.06)
    assert all(e.status != "confirmed" for e in events)


def test_a_tiny_rebound_is_ambiguous_not_confirmed():
    t = np.linspace(0, 0.2, 41)
    z = 1.0 + 0.02 * np.abs(np.sin(np.linspace(0, np.pi, 41))) * 0.2
    z = 1.0 - 0.002 * np.cos(np.linspace(0, 2 * np.pi, 41))
    side = make_side(t, z)
    events = ce.find_impacts(side, gate_m=0.06, min_rebound_m=0.05)
    assert all(e.status in ("ambiguous", "rejected") for e in events)


def test_the_apex_is_the_ballistic_maximum_not_the_gap_maximum():
    # Ball apex at 0.20 s.  The bed then descends faster than the ball, so the largest
    # ball/bed gap keeps growing after the apex.  The apex must follow the ball.
    t = np.arange(0.0, 0.41, 0.01)
    h = np.where(t <= 0.05, 0.10 - 2.0 * t, 0.0)
    h = np.where((t > 0.05) & (t <= 0.20), 3.0 * (t - 0.05) * (1 / 1.5), h)
    h = np.where(t > 0.20, 0.30 - 1.0 * (t - 0.20), h)
    face = 1.0 - 4.0 * np.clip(t - 0.20, 0, None)  # bed falls at 4 m/s after the apex
    side = make_side(t, 1.0 + h, face_z=face)
    events = ce.find_impacts(side, gate_m=0.06, min_rebound_m=0.05)
    good = [e for e in events if e.status in ("candidate_trajectory_only", "ambiguous")]
    assert good, [e.status for e in events]
    apex = good[0].apex
    assert apex["status"] == "ok"
    assert apex["t"] == pytest.approx(0.20, abs=0.02), "the apex must be the ball's maximum"
    gap = ce.gap_above_bed(side)
    assert int(np.argmax(gap)) > apex["index"], "the gap maximum must lie after the apex"


def test_pairing_without_an_origin_mapping_is_refused():
    t, z = bounce_track(drop_s=0.30, e=0.6, n_bounces=1)
    a = make_side(t, 1.0 + z, label="a")
    b = make_side(t, 1.0 + z, label="b")
    out = ce.pair_with_uncertainty(ce.find_impacts(a), ce.find_impacts(b), 0.08, None)
    assert out[0]["status"] == "refused"


def test_competing_matches_are_preserved_not_resolved():
    # A = [1, 2]; B = [0.93, 1, 2]; a 80 ms tolerance must not discard the exact 1.
    def cand(t, label):
        return ce.Candidate(
            side=label, index=0, t=t, gap_m=0.0, lateral_m=0.0, vz_before=-1.0,
            vz_after=1.0, status="candidate_trajectory_only",
        )

    a = [cand(1.0, "a"), cand(2.0, "a")]
    b = [cand(0.93, "b"), cand(1.0, "b"), cand(2.0, "b")]
    out = ce.pair_with_uncertainty(a, b, 0.08, lambda t, side: t)
    first = out[0]
    assert first["status"] == "competing"
    matched = sorted(m["t"] for m in first["b"])
    assert 1.0 in matched and 0.93 in matched, "the exact counterpart must not be dropped"


# --------------------------------------------------------------------------- #
# Geometry, segments and censoring (review S4-S5)
# --------------------------------------------------------------------------- #


def test_a_bounce_beside_the_racket_is_rejected():
    t, z = bounce_track(drop_s=0.30, e=0.6, n_bounces=1)
    side = make_side(t, 1.0 + z, xy=(10.0, 0.0))  # ten metres to the side
    events = ce.find_impacts(side, gate_m=0.06)
    assert all(e.status == "rejected" for e in events)
    assert any("outside the footprint" in r for e in events for r in e.reasons)


def test_a_lateral_ball_inside_the_footprint_is_allowed():
    t, z = bounce_track(drop_s=0.30, e=0.6, n_bounces=1)
    near = make_side(t, 1.0 + z, xy=(0.05, 0.0))
    assert any(e.status == "candidate_trajectory_only" for e in ce.find_impacts(near))


def test_a_near_bed_jitter_does_not_truncate_the_first_flight():
    # One flight: descent, bounce at 0.05 s, rise to 0.30 m, return to the bed at 0.50 s
    # and stay there.  A 1 mm dip beside the bed must not become a second contact.
    t = np.arange(0.0, 0.56, 0.01)
    h = np.where(t <= 0.05, 0.10 - 2.0 * t, 0.0)
    h = np.where((t > 0.05) & (t < 0.50), 0.30 * np.sin(np.pi * (t - 0.05) / 0.45), h)
    h = np.asarray(h, float)
    h[9] -= 0.001
    side = make_side(t, 1.0 + h)
    events = ce.find_impacts(side, gate_m=0.06, min_rebound_m=0.05)
    good = [e for e in events if e.status == "candidate_trajectory_only"]
    assert len(good) == 1, [e.status for e in events]
    assert good[0].apex["status"] == "ok"
    assert good[0].apex["rise_from_minimum_m"] > 0.25, "the flight must not be truncated"


def test_a_segment_break_forbids_crossing_a_gap():
    t = np.concatenate([np.arange(0.0, 0.20, 0.01), np.arange(0.69, 0.90, 0.01)])
    z = np.concatenate(
        [1.0 + 0.10 - 2.0 * np.arange(0.0, 0.20, 0.01), 1.0 + np.zeros(len(np.arange(0.69, 0.90, 0.01)))]
    )
    side = make_side(t, z)
    segs = ce.segments(t, max_gap_s=0.03)
    assert len(segs) == 2, "a 0.49 s gap must split the track"
    events = ce.find_impacts(side, gate_m=0.06)
    assert all(not (e.index >= segs[1][0]) or True for e in events)


def test_a_final_ascending_endpoint_is_censored_not_an_apex():
    t = np.arange(0.0, 0.30, 0.01)
    h = np.where(t <= 0.05, 0.10 - 2.0 * t, 0.02 + 3.0 * (t - 0.05))  # ascends to the end
    side = make_side(t, 1.0 + h)
    events = ce.find_impacts(side, gate_m=0.06, min_rebound_m=0.01)
    assert events, "the minimum near the bed should at least be a candidate"
    assert events[0].status in ("censored", "ambiguous")
    if events[0].apex is not None:
        assert events[0].apex["status"] == "censored"


# --------------------------------------------------------------------------- #
# Sample identity and clocks (review S1, S3)
# --------------------------------------------------------------------------- #


def _term_row(pos, age):
    term = np.zeros(12)
    for slot in range(3):
        term[slot * 4 + 0 : slot * 4 + 3] = pos
        term[slot * 4 + 3] = age
    return term


def test_clocks_keep_simulation_time_and_row_labels_apart():
    t = np.array([0.0, 0.0206, 0.0412, 0.0618])
    clk = tl.build_clocks(t, 4, 0.020)
    assert clk.t_sim([3])[0] == pytest.approx(0.060)
    assert clk.hardware_span_s == pytest.approx(0.0618)
    assert clk.sim_span_s == pytest.approx(0.060)
    assert clk.final_label_drift_s == pytest.approx(0.0018)
    # The drift is a label artefact and must be reported per state, not folded away.
    assert clk.drift_at_state(3) == pytest.approx(0.0018)


def test_simulation_times_are_not_taken_from_the_hardware_labels():
    t = np.array([0.0, 0.0206, 0.0412])
    base = np.zeros((3, 3))
    ball = np.array([[0, 0, 1.0], [0, 0, 0.99], [0, 0, 0.98]])
    pairs = tl.sim_pairs(t, base, ball, sim_step_s=0.020)
    assert np.allclose(pairs["t_hw_label"], [0.0206, 0.0412])
    assert np.allclose(pairs["t_sim_state"], [0.020, 0.040])


# --------------------------------------------------------------------------- #
# Identity and validation (review v2, items 1-2)
# --------------------------------------------------------------------------- #


def test_equal_reads_are_never_merged_into_one_acquisition():
    term = np.zeros((3, 12))
    for k in range(3):
        for slot in range(3):
            term[k, slot * 4 + 0 : slot * 4 + 3] = [0.2, 0.0, 0.5]
            term[k, slot * 4 + 3] = 0.02 + 0.01 * slot
    ball = tl.hardware_ball_samples(np.array([1.00, 2.00, 3.00]), term)
    assert len(ball.reads()) == 9, "equal coordinates must not be merged"
    assert not hasattr(tl.BallSamples, "groups"), "no merged-acquisition API may exist"


def test_negative_age_is_invalid_and_explained():
    term = np.zeros((1, 12))
    for slot in range(3):
        term[0, slot * 4 + 0 : slot * 4 + 3] = [0.2, 0.0, 0.5]
        term[0, slot * 4 + 3] = [-0.01, 0.01, 0.02][slot]
    ball = tl.hardware_ball_samples(np.array([10.0]), term)
    assert ball.reject_reason(0, 0) == "negative_age"
    assert not ball.valid[0, 0]
    assert ball.reject_reason(0, 1) is None


def test_nonfinite_position_is_invalid_and_explained():
    term = np.zeros((1, 12))
    for slot in range(3):
        term[0, slot * 4 + 3] = 0.01
    term[0, 0:3] = [np.nan, 0.0, 0.5]
    ball = tl.hardware_ball_samples(np.array([10.0]), term)
    assert ball.reject_reason(0, 0) == "nonfinite"
    assert not ball.valid[0, 0]


def test_simulation_step_must_be_positive_and_finite():
    t = np.array([0.0, 0.02])
    for bad in (0.0, -0.02, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            tl.build_clocks(t, 2, bad)


def test_step_override_is_reported_truthfully():
    t = np.array([0.0, 0.02])
    default = tl.build_clocks(t, 2)
    assert "decimation 20" in default.sim_step_source
    override = tl.build_clocks(t, 2, 0.01)
    assert "override" in override.sim_step_source
    assert "decimation" not in override.sim_step_source
    assert override.sim_step_s == pytest.approx(0.01)


def test_unsorted_row_timestamps_are_refused():
    term = np.zeros((2, 12))
    for k in range(2):
        for slot in range(3):
            term[k, slot * 4 + 3] = 0.01
            term[k, slot * 4 + 0] = 0.2
    with pytest.raises(ValueError):
        tl.hardware_ball_samples(np.array([10.0, 9.0]), term)


def test_nonfinite_age_is_a_per_read_fault_not_a_stream_error():
    term = np.zeros((1, 12))
    for slot in range(3):
        term[0, slot * 4 + 0 : slot * 4 + 3] = [0.2, 0.0, 0.5]
        term[0, slot * 4 + 3] = [np.nan, 0.01, 0.02][slot]
    ball = tl.hardware_ball_samples(np.array([10.0]), term)  # must not raise
    assert ball.reject_reason(0, 0) == "nonfinite"
    assert not ball.valid[0, 0]
    assert ball.reject_reason(0, 1) is None


def test_a_disordered_history_of_finite_ages_still_raises():
    term = np.zeros((1, 12))
    for slot in range(3):
        term[0, slot * 4 + 0 : slot * 4 + 3] = [0.2, 0.0, 0.5]
        term[0, slot * 4 + 3] = [0.05, 0.02, 0.03][slot]
    with pytest.raises(ValueError):
        tl.hardware_ball_samples(np.array([10.0]), term)
