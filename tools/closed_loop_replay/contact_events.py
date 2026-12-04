"""Per-side impact candidates, ballistic apexes, and honest statuses.

Three rules govern this module.

**Proximity is not an impact.**  A candidate needs, at one sample, all of: the ball
centre within ``gate_m`` of the bed plane, inside the bed footprint plus the ball
radius, a local minimum of the ball's own world height there, and a rise after it.
A ball passing 10 m to the side of the racket satisfies a height gate and is not a
contact.

**An apex is the ball's own highest point in one flight**, not the largest gap
between a falling ball and a rising racket.  A descending face moves the gap maximum
later than the ballistic apex, so the gap maximum is reported separately and never
called an apex.

**Nothing crosses a segment break.**  A missing sample, an invalid read or a long gap
ends a segment.  Differences, flight windows and pairing never span one.  A flight
that ends at a break is ``censored``, not ``confirmed``.

Statuses
--------
``candidate_trajectory_only``   passed every test above; no contact telemetry exists
``censored``                    a flight or apex is cut by a segment break or an endpoint
``ambiguous``                   competing minima, or a rise too small to separate
``rejected``                    a specific rule failed, with the reason

``confirmed`` is not produced.  Nothing in these artefacts observed a contact, and
absence of telemetry does not lower the bar for what the word means.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

BALL_RADIUS_M = 0.0327
"""Simulated ball radius; the mocap radius is 0.0335 m and is passed explicitly."""

BED_HALF_AXES_M = (0.157, 0.117)
"""Half of the 314 x 234 mm collision plate, in the bed plane."""

MIN_REBOUND_M = 0.010
MAX_FLIGHT_S = 0.80
MAX_GAP_S = 0.030
"""A segment break: longer than one control row, so no interpolation spans it."""


@dataclass
class Candidate:
    side: str
    index: int
    t: float
    gap_m: float
    lateral_m: float
    vz_before: float | None
    vz_after: float | None
    status: str
    reasons: list[str] = field(default_factory=list)
    apex: dict | None = None

    def as_dict(self) -> dict:
        return asdict(self)


def segments(t: np.ndarray, max_gap_s: float = MAX_GAP_S, valid: np.ndarray | None = None) -> list[tuple[int, int]]:
    """Contiguous index ranges that may be differenced together."""
    t = np.asarray(t, float)
    if len(t) == 0:
        return []
    bad = np.zeros(len(t) - 1, bool)
    if len(t) > 1:
        bad = np.diff(t) > max_gap_s
        if valid is not None:
            v = np.asarray(valid, bool)
            bad = bad | ~(v[:-1] & v[1:])
    out: list[tuple[int, int]] = []
    start = 0
    for i, broken in enumerate(bad):
        if broken:
            out.append((start, i + 1))
            start = i + 1
    out.append((start, len(t)))
    return [(a, b) for a, b in out if b - a >= 3]


def gap_above_bed(side) -> np.ndarray:
    """Ball centre minus the bed plane height, both at the ball's own samples."""
    t_face = np.asarray(side.t_face, float)
    face_z = np.asarray(side.face_world, float)[:, 2]
    t_ball = np.asarray(side.t_ball, float)
    if len(t_ball) and (t_ball[0] < t_face[0] - 1e-6 or t_ball[-1] > t_face[-1] + 1e-6):
        raise ValueError("a ball sample lies outside the bed track")
    return np.asarray(side.ball_world, float)[:, 2] - np.interp(t_ball, t_face, face_z)


def lateral_offset(side) -> np.ndarray:
    """Distance from the ball to the bed centre, measured in the horizontal plane.

    The bed was measured level to about 1 deg, so the horizontal projection differs
    from the in-plane distance by cos(1 deg).  A tilted bed would need the normal; the
    artefacts do not carry one, and this approximation is stated rather than hidden.
    """
    t_face = np.asarray(side.t_face, float)
    face = np.asarray(side.face_world, float)
    t_ball = np.asarray(side.t_ball, float)
    centre = np.column_stack(
        [np.interp(t_ball, t_face, face[:, 0]), np.interp(t_ball, t_face, face[:, 1])]
    )
    ball = np.asarray(side.ball_world, float)[:, :2]
    return np.linalg.norm(ball - centre, axis=1)


def inside_footprint(lateral: float, half_axes=BED_HALF_AXES_M, radius: float = BALL_RADIUS_M) -> bool:
    """Bed footprint grown by the ball radius, as a circle bound on the short axis.

    A conservative circle (short half-axis + radius) is used so a candidate cannot pass
    by being inside the ellipse only along its long axis.
    """
    return bool(lateral <= min(half_axes) + radius)


def ballistic_apex(side, start: int, stop: int) -> dict:
    """Highest ball world height in ``[start+1, stop)`` and whether it is interior."""
    z = np.asarray(side.ball_world, float)[:, 2]
    t = np.asarray(side.t_ball, float)
    if stop <= start + 2:
        return {"status": "unavailable", "reason": "fewer than two samples in the flight"}
    window = z[start + 1 : stop]
    best = int(np.argmax(window)) + start + 1
    interior = start + 1 < best < stop - 1
    return {
        "status": "ok" if interior else "censored",
        "index": best,
        "t": float(t[best]),
        "height_m": float(z[best]),
        "rise_from_minimum_m": float(z[best] - z[start]),
        "gap_at_apex_m": float(z[best] - np.interp(t[best], side.t_face, np.asarray(side.face_world)[:, 2])),
        "reason": None if interior else "the maximum lies on the flight boundary",
    }


def find_impacts(
    side,
    gate_m: float = 0.060,
    min_rebound_m: float = MIN_REBOUND_M,
    ball_radius_m: float = BALL_RADIUS_M,
    max_gap_s: float = MAX_GAP_S,
    contact_flags: np.ndarray | None = None,
) -> list[Candidate]:
    """Every sample that could be a contact, with its verdict and reasons."""
    t = np.asarray(side.t_ball, float)
    z = np.asarray(side.ball_world, float)[:, 2]
    gap = gap_above_bed(side)
    lateral = lateral_offset(side)
    segs = segments(t, max_gap_s)
    seg_of = np.full(len(t), -1)
    for si, (a, b) in enumerate(segs):
        seg_of[a:b] = si

    events: list[Candidate] = []
    for si, (a, b) in enumerate(segs):
        minima = [i for i in range(a + 1, b - 1) if z[i] <= z[i - 1] and z[i] < z[i + 1]]
        near = [i for i in minima if abs(gap[i]) < gate_m]
        for i in minima:
            later = [j for j in near if j > i]
            stop = later[0] if later else b
            stop = min(stop, int(np.searchsorted(t, t[i] + MAX_FLIGHT_S)) or b, b)

            dt_l, dt_r = t[i] - t[i - 1], t[i + 1] - t[i]
            before = (z[i] - z[i - 1]) / dt_l if dt_l > 0 else None
            after = (z[i + 1] - z[i]) / dt_r if dt_r > 0 else None
            crossed = before is not None and after is not None and before < 0.0 <= after
            close = abs(gap[i]) < gate_m
            footprint = inside_footprint(lateral[i], radius=ball_radius_m)
            apex = ballistic_apex(side, i, stop)
            rebounded = apex["status"] == "ok" and apex["rise_from_minimum_m"] >= min_rebound_m

            reasons: list[str] = []
            if not close:
                reasons.append(f"gap {gap[i]:+.3f} m is outside the +/-{gate_m:.3f} m gate")
            if not footprint:
                reasons.append(f"ball is {lateral[i]:.3f} m from the bed centre, outside the footprint")
            if not crossed:
                reasons.append(
                    "adjacent-sample vertical velocity does not cross negative to positive"
                )
            if apex["status"] != "ok":
                reasons.append(f"flight is {apex['status']}: {apex['reason']}")
            elif not rebounded:
                reasons.append(f"rise {apex['rise_from_minimum_m'] * 1e3:.1f} mm is below the {min_rebound_m * 1e3:.0f} mm bar")

            if close and footprint and crossed and rebounded:
                status = "candidate_trajectory_only"
            elif close and footprint and crossed and apex["status"] == "censored":
                status = "censored"
            elif close and footprint and crossed:
                status = "ambiguous"
            else:
                status = "rejected"

            # A present contact flag is recorded but never promoted: a once-per-step
            # flag can miss an impact shorter than a step, so it cannot certify one.
            if contact_flags is not None and i < len(contact_flags):
                reasons.append(
                    "contact flag present but not consumed: a per-step flag cannot certify a"
                    " short impact"
                    if bool(contact_flags[i])
                    else "no contact flag at this sample"
                )
            events.append(
                Candidate(
                    side=side.label,
                    index=i,
                    t=float(t[i]),
                    gap_m=float(gap[i]),
                    lateral_m=float(lateral[i]),
                    vz_before=before,
                    vz_after=after,
                    status=status,
                    reasons=reasons,
                    apex=apex if status != "rejected" else None,
                )
            )

    # Competing minima: two candidates within one flight window cannot both be contacts.
    for i, event in enumerate(events):
        rivals = [
            other
            for j, other in enumerate(events)
            if other is not event
            and abs(other.t - event.t) <= MAX_FLIGHT_S
            and other.status == "candidate_trajectory_only"
            and event.status == "candidate_trajectory_only"
        ]
        if rivals:
            event.status = "ambiguous"
            event.reasons.append(
                f"{len(rivals)} competing minimum(a) within {MAX_FLIGHT_S:.2f} s"
            )
    return events


def pair_with_uncertainty(
    a: list[Candidate],
    b: list[Candidate],
    tolerance_s: float,
    origin_mapping=None,
) -> list[dict]:
    """Every candidate match inside a stated tolerance, never a forced choice.

    ``tolerance_s`` must be the caller's uncertainty on the time mapping.  Without an
    origin mapping the two sides are on different clocks and no pair is formed.
    A candidate matched by more than one entry is returned as ``competing`` with all
    of them, so a downstream reader cannot mistake a choice for a fact.
    """
    if origin_mapping is None:
        return [
            {
                "status": "refused",
                "reason": "no origin mapping between the two clocks; nothing is paired",
            }
        ]
    usable_a = [x for x in a if x.status == "candidate_trajectory_only"]
    usable_b = [x for x in b if x.status == "candidate_trajectory_only"]
    out: list[dict] = []
    for event in usable_a:
        ta = origin_mapping(event.t, "a")
        matches = [o for o in usable_b if abs(origin_mapping(o.t, "b") - ta) <= tolerance_s]
        if not matches:
            out.append({"a": event.as_dict(), "status": "unpaired", "reason": "no candidate within tolerance"})
        elif len(matches) == 1:
            out.append(
                {
                    "a": event.as_dict(),
                    "b": matches[0].as_dict(),
                    "status": "unique",
                    "dt_s": abs(origin_mapping(matches[0].t, "b") - ta),
                }
            )
        else:
            out.append(
                {
                    "a": event.as_dict(),
                    "b": [m.as_dict() for m in matches],
                    "status": "competing",
                    "reason": f"{len(matches)} candidates inside {tolerance_s * 1e3:.0f} ms",
                }
            )
    return out
