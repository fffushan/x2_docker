"""One timeline for a hardware run and its replay, and the geometry each side owns.

The point of this module is that a time is never assumed.  Every signal says what
clock it is on, how old it was when the row was written, and whether it belongs to
the pre-step or the post-step side of a control tick.  Geometry is then built from
each side's own data: the hardware racket from the recorded joints and the recorded
pelvis attitude, the simulated racket from the simulated state.

Time model
----------
Three clocks are kept apart and never merged into one array:

* **hardware row time** — ``t_mono``, the control row's monotonic stamp;
* **simulation elapsed time** — ``state_index * sim_step_s``, reconstructed from the
  replay's fixed step because no simulator clock is saved (``run_replay.py`` copies
  the row timestamps into the npz, so a shared label is not a shared clock);
* **row index** — the execution counter.

The two saved timestamp arrays are equal.  That proves a shared label only.  The
hardware lane spans 5.175184 s over 252 rows while the simulation advances
251 x 20 ms = 5.020000 s, so the labels diverge by 155.184 ms at the last row.  A
comparison across the two clocks is therefore **refused** unless a caller states the
shared-origin assumption explicitly, and any such result is labelled a diagnostic.

This is why ``sim_pairs`` returns ``t_hw_label`` and ``t_sim_state`` separately.

* Joints, effort, attitude: sampled ``sensor_age_us`` before the row (median 2 ms,
  max 3 ms on run ``20261111T115236Z``).
* Action: ``action_age_us`` before the row.
* Ball: three history slots, each ``(x, y, z, age)`` in the pelvis frame, newest
  first.  ``age`` is the controller's own capture-to-read latency, so the sample's
  capture time is ``t_mono - age``.  A slot that no newer message has replaced
  keeps its capture time and reports a larger age; that is how a stalled stream is
  represented and it is why a repeated position must not be counted as a new
  measurement.

The simulator's saved row mixes two instants.  ``sim_env.py`` appends
``joint_pos``/``base_pos``/``base_quat`` before ``env.step`` (lines 350-353) and
``ball_pos`` plus the contact flag after it (lines 381-384).  The state belongs to
``t_mono[k]``; the ball and the contact flag belong to the end of that step, which
is the next row's state time.  ``sim_pairs`` therefore reports the pairing instead
of assuming it, and it refuses to pair across a boundary where the ball was
teleported or the step length is anomalous.

What this module does not do: it does not interpolate a ball trajectory across a
contact, it does not estimate a contact velocity from a sampled perigee, and it
does not turn a propinquity into an impact.  Those are decisions in
``contact_events.py``.
"""
from __future__ import annotations

import importlib.util
from dataclasses import dataclass
from pathlib import Path

import numpy as np

_TOOLS = Path(__file__).resolve().parent.parent
CHAIN_PATH = _TOOLS / "racket_chain.json"
_RACKET_MODULE = _TOOLS / "racket_orientation.py"

BALL_OFFSET = 100
"""First ball value in the 112-wide tennis observation."""

BALL_SLOTS = 3
BALL_STRIDE = 4
"""Each slot is ``x, y, z, age``; the ages are non-decreasing with the slot index."""

BED_POINT = np.array([0.515, 0.0, 0.0015])
"""Bed centre in the racket body frame, as ``racket_chain.json`` defines it."""

DEFAULT_SIM_STEP_S = 0.020
"""Replay step: ``decimation`` 20 x model timestep 1 ms.

The artefacts do not store the step.  This value is the task configuration's, and
``Clocks`` records that provenance rather than presenting it as a saved quantity.
"""

STEP_ANOMALY_FACTOR = 3.0
"""A step longer than this many medians is a boundary, not a control tick."""

TELEPORT_M = 0.25
"""A ball jump this large between adjacent post-step samples is a reset or a release."""


@dataclass(frozen=True)
class Clocks:
    """The three clocks, kept apart on purpose."""

    sim_step_s: float
    sim_step_source: str
    n_rows: int
    n_states: int
    t_hw: np.ndarray  # (n_rows,) hardware row time, t_mono
    origin_assumed: bool = False

    def t_sim(self, state_index) -> np.ndarray:
        """Simulation elapsed time for a state index, from the fixed step alone."""
        idx = np.asarray(state_index, float)
        return idx * self.sim_step_s

    @property
    def hardware_span_s(self) -> float:
        return float(self.t_hw[-1] - self.t_hw[0]) if len(self.t_hw) > 1 else 0.0

    @property
    def sim_span_s(self) -> float:
        return float(max(self.n_states - 1, 0) * self.sim_step_s)

    @property
    def final_label_drift_s(self) -> float:
        return self.hardware_span_s - self.sim_span_s

    def drift_at_state(self, state_index) -> np.ndarray:
        """Label minus simulation time. A label artefact, not a physical offset."""
        idx = np.asarray(state_index, float)
        if len(self.t_hw) == 0:
            return idx * 0.0
        idx = np.clip(idx, 0, len(self.t_hw) - 1).astype(int)
        return (self.t_hw[idx] - self.t_hw[0]) - np.asarray(state_index, float) * self.sim_step_s


def build_clocks(
    t_mono: np.ndarray,
    n_states: int,
    sim_step_s: float | None = None,
) -> Clocks:
    """Clocks for one replay.  ``sim_step_s=None`` means the configured default."""
    if sim_step_s is None:
        step = DEFAULT_SIM_STEP_S
        source = "task configuration: decimation 20 x model timestep 0.001 s; not stored in the artefacts"
    else:
        step = float(sim_step_s)
        source = f"caller override ({step:.6f} s); not read from the artefacts"
    if not np.isfinite(step) or step <= 0.0:
        raise ValueError(f"simulation step must be positive and finite, got {step!r}")
    return Clocks(
        sim_step_s=step,
        sim_step_source=source,
        n_rows=len(t_mono),
        n_states=int(n_states),
        t_hw=np.asarray(t_mono, float),
    )


def _load_racket_module():
    spec = importlib.util.spec_from_file_location("racket_orientation", _RACKET_MODULE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_RO = _load_racket_module()
quat_wxyz_to_matrix = _RO.quat_wxyz_to_matrix


def load_chain():
    return _RO.Chain(str(CHAIN_PATH))


def chain_joint_names(chain) -> tuple[str, ...]:
    return tuple(rec["joint"]["name"] for rec in chain.bodies if rec["joint"])


# --------------------------------------------------------------------------- #
# Hardware ball samples
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class BallSamples:
    """The recorded ball history, resolved onto the control clock.

    ``t_capture[k, j]`` is **not** a capture time.  It is the arithmetic stand-in
    ``t_mono[k] - age[k, j]``: the age is measured when the observation is built, the
    row records the accepted result later, and the pose has no acquisition stamp.  The
    field keeps its historical name because it is a stored column, and every consumer
    labels it a stand-in.
    """

    t_capture: np.ndarray  # (n, 3) seconds
    pos_pelvis: np.ndarray  # (n, 3, 3) metres, pelvis frame
    age: np.ndarray  # (n, 3) seconds
    same_coordinate_as_previous_row: np.ndarray  # (n, 3) bool
    valid: np.ndarray  # (n, 3) bool
    row: np.ndarray  # (n,) source row index
    t_row: np.ndarray  # (n,) the reading row's own clock, seconds

    @property
    def n(self) -> int:
        return len(self.row)

    def reads(self) -> list[dict]:
        """Every raw slot read, with its own row, slot and clock domain.

        Nothing is merged here.  A reader can see every read that contributed to a
        grouped point, which is what the traceability contract asks for.
        """
        out: list[dict] = []
        for k in range(self.n):
            for j in range(BALL_SLOTS):
                out.append(
                    {
                        "row": int(self.row[k]),
                        "slot": j,
                        "t_row": float(self.t_row[k]),
                        "age": float(self.age[k, j]),
                        "t_row_minus_age": float(self.t_row[k] - self.age[k, j]),
                        "pos_pelvis": self.pos_pelvis[k, j].copy(),
                        "valid": bool(self.valid[k, j]),
                        "same_coordinate_as_previous_row": bool(
                            self.same_coordinate_as_previous_row[k, j]
                        ),
                        "reject": self.reject_reason(k, j),
                    }
                )
        return out

    def reject_reason(self, k: int, j: int) -> str | None:
        """Why a read is unusable, computed from the read itself, not from ``valid``.

        Deriving the reason from ``valid`` hid a negative age: the read was marked
        invalid, so the reason function returned ``None`` and nothing explained it.
        """
        if not np.all(np.isfinite(self.pos_pelvis[k, j])) or not np.isfinite(self.age[k, j]):
            return "nonfinite"
        if self.age[k, j] < 0.0:
            return "negative_age"
        if not np.any(self.pos_pelvis[k, j] != 0.0):
            return "no_sample"
        return None

def hardware_ball_samples(t_mono: np.ndarray, ball_term: np.ndarray) -> BallSamples:
    """Resolve the 12 recorded ball values into raw, timestamped pelvis-frame reads."""
    t_mono = np.asarray(t_mono, float)
    term = np.asarray(ball_term, float)
    n = len(t_mono)
    if term.shape != (n, BALL_SLOTS * BALL_STRIDE):
        raise ValueError(f"ball term must be (n, 12), got {term.shape}")

    slots = term.reshape(n, BALL_SLOTS, BALL_STRIDE)
    pos = slots[:, :, 0:3]
    age = slots[:, :, 3]
    t_capture = t_mono[:, None] - age

    finite = np.all(np.isfinite(slots), axis=2)
    nonneg = age >= 0.0
    present = np.any(pos != 0.0, axis=2)
    valid = finite & nonneg & present
    # The ordering check applies only where both ages are finite.  A NaN or infinite
    # age is a per-read fault ("nonfinite"), not a disordered history: raising here
    # would hide the individual fault behind a stream-level error.
    age_finite = np.isfinite(age)
    if n:
        pair01 = age_finite[:, 0] & age_finite[:, 1]
        if np.any(pair01 & (age[:, 0] > age[:, 1] + 1e-9)):
            raise ValueError("ball history ages increase away from the newest slot")
        pair12 = age_finite[:, 1] & age_finite[:, 2]
        if np.any(pair12 & (age[:, 1] > age[:, 2] + 1e-9)):
            raise ValueError("ball history ages are not ordered within the slots")
    if n and not np.all(np.isfinite(t_mono)):
        raise ValueError("row timestamps are not finite")
    if n > 1 and np.any(np.diff(t_mono) <= 0.0):
        raise ValueError("row timestamps are not strictly increasing")

    # Coordinate equality with the previous row only.  This is NOT evidence that the
    # same acquisition was reused: identity is unresolved without a sequence number.
    same_coord = np.zeros((n, BALL_SLOTS), bool)
    for k in range(1, n):
        previous = {
            tuple(np.round(pos[k - 1, j], 9)) for j in range(BALL_SLOTS) if valid[k - 1, j]
        }
        for j in range(BALL_SLOTS):
            if valid[k, j]:
                same_coord[k, j] = tuple(np.round(pos[k, j], 9)) in previous

    return BallSamples(
        t_capture=t_capture,
        pos_pelvis=pos,
        age=age,
        same_coordinate_as_previous_row=same_coord,
        valid=valid,
        row=np.arange(n),
        t_row=t_mono,
    )


# --------------------------------------------------------------------------- #
# Pose lookup on the control clock
# --------------------------------------------------------------------------- #


def _quat_slerp(q0: np.ndarray, q1: np.ndarray, w: float) -> np.ndarray:
    a = np.asarray(q0, float)
    b = np.asarray(q1, float)
    if float(a @ b) < 0.0:
        b = -b
    if w <= 0.0:
        out = a
    elif w >= 1.0:
        out = b
    else:
        out = (1.0 - w) * a + w * b
    return out / np.linalg.norm(out)


def pose_at(
    t_mono: np.ndarray,
    joint_pos: np.ndarray,
    quat_wxyz: np.ndarray,
    t_query,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Joint vector and pelvis attitude at ``t_query``, plus the bracket residual.

    Interpolating *state* between two 20 ms reads is legitimate: the joints are
    continuous and the error is second order.  The residual reported here is the
    distance in time to the nearer bracket, so a caller can say how far the pose had
    to move rather than implying it was measured at that instant.
    """
    t = np.asarray(t_mono, float)
    q = np.atleast_1d(np.asarray(t_query, float))
    joints = np.empty((len(q), joint_pos.shape[1]))
    quats = np.empty((len(q), 4))
    residual = np.empty(len(q))
    for i, tq in enumerate(q):
        if tq < t[0] or tq > t[-1]:
            raise ValueError(f"query {tq:.6f} outside [{t[0]:.6f}, {t[-1]:.6f}]")
        hi = int(np.searchsorted(t, tq, side="left"))
        hi = min(max(hi, 1), len(t) - 1)
        lo = hi - 1
        span = t[hi] - t[lo]
        w = 0.0 if span <= 0 else (tq - t[lo]) / span
        joints[i] = (1.0 - w) * joint_pos[lo] + w * joint_pos[hi]
        quats[i] = _quat_slerp(quat_wxyz[lo], quat_wxyz[hi], w)
        residual[i] = min(tq - t[lo], t[hi] - tq)
    if np.isscalar(t_query) or np.ndim(t_query) == 0:
        return joints[0], quats[0], float(residual[0])
    return joints, quats, residual


# --------------------------------------------------------------------------- #
# Geometry, one side at a time
# --------------------------------------------------------------------------- #


def face_pelvis(chain, joint_pos: np.ndarray, names: tuple[str, ...]) -> np.ndarray:
    """Bed centre in the pelvis frame, from that side's own joint angles."""
    values = {name: float(value) for name, value in zip(names, joint_pos)}
    position, rotation = chain.fk(values)[chain.index["tennis_racket"]]
    return position + rotation @ BED_POINT


def sole_plane_height(chain, joint_pos: np.ndarray, quat_wxyz: np.ndarray) -> float:
    """Pelvis height that puts the lowest sole contact point on z = 0."""
    values = {name: float(value) for name, value in zip(chain_joint_names(chain), joint_pos)}
    poses = chain.fk(values)
    points = [
        poses[chain.index[name]][0] + poses[chain.index[name]][1] @ np.asarray(local["centre_local"], float)
        for name, local in chain.feet.items()
    ]
    rotation = quat_wxyz_to_matrix(quat_wxyz)
    return float(-(np.array(points) @ rotation.T)[:, 2].min())


@dataclass(frozen=True)
class Side:
    """One side's reconstructed track: ball centre and racket bed centre, in world."""

    label: str
    t_ball: np.ndarray  # (n,) capture time of each ball sample
    ball_world: np.ndarray  # (n, 3)
    t_face: np.ndarray  # (m,) times at which the face is available
    face_world: np.ndarray  # (m, 3)
    pose_residual_s: np.ndarray  # (n,) how far the pose had to interpolate
    base_xy_assumed: np.ndarray  # (2,) the assumed base x, y
    base_height_m: float
    notes: tuple[str, ...]
    excluded_t: tuple[float, ...] = ()
    """Ball capture times dropped because no pose brackets them."""



def model_joint_order(chain, joint_names) -> list[int]:
    """Indices that put the record's 31 joints into the chain's own order.

    The chain touches a subset of the model's joints, and that subset is not the
    first N of the record's columns.  Indexing by name once, here, is what keeps a
    later ``zip(names, values)`` from pairing the wrong joint with a name.
    """
    index = {str(name): i for i, name in enumerate(joint_names)}
    missing = [n for n in chain_joint_names(chain) if n not in index]
    if missing:
        raise KeyError(f"the record has no joint named {missing[0]}")
    return [index[n] for n in chain_joint_names(chain)]


def hardware_side(
    chain,
    t_mono: np.ndarray,
    joint_pos: np.ndarray,
    quat_wxyz: np.ndarray,
    ball: BallSamples,
    joint_names,
) -> Side:
    """VISUALISATION ONLY.  Uses ``t_row - age`` as a stand-in for capture time.

    That stand-in is **not** a capture time: the age is taken when the observation is
    built, the row records the accepted result later, and the pose has no acquisition
    stamp at all.  This helper exists so a reader can see the signals; no number from
    it may be quoted as a measurement.  It is off unless ``--visualize-assumed-capture``
    is passed.
    """
    return _side_assumed_time(chain, t_mono, joint_pos, quat_wxyz, ball, joint_names)


def _side_assumed_time(
    chain,
    t_mono: np.ndarray,
    joint_pos: np.ndarray,
    quat_wxyz: np.ndarray,
    ball: BallSamples,
    joint_names,
) -> Side:
    """The robot's own track: recorded joints and recorded attitude, assumed base x/y.

    Nothing simulated enters here.  Three assumptions remain and are reported with
    the result: base x/y is taken as zero because no base position is logged; base
    height comes from the sole plane, not from a measurement; the racket pose is
    forward kinematics, so it is an estimate and not a tracked body.
    """
    names = chain_joint_names(chain)
    order = model_joint_order(chain, joint_names)
    joint_pos = np.asarray(joint_pos, float)[:, order]
    height = sole_plane_height(chain, joint_pos[0], quat_wxyz[0])
    base = np.array([0.0, 0.0, height])

    lo, hi = float(np.min(t_mono)), float(np.max(t_mono))
    # Every valid read is used as its own point.  There is no merged acquisition time:
    # identity is unresolved because the provider's sequence and capture stamp are not
    # recorded, and inventing a midpoint would be worse than carrying duplicates.
    samples = [r for r in ball.reads() if r["valid"]]
    excluded = tuple(
        r["t_row_minus_age"] for r in samples if r["t_row_minus_age"] < lo or r["t_row_minus_age"] > hi
    )
    samples = [r for r in samples if lo <= r["t_row_minus_age"] <= hi]
    if not samples:
        raise ValueError(
            "no grouped ball sample lies inside the pose track "
            f"[{lo:.3f}, {hi:.3f}] s; nothing can be reconstructed"
        )
    order = np.argsort([r["t_row_minus_age"] for r in samples])
    samples = [samples[i] for i in order]
    t_ball = np.array([r["t_row_minus_age"] for r in samples], float)
    pos_pelvis = np.array([r["pos_pelvis"] for r in samples], float)
    joints, quats, residual = pose_at(t_mono, joint_pos, quat_wxyz, t_ball)
    rotation = np.array([quat_wxyz_to_matrix(q) for q in quats])
    ball_world = base + np.einsum("nij,nj->ni", rotation, pos_pelvis)

    face_world = np.array(
        [base + quat_wxyz_to_matrix(q) @ face_pelvis(chain, j, names) for j, q in zip(joint_pos, quat_wxyz)]
    )

    return Side(
        label="hardware",
        t_ball=t_ball,
        ball_world=ball_world,
        t_face=np.asarray(t_mono, float),
        face_world=face_world,
        pose_residual_s=residual,
        base_xy_assumed=base[:2],
        base_height_m=height,
        excluded_t=excluded,
        notes=(
            "VISUALISATION ONLY: times are t_row - age, not capture times",
            "base x/y assumed zero: the record has no base position",
            "base height from the sole plane, not measured",
            "racket pose is forward kinematics, not a tracked body",
            "racket flex neither modelled nor measured",
        ),
    )


def sim_pairs(
    t_mono: np.ndarray,
    sim_base_pos: np.ndarray,
    sim_ball_pos: np.ndarray,
    sim_step_s: float = DEFAULT_SIM_STEP_S,
) -> dict:
    """Which state index belongs to which ball index, and where pairing is invalid.

    The saved simulator row holds the pre-step state and the post-step ball, so ball
    ``k`` is at the time of state ``k + 1``.  The mapping is returned rather than
    applied silently, and it is refused at boundaries: the last row has no successor,
    an anomalous step is a boundary, and a ball teleport is a reset or a release.
    """
    t = np.asarray(t_mono, float)
    n = len(t)
    step = np.diff(t)
    median = float(np.median(step)) if len(step) else 0.0
    anomalous = np.zeros(n, bool)
    if median > 0:
        anomalous[:-1] = step > STEP_ANOMALY_FACTOR * median
    ball = np.asarray(sim_ball_pos, float)
    jump = np.zeros(n, bool)
    if n > 1:
        jump[1:] = np.linalg.norm(np.diff(ball, axis=0), axis=1) > TELEPORT_M

    ball_index = np.arange(n - 1)
    state_index = ball_index + 1
    valid = ~(anomalous[ball_index] | jump[state_index])
    t_sim_state = state_index * float(sim_step_s)

    return {
        "ball_index": ball_index,
        "state_index": state_index,
        "t_hw_label": t[state_index],
        "t_sim_state": t_sim_state,
        "sim_step_s": float(sim_step_s),
        "valid": valid,
        "excluded_last_row": bool(n >= 1),
        "anomalous_rows": np.flatnonzero(anomalous).tolist(),
        "teleport_rows": np.flatnonzero(jump).tolist(),
        "median_step_s": median,
        "base_pos": np.asarray(sim_base_pos, float),
        "clock_note": (
            "t_hw_label is the copied hardware timestamp; t_sim_state is the "
            "reconstructed simulation clock. They are not the same physical time."
        ),
    }


def sim_side(chain, npz, pairs: dict) -> Side:
    """The simulator's own track, on the same clock as the hardware one."""
    names = [str(n) for n in npz["joint_names"]]
    index = {name: i for i, name in enumerate(names)}
    order = [index[name] for name in chain_joint_names(chain)]
    state = pairs["state_index"]
    base = pairs["base_pos"][state]
    quat = np.asarray(npz["sim_base_quat_wxyz"], float)[state]
    joints = np.asarray(npz["sim_joint_pos"], float)[state][:, order]
    ball = np.asarray(npz["sim_ball_pos"], float)[pairs["ball_index"]]

    face = np.array(
        [
            b + quat_wxyz_to_matrix(q) @ face_pelvis(chain, j, chain_joint_names(chain))
            for b, q, j in zip(base, quat, joints)
        ]
    )
    keep = pairs["valid"]
    return Side(
        label="simulation",
        t_ball=pairs["t_sim_state"][keep],
        ball_world=ball[keep],
        t_face=pairs["t_sim_state"][keep],
        face_world=face[keep],
        pose_residual_s=np.zeros(int(keep.sum())),
        base_xy_assumed=np.array([np.nan, np.nan]),
        base_height_m=float(np.mean(base[:, 2])) if len(base) else float("nan"),
        excluded_t=(),
        notes=(
            "times are simulation elapsed time (state index x fixed step), not row labels",
            "ball and contact flag are post-step; paired with the next state row",
            "state rows excluded: last row, anomalous step, ball teleport",
        ),
    )


# --------------------------------------------------------------------------- #
# Audit table
# --------------------------------------------------------------------------- #


def signal_table(lane) -> list[dict]:
    """One row per signal with its producer, its clock, and what it does not tell us.

    Every entry states the endpoint the timestamp measures.  Where an acquisition
    time is not recoverable, the entry says ``unknown`` instead of repeating a
    receipt age as if it were the acquisition age.
    """
    t = np.asarray(lane.t_mono, float)
    step = np.diff(t)
    slots = np.asarray(lane.ball_term, float).reshape(len(t), BALL_SLOTS, BALL_STRIDE)
    ages = slots[:, :, 3]
    action_age = np.asarray(lane.action_age_us, float) * 1e-6
    worst_age = np.asarray(lane.sensor_age_us, float) * 1e-6

    rows = [
        {
            "signal": "control row timestamp",
            "units": "s",
            "frame": "n/a",
            "producer": "RecordSample() entry (hardware_evidence.cc:56)",
            "clock": "controller monotonic, relative to start_mono_us_",
            "measures": "row write instant",
            "value_median": float(np.median(step)) if len(step) else None,
            "spread_or_max": float(np.max(step)) if len(step) else None,
            "acquisition_time": "this is the row instant, not an acquisition time",
            "provenance": "samples_*.csv t_mono",
        },
        {
            "signal": "joint position, velocity, effort",
            "units": "rad, rad/s, N m",
            "frame": "joint",
            "producer": "SensorBoard copy inside RecordSample (hardware_evidence.cc:75)",
            "clock": "controller monotonic",
            "measures": "the copied value, taken AFTER the row timestamp",
            "value_median": None,
            "spread_or_max": None,
            "acquisition_time": "unknown: the copy time is later than t_mono and is not logged",
            "provenance": "samples_*.csv pos/vel/eff, one SensorBoard snapshot",
        },
        {
            "signal": "pelvis attitude",
            "units": "quaternion wxyz",
            "frame": "world (IMU)",
            "producer": "same SensorBoard copy",
            "clock": "controller monotonic",
            "measures": "the copied attitude, after the row timestamp",
            "value_median": None,
            "spread_or_max": None,
            "acquisition_time": "unknown, and not bounded by the row period",
            "provenance": "samples_*.csv quat_w/x/y/z",
        },
        {
            "signal": "worst sensor age",
            "units": "s",
            "frame": "n/a",
            "producer": "SafetySupervisor::WorstSensorAgeUs at the call site (hardware_runtime.cc:1539)",
            "clock": "watchdog receipt clock, whole milliseconds",
            "measures": "the age of the STALEST armed gated sensor at that call",
            "value_median": float(np.median(worst_age)) if len(worst_age) else None,
            "spread_or_max": float(np.max(worst_age)) if len(worst_age) else None,
            "acquisition_time": "not a joint or IMU acquisition age; do not subtract it from a pose",
            "provenance": "samples_*.csv sensor_age_us",
        },
        {
            "signal": "action age",
            "units": "s",
            "frame": "policy output",
            "producer": "latest_inference_.created_us to the row write (hardware_evidence.cc:71)",
            "clock": "controller monotonic",
            "measures": "accepted result age at the row",
            "value_median": float(np.median(action_age)) if len(action_age) else None,
            "spread_or_max": float(np.max(action_age)) if len(action_age) else None,
            "acquisition_time": "result age, not the observation-build delay and not inference duration",
            "provenance": "samples_*.csv action_age_us",
        },
    ]
    for slot in range(BALL_SLOTS):
        rows.append(
            {
                "signal": f"ball slot {slot} (newest first)",
                "units": "m, m, m, s",
                "frame": "pelvis",
                "producer": "observation build; the row copies the accepted result later",
                "clock": "publisher ROS clock for the sample, read clock for the age",
                "measures": "age = read clock minus the sample's capture stamp",
                "value_median": float(np.median(ages[:, slot])),
                "spread_or_max": float(np.max(ages[:, slot])),
                "acquisition_time": (
                    "t_row - age is NOT the capture time: the age is taken at the build, "
                    "and the row records the accepted result later still"
                ),
                "provenance": "samples_*.csv obs100..111; capture_stamp_us exists in the provider and is not saved",
            }
        )
    rows.append(
        {
            "signal": "simulation state",
            "units": "rad",
            "frame": "joint",
            "producer": "captured before env.step (sim_env.py:350-353)",
            "clock": "simulation elapsed time, reconstructed as state_index x step",
            "measures": "pre-step state",
            "value_median": None,
            "spread_or_max": None,
            "acquisition_time": "no simulator clock is saved; the npz copies the hardware labels",
            "provenance": "trajectories.npz sim_joint_pos",
        }
    )
    rows.append(
        {
            "signal": "simulation ball and contact flag",
            "units": "m, bool",
            "frame": "world",
            "producer": "captured after env.step (sim_env.py:381-384)",
            "clock": "simulation elapsed time of the next state",
            "measures": "post-step ball",
            "value_median": None,
            "spread_or_max": None,
            "acquisition_time": "same clock as the state it is paired with, not the row label",
            "provenance": "trajectories.npz sim_ball_pos; ball_contact is not persisted",
        }
    )
    return rows
