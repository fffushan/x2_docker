#!/usr/bin/env python3
"""The 112-wide actor input, term by term, and its reconstruction from recorded state.

Layout, in this order and with no padding between terms (the training task's actor
group is ``concatenate_terms=True`` and every term has scale 1.0, so the vector is
the plain concatenation):

===============  ======  =====  ==================================================
term             offset  width  what it is
===============  ======  =====  ==================================================
base_ang_vel     0       3      pelvis IMU gyro, rad/s, body frame
projected_gravity 3      3      R_pelvis^T (0,0,-1), unit
joint_pos        6       31     measured joint angle - default_joint_pos, rad
joint_vel        37      31     measured joint velocity, rad/s
actions          68      29     the previous raw action, as returned by the policy
command          97      3      twist command, (0,0,0) throughout this lane
ball_hist_pelvis 100     12     three pelvis-frame ball samples, each x,y,z,age
===============  ======  =====  ==================================================

Both sides of the seam agree on that layout:

* training: ``mjlab.tasks.velocity.config.agibot_x2.env_cfgs`` deletes
  ``base_lin_vel`` and appends the actor's ball term last, and
  ``env_cfg.py`` attaches ``ball_hist_pelvis`` (``ball_history_frame="pelvis"``), so
  the actor group is exactly these seven terms in this order.  The 29-wide action
  term is the ``-29DOF`` action space, not a truncated 31: the two head joints are
  not commanded.
* deployment: ``policy_adapter.cc:VelocityObservationWidth`` accepts only
  ``{base_ang_vel, projected_gravity, joint_pos, joint_vel, actions, command}``
  with one ball term appended LAST, and ``velocity_adapter.cc:BuildObservation``
  writes each term at the offsets above; the run's own manifest records the same
  seven offsets and widths.

The ball term is never rebuilt here.  It is copied verbatim out of the recorded
observation, including the zero-filled slots at the start of the lane, so nothing
about the ball is re-simulated or interpolated.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

JOINT_COUNT = 31
ACTION_COUNT = 29
LANE_WIDTH = 112


@dataclass(frozen=True)
class TermSpan:
    name: str
    start: int
    stop: int

    @property
    def width(self) -> int:
        return self.stop - self.start


TERMS: tuple[TermSpan, ...] = (
    TermSpan("base_ang_vel", 0, 3),
    TermSpan("projected_gravity", 3, 6),
    TermSpan("joint_pos", 6, 37),
    TermSpan("joint_vel", 37, 68),
    TermSpan("actions", 68, 97),
    TermSpan("command", 97, 100),
    TermSpan("ball_hist_pelvis", 100, 112),
)
BY_NAME = {term.name: term for term in TERMS}
PROPRIOCEPTION_WIDTH = BY_NAME["ball_hist_pelvis"].start  # 100
assert sum(term.width for term in TERMS) == LANE_WIDTH


def projected_gravity_from_quat(
    quat_wxyz: np.ndarray, gravity_world=(0.0, 0.0, -1.0)
) -> np.ndarray:
    """``R^T g`` per row: the body-frame gravity direction, unit for a unit ``g``.

    Same expression the deploy runtime uses (``ProjectedGravity``) and, with the
    sign flipped back, the same one the actor term uses: the term negates the
    ``imu_upvector`` sensor, which measures ``R^T (0, 0, +1)``.

    ``gravity_world`` is the direction of gravity in the simulator's world frame.  The default is
    the shipped ``(0, 0, -1)``, for which ``R^T g`` is minus the third row of ``R``; the mocap
    replay passes the capture world's own vertical instead, so that the actor's gravity term and
    the gravity the physics integrates are the same vector.
    """
    w, x, y, z = quat_wxyz.T
    rows = (
        np.stack(
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            axis=-1,
        ),
        np.stack(
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            axis=-1,
        ),
        np.stack(
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
            axis=-1,
        ),
    )
    gravity = np.asarray(gravity_world, dtype=np.float64)
    out = gravity[0] * rows[0] + gravity[1] * rows[1] + gravity[2] * rows[2]
    return out


def build_proprioception(
    ang_vel: np.ndarray,
    quat_wxyz: np.ndarray,
    joint_pos: np.ndarray,
    joint_vel: np.ndarray,
    previous_action: np.ndarray,
    command: np.ndarray,
    default_joint_pos: np.ndarray,
    gravity_world=(0.0, 0.0, -1.0),
) -> np.ndarray:
    """Assemble the 100 non-ball values, one row per frame.

    ``joint_pos`` is the measured angle and ``default_joint_pos`` is subtracted
    here, because the actor term is ``joint_pos_rel``: the policy never sees an
    absolute angle.  ``previous_action`` is the raw action the policy returned on
    the frame before, which is what ``mdp.last_action`` returns from the action
    term's ``raw_action`` buffer.  ``gravity_world`` is passed through to the
    projected-gravity term so a replay can keep it equal to the gravity the
    physics integrates.
    """
    n = len(ang_vel)
    out = np.zeros((n, PROPRIOCEPTION_WIDTH), dtype=np.float64)
    out[:, BY_NAME["base_ang_vel"].start : BY_NAME["base_ang_vel"].stop] = ang_vel
    out[:, BY_NAME["projected_gravity"].start : BY_NAME["projected_gravity"].stop] = (
        projected_gravity_from_quat(quat_wxyz, gravity_world)
    )
    out[:, BY_NAME["joint_pos"].start : BY_NAME["joint_pos"].stop] = (
        joint_pos - default_joint_pos
    )
    out[:, BY_NAME["joint_vel"].start : BY_NAME["joint_vel"].stop] = joint_vel
    out[:, BY_NAME["actions"].start : BY_NAME["actions"].stop] = previous_action
    out[:, BY_NAME["command"].start : BY_NAME["command"].stop] = command
    return out


def splice_ball_term(proprioception: np.ndarray, ball_term: np.ndarray) -> np.ndarray:
    """Append the recorded ball history verbatim to the 100 rebuilt values."""
    ball = BY_NAME["ball_hist_pelvis"]
    out = np.zeros((len(proprioception), LANE_WIDTH), dtype=np.float64)
    out[:, :PROPRIOCEPTION_WIDTH] = proprioception
    out[:, ball.start : ball.stop] = ball_term
    return out


def previous_action_from_rows(act: np.ndarray) -> np.ndarray:
    """The action term of each row: the *previous* raw action.

    The recorder stores, on each row, the raw action that row's observation
    produced, so row ``k``'s ``actions`` term is row ``k-1``'s action.  The first
    row of an engagement has seen no action yet, so the runner's zero-initialised
    previous-action buffer supplies zeros, which is what the recorded rows show.
    """
    out = np.zeros_like(act)
    out[1:] = act[:-1]
    return out


def group_errors(rebuilt: np.ndarray, logged: np.ndarray) -> dict[str, dict[str, float]]:
    """Per-term ``max``/``median`` absolute difference and exact-match fraction."""
    report: dict[str, dict[str, float]] = {}
    for term in TERMS:
        diff = np.abs(
            rebuilt[:, term.start : term.stop] - logged[:, term.start : term.stop]
        )
        report[term.name] = {
            "width": term.width,
            "max_abs_diff": float(diff.max()),
            "median_abs_diff": float(np.median(diff)),
            "p99_abs_diff": float(np.percentile(diff, 99)),
            "exact_fraction": float(np.mean(diff == 0.0)),
        }
    return report
