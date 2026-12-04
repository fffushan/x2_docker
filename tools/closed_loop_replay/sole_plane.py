#!/usr/bin/env python3
"""Pelvis height above the sole plane, from the model's own kinematics.

The heights in the record files that carry ``robot_wx/wy/wz`` (the mocap pelvis world position)
are the recorded ones; this module is the fallback for a row whose pelvis track is absent or not
finite, and the reference that ``run_replay.py`` differences the recorded height against.  The
feet are the datum: with the recorded joint angles, forward kinematics over the body chain puts
each ankle-roll body in the pelvis frame, and the sole plane of that body is the plane its 12
foot spheres bottom out on.  Rotating those two points into the world with the recorded pelvis
attitude and putting the lowest of them at z = 0 gives the pelvis height the robot was standing
at.

The chain comes from ``tools/racket_chain.json``, which
``tools/racket_model_chain.py`` bakes out of the vendor model and
``tools/racket_orientation.py`` already walks for the racket geometry.  It is the
same chain, not a second copy of the kinematics.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_TOOLS = Path(__file__).resolve().parent.parent
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))

from racket_orientation import Chain, quat_wxyz_to_matrix  # noqa: E402

CHAIN_PATH = _TOOLS / "racket_chain.json"


def chain_joint_names(chain: Chain) -> tuple[str, ...]:
    return tuple(rec["joint"]["name"] for rec in chain.bodies if rec["joint"])


def sole_points_in_pelvis(chain: Chain, joint_pos: np.ndarray) -> np.ndarray:
    """The two sole contact points, in the pelvis frame, one per foot."""
    values = {
        name: float(value) for name, value in zip(chain_joint_names(chain), joint_pos)
    }
    poses = chain.fk(values)
    points = []
    for name, local in chain.feet.items():
        position, rotation = poses[chain.index[name]]
        points.append(position + rotation @ np.asarray(local["centre_local"], float))
    return np.array(points)


def base_height(
    joint_pos: np.ndarray,
    quat_wxyz: np.ndarray,
    chain: Chain | None = None,
) -> float:
    """Pelvis height that puts the lowest sole contact point on z = 0."""
    chain = chain or Chain(str(CHAIN_PATH))
    soles = sole_points_in_pelvis(chain, joint_pos)
    rotation = quat_wxyz_to_matrix(quat_wxyz)
    return float(-(soles @ rotation.T)[:, 2].min())


def chain_summary(chain: Chain | None = None) -> dict:
    chain = chain or Chain(str(CHAIN_PATH))
    return {
        "chain_path": str(CHAIN_PATH),
        "bodies": len(chain.bodies),
        "hinge_joints": len(chain_joint_names(chain)),
        "feet": sorted(chain.feet),
    }
