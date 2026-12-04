#!/usr/bin/env python3
"""Per-substep actuator work at one or more DOFs of a branch sweep, and its analysis.

What this module measures
-------------------------
At EVERY physics substep of a branch it records, for each requested DOF: the simulation
time, the position, velocity and control target one substep earlier, the same quantities
after the substep, ``qfrc_actuator`` at that DOF, the matching ``actuator_force``, and
``qfrc_constraint`` both in total and for the joint-limit rows alone.  The work rate is
``P = tau * qdot`` with ``tau = qfrc_actuator[dof]`` -- the post-clamp generalized actuator
force the physics integrated, not the position target, not the harness's requested PD torque,
and not any hardware log.  Positive ``tau`` with positive ``qdot`` is energy into the joint.

Why it wraps the sim step
-------------------------
``ManagerBasedRlEnv.step`` runs its decimation loop internally
(``mjlab/envs/manager_based_rl_env.py``: ``for _ in range(self.cfg.decimation):
... self.sim.step()``) and exposes no per-substep hook.  So the trace replaces
``env.sim.step`` with a wrapper for the duration of one branch.  The wrapper calls the
original bound method in the middle and writes nothing but its own buffer: no model field, no
data field and no control value is changed, so the trajectory is unchanged.  The
``--work-logging-check`` run reruns one branch with the trace off and on and compares the
right-knee velocity RMS.

Sampling and lag
----------------
``mj_step`` computes ``qfrc_actuator`` from the state at the START of the substep and then
integrates (semi-implicit Euler), so the tau recorded after a substep pairs with the ``qvel``
of that substep's start.  Both pairings are written out -- ``qvel`` (post-step, the plain
reading of the requirement) and ``qvel_pre`` (pre-step, the physically matched one) -- and the
analysis reports the first as primary and the second as a sensitivity.

Constraint decomposition
------------------------
``qfrc_constraint`` is the total constraint force: contacts, joint limits, equality and
friction loss together.  The joint-limit part is extracted from the EFC block: rows whose
``type`` is ``mjCNSTR_LIMIT_JOINT`` and whose ``id`` is the DOF's joint contribute
``J[row, dof] * force[row]``.  The compiled model stores a sparse Jacobian (``efc.J`` shaped
``(nworld, 1, nnz)`` with ``J_rowadr`` / ``J_rownnz`` / ``J_colind``), so the row's entry for
the DOF is taken from that row's own address range, and the trace refuses to run if a matching
row held other than one non-zero.
"""
from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

# The analysis window, the cycle rule and the saturation threshold are predeclared constants:
# they were fixed before any pilot branch ran, and no branch is described with other values.
WINDOW_S = (0.3, 1.0)
"""The work is integrated over this interval of every branch, in seconds from its seed."""

CYCLE_MIN_PERIOD_S = 0.06
"""Shortest interval between upward zero crossings of the DOF's qvel that counts as a cycle."""

CYCLE_MIN_EXCURSION_RAD = 0.01
"""Smallest peak-to-peak qpos excursion a complete cycle must show."""

SATURATION_THRESHOLD_NM = 119.9
"""A substep sits on the clamp when |tau| reaches this close to the compiled forcerange."""

SHARED_COLUMNS = ("t_s", "nefc")
COLUMNS_PER_DOF = (
    "ctrl",
    "qpos_pre",
    "qvel_pre",
    "qpos",
    "qvel",
    "tau_qfrc_actuator",
    "actuator_force",
    "qfrc_constraint_total",
    "qfrc_constraint_jointlimit",
)


@dataclass(frozen=True)
class WorkDof:
    """One requested DOF, resolved against the compiled model."""

    name: str
    joint_id: int
    joint_name_in_model: str
    qpos_adr: int
    dof_adr: int
    actuator_id: int
    kp: float
    kd: float
    forcerange: tuple[float, float]
    jnt_range: tuple[float, float]

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "joint_id": self.joint_id,
            "joint_name_in_model": self.joint_name_in_model,
            "qpos_adr": self.qpos_adr,
            "dof_adr": self.dof_adr,
            "actuator_id": self.actuator_id,
            "kp": self.kp,
            "kd": self.kd,
            "forcerange_nm": list(self.forcerange),
            "jnt_range_rad": list(self.jnt_range),
        }


def column_names(dofs: Sequence[WorkDof]) -> list[str]:
    names = list(SHARED_COLUMNS)
    for dof in dofs:
        names.extend(f"{column}_{dof.name}" for column in COLUMNS_PER_DOF)
    return names


def resolve_work_dofs(env, joint_names) -> tuple[WorkDof, ...]:
    """Map contract joint names to model joint / DOF / actuator addresses.

    ``env.scene['robot'].joint_names`` is the simulator's own joint order and the compiled
    ``mj_model`` names carry the entity prefix; ``sim_env.actuator_joint_order`` gives the
    actuator -> joint map for the position servos.  A joint that is not a hinge, or that no
    single position actuator drives, is refused rather than guessed.
    """
    import mujoco

    import sim_env

    model = env.sim.mj_model
    sim_joint_names = tuple(env.scene["robot"].joint_names)
    actuator_joints, _ = sim_env.actuator_joint_order(env)
    actuator_by_joint = {int(joint): actuator for actuator, joint in enumerate(actuator_joints)}

    resolved: list[WorkDof] = []
    for name in joint_names:
        if name not in sim_joint_names:
            raise SystemExit(
                f"--actuator-work-joints {name}: not one of the simulator's "
                f"{len(sim_joint_names)} joints"
            )
        entity_index = sim_joint_names.index(name)
        model_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"robot/{name}")
        if model_id < 0:
            model_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if model_id < 0:
            raise SystemExit(f"--actuator-work-joints {name}: no such joint in the compiled model")
        if model.jnt_type[model_id] != int(mujoco.mjtJoint.mjJNT_HINGE):
            raise SystemExit(
                f"--actuator-work-joints {name}: only hinge joints have one qpos and one DOF"
            )
        if entity_index not in actuator_by_joint:
            raise SystemExit(f"--actuator-work-joints {name}: no position actuator drives it")
        actuator = actuator_by_joint[entity_index]
        resolved.append(
            WorkDof(
                name=name,
                joint_id=int(model_id),
                joint_name_in_model=mujoco.mj_id2name(
                    model, mujoco.mjtObj.mjOBJ_JOINT, model_id
                ),
                qpos_adr=int(model.jnt_qposadr[model_id]),
                dof_adr=int(model.jnt_dofadr[model_id]),
                actuator_id=int(actuator),
                kp=float(-model.actuator_biasprm[actuator, 1]),
                kd=float(-model.actuator_biasprm[actuator, 2]),
                forcerange=(
                    float(model.actuator_forcerange[actuator, 0]),
                    float(model.actuator_forcerange[actuator, 1]),
                ),
                jnt_range=(
                    float(model.jnt_range[model_id, 0]),
                    float(model.jnt_range[model_id, 1]),
                ),
            )
        )
    return tuple(resolved)


def model_record(env, dofs: Sequence[WorkDof]) -> dict:
    """The one-time model facts the trace depends on, read from the compiled scene."""
    import mujoco

    return {
        "timestep_s": float(env.sim.mj_model.opt.timestep),
        "decimation": int(env.cfg.decimation),
        "control_tick_s": float(env.step_dt),
        "nq": int(env.sim.mj_model.nq),
        "nv": int(env.sim.mj_model.nv),
        "nu": int(env.sim.mj_model.nu),
        "njmax": int(env.sim.mj_model.njmax),
        "joint_limit_constraint_type": int(mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT),
        "constraint_jacobian_storage": (
            "sparse: efc.J (nworld, 1, nnz) with efc.J_rowadr / efc.J_rownnz / efc.J_colind"
            if int(env.sim.data.efc.J.shape[1]) == 1
            else "dense: efc.J (nworld, njmax_pad, nv_pad)"
        ),
        "gravity_m_s2": [float(value) for value in env.sim.mj_model.opt.gravity],
        "torque_semantics": (
            "tau = qfrc_actuator[dof]: the post-clamp generalized actuator force mj_step "
            "integrated at that DOF.  Not the position target, not the requested PD torque, "
            "not a logged hardware effort."
        ),
        "dofs": [dof.as_dict() for dof in dofs],
    }


class SubstepWorkTrace:
    """Record the requested DOFs once per physics substep while one branch runs.

    The samples live in a device buffer and are copied to the host once, when the branch ends,
    so the stepped loop does no host synchronisation of its own.  The wrapper only reads.
    """

    INITIAL_ROWS = 4096

    def __init__(self, env, dofs: Sequence[WorkDof]):
        import mujoco
        import torch

        self.env = env
        self.dofs = tuple(dofs)
        self._torch = torch
        self._device = env.device
        self._qpos = torch.as_tensor(
            [dof.qpos_adr for dof in self.dofs], dtype=torch.long, device=self._device
        )
        self._dof = torch.as_tensor(
            [dof.dof_adr for dof in self.dofs], dtype=torch.long, device=self._device
        )
        self._act = torch.as_tensor(
            [dof.actuator_id for dof in self.dofs], dtype=torch.long, device=self._device
        )
        self._joint_ids = [dof.joint_id for dof in self.dofs]
        self._dof_ids = [dof.dof_adr for dof in self.dofs]
        self._limit = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT)
        self._sparse = int(env.sim.data.efc.J.shape[1]) == 1
        self._ncols = len(SHARED_COLUMNS) + len(COLUMNS_PER_DOF) * len(self.dofs)
        self._buffer = self._allocate(self.INITIAL_ROWS)
        self._rows = 0
        self._nnz_max = torch.zeros((), dtype=torch.int32, device=self._device)
        self._limit_rows = torch.zeros((), dtype=torch.int32, device=self._device)
        self._original_step = None

    # Buffer handling.

    def _allocate(self, rows: int):
        return self._torch.zeros(
            (rows, self._ncols), dtype=self._torch.float32, device=self._device
        )

    def _ensure_row(self) -> int:
        if self._rows == self._buffer.shape[0]:
            grown = self._allocate(2 * self._buffer.shape[0])
            grown[: self._rows] = self._buffer[: self._rows]
            self._buffer = grown
        return self._rows

    def _columns(self, name: str) -> slice:
        index = COLUMNS_PER_DOF.index(name)
        offset = len(SHARED_COLUMNS) + index * len(self.dofs)
        return slice(offset, offset + len(self.dofs))

    # The wrapper.

    def attach(self) -> None:
        if self._original_step is not None:
            raise RuntimeError("this trace is already attached")
        original = self.env.sim.step

        def traced_step():
            self._capture_pre()
            original()
            self._capture_post()

        self._original_step = original
        self.env.sim.step = traced_step

    def detach(self) -> None:
        if self._original_step is not None:
            self.env.sim.step = self._original_step
            self._original_step = None

    # Capture.

    def _capture_pre(self) -> None:
        """Write the state and the control target the servo saw at the start of the substep."""
        data = self.env.sim.data
        row = self._ensure_row()
        self._buffer[row, self._columns("ctrl")] = data.ctrl[0, self._act]
        self._buffer[row, self._columns("qpos_pre")] = data.qpos[0, self._qpos]
        self._buffer[row, self._columns("qvel_pre")] = data.qvel[0, self._dof]

    def _capture_post(self) -> None:
        """Write the post-step state, the actuator force it used, and the constraint forces.

        Every read here stays on the device: the rows are fixed-size gathers and masked sums, so
        no host synchronisation happens between two substeps.  A sync in the stepped loop would
        let the CPU wait on the solver, which is the one thing that could make the trace visible
        to the physics.
        """
        data = self.env.sim.data
        row = self._rows
        self._buffer[row, 0] = data.time[0]
        self._buffer[row, 1] = data.nefc[0]
        self._buffer[row, self._columns("qpos")] = data.qpos[0, self._qpos]
        self._buffer[row, self._columns("qvel")] = data.qvel[0, self._dof]
        self._buffer[row, self._columns("tau_qfrc_actuator")] = data.qfrc_actuator[0, self._dof]
        self._buffer[row, self._columns("actuator_force")] = data.actuator_force[0, self._act]
        self._buffer[row, self._columns("qfrc_constraint_total")] = data.qfrc_constraint[
            0, self._dof
        ]
        self._buffer[row, self._columns("qfrc_constraint_jointlimit")] = (
            self._joint_limit_forces(data.efc, data.nefc[0])
        )
        self._rows += 1

    def _joint_limit_forces(self, efc, nefc):
        """``sum(J[row, dof] * force[row])`` over the rows that are the DOF's joint limit.

        ``nefc`` is the device scalar ``data.nefc[0]``: the row range is built on the device so
        the count is never read back here.  Rows outside ``nefc`` carry stale data, so their
        addresses are clamped and their contribution is masked out.
        """
        torch = self._torch
        nrows = int(efc.type.shape[1])
        index = torch.arange(nrows, device=self._device)
        rows_used = index < nefc
        types = efc.type[0]
        ids = efc.id[0]
        force = efc.force[0]
        is_limit = rows_used & (types == self._limit)
        zero = torch.zeros((), dtype=torch.float32, device=self._device)
        out = torch.zeros(len(self.dofs), dtype=torch.float32, device=self._device)
        for k, joint_id in enumerate(self._joint_ids):
            match = is_limit & (ids == joint_id)
            if self._sparse:
                nnz = efc.J_rownnz[0]
                span = int(efc.J.shape[2])
                address = efc.J_rowadr[0].clamp(0, span - 1)
                column = efc.J_colind[0, 0, address]
                value = efc.J[0, 0, address]
                entry = value * (column == self._dof_ids[k])
                out[k] = torch.where(match, force * entry, zero).sum()
                self._nnz_max = torch.maximum(
                    self._nnz_max, torch.where(match, nnz, zero.to(nnz.dtype)).max()
                )
                self._limit_rows = torch.maximum(
                    self._limit_rows, torch.where(match, nnz, zero.to(nnz.dtype))
                )
            else:
                column = efc.J[0, :, self._dof_ids[k]]
                out[k] = torch.where(match, force * column, zero).sum()
        return out

    # Output.

    def take(self) -> np.ndarray:
        """Copy the recorded rows to the host and clear the buffer for the next branch."""
        if self.max_limit_row_nnz > 1:
            raise RuntimeError(
                "a joint-limit constraint row held more than one non-zero: the single-entry "
                "extraction in actuator_work would undercount that row, so the trace is "
                "refused rather than reported"
            )
        values = self._buffer[: self._rows].detach().cpu().numpy().astype(np.float64)
        self._rows = 0
        return values

    def write_csv(self, path: Path, values: np.ndarray) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as handle:
            writer = csv.writer(handle, lineterminator="\n")
            writer.writerow(column_names(self.dofs))
            for row in values:
                writer.writerow([f"{value:.9g}" for value in row])

    @property
    def max_limit_row_nnz(self) -> int:
        """The largest non-zero count of a joint-limit row seen: 1 is what a hinge row has."""
        return int(self._nnz_max.item())


class BranchTrace:
    """Context manager: attach the trace, run one branch, detach, write one CSV.

    ``values`` holds the host copy afterwards, so the caller can analyse the branch without
    re-reading the file.
    """

    def __init__(self, env, dofs: Sequence[WorkDof], path: Path, meta_path: Path, meta: dict):
        self.trace = SubstepWorkTrace(env, dofs)
        self.path = Path(path)
        self.meta_path = Path(meta_path)
        self.meta = dict(meta)
        self.values: np.ndarray | None = None

    def __enter__(self) -> SubstepWorkTrace:
        self.trace.attach()
        return self.trace

    def __exit__(self, exc_type, exc, tb) -> bool:
        self.trace.detach()
        self.values = self.trace.take()
        if exc_type is not None:
            return False
        self.trace.write_csv(self.path, self.values)
        self.meta.update(
            {
                "csv": str(self.path),
                "substeps": int(self.values.shape[0]),
                "first_time_s": float(self.values[0, 0]) if len(self.values) else None,
                "last_time_s": float(self.values[-1, 0]) if len(self.values) else None,
                "max_joint_limit_row_nnz": self.trace.max_limit_row_nnz,
                "columns": column_names(self.trace.dofs),
            }
        )
        self.meta_path.write_text(json.dumps(self.meta, indent=1) + "\n")
        return False


def branch_trace(env, dofs: Sequence[WorkDof], path: Path, meta_path: Path, meta: dict) -> BranchTrace:
    """Record one branch's substeps into ``path``, with its record in ``meta_path``."""
    return BranchTrace(env, dofs, path, meta_path, meta)


# --------------------------------------------------------------------------------------
# Analysis.  Every number below is computed from the CSVs this module wrote, so the report
# can be regenerated from artefacts alone.
# --------------------------------------------------------------------------------------


def read_csv(path: Path) -> dict[str, np.ndarray]:
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        columns: dict[str, list[float]] = {name: [] for name in reader.fieldnames or ()}
        for row in reader:
            for name, value in row.items():
                columns[name].append(float(value))
    return {name: np.asarray(values, dtype=np.float64) for name, values in columns.items()}


def _no_crossing_partial(dt: float, window: tuple[float, float]) -> dict:
    """Placeholder for a window with no upward crossing.

    Neither partial exists in that case. Returning zeros with an explicit flag keeps the
    leading and trailing partials from each integrating the whole window, which would
    double-count it. The whole-window numbers are always reported separately and are
    unaffected.
    """
    return {
        "w_pos": 0.0,
        "w_neg": 0.0,
        "w_net": 0.0,
        "abs_w": 0.0,
        "duration_s": 0.0,
        "no_crossing": True,
    }


def upward_zero_crossings(t: np.ndarray, qvel: np.ndarray) -> np.ndarray:
    """Times where ``qvel`` crosses zero going up, linearly interpolated between samples."""
    out = []
    for k in range(len(qvel) - 1):
        a, b = qvel[k], qvel[k + 1]
        if a <= 0.0 < b:
            out.append(t[k] + (-a) / (b - a) * (t[k + 1] - t[k]))
    return np.asarray(out, dtype=np.float64)


def integrate_interval(t: np.ndarray, p: np.ndarray, dt: float, t0: float, t1: float) -> dict:
    """Trapezoid integral of ``p`` over ``[t0, t1]``, split by sign, in joules.

    The window edges are usually not samples, so ``p`` is linearly interpolated there; the
    interior uses every recorded substep and the model timestep ``dt`` (not the difference of
    two recorded times), as the report states.
    """
    if t1 <= t0:
        return {"w_pos": 0.0, "w_neg": 0.0, "w_net": 0.0, "w_abs": 0.0, "n_substeps": 0}
    inside = (t > t0) & (t < t1)
    knots_t = np.concatenate([[t0], t[inside], [t1]])
    knots_p = np.concatenate([[np.interp(t0, t, p)], p[inside], [np.interp(t1, t, p)]])
    w_pos = 0.0
    w_neg = 0.0
    for k in range(len(knots_p) - 1):
        p0, p1 = knots_p[k], knots_p[k + 1]
        if p0 >= 0.0 and p1 >= 0.0:
            w_pos += 0.5 * (p0 + p1) * dt
        elif p0 <= 0.0 and p1 <= 0.0:
            w_neg += 0.5 * (p0 + p1) * dt
        else:
            fraction = p0 / (p0 - p1)
            positive = 0.5 * (p0 if p0 > 0.0 else p1) * fraction * dt
            negative = 0.5 * (p0 if p0 < 0.0 else p1) * (1.0 - fraction) * dt
            w_pos += positive
            w_neg += negative
    return {
        "w_pos": float(w_pos),
        "w_neg": float(w_neg),
        "w_net": float(w_pos + w_neg),
        "w_abs": float(w_pos - w_neg),
        "n_substeps": int(inside.sum()),
    }


def complete_cycles(t: np.ndarray, qpos: np.ndarray, qvel: np.ndarray, t0: float, t1: float):
    """Non-overlapping complete cycles inside ``[t0, t1]``, by the predeclared rule."""
    crossings = upward_zero_crossings(t, qvel)
    crossings = crossings[(crossings >= t0) & (crossings <= t1)]
    cycles = []
    k = 0
    while k + 1 < len(crossings):
        start, stop = float(crossings[k]), float(crossings[k + 1])
        period = stop - start
        inside = (t >= start) & (t <= stop)
        excursion = float(qpos[inside].max() - qpos[inside].min()) if inside.any() else 0.0
        if period >= CYCLE_MIN_PERIOD_S and excursion >= CYCLE_MIN_EXCURSION_RAD:
            cycles.append(
                {
                    "t_start": start,
                    "t_stop": stop,
                    "period_s": period,
                    "excursion_rad": excursion,
                }
            )
            k += 1
        else:
            k += 1
    return cycles, crossings


def analyse_branch(
    values: dict[str, np.ndarray],
    dof: WorkDof,
    dt: float,
    window: tuple[float, float] = WINDOW_S,
) -> dict:
    """Every work number for one branch at one DOF, over the predeclared window."""
    t = values["t_s"]
    qpos = values[f"qpos_{dof.name}"]
    qpos_pre = values[f"qpos_pre_{dof.name}"]
    qvel = values[f"qvel_{dof.name}"]
    qvel_pre = values[f"qvel_pre_{dof.name}"]
    tau = values[f"tau_qfrc_actuator_{dof.name}"]
    ctrl = values[f"ctrl_{dof.name}"]
    actuator_force = values[f"actuator_force_{dof.name}"]
    limit = values[f"qfrc_constraint_jointlimit_{dof.name}"]
    total_constraint = values[f"qfrc_constraint_total_{dof.name}"]

    inside = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
    power = tau * qvel
    power_pre = tau * qvel_pre
    whole = integrate_interval(t, power, dt, window[0], window[1])
    whole_pre = integrate_interval(t, power_pre, dt, window[0], window[1])

    # Servo-law check: the position servo's own arithmetic on the PRE-step state, clamped by the
    # compiled forcerange, against the recorded actuator_force.  It ties the logged torque to the
    # recorded control target and to the state the servo saw, so a sign, gear or crop error
    # would show up here.
    expected_force = np.clip(
        dof.kp * (ctrl - qpos_pre) - dof.kd * qvel_pre, dof.forcerange[0], dof.forcerange[1]
    )
    force_error = np.abs(expected_force - actuator_force)

    cycles, crossings = complete_cycles(t, qpos, qvel, window[0], window[1])
    cycle_rows = []
    for cycle in cycles:
        work = integrate_interval(t, power, dt, cycle["t_start"], cycle["t_stop"])
        cycle_rows.append({**cycle, **work})

    leading = (
        integrate_interval(t, power, dt, window[0], float(crossings[0]))
        if len(crossings)
        else _no_crossing_partial(dt, window)
    )
    trailing = (
        integrate_interval(t, power, dt, float(crossings[-1]), window[1])
        if len(crossings)
        else _no_crossing_partial(dt, window)
    )
    saturated = np.abs(tau[inside]) >= SATURATION_THRESHOLD_NM
    limit_active = np.abs(limit[inside]) > 0.0
    return {
        "dof": dof.name,
        "window_s": list(window),
        "timestep_s": dt,
        "n_substeps": int(inside.sum()),
        "whole_window": whole,
        "whole_window_matched_qvel": whole_pre,
        "n_complete_cycles": len(cycle_rows),
        "cycle_periods_s": [row["period_s"] for row in cycle_rows],
        "cycle_period_median_s": (
            float(np.median([row["period_s"] for row in cycle_rows])) if cycle_rows else None
        ),
        "cycle_excursions_rad": [row["excursion_rad"] for row in cycle_rows],
        "cycle_w_net": [row["w_net"] for row in cycle_rows],
        "cycle_w_net_median": (
            float(np.median([row["w_net"] for row in cycle_rows])) if cycle_rows else None
        ),
        "cycles": cycle_rows,
        "n_upward_crossings": int(len(crossings)),
        "leading_partial": leading,
        "trailing_partial": trailing,
        "max_abs_tau_nm": float(np.abs(tau[inside]).max()) if inside.any() else None,
        "max_abs_tau_nm_whole_branch": float(np.abs(tau).max()) if len(tau) else None,
        "max_abs_qvel_rad_s": float(np.abs(qvel[inside]).max()) if inside.any() else None,
        "max_abs_qpos_rad": float(np.abs(qpos[inside]).max()) if inside.any() else None,
        "saturated_substeps": int(saturated.sum()),
        "saturated_duration_s": float(saturated.sum() * dt),
        "saturated_fraction": float(saturated.mean()) if inside.any() else None,
        "joint_limit_active_substeps": int(limit_active.sum()),
        "max_abs_joint_limit_torque_nm": float(np.abs(limit).max()) if len(limit) else None,
        "max_abs_total_constraint_torque_nm": (
            float(np.abs(total_constraint[inside]).max()) if inside.any() else None
        ),
        "mean_nefc": float(values["nefc"][inside].mean()) if inside.any() else None,
        "servo_law_check": {
            "max_abs_force_error_nm": float(force_error.max()) if len(force_error) else None,
            "rule": "clamp(kp*(ctrl - qpos_pre) - kd*qvel_pre, forcerange) against "
                    "actuator_force, at every substep",
            "kp": dof.kp,
            "kd": dof.kd,
            "forcerange_nm": list(dof.forcerange),
        },
    }


def _load_dof(entry: dict) -> WorkDof:
    return WorkDof(
        name=entry["name"],
        joint_id=int(entry["joint_id"]),
        joint_name_in_model=entry["joint_name_in_model"],
        qpos_adr=int(entry["qpos_adr"]),
        dof_adr=int(entry["dof_adr"]),
        actuator_id=int(entry["actuator_id"]),
        kp=float(entry["kp"]),
        kd=float(entry["kd"]),
        forcerange=tuple(entry["forcerange_nm"]),
        jnt_range=tuple(entry["jnt_range_rad"]),
    )


def summarise(work_dir: Path) -> dict:
    """Analyse every branch CSV under ``work_dir`` and write ``summary.json`` beside them."""
    work_dir = Path(work_dir)
    meta_path = work_dir / "model.json"
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    dt = float(meta.get("timestep_s", 0.001))
    dofs = [_load_dof(entry) for entry in meta.get("dofs", [])]
    branches = []
    for path in sorted(work_dir.glob("*.csv")):
        values = read_csv(path)
        branch_meta = {}
        companion = path.with_suffix(".json")
        if companion.exists():
            branch_meta = json.loads(companion.read_text())
        for dof in dofs:
            if f"tau_qfrc_actuator_{dof.name}" not in values:
                continue
            branches.append(
                {"csv": str(path), "meta": branch_meta, **analyse_branch(values, dof, dt)}
            )
    summary = {
        "work_dir": str(work_dir),
        "model": {key: value for key, value in meta.items() if key != "dofs"},
        "dofs": [dof.as_dict() for dof in dofs],
        "window_s": list(WINDOW_S),
        "cycle_rule": {
            "definition": "interval between successive upward zero crossings of the DOF's qvel, "
                          "with the crossing time linearly interpolated between samples",
            "min_period_s": CYCLE_MIN_PERIOD_S,
            "min_excursion_rad": CYCLE_MIN_EXCURSION_RAD,
            "excursion": "peak-to-peak qpos of that same DOF inside the candidate interval",
            "selection": "greedy and non-overlapping in time order; a pair that fails either "
                         "test is skipped and the chain continues from the later crossing",
        },
        "integration_rule": (
            "trapezoid with the model timestep; where a segment crosses zero the sign split is "
            "the exact area of the linear segment on each side of the crossing, so "
            "w_pos + w_neg == w_net"
        ),
        "sign_convention": "P = tau * qdot, tau = qfrc_actuator[dof]; positive P is energy into "
                           "the joint",
        "saturation_threshold_nm": SATURATION_THRESHOLD_NM,
        "branches": branches,
    }
    (work_dir / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
    return summary


def _print_summary(summary: dict) -> None:
    print(f"work dir {summary['work_dir']}  timestep {summary['model'].get('timestep_s')} s")
    for branch in summary["branches"]:
        label = branch["meta"].get("label", Path(branch["csv"]).stem)
        whole = branch["whole_window"]
        print(
            f"  {label:34s} W_net {whole['w_net']:+10.4f} J  W_pos {whole['w_pos']:9.4f}"
            f"  W_neg {whole['w_neg']:9.4f}  |W| {whole['w_abs']:9.4f}"
            f"  cycles {branch['n_complete_cycles']:3d}"
            f"  max|tau| {branch['max_abs_tau_nm']:8.3f} N.m"
            f"  limit {branch['joint_limit_active_substeps']}"
        )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, required=True, help="Directory of branch CSVs.")
    args = parser.parse_args(argv)
    summary = summarise(args.work_dir)
    _print_summary(summary)
    print(f"summary -> {args.work_dir / 'summary.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
