"""Open-loop physics replay of a recorded X2 command/state capture.

This module is the simulation/display component of the lean replay diagnosis
tool described in ``docs/plan/PLAN-replay-controller.md``.  It is deliberately
self-contained: it does not import the data loader.  It accepts a duck-typed
``ReplayData`` object with the fields defined by the shared module contract:

    ReplayData.commands  -> dict[group] -> JointSeries
    ReplayData.states    -> dict[group] -> JointSeries
    ReplayData.imu       -> dict[name]  -> {t, q, w?}
    ReplayData.duration  -> float (optional)
    JointSeries          -> names, t, position, velocity, effort,
                            stiffness? (optional), damping? (optional)

Physics
-------
One physical robot is driven by the vendor MuJoCo scene with software
proportional-derivative (PD) control, exactly as the plan specifies::

    tau = effort + stiffness * (q_target - q) + damping * (dq_target - dq)

All recorded command fields are used at every physics step.  ``q``/``dq`` are
the *current simulated* joint position/velocity.  Command position, velocity,
effort, stiffness and damping are held (zero-order hold) from the latest
recorded sample at or before the step time.  The torque is clamped to the
intersection of the actuator ``ctrlrange`` and the joint ``actuatorfrcrange``.

The vendor model, timestep and integrator are loaded unchanged.

Display ghost
-------------
A second, display-only robot shows the recorded pose.  It shares the single
physical model but has its own ``mjData``. It is never stepped and its
contacts cannot influence the physical robot.  It is drawn through viewer
``user_scn`` (or any ``MjvScene``), optionally offset laterally for a
side-by-side view.

Assumptions (reported in ``results["init"]``)
--------------------------------------------
* Base orientation is taken from the pelvis-mounted IMU entry named by
  ``imu_name`` (default ``"torso"``, i.e. ``/aima/hal/imu/torso/state``).  The
  IMU frame is assumed aligned with the pelvis body frame; a chest IMU is never
  used as the pelvis orientation.  No base velocity is inferred from the IMU.
* Base XY starts at zero.  Base height is explicit (``base_height``) or a
  geometric foot-to-floor estimate from the measured initial pose.  The base
  starts at rest unless ``initial_base_velocity`` is supplied.
* Joint position and velocity are initialized from the measured state at the
  selected start, unless overridden.
* The ghost sits at a fixed assumed base position (zero XY, the assumed base
  height) with the recorded base orientation; its global path is not hardware
  ground truth.
"""

from __future__ import annotations

import time
from typing import Any, Dict, List, Optional, Sequence

import mujoco
import numpy as np

__all__ = [
    "DEFAULT_MODEL_PATH",
    "ReplaySim",
    "run_replay",
]

DEFAULT_MODEL_PATH = (
    "/home/agiuser/projects/x2_references/aimdk-aarch64-artifacts/extra/"
    "x2_rl_deploy/x2_rl_deploy_mujoco/configuration/robot/lx2501_3_t2d5/"
    "model_info/scene.xml"
)

# glfw key codes delivered by mujoco.viewer.launch_passive(key_callback=...).
_KEY_SPACE = 32
_KEY_R = 82
_KEY_O = 79
_KEY_LEFT_BRACKET = 91
_KEY_RIGHT_BRACKET = 93


def _attr(obj: Any, name: str, default: Any = None) -> Any:
    """Read ``name`` from a dict-like or attribute-like object."""
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _matrix(value: Any) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.ndim == 1:
        arr = arr[:, None]
    return arr


def _normalize_quat(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return np.asarray(q, dtype=np.float64) / n


class _JointSampler:
    """Zero-order-hold sampler over one ``JointSeries``."""

    def __init__(self, series: Any) -> None:
        self.names = [str(n) for n in _attr(series, "names", [])]
        self.t = np.asarray(_attr(series, "t"), dtype=np.float64)
        self.position = _matrix(_attr(series, "position"))
        self.velocity = _matrix(_attr(series, "velocity"))
        self.effort = _matrix(_attr(series, "effort"))
        stiffness = _attr(series, "stiffness")
        damping = _attr(series, "damping")
        self.stiffness = None if stiffness is None else _matrix(stiffness)
        self.damping = None if damping is None else _matrix(damping)

    def index(self, t: float) -> Optional[int]:
        """Index of the latest sample at or before ``t``; None before the first."""
        i = int(np.searchsorted(self.t, t, side="right")) - 1
        return i if i >= 0 else None

    def column(self, name: str) -> int:
        return self.names.index(name)


class _ImuSampler:
    """Zero-order-hold sampler over one IMU entry."""

    def __init__(self, entry: Any) -> None:
        self.t = np.asarray(_attr(entry, "t"), dtype=np.float64)
        q = np.asarray(_attr(entry, "q"), dtype=np.float64)
        if q.ndim == 1:
            q = q[None, :]
        self.q = q  # rows are samples, 4 columns [w, x, y, z]

    def index(self, t: float) -> Optional[int]:
        i = int(np.searchsorted(self.t, t, side="right")) - 1
        return i if i >= 0 else None


class ReplaySim:
    """Physical replay model plus a display-only ghost.

    Owns exactly one ``MjModel`` and one ``MjData`` for the physical robot, and
    a separate ``MjData`` for the ghost.  Use :meth:`reset`, :meth:`step`, and
    :meth:`snapshot` for custom loops, or :func:`run_replay` for the packaged
    headless/GUI run.
    """

    def __init__(
        self,
        data: Any,
        *,
        model_path: str = DEFAULT_MODEL_PATH,
        start: Optional[float] = None,
        end: Optional[float] = None,
        command_delay: float = 0.0,
        base_height: Optional[float] = None,
        base_position: Optional[Sequence[float]] = None,
        initial_base_velocity: Optional[Sequence[float]] = None,
        initial_joint_velocity: Optional[Sequence[float]] = None,
        imu_name: str = "torso",
        display_offset: Sequence[float] = (0.0, 0.9, 0.0),
    ) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.model_path = str(model_path)
        self.data = mujoco.MjData(self.model)
        self.ghost_data = mujoco.MjData(self.model)
        self._ghost_scene = mujoco.MjvScene(self.model, maxgeom=max(1000, self.model.ngeom))
        self._ghost_option = mujoco.MjvOption()
        self._ghost_camera = mujoco.MjvCamera()
        self.dt = float(self.model.opt.timestep)

        self.command_delay = float(command_delay)
        self.display_offset = np.asarray(display_offset, dtype=np.float64).reshape(3)

        # ---- series -------------------------------------------------------
        commands_raw = _attr(data, "commands", {}) or {}
        states_raw = _attr(data, "states", {}) or {}
        self.commands: Dict[str, _JointSampler] = {
            g: _JointSampler(s) for g, s in commands_raw.items()
        }
        self.states: Dict[str, _JointSampler] = {
            g: _JointSampler(s) for g, s in states_raw.items()
        }

        imu_raw = _attr(data, "imu", {}) or {}
        # Prefer the named pelvis entry; never silently fall back to the chest IMU.
        if imu_name == "chest":
            raise ValueError("chest IMU is the upper torso, not the floating base; use torso or none")
        self.imu_name = imu_name if imu_name in imu_raw else None
        self.imu = _ImuSampler(imu_raw[self.imu_name]) if self.imu_name else None

        # ---- joint/actuator mapping by name -------------------------------
        self._build_mapping()

        # ---- window -------------------------------------------------------
        duration = _attr(data, "duration")
        self.start = 0.0 if start is None else float(start)
        if end is not None:
            self.end = float(end)
        elif duration is not None:
            self.end = float(duration)
        else:
            self.end = self._last_recorded_time()
        if self.end <= self.start:
            raise ValueError(f"empty replay window: start={self.start} end={self.end}")

        if self._n_joints == 0:
            raise ValueError("no named recorded joints match the model")
        for group, sampler in self.commands.items():
            if sampler.stiffness is None or sampler.damping is None:
                raise ValueError(f"{group}: recorded command stiffness/damping is missing")
            if sampler.index(self.start - self.command_delay) is None:
                raise ValueError(f"{group}: no command at start-delay; select a later start")

        # ---- initial state ------------------------------------------------
        self.init_q, self.init_dq = self._initial_joint_state(self.start)
        self._init_dq_explicit = initial_joint_velocity is not None
        if initial_joint_velocity is not None:
            override = np.asarray(initial_joint_velocity, dtype=np.float64).reshape(-1)
            if override.size != self._n_joints:
                raise ValueError(
                    f"initial_joint_velocity has {override.size} values, expected {self._n_joints}"
                )
            self.init_dq = override
        self.init_base_quat = self._initial_base_orientation(self.start)
        if base_height is None:
            self.base_height, self._base_height_method = self._estimate_base_height(
                self.init_q, self.init_base_quat
            )
        else:
            self.base_height = float(base_height)
            self._base_height_method = "explicit"
        if base_position is None:
            self.init_base_pos = np.array([0.0, 0.0, self.base_height])
            self._base_position_method = "assumed_zero_xy_plus_base_height"
        else:
            self.init_base_pos = np.asarray(base_position, dtype=np.float64).reshape(3)
            self._base_position_method = "explicit"
        if initial_base_velocity is None:
            self.init_base_vel = np.zeros(6)
        else:
            v = np.asarray(initial_base_velocity, dtype=np.float64).reshape(-1)
            if v.size == 3:
                v = np.concatenate([v, np.zeros(3)])
            if v.size != 6:
                raise ValueError(
                    f"initial_base_velocity has {v.size} values, expected 3 or 6"
                )
            self.init_base_vel = v

        self.ghost_base_pos = np.array([0.0, 0.0, self.base_height])
        self.missing_command_steps: Dict[str, int] = {g: 0 for g in self.commands}

        self.sim_time = 0.0
        self.reset()

    # ------------------------------------------------------------------ #
    # construction helpers
    # ------------------------------------------------------------------ #
    def _build_mapping(self) -> None:
        m = self.model
        joint_name = {
            i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
            for i in range(m.njnt)
        }
        # actuator id per joint id (all actuators are torque motors on one joint)
        act_by_joint: Dict[int, int] = {}
        for a in range(m.nu):
            trnid = int(m.actuator_trnid[a, 0])
            act_by_joint[trnid] = a

        recorded = set()
        for sampler in list(self.commands.values()) + list(self.states.values()):
            recorded.update(sampler.names)

        # result joint order follows the model joint order (deterministic).
        mapped: List[Dict[str, Any]] = []
        unmapped_recorded: List[str] = []
        for jid in range(m.njnt):
            name = joint_name[jid]
            if name is None or int(m.jnt_type[jid]) != int(mujoco.mjtJoint.mjJNT_HINGE):
                continue
            if name not in recorded:
                continue
            if jid not in act_by_joint:
                unmapped_recorded.append(name)
                continue
            act = act_by_joint[jid]
            lo = hi = None
            if m.actuator_ctrllimited[act]:
                lo, hi = float(m.actuator_ctrlrange[act, 0]), float(m.actuator_ctrlrange[act, 1])
            if m.jnt_actfrclimited[jid]:
                jlo, jhi = float(m.jnt_actfrcrange[jid, 0]), float(m.jnt_actfrcrange[jid, 1])
                lo = jlo if lo is None else max(lo, jlo)
                hi = jhi if hi is None else min(hi, jhi)
            mapped.append(
                {
                    "name": name,
                    "qpos_adr": int(m.jnt_qposadr[jid]),
                    "dof_adr": int(m.jnt_dofadr[jid]),
                    "act": act,
                    "tau_lo": -np.inf if lo is None else lo,
                    "tau_hi": np.inf if hi is None else hi,
                }
            )

        self.joint_names = [e["name"] for e in mapped]
        self.qpos_adr = np.array([e["qpos_adr"] for e in mapped], dtype=int)
        self.dof_adr = np.array([e["dof_adr"] for e in mapped], dtype=int)
        self.act_ids = np.array([e["act"] for e in mapped], dtype=int)
        self.tau_lo = np.array([e["tau_lo"] for e in mapped], dtype=np.float64)
        self.tau_hi = np.array([e["tau_hi"] for e in mapped], dtype=np.float64)
        self._n_joints = len(mapped)

        # per command group: column indices and global joint indices
        self._cmd_cols: Dict[str, np.ndarray] = {}
        self._cmd_jidx: Dict[str, np.ndarray] = {}
        for g, sampler in self.commands.items():
            cols, jidx = [], []
            for j, name in enumerate(self.joint_names):
                if name in sampler.names:
                    cols.append(sampler.column(name))
                    jidx.append(j)
            self._cmd_cols[g] = np.array(cols, dtype=int)
            self._cmd_jidx[g] = np.array(jidx, dtype=int)

        self._unmapped_recorded = sorted(unmapped_recorded)
        self._recorded_without_model_joint = sorted(recorded - set(self.joint_names))

    def _last_recorded_time(self) -> float:
        last = 0.0
        for sampler in list(self.commands.values()) + list(self.states.values()):
            if sampler.t.size:
                last = max(last, float(sampler.t[-1]))
        if self.imu is not None and self.imu.t.size:
            last = max(last, float(self.imu.t[-1]))
        return last

    def _state_position_at(self, t: float) -> Optional[np.ndarray]:
        """Held state position in result joint order, or None if unavailable."""
        out = np.full(self._n_joints, np.nan)
        got = False
        for sampler in self.states.values():
            i = sampler.index(t)
            if i is None:
                continue
            for j, name in enumerate(self.joint_names):
                if name in sampler.names:
                    out[j] = sampler.position[i, sampler.column(name)]
                    got = True
        return out if got else None

    def _state_velocity_at(self, t: float) -> Optional[np.ndarray]:
        out = np.full(self._n_joints, np.nan)
        got = False
        for sampler in self.states.values():
            i = sampler.index(t)
            if i is None:
                continue
            for j, name in enumerate(self.joint_names):
                if name in sampler.names:
                    out[j] = sampler.velocity[i, sampler.column(name)]
                    got = True
        return out if got else None

    def _initial_joint_state(self, t: float) -> tuple:
        q = self._state_position_at(t)
        dq = self._state_velocity_at(t)
        if q is None or dq is None or not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError("measured initial q/dq is missing; select a later start or check joint names")
        return q, dq

    def _initial_base_orientation(self, t: float) -> np.ndarray:
        if self.imu is not None:
            i = self.imu.index(t)
            if i is not None:
                self._base_orientation_source = "imu"
                return _normalize_quat(self.imu.q[i])
        self._base_orientation_source = "identity (no IMU sample at start)"
        return np.array([1.0, 0.0, 0.0, 0.0])

    def _recorded_base_orientation(self, t: float) -> Optional[np.ndarray]:
        if self.imu is None:
            return None
        i = self.imu.index(t)
        if i is None:
            return None
        return _normalize_quat(self.imu.q[i])

    def _estimate_base_height(self, q: np.ndarray, quat: np.ndarray) -> tuple:
        """Geometric foot-to-floor estimate: put the lowest foot contact point at z=0.

        Uses the ankle-roll foot sphere geoms (exact sphere bottoms).  Falls back
        to bounding-sphere radii if the model has no foot spheres.
        """
        scratch = mujoco.MjData(self.model)
        scratch.qpos[:] = 0.0
        scratch.qpos[0:3] = np.array([0.0, 0.0, 0.0])
        scratch.qpos[3:7] = quat
        scratch.qpos[self.qpos_adr] = q
        mujoco.mj_forward(self.model, scratch)
        m = self.model
        sphere = int(mujoco.mjtGeom.mjGEOM_SPHERE)

        def body_of(gid: int) -> str:
            return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[gid])) or ""

        foot_spheres = [
            g for g in range(m.ngeom)
            if m.geom_bodyid[g] != 0
            and m.geom_type[g] == sphere
            and "ankle_roll_link" in body_of(g)
        ]
        if foot_spheres:
            bottoms = [scratch.geom_xpos[g, 2] - m.geom_size[g, 0] for g in foot_spheres]
            return float(-min(bottoms)), "geometric_foot_spheres_to_floor"

        feet = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and "ankle_roll_link" in body_of(g)]
        if feet:
            bottoms = [scratch.geom_xpos[g, 2] - m.geom_rbound[g] for g in feet]
            return float(-min(bottoms)), "geometric_foot_bounds_to_floor"

        all_ids = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0]
        bottoms = [scratch.geom_xpos[g, 2] - m.geom_rbound[g] for g in all_ids]
        return float(-min(bottoms)), "geometric_lowest_body_bounds"

    # ------------------------------------------------------------------ #
    # simulation
    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:3] = self.init_base_pos
        self.data.qpos[3:7] = self.init_base_quat
        self.data.qvel[0:6] = self.init_base_vel
        self.data.qpos[self.qpos_adr] = self.init_q
        self.data.qvel[self.dof_adr] = self.init_dq
        mujoco.mj_forward(self.model, self.data)
        self.sim_time = 0.0
        self.missing_command_steps = {g: 0 for g in self.commands}
        self._reset_ghost()
        self.update_ghost(self.start)

    def _reset_ghost(self) -> None:
        mujoco.mj_resetData(self.model, self.ghost_data)
        self.ghost_data.qpos[0:3] = self.ghost_base_pos
        self.ghost_data.qpos[3:7] = np.array([1.0, 0.0, 0.0, 0.0])
        self.ghost_data.qpos[self.qpos_adr] = self.init_q
        self.ghost_data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.ghost_data)

    def _apply_pd(self) -> None:
        tq = (self.start + self.sim_time) - self.command_delay
        q = self.data.qpos[self.qpos_adr]
        dq = self.data.qvel[self.dof_adr]
        tau = np.zeros(self._n_joints)
        for g, sampler in self.commands.items():
            i = sampler.index(tq)
            cols = self._cmd_cols[g]
            jidx = self._cmd_jidx[g]
            if i is None or cols.size == 0:
                self.missing_command_steps[g] += 1
                continue
            eff = sampler.effort[i][cols]
            kp = 0.0 if sampler.stiffness is None else sampler.stiffness[i][cols]
            kd = 0.0 if sampler.damping is None else sampler.damping[i][cols]
            q_target = sampler.position[i][cols]
            dq_target = sampler.velocity[i][cols]
            tau[jidx] = eff + kp * (q_target - q[jidx]) + kd * (dq_target - dq[jidx])
        tau = np.clip(tau, self.tau_lo, self.tau_hi)
        self.data.ctrl[self.act_ids] = tau

    def step(self) -> None:
        self._apply_pd()
        mujoco.mj_step(self.model, self.data)
        self.sim_time += self.dt

    # ------------------------------------------------------------------ #
    # ghost
    # ------------------------------------------------------------------ #
    def update_ghost(self, t_abs: float) -> None:
        """Refresh the display-only ghost from held measured samples."""
        for sampler in self.states.values():
            i = sampler.index(t_abs)
            if i is None:
                continue
            for j, name in enumerate(self.joint_names):
                if name in sampler.names:
                    self.ghost_data.qpos[self.qpos_adr[j]] = sampler.position[i, sampler.column(name)]
        q = self._recorded_base_orientation(t_abs)
        self.ghost_data.qpos[0:3] = self.ghost_base_pos
        self.ghost_data.qpos[3:7] = q if q is not None else np.array([1.0, 0.0, 0.0, 0.0])
        self.ghost_data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.ghost_data)

    def fill_ghost_scene(self, scene: Any, *, overlay: bool = False) -> int:
        """Append the ghost's visual geoms to an ``MjvScene`` (display only).

        Geoms are written from the scene's current ``ngeom`` cursor.  For a
        viewer ``user_scn``, reset ``scene.ngeom = 0`` before each call because
        ``Handle.sync`` does not clear it.
        """
        offset = np.zeros(3) if overlay else self.display_offset
        mujoco.mjv_updateScene(
            self.model, self.ghost_data, self._ghost_option, None, self._ghost_camera,
            mujoco.mjtCatBit.mjCAT_ALL, self._ghost_scene,
        )
        added = 0
        for source in self._ghost_scene.geoms[:self._ghost_scene.ngeom]:
            gid = source.objid
            if source.objtype != mujoco.mjtObj.mjOBJ_GEOM:
                continue
            if self.model.geom_bodyid[gid] == 0 or self.model.geom_contype[gid] != 0:
                continue
            if scene.ngeom >= scene.maxgeom:
                break
            geom = scene.geoms[scene.ngeom]
            # Copy compiled visual geometry, including mesh asset IDs and transforms.
            for field in ("type", "dataid", "matid", "objtype", "objid", "category",
                          "texcoord", "segid", "emission", "shininess", "specular",
                          "reflectance", "modelrbound", "label"):
                setattr(geom, field, getattr(source, field))
            geom.size[:] = source.size
            geom.mat[:] = source.mat
            geom.pos[:] = source.pos + offset
            geom.rgba[:] = [0.25, 0.6, 1.0, 0.5]
            geom.transparent = 1
            scene.ngeom += 1
            added += 1
        return added

    def render_ghost_frame(self, renderer: Any, *, overlay: bool = False) -> np.ndarray:
        """Render one offscreen frame of the physical robot plus ghost.

        Used for headless ghost-drawing checks; requires a working OpenGL
        backend (e.g. ``MUJOCO_GL=egl``).
        """
        renderer.update_scene(self.data)
        self.fill_ghost_scene(renderer.scene, overlay=overlay)
        return renderer.render()

    # ------------------------------------------------------------------ #
    # output
    # ------------------------------------------------------------------ #
    def snapshot(self, t_abs: float) -> Dict[str, Any]:
        measured_q = self._state_position_at(t_abs)
        measured_dq = self._state_velocity_at(t_abs)
        if measured_q is None:
            measured_q = np.full(self._n_joints, np.nan)
        if measured_dq is None:
            measured_dq = np.full(self._n_joints, np.nan)
        recorded_quat = self._recorded_base_orientation(t_abs)
        return {
            "t": self.sim_time,
            "sim_position": self.data.qpos[self.qpos_adr].copy(),
            "sim_velocity": self.data.qvel[self.dof_adr].copy(),
            "measured_position": measured_q,
            "measured_velocity": measured_dq,
            "root_position": self.data.qpos[0:3].copy(),
            "root_quaternion": self.data.qpos[3:7].copy(),
            "recorded_root_quaternion": (
                np.full(4, np.nan) if recorded_quat is None else recorded_quat
            ),
        }

    def init_metadata(self) -> Dict[str, Any]:
        return {
            "model_path": self.model_path,
            "timestep": self.dt,
            "start_s": self.start,
            "end_s": self.end,
            "duration_s": self.end - self.start,
            "command_delay_s": self.command_delay,
            "joint_names": list(self.joint_names),
            "joint_count": self._n_joints,
            "command_groups": sorted(self.commands.keys()),
            "state_groups": sorted(self.states.keys()),
            "unmapped_recorded_joints": list(self._unmapped_recorded),
            "recorded_joints_without_model_joint": list(self._recorded_without_model_joint),
            "imu_source": self.imu_name,
            "imu_topic_assumption": (
                f"{self.imu_name} topic describes the pelvis mount; IMU frame aligned "
                "with the pelvis body frame; no base velocity inferred from the IMU"
                if self.imu is not None
                else "no pelvis IMU entry; base orientation assumed identity"
            ),
            "base_orientation_source": self._base_orientation_source,
            "base_height_m": self.base_height,
            "base_height_method": self._base_height_method,
            "base_position_method": self._base_position_method,
            "initial_base_position": self.init_base_pos.tolist(),
            "initial_base_velocity": self.init_base_vel.tolist(),
            "initial_joint_position_source": "measured_state_at_start",
            "initial_joint_velocity_source": (
                "explicit" if self._init_dq_explicit else "measured_state_at_start"
            ),
            "ghost_base_position": self.ghost_base_pos.tolist(),
            "ghost_display_offset": self.display_offset.tolist(),
        }


class _Recorder:
    """Collects snapshots at a fixed sim-time spacing."""

    def __init__(self, sim: ReplaySim, output_dt: float) -> None:
        self.sim = sim
        self.output_dt = float(output_dt)
        self.records: List[Dict[str, Any]] = []
        self.next_out = 0.0

    def reset(self) -> None:
        self.records = []
        self.next_out = 0.0

    def maybe_record(self) -> None:
        while self.sim.sim_time >= self.next_out - 1e-9:
            self.records.append(self.sim.snapshot(self.sim.start + self.sim.sim_time))
            self.next_out += self.output_dt

    def finish(self) -> None:
        if not self.records or self.records[-1]["t"] < self.sim.sim_time - 1e-9:
            self.records.append(self.sim.snapshot(self.sim.start + self.sim.sim_time))


def _run_headless(sim: ReplaySim, output_dt: float) -> Dict[str, Any]:
    duration = sim.end - sim.start
    recorder = _Recorder(sim, output_dt)
    sim.reset()
    recorder.reset()
    recorder.maybe_record()
    while sim.sim_time < duration - 1e-12:
        sim.step()
        recorder.maybe_record()
    recorder.finish()
    return _pack(recorder.records, sim, ghost_drawn=False)


def _pack(records: List[Dict[str, Any]], sim: ReplaySim, *, ghost_drawn: bool) -> Dict[str, Any]:
    if not records:
        records = [sim.snapshot(sim.start + sim.sim_time)]
    t = np.array([r["t"] for r in records], dtype=np.float64)
    recorded = np.stack([r["recorded_root_quaternion"] for r in records])
    return {
        "joint_names": list(sim.joint_names),
        "t": t,
        "sim_position": np.stack([r["sim_position"] for r in records]),
        "sim_velocity": np.stack([r["sim_velocity"] for r in records]),
        "measured_position": np.stack([r["measured_position"] for r in records]),
        "measured_velocity": np.stack([r["measured_velocity"] for r in records]),
        "root_position": np.stack([r["root_position"] for r in records]),
        "root_quaternion": np.stack([r["root_quaternion"] for r in records]),
        "recorded_root_quaternion": None if np.all(np.isnan(recorded)) else recorded,
        "missing_command_steps": dict(sim.missing_command_steps),
        "ghost_drawn": ghost_drawn,
        "init": sim.init_metadata(),
    }


def _run_gui(
    sim: ReplaySim,
    *,
    output_dt: float = 0.01,
    display_speed: float = 1.0,
    overlay: bool = False,
    show_ui: bool = True,
) -> Dict[str, Any]:
    """Interactive run: side-by-side (default) or overlay, pause/resume/restart."""
    # Imported lazily so headless use never needs a display.
    import mujoco.viewer

    duration = sim.end - sim.start
    state = {"paused": False, "speed": float(display_speed), "overlay": bool(overlay), "restart": False}

    def on_key(key: int) -> None:
        if key == _KEY_SPACE:
            state["paused"] = not state["paused"]
        elif key == _KEY_R:
            state["restart"] = True
        elif key == _KEY_O:
            state["overlay"] = not state["overlay"]
        elif key == _KEY_RIGHT_BRACKET:
            state["speed"] = min(state["speed"] * 1.5, 8.0)
        elif key == _KEY_LEFT_BRACKET:
            state["speed"] = max(state["speed"] / 1.5, 0.1)

    recorder = _Recorder(sim, output_dt)
    sim.reset()
    recorder.reset()
    recorder.maybe_record()
    sim.update_ghost(sim.start)
    with mujoco.viewer.launch_passive(
        sim.model, sim.data, key_callback=on_key, show_left_ui=show_ui, show_right_ui=show_ui
    ) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = np.array([0.0, float(sim.display_offset[1]) / 2.0, sim.base_height * 0.9])
            viewer.cam.distance = 3.0
            viewer.cam.azimuth = 0.0
            viewer.cam.elevation = -12.0
        last = time.perf_counter()
        while viewer.is_running():
            if state["restart"]:
                sim.reset()
                recorder.reset()
                recorder.maybe_record()
                state["restart"] = False
                last = time.perf_counter()
            now = time.perf_counter()
            wall = now - last
            last = now
            if not state["paused"] and wall > 0.0:
                target = sim.sim_time + wall * state["speed"]
                budget = 400
                while sim.sim_time < target and budget > 0 and sim.sim_time < duration:
                    sim.step()
                    recorder.maybe_record()
                    budget -= 1
                sim.update_ghost(sim.start + sim.sim_time)
            # Reset and fill persistent user geometry under the viewer lock.
            with viewer.lock():
                viewer.user_scn.ngeom = 0
                sim.fill_ghost_scene(viewer.user_scn, overlay=state["overlay"])
            viewer.sync()
    recorder.finish()
    return _pack(recorder.records, sim, ghost_drawn=True)


def run_replay(
    data: Any,
    *,
    model_path: str = DEFAULT_MODEL_PATH,
    start: Optional[float] = None,
    end: Optional[float] = None,
    command_delay: float = 0.0,
    base_height: Optional[float] = None,
    base_position: Optional[Sequence[float]] = None,
    initial_base_velocity: Optional[Sequence[float]] = None,
    initial_joint_velocity: Optional[Sequence[float]] = None,
    imu_name: str = "torso",
    output_dt: float = 0.01,
    gui: bool = False,
    display_offset: Sequence[float] = (0.0, 0.9, 0.0),
    overlay: bool = False,
    display_speed: float = 1.0,
    show_ui: bool = True,
) -> Dict[str, Any]:
    """Run an open-loop replay and return a results dict.

    Parameters
    ----------
    data
        Duck-typed ``ReplayData`` (``commands``, ``states``, ``imu``,
        ``duration``).
    model_path
        Vendor MJCF scene.  Defaults to the ``lx2501_3_t2d5`` scene.
    start, end
        Absolute capture times (seconds from the first bag message).  ``end``
        defaults to the capture end, ``data.duration``.
    command_delay
        Diagnostic command delay in seconds (default 0).
    base_height
        Explicit pelvis height in metres; if omitted, a geometric
        foot-to-floor estimate is used and recorded in ``init``.
    base_position, initial_base_velocity, initial_joint_velocity
        Optional overrides.  Base velocity defaults to zero.
    imu_name
        IMU entry used for the pelvis orientation (default ``"torso"``).
    output_dt
        Output sample spacing in seconds (default 0.01).
    gui
        If True, open an interactive viewer; if False, run headless.

    Returns
    -------
    dict with ``joint_names``, relative ``t``, ``sim_position``,
    ``sim_velocity``, ``measured_position``, ``measured_velocity``,
    ``root_position``, ``root_quaternion``, ``recorded_root_quaternion`` (or
    None), ``missing_command_steps``, ``ghost_drawn`` and ``init`` metadata.
    """
    if output_dt <= 0 or display_speed <= 0 or command_delay < 0:
        raise ValueError("output_dt and display_speed must be positive; command_delay must be nonnegative")
    sim = ReplaySim(
        data,
        model_path=model_path,
        start=start,
        end=end,
        command_delay=command_delay,
        base_height=base_height,
        base_position=base_position,
        initial_base_velocity=initial_base_velocity,
        initial_joint_velocity=initial_joint_velocity,
        imu_name=imu_name,
        display_offset=display_offset,
    )
    if gui:
        return _run_gui(
            sim, output_dt=output_dt, display_speed=display_speed, overlay=overlay, show_ui=show_ui
        )
    return _run_headless(sim, output_dt)
