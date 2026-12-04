#!/usr/bin/env python3
"""The deployed policy and the deploy controller's action-to-target mapping.

Everything in this module is read from the deployment artefacts, not assumed:

* the export's own ONNX metadata supplies the joint order, the action order, the
  per-action scale, the default joint pose and the kp/kd;
* ``config/hardware/x2_tennis_mocap_hardware.yaml`` supplies the operator hold
  pose for the joints the 29-action export does not command, and the tennis target
  slew limit (``2.0 rad/s`` with the seven right-arm joints exempt);
* ``joint_command_pipeline.cc`` supplies the order of operations and the
  engagement blend, whose duration is the ``Params`` default of 0.5 s because no
  configuration key sets it for this lane.  That default describes a fresh
  engagement; a branch cut out of the middle of a recorded lane is not one, so
  ``run_replay.py --branch-sweep`` passes ``blend_s=0`` unless ``--blend-s`` says
  otherwise.

The mapping is, per control tick and per joint::

    target = default_joint_pos + action * action_scale        (commanded joints)
    target = operator hold pose                               (head joints)
    position = blend(measured_at_engagement -> target)         while blend_s lasts
    position = clamp(position, last +/- rate_limit * dt)        unless exempt
    position = torque_projection(position)                     stage (see below)
    last = position

``policy_adapter.cc:BuildAdapterTarget`` and ``joint_command_pipeline.cc:Step``
are the two functions being reproduced.  The gains are not reproduced: the sim
already carries the same kp/kd (see ``expected_gains``).

The torque projection models the controller's actuator ceiling
(``command_composition.h:ApplyTorqueLimit``): the training plant clamps every
actuator to its URDF effort limit on every physics step, and the deploy
controller now publishes the position that produces exactly that torque instead of
a demand above it.  ``project_torque_limit`` is that rule, ``TorqueLimiter`` wraps
it for one replay, and ``urdf_effort_limits`` supplies the ratings.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

import numpy as np
import onnx
import onnxruntime as ort
import yaml

DEFAULT_ONNX = (
    "/home/agiuser/projects/x2_docker/x2_controller/x2_rl_deploy_controller"
    "/config/rl_model/x2_velocity_tennis.onnx"
)
DEFAULT_CONFIG = (
    "/home/agiuser/projects/x2_docker/x2_controller/x2_rl_deploy_controller"
    "/config/hardware/x2_tennis_mocap_hardware.yaml"
)
# Joints the policy does not command are held at this configuration key.
HOLD_POSE_KEY = "joint_default.pose"
RATE_LIMIT_KEY = "tennis_joint_rate_limit"
BLEND_S_DEFAULT = 0.5  # joint_command_pipeline.h, `Params::blend_s`


@dataclass(frozen=True)
class ExportContract:
    """What one exported ONNX file declares about its own interface."""

    path: str
    sha256: str
    joint_names: tuple[str, ...]
    action_joint_names: tuple[str, ...]
    default_joint_pos: np.ndarray
    action_scale: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    observation_names: tuple[str, ...]
    input_name: str
    output_name: str
    run_path: str

    @property
    def joint_count(self) -> int:
        return len(self.joint_names)

    @property
    def action_count(self) -> int:
        return len(self.action_joint_names)

    @property
    def action_joint_indices(self) -> np.ndarray:
        index = {name: i for i, name in enumerate(self.joint_names)}
        return np.array([index[name] for name in self.action_joint_names])

    @property
    def commanded_joint_mask(self) -> np.ndarray:
        mask = np.zeros(self.joint_count, dtype=bool)
        mask[self.action_joint_indices] = True
        return mask


def _floats(value: str) -> np.ndarray:
    return np.array([float(part) for part in value.split(",")], dtype=np.float64)


def load_export(path: str = DEFAULT_ONNX) -> ExportContract:
    """Read the export's metadata and refuse anything this replay cannot honour."""
    import hashlib

    with open(path, "rb") as handle:
        digest = hashlib.sha256(handle.read()).hexdigest()
    model = onnx.load(path)
    meta = {prop.key: prop.value for prop in model.metadata_props}
    for key in (
        "joint_names",
        "action_joint_names",
        "default_joint_pos",
        "action_scale",
        "joint_stiffness",
        "joint_damping",
        "observation_names",
    ):
        if key not in meta:
            raise ValueError(f"{path} has no '{key}' metadata: not a deployable export")
    contract = ExportContract(
        path=path,
        sha256=digest,
        joint_names=tuple(meta["joint_names"].split(",")),
        action_joint_names=tuple(meta["action_joint_names"].split(",")),
        default_joint_pos=_floats(meta["default_joint_pos"]),
        action_scale=_floats(meta["action_scale"]),
        kp=_floats(meta["joint_stiffness"]),
        kd=_floats(meta["joint_damping"]),
        observation_names=tuple(meta["observation_names"].split(",")),
        input_name=model.graph.input[0].name,
        output_name=model.graph.output[0].name,
        run_path=meta.get("run_path", ""),
    )
    if len(contract.observation_names) != 7 or contract.observation_names[-1] != (
        "ball_hist_pelvis"
    ):
        raise ValueError(
            "this replay drives the 112-wide pelvis-history export only; "
            f"{path} declares {contract.observation_names}"
        )
    if contract.action_count != 29:
        raise ValueError(
            f"{path} declares {contract.action_count} actions, expected 29"
        )
    return contract


class OnnxActor:
    """The exported policy, run on the CPU so the arithmetic is reproducible."""

    def __init__(self, contract: ExportContract):
        self._session = ort.InferenceSession(
            contract.path, providers=["CPUExecutionProvider"]
        )
        self._input = contract.input_name
        self._output = contract.output_name
        shape = self._session.get_inputs()[0].shape
        self._width = int(shape[1])
        self._batch = int(shape[0]) if isinstance(shape[0], int) else -1

    @property
    def width(self) -> int:
        return self._width

    def __call__(self, observation: np.ndarray) -> np.ndarray:
        obs = np.asarray(observation, dtype=np.float32)
        if obs.ndim == 1:
            obs = obs[None, :]
        if obs.shape[1] != self._width:
            raise ValueError(f"observation is {obs.shape[1]} wide, expected {self._width}")
        # The export is traced with a fixed batch of one, so a stack of frames is
        # fed one row at a time rather than reshaped behind the model's back.
        if self._batch == 1 and obs.shape[0] > 1:
            return np.concatenate(
                [self._session.run([self._output], {self._input: row[None, :]})[0]
                 for row in obs],
                axis=0,
            )
        return self._session.run([self._output], {self._input: obs})[0]


@dataclass(frozen=True)
class DeployTargetConfig:
    """The parts of the deploy configuration that change the commanded target."""

    path: str
    hold_pose: np.ndarray  # (31,) operator hold pose, in the export's joint order
    max_rad_s: float
    exempt_joints: tuple[str, ...]
    gain_multiplier: float
    inference_dt_s: float  # the period the pipeline is told on every tick


def load_deploy_config(
    contract: ExportContract, path: str = DEFAULT_CONFIG
) -> DeployTargetConfig:
    """Read the hold pose, the slew limit and the gain multiplier from the YAML."""
    with open(path) as handle:
        cfg = yaml.safe_load(handle)
    pose = cfg["joint_default"]["pose"]
    missing = [name for name in contract.joint_names if name not in pose]
    if missing:
        raise ValueError(f"{path} joint_default.pose is missing {missing}")
    hold_pose = np.array([float(pose[name]) for name in contract.joint_names])
    limit = cfg["safety"][RATE_LIMIT_KEY]
    exempt = tuple(str(name) for name in limit["exempt_joints"])
    unknown = [name for name in exempt if name not in contract.joint_names]
    if unknown:
        raise ValueError(f"{path} exempts joints the export does not carry: {unknown}")
    return DeployTargetConfig(
        path=path,
        hold_pose=hold_pose,
        max_rad_s=float(limit["max_rad_s"]),
        exempt_joints=exempt,
        gain_multiplier=float(cfg["policy"]["gain_multiplier"]),
        # Every lane is stepped with `1 / command.inference_hz`, not with the measured
        # tick period (``source_runners.cc`` passes ``options_.inference_dt_s``).
        inference_dt_s=1.0 / float(cfg["command"]["inference_hz"]),
    )


def build_adapter_target(
    contract: ExportContract, config: DeployTargetConfig, raw_action: np.ndarray
) -> np.ndarray:
    """``BuildAdapterTarget``: one 31-wide position target, no rate limit yet.

    The joints the export does not command keep the operator hold pose; every
    other joint is ``default_joint_pos + action * action_scale``.  There is no
    joint-limit clamp: ``joint_command_pipeline.cc`` states that the policy target
    is an intermediate variable, not a position plan.
    """
    target = config.hold_pose.astype(np.float64).copy()
    indices = contract.action_joint_indices
    target[indices] = (
        contract.default_joint_pos[indices] + raw_action * contract.action_scale
    )
    return target


class TargetMapper:
    """Build the emitted target exactly as the 500 Hz command pipeline does.

    ``dt`` is the control period the controller stamped on the tick, and the blend
    seed is the measured pose at engagement -- which is the lane's first recorded
    row, because that row's target equals its measured position to the last bit
    (the pipeline emits the measured pose at blend time 0).

    ``blend_s`` is the length of that blend from the seeded pose to the action's target.  The
    pipeline default is 0.5 s, which is what a freshly engaged controller does; ``0.0`` starts
    already engaged, so the first tick's target is the direct action-to-target map.  The rate
    limiter below is applied either way and still starts from the seeded pose.
    """

    def __init__(
        self,
        contract: ExportContract,
        config: DeployTargetConfig,
        measured_at_engagement: np.ndarray,
        dt: float,
        blend_s: float = BLEND_S_DEFAULT,
    ):
        self._contract = contract
        self._config = config
        self._dt = float(dt)
        self._blend_from = np.asarray(measured_at_engagement, dtype=np.float64).copy()
        self._blend_s = float(blend_s)
        self._blend_elapsed = 0.0
        self._blend_active = self._blend_s > 0.0
        self._exempt = np.array(
            [name in config.exempt_joints for name in contract.joint_names]
        )
        self._rate_last = self._blend_from.copy()
        self._rate_valid = True

    @property
    def blending(self) -> bool:
        return self._blend_active

    def __call__(self, raw_action: np.ndarray) -> np.ndarray:
        target = build_adapter_target(self._contract, self._config, raw_action)
        position = target
        if self._blend_active:
            t = min(max(self._blend_elapsed / self._blend_s, 0.0), 1.0)
            s = t * t * (3.0 - 2.0 * t)
            position = self._blend_from + (target - self._blend_from) * s
            self._blend_elapsed += self._dt
            if t >= 1.0:
                self._blend_active = False
        if self._config.max_rad_s > 0.0:
            max_step = self._config.max_rad_s * self._dt
            if not self._rate_valid or self._rate_last.shape != position.shape:
                self._rate_last = position.copy()
                self._rate_valid = True
            else:
                limited = np.clip(
                    position, self._rate_last - max_step, self._rate_last + max_step
                )
                position = np.where(self._exempt, position, limited)
        self._rate_last = position.copy()
        self._rate_valid = True
        return position


def expected_gains(contract: ExportContract, config: DeployTargetConfig):
    """The kp/kd the deployment publishes: export values x ``gain_multiplier``."""
    return (
        contract.kp * config.gain_multiplier,
        contract.kd * config.gain_multiplier,
    )


# Actuator effort limits of the flagship URDF (X2_URDF-v1.3.0), N.m, one per joint.  These are the
# same numbers as the mjlab training plant's table
# (``mjlab.asset_zoo.robots.agibot_x2.x2_constants.X2_ACTUATOR_GROUPS``) and as the deploy
# controller's ``robot_model.h``; ``urdf_effort_limits`` prefers mjlab when it is importable and
# ``tests/test_torque_limit.py`` asserts that this table equals mjlab's values.
LOCAL_EFFORT_LIMITS: dict[str, float] = {
    "left_hip_pitch_joint": 120.0,
    "left_hip_roll_joint": 120.0,
    "left_hip_yaw_joint": 120.0,
    "left_knee_joint": 120.0,
    "left_ankle_pitch_joint": 36.0,
    "left_ankle_roll_joint": 24.0,
    "right_hip_pitch_joint": 120.0,
    "right_hip_roll_joint": 120.0,
    "right_hip_yaw_joint": 120.0,
    "right_knee_joint": 120.0,
    "right_ankle_pitch_joint": 36.0,
    "right_ankle_roll_joint": 24.0,
    "waist_yaw_joint": 120.0,
    "waist_pitch_joint": 48.0,
    "waist_roll_joint": 48.0,
    "left_shoulder_pitch_joint": 36.0,
    "left_shoulder_roll_joint": 36.0,
    "left_shoulder_yaw_joint": 24.0,
    "left_elbow_joint": 24.0,
    "left_wrist_roll_joint": 4.8,
    "left_wrist_pitch_joint": 4.8,
    "left_wrist_yaw_joint": 24.0,
    "right_shoulder_pitch_joint": 36.0,
    "right_shoulder_roll_joint": 36.0,
    "right_shoulder_yaw_joint": 24.0,
    "right_elbow_joint": 24.0,
    "right_wrist_roll_joint": 4.8,
    "right_wrist_pitch_joint": 4.8,
    "right_wrist_yaw_joint": 24.0,
    "head_pitch_joint": 0.6,
    "head_yaw_joint": 2.6,
}


def _limits_from_actuator_groups(groups) -> dict[str, float]:
    """Resolve one mjlab actuator group's regexes into a per-joint limit table."""
    limits: dict[str, float] = {}
    for group, actuator in groups.items():
        for expr in actuator.target_names_expr:
            matched = [name for name in LOCAL_EFFORT_LIMITS if re.fullmatch(expr, name)]
            if not matched:
                raise ValueError(
                    f"mjlab actuator group '{group}' ({expr}) matches no X2 joint; "
                    "the plant table and this replay disagree"
                )
            for name in matched:
                limits[name] = float(actuator.effort_limit)
    missing = sorted(set(LOCAL_EFFORT_LIMITS) - set(limits))
    if missing:
        raise ValueError(f"mjlab's actuator table has no effort limit for {missing}")
    return limits


def urdf_effort_limits() -> dict[str, float]:
    """The actuator effort limit per joint, in N.m.

    mjlab's training-plant table is the authority when it is importable, because it is the
    table the policy was trained against.  Without mjlab (the plain host interpreter) the local
    copy above is used; the two are asserted equal by the test suite.
    """
    try:
        from mjlab.asset_zoo.robots.agibot_x2.x2_constants import X2_ACTUATOR_GROUPS
    except ImportError:
        return dict(LOCAL_EFFORT_LIMITS)
    return _limits_from_actuator_groups(X2_ACTUATOR_GROUPS)


def project_torque_limit(
    position: np.ndarray,
    measured_pos: np.ndarray,
    measured_vel: np.ndarray,
    kp: np.ndarray,
    kd: np.ndarray,
    limit_nm: np.ndarray,
) -> np.ndarray:
    """``ApplyTorqueLimit``: the position that produces the clamped torque, per joint.

    The published command is position plus kp plus kd and no feedforward, so the torque a joint
    applies is ``tau = kp * (p - q) - kd * qd``.  A demand above ``limit`` is replaced by the
    setpoint that reaches the limit exactly::

        p' = q + (clamp(tau, -lim, +lim) + kd * qd) / kp

    The damping term moves with the setpoint, so ``p'`` is not ``q + lim / kp``.  A joint is left
    alone when it has no position loop (``kp <= 0``), when it has no limit or the limit is negative
    or not finite, or when any other input is not finite.  The projection is exact at the limit, so
    applying it twice is a no-op.
    """
    target = np.asarray(position, dtype=np.float64)
    q = np.asarray(measured_pos, dtype=np.float64)
    qd = np.asarray(measured_vel, dtype=np.float64)
    kp = np.asarray(kp, dtype=np.float64)
    kd = np.asarray(kd, dtype=np.float64)
    limit = np.asarray(limit_nm, dtype=np.float64)
    if not (target.shape == q.shape == qd.shape == kp.shape == kd.shape == limit.shape):
        raise ValueError(
            "torque projection needs one row per joint; got shapes "
            f"{target.shape} {q.shape} {qd.shape} {kp.shape} {kd.shape} {limit.shape}"
        )
    with np.errstate(invalid="ignore"):
        tau = kp * (target - q) - kd * qd
        safe_kp = np.where(kp > 0.0, kp, 1.0)
        projected = q + (np.clip(tau, -limit, limit) + kd * qd) / safe_kp
        active = (
            (kp > 0.0)
            & (limit >= 0.0)  # a ceiling is a magnitude; also rejects a NaN limit
            & np.isfinite(tau)
            & np.isfinite(projected)
            & (np.abs(tau) > limit)
        )
    return np.where(active, projected, target)


class TorqueLimiter:
    """The actuator ceiling of one replay, in the export's joint order.

    ``__call__(position, measured_pos, measured_vel)`` is the emit-time projection; it is handed to
    ``sim_env.run_closed_loop`` as ``target_projection``, so it runs on the target the controller
    would send, before the transport-delay queue.
    """

    def __init__(
        self,
        contract: ExportContract,
        config: DeployTargetConfig,
        limits: dict[str, float] | None = None,
    ):
        table = urdf_effort_limits() if limits is None else dict(limits)
        missing = [name for name in contract.joint_names if name not in table]
        if missing:
            raise ValueError(f"no effort limit for {missing}")
        self.joint_names = contract.joint_names
        self.limit_nm = np.array([table[name] for name in contract.joint_names])
        self.kp, self.kd = expected_gains(contract, config)

    def __call__(
        self, position: np.ndarray, measured_pos: np.ndarray, measured_vel: np.ndarray
    ) -> np.ndarray:
        return project_torque_limit(
            position, measured_pos, measured_vel, self.kp, self.kd, self.limit_nm
        )

    def report(self) -> dict:
        """What the manifest states about the ceiling, in N.m."""
        return {
            "enabled": True,
            "source": "urdf_effort_limit",
            "min_nm": float(self.limit_nm.min()),
            "max_nm": float(self.limit_nm.max()),
            "limit_nm": {name: float(value) for name, value in zip(self.joint_names, self.limit_nm)},
            "rule": "position is projected so kp*(p-q)-kd*qd equals the limit; "
            "deploy_policy.project_torque_limit / command_composition.h:ApplyTorqueLimit",
        }
