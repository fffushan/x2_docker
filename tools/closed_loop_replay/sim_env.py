#!/usr/bin/env python3
"""Drive the training simulator's X2 tennis task with the recorded observations.

What this module does and does not do
-------------------------------------
It builds the registry task and steps the environment's own physics, one control
period per recorded frame.  The **action** is the deployed policy's, but the
observation it is computed from is assembled here, term by term, and handed to
onnxruntime outside the environment: nothing is read back from
``env.observation_manager``.  So the simulator is driven by an externally supplied
observation, and the environment's own observation group -- with its noise,
delay and live-ball ball history -- is not in the loop.

Three configuration groups are removed before the environment is built, and none
of them touches the physics path:

``events``
    every domain-randomization and reset term.  The initial state is written
    explicitly, and a randomized inertia, armature, friction, PD-gain scale or
    encoder bias would make the rollout a sample of a distribution instead of the
    nominal model the policy was trained on.
``terminations``
    a termination would reset the robot mid-lane and every later frame would be
    compared against a state the real robot never visited.
``rewards`` / ``metrics``
    not used, and they read the ball and plate every step.

``auto_reset`` is off for the same reason as ``terminations``.

The ball is parked 100 m from the robot.  It still falls and lands under gravity,
but no contact with the robot is geometrically possible, and the run asserts that
the racket-ball contact sensor never fires.
"""
from __future__ import annotations

import os
import re
import time
from collections import deque
from copy import deepcopy
from dataclasses import dataclass, replace
from typing import Callable

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")

TASK_ID = (
    "Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle-29DOF"
    "-Ball3-Pelvis"
)
"""The registry task with the deployed 112-wide / 29-action observation contract.

The task named in the brief, ``...-Tennis-Ball-Juggle``, is the 105-wide /
31-action plate-frame task.  It cannot consume the deployed observation: the
export declares ``base_ang_vel, projected_gravity, joint_pos, joint_vel, actions,
command, ball_hist_pelvis`` with 29 actions, which is this task's actor group
verbatim and 9 numbers wider than the other one's.  The selected task is the base
task of that family, not a staged rung, because a stage only moves the ball
stream (injected here, verbatim), the resets (overridden here) and the reward set
(dropped here).
"""

BALL_PARK_POSITION = (100.0, 0.0, 5.0)


@dataclass(frozen=True)
class StepRecord:
    """Per-frame evidence, in the order the frames were stepped."""

    joint_pos: np.ndarray  # (n, 31) state the observation was built from
    joint_vel: np.ndarray  # (n, 31)
    base_pos: np.ndarray  # (n, 3) pelvis body position
    base_quat: np.ndarray  # (n, 4) pelvis body attitude, wxyz
    ang_vel: np.ndarray  # (n, 3) as the gyro sensor reported it
    up_vector: np.ndarray  # (n, 3) as the framezaxis sensor reported it
    observation: np.ndarray  # (n, 112) what the policy was given
    raw_action: np.ndarray  # (n, 29) what the policy returned
    target: np.ndarray  # (n, 31) what the pipeline emitted this tick
    applied_target: np.ndarray  # (n, 31) what the actuators were given (target - delay)
    ctrl: np.ndarray  # (n, 31) what the actuators were actually given
    ball_contact: np.ndarray  # (n,) racket-ball contact seen in the step
    ball_pos: np.ndarray  # (n, 3) simulated ball centre, world frame
    wall_s: np.ndarray  # (n,) wall time spent per step


def build_env(
    device: str = "cuda:0",
    seed: int = 0,
    right_arm_measured: bool = False,
    joint_damping: dict[str, float] | None = None,
    joint_stiffness: dict[str, float] | None = None,
    gravity_direction: tuple[float, float, float] | None = None,
):
    """Build the tennis task with randomization, terminations and rewards removed.

    ``right_arm_measured`` installs the measured right-arm damping (kd 4.74 / 4.78 / 4.38 /
    3.90 on shoulder pitch/roll/yaw and elbow) instead of the symmetric vendor 3.0.  The
    measured-right-arm campaign trained against those gains, and they exist precisely because
    the simulator's joints are much less damped than the robot's: without them the sim arm is
    faster than the arm the policy learnt on.

    ``joint_damping`` replaces every joint's damping with that value and leaves ``kp`` alone.
    It exists because the robot applies the damping the exported policy declares (its
    ``joint_damping`` metadata), which for this export is not the vendor table: the right arm
    carries the measured 4.74 / 4.78 / 4.38 / 3.90 there.  It replaces the whole table, so it
    wins over ``right_arm_measured``; ``run_replay.py`` refuses that combination instead of
    silently picking one.

    ``joint_stiffness`` overrides ``kp`` for the named joints only, on top of whatever
    ``joint_damping``/``right_arm_measured`` set.  A gain sweep needs it because the export's
    metadata carries only damping: kp otherwise always comes from the task's actuator table.
    Every other joint keeps the task's kp.

    ``gravity_direction`` replaces the direction of the gravity the physics integrates, keeping
    the configured magnitude (``cfg.sim.mujoco.gravity``, shipped ``(0, 0, -9.81)``).  It is set
    through the simulation config BEFORE the model is compiled, because the compiled warp model
    holds its own copy of the option block and the CUDA graphs capture its address.  ``None``
    keeps the shipped ``-z``.
    """
    import mjlab.tasks  # noqa: F401  (populates the registry)
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.tasks.registry import load_env_cfg

    cfg = load_env_cfg(TASK_ID, play=True)
    if gravity_direction is not None:
        direction = np.asarray(gravity_direction, dtype=np.float64)
        norm = float(np.linalg.norm(direction))
        if not np.isfinite(norm) or abs(norm - 1.0) > 1e-9:
            raise ValueError(f"gravity direction {direction.tolist()} is not a unit vector")
        magnitude = float(np.linalg.norm(np.asarray(cfg.sim.mujoco.gravity, dtype=np.float64)))
        cfg.sim.mujoco.gravity = tuple(float(value) for value in direction * magnitude)
        print(
            f"[sim] gravity {cfg.sim.mujoco.gravity} (magnitude {magnitude:g} kept, direction "
            f"{np.round(direction, 9).tolist()})",
            flush=True,
        )
    if joint_stiffness is not None:
        entity = cfg.scene.entities["robot"] if hasattr(cfg.scene, "entities") else cfg.scene.robot
        rows = apply_joint_gains(entity, joint_stiffness, joint_damping)
        print(
            f"[sim] joint gains overridden on {len(rows)} groups "
            f"(kp x{len(joint_stiffness)}, kd {'x' + str(len(joint_damping)) if joint_damping else 'unchanged'})",
            flush=True,
        )
    elif joint_damping is not None:
        entity = cfg.scene.entities["robot"] if hasattr(cfg.scene, "entities") else cfg.scene.robot
        rows = apply_joint_damping(entity, joint_damping)
        print(f"[sim] contract joint damping installed on {len(rows)} groups", flush=True)
    elif right_arm_measured:
        from mjlab.asset_zoo.robots.agibot_x2.right_arm_measured import (
            apply_right_arm_measured_servo,
        )

        entity = cfg.scene.entities["robot"] if hasattr(cfg.scene, "entities") else cfg.scene.robot
        applied = apply_right_arm_measured_servo(entity)
        print(f"[sim] measured right-arm servo installed: {applied}", flush=True)
    cfg.scene.num_envs = 1
    if cfg.scene.terrain is not None:
        cfg.scene.terrain.num_envs = 1
    cfg.seed = seed
    cfg.auto_reset = False
    cfg.events = {}
    cfg.terminations = {}
    cfg.rewards = {}
    cfg.metrics = {}
    return ManagerBasedRlEnv(cfg=cfg, device=device)


def _tensor(env, values):
    import torch

    return torch.as_tensor(
        np.asarray(values, dtype=np.float32), device=env.device
    )


def apply_joint_damping(
    robot_cfg, damping_by_joint: dict[str, float]
) -> list[tuple[tuple[str, ...], float, float]]:
    """Backwards-compatible wrapper: damping only, stiffness untouched."""
    return apply_joint_gains(robot_cfg, None, damping_by_joint)


def apply_joint_gains(
    robot_cfg,
    stiffness_by_joint: dict[str, float] | None,
    damping_by_joint: dict[str, float] | None,
) -> list[tuple[tuple[str, ...], float, float]]:
    """Write ``damping_by_joint`` into the robot's position actuators, in place.

    ``BuiltinPositionActuatorCfg`` carries one ``(stiffness, damping)`` pair for every target
    of the group, and the shipped layout crosses the sides for the arms, so a per-joint table
    cannot be expressed in it.  Each group is therefore rebuilt as one group per joint it
    targets, in the order it already resolved to (the model's joint order), which leaves the
    compiled actuator list in the same order.  ``stiffness`` and every other field are copied
    unchanged: only the damping comes from the argument.

    ``stiffness_by_joint`` overrides ``kp`` for the joints it names and leaves the group's own kp
    for the rest; ``damping_by_joint`` does the same for ``kd``.  Either may be ``None``.

    Returns one ``(target_names_expr, kp, kd)`` row per group written, for reporting.

    Raises:
        ValueError: if a group resolves to no supplied joint, or if a supplied joint is
            claimed by other than exactly one group, which would leave its gain unsourced.
    """
    from mjlab.actuator import BuiltinPositionActuatorCfg

    articulation = deepcopy(robot_cfg.articulation)
    if articulation is None:
        raise ValueError("the robot config has no articulation to modify")

    stiffness_by_joint = dict(stiffness_by_joint or {})
    damping_by_joint = dict(damping_by_joint or {})
    if not stiffness_by_joint and not damping_by_joint:
        raise ValueError("no joint gains supplied")
    names = tuple(dict.fromkeys([*stiffness_by_joint, *damping_by_joint]))
    rows: list[tuple[tuple[str, ...], float, float]] = []
    rebuilt: list[BuiltinPositionActuatorCfg] = []
    for group in articulation.actuators:
        if not isinstance(group, BuiltinPositionActuatorCfg):
            raise TypeError(
                f"the joint damping table needs position actuator groups, got "
                f"{type(group).__name__}"
            )
        joints = [
            name
            for name in names
            if any(re.fullmatch(pattern, name) for pattern in group.target_names_expr)
        ]
        if not joints:
            raise ValueError(
                f"actuator group {group.target_names_expr} matches none of the {len(names)} "
                "supplied joints"
            )
        for joint in joints:
            split = replace(
                group,
                target_names_expr=(joint,),
                stiffness=float(stiffness_by_joint.get(joint, group.stiffness)),
                damping=float(damping_by_joint.get(joint, group.damping)),
            )
            rebuilt.append(split)
            rows.append((split.target_names_expr, split.stiffness, split.damping))

    owners = {name: 0 for name in names}
    for group in rebuilt:
        for name in names:
            if any(re.fullmatch(pattern, name) for pattern in group.target_names_expr):
                owners[name] += 1
    wrong = {name: count for name, count in owners.items() if count != 1}
    if wrong:
        raise ValueError(
            f"these joints are claimed by other than one actuator group: {wrong}"
        )

    articulation.actuators = tuple(rebuilt)
    robot_cfg.articulation = articulation
    return rows


def actuator_joint_order(env) -> tuple[np.ndarray, tuple[str, ...]]:
    """Map each actuator index to the entity joint index it drives."""
    import mujoco

    model = env.sim.mj_model
    names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        for i in range(model.nu)
    ]
    joint_index = {name: i for i, name in enumerate(env.scene["robot"].joint_names)}
    indices = []
    for name in names:
        # mjlab prefixes actuator names with the entity name: "robot/<joint>".
        joint = name.split("/", 1)[1] if "/" in name else name
        indices.append(joint_index[joint])
    return np.array(indices), tuple(names)


def plant_gains(env, joint_names: tuple[str, ...]) -> dict[str, tuple[float, float]]:
    """``kp``, ``kd`` per joint, read back from the compiled position actuators.

    A MuJoCo ``position`` actuator stores ``-kp`` in ``biasprm[:, 1]`` and ``-kd`` in
    ``biasprm[:, 2]``, so the table states what the physics is given rather than what a
    configuration asked for.
    """
    joint_indices, _ = actuator_joint_order(env)
    model = env.sim.mj_model
    kp = -np.asarray(model.actuator_biasprm[:, 1], dtype=np.float64)
    kd = -np.asarray(model.actuator_biasprm[:, 2], dtype=np.float64)
    names = env.scene["robot"].joint_names
    by_joint = {
        names[joint_indices[actuator]]: (float(kp[actuator]), float(kd[actuator]))
        for actuator in range(len(joint_indices))
    }
    missing = [name for name in joint_names if name not in by_joint]
    if missing:
        raise ValueError(f"the compiled scene has no actuator for {missing}")
    return {name: by_joint[name] for name in joint_names}


def reset_state(
    env,
    joint_pos: np.ndarray,
    joint_vel: np.ndarray,
    base_pos: np.ndarray,
    base_quat_wxyz: np.ndarray,
    base_ang_vel: np.ndarray,
    hold_joint_ids: np.ndarray,
    base_lin_vel: np.ndarray | None = None,
    ball_pos_world: np.ndarray | None = None,
    reset_data: bool = False,
) -> None:
    """Write the recorded state, and the ball, then refresh derived data.

    ``base_lin_vel`` is the pelvis linear velocity in the world frame, written into the free
    joint's root state.  ``None`` writes zero, which is the old behaviour and is what a branch
    uses when the record has no usable pelvis position to difference.

    ``ball_pos_world`` places the ball at that world position at rest instead of parking it far
    away.  The caller supplies a position already rotated out of the pelvis frame, because the
    recorded observation is pelvis-relative and only the caller knows the base attitude.

    ``reset_data`` clears the simulation data first, so the previous state's solver warm start
    and contact history cannot reach the state written here.  One environment reused for many
    independent episodes needs it; a freshly built environment does not.
    """
    import torch

    ids = torch.arange(1, device=env.device)
    robot = env.scene["robot"]
    ball = env.scene["ball"]
    if reset_data:
        env.sim.reset(env_ids=ids)
    root = _tensor(
        env,
        np.concatenate(
            [
                base_pos,
                base_quat_wxyz,
                np.zeros(3) if base_lin_vel is None else base_lin_vel,
                base_ang_vel,
            ]
        ).reshape(1, 13),
    )
    robot.write_root_state_to_sim(root, env_ids=ids)
    robot.write_joint_state_to_sim(
        _tensor(env, joint_pos).reshape(1, -1),
        _tensor(env, joint_vel).reshape(1, -1),
        env_ids=ids,
    )
    # The two head joints are outside the action space, so nothing rewrites their
    # target during the episode (see ``reset_head_pose``).  Without this they would
    # be dragged to 0 rad by their own PD.  The measured pose is what the
    # engagement blend starts from, so it is also the right seed here.
    robot.set_joint_position_target(
        _tensor(env, joint_pos[hold_joint_ids]).reshape(1, -1),
        joint_ids=torch.as_tensor(hold_joint_ids, device=env.device),
        env_ids=ids,
    )
    # A seeded ball starts AT REST: the recorded first frame has the ball resting on the plate, so
    # a differentiated velocity would only add mocap noise to a zero.
    ball_park = BALL_PARK_POSITION if ball_pos_world is None else np.asarray(ball_pos_world, float)
    ball.write_root_state_to_sim(
        _tensor(
            env,
            np.concatenate(
                [ball_park, np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(6)]
            ).reshape(1, 13),
        ),
        env_ids=ids,
    )
    env.scene.write_data_to_sim()
    env.sim.forward()
    env.sim.sense()


def read_state(env) -> dict[str, np.ndarray]:
    """The five simulator quantities the actor's proprioception needs."""
    robot = env.scene["robot"]
    return {
        "joint_pos": robot.data.joint_pos_biased[0].cpu().numpy().astype(np.float64),
        "joint_vel": robot.data.joint_vel[0].cpu().numpy().astype(np.float64),
        "base_pos": robot.data.root_link_pos_w[0].cpu().numpy().astype(np.float64),
        "base_quat": robot.data.root_link_quat_w[0].cpu().numpy().astype(np.float64),
        "ang_vel": env.scene["robot/imu_ang_vel"]
        .data[0]
        .cpu()
        .numpy()
        .astype(np.float64),
        "up_vector": env.scene["robot/imu_upvector"]
        .data[0]
        .cpu()
        .numpy()
        .astype(np.float64),
    }


def ball_position(env) -> np.ndarray:
    """The simulated ball's centre in the world frame."""
    return (
        env.scene["ball"]
        .data.root_link_pos_w[0]
        .cpu()
        .numpy()
        .astype(np.float64)
    )


def place_ball(env, centre_world: np.ndarray) -> float:
    """Write the ball's root state at `centre_world`, at rest.  Returns the reseat error."""
    import torch

    ids = torch.arange(1, device=env.device)
    centre = np.asarray(centre_world, dtype=np.float64)
    env.scene["ball"].write_root_state_to_sim(
        _tensor(env, np.concatenate([centre, np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(6)]).reshape(1, 13)),
        env_ids=ids,
    )
    env.scene.write_data_to_sim()
    env.sim.forward()
    env.sim.sense()
    return float(np.linalg.norm(ball_position(env) - centre))


def ball_radius(env) -> float:
    """The ball's collision radius, from the compiled geometry (static, so it is safe to read)."""
    import mujoco

    geom = mujoco.mj_name2id(env.sim.mj_model, mujoco.mjtObj.mjOBJ_GEOM, "ball/ball_collision")
    return float(env.sim.mj_model.geom_size[geom][0])


def seed_ball_on_plate(env, upward=(0.0, 0.0, 1.0)) -> dict:
    """Put the ball on the string bed, touching it, at rest.

    The recorded first frame puts the ball 4 mm from the PLATE CENTRE, which for a 32.7 mm
    ball means the centre is inside the 1.5 mm bed: a penetration the solver resolves with
    the bed's stiff `solref` on the very first step.  Surface contact is the physical
    statement of "resting on the racket", so this seeds the centre one radius along the bed's
    own normal instead, taken from the compiled collision geometry rather than the chain file.
    """
    import mujoco
    import torch

    model = env.sim.mj_model
    data = env.sim.mj_data
    bed = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "robot/string_bed")
    if bed < 0:
        raise SystemExit("no robot/string_bed geom in the compiled scene")
    ball_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball/ball_collision")
    radius = float(model.geom_size[ball_geom][0])
    # The bed is a box whose thickness axis is its local x, so its face normal is xmat[:, 0].
    xmat = data.geom_xmat[bed].reshape(3, 3)
    normal = np.array(xmat[:, 0], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    if normal @ np.asarray(upward, dtype=np.float64) < 0.0:
        normal = -normal
    centre = np.array(data.geom_xpos[bed], dtype=np.float64) + radius * normal
    ids = torch.arange(1, device=env.device)
    env.scene["ball"].write_root_state_to_sim(
        _tensor(env, np.concatenate([centre, np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(6)]).reshape(1, 13)),
        env_ids=ids,
    )
    env.scene.write_data_to_sim()
    env.sim.forward()
    env.sim.sense()
    gap = float(np.linalg.norm(ball_position(env) - centre))
    return {"centre_world_m": centre.tolist(), "normal_world": normal.tolist(), "radius_m": radius,
            "bed_centre_world_m": np.array(data.geom_xpos[bed], dtype=np.float64).tolist(),
            "reseat_error_m": gap}


def foot_penetration(env) -> float:
    """Deepest foot-sphere bottom below z = 0, in metres (negative = above)."""
    import mujoco

    model = env.sim.mj_model
    names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
        for i in range(model.ngeom)
    ]
    ids = [
        i
        for i, name in enumerate(names)
        if name.startswith(("robot/left_foot", "robot/right_foot"))
    ]
    xpos = env.sim.data.geom_xpos[0].cpu().numpy()
    radius = float(model.geom_size[ids[0], 0])
    return float(xpos[ids, 2].min() - radius)


class TargetDelayFifo:
    """The queue between computing a joint target and applying it.

    ``ticks`` is the number of control ticks of delay.  The queue starts full of
    ``initial_target``, which is what the actuator already holds when the episode begins, so
    the first ``ticks`` steps apply that target instead of an invented one.
    """

    def __init__(self, ticks: int, initial_target: np.ndarray):
        self.ticks = int(ticks)
        if self.ticks < 0:
            raise ValueError(f"target delay cannot be negative, got {self.ticks} ticks")
        self._queue: deque[np.ndarray] = deque(
            [np.asarray(initial_target, dtype=np.float64).copy() for _ in range(self.ticks)]
        )

    def push(self, target: np.ndarray) -> np.ndarray:
        """Queue one freshly computed target and return the one applied this tick."""
        if self.ticks == 0:
            return target
        self._queue.append(np.asarray(target, dtype=np.float64).copy())
        return self._queue.popleft()


def run_closed_loop(
    env,
    frames: int,
    observation_fn: Callable[[dict, int, np.ndarray], np.ndarray],
    policy: Callable[[np.ndarray], np.ndarray],
    mapper: Callable[[np.ndarray], np.ndarray],
    action_joint_indices: np.ndarray,
    sim_default_joint_pos: np.ndarray,
    action_scale: np.ndarray,
    heartbeat: Callable[[int, int], None] | None = None,
    heartbeat_every: int = 100,
    delay_ticks: int = 0,
    initial_target: np.ndarray | None = None,
    initial_previous_action: np.ndarray | None = None,
    target_projection: Callable[[np.ndarray, np.ndarray, np.ndarray], np.ndarray] | None = None,
) -> StepRecord:
    """Step the environment once per externally supplied observation.

    ``observation_fn(state, frame, previous_action)`` is the only source of the
    policy's input; the environment never builds one.  ``mapper`` is the deploy
    controller's target pipeline, so what the actuators are given is the target the
    robot was given, not the raw policy target.

    ``delay_ticks`` applies each emitted target that many ticks after it was computed, through
    a FIFO of control ticks; the queue is seeded with ``initial_target``, the pose the
    actuator held at engagement.  ``initial_previous_action`` seeds the actor's ``actions``
    term, which is zero at the start of an engagement and the recorded action of the row
    BEFORE the branch's first row when the branch is cut out of the middle of a lane.

    ``target_projection(target, joint_pos, joint_vel)`` is the last step of the deploy path, run
    after the target is finalised and before the delay queue: the actuator ceiling of
    ``deploy_policy.TorqueLimiter``, which needs the same measured state the controller reads.
    ``None`` keeps the pre-ceiling behaviour.
    """
    import torch

    robot = env.scene["robot"]
    actuator_joints, _ = actuator_joint_order(env)
    commanded = np.zeros(len(robot.joint_names), dtype=bool)
    commanded[action_joint_indices] = True
    hold_joint_ids = np.nonzero(~commanded)[0]
    sim_default = np.asarray(sim_default_joint_pos, dtype=np.float64)
    previous_action = (
        np.zeros(len(action_joint_indices), dtype=np.float64)
        if initial_previous_action is None
        else np.asarray(initial_previous_action, dtype=np.float64)
    )
    if delay_ticks and initial_target is None:
        raise ValueError("a target delay needs the initial target to seed the FIFO with")
    delay = TargetDelayFifo(
        delay_ticks,
        np.zeros(len(robot.joint_names), dtype=np.float64)
        if initial_target is None
        else initial_target,
    )

    record: dict[str, list] = {key: [] for key in StepRecord.__dataclass_fields__}
    for frame in range(frames):
        state = read_state(env)
        observation = observation_fn(state, frame, previous_action)
        record["joint_pos"].append(state["joint_pos"])
        record["joint_vel"].append(state["joint_vel"])
        record["base_pos"].append(state["base_pos"])
        record["base_quat"].append(state["base_quat"])
        record["ang_vel"].append(state["ang_vel"])
        record["up_vector"].append(state["up_vector"])

        started = time.monotonic()
        raw_action = policy(observation)[0].astype(np.float64)
        target = mapper(raw_action)
        if target_projection is not None:
            target = target_projection(target, state["joint_pos"], state["joint_vel"])
        applied = delay.push(target)
        # The environment's action term re-derives the same target from its own
        # default pose, so hand it the action that reproduces the applied target.
        sim_action = (applied[action_joint_indices] - sim_default[action_joint_indices])
        sim_action = sim_action / action_scale
        # The two head joints are outside the action space, so their target has to
        # be written here.  It is the applied target, not the bare hold pose: the
        # engagement blend moves them too, and the pipeline is what the robot was
        # commanded with.
        robot.set_joint_position_target(
            _tensor(env, applied[hold_joint_ids]).reshape(1, -1),
            joint_ids=torch.as_tensor(hold_joint_ids, device=env.device),
            env_ids=torch.arange(1, device=env.device),
        )
        env.step(_tensor(env, sim_action).reshape(1, -1))
        record["wall_s"].append(time.monotonic() - started)

        record["observation"].append(observation)
        record["raw_action"].append(raw_action)
        record["target"].append(target)
        record["applied_target"].append(applied)
        record["ctrl"].append(
            env.sim.data.ctrl[0].cpu().numpy()[np.argsort(actuator_joints)]
        )
        found = env.scene["bat_ball_contact"].data.found
        record["ball_pos"].append(ball_position(env))
        record["ball_contact"].append(
            float(np.any(found.cpu().numpy())) if found is not None else 0.0
        )
        previous_action = raw_action
        if heartbeat is not None and (
            frame % heartbeat_every == 0 or frame == frames - 1
        ):
            heartbeat(frame, frames)

    return StepRecord(
        **{
            key: np.array(value)
            for key, value in record.items()
            if key in StepRecord.__dataclass_fields__
        }
    )
