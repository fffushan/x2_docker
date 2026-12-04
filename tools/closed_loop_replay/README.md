# Closed-loop replay of a hardware tennis run in the training simulator

Replays one recorded a+t lane frame by frame inside the mjlab X2 tennis task.  The
ball observation is copied verbatim out of the log; the other six observation terms
come from the simulator's own state; the deployed ONNX policy is run outside the
environment; and the deploy controller's target pipeline turns the action into the
joint target the physics is given.  The simulated joint trajectory is then compared
with the robot's recorded one.

The purpose is a straight comparison of the two trajectories, not a policy verdict.

## Run

The simulator is built from mjlab, so the mjlab interpreter is required:

```sh
/home/agiuser/projects/mjlab/.venv/bin/python \
  tools/closed_loop_replay/run_replay.py \
  --run-dir /home/agiuser/data/robot234_runs/20261111T041336Z
```

`per_joint.csv` reports `first_divergence_frame` as -1 when the joint never
exceeded the 0.05 rad threshold over the whole lane.

Artifacts default to `<run-dir>/closed_loop_replay/`: `per_joint.csv`,
`per_frame.csv`, `trajectories.npz`, `joint_compare.png`, `report.json`, and
`validation_report.json` when `--validation-only` is used.  `--frames N` replays a
prefix; the tool prints a heartbeat every `--heartbeat-every` frames.

Tests: `tests/test_closed_loop_replay.py` (also needs the mjlab interpreter, and
skips when the recorded run is absent).

## What is replayed, and how

The lane is the contiguous block of rows whose `true_observation_width` is 112, one
row per recorded control tick.  It is bounded by the `policy_switch` and `latch`
events; the tool records both offsets in `report.json`.

Per frame `k`:

1. the 112-wide actor input is assembled.  `base_ang_vel`, `projected_gravity`,
   `joint_pos`, `joint_vel` come from the simulator's IMU and joint state;
   `actions` is the policy's own previous action from this replay; `command` is the
   recorded value (zero throughout this lane); `ball_hist_pelvis` is the recorded
   `obs100..111`, verbatim, including the two all-zero frames at the start.
2. the export is run on that vector with onnxruntime, on the CPU.
3. the action becomes a target exactly as the deploy controller builds it:
   `default_joint_pos + action * action_scale` for the 29 commanded joints and the
   operator hold pose for the two head joints, then the 0.5 s engagement blend and
   the 2 rad/s target slew limit with the seven exempt right-arm joints.  All of it
   is read from the export's metadata and from
   `config/hardware/x2_tennis_mocap_hardware.yaml`; see `deploy_policy.py`.
4. the environment's own action term is given the action that reproduces that
   emitted target, so the actuators receive what the robot was given
   (`report.json: actuator_target_check` measures the difference).

   The emitted target also goes through the deploy controller's actuator torque
   ceiling; see the section below.
5. `env.step()` runs the task's 1 ms physics for the task's decimation of 20.

The environment's observation group is **not** in the loop: nothing is read back
from `env.observation_manager`.  The simulator is driven by an externally supplied
observation, which is what makes the ball term verbatim.

## The actuator torque ceiling, and `--no-torque-limit`

The training plant clamps every actuator to its URDF effort limit on every physics
step.  The deploy controller did not, so a policy could ask for far more torque than
the motor has (a measured run asked 141 N.m of a 24 N.m right shoulder yaw).  The
controller now publishes the position that produces exactly the limit instead
(`command_composition.h:ApplyTorqueLimit`), and this replay models that: the emitted
target is projected after it is finalised and before the transport-delay queue.

Per joint, with `p` the emitted position, `q`/`qd` the measured joint position and
velocity, `kp`/`kd` the published gains and `lim` the joint's effort limit:

```
tau = kp*(p - q) - kd*qd
p'  = q + (clamp(tau, -lim, +lim) + kd*qd) / kp      when |tau| > lim
```

The damping term moves with the setpoint, so `p'` is not `q + lim/kp`.  A joint is
left alone when it publishes no stiffness (`kp <= 0`: a locked head joint, damping
mode), when it has no limit or the limit is negative or not finite, or when an input
is not finite.

Because `kd*qd` sits inside the limit too, a joint whose `kd` is large against its
ceiling binds on velocity alone: above `|qd| = lim/kd` the position loop becomes a
velocity damper that moves the setpoint by `kd*qd/kp`.  With the exported tennis
gains the tightest joint is the wrist pitch/roll pair (`kd` 2, 4.8 N.m, so 2.4 rad/s);
the knee needs 24 rad/s (`kd` 5, 120 N.m).

* The limits are the flagship URDF ratings.  `deploy_policy.urdf_effort_limits()`
  reads `mjlab.asset_zoo.robots.agibot_x2.x2_constants.X2_ACTUATOR_GROUPS` when
  mjlab is importable and otherwise the local copy in `deploy_policy.py`;
  `tests/test_torque_limit.py` asserts the two tables are equal.
* The gains are `expected_gains`: the export's kp/kd times `gain_multiplier`.
* `report.json: torque_limit` states whether the ceiling was on, its N.m range and the
  per-joint table.

**What this does and does not reproduce.**  The simulated plant already clamps the
same torque, and the projection is exact at the limit, so on a saturated joint the
plant applies the same force as before.  A run recorded **with** the controller clamp
reproduces under the default: the same emitted target, the same trajectory.  A run
recorded **before** the clamp carries over-limit `tgt`/`pub` values on the saturated
joints; replaying it with the clamp on models the NEW controller, and its
simulated-vs-recorded difference is not a reproduction of that run.  Use
`--no-torque-limit` for such a run.

`--no-torque-limit` disables the projection and restores the pre-ceiling emitted
target byte for byte.  Validation B is unaffected either way: it measures the
recorded run's own action mapping against the recorded `tgt`.

## Initial state

From the first lane frame: the 31 measured joint angles and velocities, the pelvis
attitude from the logged IMU quaternion, zero base linear velocity, and the logged
gyro for the base angular velocity.  The base height is computed, not assumed: the
sole-plane forward kinematics of `tools/racket_chain.json` (the same chain
`tools/racket_orientation.py` uses) rotated by the recorded attitude puts the lowest
sole contact point on z = 0.  For this run that is 0.66830 m; the model's own
default standing root state is 0.66984 m, and the deepest foot sphere ends up
1.1 mm below the floor.

The ball is parked at (100, 0, 5) m.  It still falls and lands under gravity, but no
contact with the robot is geometrically possible, and the run reports zero
racket-ball contact frames.

Four configuration groups are removed before the environment is built, and none
touches the physics path: `events` (all domain randomization and all resets, so the
rollout is the nominal model rather than a draw from a distribution),
`terminations` (a reset would compare later frames against a state the robot never
visited), `rewards`/`metrics` (unused), and `auto_reset`.

## The two validations

Both run first and print before anything is simulated.

**A — observation builder.**  The 100 non-ball values are rebuilt from the recorded
joint and base state and differenced against the recorded `obs0..99`, per term.
Three negative controls (a joint order rotated by one, the action taken from the
same row instead of the previous one, a zeroed gyro block) show that the same test
rejects a wrong mapping.

The residual is not float dust, and the tool reports it as it is.  The recorder
takes two board snapshots per row -- one when the observation is built, one when the
row is written -- so a fast signal differs between them by the sub-millisecond HAL
update in between.  The evidence that this is timing and not layout: the exact-value
fraction is 20.5 % for joint position and 54.0 % for joint velocity (a scale or order
error cannot produce bit-identical values), the residual grows with the recorded
action age, and `command`/`ball_hist_pelvis` compare exactly because they are copied.

**B — action mapping.**  The export is run on the recorded 112-wide observation and
the resulting target is differenced against the recorded `tgt` and `pub`, per joint.

## What this does not model

* The recorded lane spans 1264 control ticks but has 1226 rows, so 38 ticks have no
  row.  The replay advances one pipeline tick per row and is therefore one tick out
  of phase after each skipped tick; this is visible as a one-slew-step residual on
  the affected frames.
* The simulation runs at exactly 20 ms per control step; the robot's ticks averaged
  20.62 ms.  The replay is therefore about 3 % short of the real clock over the lane.
* Foot and ground friction, contact parameters, actuator saturation, servo delay and
  the real ground's compliance are the simulator's, not the robot's.
* The two head joints are outside the action space and are only held; their export
  gains happen to match the simulator's, but nothing here checks head behaviour.
* The export's `default_joint_pos` is rounded to three decimals, so it differs from
  the simulator's default pose by at most 5.0e-4 rad; the target is built with the
  export's value, which is what the robot used.
* The ball is not simulated: nothing about the ball's physical response is tested,
  only how the policy reacts to the recorded ball input.
