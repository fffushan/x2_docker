# X2 recorded-command replay

A small offline diagnosis tool. One robot runs physics from recorded commands.
A translucent blue ghost displays the recorded joint pose. The ghost cannot affect physics.
No policy inference runs. The tool publishes no live ROS commands.

## Quick start

Run on the host from `x2_docker`.
Python needs `numpy` and `mujoco` (the local version is 3.3.7).
Optional `--plots` needs `matplotlib`.

```bash
cd /home/agiuser/projects/x2_docker
python3 analysis/replay_controller/replay.py \
  /home/agiuser/data/20261007T062252Z_12-teacher \
  --episode inc009_first --out logs/replay/inc009_first
```

The named episodes are `inc009_first`, `inc010_first`, `inc010_repeat`, and `inc011`.
The bundled episode file applies only to `20261007T062252Z_12-teacher`.
Use `--episodes FILE` for another episode file, or select a time window:

```bash
python3 analysis/replay_controller/replay.py CAPTURE \
  --start 2.701925671 --end 3.201925671 --headless --plots --out logs/replay/short-window
```

Start/end values are seconds from the first bag message. They are not reference frames.
The default start is the first time with all joint state and command streams available.
The default end is the capture end. Recorded gaps hold the previous sample.
Use an episode window to avoid controller-restart gaps in a whole capture.

### Controls

| Key | Function |
|---|---|
| Space | Pause/resume |
| R | Restart the selected window |
| O | Toggle overlay/side-by-side |
| `[` / `]` | Decrease/increase display speed |
| Close window | Save the current replay and exit |

The viewer stays open at the end for inspection or restart.
After restart, saved data represents the latest replay only.
GUI pauses and speed changes do not change the physics timestep.

Options:

- `--headless`: run without a viewer.
- `--overlay`: start with overlapping robots.
- `--speed 0.5`: show half-speed playback.
- `--delay-ms 5`: add 5 ms to the command path only.
- `--base-height 0.66`: set the assumed initial pelvis height in metres.
- `--base-velocity VX VY VZ WX WY WZ`: set initial free-joint velocity.
  Linear velocity is world-frame m/s. Angular velocity is body-frame rad/s.
- `--imu none`: use identity base orientation instead of the pelvis IMU.
- `--model SCENE.xml`: select a different model. The implementation assumes the X2 floating-base torque-motor layout.
- `--output-hz 100`: set saved sample rate. Physics keeps the model timestep.
- `--plots`: save an all-joint position comparison.
- `--out DIR`: select the output directory. Existing files with the same names are replaced.

## Single-frame response mode

This mode has no GUI. It starts from one recorded state frame, holds one command
sample per group, and compares simulation with the next recorded state frame.
PD feedback still uses the simulated q/dq during physics substeps.
Later recorded commands are ignored for this one transition.

```bash
python3 analysis/replay_controller/replay.py \
  /home/agiuser/data/20261007T062252Z_12-teacher \
  --single-frame --episode inc009_first --frame 100 \
  --out logs/replay/inc009-frame100
```

`--frame 100` means the zero-based offset in the recorded **leg state** stream.
Counting starts at the first leg state at or after the episode start (or `--start`).
It is not a policy frame or a motion-reference frame.
Use `--frame-group arm`, `waist`, or `head` to select another frame clock.
The endpoint is the next strictly later state timestamp on that clock.
Other group states use sample-and-hold. The JSON shows whether each group actually updated.

The tool simulates the measured interval, not an assumed 20 ms policy period.
For this bag the leg interval is usually approximately 2 ms.
It uses full model physics steps plus a fractional final step to match the endpoint exactly.
The log records the interval and that fractional step.

The mode uses measured joint q/dq and pelvis orientation at the starting frame.
Initial angular velocity uses the recorded pelvis gyro when available.
Initial linear velocity remains zero unless `--base-velocity` is supplied.
Base height remains an estimate or an explicit `--base-height` value.
The original whole-window replay defaults are unchanged.

Output is printed and saved to `single_frame.json` and `single_frame.csv`.
Each joint row includes initial q/dq, predicted and recorded next q/dq,
changes from the initial values, response errors, and the held command fields.
The JSON also includes source sample times/ages and initialization assumptions.
No plot, GUI, or acceptance verdict is generated.

A short interval can produce a small position error even with a velocity-response mismatch.
Inspect velocity errors, state sample ages, and whether hardware issued another command in the interval.
Those factors and missing base/actuator state limit causal conclusions.

Small mode check: `python3 analysis/replay_controller/test_single_frame.py`.

## Input formats

The loader accepts:

1. Capture root with `analysis/series.npz` and `analysis/summary.json`.
2. Prepared analysis directory, or its `series.npz` file.
3. Raw ROS 2 bag directory, or capture root with `bag/metadata.yaml`.

Prepared data needs no ROS. It uses the existing native analyzer format.
Raw decoding needs ROS 2 Humble and AimDK message types. It reads the whole bag.
For the supplied capture, use the prepared data on the host.

To prepare another capture, run the existing analyzer in a ROS-enabled environment:

```bash
source /opt/ros/humble/setup.bash
# Source the workspace that supplies aimdk_msgs.
python3 analysis/native_capture/analyze_bag.py CAPTURE --out CAPTURE/analysis
```

`summary.json` supplies the prepared time origin and joint names.
Raw loading uses bag metadata for the time origin.
The existing prepared analyzer derives its origin from decoded joint/IMU streams.
If another bag starts with a different topic, check its metadata origin before using bag-relative episode times.
The supplied capture starts with an IMU sample, so these origins agree.

## Physics and data

The default model is the unchanged vendor `lx2501_3_t2d5/model_info/scene.xml`.
The standalone loop uses software proportional–derivative (PD) control:

```text
torque = effort + stiffness * (target_position - simulated_position)
                + damping * (target_velocity - simulated_velocity)
```

It uses recorded position, velocity, effort, stiffness, and damping by joint name.
It holds the latest group sample at each physics step. Limits come from the model.
The vendor model uses a 1 ms timestep. No lag fitting or time warp is applied.
This emulates the documented command semantics, not the complete vendor application.
Vendor transport, filters, control modes, and hidden actuator behavior are not reproduced.
Exact vendor-application parity is **not measured**.

Joint positions and velocities start from held measured samples.
The pelvis IMU entry is named `torso` for the supplied hardware capture family.
The `chest` IMU measures the upper torso, not the floating base.
IMU-to-pelvis frame alignment is an assumption.

Initial base XY and velocity are zero unless velocity is supplied.
Base height defaults to the measured-pose foot geometry touching the floor.
This is an estimate, not measured hardware height.
The ghost has fixed base position and recorded base orientation.
It does not reconstruct hardware global travel, base height, or contact state.

## Output

- `replay.npz`: relative replay time, capture time, named simulated/measured joint positions and velocities,
  simulated base position/quaternion, and recorded base quaternion where available.
- `joint_errors.csv`: per-joint root mean square error (RMSE) and mean absolute error.
- `summary.json`: source, initialization assumptions, replay duration, missing inputs, and metrics.
- `joints.png`: optional all-joint position comparison.

Errors are simulated minus measured values on the saved simulation-time grid.
Measured values use sample-and-hold. There is no fitted clock offset.
A GUI closed early produces a partial result with `completed_window=false`.

**Interpretation:** this measures response differences under stated initial conditions.
A match does not prove a policy fault. A mismatch does not prove a model fault.
Recorded commands stop responding to the simulated state after it diverges.

## Small checks and implementation plan

```bash
python3 analysis/replay_controller/test_data.py
```

The small check covers held samples and the prepared example capture when present.
No deployment gate or broad test suite is used.

Plan: [`../../docs/plan/PLAN-replay-controller.md`](../../docs/plan/PLAN-replay-controller.md).
