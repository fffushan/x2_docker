# native_capture — Stage A: native controller capture and analysis

Read-only capture and analysis of the X2's **native** motion controller, used to derive the
profiles our hardware controller needs (see [`../../HARDWARE_CONTROLLER_DESIGN.md`](../../HARDWARE_CONTROLLER_DESIGN.md) §6).

The tools subscribe to HAL/MC topics and publish only on our own `/x2_capture/*` channels. They
never command a joint, never change the system mode, and never stop a native process.

**One deliberate exception:** `x2_mode_switch.py` *does* change the robot's motion mode, because
native mode changes are what the capture needs and the PS5/`rc` source is not always available. It
is operator-run, one explicit transition (or one explicitly requested sequence) per invocation, and
nothing in the capture or analysis path calls it. Read its header before using it.

## Tools in this directory

| file | runs on | does |
|---|---|---|
| `x2_capture.sh` | PC2 | record the agreed topic set, operator/automatic markers, manifest, hashes |
| `x2_sim_capture.sh` | workstation host | run rosbag2 inside `x2-humble` and record simulation HAL/IMU/odometry streams; no host ROS required |
| `system_state_poller.py` | PC2 | republish `GetSystemState`/`GetMcAction` as a 1 Hz JSON timeline |
| `mode_automarker.py` | PC2 | poll `GetMcAction` and write a marker on every mode *change* (read-only) |
| `x2_mode_switch.py` | PC2 | **command** a native mode change via `SetMcAction` (not read-only) |
| `emit_hardware_profile.py` | workstation | turn an analysis dir into the runtime's `config/hardware/x2_native_profile.yaml` |
| `analyze_bag.py` | either | report, `summary.json`, `x2_native_profile.yaml`, CSVs, `series.npz` |

## Measured profiles (2026-09-15, firmware release-lx2501_3_t3d5-soc1-v1.1.4)

One capture of the native controller switched through its documented chain
(`DAMPING_DEFAULT → PASSIVE_DEFAULT → JOINT_DEFAULT → STAND_DEFAULT → DAMPING_DEFAULT`, twice),
245 s / 1.13 M messages / 711 MB, produced all three profiles for all 31 joints and is now wired
into the hardware runtime:

```bash
./analyze_bag.py ~/x2_capture/20260915T141139Z_native_joint_stand
./emit_hardware_profile.py \
  --analysis logs/native_capture/20260915T141139Z_native_joint_stand/analysis \
  --out ../../x2_controller/x2_rl_deploy_controller/config/hardware/x2_native_profile.yaml
```

Operational notes from that session:

- **Mode switching is posture-gated.** `SetMcAction` refuses `JOINT_DEFAULT` from a damped robot
  with `status=2 code=4 "can not set JOINT_DEFAULT from posture: 5, only LieFaceUp/LieFaceDown/
  Stand allowed"`. Going through `PASSIVE_DEFAULT` first is what works, matching the documented
  chain; posture itself cannot be commanded (posture control was removed in AimDK v0.8.0).
- `mode_switch.jsonl` (from `x2_mode_switch.py --log`) is the audit trail: every transition with
  the controller's own response text.
- The vendor's `JOINT_DEFAULT → STAND_DEFAULT` transition is a hard target step (knee 0.31-0.46 rad
  in ~100-150 ms, peak ~10 rad/s, ~0.07 rad overshoot), so our min-jerk + slew trajectory is
  deliberately gentler than the native controller.

## Where things run

| Step | Where | Why |
|---|---|---|
| `x2_capture.sh` (record, markers, mode timeline) | robot, PC2 | the topics live there |
| `analyze_bag.py` (report, `x2_native_profile.yaml`) | robot **or** the `x2-humble` container | needs ROS python + the AimDK message package |

The analyzer finds its environment itself (it re-executes via `source /opt/ros/humble/setup.bash`
plus the AimDK prebuilt package), so it can be run straight from a plain shell on either machine.
`--aimdk-prebuilt PATH` overrides the search.

## Simulation capture from the host

The workstation does not need a ROS installation. `x2_sim_capture.sh` delegates every ROS command
through `docker exec` into the configured already-running container, and refuses to start or restart
a container. It sources `/opt/ros/humble` and
the built workspace (`$HOME/ws/install/setup.bash` by default) inside the already-running
`x2-humble` container. Override the workspace with `X2_SIM_WORKSPACE_SETUP`; override the
container with `X2_CONTAINER`. The default output is `logs/sim_capture/`, mounted in the
container as `/work/x2_docker/logs/sim_capture/`.

Start the simulator and controller with their normal workflow first. From a host terminal, run the
recorder before pressing the tracking key:

```bash
cd ~/projects/x2_docker/analysis/native_capture
./x2_sim_capture.sh check
./x2_sim_capture.sh start --label tennis-001-sim --duration 70
./x2_sim_capture.sh mark "controller:tracking-start"
# run the simulation; add more marks as needed
./x2_sim_capture.sh stop                 # automatic stop also finalizes cleanly
./x2_sim_capture.sh info logs/sim_capture/<UTC>_tennis-001-sim
```

### Record the measured-state lane (2026-10-14)

`start_harness.sh` starts the simulated sensors: a fake UWB built from the simulator's own ground
truth with the noise measured on the real device, and the root-state estimator.  A simulation
capture can therefore carry the estimator's inputs and outputs, which the robot profile does not
list.  Pass them explicitly -- the tool refuses an optional topic that arrives without its type:

    ./x2_sim_capture.sh start --label sim-estimator-state --duration 30 \
      --optional-topic /x2_root_state/odometry=nav_msgs/msg/Odometry \
      --optional-topic /x2_root_state/diagnostics=std_msgs/msg/String \
      --optional-topic /aima/hal/sensor/uwb/pose=nav_msgs/msg/Odometry \
      --optional-topic /x2_sim/uwb_truth=nav_msgs/msg/Odometry

`--out-dir` pins the destination; relative paths resolve from the repository root.  Verified
2026-10-14 14:23 (+08) against a running harness: 16 topics, joint states 34 232 (~1000 Hz),
odometry 17 118 (~500 Hz), the fake UWB and the diagnostics 34 each (1 Hz), one
`/x2_capture/event` marker, and the joint *command* topics at 0 -- correct, because no controller
was running.

An earlier note claimed this tool's `ros2 topic list` preflight hung in this container and left a
fail-closed registry with no reconcile path.  That did **not** reproduce on 2026-10-14: `check`
passes with the simulator up, and the CLI answers `ros2 topic list` in 0.44 s.

The preflight proves that `aimdk_msgs/msg/JointCommandArray` and
`aimdk_msgs/msg/JointStateArray` can be imported and serialized in the selected runtime; a graph
name alone is not accepted as typesupport. Recording uses one anchored regex and **never passes
`--all`**. Discovery remains enabled, so publishers that appear after `start` are retained. The
required default set is every command/state topic for the limb groups `leg`, `waist`, and `arm`,
plus pelvis (`torso`) IMU and odometry. Head command/state, chest IMU, common state, `/rosout` and the
marker are optional. `/rosout` is retained as intentional runtime context with type
`rcl_interfaces/msg/Log`; it is not a HAL channel. A simulator without a head or chest publisher is
valid; unsupported optional `McCommonState` is reported in the manifest and omitted from the regex.
Add or override required
channels with repeated `--required-topic TOPIC[=package/msg/Type]` or
`X2_SIM_REQUIRED_TOPICS`. Final `ros2 bag info` counts must be positive for every required topic;
a recorder PID or a graph subscription alone is never success.

`manifest.json` preserves the start label, UTC/wall/monotonic stamps, selected workspace and
runtime typesupport, regex, required/optional contract, graph snapshot, process identities and
options. It is atomically updated at stop with actual topic counts, missing required channels,
bag-info status, finalization status, stable-file hashes and errors. `--force` only accepts an
empty directory without `bag/`; it never deletes an existing recording. `stop` exits non-zero and
leaves raw data in place when a required channel is absent, bag info fails, an owned process cannot
be stopped, or files keep changing. Repeating stop on a finalized capture is a no-op.

The owned `harness_watch.log` sidecar is JSONL sampled from `/tmp/x2_hook_state` (override with
`X2_SIM_HARNESS_STATE`). Each row contains wall and monotonic clocks plus the raw simulator state;
it does not claim contact/slip or policy identity. An optional controller diagnostic trace can be
copied explicitly with `--trace-dir PATH` (or `--trace-path PATH`). The recorder recognizes the
controller's `x2_inference_trace` metadata/JSONL schema, reports missing/empty/unverified,
rotation or truncation honestly, and only makes it required when `--require-trace` is supplied. It
does not treat an arbitrary CSV or the old `/tmp/x2_obs.csv` convention as an inference trace.
The chest `sensor_msgs/msg/Imu` bytes are preserved verbatim. In the prior offline analysis, all
17,607 chest gyro/accel triplets equaled quaternion `[w,x,y]`; that relationship's semantics remain
unvalidated, so the recorder does not synthesize or repair chest fields.
The recorder never publishes HAL commands, releases the harness, starts/stops the simulator, or
launches the controller.

For a ROS-free regression pass (real Python child processes and signal handlers, fake ROS runner,
private temporary directories):

```bash
python3 analysis/native_capture/test_x2_sim_capture.py
```

The isolated real-ROS synthetic smoke is intentionally separate from ordinary tests. It may use an
already-available image only with a unique `--network none`/private-IPC test container, read-only
message-package mounts and a correctly bound runner; it must publish only synthetic HAL/IMU/odom
streams inside that namespace. Do not use the live simulator/controller or host-network publishers.

## Deploy to the robot

```bash
scp -r native_capture agi@<robot>:/home/agi/x2_policy_deploy/     # or anywhere outside ~/aimdk*
```

The robot's login environment does **not** expose `aimdk_msgs`, and `ros2 bag record` cannot
subscribe to a topic whose typesupport it cannot resolve. The capture script therefore points
`AMENT_PREFIX_PATH`/`LD_LIBRARY_PATH`/`PYTHONPATH` at the vendor prebuilt message package
(`~/aimdk/src/aimdk_msgs/prebuilt_aarch64`) instead of building the message package inside the
shared SDK tree. Override with `X2_AIMDK_PREBUILT` if yours lives elsewhere.

## D5 root pose (`/aima/hal/sensor/uwb/pose`)

The diffusion controller needs a root position and velocity. The robot has no hardware root
velocity, so the UWB pose is the position anchor. It is in the core list and is therefore
recorded by every capture.

Measured on the robot, 2026-10-11 (+08):

| Property | Value |
| --- | --- |
| Type | `nav_msgs/msg/Odometry` (ROS base type, always decodable) |
| Publisher | `/soc1_hal_uwb2875` |
| `header.frame_id` | `world_uwb` |
| `child_frame_id` | `torso_link` |
| Rate | ~1.0 Hz (0.86-1.13 s intervals, std 0.083 s over 11 messages) |
| `twist` | all zero, measured while the robot moved |
| Orientation | yaw only (z/y/z components ~0 apart from yaw) |
| `z` of the position | -1.48 m, so the axis direction and origin need confirmation |

Consequences to keep in mind while planning the estimator:

- 1 Hz cannot drive a 20 ms control loop. A plain finite difference of this topic returns a
  staircase with about one second of latency and the quantisation of the source.
- The velocity estimate must be produced by fusion with a faster signal (IMU, joint kinematics) or
  by a filter, and it must be qualified against a reference before use.
- `analyze_bag.py` records the rate and gaps of every topic in the inventory, but it currently
  decodes only its known streams, so this pose payload is not yet written to `series.npz` or the
  CSVs. The decode lands with the velocity study.

`--with-optional` also matters here: `/aima/mc/leg_odometry` is a second root and velocity
candidate. It is silent while the robot sits in Ready, so a capture taken in that posture proves
nothing about it.

## Workflow

```bash
cd ~/x2_policy_deploy/native_capture

./x2_capture.sh check                      # types, topics, disk, current system mode
./x2_capture.sh start --label damping      # begin a capture
./x2_capture.sh damping                    # mark native damping (equivalently: mark "native:damping")
./x2_capture.sh standing                   # mark native standing
./x2_capture.sh move-start                 # mark a native movement
./x2_capture.sh move-stop
./x2_capture.sh stop                       # finalize bag + manifest + hashes
python3 analyze_bag.py ~/x2_capture/<dir>  # report.md, summary.json, x2_native_profile.yaml
```

`--with-optional` also records leg odometry / locomotion velocity / power state.
It records `/x2_root_state/odometry` and `/x2_root_state/diagnostics` when the D5 root-state estimator
runs. Start the estimator before `x2_capture.sh check --with-optional` and `start --with-optional`.
The estimator topics stay optional so a native-only capture does not fail when the estimator is absent.
`--compress` uses zstd (`~3-4x` smaller, needs the zstd plugin on whatever reads it).
Captures land in `~/x2_capture/<UTC>_<label>/` (`X2_CAPTURE_ROOT` overrides).

Capture at least one segment per native mode: **damping**, **standing**, and a small **movement**.
The markers label the segments; without them the analyzer cannot attribute commands to a mode and
the damping/standing profiles stay empty.

## Outputs

In `<capture>/analysis/`:

| File | Contents |
|---|---|
| `report.md` | topic inventory, joint identity, marker segments, native command profiles, commanded-vs-measured error, reported-velocity checks, IMU validity, mode timeline, error codes, WARN flags |
| `summary.json` | the same numbers, machine-readable |
| `x2_native_profile.yaml` | native damping and standing command profiles per joint — the source for our latched stop and `JOINT_DEFAULT` gains |
| `series.npz` | full-rate float32 series (skip with `--no-npz`) |
| `csv/*.csv` | decimated wide tables (`--csv-hz`, default 100 Hz) |

`x2_capture.sh stop` also writes `manifest.json` (firmware, AimDK version, start/stop, topics,
bag SHA-256) and `bag_info.txt`.

The analyzer reports facts and raises WARN flags; it deliberately does not decide pass/fail.

## What this already established on the real robot (2026-09-15)

From a 32.8 s capture of the robot at rest, analyzed with these tools:

| Finding | Value | Consequence |
|---|---|---|
| `JointState.name` populated | **yes**, all groups (leg 12, waist 3, arm 14, head 2) | the controller can map joints by name, not by fixed index |
| Joint command rate | 504.7 Hz receive / **500.0 Hz header** | matches the 500 Hz design assumption |
| Joint state rate | 503.9 Hz receive / **500.0 Hz header** | the documented 1000 Hz is not what this firmware does — plan for 500 Hz |
| Head command / state | 100.0 Hz / 333.3 Hz | head is slower than the limbs |
| Torso IMU | ~505 Hz, `frame_id=base_link`, quaternion norm 1.0000 | usable at the rate the policy expects |
| IMU quaternion vs accelerometer | mean 0.05°, p95 0.10° (16k quasi-static samples) | validates deriving `projected_gravity` from the quaternion |
| Largest gap | one ~337 ms stall, on every firmware topic, all within 0.10 s | a recording-side startup stall, not a firmware stall |
| `/aima/mc/common/state` | 10 Hz, `action_desc=PASSIVE_DEFAULT` | decodable and useful as mode context |

Timing caveat: the inventory uses bag **receive** times, which include recording overhead; the
`Publisher timing vs recorder timing` table also shows header-stamp timing. The controller's
watchdog sees receive times *in its own process*, so only a robot-side observe-only run (Stage D)
can size the sensor timeout.

## Limitations and gotchas

- **Undecodable firmware topics.** The prebuilt snapshot has 299 interfaces and lacks several the
  firmware publishes (`SmSystemState`, `DcuMonitorData`, `ModuleInfo`, `McRLDebug`, `McBodyPose`).
  They are deliberately absent from `topics.txt`: `ros2 bag record` cannot subscribe to them.
  `/aima/sm/system_state` is worked around by polling `GetSystemState` and republishing JSON on
  `/x2_capture/system_state`.
- **Markers need a running capture.** `ros2 topic pub --once` waits for a matching subscription, so
  markers only deliver while the recorder subscribes. Every `mark` is timeout-guarded and reports
  if it could not deliver.
- **The mode poller advertises the marker topic** so its type is resolvable before any marker is
  sent. Its own cadence (~2 Hz, with ~0.9 s stalls while a service call is outstanding) is a
  property of our tool, not the robot.
- **Recorder startup.** Expect one large gap at the very beginning of every bag, on every topic.
  The report calls this out explicitly so it is not mistaken for a firmware stall.
- **DDS log noise.** Fast DDS logs participant matching to stderr; the script redirects external
  command output to `$X2_CAPTURE_QUIET_LOG` (default `/tmp/x2_capture_noise.log`).
- **JPEG-free by design.** Only the listed topics are recorded; no camera or point-cloud topics.
- **`stop` is required** to finalize metadata and hashes. If it is killed, the bag is still
  readable but the manifest stays in `starting` phase.
- **Failure cleanup.** If `start` fails after launching the poller, an EXIT trap removes it, so no
  stray process is left on the shared robot.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `Output folder ... already exists` | rosbag2 refuses an existing `bag/`; `stop` and re-run, or use `--force` with a new label |
| `type not usable: ...` in `check` | the prebuilt package is not exposed; set `X2_AIMDK_PREBUILT` |
| `topic not currently published` | firmware is not publishing it in the current mode, or the name changed |
| `marker ... not delivered` | no capture is running (the recorder is the subscriber) |
| `error: rosbag2_py is unavailable` | source `/opt/ros/humble/setup.bash`, or run inside the `x2-humble` container |
| `native damping profile is empty` | no `native:damping` marker in the capture; re-record with markers |
| Analysis is slow on the robot | run it in the container instead: copy the bag, then `docker exec x2-humble ... python3 analyze_bag.py <dir>` |

## Self-test

`analyze_bag.py --selftest` exercises every analysis path on synthetic data (no ROS, no bag, no
robot) and writes to `--out`:

```bash
docker exec x2-humble bash -lc 'cd /work/x2_docker/analysis/native_capture && python3 analyze_bag.py --selftest'
```
