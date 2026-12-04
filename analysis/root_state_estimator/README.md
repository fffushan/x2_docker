# Root-state estimator (planar EKF, offline prototype)

Combines the 1 Hz UWB planar pose with the 500 Hz torso IMU into a root
state for the X2 D5 diffusion controller. Fresh finite UWB x/y is the position
reference. The IMU predicts between UWB updates. The root state supplies
measured-state history tokens; velocity and frame rotation remain estimates.

Dependencies: numpy only. No ROS is imported by the filter.

## Files

| File | Purpose |
| --- | --- |
| `planar_ekf.py` | the filter: `[px, py, vx, vy, bax, bay, psi]` |
| `test_planar_ekf.py` | synthetic ground-truth tests, 9 tests, no input data needed |
| `extract_bag_streams.py` | capture to `.npz`; needs ROS 2 with `nav_msgs` and `sensor_msgs` |
| `validate_level1.py` | Level 1 harness: preflight, scans, smoothness, convergence |
| `root_state_kf_node.py` | the runtime ROS 2 node: subscribes to the sensors, publishes the state |
| `replay_capture.py` | replays an extracted capture onto the ROS topics, for testing |
| `check_kf_node.py` | checks the node's output against the offline filter |
| `run_node_test.sh` | runs the node against a replay in the container, no robot needed |
| `diagnose_frame_offset.py` | filter-free scan over the frame offset |
| `diagnose_attitude.py` | recorded against gyro-integrated attitude, and lag search |
| `plot_velocity.py` | the velocity figure, five panels |

## Run the offline validation

```bash
python3 test_planar_ekf.py                                   # no data needed
python3 extract_bag_streams.py --bag <capture> --out streams.npz
python3 validate_level1.py --streams streams.npz --out level1
python3 plot_velocity.py --streams streams.npz --out velocity.png
python3 diagnose_frame_offset.py --streams streams.npz       # frame-offset scan
python3 diagnose_attitude.py --streams streams.npz           # recorded vs gyro attitude
```

Inside the `x2-humble` container the capture must live under `/work` (that is,
under `~/projects`), because only that tree is mounted.

## Run the node on the robot

```bash
source /opt/ros/humble/setup.bash
python3 root_state_kf_node.py                 # defaults, see --help for all options
```

Subscribes:

| Topic | Type | QoS |
| --- | --- | --- |
| `/aima/hal/imu/torso/state` | `sensor_msgs/msg/Imu` | best effort, 500 Hz |
| `/aima/hal/imu/chest/state` | `sensor_msgs/msg/Imu` | best effort, 500 Hz, lever arm only |
| `/aima/hal/sensor/uwb/pose` | `nav_msgs/msg/Odometry` | best effort + transient local, 1 Hz |

Publishes:

| Topic | Type | Rate | Content |
| --- | --- | --- | --- |
| `/x2_root_state/odometry` | `nav_msgs/msg/Odometry` | 50 Hz | root position `x`, `y`; root velocity `vx`, `vy`; yaw and yaw rate; covariances from the filter |
| `/x2_root_state/diagnostics` | `std_msgs/msg/String` | 1 Hz | JSON: counts, `psi`, bias, `ready`, NIS, uncertainties |

`header.stamp` is the newest IMU sample, not the node clock, so a consumer
aligns the state with the sensor streams.  `pose.position.z`, `roll`, and `pitch`
are not estimated: height has no absolute source, and roll and pitch should come
from the IMU attitude. Their covariances are set to `1e6` to say so.
The `ready` flag means the filter is initialized, has integrated an IMU sample, and has
finite state and covariance. Frame-offset uncertainty does not gate readiness.
The controller still checks receipt age, sensor age, finite fields, timestamp
ordering, and fresh diagnostics. This change does not prove frame accuracy.

Fresh finite UWB updates are never rejected because they disagree with IMU
prediction. Each correction anchors root x/y to UWB x/y minus the current
rotated sensor offset. Velocity, bias, and frame rotation receive the filter
correction. NIS (normalized innovation squared) and residuals are diagnostic only.
The old 25-fold covariance-inflation recovery is removed.

Position can step when the 1 Hz UWB measurement corrects accumulated IMU error.
UWB noise and the estimated frame/offset error still affect root position.
This policy treats UWB as authoritative; it does not independently validate UWB
as physical ground truth. UWB does not supply measured velocity or root height.

The deprecated `--ready-psi-sigma` option is accepted but does not gate readiness.

Run the node for one hour, then stop it with Ctrl-C.  It prints a summary.

## Test the node without the robot

```bash
./run_node_test.sh orchestration/level1-root-state-estimator-20261011/streams.npz /tmp/node-test
```

This starts the node in the `x2-humble` container, replays the capture onto the
sensor topics at real-time pacing, and compares the published state with the
offline filter. Historical result on the 2026-10-11 capture, **before the
UWB-authoritative update**:

| Check | Result |
| --- | --- |
| Output rate | 50.00 Hz, publish interval p50 20.00 ms |
| IMU samples | 51477 received, 0 skipped |
| UWB samples | 112 received, 10 dropped as stale, 0 duplicate |
| Updates | 101 applied, 7 gate rejections, 2 escapes, identical to the offline run |
| Frame offset | +40.658 deg against +40.599 deg offline |
| Bias | 0.00717, 0.00175 `m/s^2` against 0.00718, 0.00174 offline |
| Position against offline | RMS 0.013 m |
| Velocity against offline | RMS 0.006 m/s, 0.057 m/s max in the quiet phases |

`SPEED=5 ./run_node_test.sh ...` replays five times faster as a smoke test.  The
numerical agreement then loosens to about 2 m, because at five times real time a
20 ms scheduling delay moves a UWB update by 100 ms of capture time, near where
the filter sits at its stability edge.

The command's exit code is the checker's exit code, and every run writes
`container_rc` in the output directory from an EXIT trap:

```
exit=<container exit> stage=<phase> checker_rc=<code|unset> node=<node-alive|node-gone>
```

So a non-zero exit can always be attributed: `stage` names the phase that was
running, `checker_rc` the checker's own result, and `node` the node's liveness at
that moment.  A missing file would mean the container never started.

The harness itself is tested without ROS by
`bash analysis/tests/tooling/test_root_state_node_test.sh`, which mocks `docker`
and `python3` and asserts the recorded status and the propagated exit codes.

## Design points the measurements forced

- **The UWB sensor is not on the root.** The message says `torso_link`, the
  sensor is on the chest, and the chest tilts up to 67 deg relative to the pelvis
  in the recorded capture. The measurement model removes a rotated lever arm, and
  the lever arm is rotated with the chest attitude by default.
- **`position.z` in the UWB message is an unwrapped yaw in degrees, not a
  height.** The message is planar.
- **The accelerometer bias lives in the sensor frame.** Modelling it in the world
  frame diverges on a rotating robot.
- **Fresh UWB is authoritative when IMU prediction disagrees.** Large residuals
  stay diagnostic. They do not reject the update or inflate the entire covariance.
- **Initialization, not frame confidence, gates readiness.** The estimator reports
  frame uncertainty, and consumers still reject stale or invalid state.
- **UWB corrections can cause position steps.** The controller packs position and
  velocity differences over 8 rows (0.16 s). Hardware step effects are not measured.

## Status

Historical Level 1 evidence below applies to the earlier residual-gated filter,
not validation of the new UWB-authoritative update.

Level 1 passed on synthetic ground truth (9/9). On the recorded capture the
filter is consistent at rest and in slow motion and inconsistent during fast
motion. The limit is the IMU propagation, not the filter: its error is 0.24 m per
second in slow motion and 0.78 m per second during fast motion, against a UWB
position noise of 0.05 m. The velocity estimate is therefore measurement-limited
at about 0.06 m/s (p95) at rest.

Full evidence: `../../orchestration/2026-10-11/LEVEL1-ROOT-STATE-ESTIMATOR-20261011.md`.
