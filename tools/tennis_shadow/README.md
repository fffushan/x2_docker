# Tennis ball measurement publisher (`tools/tennis_shadow`)

A single-file rclpy node that produces the ball estimate the controller consumes.  It **reads the
simulator** and adds the measurement model; it runs no physics and loads no scene.

```
system simulator (one robot, one racket, one ball)
      │  shim/bandhook.c, X2_BALL_SNAPSHOT: ball centre + pelvis / head_pitch_link /
      │  tennis_racket poses, written at every mj_step into a 232-byte seqlock packet
      ▼
tennis_shadow_node.py: compose the camera pose from the head pose and the fixed mount, rotate
      the ball into the optical frame, then apply the training stream: sample at 200 Hz, emit on
      the drawn schedule with jittered latency and stalls, add noise and the optional camera-frame
      bias, stamp with the CAPTURE time
      ▼
/x2/tennis/ball_camera   (+ /x2/tennis/ball_plate_truth with --debug-truth)
```

It is a stand-in for a perception process, not a model of the ESS estimator.  One measured part of
that estimator can be injected: a constant camera-frame offset, see
[`bias_mm`](#systematic-error-of-the-ess-bias_mm).

Two designs are possible here and only one is safe.  A publisher that re-simulates the ball in
its own copy of the scene can disagree with the scene: a hold latch that is open in the
simulator and closed in the copy makes the published ball sit on the racket while the real ball
is on the floor, and the policy then cannot catch what it cannot see.  That happened.  Reading
the simulator removes the possibility, so there is exactly one ball.

```
tools/tennis_shadow/
  tennis_shadow_node.py         the rclpy node: packet reader + measurement model
  shadow_core.py                sample ring, stream schedule, noise, frame math, replay clock
                                (no rclpy, no mujoco)
  publisher.json                shipped stereo publisher parameters
  publisher_162_measured.json   the stereo stream measured on `.162`
  publisher_162_ess_error.json  that stream plus the measured ESS offset and scatter
  publisher_mocap_replay.json   opt-in replay publisher parameters
  replay_data/                  measured replay fixture, format check and provenance
  tests/test_tennis_shadow.py   pytest: no ROS, no mujoco, no simulator
  README.md                     this file
```

Measured cost: 0.25 ms of CPU per capture at 200 Hz (0.79 ms max) in the container, which is
about 0.05 ms per published frame, plus the ROS publish call.  It was 13-24 ms per publish when
the node stepped its own 1 ms physics.

## Install

Nothing beyond the image is needed any more: `numpy` and `rclpy` are in it, and the node no
longer imports `mujoco`.  Earlier revisions required a `mujoco==3.3.7` install into `~/.local`;
if it is still installed, it is unused by this node.

## Run

The node needs one thing from outside: a live `X2BallState` packet.  `sim.sh` exports
`X2_BALL_SNAPSHOT=/tmp/x2_ball_state.bin` to the simulator, the shim inside it writes the packet
at every `mj_step`, and `start_harness.sh --tennis` starts this node with that path.

`start_harness.sh --tennis` owns the publisher: it **stops any publisher already running** (exact
match on this script's path in `/proc/<pid>/cmdline`, never a bare pidfile), then starts a new one
with `--config tools/tennis_shadow/publisher.json`.  Nothing is reused, so a config edit always
takes effect.  Manually:

```bash
./x2-dev.sh run 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=0 && \
  python3 /work/x2_docker/tools/tennis_shadow/tennis_shadow_node.py \
    --config /work/x2_docker/tools/tennis_shadow/publisher.json'
```

`debug_truth` in the config (on in the shipped file) additionally publishes the plate-frame
position of the same sample, with the same stamp and no noise.

`--help` and `--check` need no ROS at all.  `--check` reads one coherent packet and prints it,
which is the quickest way to answer "is the simulator publishing?":

```bash
docker exec x2-humble python3 /work/x2_docker/tools/tennis_shadow/tennis_shadow_node.py \
  --check --ball-state /tmp/x2_ball_state.bin
# step=53983 sim_time=53.9810 wall_ns=... valid=0xf
#   ball     = (0.536120, -0.005765, 1.482883)
#   pelvis   = (0.023221, 0.008588, 0.639693) quat (0.999522, ...)
#   head     = (0.014328, -0.005927, 1.192652)
#   racket   = (-0.124055, -0.173731, 0.697640)
```

There is no rehearsal mode without a simulator any more: the ball comes from the simulator, by
design.  The measurement model itself (the ring, the schedule, noise, frames) is still covered
by `tests/test_tennis_shadow.py`, which needs neither ROS nor MuJoCo.

## Topics and QoS

| topic | type | direction | QoS |
| --- | --- | --- | --- |
| `/aima/hal/joint/{leg,waist,arm,head}/state` | `aimdk_msgs/msg/JointStateArray` | in | BEST_EFFORT, KEEP_LAST 1, VOLATILE |
| `/aima/hal/odom/state` | `nav_msgs/msg/Odometry` | in | BEST_EFFORT, KEEP_LAST 1, VOLATILE |
| `/x2/tennis/ball_camera` | `geometry_msgs/msg/PointStamped` | out (stereo mode) | BEST_EFFORT, KEEP_LAST 1, VOLATILE |
| `/x2/sim/mocap/frames` | `std_msgs/msg/String` (JSON, both bodies) | out (mocap replay only) | BEST_EFFORT, KEEP_LAST 1, VOLATILE |
| `/x2/tennis/ball_plate_truth` | `geometry_msgs/msg/PointStamped` | out (optional) | BEST_EFFORT, KEEP_LAST 1, VOLATILE |

The simulator's publishers are all BEST_EFFORT; a RELIABLE subscriber receives nothing.  The
controller subscribes to the ball topic with `SensorDataQoS().keep_last(1)`, so a BEST_EFFORT
depth-1 publisher is compatible with it.  The node uses no IMU topic.

`ball_camera` carries the ball centre in the stereo camera optical frame (`+x` right, `+y`
down, `+z` forward), in metres, with `header.frame_id =
ken_stereo_left_rectified_optical` (the frame the controller's header documents).  The
controller does not validate the frame id; it converts the point itself.

`ball_plate_truth` carries the same sample in the plate frame (the `tennis_racket` body axes,
origin at the centre of the plate's top surface, `frame_id = plate`), with the same stamp and no
noise.  It exists only with `--debug-truth`; the controller never
subscribes to it.

### Stamps

Every published message carries the wall-clock time at which the sample it carries was
**captured**, not the time of the publish call.  The sample is the true ball position at
`now - latency`, so a publish-time stamp would under-report its age by the whole latency; the
controller feeds that age to the policy as the fourth number of each ball-history slot, and
training fits the policy to exactly the capture-to-observation age.

The stamps are therefore NOT forced forward.  A jittered latency can return a frame captured
before the one just published, and the controller refuses a capture stamp that is not strictly
newer than the last it accepted.  The publisher skips such a frame and counts it (`late-frame`
in the 5 s line) rather than publishing a stamp it knows will be refused.  Training instead keeps
the three largest capture steps, so this is a real controller difference, not a modelling choice;
it costs about 6 % of the frames at the shipped draw.

The ring is indexed by `time.monotonic_ns()`, never by the wall-clock stamp, so a backward
wall-clock step cannot replay a stale sample or silence the stream.

## Measured hardware stream (`.162`, 2026-11-23 15:42)

`publisher_162_measured.json` is the profile that reproduces the stereo stream measured on the
robot, not the training condition.  Source: run `20261123T074230Z` on `.162` (policy
`p4-bed30`, `4643aa54`), 2.08 s of unbroken ball tracking after engagement.  It is a different
test, not a tuning step: it changes the ball stream the policy was trained on.

| quantity | measured on `.162` | this profile |
| --- | --- | --- |
| published rate while tracked | 24.0 Hz (50 updates in 2.08 s) | 24.0 Hz net |
| interval p50 / max | 42 ms / 87 ms | 39 ms / 84 ms |
| stamp age at the receiver | p10 103 / p50 123 / p90 157 ms | p10 104 / p50 128 / p90 146 ms |
| stalls | 6 gaps of 61-87 ms in 50 acquisitions | 10 % of acquisitions, 20-45 ms extra |
| noise | not measured | unchanged from the training stream |

`rate_hz` is 25.5 rather than 24.0 because `stall_prob` buys the gaps back: the drawn stalls cost
about 1.5 Hz, so the delivered rate lands at 24.0 Hz.

```
BALL_PUBLISHER_CONFIG=/work/x2_docker/tools/tennis_shadow/publisher_162_measured.json \
  ./start_harness.sh --tennis
```

## Systematic error of the ESS (`bias_mm`)

`bias_mm` adds a constant offset, one value per axis, to the point published on
`/x2/tennis/ball_camera`.  It is added in the **camera optical frame** of the topic (`+x` right,
`+y` down, `+z` forward), after the plate-frame noise draw has been rotated into that frame, and
**not** to `ball_plate_truth`: the truth topic stays the error-free sample, so the difference
between the two topics is the whole injected measurement error.  A negative value is allowed; the
signs below are the ones measured.

It is a systematic term, not a noise width: it does not average out over samples.  Its default is
`[0, 0, 0]`, which is the training condition.  Set it when the run must reproduce the measured
estimator offset instead of the training stream.

`publisher_162_ess_error.json` is `publisher_162_measured.json` with exactly two keys changed:
`noise_mm` `[18, 18, 30]` and `bias_mm` `[33, 28, 10]`.  Source: ESS minus mocap during tennis,
`/home/agiuser/data/robot162_runs/rec_20261123T204622/analysis/REPORT.md`, tennis window n=1056,
camera-frame mean **+33/+28/+10 mm** and camera-frame SD **18/18/30 mm**.

```
BALL_PUBLISHER_CONFIG=/work/x2_docker/tools/tennis_shadow/publisher_162_ess_error.json \
  ./start_harness.sh --tennis
```

Two limits of that profile:

- `noise_mm` holds uniform **half-widths**, so 18/18/30 give standard deviations of
  10.4/10.4/17.3 mm, not the measured 18/18/30 mm.  Half-widths that would reproduce the measured
  SD are 31.2/31.2/52.0 mm.  The file ships the values stated above; change `noise_mm` when the
  scatter itself must match the measurement.
- The measured numbers are one 42 s window on one robot, and the report does not separate mount,
  ball-pivot, stereo-geometry and time errors.  The offset is a measured total, not a mechanism.

`bias_mm` is refused with `--fixed-ball` (a perfect input has no measurement error) and with
`--mocap-replay` (that mode publishes world-frame bodies and uses no camera frame, so a
camera-frame offset cannot be applied there).

## Parameters

The table below describes the stereo profile, `tools/tennis_shadow/publisher.json`.
For replay-specific keys, see [Motion-capture replay prototype](#motion-capture-replay-prototype-opt-in).
`start_harness.sh --tennis` passes the selected profile with `--config`.  Precedence is **command line >
config file > built-in default**: argparse leaves a covered option as `None` when it was not
typed, so a one-off run overrides one value without editing the file, and a key in neither place
falls back to the default in the table below.  An unknown key, a wrong shape or an empty string
is refused at load - a typo must not leave a parameter at its default while the file appears to
set it.

The model the node actually runs is printed in its log, not just stated in the launch command:

```
publish /x2/tennis/ball_camera at 15.0 Hz, latency 40.0-140.0 ms per sample, noise half-widths
10.0/10.0/15.0 mm (plate x/y/z), bias +0.0/+0.0/+0.0 mm (camera x/y/z), motion noise off,
stall 10% of 100-200 ms, capture 200 Hz, seed 0, frame_id=ken_stereo_left_rectified_optical
debug truth: /x2/tennis/ball_plate_truth (plate frame, same sample and stamp, noise-free)
```

| config key | command-line flag | default | meaning |
| --- | --- | --- | --- |
| `ball_state` | `--ball-state` | `/tmp/x2_ball_state.bin` | the simulator's ball packet (`X2_BALL_SNAPSHOT`, written by the shim every `mj_step`) |
| `rate_hz` | `--rate-hz` | `15.0` (or `MIN MAX`) | acquisition interval; one number or a range drawn per acquisition |
| `latency_ms` | `--latency-ms` | `[40, 140]` | age of each published sample, drawn per sample |
| `stall_prob` | `--stall-prob` | `0.1` | probability per acquisition that the NEXT one is delayed by a stall |
| `stall_ms` | `--stall-ms` | `[100, 200]` | stall length, drawn per stall |
| `capture_hz` | `--capture-hz` | `200.0` | rate at which the packet is sampled; must exceed `rate_hz`, else the latency is quantised |
| `noise_mm` | `--noise-mm` | `[10, 10, 15]` | uniform noise half-width per plate axis (x shaft, y width, z normal) [mm], one draw per published sample |
| `bias_mm` | `--bias-mm` | `[0, 0, 0]` | constant systematic offset added to the camera-frame point (x right, y down, z forward) [mm]; not noise, and not applied to the truth topic (see the `bias_mm` section) |
| `motion_noise_gain` | `--motion-noise-gain` | `0.0` | image-plane sigma per m/s of camera speed (see the motion-noise section) |
| `motion_noise_cap_mm` | `--motion-noise-cap-mm` | `150.0` | cap on that sigma |
| `motion_depth_noise_gain` | `--motion-depth-noise-gain` | `0.0` | depth sigma per m/s; a magnitude match, not a mechanism |
| `motion_depth_noise_cap_mm` | `--motion-depth-noise-cap-mm` | `150.0` | cap on that sigma |
| `seed` | `--seed` | `0` | seed of the latency, rate, stall and noise draws |
| `topic` | `--topic` | `/x2/tennis/ball_camera` | camera-frame output topic; the controller config names the same string |
| `frame_id` | `--frame-id` | `ken_stereo_left_rectified_optical` | `header.frame_id` of the camera point (recorded; the maths is chosen by the source, not by this string) |
| `debug_truth` | `--debug-truth` | `true` | also publish the plate-frame truth |
| `truth_topic` | `--truth-topic` | `/x2/tennis/ball_plate_truth` | plate-frame truth topic |
| `cpu_log_period_s` | `--cpu-log-period-s` | `5.0` | period of the CPU log line |
| `fixed_ball` | `--fixed-ball` | `none` | `camera` / `pelvis` / `world`: publish a ball that ignores the simulator's ball body (see below) |
| `fixed_geometry` | `--fixed-geometry` | `fake_ball.json` beside the node | target and camera point written by `derive_fake_ball.py` |

Not in the file, by design:

- `--camera-mount-xyz` / `--camera-mount-rpy`.  The mount is **the controller's own constant**, so
the publisher must place the camera exactly where the controller assumes it is.  A file that
disagreed would bias every published ball and nothing in the loop would show it.  Both stay
command-line-only, for a deliberate bias experiment.
- `--check`, which needs no model at all and runs no ROS.

`--check` reads one coherent packet and prints it, which is the quickest way to answer "is the
simulator publishing?" (it honours `--config` too):

```bash
cd /home/agiuser/projects/x2_docker
docker exec x2-humble python3 /work/x2_docker/tools/tennis_shadow/tennis_shadow_node.py \
  --check --config /work/x2_docker/tools/tennis_shadow/publisher.json
```

The camera-mount default is **the controller's value**, read from
`x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/tennis_frame.h`
(`kCameraMountXyzM`, `kCameraMountRpyRad`; source URDF v1.3.0 line 993).  Training's
`CAMERA_MOUNT_XYZ` is `(0.05058, 0.03013, 0.032504)` with rpy `(-1.5903, 0.0087267, -1.5709)`.
At startup the node logs the difference once, so the bias is visible and not silent:

```
camera mount xyz=(0.067995, 0.029784, 0.050000) m rpy=(-1.5708, 0.0000, -1.5740) rad;
training CAMERA_MOUNT_XYZ=(0.05058, 0.03013, 0.032504): delta=(+17.41, -0.35, +17.50) mm,
|delta|=24.69 mm, orientation differs by 1.24 deg from training rpy (-1.5903, 0.0087, -1.5709)
```

## Fixed mode (a perfect ball input)

`--fixed-ball` replaces the ball source.  Nothing is read from the simulator's ball body; the point
is the hardware tool's target, so a simulator run and a robot run can be compared without the
estimator in the difference.

| mode | the ball is fixed in | meaning |
| --- | --- | --- |
| `camera` | the camera optical frame | the policy's ball input never moves; any swing is its own feedback |
| `pelvis` | the pelvis frame | the ball turns with the body |
| `world` | the room, at the target and with the room frame latched from the first packet | what the simulator's welded ball is, and what `~/xyfff/ball_fake --mode world` publishes on the robot |

The target is the one the hardware tool derives from the carry pose: the plate centre plus 0.4 m,
in the pelvis frame, `+0.5031 -0.0045 +0.9502` m.  `world` tracks body rotation and not body
translation, because the hardware publisher cannot estimate the pelvis position either.  Both tools
call `fake_ball_kin.ball_in_pelvis`, so the two fakes cannot drift apart.

Fixed mode **refuses** `--noise-mm`, `--bias-mm`, `--motion-noise-gain`, `--motion-depth-noise-gain` and
`--stall-prob`: a perfect input with half a noise model applied is worse than refusing.  The
latency still applies, so the sample is still old and the stamp still says so.

`derive_fake_ball.py` writes the geometry.  It needs MuJoCo, so it runs on the analysis host, not in
the container:

```
python3 tools/tennis_shadow/derive_fake_ball.py --out tools/tennis_shadow/fake_ball.json
```

Launch it through the harness, after editing the config file - the harness passes the file and
runs no argument list of its own:

```json
{"fixed_ball": "world", "noise_mm": [0, 0, 0], "bias_mm": [0, 0, 0], "stall_prob": 0.0,
 "motion_noise_gain": 0.0, "motion_depth_noise_gain": 0.0}
```

```
./start_harness.sh --tennis
```

A nonzero noise key beside a fixed ball is refused, so the four zeros above are required, not
optional: the rule is that a run states its whole measurement model once, and the fixed ball is
the statement "no measurement error".  Keep the latency: it still applies, and the stamp says so.

Checked in the `x2-humble` container against a synthetic packet with a level pelvis and the carry
pose's head joints: frame `ken_stereo_left_rectified_optical`, point
`+0.167673 -0.375423 +0.381945` m.  The hardware tool computes `+0.167672 -0.375425 +0.381945` m
for the same pose from its own joint chain: the two implementations agree to 1 um.

The fixed-mode publish rate and stamp age were measured under the previous fixed-delay config
(19.24 Hz, 105.9-111.1 ms).  The mode now shares the training schedule, so its age follows
`latency_ms` instead of a fixed delay.

## Motion-capture replay prototype (opt-in)

`--mocap-replay {timing,scatter}` replaces the stereo delivery model with the measured
motion-capture trace in `replay_data/fixture.npz`.  It still reads the simulator's own world-frame
ball and pelvis packets: the base trajectory is the real MuJoCo state, sampled from **one** advancing
packet for both bodies at or before the fixture's source instant.  A packet captured after that
instant is never used.  No camera mount, head hinge, racket or plate transform is used.

* `timing` keeps the recorded delivery order, latency, stalls, frame ids and validity flags and
  publishes the base trajectory, with no residual.  Optional independent noise still applies if
  `mocap_noise_mm` is nonzero.
* `scatter` also adds the fixture's world-frame `residual_xyz_m` where
  `residual_supported` is true.  Zero outside support is a no-contribution placeholder, not a
  measured zero error.  This profile replays scatter by trace time, not live contact phase.
* `mocap_replay_delay_ms` adds a constant **delivery** delay and defaults to zero.  It does not move
  the capture instant or the residual.  `mocap_noise_mm` is an independent world-frame uniform
  draw per valid frame and defaults to zero.  The old `latency_ms`, `stall_*` and plate-noise keys
  are forced off; an explicitly nonzero one is refused.  Rows more than
  `mocap_replay_catch_up_ms` (default 250) late are dropped instead of flooding the topic; a
  simulator pause, reset, or node stall re-anchors the current row on fresh truth.  `debug_truth`
  is refused because it needs the plate/racket transform this mode bypasses.
* The payload is one `std_msgs/String` JSON object on `mocap_topic` (default
  `/x2/sim/mocap/frames`): `schema_version: 1`, the numeric `frame_id`, and both configured bodies
  (`x2_pelvis`, `x2_ball`).  Quaternions are converted from the shim's `w,x,y,z` to Motive's
  `x,y,z,w`.  Missing source ids emit nothing; a row whose recorded validity is false still emits
  both bodies with `tracking_valid: false`.
* A wrapped trace increments both the frame-id epoch and the capture-time epoch.  The fixture's one
  recorded backward frame-id step is preserved; the controller's mocap store counts it as
  `non_monotonic_frame_id` and refuses that row, exactly as the fixture README says.

`mocap_replay_fixture` selects the NPZ file; relative paths are resolved beside the publisher script.
The fixture is checked against `replay_data/fixture_format.py` at launch, including its per-array
checksums.  The file sha256 is
`3d91e63afcf31c79b48bc7787b28be1051ab9e52e0b48ad04a098626a629b950`.

### Launch

On the **host**, when the shared simulator is available for restart:

```bash
cd ~/projects/x2_docker
BALL_PUBLISHER_CONFIG=/work/x2_docker/tools/tennis_shadow/publisher_mocap_replay.json \
  ./start_harness.sh --tennis
```

In a terminal **inside `x2-humble`**:

```bash
cd /work/x2_docker
./start_controller.sh --config x2_tennis_mocap_replay.yaml --check-config && \
  ./start_controller.sh --config x2_tennis_mocap_replay.yaml
```

Start a fresh controller when restarting this profile. A controller left running can reject repeated
frame IDs from the previous publisher process. For a timing-only smoke, change `mocap_replay` from
`scatter` to `timing` in the opt-in publisher JSON before launch; leave `mocap_noise_mm` at zero.

The first command uses the existing `BALL_PUBLISHER_CONFIG` launcher; it stops any old publisher
and starts this one with the replay file.  The second uses the simulation controller config derived
from `config/hardware/x2_tennis.yaml`; its `hardware.ball_observation` reads `source: mocap` on the
same private topic, applies the identity marker-to-pelvis transform, and applies the 0.020 s receipt
offset **in the controller provider only**.  The shipped stereo `publisher.json`, the default
`x2_tennis.yaml`, and the physical-robot configs are unchanged.

Limitations: the fixture carries no ball or robot trajectory and no absolute capture-to-receipt
latency; only relative lag is replayed.  The residual covers 34 free-flight windows only.  The
virtual robot marker coincides with the simulated pelvis; the published pelvis pose still moves and rotates.
At 200 Hz, delivery is quantized to a 5 ms timer grid even before ROS scheduling. The publisher also
uses the most recent truth sample at or before capture. In a host-only timing-mode check, the real
C++ decoder accepted 1,855 frames and rejected the seven invalid-ball frames. Its pelvis transform
agreed with an independent calculation within 1.4 µm on moving synthetic poses. This did not test
live ROS delivery, controller launch, or closed-loop juggling.

## Frame contract

The node publishes **camera <- ball**.  It never computes and publishes a plate-frame position
on the camera topic.  The controller inverts the chain itself in
`x2_controller/x2_rl_deploy_controller/src/tennis_frame.cc`:

```
camera_optical --(stereo_head_front mount)--> head_pitch_link --(head yaw/pitch,
waist roll/pitch/yaw)--> pelvis --(right arm, clamp, racket, face site)--> plate
```

The node computes the camera pose in the **pelvis** frame from the model's `head_pitch_link`
pose and the same mount constant, and the ball in the pelvis frame from the model's ball free
joint.  The pelvis world pose cancels, so an odometry origin that differs from the model's world
origin cannot bias the published point.  The overlay's body tree matches the controller's
generated table (`x2_body_table_generated.h`) for this chain: with a non-zero waist/head pose
the `head_pitch_link` pose in the pelvis frame agrees to 2.2e-13 m and 0.0 deg, and the
`right_wrist_roll_link -> racket_clamp -> tennis_racket` composition agrees to 5.6e-14 m.
At the configuration `kMixedJoints` in
`x2_controller/x2_rl_deploy_controller/tests/tennis_frame_test.cc`, the camera pose computed
from the model and the mount equals that test's independently produced expected camera pose to
4.5e-9 m and a quaternion dot of 1.0-8e-10, and the plate pose equals its expected plate pose
to 5.4e-9 m.  The zero-pose camera axis matches the test's pinned
`(-0.003203668, -0.999994868, 0)`.

`tests/test_tennis_shadow.py::test_controller_inverse_chain_recovers_the_world_point` proves the
composition in the direction the controller consumes it: a known world point goes through this
node's camera transform, then through the controller's chain reimplemented in the test from the
same constants, and the world point is recovered to 1e-12.

## What the node does each tick

The timer runs at `capture_hz` (200 Hz by default), not at the publish rate.  Every tick:

1. **Read** one coherent `X2BallState` packet from the simulator's seqlock file: the ball centre
   and the `pelvis`, `head_pitch_link` and `tennis_racket` poses, in the simulator's world frame,
   captured at that `mj_step`.  A torn or unreadable packet is skipped; a packet whose step
   counter did not advance means the simulator is paused and is counted.
2. **Convert** with no model of its own: the camera frame is the head pose composed with the
   fixed `stereo_head_front` mount, the ball is rotated into that optical frame, and the plate
   frame is the `tennis_racket` body with `FACE_SITE_XYZ` as the plate centre.  Push
   `(capture wall clock, camera sample)` into the ring, and prune what is older than the longest
   latency the model can ask for.
3. **Emit** when the schedule is due: draw the latency of this sample, read the ring at
   `now - latency` (nearest sample, ties select the older), and take nothing if the ring holds
   less history than the draw asks for.  Training acquires on the same rule: one interval plus a
   drawn stall with probability `stall_prob`.
4. **Skip a late frame**: if the served sample was captured before the last one published, it is
   skipped and counted, because the controller refuses a capture stamp that does not advance.
5. **Publish** `PointStamped` on `ball_camera`, with per-axis uniform noise drawn in the plate
   frame and rotated into the camera frame of that sample, then the constant `bias_mm` offset added
   in the camera frame (and, with `--debug-truth`, the same sample's noise-free plate position and
   stamp on `ball_plate_truth`).

Every 5 s the node logs the CPU cost per capture, the achieved publish rate, the simulator steps
per capture, the stamp age and the counters (`no-estimate`, `non-finite`, `step-stall`,
`late-frame`, `unreadable`).

The nominal interval is `1 / rate_hz` = 66.7 ms, but a stall is added to it, so the delivered
rate is lower than the nominal one: with `rate_hz 15` and a 10 % stall of 100-200 ms the mean gap
is 81.7 ms, i.e. about 12 Hz, and the late-frame skips bring it to 11.6 Hz measured.  That is the
training schedule's own arithmetic, not a defect: training's next acquisition is
`interval + stall` too.

The noise is per-axis **uniform** in the plate frame, with half-widths `(10, 10, 15)` mm: x along
the racket shaft, y across it, z along the plate normal, so a half-width m has standard deviation
`m/sqrt(3)`.  One draw per published sample, as in training.  The axes are the plate frame;
training draws in the pelvis frame, so the two ellipsoids are the same size but not the same
orientation (see limitation 4).

## Limitations

1. **It is a stand-in for perception, not a model of the ESS estimator's failure modes.**  It
   injects the training observation model (rate, latency, stalls, noise) around the simulator's
   exact ball position, plus one optional constant camera-frame offset (`bias_mm`, the measured
   mean ESS-minus-mocap error).  It does not reproduce detection failures, depth fitting errors,
   calibration drift, time-dependent bias or occlusion, and it has no filter of its own.
2. **The published ball is the simulated ball, so contact fidelity in the simulator is the
   fidelity of the measurement.**  Anything the simulator gets wrong about the ball and racket
   (a 3 mm plate that the ball penetrates 8 mm, say) appears in the measurement with no
   attenuation, and no longer averages out as it partly did when the publisher re-simulated it.
3. **The packet is only written while the simulator steps.**  A paused GUI produces no new
   samples: the receiver keeps its last one and its age grows.  That is the correct reading of a
   stalled sensor, but it is not a fault injection.
4. **The noise axes are the plate frame, training's are the pelvis frame.**  Magnitudes match
   (10/10/15 mm half-widths) and the draw is one per sample, but the racket's attitude in the
   pelvis rotates the error ellipsoid between the two frames.  It is the one known difference in
   the noise model.
5. **A jittered latency loses frames the controller would refuse.**  Training keeps the three
   largest capture steps, so an out-of-order frame still enters the right history slot.  The
   controller's provider refuses any capture stamp that does not advance, so the publisher skips
   such frames (6 of 64 emissions measured, 9 %).  The delivered rate is therefore about 11.6 Hz
   against training's 12.2 Hz at the same nominal condition.
6. **The visibility gate is not modelled.**  The training term can withhold a sample when the
   ball leaves the head camera's region (0.1-1.0 m, half-angles about 66 and 54 deg).  The
   publisher always delivers, so this input is easier than the training condition, never harder.

## Known-unverified

- **End-to-end against the simulator was NOT tested.**  No `aima-sim-app` was running on the
  ROS domain when this node was written, so the ball has never bounced on the simulated racket
  under this node.  What would test it: start the simulator with the overlay (see
  `sim_model/README.md`) on domain 0, start this node while the simulator is paused, unpause,
  and compare `/x2/tennis/ball_plate_truth` with `plate_relative_ball_state` computed from the
  simulator's own ball (not available on a topic) or, equivalently, check that the ball stays
  on the strings for the bat-carry pose.  A weaker but available check is the frozen-HAL
  rehearsal above: it exercises every code path except the moving racket.
- The node was verified against the frozen HAL stream (`analysis/tools/hal_static_stream.py`
  plus the node with `--debug-truth`): 1128 messages over 59.3 s (19.02 Hz), all finite,
  strictly increasing stamps, no replay-clock reset, and 52.6 steps/tick after the first
  window.  The plate truth was mapped into the camera frame with the static model pose (the
  chain the unit test compares with the controller's), so the residual isolates the injected
  noise: 5.83 mm mean / 10.39 mm max.  The plate-frame residual stayed inside the configured
  uniform half-widths: x `[-5.00, 4.99]`, y `[-4.96, 5.00]`, z `[-8.00, 7.99]` mm, with
  standard deviations 2.96 / 2.85 / 4.53 mm against the expected 2.89 / 2.89 / 4.62 mm.
  CPU was 9.2-15.0 ms per publish across the run.

## Tests

```bash
/home/agiuser/projects/mjlab/.venv/bin/python -m pytest \
  tools/tennis_shadow/tests/test_tennis_shadow.py -q
```

The suite covers: the sample ring (nearest sample, a lag that moves backward, a target outside
the span refused, out-of-order pushes refused, the capacity bound, pruning), the stream schedule
(bounds of every draw, the stall rate over 4000 acquisitions, a zero stall probability drawing no
random number, frame-for-frame reproducibility, the fixed draw order), the emit loop (capture at
200 Hz, emit on the schedule, the startup wait for a full latency, late frames skipped), uniform
plate-frame noise bounds and axis assignment, the camera-frame `bias_mm` offset reaching only the
camera topic, noise seed reproducibility, the quaternion/rpy
conventions, the plate -> camera rotation, the camera axes (identity, 90 deg yaw, non-zero head
pitch), the camera -> controller-chain -> world round trip, and the publisher config: file over
built-in default, command line over file, an unknown key, a wrong shape or a reversed range
refused, a fixed ball refusing a nonzero noise model, and the shipped `publisher.json` holding
the `p4-bed30` training condition.  `publisher_162_ess_error.json` is checked to be the measured
profile with only `noise_mm` and `bias_mm` changed.

## Motion-scaled lateral noise (added 2026-11-08)

The publisher can add an image-plane error that grows with the camera's own speed. It
exists because the robot measurement showed one: on `.234` run `20261108T075430Z`, with
the ball held still, the ball's **direction** error was 0.67 deg with the robot still and
1.57 deg while it swung, correlating **+0.73** with camera speed, while the **depth** error
showed no speed dependence. See `docs/reports/REPORT-ball-position-error-source.md`
section 3c.

```
--motion-noise-gain M_PER_MPS        extra sigma in the camera x/y plane per m/s of
                                     camera speed; 0 disables it (default 0)
--motion-noise-cap-mm MM             cap on that sigma (default 150)
--motion-depth-noise-gain M_PER_MPS  extra sigma on camera z (depth) per m/s of camera
                                     speed; 0 disables it (default 0)
--motion-depth-noise-cap-mm MM       cap on that sigma (default 150)
```

Details that matter:

- The speed is the **camera's world position** differentiated between consecutive
  simulator packets, built from the poses the simulator publishes (`pelvis` composed with
  the head mount). It is not the pelvis speed.
- The speed is computed at capture and travels with the sample, so the noise a frame gets
  belongs to the instant the simulator captured it.
- The term is **linear through the origin**, `sigma = gain * speed`, with no intercept:
  the static floor is already carried by the plate-frame uniform noise.
- **Two channels, two gains.** The image plane (camera x/y) is the one the measurement
  explains: 0.67 deg with the robot still against 1.57 deg swinging, `+0.73` with camera
  speed. Depth (camera z) is the one that carried the large error on the robot
  (9.2 mm against 23.4 mm std, and >100 mm fore-aft) but whose driver is **not**
  identified, so its gain is a magnitude match and nothing more.
- The shipped `publisher.json` sets **both gains to 0.0**, because the training condition has no
motion term: the term came from a robot measurement, not from `env.yaml`.  The 2026-11-08 fit was
0.12 m per (m/s), and the harness doubled it to 0.24 because the sim produced about half the
robot's error; at the peak camera speed measured on `.234` (0.42 m/s) that is about 100 mm sigma.
Set the gains in `publisher.json` when the robot's motion-dependent error is the thing under test;
that states a different model from training.
