# Root-state source audit for the D5 diffusion controller (2026-10-11)

Scope: which robot topics can supply the D5 root state (position, orientation,
velocity) on hardware. Evidence is offline analysis of one recorded capture and
live read-only topic probes. No controller change, no robot command.

Status: findings and measurement only. No estimator is implemented. No claim of
velocity quality.

## 1. Evidence

| Item | Value |
| --- | --- |
| Capture | `/home/agiuser/data/20261011T133324Z_uwb-record/` |
| Recorded at | 2026-10-11 21:33:31 to 21:35:14 (+08) |
| Content | 103.084 s, 498307 messages, 13 topics, 278.5 MiB |
| Firmware | `release-lx2501_3_t3d5-soc1-v1.1.4` |
| Recorded during | one VAE tracking run (`vgk-8t-8192-cov-nc`) |
| Live probes | `agi@172.21.204.234`, 2026-10-11 21:44 (+08), robot in `PASSIVE_DEFAULT` |
| Raw outputs | `orchestration/root-state-audit-20261011/` |

Scripts used: `extract_uwb_pose.py`, `analyze_uwb_pose.py`, `yaw_vs_gyro.py`
(bag), `probe_topics_qos.py`, `probe_rates.py` (live robot).

## 2. Topic census

A topic is usable only if its message type is decodable **and** it publishes
while our policy runs. Both conditions are necessary.

| Topic | Type | Decodable | Publishes | Rate |
| --- | --- | --- | --- | --- |
| `/aima/hal/sensor/uwb/pose` | `nav_msgs/msg/Odometry` | yes | yes | 1.00 Hz |
| `/aima/hal/imu/torso/state` | `sensor_msgs/msg/Imu` | yes | yes | 496.3 Hz |
| `/aima/hal/joint/leg/state` | `aimdk_msgs/msg/JointStateArray` | yes | yes | 485.3 Hz |
| `/aima/mc/body_pose` | `aimdk_msgs/msg/McBodyPose` | **no definition** | 2 publishers, no data | unknown |
| `/aima/mc/locomotion/velocity` | `aimdk_msgs/msg/McLocomotionVelocity` | yes | no data | unknown |
| `/slam/localization/odometry` | `nav_msgs/msg/Odometry` | yes | 0 publishers | no data |
| `/slam/mapping/odometry` | `nav_msgs/msg/Odometry` | yes | 0 publishers | no data |
| `/relocalization_pose` | `geometry_msgs/msg/Pose` | yes | 0 publishers | no data |
| `/uwb_fusion/pose` | `nav_msgs/msg/Odometry` | yes | 0 publishers, 1 subscriber | no data |
| `/aima/mc/leg_odometry` | `nav_msgs/msg/Odometry` | yes | absent from the graph | no data |
| `/pnc/estimate_pose_vel` | `geometry_msgs/msg/Twist` | yes | absent from the graph | no data |
| `/aima/mc/common/state` | `aimdk_msgs/msg/McCommonState` | yes | no data | no data |

Three findings control the census.

1. **QoS decides delivery.** The HAL streams use best-effort QoS. A reliable
   subscriber receives zero messages from them. This was measured: the
   best-effort subscriber received 7494 leg-state messages in 15 s, the reliable
   subscriber received 0. Earlier probes in this session used a reliable
   subscriber and were therefore invalid.
2. **`ros2 topic hz` in this image has no `--qos-reliability` option.** It
   silently produced "no data" for best-effort topics. Use `probe_rates.py`
   instead.
3. **`/aima/mc/body_pose` cannot be subscribed.** The topic advertises
   `aimdk_msgs/msg/McBodyPose`. No definition of that message exists in the
   robot's `~/aimdk` source tree, install tree, or prebuilt package. Only
   `McBodyPoseStatus` exists. The MC's own body pose is therefore not
   accessible with the current SDK.

`/aima/mc/locomotion/velocity` decodes and carries `forward_velocity`,
`lateral_velocity` and `angular_velocity` in m/s and rad/s. It published 0
messages in 15 s under all three QoS profiles. It is silent while the vendor
motion-controller locomotion stack is idle.

## 3. `/aima/hal/sensor/uwb/pose` properties

Publisher `/soc1_hal_uwb2875`, `header.frame_id=world_uwb`,
`child_frame_id=torso_link`.

### 3.1 The message is planar, and `position.z` is not a height

| Field | Meaning |
| --- | --- |
| `pose.pose.position.x`, `.y` | planar position in metres |
| `pose.pose.position.z` | **unwrapped yaw in degrees** |
| `pose.pose.orientation` | yaw only; roll and pitch are exactly 0 |
| `twist` | linear and angular all zero |
| `pose.covariance`, `twist.covariance` | all zero |

Proof for `position.z`: the difference between `position.z` and the unwrapped
quaternion yaw is at most `0.0000 deg` over all 112 messages. A single earlier
sample read `z = -1.478`, which is yaw `-1.478 deg`, not a height. The observed
range `-253.94` to `-36.89` is one continuous yaw, not metres.

Consequence: the topic supplies 2 dimensions of position and 1 of orientation.
It supplies no height, no roll, and no pitch.

### 3.2 Rate, latency, and one startup defect

| Measure | Value |
| --- | --- |
| Messages | 112 |
| Live samples after the startup burst | 101 |
| Rate (live samples, 101 s span) | 0.9895 Hz |
| Inter-message `dt` | p50 0.997 s, p95 1.147 s, max 1.955 s |
| Gaps over 1.3 s | 1 (at 37.6 s) |
| Header stamp minus recorder clock (live) | p50 +0.160 ms, p95 +0.286 ms, max +0.796 ms |
| Startup burst | 11 messages arrive within 414.8 ms, header stamps span 9.947 s |

The live stream carries fresh, correct timestamps. The first 11 messages are a
burst of buffered history: they arrive together and carry header stamps up to
9.95 s old. A consumer must reject stale samples. A simple rule is to drop any
sample whose header stamp is older than the newest accepted stamp.

### 3.3 Noise

Measured on the stationary segment (12 samples over 11.01 s, before the first
motion window).

| Measure | Value |
| --- | --- |
| `x` standard deviation | 47.3 mm |
| `y` standard deviation | 48.9 mm |
| Per-sample step, `x` | p50 33.6 mm, p95 89.5 mm, max 111.3 mm |
| Per-sample step, `y` | p50 47.1 mm, p95 89.1 mm, max 98.1 mm |
| Distinct step sizes | 11 of 11 possible (the source is not quantised) |
| Raw 1 Hz finite-difference speed | p50 0.057 m/s, p95 0.125 m/s, max 0.154 m/s |

The position noise is about 5 cm RMS and random, not quantised. A raw finite
difference of this topic has a noise floor of about 0.06 m/s at 1 Hz.

The yaw is noisier than the position. On the same stationary segment the torso
gyro stayed within +/-0.5 deg/s, while the pose yaw changed by 10 to 24 deg
between consecutive samples. So the per-sample yaw error is on the order of
10 to 20 deg.

During real turning the pose yaw rate does follow the gyro:

| Time (s) | Pose yaw rate | Torso gyro `wz` mean |
| --- | --- | --- |
| 28.56 | +142.2 deg/s | +157.1 deg/s |
| 29.51 | -60.4 deg/s | -82.3 deg/s |
| 23.42 | -53.7 deg/s | -33.3 deg/s |

Correlation over 100 intervals is 0.500. The low value is caused by the
stationary noise, not by a scale or sign error. So the yaw is usable as a
low-frequency trend and not as a sample-accurate measurement.

### 3.4 Motion content of the capture

Two motion windows appear in the torso gyro: 14.02 to 31.48 s (peak
`|w| = 7.70 rad/s`, planar path 11.11 m, peak speed 1.90 m/s) and 39.66 to
52.26 s (peak `|w| = 2.14 rad/s`, path 3.88 m, peak speed 0.66 m/s). Total
planar path over the capture is 22.20 m. This is real locomotion and it is
usable as test data for a velocity estimator.

## 4. What the D5 root state needs

| State channels | Content | Available source |
| --- | --- | --- |
| 0 to 2 | root position (3D) | UWB gives `x`, `y` only |
| 3 to 8 | root orientation (rot6d) | UWB gives yaw only; torso IMU gives full orientation at 496 Hz |
| 9 to 14 | root velocity (linear + angular) | no live topic; estimate required |

## 5. Verdict

**Localization.** `/aima/hal/sensor/uwb/pose` is the only usable absolute pose
source. It is a planar pose with a noisy yaw at 1 Hz. It cannot supply height or
roll and pitch. Therefore it cannot supply the D5 root state by itself. Height
and attitude must come from the torso IMU and leg forward kinematics.

**Velocity.** No available topic supplies root velocity while our policy runs.
The reasons differ per candidate:

- `/aima/mc/locomotion/velocity` carries a locomotion velocity command, not a
  measured root velocity, and it is silent unless the vendor locomotion stack
  runs.
- `/aima/mc/leg_odometry` and `/pnc/estimate_pose_vel` exist only while the
  vendor locomotion and planning stacks run. They were absent from the graph
  during our own policy run.
- `/aima/mc/body_pose` would be the natural source, but its message definition
  is not available.

The remaining path is estimation. The fast inputs exist and are healthy: torso
IMU at 496.3 Hz and leg joint position and velocity at 485.3 Hz.

## 6. Recommended estimator shape

1. Filter the UWB pose to reject the startup burst and outliers.
2. Take `x`, `y` from the filtered UWB pose as the low-frequency position
   anchor.
3. Take the fast linear velocity from leg contact kinematics, or from IMU and
   kinematic fusion, and correct it slowly against the UWB position.
4. Take the fast yaw rate from the torso gyro and correct the yaw slowly against
   the UWB yaw.
5. Take height and roll and pitch from leg forward kinematics and the IMU
   orientation.

## 7. Limits

- The yaw noise figure comes from a 12-sample stationary window. It is an
  estimate, not a full characterisation.
- The leg-kinematics velocity was not computed and was not compared. Velocity
  quality is `not measured`.
- The topic census was taken with the robot in `PASSIVE_DEFAULT`. Topic
  availability during a D5 hardware run is `unknown`, because the D5 lane cannot
  run on hardware yet.
- There is no hardware ground truth for velocity.
- `/aima/mc/body_pose` is `blocked` until the vendor supplies the message
  definition.

## 8. Next actions

| Action | Needs robot access | Authorization |
| --- | --- | --- |
| Decode the UWB pose stream in `analyze_bag.py` | no | none |
| Compute leg-kinematics velocity offline from the capture; compare with the UWB finite difference | no | none |
| Ask AimDK for the `McBodyPose` message definition | no | operator action |
| Record a second capture with `--with-optional` and one commanded motion | yes | operator |
| Select the acceptance threshold from the bundle's root-velocity state statistics | no | none |
