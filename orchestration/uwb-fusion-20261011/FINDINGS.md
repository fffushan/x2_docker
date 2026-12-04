# `/uwb_fusion/pose`: 122 Hz of messages, 1 Hz of information (2026-10-11)

Probed on `agi@172.21.204.132` (aarch64, ROS 2 humble), robot standing. Read-only.

## What the topic is

| Property | Value |
| --- | --- |
| Type | `nav_msgs/msg/Odometry` |
| Message rate | **121.48 Hz** (3032 messages in 24.96 s) |
| **Information rate** | **1.04 Hz** (26 distinct values in 24.96 s) |
| Hold time per value | p50 990.1 ms, p90 1080.7 ms, max 1120.0 ms (123 messages per value) |
| QoS | best effort + transient local |
| Frames | `map` to `base_link` (the raw pose says `world_uwb` to `torso_link`) |
| Orientation | **identity**, roll = pitch = yaw = 0 exactly |
| Reported pose covariance diagonal | 0, 0, 0, 1e-4, 1e-4, **3.29** (yaw variance 3.29 rad^2, sigma 104 deg) |
| `twist` | linear and angular all zero |
| `position.z` | yaw in degrees, range -201.86 to -178.60, the same convention as the raw pose |
| Gaps | 22 gaps over 20 ms, 10 over 50 ms, max 331 ms |

The topic is a **zero-order hold of a 1 Hz pose**, republished at 122 Hz. Between two
values 123 identical messages are sent. Differencing it to obtain velocity returns
zero for 99.2 percent of samples and then a spike: the median step is 12.5 mm and the
largest is 35.5 mm.

It carries no velocity and no attitude.

## What it is good for

It is a **denoised** version of the 1 Hz pose:

| Measure | fusion | raw `/aima/hal/sensor/uwb/pose` |
| --- | --- | --- |
| x standard deviation | 17.6 mm | 51.7 mm |
| y standard deviation | 28.2 mm | 50.6 mm |
| Path length over 25 s | 360 mm | 1863 mm |

So it removes most of the UWB position noise. Because the root-state Kalman filter is
measurement-limited, using this smoother value as the position measurement would be a
direct improvement, but only if it does not lag. A filter that reduces noise by this
much is usually causal and therefore late, and one standing sample cannot show it.
That needs a capture with motion.

## Velocity candidates on the same robot: all silent

| Topic | Type | Publishers | Messages in 12 s |
| --- | --- | --- | --- |
| `/pnc/estimate_pose_vel` | `geometry_msgs/msg/Twist` | 1 | 0 |
| `/aima/mc/leg_odometry` | `nav_msgs/msg/Odometry` | 1 | 0 |
| `/odom` | `nav_msgs/msg/Odometry` | 0 | 0 |
| `/ranger_base_node/odom` | `nav_msgs/msg/Odometry` | 0 | 0 |

All four were subscribed with four QoS combinations each (reliable and best effort,
volatile and transient local). None delivered a message. They publish only while their
own stacks run.

## Availability on the deployment target

On `agi@172.21.204.234`, the robot we deploy to, `/uwb_fusion/pose` exists but has
**no publisher**, only one subscriber (`linkswarm_manager`). The fusion node is not part
of the stack that robot runs, so this topic cannot be relied on there.

## Consequence for the estimator

Nothing changes in the design. The information rate is 1 Hz, so the IMU still has to
carry the state between measurements, exactly as the current node does. The two
possible improvements are:

1. Use the fusion pose instead of the raw pose as the position measurement, if a motion
   capture shows that its lag is acceptable. Expected gain: a 2 to 3 times smaller
   measurement noise, which lowers the velocity estimate, because the filter is
   measurement-limited.
2. Find a genuinely fast source. The candidates on this robot are
   `/aima/mc/leg_odometry` and `/pnc/estimate_pose_vel`, both silent while standing.
   They need to be probed while the vendor locomotion stack runs.
