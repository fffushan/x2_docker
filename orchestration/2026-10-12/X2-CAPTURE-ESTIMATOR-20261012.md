# X2 capture update and estimator recording

Date: 2026-10-12 (+08).
Target: `agi@172.21.204.234`.

## Recorder update

The recorder already supports optional topics through `--with-optional`.
I kept the estimator topics optional.
Native-only captures therefore remain valid when the estimator is absent.

Updated local files:

- `analysis/native_capture/x2_capture.sh`
- `analysis/native_capture/topics_optional.txt`
- `analysis/native_capture/README.md`

The optional list now contains:

```text
/x2_root_state/odometry      nav_msgs/msg/Odometry   50
/x2_root_state/diagnostics   std_msgs/msg/String     1
```

Local checks pass:

- `bash -n analysis/native_capture/x2_capture.sh`
- Optional-topic parser check.
- `git diff --check`.

The updated files were copied to:

`/home/agi/xyfff/x2_policy_deploy/native_capture/`

Remote hashes:

```text
x2_capture.sh       194106b4f82826376107e4d5df9e6834a9495b31a1f6a22c2bacc95cfe676221
 topics_optional.txt 7e3260ca23992641984d9505106c5a1b3b8e6e57a8fb11b828305dfbaa559dd0
 README.md           451a4480990ee196f68361b23c10949787b5f55ea5e58feeaeb59909ca345619
```

No controller process or capture process was running before the update.
The update did not change robot mode or publish a joint command.

## First attempt

At `16:06:24 (+08)`, I started the root-state estimator from the deployed D5 release.
The first-message checks passed.
The estimator then stopped before capture start.

Cause:

- `x2_capture.sh check --with-optional` took longer than the estimator's default
  ten-second post-consumer timeout.
- The first-message probes had already created and then removed estimator subscribers.
- The estimator stopped with `no subscriber for 11.0 s`.
- The capture did not start.
- The exact estimator process was stopped by cleanup.
- No owned process remained.

This failed run is retained under:

`orchestration/x2-capture-estimator-20261012/failed-diagnostic/`

## Successful capture

At `16:08:38 (+08)`, I repeated the capture with:

```text
--no-subscriber-timeout 120
--no-subscriber-grace 300
```

The recorder check used:

```bash
./x2_capture.sh check --with-optional --allow-partial
```

The check passed with two known silent optional topics:

- `/aima/mc/leg_odometry`
- `/pnc/estimate_pose_vel`

The estimator topics were present and had usable types.

The capture command was:

```bash
./x2_capture.sh start \
  --out /home/agi/x2_capture/d5-estimator-20261012T1610 \
  --label d5-estimator \
  --with-optional \
  --duration 60
```

Remote capture path:

`/home/agi/x2_capture/d5-estimator-20261012T1610/`

Capture result:

- Manifest phase: `finalized`.
- Bag size: `109,973,003` bytes.
- Rosbag storage: SQLite3.
- Bag duration: `66.957979226` s.
- Bag message count: `198,917`.
- Captured topics: 21.
- Start: `2026-10-12T08:09:29Z` = `16:09:29 (+08)`.
- Stop: `2026-10-12T08:10:46Z` = `16:10:46 (+08)`.

Estimator topics in `bag_info.txt`:

```text
/x2_root_state/odometry       nav_msgs/msg/Odometry   Count: 3334
/x2_root_state/diagnostics    std_msgs/msg/String     Count: 67
```

The estimator process summary reports:

```text
published 6589 messages at 50 Hz
imu 66192
uwb 131
updates 130
rejected 0
escapes 0
```

The larger estimator count includes the startup interval before the recorder began.
The bag contains the estimator messages after recorder start.

The four joint command topics each reported `Publisher count: 0` before and after capture:

- `/aima/hal/joint/arm/command`
- `/aima/hal/joint/leg/command`
- `/aima/hal/joint/waist/command`
- `/aima/hal/joint/head/command`

No controller process remained.
No estimator process remained.
No recorder process remained.
The root-state estimator topics had no publisher after cleanup.

## Scope and limitations

This was a read-only estimator and recorder run.
The estimator published state messages.
The recorder subscribed to those messages.
The estimator did not command a joint.
No controller was launched.
No mode migration occurred.
No physical movement was requested.

The capture records the root-state output.
It does not establish estimator accuracy or D5 policy quality.
The raw bag remains on the robot.
I did not copy the 110 MB bag to the workstation.

Local metadata and logs are under:

`/home/agiuser/projects/x2_docker/orchestration/x2-capture-estimator-20261012/`

The raw bag can be analyzed later with `analyze_bag.py` or copied from the remote path.
