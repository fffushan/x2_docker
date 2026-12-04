# mocap_session — record one pelvis-calibration session

`mocap_session.py` drives the multi-posture pelvis-calibration session. It wraps
`../mocap_logger/mocap_logger.py`, which records one directory per call and overwrites an existing
directory without a warning.

The wrapper does four things the logger does not:

1. refuses an existing output directory,
2. uses the fixed record names, durations and purposes of the measurement plan,
3. writes `manifest.csv` for you, which the analysis on the laptop requires,
4. prints a quick quality summary of every record.

## Setup, once per shell

```bash
source /opt/ros/humble/setup.bash
source ~/aimdk/install/setup.bash 2>/dev/null || source ~/ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/xyfff/mocap_session
```

A real record refuses to start if `rclpy`, `aimdk_msgs` or `RMW_IMPLEMENTATION` is missing, and
prints these three lines.

## Preflight, before the first record

```bash
ros2 topic info -v /optitrack/frames | grep "Publisher count"   # must be 1
ros2 topic hz /optitrack/frames                                 # expect 120 Hz or more
```

`Publisher count: 2` means two relay stacks are running and both bridges use the same MQTT client id.
They fight over one broker session, so frames arrive duplicated and in bursts. Stop one stack before
recording. The symptom is a rate that changes between runs and holes of 0.6-0.9 s: the broker allows
one session per client id, so two relays keep kicking each other.

A good record holds 200 or more distinct frame ids with no gap above 100 ms. The wrapper prints this
check after every record; a failing record is kept and marked FAIL, then `next --repeat` re-records
it under a new name.

## The four commands

```bash
python3 mocap_session.py start --block 1        # create the session and its plan
python3 mocap_session.py next                   # record the next pending entry
python3 mocap_session.py next --dry-run         # print the command, record nothing
python3 mocap_session.py status                 # progress and per-entry state
```

`next` prints the pose instruction and the ball placement for the next entry. Set the pose, confirm
both soles are flat, wait 2 s after the motion stops, then run `next`.

**Block 1** is 23 records: 12 floor placements, 6 reserved placements, and the 5 pilot poses.
**Block 2** is 21 records: 10 repeat visits, 5 held-out poses, 6 end-check placements. Start block 2
only after the analysis of block 1 passes:

```bash
python3 mocap_session.py start --block 2 --session <the block 1 session directory>
```

## Rules

1. Both soles flat on the one floor surface for every record. The floor is the reference.
2. The tilt comes from the joints. Do not rock the robot onto a toe or heel edge.
3. Nobody touches the robot or the ball during a record.
4. The harness is a safety catch, not a load path.
5. Take one photo of the feet from the side for each pose.
6. Never reuse an output directory. Use `next --repeat` to re-record under a new name.

## Recover from a bad record

```bash
python3 mocap_session.py next --skip                  # abandon this entry
python3 mocap_session.py record pilot_n0 --repeat     # re-record it under a new name
```

The original entry becomes `retried` and stays in `plan.csv`. Nothing is deleted: a failed record is
evidence, and the analysis keeps it with its reason.

## After block 1

```bash
tar cf - -C ~/mocap_log <session directory> | tee /dev/null >/dev/null   # the session stays on disk
```

Send the whole session directory to the laptop. It contains `plan.csv`, `manifest.csv` and one
subdirectory per record. The analysis reads `manifest.csv`, not `plan.csv`.

Procedure and measurement plan: `x2_docker/docs/operator/RUN-MOCAP-PELVIS-SESSION.md`.
