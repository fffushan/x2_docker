# The root-state estimator in simulation: test bed built, first results

Date 2026-10-14 11:58 (+08). Work dirs `/home/agiuser/data/20261014T035529Z_estimator-in-sim`
(final, correct-sign run) and `/home/agiuser/data/20261014T035337Z_estimator-in-sim` (first run,
which exposed the sign error below). Depends on the chest-IMU variant:
`orchestration/2026-10-14/CHEST-IMU-SIM-VARIANT-20261014.md`.

## 1. What was built

`analysis/root_state_estimator/sim_fake_uwb.py` reads the simulator's ground truth
(`/aima/hal/odom/state`, 500 Hz) and the chest attitude (`/aima/hal/imu/chest/state`), and
publishes a UWB pose once per second on `/aima/hal/sensor/uwb/pose`:

```
p_sensor = p_root_world + Rz(psi_true) . R(q_chest) . lever   +  noise
```

No estimator change was needed: the node's defaults already name the vendor topics
(`/aima/hal/sensor/uwb/pose`, `/aima/hal/imu/torso/state`, `/aima/hal/imu/chest/state`), and the
simulator publishes all three. The run is: simulator with `--robot x2_suspended_chest_imu`, the
fake UWB, `root_state_kf_node.py` with the **deployed** pair `--sigma-pos 0.05 --sigma-acc 0.2`,
and a recorder started first because the node waits for a subscriber.

Design choices that matter, all recorded here because they decide whether the bed proves anything:

1. **QoS.** The estimator subscribes with `best_effort` + `TRANSIENT_LOCAL`. A `VOLATILE`
   publisher is silently incompatible with that, so the fake publishes **reliable +
   transient_local, depth 1**. This also explains the durable backlog seen on the real device.
2. **`psi_true` is nonzero (30 deg).** Publishing in the simulator world frame would make the
   frame offset trivially zero and delete the estimator's hardest state.
3. **Noise is per axis in the sensor frame**, at the levels measured from the real device in
   gyro-confirmed still windows: sigma 0.021 m (x), 0.053 m (y). The real sensor is anisotropic.
4. **Stamps are taken at publish time.** The node drops `stamp > arrival`, samples older than
   `--max-latency` (0.1 s) and non-increasing stamps.
5. The clean value is also published, and the noise realisation logged to CSV, so estimator error
   is separable from injected noise.

**The sign, and why the residual hides it.** The estimator's model is
`z = p_pelvis + Rz(psi) . R(q_chest) . lever`, so the emulated sensor must **add** the offset to
the true root position. The first run subtracted it. The filter then converged to
`root - 2 * offset`, a ~0.36 m error, while `residual_m` read a healthy 0.02 and NIS 0.08. A
healthy residual is not evidence of a correct estimate; only ground truth is.

## 2. Pipeline evidence (final run, 90 s)

| item | value |
|---|---|
| UWB samples consumed by the node | 66 of 72 published |
| UWB callback arrival age | 2.26 ms typical, 1.91 ms max |
| reordered / replaced UWB samples | 0 / 0 |
| filter queue depth, high water | 0, 3 |
| estimator output | `/x2_root_state/odometry` at 50.0 Hz, 3474 messages |
| chest IMU (the new sensor) callbacks | 481 to 499 at 2 ms spacing |
| injected noise recovered | median 0.040 m, max 0.125 m |

The `uwb_gap` (960 ms) and `diagnostics_gap` (1000 ms) alerts are the node noticing a 1 Hz
source; the real device has the same rate, so the same notices appear there.

## 3. Results against ground truth

Truth: the harness holds the robot still, so the true speed is **0.00002 m/s** (median) and the
truth velocity sd is (0.0016, 0.0000) m/s. This is a clean still-truth test.

| quantity | value |
|---|---|
| position error, x | mean **-0.0492 m**, sd 0.0248 |
| position error, y | mean **-0.1467 m**, sd 0.0545 |
| position error norm | median 0.160 m, p95 0.246 m |
| velocity error, x | mean +0.0019, sd 0.0078 m/s |
| velocity error, y | mean +0.0042, sd **0.0201** m/s |
| speed error | median **0.0092 m/s**, p95 **0.0500 m/s** |
| frame offset | the estimator converged to **-16.9 deg** against an injected **+30.0 deg**, so a **-46.9 deg** error, sd 4.4 deg |

Two findings, and they are the two that matter.

### 3.1 The simulation reproduces the frame-offset slide

A 47 deg frame-offset error, with the estimator reporting nothing wrong, is the same failure the
R9 bag showed (a 87 deg spread in `psi` between two parameter sets, both reporting sigma below
1.7 deg). It is now reproducible in a controlled setting where the true value is known, and it is
produced by a **held robot**: with the robot still, the lever arm is constant, so `psi` is
practically unobservable and the filter wanders. That is a property of the geometry and the
sensor set, not a tuning fault.

The position bias is explained by it. The horizontal lever is 0.179 m, and a 47 deg error moves
the anchor by up to 0.179 x 2 sin(23.5 deg) = 0.14 m. Measured bias 0.147 m in y. The numbers
agree, so the y bias is the frame-offset error seen through the lever arm.

### 3.2 The velocity floor is set by the sensor, not by the filter

While the true speed is zero, the estimator reports 0.0092 m/s median and 0.050 m/s at p95. The
y-axis noise is 0.053 m at 1 Hz, so a difference over one interval is about 0.075 m/s before any
filtering; the filter halves that and no more. Consequence, stated plainly: **a 1 Hz position
sensor plus an IMU model cannot deliver "about 0 m/s" for a still robot.** Values of 0.01 to
0.05 m/s are the information limit of this design, and the operator's requirement is not
reachable by tuning `sigma_pos` or `sigma_acc`. Reaching it needs extra information: a
zero-velocity (contact) update, or a better or faster position source.

This also explains the parameter history: the tuned `(0.03, 1.2)` lowered the post-fall median to
0.053 m/s on the bag, which is this floor. It did not remove a fault; it reached the limit.

## 4. Limits

- One run, one still condition, deployed parameter pair only. Motion is **not** tested, and with
  no motion `psi` cannot converge, so this run measures the unobservable case only.
- The fake sensor uses the estimator's own lever model, so this bed measures noise, frame offset
  and velocity behaviour. It does **not** test lever-arm or kinematic mismatch with the real robot.
- The velocity truth is the simulator's own odom twist. Its sd is 0.0016 m/s against 0.0078 m/s
  from the 500 Hz position derivative, so the twist is the trustworthy one; the derivative picks
  up harness vibration.
- `/aima/hal/imu/torso/state` was **not** recorded, so the filter cannot be replayed offline to
  sweep parameter pairs. That is the first thing to fix in the next run.
- No policy or controller ran. No hardware was touched.

## 5. Next

1. Record all four inputs (`torso/state`, `chest/state`, `uwb/pose`, `odom/state`) so parameter
   pairs can be swept offline without repeating the simulator run.
2. Run with the robot **moving** a known trajectory, so `psi` becomes observable and the
   frame-offset error can be separated from the unobservable case.
3. Evaluate a zero-velocity update against this bed; it is the only route to the "about 0 m/s"
   requirement, and the bed can now measure whether it works.
4. Reproduce with a deliberately injected static UWB offset (the flag exists, default 0) to test
   the other candidate explanation for the velocity error.

## 6. How to run it (validated 2026-10-14 12:15 +08)

```bash
cd ~/projects/x2_docker
./analysis/root_state_estimator/run_estimator_in_sim.sh --seconds 60 --tag mine
# it prints the bag path, then score it:
uv run --with rosbags --with numpy python3 \
   analysis/root_state_estimator/analyze_estimator_in_sim.py <bag dir> --psi-true 30
```

The driver starts the simulator with `x2_suspended_chest_imu`, starts the recorder first (the
estimator waits for a subscriber), starts the fake UWB, starts the estimator, stops everything
cleanly, and restores the lane's default robot. Options: `--seconds`, `--tag`, `--sigma-pos`,
`--sigma-acc`, `--frame-yaw-deg`, `--sigma-x`, `--sigma-y`, `--bias-x`, `--bias-y`, `--seed`,
`--robot`, `--no-sim-start` (reuse a running simulator, which is how to sweep parameter pairs
without paying for a simulator start each time), `--keep-sim`.

The analyser prints position error, velocity error, the frame-offset error together with the
position bias it predicts, the injected-noise sanity check and the estimator's own diagnostics.
Pass `--psi-true` when the fake UWB was built with a different frame yaw.

### Self-test result (40 s, deployed pair)

| quantity | 40 s run | earlier 70 s run |
|---|---|---|
| frame offset error | **-0.31 deg** | -46.9 deg |
| position error median | **0.054 m** (x bias +0.0014, y bias -0.0139) | 0.160 m (x -0.049, y -0.147) |
| velocity error | median 0.0097, p95 0.058 m/s | median 0.0092, p95 0.050 m/s |
| diagnostics | `ready: True`, `nis_mean_20` 0.95 | healthy too |

**The frame offset is the unstable part, and the run length changes it.** The same code, the same
geometry and the same injected +30 deg produced -0.31 deg over 40 s and -46.9 deg over 70 s. That
is consistent with section 3.1: with the robot held, `psi` is weakly observable, so it drifts away
from a good initial fit as time passes. Consequence for use: a short run can look excellent while
the alignment frame is quietly wrong, so **check the `psi` error rather than the residual or the
run's good fortune**, and treat any result that depends on `psi` as conditional on motion being
present.

Not established: whether that drift is monotonic in time or run-to-run random. One pair of runs
cannot separate the two. The test is to run the driver at two durations (40 s and 120 s) with the
same seed and compare the `psi` error.

The velocity result did **not** change between the two runs (0.0092 to 0.0097 m/s median either
way), so the sensor-limited floor of section 3.2 is the robust finding.

## 7. Correction (2026-10-14 14:32 +08): on hardware the error is a drift, not a noise floor

Section 3.2 attributed the velocity error to the 1 Hz sensor's information limit, using this test
bed as evidence.  Comparing the same estimator, same parameter pair, against the robot settles it
the other way.

Figure: `~/data/20261014T143000+0800_estimator-sim-vs-robot/estimator_sim_vs_robot.png`
(script `~/data/compare_estimator_sim_robot.py`).

| quantity | simulator (held, truth known) | robot R9 | ratio |
|---|---|---|---|
| estimator \|v\|, median | 0.0077 m/s | **0.211 m/s** in the gyro-verified still window 110-115 s | 27x |
| estimator \|v\|, p95 | 0.0202 m/s | 0.336 m/s in that window | 17x |
| truth speed | 0.00002 m/s | static: the raw UWB moved 0.025 / 0.041 m across the window | — |
| yaw error vs truth | -45.1 deg (a constant frame-offset error) | no truth available | — |
| later behaviour | flat for the whole 34 s run | rises 0.05 -> 0.5 -> 1.0 m/s from 40 s to 115 s, peaks 2.25 m/s at the engagement | — |

The robot's raw UWB was not wandering: across the verified still window it moved 2.5 cm and 4.1 cm,
and the gyro integrated to 0.00 deg with a mean rate of 0.001-0.002 deg/s.  So the robot was static,
its sensor was quiet, and the estimator still reported 0.21 m/s and rising.  A 1 Hz sensor whose noise
implies 0.05 m/s cannot produce a 0.21 m/s median and a monotonic climb to 1 m/s.  **The dominant
error on hardware is a drift of the filter's own state, not the sensor's information limit.**  The
`psi` frame offset is the prime candidate, because a slowly varying `psi` rotates the lever arm and
moves the position anchor, exactly the coupling measured in the simulator (a 45 deg `psi` error
produced a 0.23 m position bias there).

The simulator could not show this because its frame offset is injected once and stays constant, and
its UWB noise is white.  Also note the simulator's velocity error (0.0077 m/s) is a *lower* bound:
it measures pure white measurement noise with a known-constant frame offset, so it is the best case,
not a prediction of hardware behaviour.

### Next experiment this makes obvious

Feed the estimator the robot's **own** recorded UWB and IMU streams so the plant and the sensor are
removed from the question:

1. If the replayed hardware inputs also drift, the fault is in the filter's state (psi, bias, or the
   anchor), independent of the simulator.
2. If they do not, the difference is in what the simulator supplies, and the next suspect is the
   real sensor's non-white behaviour.

The clean way to build it is to extend `sim_fake_uwb.py` with a `--replay <bag>` mode that publishes
the recorded `/aima/hal/sensor/uwb/pose` and the recorded IMU streams on the vendor topic names in
real time.  The estimator then runs unmodified, exactly as in section 5.
