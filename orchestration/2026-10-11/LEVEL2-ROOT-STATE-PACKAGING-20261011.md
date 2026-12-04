# Level 2: the estimator's history tokens, and a jump it must not hide

Date: 2026-10-11.  Scope: software analysis of recorded data and offline filter runs.
Status: measurements complete. One design decision is open (section 6).

**Correction, 2026-10-12 (+08):** the operator confirms that the large raw UWB
displacements represent actual robot motion. Those displacements do not establish
measurement faults. Sections 5–7 retain the earlier diagnosis and proposal for history;
they do not establish an approved speed gate. The filter output steps remain measured,
but their exact update cause needs direct traces. The later claim of approximately
three seconds of drift has no direct validation. No filter tuning or speed gate exists.
Current integration status: [ROOT-STATE-INTEGRATION-STATUS-20261012.md](../2026-10-12/ROOT-STATE-INTEGRATION-STATUS-20261012.md).

## 1. Question

The D5 state history holds nine rows at 50 Hz: the current row plus eight rows
0.02 s apart, so 0.16 s of history. The packer stores, for every history row, the
position and velocity difference from the current row, rotated into the current
row's yaw frame (`src/diffusion_numerics.cc`). A rotation does not change a
magnitude, so the question is how large those differences are, on the hardware
side against the training side.

## 2. Method

| Side | Source |
| --- | --- |
| Training | the eight guidance references of `vgk8-baseline` (`references/vgk000.json` …), which are real teacher states at 50 Hz with root position, root velocity and the 20 tracked bodies |
| Hardware | the offline planar filter on `orchestration/level1-root-state-estimator-20261011/streams.npz`, resampled to 50 Hz; the same filter the runtime node runs |

Tool: `analysis/root_state_estimator/analyze_packed_history.py`.
Raw output: `orchestration/level2-root-state-packaging-20261011/packed-history-report.json`.

## 3. Result: the differences stay below the training scale

Pooled over 2790 windows from the eight references. `x` is the hardware p95
divided by the training p95.

| Phase | |dpos| at 0.02 s | at 0.16 s | |dvel| at 0.02 s | at 0.16 s |
| --- | --- | --- | --- | --- | --- |
| training p95 | 0.059 m | 0.470 m | 0.274 m/s | 1.276 m/s |
| rest, start (0–13 s) | 0.001 (x 0.02) | 0.073 (x 0.16) | 0.001 (x 0.00) | 0.043 (x 0.03) |
| motion (13–45 s) | 0.029 (x 0.48) | 0.262 (x 0.56) | 0.109 (x 0.40) | 0.591 (x 0.46) |
| rest, end (45–103 s) | 0.004 (x 0.06) | 0.081 (x 0.17) | 0.006 (x 0.02) | 0.038 (x 0.03) |

Interpretation. The estimator's short-horizon differences land **below** the
training p95 at every offset, in every phase. At rest the estimator's own noise
floor is 2–3 % of the training p95 in velocity and 6–20 % in position. During the
capture's motion the whole quantity, signal plus noise, reaches 40–58 % of the
training scale.

Scope. The capture's motion is gentler than a tennis movement, and the training
side is a teacher rollout, not the reference motion itself. The result says the
estimator is not the limiting factor for slow and moderate motion. It does not
certify fast motion.

## 4. Result: the estimate contains metre-scale single-sample jumps

The same offline run, and independently the runtime node's own published output
(`node-output/state.csv`, 9900 samples from a replayed capture), both contain
isolated steps of metres between two consecutive 50 Hz samples:

| Source | Largest step | Implied speed | Steps > 0.5 m | Steps > 1.0 m |
| --- | --- | --- | --- | --- |
| offline filter (2 ms IMU samples) | 7.29 m at t = 0.41 s | 3.6e3 m/s | 4 | 3 |
| runtime node (20 ms) | 2.42 m at t = 26.1 s | 121 m/s | 3 | 2 |

The affected times are the start-up second and 26–32 s, which is inside the
capture's motion phase. At the largest node step the velocity also drops, from
1.154 m/s to 0.570 m/s, which is the signature of a state jump rather than of
motion.

For the trained model this is far outside its experience: at the 0.02 s offset
the training maximum of |dpos| is 0.088 m, so a 2.4 m step is about 27 times the
largest difference the model ever saw at that offset.

## 5. Diagnosis

The events coincide with accepted UWB updates whose normalised innovation is far
above the gate:

* the filter reported 102 accepted updates, 7 gate rejections and 2 escapes;
* the accepted updates' NIS has p50 3.35, p95 77.2 and max 342.6, so updates far
  above any sensible gate are being **applied**;
* the frame-offset uncertainty rises at the large steps, from 2.3 deg to 9.4 deg;
* the largest node step happens while the IMU shows no impact.

The mechanism is the escape branch. It was added deliberately: without it, 51 of
59 updates were rejected and the filter diverged by 100 m. The escape inflates
the covariance after three consecutive rejections, which reopens the gate, and
then a badly conditioned measurement — the UWB pose is the only position source
and its frame offset is itself being estimated — can move the state by metres.

So the filter has a trade-off it does not currently bound: **it can neither
reject forever nor accept without limit.**

## 6. Open decision

Three ways to bound it, and they are not exclusive:

1. **Bound the escape update.** During an escape, apply the update with inflated
   measurement noise, or clamp the position step per update. The state keeps
   moving toward the measurement but cannot jump.
2. **Refuse implausible samples in the controller.** The hardware provider
   rejects a sample whose implied speed exceeds a bound (a few m/s), with a named
   reason, in the same style as the age and finiteness checks. This protects the
   D5 tokens without touching the estimator, but the controller then sees no
   state at all during the event.
3. **Leave it and rely on the model's robustness.** Not recommended: the
   excursion is 27 times the training maximum at that offset.

Recommendation: 1 for the estimator and 2 as defence in depth. Both need the
operator's decision, because 1 changes a validated filter and 2 changes the
engagement behaviour.

## 7. Consequence for the integration

* Stage B may proceed: the estimator supplies the root channels of the history,
  and the body channels come from forward kinematics, which is now validated
  (`tools/x2_kinematics/README.md`).
* Before any hardware engagement, the jump must be bounded. A single 2.4 m step
  inside a 0.16 s history window is a large, out-of-distribution input.
* The staleness limit (100 ms) does not help here: the sample is fresh, it is
  simply wrong.

## 8. Limitations

* One capture, one robot, one session. The jump rate (3 events in 103 s) is an
  observation, not a rate estimate.
* Magnitudes only. A yaw error would rotate the stored vector without changing
  its length; the frame offset converged to +40.66 deg with sigma 2.38 deg, and
  the yaw's motion-time behaviour was measured separately in the level 1 report.
* No independent ground truth exists for the motion phase, which is the reason
  the packed quantity is compared against the training scale rather than against
  truth.
