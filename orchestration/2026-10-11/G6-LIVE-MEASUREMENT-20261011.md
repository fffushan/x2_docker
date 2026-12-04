# G6 live measurement — first synchronous-manager numbers

Date: 2026-10-11 (+08). Source: three operator trials, analysed offline from the recorded
evidence. Reproducer: `analysis/g6_live_measurement/analyze.py`, output `summary.json`.

Scope labels: these are **simulation** measurements of the software. No hardware was used.
Model quality is **not assessed**. The trials were run by the operator before the action-watchdog
unit fix was installed, so their latches come from the sensor and tilt watchdogs only.

## 1. Runs

All three used `config/hardware/x2_sim_diffusion_gpu.yaml`: denoiser provider `cuda`, history
`zero_fill`, bootstrap member `vgk001`, harness release enabled.

| Run (UTC) | Policy | Owner seconds | Stop reason |
| --- | --- | --- | --- |
| `20261011T032533Z` | `vgk8-baseline` | 34.36 | `tilt_exceeded` (95.0 deg) |
| `20261011T033017Z` | `vgk8-dropout20` | 40.73 | `operator_stop` (keyboard `0`) |
| `20261011T033145Z` | `vgk8-dropout50` | 52.75 | `sensor_stale` (head silent 502 ms) |

Every run reached: model preload, JOINT_DEFAULT transition and hold, `RL_BLEND`, manager-owned
release of the simulation harness 3 ms after the blend, `RL_ACTIVE`, then diffusion ownership
(generation 4 for the whole owner window).

## 2. Manager tick and action cadence

| Metric | `baseline` | `dropout20` | `dropout50` |
| --- | --- | --- | --- |
| **Accepted-command rate** (from the evidence `inference_seq` span) | **49.98 Hz** | **49.99 Hz** | 48.89 Hz (window contains the stall) |
| Accepted-command interval | 20.01 ms | 20.00 ms | 20.45 ms |
| Manager tick wall time, median / p99 / max | 1.66 / 3.46 / 7.01 ms | 1.67 / 2.97 / 3.88 ms | 1.69 / 2.98 / 4.43 ms |
| **Evidence row rate** (sampler, not the command rate) | 47.36 Hz | 47.41 Hz | 47.37 Hz |
| Evidence row interval, 20 ms / 22 ms counts | 580 / 685 | 720 / 797 | 929 / 1107 |
| Sampled action age, median / p99 / max | 10.17 / 20.60 / 20.73 ms | 9.34 / 20.47 / 20.63 ms | 10.22 / 638 / **1166** ms |

Interpretation:

- **The 50 Hz claim holds, and it is a claim about accepted commands.** `inference_seq` increments only
  when the manager accepts a command (`hardware_runtime.cc`, `latest_inference_.seq = ++inference_seq_`
  inside the `command_accepted` branch), so the 49.98-49.99 Hz is the accepted-command rate, not a
  tick attempt rate. The p99 tick wall time is under 3.5 ms, about one twelfth of the 20 ms period.
- **The 20 ms / 22 ms alternation is an artefact of the evidence sampler, not of the control loop.**
  `HardwareRuntime::ControlLoop` records a row when `NowUs() - last_evidence_us_ >= 20000`, and it
  evaluates that test once per control-loop iteration. The loop runs at 500 Hz, so its iteration
  period is 2.000 ms and every recorded gap is an even 2 ms multiple: 20 ms when the 20 ms boundary
  is first crossed on the tenth iteration and 22 ms when it is crossed on the eleventh. That yields a
  mean row interval of 21.11 ms and a 47.4 Hz row rate. Two independent checks:
  - accepted commands 1717 over the window (49.977 Hz, 20.009 ms) against 1628 recorded rows; a
    21.113 ms sampler over that window predicts **1627** rows, and 1628 were recorded;
  - the unfiltered file has the same 47.4 Hz cadence from its first row, while the state is still
    `1` (startup, no action, `action_age_us = -1`), so the row rate cannot depend on acceptance.
  The interval is therefore a property of the recording, and the command cadence is 20.01 ms.
- **The recorded `action_age_us` is a sampled value, so its median is not control latency.** The
  sampled instant drifts against the 20.009 ms command refresh, so the recorded age climbs from 0 to
  about one refresh interval and resets. Only the **max** (~20.7 ms, about one period) is meaningful;
  the ~10 ms median is half the sampling interval and must not be quoted as latency.
- The `dropout50` action age rose to 1.17 s at the end. A stall of that size is not a sampling
  artefact: the command stream genuinely stopped, because the simulator was closed first (section 4).

### Evidence-quality defect found while explaining the interval

The sampler aims for a 20 ms cadence (2500 ring samples, about a 50 s window) but its test is
quantised by the 2.000 ms loop, so it records at 21.11 ms and under-samples the 50 Hz command
stream by about 5 %. It also inflates the recorded action age as described. Wording in an earlier
version of this record called the 47.4 Hz an **accepted-action rate**; that was wrong. A one-line
change (test `>= 19000`, or count loop iterations) would make the cadence exactly 10 iterations.
This is **not applied** - it changes an evidence artefact and needs a decision.

## 3. Attitude and outcome

| Metric | `baseline` | `dropout20` | `dropout50` |
| --- | --- | --- | --- |
| Body tilt start / median / max / end (deg) | 1.18 / 12.54 / 94.62 / 94.62 | 1.54 / 10.85 / 20.61 / 14.28 | 6.88 / 7.18 / **10.63** / 7.35 |
| First tilt above 20 deg | +19.85 s | +26.57 s | never |
| First tilt above 30 deg | +24.63 s | never | never |
| First tilt above 60 deg | +33.89 s | never | never |

- `vgk8-baseline` **fell**, 34 s after taking ownership, and latched at 95 deg. This is much longer
  than the ~3 s topple of the installed `tennis-d5-cpu` bundle, but it is still a fall.
- **A fall is a policy-quality outcome, not controller behaviour.** Operator determination
  (2026-10-11): the D5 model topples the robot, and that is a model problem. The controller side did
  what it must in every one of these runs: it handed over, decoded a current row on each 50 Hz tick,
  kept the accepted-command cadence at 49.98-49.99 Hz, and published commands from a plan that was
  15 ms old against a 0.5 s limit. Do not read a fall as a controller defect and do not count it as a
  controller item. The line between the two is: a fall is the closed-loop result of the policy's
  commands, and the evidence needed to judge it is the command stream (`act`), the gains (`kp`/`kd`)
  and the observation, all of which schema-2 evidence now records.
- **Attribution of the falls is closed by decision (2026-10-11).** The `tennis-d5-cpu` topple (~3 s) and
  the `vgk8-baseline` fall (34 s) are policy-quality outcomes, not controller items, and no attribution
  analysis is required. The data to do it exists (section 5) if it is ever wanted, so the closure is a
  decision about priority, not a gap in the evidence.
- `vgk8-dropout20` and `vgk8-dropout50` **did not fall** in their windows. `dropout50` held 7.2 deg
  median tilt for 52.75 s, the most stable attitude of the three.
- The two history-dropout arms are the ones trained to tolerate absent history. The zero-filled
  start presents exactly an absent history, and these two runs are the first evidence that the
  dropout training helps under the deployed start condition. This is a bounded observation from one
  trial each and is **not** a stability or quality result.

## 4. The `dropout50` stall was the operator closing the simulator, not a controller fault

`dropout50` ended because the `head` sensor group stopped for 502 ms. The cause is resolved by the
operator (statement, 2026-10-11 +08): **the simulator was closed first.** The recorded timeline is
consistent with that and adds detail:

| Fact | Value |
| --- | --- |
| D5 ownership window | 31.264 s to 84.016 s relative, 2500 rows |
| First row with an action age above 100 ms | **51.70 s after the handover** |
| Head `sensor_age_us` at that first stall row | 0 us (the head group was still fresh) |
| Head silence to the `sensor_stale` latch | about 500 ms, then the run ends |
| Recording after the stall began | 51 rows, 1.054 s |

Mechanism: closing the simulator stops the physics steps. The D5 lane then has no new snapshot to
plan from, so it stops producing accepted commands and the action age grows to 1.17 s. The head
group's publishing stops in the same shutdown, and the head was still a checked group at that time,
so `sensor_stale` fired 502 ms later. This is the second candidate of the two considered earlier in
this section, and it is now the established cause for this run.

Still retracted from an earlier version of this section: the claim that a missing head group starves
the observation. `HardwareRuntime::BuildManagerObservation` fails only when a joint has *never been
received*; a joint that stops publishing keeps its last sample and is reused. A stale head group
does not by itself block the observation.

Consequences:

- The same operator action now ends the run about 400 ms earlier as `action_stale` instead of
  `sensor_stale`, because the action watchdog is live and the head is unmonitored. The reason string
  then points at the real cause. That is **expected behaviour, not a defect**.
- Closing the simulator before the controller therefore stops the robot faster than before. It is a
  normal shutdown path, not a fault to investigate.

### The head silence is long-standing, not new

A scan of every recorded run shows `sensor_stale: head silent for 501/502 ms` in runs from
2026-09-27 onwards, in diffusion and non-diffusion runs, and alongside many `normal_end` runs that
never latched. Given the resolved cause for `dropout50`, the same explanation applies: the simulator
is closed while the controller is still running, so the head group stops publishing and the watchdog
fires before the controller itself stops. The pattern is benign and end-of-run. Earlier occurrences
are **not individually re-examined**, and no other cause is excluded for them.

## 5. Recorded evidence is better than previously stated

Earlier notes say the evidence CSV holds only 79 runner-input values and no diffusion command.
That was true for the earlier schema. These runs use `evidence_schema_version = 2`, and for the
diffusion rows the recorder writes:

- `act0..30` — raw normalised action, live;
- `tgt0..30` and `pub0..30` — physical target and published command, live and equal;
- `kp0..30`, `kd0..30` — the **bundle gains**, measured on the wire as `kp = [120, 100, 100, 150, …]`
  and `kd = [5, 4, 4, 5, …]`, which are the VGK8 vendor gains;
- `obs0..101` — the runner input, 79 live channels.

Still missing: the 99-value decoder conditioning and the rich inference trace. `action_age_us` is
the age of the last inference, not the age of the inference input.

This means a repeat fall **can** now be attributed to the command stream, the gains or the
observation, using the existing recorder. No recorder change is required for that.

## 6. What this closes and what stays open in G6

Closed by these runs:

- manager tick rate and manager tick cost, measured;
- harness release discipline: the release is recorded 3 ms after `RL_BLEND`, at the first committed
  diffusion command;
- diffusion ownership duration, action age and attitude, measured for three policies.

Closed by decision (2026-10-11 +08): the refactor owes no further live evidence.

The operator closed the remaining live-evidence items. **Closed means not required, not "measured and
passed".** They stay unmeasured and each one is re-opened only for the reason below.

| Item | Closure basis | Re-open if |
| --- | --- | --- |
| Live predecessor continuity on a **failed** handover | the fallback contract is proven offline: `policy_manager_tests` and `runner_tests` cover a failed successor, the predecessor continuing, and a single commit | a live successor fault happens and the record cannot show which lane published |
| First-action conditioning freshness and the receipt/history rows | schema-2 evidence records the published command (`act`/`pub`), the gains (`kp`/`kd`) and 79 live observation channels, which is enough for attribution; only the exact 99-value decoder conditioning is absent | an attribution question needs the conditioning values themselves |
| Standing-settle parity | a pre-existing robot-behaviour question, not a refactor acceptance item | the settle transient is investigated on its own terms |
| The odometry-readiness failure of the first nominal attempt | one occurrence, before controller startup, never reproduced; the D5 lane now has explicit snapshot liveness and validity refusals | it recurs |

Answered, not open: the 20/22 ms recorded interval is the evidence sampler's quantisation (section 2),
and the accepted-command cadence is 20.01 ms.

Also resolved and not an open item: the `head`-silence cause. The operator closed the simulator first
(section 4), so the head group stops publishing while the controller still runs. It is benign and
end-of-run, and the head is no longer in the watchdog path at all.

### Closed by decision: the deferred group (2026-10-11 +08)

The operator also closed the deferred group and repeated that **no further tests are wanted**. None of
these is implemented. "Closed" here means **not planned**, and the limitation stays true.

| Item | What it is | Closure basis | Cost if it is ever wanted |
| --- | --- | --- | --- |
| Faulted-runner restart / re-registration | **feature, absent**: `RegisterRunner` and `MarkFault` exist, there is no unregister or restart | a lane that stops producing commands now damps the robot through the live action watchdog, which is safe and observable; automatic recovery could mask faults | a bounded restart with a recorded fault reason; moderate |
| Rich inference trace and the 99-value conditioning | **config flag**, and at most one field | the trace exists (`diagnostic_trace.enabled`, schema `x2_inference_trace_v2`, with capture/drop/IO counters); it was not enabled in those runs | one config line, plus one field if the conditioning is absent from `observation` |
| Legacy key-to-lane mapping | **decision** | the current mapping is accepted | a table change only |
| Live stale-plan and exhausted-plan command behaviour | **test** | the logic is covered by the offline fixtures | one live run |
| TensorRT qualification | **environment** | the local provider library is a stub; CUDA meets the timing budget | image work, no code |
| Hardware qualification, G4 reference bootstrap, root-motion estimator (D6) | hardware access and features | not required and not authorized; the lane keeps `zero_fill` | separate projects |

Limitations that stay true after these closures: the G4 reference bootstrap is **not implemented** and
the lane still refuses any history mode other than `zero_fill`; there is **no** automatic runner
recovery, so a stalled owner damps the robot and needs a controller restart; the diagnostic trace is
off by default; hardware behaviour is **not tested** and **not authorized**.
