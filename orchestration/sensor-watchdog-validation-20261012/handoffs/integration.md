# Runtime integration handoff — sensor watchdog repair (receive-path diagnostics)

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker`, primary checkout, baseline `140d787`.
Stage: "Runtime integration" in `docs/plan/PLAN-sensor-watchdog-repair-20261012.md`.
Owner scope: `hardware_runtime.{h,cc}`, `CMakeLists.txt`, runtime wiring tests, focused
operator documentation.

Status: code complete in the primary checkout. Focused ROS-free validation passed.
**Full controller compile: pending, not passed.** The parent owns that gate and forbids use of
the shared x2-humble build/install tree. No commit, push, release, install, robot access, or
remote host access was performed. Nothing is staged (`git diff --cached` is empty).

## 1. Changed files (this stage)

| File | Change |
| --- | --- |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_runtime.h` | Include `receive_diagnostics.h`; `JointStateCallback` takes its `ReceiveTopic`; `LogReceiveDiagnostics(long long, bool)` declared; three new members (`receive_diag_`, `last_receive_diag_us_`, `receive_diag_latch_logged_`). |
| `x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc` | File-local using-declarations for the helper; `kReceiveDiagPeriodUs` and `SourceStampStateName`; pre-registration of the six sensor groups; the subscription loop passes each joint group's diagnostic topic; four callbacks instrumented; `LogReceiveDiagnostics` added; the control loop emits 1 Hz and latch snapshots before every `continue`. |
| `x2_controller/x2_rl_deploy_controller/CMakeLists.txt` | `src/receive_diagnostics.cc` added to the controller target; new `x2_receive_diagnostics_tests` target (links `pthread`) and new `x2_runtime_wiring_tests` target, both registered with `add_test`. |
| `x2_controller/x2_rl_deploy_controller/tests/runtime_wiring_tests.cc` | New. Source wiring checks for the runtime, the header and the build. |
| `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md` | New. Operator notes for the new log line, the latch snapshot and the triage table. |

Consumed without change (component owner files): `receive_diagnostics.{h,cc}`,
`tests/receive_diagnostics_tests.cc` (receive-diagnostics worker);
`safety_supervisor.{h,cc}`, `tests/safety_time_tests.cc` (safety-core worker).
No config file was touched. The default config bytes are unchanged.

New standalone test file owned by this stage: `tests/runtime_wiring_tests.cc` (untracked).

## 2. Contract implemented

1. **Register fixed groups before the runtime threads start.**
   `ConstructRuntime` calls `safety_.RegisterSensors(sensor_groups)` immediately after
   `safety_.SetThresholds(thresholds)`. The list is `group_order_` (`arm`, `head`, `leg`,
   `waist`) plus `"torso_imu"` and `"chest_imu"`. A registered group is unarmed with no
   timestamp, so registration cannot arm a group or time one out. `chest_imu` stays unarmed
   until `ChestImuCallback` marks it under `requires_torso_imu_`, so the requirement scope is
   preserved. The call is before `CreateSubscriptions` and before all three `std::thread`
   creations.
2. **Bounded callback diagnostics.** Each of the four callbacks calls `OnCallbackEntry` before
   the sensor mutex, `OnLockAcquired` immediately after it (joint and both IMU callbacks), and
   `OnUpdateCommitted` after the sample is written and after `safety_.MarkSensor`/`MarkJoy`.
   Callback entry alone never marks safety freshness and never writes sensor data. `/joy` takes
   no sensor mutex, so it records no lock wait.
3. **Bounded emission.** `ControlLoop` emits one 1 Hz line and exactly one latch snapshot per
   process. Both calls sit before `CheckLoopGap` and before every `continue` in the loop, so
   command, observe-only and latched modes all report. The timer is `kReceiveDiagPeriodUs`
   (1 s). The latch snapshot is one-shot (`receive_diag_latch_logged_`), and it is also written
   once as an `evidence_.Event("receive_diagnostics", ...)`.
4. **Evidence fields.** Each topic prints `cb`, `done`, `in_flight`, `recv_us`,
   `gap_us=last/max`, `lock_us=last/max`, `dur_us=last/max`, `stamp` state and `age_us`. Receipt
   age, gap, lock wait and duration are monotonic-domain values. `age_us` is a header-domain
   value. The two domains are never subtracted. A value of `-1` means "not available".
5. **Preserved.** 100 ms critical timeout, group classes and thresholds, first-sample arming,
   first-reason irreversible latch, stop priority, policy/estimator/frozen D5 behavior,
   executor topology and QoS. The command publishers, publishers count and subscription set are
   unchanged. `MarkSensor` keeps its existing entry-time value; the diagnostic receipt age uses
   the commit time (see section 6).

## 3. Validation — what ran

Working directory: `x2_controller/x2_rl_deploy_controller`.

| Command | Result |
| --- | --- |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O1 -Iinclude tests/runtime_wiring_tests.cc src/receive_diagnostics.cc -o /tmp/x2_runtime_wiring_tests` then `/tmp/x2_runtime_wiring_tests .` | build exit 0, `runtime_wiring_tests: all checks passed`, exit 0 |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -pthread -Iinclude tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc -o /tmp/x2_receive_diagnostics_tests` then 3 runs | build exit 0; `assertions=142 failures=0`, exit 0 (3/3) |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -Iinclude tests/safety_time_tests.cc src/safety_supervisor.cc -o /tmp/x2_safety_time_tests` then 3 runs | build exit 0; `assertions=873 failures=0`, exit 0 (3/3) |
| `hardware_logic_tests` target sources compiled at `-O1 -DNDEBUG -Iinclude -I/usr/include/eigen3` (`xargs -P 8`), linked with `-lyaml-cpp` | build exit 0; `hardware logic tests: all passed`, exit 0 |

Negative controls for the wiring test (scratch copies under `/tmp`, removed from the repo):

- Pristine baseline `140d787` sources (obtained with `git show`): **54 checks fail**. The test
  detects the unfixed runtime, the unfixed header and the unfixed build wiring.
- Perturbation 1, the 1 Hz emission moved after the loop-gap `continue`: 2 checks fail.
- Perturbation 2, `safety_.MarkJoy` deleted from `JoyCallback`: 2 checks fail.
- Perturbation 3, `pthread` removed from the diagnostics test target: 1 check fails.

The new `x2_receive_diagnostics_tests` and `x2_runtime_wiring_tests` targets were not built by
CMake or colcon. They were compiled and run by hand with equivalent flags. `add_test`
registration is therefore registered but not yet exercised.

## 4. Prepared, not run

The full controller compile needs rclcpp, aimdk_msgs and onnxruntime. This host has no ROS
(`/opt/ros` absent). The prepared command is:

```
cd /home/agiuser/projects/x2_docker && ./build_controller.sh sim
```

The supervisor replied: the parent owns this compile, the shared x2-humble build/install tree
must stay untouched, and the workflow must label the full compile **pending, not passed**.
The parent will snapshot the final source and use a private workspace/container. The sim lane
builds with `BUILD_TESTING` on, so it will also compile the two new test targets.

The ignored directory `.cross-aarch64/workspace/src/x2_rl_deploy_controller/` holds an older
copy of the runtime. `cross-aarch64/container/build-workspace.sh` regenerates it on every cross
build, so it is not a second source of truth. It was left untouched.

## 5. Skipped checks

- No ROS runtime test, no node spin, no real topic flow: no ROS is installed on this host.
  `tests/runtime_wiring_tests.cc` replaces it as a source wiring check.
- No ThreadSanitizer run on `hardware_runtime.cc`: it cannot be compiled here. The component
  owners already ran TSan on `safety_supervisor.cc` and `receive_diagnostics.cc`. This stage
  adds no new shared mutable state: the helper owns one mutex, and `last_receive_diag_us_` and
  `receive_diag_latch_logged_` are control-loop only.
- No aarch64 cross build, no packaging, no deployment, no robot test: not authorized.

## 6. Inspection result: the stale-set comparison (no change made)

Task item: inspect the stale-set comparison for age-driven high-rate evidence.

Finding: `ControlLoop` compares `safety_.StaleNonCriticalGroups(now_ms)` with
`last_stale_noncritical_groups_` and writes an evidence event when the two differ. Each entry
is `(group, age_ms)`, and `age_ms` grows every cycle. So the two vectors differ every cycle
while a non-critical group is stale, and the event `sensor_stale_report` is written at the
control-loop rate (measured 600 ms then 602 ms, vectors unequal). `EvidenceLog::events_` is an
unbounded `std::vector<std::string>` and is flushed to `events_<run>.jsonl`, so this path is a
pre-existing unbounded evidence growth. It exists at baseline `140d787` and is not caused by
this stage.

Decision: not changed. The bounded diagnostic contract of this stage (1 Hz per-topic line plus
one latch snapshot) does not depend on it, and criterion "no widening of scope" applies. The
minimal fix, if the parent wants it, is to compare group names only and print the ages at the
transition. Exact locations: `src/hardware_runtime.cc` (the `stale_noncritical !=
last_stale_noncritical_groups_` block) and `include/x2_rl_deploy_controller/evidence_log.h`
(`events_`).

## 7. Residual risks and limitations

- **Full compile pending.** The new code has no compiler check yet. Risk: a type or overload
  error in `hardware_runtime.{h,cc}`. The wiring test checks text, not types.
- The wiring test is text-coupled on purpose. A rename fails it loudly. It is a wiring check,
  not a runtime proof of behavior.
- **MarkSensor timestamp is unchanged.** The watchdog still records the callback entry time
  (`now_us`), while the diagnostic receipt age uses the commit time. The two can differ by the
  lock wait. This is deliberate: the existing `receive_mono_us` provenance and every consumer
  of it stay unchanged.
- The header age assumes the message header clock and `this->now()` are the same clock. This is
  the same assumption as the measured-state assembly. On a clock mismatch the helper reports
  `future` or an unusable age, never a fabricated age.
- The 1 Hz line continues in latched mode by contract. It is bounded at 1 Hz per process.
- Software evidence only. No physical or robot validation. The diagnostics do not establish the
  historical stall cause.

## 8. Handoff paths

- This handoff: `sensor-watchdog/integration.md` (this file).
- Operator notes: `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md`.
- New test: `x2_controller/x2_rl_deploy_controller/tests/runtime_wiring_tests.cc`.
- Component handoffs: `sensor-watchdog/core.md`, `sensor-watchdog/diagnostics.md`.
- Test binaries for the parent's re-run: `/tmp/x2_runtime_wiring_tests`,
  `/tmp/x2_receive_diagnostics_tests`, `/tmp/x2_safety_time_tests`,
  `/tmp/x2_hardware_logic_tests` (host `/tmp`; rebuild commands are in section 3).

Recommended next step: fresh source review against `140d787` (the parent authorized this), then
the parent-owned full compile in a private workspace. Label the compile pending until it runs.
