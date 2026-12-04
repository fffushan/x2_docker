# Safety-core handoff — sensor watchdog repair

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker` (primary checkout, baseline `140d787`).
Component owner: safety core only.
Owned files (modified):

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/safety_supervisor.h`
- `x2_controller/x2_rl_deploy_controller/src/safety_supervisor.cc`
- `x2_controller/x2_rl_deploy_controller/tests/safety_time_tests.cc`

No commit, push, install, robot access, or remote host access was performed.
No CMake, config, `hardware_runtime`, or diagnostic-helper file was changed.
Nothing was staged (`git diff --cached` is empty).

## 1. Confirmed runtime caller threads (measured from source)

| Thread | Creates at | Supervisor calls |
| --- | --- | --- |
| ROS executor (main spin) | subscriptions at `hardware_runtime.cc:777`, spin in `main.cc` | `MarkSensor` (joint/IMU callbacks), `MarkJoy` (joy callback) |
| Inference loop | `hardware_runtime.cc:834` | `MarkAction` (through `PolicyManagerConfig::mark_action`), `Latch`, `latched()`/`reason()` |
| Control loop 500 Hz | `hardware_runtime.cc:833` | `CheckLoopGap`, `CheckSensors`, `CheckJoy`, `MarkTilt`, `CheckTilt`, `StaleNonCriticalGroups`, `CheckAction`, `WorstSensorAgeUs`, `Latch` |
| Keyboard loop | `hardware_runtime.cc:835` | `latched()`/`reason()`/`detail()`/`tilt()`, `Latch`, `PrintStatus` (`WorstCriticalSensorAgeUs`, `StaleNonCriticalGroups`) |

Writer/reader pairs that cross threads:

- `sensors_`: written by the ROS executor thread, read by the control loop and the keyboard
  thread.
- `action_`: written by the inference thread, read by the control loop.
- `joy_`: written by the ROS executor thread, read by the control loop.
- `latched_`/`reason_`/`detail_`: written by the control loop, inference, and keyboard threads;
  read by all four.

Single-thread fields: `last_loop_tick_ms_` (control loop), `last_tilt_ms_`/`tilt_above_since_ms_`
(control loop), `limit_saturation_count_` (atomic), `last_tilt_deg_` (atomic, read by keyboard
status).

## 2. Repairs

1. **Sensor/action/joy cross-thread freshness.** Added `sources_mutex_` (one non-recursive
   mutex). Every read and write of `sensors_`, `action_`, `joy_`, and the
   `noncritical_stale_warn_ms_` throttle map now takes the lock. `CheckAction`/`CheckJoy` copy
   `action_`/`joy_` out of the lock before `Latch`, so no nested lock.
2. **Concurrent startup vector access.** Added pre-registration API and made vector growth
   lock-safe. `MarkSensor` still inserts an unseen group (backward compatible). Registration
   inserts unarmed, timestamp-less sources only; it never arms a source and never rewrites an
   existing one.
3. **Latch metadata publication.** `Latch` now writes `reason_`/`detail_` then stores
   `latched_ = true` with release ordering, all under `latch_mutex_`, and returns immediately
   for any later call (first reason wins). A reader that observes `latched() == true` (acquire)
   always sees the complete winning pair.
4. **Public reader synchronization.** `reason()`/`detail()` lock `latch_mutex_` and keep the
   `const std::string&` return type. `StaleNonCriticalGroups`, `WorstSensorAgeUs`, and
   `WorstCriticalSensorAgeUs` lock `sources_mutex_`. `latched()` and `tilt()` stay lock-free
   atomics.

Preserved: 100 ms critical timeout, group classes (`non_critical_groups`,
`unmonitored_groups`), first-sample arming, irreversible first-reason latch, stop priority,
policy/estimator/frozen-D5 behavior, executor topology, QoS.

## 3. Exact integration API

```cpp
// Call once in the HardwareRuntime constructor, after safety_.SetThresholds(...) (line 538)
// and before CreateSubscriptions(...) (line 777).
void SafetySupervisor::RegisterSensor(const std::string &group);
void SafetySupervisor::RegisterSensors(const std::vector<std::string> &groups);

// Recommended production values (the six groups the runtime marks today):
safety_.RegisterSensors({"arm", "head", "leg", "waist", "torso_imu", "chest_imu"});
```

Contract:

- A registered group is unarmed with `last_ms = -1`. `CheckSensors` skips it until its first
  `MarkSensor`, so registration cannot arm or time out a source that has no sample.
- Registration is idempotent. Re-registering an armed group changes nothing.
- Register before the subscription callbacks can run. `main` spins after construction, so the
  constructor is a safe point.

## 4. Field ownership and thresholds

- `thresholds_`: set by `SetThresholds` before threads, read-only after. Not locked.
  `sensor_timeout_ms` (100 ms) applies to balance-critical groups; `action_timeout_ms`
  (100 ms) to RL actions; `loop_gap_latch_ms` (100 ms) to the control-loop gap;
  `joy_timeout_ms` (1000 ms) to `/joy` in PS5 mode; `non_critical_sensor_timeout_ms` (500 ms)
  is report-only; `tilt_limit_deg` (60 deg) and `tilt_sustain_ms` (500 ms) drive the fall
  watchdog. No threshold value was changed.
- `noncritical_stale_warn_ms_` throttle map: control-loop only, updated under
  `sources_mutex_`, printed to stderr at most once per second per group.
- Loop-gap tick: control-loop only, unguarded.
- Tilt timers: control-loop only, unguarded; `last_tilt_deg_` atomic for the status reader.
- Saturation counter: atomic, read for the run summary.

## 5. Validation evidence (local, ROS-free)

Commands run from `x2_controller/x2_rl_deploy_controller`:

- Build and run focused suite, Release/NDEBUG, no `-pthread` (matches the CMake target, which
  has no pthread link):
  `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -Iinclude tests/safety_time_tests.cc src/safety_supervisor.cc`
  Result: build exit 0; `safety_time_tests: assertions=873 failures=0`; 10/10 repeat runs clean.
- Existing safety suite `hardware_logic_tests` (links `safety_supervisor.cc`): build exit 0,
  `all passed`, exit 0.
- ThreadSanitizer, `-fsanitize=thread`, fixed code:
  `setarch x86_64 -R ./tsan_tests` (ASLR off; plain TSan fails with `unexpected memory
  mapping`, an environment limit). Result: exit 0, **0 TSan warnings**.
- Negative control: a scratch copy with the old latch order and unlocked `MarkSensor` fails the
  new tests in 5/5 runs (`FAIL ...: !inconsistent`) and TSan reports 11 data races plus 2
  heap-use-after-free. The fixed code is clean. This shows the new tests detect the original
  defects.
- These commands were repeated after the final source state (the non-critical warning change
  below): focused suite `assertions=873 failures=0`; TSan exit 0 with 0 warnings;
  `hardware_logic_tests` all passed.
- A check with two stale non-critical groups shows two `REPORT (no latch)` lines. The buffered
  warning keeps every stale group's line, so the reporting path is not reduced.

New tests added to `tests/safety_time_tests.cc`:

- Pre-registration never arms a source (`Worst*AgeUs == -1`, no stale report).
- Registration is idempotent and never re-arms a live source.
- 100/101 ms boundaries: critical sensor (allowed/latch), action, loop gap; 1000/1001 ms joy;
  500/501 ms non-critical report with no latch.
- Concurrent sensor freshness: 6 producer threads (joint groups + IMUs) against 3 reader
  threads; no spurious latch, ages remain 0.
- Legacy unregistered vector growth under a concurrent reader.
- Concurrent action and joy freshness with the inference/subscription writer and the control-loop
  reader, plus the post-race boundary and latch irreversibility.
- Latch metadata coherence: concurrent writers offer matching `r:<k>`/`d:<k>` pairs; every reader
  that sees `latched()` must see one complete, self-consistent pair (200 rounds).
- First-reason-wins under 8 concurrent latches; a later `Latch` cannot overwrite the pair.

## 6. Limitations and residual risks

- No ROS/`rclcpp`/`onnxruntime` on this host, so the full controller binary and
  `diffusion_integration_tests` could not be compiled here. The public API is additive and the
  getter signatures are unchanged, so existing callers are source-compatible.
- TSan needs `setarch -R` in this environment; the failure without it is an environment limit,
  not a code defect.
- The runtime integration stage must still call `RegisterSensors` before the threads start.
  Until then, `MarkSensor` grows the vector safely under the lock, but late growth is not the
  intended production path.
- A concurrency test cannot prove the historical stall cause. This repair removes the identified
  shared-state defects; it does not attribute the field freeze.
- Software validation only. No physical or robot validation is claimed.

## 7. Recommended next step

Runtime integration: add `safety_.RegisterSensors({"arm","head","leg","waist","torso_imu",
"chest_imu"})` at the seam in section 3, then run `hardware_logic_tests` and the focused build.
