# Receive-diagnostics handoff — sensor watchdog repair

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker` (primary checkout, baseline `140d787`).
Component owner: receive diagnostics only.
Component stage: "Receive diagnostics" in `docs/plan/PLAN-sensor-watchdog-repair-20261012.md`.

No commit, push, install, robot access, or remote host access was performed.
No CMake, config, `hardware_runtime`, `safety_supervisor`, or core test file was changed.
Nothing is staged (`git diff --cached` is empty).

## 1. Owned files (new, untracked)

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/receive_diagnostics.h`
- `x2_controller/x2_rl_deploy_controller/src/receive_diagnostics.cc`
- `x2_controller/x2_rl_deploy_controller/tests/receive_diagnostics_tests.cc`

The helper is ROS-free. It does not include `rclcpp`, `safety_supervisor`, or `hardware_runtime`.

## 2. What the helper records

The helper holds one fixed array of `ReceiveTopic` entries. The array never grows.
`ReceiveTopic` has seven values and maps to the runtime receive path:

| `ReceiveTopic` | Runtime topic | Watchdog group / path |
| --- | --- | --- |
| `kJointArm` | `/aima/hal/joint/arm/state` | group `arm` |
| `kJointHead` | `/aima/hal/joint/head/state` | group `head` |
| `kJointLeg` | `/aima/hal/joint/leg/state` | group `leg` |
| `kJointWaist` | `/aima/hal/joint/waist/state` | group `waist` |
| `kTorsoImu` | `/aima/hal/imu/torso/state` | group `torso_imu` (pelvis) |
| `kChestImu` | `/aima/hal/imu/chest/state` | group `chest_imu` (torso mount) |
| `kJoy` | `/joy` | `safety_.MarkJoy` |

Per topic the helper records, with monotonic microseconds:

- callback entry count and completed-update count,
- in-flight count (`callback_count - completion_count`),
- last entry time, last completion time, receipt age,
- callback gap (last and maximum),
- sensor-lock wait (last and maximum),
- callback duration (last and maximum),
- state and value of the last completed header stamp (source domain).

## 3. Exact integration API

```cpp
#include "x2_rl_deploy_controller/receive_diagnostics.h"
using x2_rl_deploy_controller::ReceiveTopic;

// One member in HardwareRuntime.
x2_rl_deploy_controller::ReceiveDiagnostics receive_diag_;
```

Three calls per subscription callback, in this order:

```cpp
void HardwareRuntime::JointStateCallback(const std::string &group,
                                         const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  const long long entry_us = NowUs();                       // steady clock
  const auto ticket = receive_diag_.OnCallbackEntry(TopicForGroup(group), entry_us);  // BEFORE the mutex
  std::lock_guard<std::mutex> lock(sensor_mutex_);
  receive_diag_.OnLockAcquired(ticket, NowUs());            // immediately AFTER the mutex
  ...  // existing sensor_copy_ writes
  safety_.MarkSensor(group, NowUs() / 1000LL);              // runtime safety marking, unchanged
  const bool stamp_valid = !(msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0);
  receive_diag_.OnUpdateCommitted(ticket, stamp_valid,
                                  static_cast<long long>(msg->header.stamp.sec) * 1000000LL +
                                      static_cast<long long>(msg->header.stamp.nanosec) / 1000LL,
                                  NowUs());                  // AFTER the data is committed
}
```

`TopicForGroup` maps `"arm"|"head"|"leg"|"waist"` to the matching `ReceiveTopic`. The IMU and joy
callbacks use `kTorsoImu`, `kChestImu`, and `kJoy`.

Snapshot at 1 Hz and on latch:

```cpp
ReceiveSnapshot snap = receive_diag_.Capture(NowUs(), SourceNowUs());
```

`SourceNowUs()` is the publisher/header clock in microseconds. Use `UsOfStamp` on the header
clock (`this->now()`), or pass `-1` when that clock is unknown. Never pass the monotonic clock.
The returned `ReceiveSnapshot` is a plain value. The caller formats its own log line. The
helper writes no file and keeps no queue.

`SourceStampState` documents the header stamp:

- `kNoSample`: no completed update yet.
- `kMissing`: the last sample had no usable header stamp.
- `kOk`: a usable stamp exists and `source_stamp_age_us` is known.
- `kUnknown`: a usable stamp exists but `Capture` received no source clock.
- `kFuture`: the stamp is ahead of the source clock.

## 4. Semantics and guarantees

- The three calls have one meaning each. `OnCallbackEntry` records only that a callback
  started. It never marks safety freshness, never touches `safety_supervisor`, and never
  changes shared sensor data. Only the runtime call that writes the data feeds the watchdog.
- `OnUpdateCommitted` counts a completion only after the sample is committed. A callback that
  enters and then blocks leaves `completion_count` and `last_completion_mono_us` unchanged, so
  `in_flight = 1` and `receipt_age_us` grows. This is the "withheld callback" and
  "blocked before update" evidence.
- Clock domains are separate. Receipt age, callback gap, callback duration, and lock wait are
  monotonic-domain differences. `source_stamp_delta_us` and `source_stamp_age_us` are
  source-domain differences. The helper never subtracts a header stamp from a monotonic value.
- Missing, unknown-clock, and future header stamps report `source_stamp_age_us == -1`. They
  never produce a plausible positive age and never produce a negative age that a naive reader
  could accept.
- `Capture` is thread-safe and coherent. It copies all topics under one non-recursive mutex.
  A reader can snapshot while a callback is blocked inside the sensor mutex.
- Storage is fixed and bounded. No map, no queue, no string, no heap allocation, no file write.
- Callbacks and completion must be 1:1. `in_flight` is `callback_count - completion_count`.
- Skipping `OnLockAcquired` is allowed. The lock-wait fields then stay `-1`.

## 5. Validation evidence (local, ROS-free)

Working directory: `x2_controller/x2_rl_deploy_controller`.

Standalone build and run (Release, no `-DNDEBUG` difference; test uses `-pthread`):

```
g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -pthread -Iinclude \
    tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc -o /tmp/x2_receive_diagnostics_tests
/tmp/x2_receive_diagnostics_tests
```

- Build exit 0, no warnings.
- Result: `receive_diagnostics_tests: assertions=142 failures=0`.
- 5/5 repeat runs exit 0.

ThreadSanitizer (`setarch -R` is needed in this environment):

```
g++ -std=c++17 -fsanitize=thread -g -O1 -pthread -Iinclude \
    tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc -o /tmp/x2_receive_diagnostics_tsan
setarch x86_64 -R /tmp/x2_receive_diagnostics_tsan
```

- Result: exit 0, `assertions=142 failures=0`, zero TSan warnings.

Negative controls (scratch copies in `/tmp`, removed after the run):

- A copy that turns `kFuture` into a fabricated negative age fails 2 assertions at
  `tests/receive_diagnostics_tests.cc:269` and `:270`.
- A copy that increments `completion_count` on entry fails 32 assertions, including the
  in-flight and withheld-callback cases.
These controls show the tests detect a fabricated age and a lost in-flight callback.

Tests added to `tests/receive_diagnostics_tests.cc`:

- Fixed topic set and stable topic names.
- Healthy callbacks: counts, receipt age, gap, lock wait, duration, source-stamp delta.
- Withheld callback: entry without commit keeps the completion count and grows the receipt age.
- Blocked before update: long lock wait and long duration are recorded separately; maxima are
  retained after a later fast callback; a callback that takes the lock but never commits stays
  visible as in-flight.
- Missing and future stamps: `kMissing`, `kFuture`, and the exact-boundary `kOk` age 0; no
  fabricated or negative age.
- Topic independence: counts, gaps, and maxima never leak across topics.
- Concurrent snapshots: three reader threads against a writer on six topics; snapshots stay
  coherent. A blocked in-flight callback is visible to four readers while it waits.

## 6. Limitations and residual risks

- CMake was not changed (owner scope). The integration stage must add a test target that links
  `tests/receive_diagnostics_tests.cc` with `src/receive_diagnostics.cc` and `pthread`, and add
  `src/receive_diagnostics.cc` to the `x2_rl_deploy_controller` target. The cross build sets
  `BUILD_TESTING=OFF`, so the test target is not cross-built.
- The header clock domain is a runtime choice. The reported `source_stamp_age_us` is correct
  only if the caller passes the same clock as the message header. Passing the monotonic clock
  is a caller error and is documented as forbidden.
- TSan needs `setarch -R` in this environment. Plain TSan fails with `unexpected memory
  mapping`; that is an environment limit, not a code defect.
- These diagnostics record evidence. They do not prove the historical stall cause and they do
  not add a safety decision.
- Software validation only. No robot or physical validation was performed; not authorized.

## 7. Recommended next step

Runtime integration (separate stage):

1. Add `receive_diag_` to `HardwareRuntime` and place the three calls in
   `JointStateCallback`, `TorsoImuCallback`, `ChestImuCallback`, and `JoyCallback` as in
   section 3.
2. Add a 1 Hz status line and a snapshot on latch. Format the snapshot in the runtime; do not
   log per message.
3. Add the CMake sources and the focused test target with `pthread`.
4. Pass `-1` as the source clock if the header clock is not trusted; otherwise pass the
   `this->now()` conversion.
