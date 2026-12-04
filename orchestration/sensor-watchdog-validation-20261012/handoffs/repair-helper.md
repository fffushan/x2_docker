# Receive-diagnostics repair handoff — age sentinel collision fix

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker` (primary checkout, baseline `140d787`).
Component owner: receive diagnostics only.
Plan item: "Accepted review repairs" — "Reserve receipt-age `-1` for unavailable samples."

No commit, push, install, robot access, or remote host access was performed.
No CMake, config, runtime, `safety_supervisor`, `evidence_log`, or core test file was changed.
Nothing is staged (`git diff --cached` is empty).

## 1. Owned files (changed this stage)

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/receive_diagnostics.h`
- `x2_controller/x2_rl_deploy_controller/src/receive_diagnostics.cc`
- `x2_controller/x2_rl_deploy_controller/tests/receive_diagnostics_tests.cc`

All three are new/untracked files from the earlier diagnostics stage; this stage edits them
only. The tracked modifications in `git status` (`CMakeLists.txt`, `hardware_runtime.{h,cc}`,
`safety_supervisor.{h,cc}`, `safety_time_tests.cc`) belong to other stages.

## 2. Reproduced defect

The parent reproduced the defect (`/tmp/x2-sensor-watchdog-gate-0Kkhxt/capture-time-repro.cc`):

```
completed=1 receipt_age_us=-1 snapshot_now=1001 completion_time=1002
```

`Capture` derived `receipt_age_us` from the caller's pre-lock `now_mono_us`, but it copied the
completion under the helper lock. A commit that lands in that window made the difference
negative. Before the fix, the exact `-1` collision read as "no sample has ever been committed"
while `completion_count` was 1. Larger negative differences printed as raw negative microseconds.

## 3. Fix

One shared expression now derives both monotonic ages in `src/receive_diagnostics.cc:19-22`:

```cpp
long long DerivedAgeUs(bool clock_available, bool have_event, long long now_mono_us, long long event_mono_us)
{
  if (!clock_available || !have_event) return -1;
  return now_mono_us > event_mono_us ? now_mono_us - event_mono_us : 0;
}
```

Used at `src/receive_diagnostics.cc:112-114` for `entry_age_us` and `receipt_age_us`.

## 4. Exact field semantics

`TopicDiagnostics` gains one field. `ReceiveSnapshot` and `TopicState` are unchanged in shape.

| Field | Domain | Semantics |
| --- | --- | --- |
| `last_entry_mono_us` | monotonic | actual time of the last callback entry; -1 when no entry |
| `entry_age_us` **NEW** | monotonic | `now_mono_us - last_entry_mono_us`; -1 when no entry or no snapshot clock; saturates at 0 |
| `last_completion_mono_us` | monotonic | actual time of the last committed sample; -1 when no completion |
| `receipt_age_us` | monotonic | `now_mono_us - last_completion_mono_us`; -1 when no completion or no snapshot clock; saturates at 0 |

Rules, for both derived ages:

- `-1` is reserved for "unavailable": the snapshot clock was not supplied (`now_mono_us < 0`),
  or the event has not happened (`callback_count == 0` for `entry_age_us`,
  `completion_count == 0` for `receipt_age_us`).
- `0` is a SATURATED age. It means the recorded event is at or after the supplied snapshot
  clock, because a commit or entry landed between the caller's clock sample and the helper lock.
  A saturated 0 is an available value, not the sentinel.
- A value below `-1` is never emitted.
- The real times are preserved: `ReceiveSnapshot::now_mono_us`, `last_entry_mono_us`, and
  `last_completion_mono_us` stay exact, so a consumer can see the saturation and reconstruct
  the ordering. No timestamp is invented.
- Both ages use the same rule and the same monotonic domain. `entry_age_us` shows how long the
  open callback has been inside; use it with `in_flight > 0` to time a stuck callback.

Source (header) domain is unchanged and stays distinct:

- `stamp_state == kFuture` when `last_source_stamp_us > source_now_us`. In that state
  `source_stamp_age_us == -1`. A future header is never clamped to 0 and never reported fresh.
- `stamp_state == kOk` gives `source_stamp_age_us == source_now_us - last_source_stamp_us`,
  which is always >= 0 in that branch.
- `kMissing`, `kUnknown`, and `kNoSample` also give `source_stamp_age_us == -1`.

## 5. Validation evidence (local, ROS-free)

Working directory: `x2_controller/x2_rl_deploy_controller`.

Release build and run:

```
g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -pthread -Iinclude \
    tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc -o /tmp/x2_rd_fix
/tmp/x2_rd_fix
```

- Build exit 0, no warnings.
- `receive_diagnostics_tests: assertions=175 failures=0`.
- 5/5 repeat runs exit 0.

Parent repro, rebuilt against the fixed source (parent artifact read-only):

```
g++ -std=c++17 -O2 -pthread -Iinclude \
    /tmp/x2-sensor-watchdog-gate-0Kkhxt/capture-time-repro.cc src/receive_diagnostics.cc -o /tmp/x2_rd_repro
/tmp/x2_rd_repro
```

- Prints `completed=1 receipt_age_us=0 snapshot_now=1001 completion_time=1002`.
- The sentinel collision is gone. `-1` no longer appears with `completion_count = 1`.

ThreadSanitizer (`setarch -R` is needed in this environment):

```
g++ -std=c++17 -fsanitize=thread -g -O1 -pthread -Iinclude \
    tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc -o /tmp/x2_rd_tsan
setarch x86_64 -R /tmp/x2_rd_tsan
```

- exit 0, `assertions=175 failures=0`, zero TSan warnings.

Negative controls (scratch copies in `/tmp`, removed after the run):

- A copy without saturation (`return now_mono_us - event_mono_us;`) fails 5 assertions,
  including the repro case at `tests/receive_diagnostics_tests.cc:351,366,370,430,477`.
- A copy that treats a future header as fresh (`else if (false)` instead of the future test)
  fails 2 assertions at `tests/receive_diagnostics_tests.cc:275,276`.

## 6. Tests added or extended

New `TestSaturatedAges` and extended concurrent checks in
`tests/receive_diagnostics_tests.cc`:

- Reproduces the parent repro shape exactly: entry 1000, commit 1002, `Capture(1001)` gives
  `receipt_age_us == 0`, `last_completion_mono_us == 1002`, `now_mono_us == 1001`,
  `entry_age_us == 1`.
- Commit newer than the snapshot clock by 1 us and by more us: both saturate to 0.
- Exact boundary: `now == completion` gives 0; `now == completion + 1` gives 1.
- Unavailable: no completion gives `receipt_age_us == -1`; no entry gives `entry_age_us == -1`;
  `now_mono_us == -1` gives -1 for both even with a committed sample.
- In-flight entry age: a blocked callback shows growing `entry_age_us`; an entry newer than the
  snapshot clock saturates at 0 while its `receipt_age_us` stays -1.
- Concurrent snapshots: the three reader threads now assert the sentinel contract on every
  topic (`completion_count > 0` implies `receipt_age_us >= 0`; no value below -1), while their
  clock lags the writer and ages saturate.
- Existing tests cover the healthy path, withheld callback, blocked-before-update, missing and
  future stamps, and topic independence.

## 7. Limitations and residual risks

- Diagnostics only. This helper is not part of the safety decision. The fix does not change the
  100 ms critical limit, sensor classes, first-sample arming, stop priority, or first-reason
  latch.
- The integration in `src/hardware_runtime.cc:3267` still prints `recv_us=` from
  `receipt_age_us`. It now prints a saturated 0 instead of -1 in the race, which is the intended
  repair. The runtime stage owns adding `entry_us=` for the new `entry_age_us` field and the
  operator-doc column; that file is outside this stage.
- A saturated 0 and a true 0 are both 0. A consumer that needs to separate them must compare
  `now_mono_us` with `last_completion_mono_us`/`last_entry_mono_us`, which the snapshot keeps.
- No live ROS-graph evidence. The 1 Hz line and the latch snapshot have never been produced by a
  running node in this stage.
- Software validation only. No robot or physical validation was performed; not authorized.
- This fix does not establish the historical stall cause.

## 8. Recommended next step

Runtime/evidence integration (separate, serial stage):

1. Add `" entry_us=" + std::to_string(topic.entry_age_us)` to the diagnostic line in
   `src/hardware_runtime.cc`, next to `recv_us=`.
2. Update the operator doc: `entry_us` times the open callback; `recv_us` saturates at 0 when a
   commit follows the sampled snapshot clock; `-1` means unavailable.
3. Keep the truncation fix and the same-iteration latch capture in the runtime stage.
