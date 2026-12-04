# G0 revision 2 handoff

## 1. Status

complete

Round 2 is implemented and unit-tested offline. It is not integrated or runtime-validated.

## 2. File list and fresh SHA-256

```text
docs/plan/PLAN-runner-ownership-seam.md
x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_runner.h
x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_observation_adapter.h
x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_manager.h
x2_controller/x2_rl_deploy_controller/src/policy_manager.cc
x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc
x2_controller/x2_rl_deploy_controller/CMakeLists.txt
```

Fresh SHA-256 output:

```text
a3b7c25a54855a5cc26973a4e25180740a5a96b4acc33e61a17cfc742cbc57e4  docs/plan/PLAN-runner-ownership-seam.md
ca7d9d8e35c8b386f53982521b8e39a931715332b17ee45b8cd7f9ee3f8f5211  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_runner.h
21988b771129c5099521cc419e89367ca84f4e949129ad01f360926ab4fb4aa1  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_observation_adapter.h
a71f43416effde9d703f4e59b4e1817c092ff9a3a06f35389596d1bb4e6b83a9  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_manager.h
63853041818f0f8a951cfbc550560404e287605a935d760b1114c00a15ce00d8  x2_controller/x2_rl_deploy_controller/src/policy_manager.cc
5b4e6f3fc7a9f47b67515fc50a30afd219cb3535b5f7eb2656724768fcbd6af9  x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc
9b5bac8407a8d489df2db0d911a777301a4133d9d17bb6fe09e50b8f29387930  x2_controller/x2_rl_deploy_controller/CMakeLists.txt
```
## 3. Interface and deviations

The interface now stands as follows.

- `policy_runner.h` defines the ROS-free runner value types. `CommandTag` has no validity field.
  `created_us` is provenance only. `Cadence` has `hz`, `reference_family`, and
  `minimum_ready_window_ticks` only.
- `JointCommand` carries position, stiffness, damping, vector velocity, and vector effort.
- `PolicyRunner::IsReady()` uses fresh-command cadence coverage and the minimum manager-tick
  horizon. `SetCurrentTick()` supplies the logical tick. `SetGeneration()` supplies a manager
  allocated epoch.
- `policy_observation_adapter.h` defines `PolicyObservationAdapter` and
  `ObservationAdapterInput`. The name is separate from the existing live `policy_adapter.h`.
- `PolicyManager` has no injected clock and no command-age test. `ReadPublishable` has no clock
  argument.
- `Reengage(runner_id, error)` has no caller generation. The manager allocates a strictly
  increasing epoch and calls `SetGeneration` on the runner.
- Observations are keyed by runner ID and validated against that runner's current generation.
  An idle runner cannot erase an active owner's observation, even when both use one adapter name.
- Ownership, command, generation, and manager latch are fields of one immutable
  `ManagerSnapshot`. Every ownership, accepted-command, fault, and retirement transition uses one
  atomic shared-pointer store.
- The manager checks a successor for faults before readiness, before production, after production,
  after acknowledgement, after `BeginOwnership`, and immediately before the snapshot store.
- A faulted warming runner receives `EndOwnership(kFault)`, loses the warming slot, and records the
  cleanup result. Re-engagement and warm are refused until cleanup is confirmed.
- An acceptance callback exception aborts the tick. The manager preserves the latch and repairs
  orphaned `kOwning` slots before publishing the ownerless latched snapshot.
- `READY` is transient. A false readiness result returns the slot to `Warming`.
- Diagnostics are separate: `successor_output_rejections`, `owner_output_rejections`, and
  `handover_commit_failures`.
- Cadence admission requires finite positive `hz` and positive
  `minimum_ready_window_ticks`. Invalid registrations are refused.

Deviations from `REVISION2-BRIEF.md`:

1. `HandoverContext::swap_timestamp_us` and `OwnershipIntervalRecord::timestamp_us` remain as
   provenance fields and contain zero. Reason: the existing seam and interval schema require these
   fields, while the manager must remain time-free.
2. The safety callback is `std::function<void()>`, not a timestamp callback. Reason: the manager
   cannot become a second timing authority.
3. `PolicyManagerConfig::manager_hz` remains as a configuration admission/documentation value.
   Reason: the brief retains the manager-rate declaration while deleting command validity timing.
4. Runner-side `ObservationTagMatches` retains a clock-shaped helper for runner-owned source-age
   validation. The manager never calls it and never tests observation age. Reason: slow-frame
   tolerance belongs to the runner.
5. The old ten-test function `ExpiredCandidateIsRejected` remains by name. It now proves that an
   old `created_us` is accepted because the manager validity window was deleted. Reason: the old
   behavior has no meaning at this seam.
6. `SetGeneration` is a small optional runner seam method with a default no-op. Reason: the
   manager-generated epoch must reach runners that keep generation-specific plans or observations.
7. The manager sets a runner to `kOwning` before the final pre-store fault check, then clears and
   quarantines it if that check observes a fault. Reason: the check must occur immediately before
   the single atomic store while preserving fail-closed state handling.

## 4. Regression matrix and required revert evidence

Each row names the test, the local fix revert, and the observed failure. Each revert was performed
on a temporary worktree copy of the changed file, followed by compilation and test execution. The
fix was restored after each attempt.

| Item | Test | Result with fix | Exact revert tried | Failure observed after revert |
|---|---|---:|---|---|
| 2.1 fault during `Acknowledge()` cannot commit | `FaultDuringAcknowledgeCannotCommit` | PASS | Removed `post_ack_fault`, `post_begin_fault`, and `pre_store_fault` checks from `policy_manager.cc`. | Exit 1. Six assertions failed: transfer was true, owner was not predecessor, published tag was not predecessor, successor was not faulted, successor cleanup `end_calls` was not 1, and interval count was not zero. |
| 2.2 manager allocates a fresh epoch | `ReengageAllocatesFreshEpochAndRejectsStaleCandidate` and `ReengagedRunnerRejectsStaleGeneration` | PASS | Replaced `const Generation generation = next_generation_++;` with `const Generation generation = slot->registration.generation;`. | Exit 1. Eleven assertions failed, including generation remaining 1, stale candidate acceptance/rejection expectations, and subsequent ownership. |
| 2.3 faulted warming runner is stopped and cleanup gates re-engagement | `FaultedWarmingRunnerRequiresConfirmedCleanup` | PASS | Replaced `must_stop = is_owner || slot.state == kWarming || slot.state == kReady || warming_id == id` with `must_stop = is_owner`. | Exit 1. Three assertions failed: `end_calls == 1`, `Reengage()` refusal, and `cleanup_confirmed == false`. |
| 2.4 observations are per runner | `ReengageIdleRunnerKeepsOwnerObservation` | PASS | Replaced runner-keyed observation erase, store, and lookup expressions with adapter-keyed expressions. | Exit 1. Three assertions failed: owner command acceptance, predecessor produce-count increase, and callback-count increase. |
| 2.5 callback exception aborts and repairs slots | `AcceptanceCallbackThrowAbortsTickAndRepairsSlots` | PASS | Removed the two `if (latched()) return` guards after commit failure and removed orphan-slot repair from `MarkFault`. | Exit 1. Six assertions failed: callback result accepted, callback count, owner empty, latch set, snapshot unreadable, and predecessor not `kOwning`. |
| 2.6a transient `READY` state | `ReadyStateClearsWhenPlanCoverageDrops` | PASS | Kept a false readiness result in the prior `kReady` state instead of assigning `kWarming`. | Exit 1. Two assertions failed: successor state was not `kWarming` in the original no-clear behavior. |
| 2.6b cadence admission | `CadenceAdmissionRejectsInvalidCadence` | PASS | Replaced `ValidCadence()` with an unconditional `true`. | Exit 1. Two assertions failed: invalid registration was accepted and its error was empty. The reverted compile also emitted the expected unused-parameter warning. |

The four prior blocker tests are non-vacuous.

- `SwappedRunnerTagIsNeverVisibleWithPreviousOwner` uses `callback_calls`, requires exactly one
  callback, and checks owner, command tag, and generation equality inside the callback.
- `FailedPredecessorCleanupLeavesSuccessorOwningExactlyOneSignal` compares the callback count
  before and after the transfer and checks successor ownership, readability, predecessor fault,
  successor health, and one interval record.
- `FaultedSuccessorCannotTakeOwnership` compares the callback count and checks predecessor owner,
  successor fault state, and no interval record.
- `AcceptanceSignalFiresOnlyForFreshCommands` checks one callback after one fresh command and zero
  callbacks over four readable republish ticks.

The exact textual revert operations were:

```text
1. In src/policy_manager.cc, delete the `post_ack_fault`, `post_begin_fault`, and `pre_store_fault`
   check blocks in CommitHandover. Compile and run the required test binary.
2. Replace `const Generation generation = next_generation_++;` with
   `const Generation generation = slot->registration.generation;` in Reengage. Compile and run.
3. Replace the `must_stop` expression with `const bool must_stop = is_owner;` in MarkFault. Compile
   and run.
4. Replace runner-ID observation erase/store/lookups with adapter-keyed erase/store/lookups.
   Compile and run.
5. Remove the two post-commit `if (latched())` early-return blocks and remove the orphan-slot loop
   in MarkFault. Compile and run.
6a. Keep the successor slot `kReady` when IsReady() returns false instead of assigning kWarming.
   Compile and run.
6b. Replace ValidCadence() with an unconditional true return. Compile and run.

After each run, restore the saved implementation with:
`cp /tmp/current-r2-manager.cc x2_controller/x2_rl_deploy_controller/src/policy_manager.cc`
(or the corresponding header snapshot for the cadence-counter probe), then run the required
command again. The final implementation was restored before the final passing run.
```

The previous ten protocol cases also pass. The new cadence test rejects zero `hz`. The existing
`CadenceAdmissionHasNoValidityWindow` test proves that an old `created_us` value is accepted and is
not treated as an output expiry.

## 5. Commands and raw output

Required command, run from the required worktree:

```bash
cd /home/agiuser/projects/worktrees/x2_docker/runner-seam-20261009T160517+0800
g++ -std=c++17 -O1 -Wall -Wextra -I x2_controller/x2_rl_deploy_controller/include \
    x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc \
    x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
    -pthread -o /tmp/policy_manager_tests && /tmp/policy_manager_tests
```

Raw output:

```text
policy manager tests: all passed
```

The required compile emitted no warnings from the changed files and exited 0.

Additional checks run:

```bash
g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include \
    x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc \
    x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
    -pthread -o /tmp/policy_manager_tests_pedantic && /tmp/policy_manager_tests_pedantic

g++ -std=c++17 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include \
    -x c++ -fsyntax-only - <<'EOF'
#include "x2_rl_deploy_controller/policy_runner.h"
#include "x2_rl_deploy_controller/policy_observation_adapter.h"
#include "x2_rl_deploy_controller/policy_manager.h"
int main() { return 0; }
EOF

grep -RInE 'rclcpp|onnxruntime|Ort::' \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_runner.h \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_observation_adapter.h \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_manager.h \
  x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
  x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc || true

git diff --check
```

The pedantic test binary printed `policy manager tests: all passed`. The header syntax check,
dependency search, and `git diff --check` produced no output and exited zero.

The exact revert commands and outputs are recorded in section 4. The final hash command is:

```bash
sha256sum \
  docs/plan/PLAN-runner-ownership-seam.md \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_runner.h \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_observation_adapter.h \
  x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_manager.h \
  x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
  x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc \
  x2_controller/x2_rl_deploy_controller/CMakeLists.txt
```

Fresh output is inserted in section 2 after the final file write.

## 6. Not tested / not verified

- The seam is not integrated into `hardware_runtime.{h,cc}` or the live controller.
- Nothing was built with ROS or ONNX Runtime (ORT).
- No simulator, controller, harness, hardware, or robot ran.
- The CMake target was not built. Only the standalone `g++` commands above were run.
- No transport, real adapter, model, planner, policy asset, or live cleanup process was exercised.
- The live action-watchdog unit defect in `hardware_runtime.cc` is untouched by design. It is gate
  G5 and remains out of scope.

The result is implemented and unit-tested offline. It is not a validated controller refactor.

## 7. Open questions

- Gate G1 must provide the concrete robot-model registry and verify one group and joint order for
  every live policy family.
- Gate G1 must define concrete observation adapters and the measured-position source during a
  transfer when the predecessor observation is incomplete.
- Each policy family must declare its minimum readiness horizon W. D5 must keep readiness tied to
  accepted-plan horizon coverage inside the runner.
- Gate G1 must bind the no-argument acceptance callback to the live `MarkAction` path without making
  the manager a second timing authority.
- Gate G1 must bind `ReadPublishable` to the 500 Hz loop. A missing snapshot must be a refusal, not
  fabricated damping or an action-age bridge.
- Faulted-runner restart and re-registration remain outside G0. No automatic recovery is defined.
- The live evidence sink and controlled vocabulary for transfer and fault reasons remain
  unspecified.
