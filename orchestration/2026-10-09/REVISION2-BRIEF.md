# G0 revision 2 brief (2026-10-09 +08)

You wrote this seam and revised it once. Round 1 of the read-only review found four blockers; you
fixed them and the parent verified all four by independent execution, so that work stands. Round 2 of
the review then returned **BLOCK again**, and the parent reproduced every new defect by execution.

This is a **bounded, surgical round**: fix the six items below, add falsifiable tests, update the
spec. Do not restructure beyond what the fixes require.

## 1. What round 2 found, with the parent's raw evidence

`logs/diagnostics/runner-seam-review-20261009/revision2-results.txt` in the primary repo holds the
full output. The lines that matter:

```text
IND6  finding1 fault-during-commit: accepted=1 owner='successor' readable=1 tag_runner='successor'
IND7  finding2 generation-reuse:    reengage_same_epoch=1 warmed=1 accepted=1 owner='r' tag_generation=1
IND8  finding3 faulted-successor:   end_calls=0 warming_slot='successor' reengage_ok=1 rewarm_ok=1
IND9  finding4 shared-adapter:      reengage_idle_ok=1 predecessor_produce_calls_delta=0
IND10 finding5a throw-once:         accepted=1 owner='predecessor' latched=0
IND11 finding5b throw-once:         accepted=0 owner='' latched=1 pred_state=4 pred_state_owning=1
```

`OwnershipState` ordinals: `kUnknown=0 kStandby=1 kWarming=2 kReady=3 kOwning=4 kFaulted=5`.

## 2. Fix these six items

### 2.1 Blocker: a successor that faults during the commit is published as owner

`IND6`: a runner whose `IsFaulted()` is false when checked, then sets its fault flag inside
`Acknowledge()`, is still published as the owner and is publishable. The commit re-checks fault only
*before* the acknowledgement and before `BeginOwnership()`.

**Fix:** re-check `IsFaulted()` immediately before the snapshot store, and treat an observed fault as
an abort of the commit — no snapshot store, the candidate is not accepted, and the runner is
quarantined. The manager must be the last authority on whether a runner may own.

### 2.2 Blocker: `Reengage()` does not enforce a new epoch

`IND7`: `Reengage("r", 1)` on a runner already at generation 1 succeeds, and a stale generation-1
candidate is then accepted, contradicting the header and the spec.

**Fix, by construction, not by a check:** the manager allocates the epoch itself. Change the signature
so the caller cannot supply one — `bool Reengage(const std::string& runner_id, std::string* error)` —
and have the manager increment a monotonic epoch counter that can never be reused. Update the header,
the spec, and every test call site. If you keep a generation argument for any reason, state the
reason in the handoff; the default is that you remove it.

### 2.3 Major: a faulted warming runner is never stopped, and re-warm runs without cleanup

`IND8`: `end_calls=0` after a faulted successor is quarantined, the warming slot still names it, and
`Reengage()` then clears the local fault so `Warm()` succeeds again with no cleanup. A worker or model
session from the first warm may still exist.

**Fix:** on fault, stop the warming runner (`EndOwnership(StandbyReason::kFault)` or the equivalent
your interface declares) and clear the warming slot. Refuse `Reengage()` and `Warm()` for that runner
until cleanup is confirmed, or require re-registration. Record the cleanup outcome in the fault
record.

### 2.4 Major: an idle `Reengage()` starves the active owner

`IND9`: observations are keyed by adaptor only. `Reengage("successor", ...)` while `predecessor` owns
and both share the adaptor `"adapt"` erases the owner's observation, so the next tick produces no
fresh command for a healthy owner.

**Fix:** key observations per runner (and per epoch), not per adaptor. No operation on one runner may
affect another runner's input. Update `ObservationAdapterInput` / `SetObservation` /
`SubmitObservation` and the spec accordingly.

### 2.5 Major: a callback exception continues the tick

`IND10`: after the acceptance callback throws once, the tick continues, accepts the predecessor's
candidate, publishes it with `latched=false`, and silently clears the latch.
`IND11`: with no predecessor candidate, the snapshot ends ownerless and latched — correct — but the
predecessor's runner slot still reads `kOwning`, which then blocks `Reengage()` and `Retire()` for it.

**Fix:** a callback exception aborts the remainder of the tick. Do not accept the predecessor's
candidate in that tick. Preserve the latch. Repair the runner slot state so no slot reads `kOwning`
while the snapshot has no owner. A one-time throw must never be recoverable except by an explicit
`Reengage()`.

### 2.6 Minor: `READY` is never cleared, counters are ambiguous, admission is undocumented

- Set the slot back to `kWarming` when a readiness check returns false, or document `READY` as a
  permanent preparation state and expose current readiness through a separate accessor. Choose one
  and make the spec say which.
- `candidate_rejections()` mixes owner-failure, successor output-path failure and commit failure.
  Split it into clearly named counters, or rename it so its meaning is exact. Diagnostics only, but
  evidence depends on it.
- Document the cadence admission rule (finite positive `hz`, `minimum_ready_window_ticks > 0`) in
  `docs/plan/PLAN-runner-ownership-seam.md`, and add a test that rejects an invalid cadence —
  `CadenceAdmissionHasNoValidityWindow` currently does not.

## 3. The requirement that matters most: falsifiable tests

Round 2 found that **three of your four blocker regression tests can pass without their fix.** The
clearest case: `SwappedRunnerTagIsNeverVisibleWithPreviousOwner` initialises `callback_consistent =
true`, installs the probe, and never asserts the probe ran — so if the callback never fires, the test
passes vacuously.

Therefore, for **every** item above:

1. add the test;
2. revert the fix locally, run the test, and confirm it **fails**;
3. restore the fix, run it, and confirm it passes;
4. report in the handoff the exact revert you tried and the failure you observed.

Also strengthen the four existing blocker tests so they cannot pass vacuously: assert that the probe
callback actually ran (a counter, not a boolean that starts true), and assert the values the fix is
responsible for rather than a fixture default.

## 4. Constraints

- Only these files, plus the spec and `CMakeLists.txt` (additive): `policy_runner.h`,
  `policy_observation_adapter.h`, `policy_manager.h`, `policy_manager.cc`,
  `tests/policy_manager_tests.cc`, `docs/plan/PLAN-runner-ownership-seam.md`.
- Do not touch `hardware_runtime.cc`, the D5 lane or runtime, the config schema, the safety
  supervisor, or any other pre-existing file except the additive CMake target.
- No ROS, ONNX Runtime, simulator or hardware. The seam stays ROS-free and ORT-free.
- The seam stays **time-free**. No clock, no command-age test, no validity window. This is settled and
  is not up for reconsideration.
- Fail closed everywhere. Never fabricate a command. No automatic recovery.
- No `git add`, no commit, no push, no branch switch. Leave the worktree dirty.

## 5. Evidence to produce

Run exactly this and paste the raw output:

```bash
cd /home/agiuser/projects/worktrees/x2_docker/runner-seam-20261009T160517+0800
g++ -std=c++17 -O1 -Wall -Wextra -I x2_controller/x2_rl_deploy_controller/include \
    x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc \
    x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
    -pthread -o /tmp/policy_manager_tests && /tmp/policy_manager_tests
```

Clean compile, no warnings from your files, exit 0.

Then rewrite `orchestration/2026-10-09/handoff.md`:

1. Status: `complete` / `partial` / `blocked`.
2. File list with freshly recomputed SHA-256 values.
3. The interface as it now stands, and every deviation from this brief with the reason.
4. A table: one row per item in section 2, the test that proves it, and **the revert you tried and
   the failure it produced**.
5. The exact commands you ran and their raw output.
6. **Not tested**: state plainly that the seam is not integrated, that nothing was built with ROS or
   ORT, that no simulator, controller, harness, hardware or robot ran, that the CMake target was not
   built, and that the live action-watchdog unit defect is untouched by design.
7. Open questions.

Do not claim the design is validated. If you cannot finish an item, mark the handoff `partial` and
name exactly which item is missing and why.