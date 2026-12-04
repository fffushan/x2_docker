# G0 revision brief (2026-10-09 +08)

You wrote this seam. Your previous run was killed by a 30-minute wall-clock timeout during final
polish. Your deliverables are complete and the parent verified them independently:
`g++ -std=c++17 -O1 -Wall -Wextra` compiles clean and the test binary prints
`policy manager tests: all passed` with exit 0, on the current bytes. Your `orchestration/2026-10-09/handoff.md`
SHA-256 list is stale for five of seven files because you were killed after capturing it. Recompute
it at the end.

This is a **revision round**, not a rewrite. Fix the defects below, keep everything that works, and
update the spec to match.

## 1. What the seam is for

The live controller (`x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc`) has one 50 Hz
owner thread, one 500 Hz publish loop, one `active_policy_`, and a `PublishDamping()` branch that
fires when the owner produces nothing fresh. That branch is what dropped the robot at `a`+`7`: a
policy owned the command path while publishing nothing, so the loop published zero stiffness and the
robot went limp.

The seam must make "owns but cannot publish" **impossible by construction**, and ownership must
transfer only by accept-then-swap.

## 2. The design decision that changed the contract

A read-only independent review returned **BLOCK**. The parent reproduced four blockers by execution.
While resolving them, the user changed one part of the contract. Read this before touching code:

> **The output-validity window is deleted.** There is no `CommandTag::validity`, no
> `Cadence::validity`, no extension rule and no extension cap. The manager is **time-free**: it
> decides *who owns* and *what command*, and never *when*. There is exactly one timing authority —
> the live action watchdog — and it is fed only by genuinely fresh commands.

Rationale, because it changes how you must think about several findings:

- The window leaked a runner-internal concern (buffering) into the manager and created two competing
  bounds for one quantity. That is exactly the confusion the review exposed.
- Slow-frame tolerance is the **runner's own** obligation. D5 already meets it: its accepted plan
  covers 33 rows dispatched one per 50 Hz tick, bounded in practice by the 0.5 s plan source-age
  guard. A runner that cannot sustain its cadence must buffer its own outputs.
- Consequence: **finding 2 ("a healthy owner can remain recorded after its command expires") is
  resolved by construction.** With no time test in the publisher, an owner that has a command always
  has something to publish. Staleness is the watchdog's business, not the manager's.

Required signature and type changes:

```cpp
// no clock argument: the publisher has no time test, only a state test
bool ReadPublishable(PublishedCommand* command) const;

// readiness horizon is expressed in manager ticks so the manager stays time-free
struct Cadence { double hz; bool reference_family; Tick minimum_ready_window_ticks; };

// created_us is provenance and diagnostics only; nothing tests it against a clock
struct CommandTag {
  std::string runner; MonotonicTimeUs created_us; Generation generation;
  PlanId plan_id; StepId step_id;
};

// carried through; the live publisher emits both today
struct JointCommand { /* ... */ std::vector<double> velocity; std::vector<double> effort; };
```

`IsReady()` is restated, and the header comment must say exactly this:

> `IsReady()` returns true only when the runner can publish **a fresh command at its declared
> cadence** with no new external event, for at least `minimum_ready_window_ticks` manager ticks. It
> is not a warmup flag: a runner whose model build finished but whose first plan does not yet exist
> MUST return false.

Two rules that the design now depends on, both of which must appear in the header comments and the
spec:

1. **The acceptance signal fires only for a genuinely new command, never for a republish.** This is
   what keeps the watchdog meaningful. If the manager marked every republished tick, the watchdog
   would be permanently satisfied and the bound would vanish.
2. **A fault releases ownership and the command atomically, and latches the manager.** No
   already-warming successor may be auto-promoted; the operator re-authorises. Otherwise "fault the
   owner" silently becomes automatic recovery, which is forbidden.

## 3. Blockers to fix (all reproduced by the parent, by execution)

Raw evidence lines are in `/home/agiuser/projects/x2_docker/logs/diagnostics/runner-seam-review-20261009/adversarial-results.txt`.

Fix the cause in the implementation, then **add one regression test per item**, named as given, so
the parent can map test to finding.

### 3.1 `SwappedRunnerTagIsNeverVisibleWithPreviousOwner` — blocker 1, most serious

```text
ADV6 transferred=1 | cb1 readable=1 cmd_runner='successor' owner='predecessor'
```

At the handover tick's own acceptance callback, the publisher reads the successor's command while
`owner()` still names the predecessor. Ownership, the command and the generation are not one atomic
state: `owner_id_` is a separate plain member from the atomic `published_` pointer, and the handover
stores the successor snapshot before the predecessor cleanup and before the owner id changes.

**Required fix:** ownership, the command and the generation must live in **one immutable object**
published by a **single** atomic store, on every path — initial commit, handover, fault, retire. It
is never set or cleared separately anywhere. `ReadPublishable` returns that object's command.

### 3.2 `FailedPredecessorCleanupLeavesSuccessorOwningExactlyOneSignal` — blocker 4

```text
ADV4 transferred=0 owner='' readable=1 cmd_runner='predecessor' marks_delta=2 pred_faulted=1 succ_faulted=1 records=0
```

An exception from the predecessor's `EndOwnership` leaves: no owner, yet a publishable command from
the **faulted** predecessor, and the acceptance signal fires **twice** in one tick. No ownership
record. That breaks the ownership invariant, the "no non-owner command" rule, "exactly one signal
per tick", and "records only for successful transfers".

**Required fix:** the swap is one atomic publish of the successor's `{owner, command, generation}`;
predecessor cleanup happens strictly **after** that store. If predecessor cleanup fails, the
successor remains the owner (it already passed the output path) and the predecessor is faulted and
recorded. Exactly one acceptance signal per tick on every path, including failure paths.

### 3.3 `FaultedSuccessorCannotTakeOwnership` — blocker 3

```text
ADV2 warmed=1 owner='successor' transferred=1 succ_faulted_state=0
```

`IsFaulted()` is consulted only for the current owner. A runner returning `IsFaulted() == true`,
`IsReady() == true` and a valid candidate becomes the owner.

**Required fix:** query `IsFaulted()` on the warming successor before `IsReady()` is acted on, before
`Produce()`, and again before the commit. A faulted successor is quarantined and never becomes owner.

### 3.4 `AcceptanceSignalFiresOnlyForFreshCommands` — new rule

Not a review finding; it is the rule from section 2. A republished tick must not call the acceptance
callback. The test must show: N manager ticks where the owner produced one fresh command and then
nothing → exactly one callback, and `ReadPublishable` still succeeding on every tick.

## 4. Other fixes in this round

1. **Cadence admission** (`ADV3 cfg_error=''`): with the window deleted, admission only needs
   `hz` finite and positive and `minimum_ready_window_ticks > 0`. Delete the validity admission.
2. **Output path**: reject **unknown** joint names, but **allow missing** ones. The live publisher
   composes the full robot-model joint set each cycle, filling joints the owner does not declare from
   the last published value (the vendor lane commands 29 of 31 and omits the two head joints). Put
   that obligation in a comment on `PublishedCommand` so it is not lost at G1.
3. **`JointCommand` gains `velocity` and `effort`** and the output path validates them finite.
4. **Add `bool Reengage(const std::string& runner_id, Generation generation, std::string* error)`** so
   a re-engaged runner's stale-result rejection survives. `RunnerRegistration::generation` being
   fixed at registration is a real gap: the live controller bumps its engagement generation on every
   engagement and recovery.
5. **Rename `policy_adaptor.h` → `policy_observation_adapter.h`** and `PolicyAdaptor` →
   `PolicyObservationAdapter`. It currently sits one letter from the existing `policy_adapter.h`,
   which is a live footgun. Update every include and the spec.
6. **Update `docs/plan/PLAN-runner-ownership-seam.md`** so it matches the code: the deleted window,
   the restated `IsReady()`, the two rules from section 2, the atomic-store requirement, the fault
   latch, and the admission rule.

## 5. Out of scope — do not implement

- Integration into `hardware_runtime.{h,cc}`. That is gate G1.
- ROS, ONNX Runtime, any simulator, any hardware.
- **The live action-watchdog unit defect** (`hardware_runtime.cc:2794/2797/2816/2831` pass seconds
  where milliseconds are required). It is a real defect and it is gate G5, deliberately sequenced
  after the ownership work. Do not touch it.
- Routing `a`+6 through the manager, the reference-tracker runner, the D5 runner. All later gates.

## 6. Keep working

- The ten existing test cases must still pass. Adjust only the ones that used the deleted validity
  fields; do not weaken any assertion.
- Do not touch `hardware_runtime.cc`, the D5 lane or runtime, the config schema, the safety
  supervisor, or any other pre-existing file except `CMakeLists.txt` (additive only).
- Fail closed everywhere. No command may be fabricated. No clock may enter the manager.
- No `git add`, no commit, no push, no branch switch. Leave the worktree dirty.

## 7. Evidence to produce

Run exactly this and paste the raw output:

```bash
cd /home/agiuser/projects/worktrees/x2_docker/runner-seam-20261009T160517+0800
g++ -std=c++17 -O1 -Wall -Wextra -I x2_controller/x2_rl_deploy_controller/include \
    x2_controller/x2_rl_deploy_controller/tests/policy_manager_tests.cc \
    x2_controller/x2_rl_deploy_controller/src/policy_manager.cc \
    -pthread -o /tmp/policy_manager_tests && /tmp/policy_manager_tests
```

It must compile with no warnings from your files and exit 0.

Then rewrite `orchestration/2026-10-09/handoff.md`:

1. Status: `complete` / `partial` / `blocked`.
2. File list with **freshly recomputed** SHA-256 values (your previous list was stale).
3. The interface as it now stands, and every deviation from this brief with the reason.
4. A table mapping each of the four blockers and each item in section 4 to the test that proves it,
   with pass/fail.
5. The exact commands you ran and their raw output.
6. **Not tested**: state plainly that the seam is not integrated, that nothing was built with ROS or
   ORT, that no simulator, controller, harness, hardware or robot ran, that the CMake target was not
   built, and that the live watchdog defect is untouched.
7. Open questions.

Do not claim the design is validated. Describe it as implemented and unit-tested offline. If you
cannot finish an item, mark the handoff `partial` and say exactly which item is missing and why.
