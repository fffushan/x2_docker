# G2 brief: the VAE runner, the manager-owned harness release, and the a+6 routing

You are the writer for gate G2 of the controller runner/ownership refactor. Parent is the
orchestrating agent. Work in the worktree you are given. Do not merge anything.

## Read first, in this order

1. The master plan, **from the absolute primary path** `/home/agiuser/projects/x2_docker/docs/plan/PLAN-runner-ownership-refactor.md`.
   It does not exist in this branch, which predates it. Read: section 2 (target architecture),
   section 3 (frozen invariants), the **G2 row** of section 4, section 6 decisions 20 to 33,
   section 9, section 11.
2. The acceptance records on this branch: `orchestration/2026-10-09/G0-ACCEPTANCE.md`,
   `orchestration/2026-10-09/G1A-ACCEPTANCE.md`, `docs/plan/G1-PLAN.md`,
   `orchestration/2026-10-09/G1-MEASURE-PRELOAD.md`,
   `orchestration/2026-10-09/G1B-ACCEPTANCE.md` (the gate immediately before yours).
3. The seam as it now stands: `policy_runner.h`, `policy_observation_adapter.h`, `policy_manager.h`,
   `src/policy_manager.cc`, `tests/policy_manager_tests.cc`.
4. G1b's material you build on: `source_runners.h`, `policy_engine.h`, `ort_policy_engine.h`.

## Scope: four items

1. **One new runner, `VaeRunner`.** Wrap the `VAE_TRACKING` lane as a `PolicyRunner`, exactly as G1b
   wrapped the other four: it owns its service thread, its asynchronous prepare, its history and its
   command pipeline; the observation-to-action engine is **injected** so the runner file stays
   ORT-free. `Produce` must be non-blocking, per the G1b ruling: it hands the observation to the
   service thread and returns immediately with either the latest completed candidate for the current
   generation or an explicit "no new candidate". Never fabricate a command.
2. **Move the simulation harness release to the manager**, as an ownership-change listener.
   Semantics are below and are not negotiable.
3. **Route `a`+6 through the manager.** There are **two** handovers, and both are in scope:
   `ExecuteRecoveryHandover` (PPO lane, `src/hardware_runtime.cc:4509`, called from `:2879`) and
   `ExecuteVaeRecoveryHandover` (VAE lane, `:3400`, called from `:2883`). Both are the same `a`+6
   concept: the standing runner assumes command ownership when the motion reaches the handover point.
   Ownership must move through the manager's accept-then-swap protocol, not by assigning
   `active_policy_` directly.
4. **`Reengage(runner_id, generation)` already exists** from G0. Use it. Do not re-add it.

## Terminology, resolved — do not ask about this

The G2 gate row says "VAE runner and reference-tracker runner". Those are **one runner**, not two.
`ActivePolicy` has five lanes (`hardware_runtime.h:91`); G1b wrapped STANDING, TRACKING,
VENDOR_TRACKING and the JOINT_DEFAULT hold, and `DIFFUSION_TRACKING` belongs to G3. The only lane
left is `VAE_TRACKING`. The VAE lane *is* the lane that follows a reference motion
(`vae_tracking_adapter.h:15-25`, `MotionReference`), and no separate reference-tracker symbol exists
anywhere in the tree. Build one runner named for the lane it wraps.

## The release listener: exact semantics

Decision 30 puts the release under the manager. A same-day correction pinned the trigger to the live
code, because the first wording was wrong. The predicate is `SimHarnessReleaseDue`
(`src/runtime_policy_logic.cc:228`, tested at `tests/vae_runtime_tests.cc:487`):

```cpp
if (!sim_configured) return false;   // robot configs never write the sim control file
if (observe_only) return false;      // observe-only never releases
if (already_released) return false;  // one-shot per process
if (vae_active && !unique_step_accepted) return false;
return true;
```

Its `vae_active` argument is `active_policy_ == VAE_TRACKING || DIFFUSION_TRACKING`. So it has
**two branches**:

- a **VAE or D5** owner releases on its first accepted command;
- **every other lane releases on the first evaluation, with no accepted command at all** — test case
  494 checks `SimHarnessReleaseDue(true, false, false, false, false)` is true.

The listener must preserve both branches. It must **not** be simplified to "only on a committed
owner". That would delay the release for the PPO and vendor lanes, which is live behaviour change
nobody authorised. Keep these unchanged and keep keying on them: the call site
(`hardware_runtime.cc:2945-2948`), the `settle_s` window (`:2949-2983`), and the reference hold that
reads `sim_harness_released_` (`:3304`, `:3490`, `:3776`). The write itself (`SimReleaseHarness`,
one-shot, writes `release\n` to `cfg_.sim.ctrl_file` via a temp file and `rename`) stays as it is.

## Invariants you must not break

- The four G5 watchdog unit sites stay broken: `grep -c 'now_ms / 1000LL'` must still return 4. G5
  is a later gate. Do not fix them, do not touch them.
- Do not change the seam's meaning, the `PolicyManager` protocol, or the frozen `IsReady()`
  cadence-coverage semantics.
- Keep the action watchdog at 100 ms and `safety_supervisor` unchanged.
- Never fabricate a command; no standing action, no nominal-pose substitute, no extra clamp, filter
  or delay.
- The command composition and the canonical trace columns are **frozen** (G1a). The G1a baseline at
  `orchestration/g1a-baseline/canonical-command-stream.csv`, sha256 `6766acf6…`, must stay
  byte-identical for the scripted scenarios already covered.
- No bundle-format change. No change to the installed release.
- Every runner file stays ORT-free so the offline identity tests keep their meaning.

## Tests: the bar

Every new behaviour lands with a test that **fails when the fix is reverted** (decision 19). Name the
revert you tried and the failure it produced. Tests that pass without their fix are the dominant
defect class found by earlier reviews.

Required, at minimum:

- the existing suites still pass: the manager suite, the G1a command-path suite, the safety-time
  suite, and G1b's runner suite;
- the release listener fires in **both** branches, and reverting either branch fails its test;
- a `VaeRunner` identity check that the scripted path is unchanged;
- non-blocking `Produce` for `VaeRunner`, proved with a deliberately slow injected engine while the
  current owner keeps producing;
- the `a`+6 route produces **one** ownership record for the transfer and **no** bypass: assert that
  the manager's committed owner changed exactly once and that no direct `active_policy_` assignment
  performs the transfer.

## What you are NOT to do

- **Do not run anything on PC2.** The board is offline. Do not attempt a live engagement, a
  simulator run, a DDS run, or a controller launch. The gate row's sim rehearsal is **deferred** and
  must be reported as deferred, not attempted.
- Do not start a ROS or ORT build of the whole controller unless the offline tests need it. The
  offline targets are the evidence.
- Do not touch `hardware_runtime.cc` beyond what items 2 and 3 require. Do not reformat it.
- Do not commit. The parent reviews and commits.
- Do not add new features, refactors, or "while I was here" changes.

## If you need a decision

Stop that direction, say so explicitly in your handoff, and continue with something else in scope.
Do not guess a semantics change to live behaviour. Report it as an open question with the evidence
that would settle it.

## Handoff format

State, separately: what you implemented; the exact commands you ran and their results; the evidence
paths; what you did NOT verify; every revert you tried with its failure count; and any question you
paused on. Cite file and line for every claim about existing behaviour.
