# G3c brief: close the two G3b verification gaps

You are the writer for gate G3c. Parent is the orchestrating agent. Work in the worktree you are
given. **Do not commit**; the parent verifies and commits. This is a bounded round: two specific gaps,
nothing else.

## Why this round exists

G3b delivered `DiffusionRunner` and passed, but its acceptance record names two weaknesses. The parent
verified both are real. Close exactly these two.

### Gap 1: the runner is never exercised against the real closure

Nothing in the tree constructs `DiffusionRunner` with `MakeDiffusionRunnerBackend`. The production
backend in `diffusion_lane_backend.cc` is compiled into the controller target and never driven by a
test, so the seam between the runner and the real lane is compiled but **unexercised**. That is the
largest remaining gap in gate G3.

Add a test that drives the runner through the production backend against the **real closure**:
prepare, bootstrap, the discarded warmup, `IsReady()`, activation, and `Produce()` returning a real
action, ending in a clean release with `closed == true` and the worker reaped.

Use `tests/diffusion_integration_tests.cc` as your model. It already solves every practical problem
here: it takes the bundle directory and the worker binary as arguments, it resolves the deterministic
planner fixture as a sibling of the worker binary (`:916`), and it handles the fixture worker's
requirement that the denoiser asset carry the `FXD1` marker (`tests/diffusion_planner_fixture.cc:125`)
without substituting a synthetic asset for a missing one. **Follow its conventions rather than
inventing new ones**, and reuse its fixture approach so this test stays deterministic.

Take the bundle directory as a command-line argument, exactly as that test does. Do **not** hard-code
the host path used by the CMake cache default; that path is what makes one `ctest` entry fail inside
the container today.

### Gap 2: a guard that hangs instead of failing

The D5 runner's non-blocking property is currently guarded by a test that **deadlocks** when the
property is reverted. The writer's revert attempt exited `124` with zero failure lines, and it
correctly refused to count that as evidence. For the sibling runners the same property produced clean
counted failures: 12 for G1b, 14 for G2.

Replace that guard with one that **fails** rather than hangs: bound the wait, assert the bound, and
report a clear failure when `Produce` or a tick exceeds it. Then show it failing when the property is
reverted, with a failure count, the way the sibling runners do. A hung test cannot be distinguished
from an infrastructure stall by a future reader, so this guards a real property badly.

## Constraints

- Do not touch `hardware_runtime.{h,cc}`. Runtime adoption is outside this gate and G2b is undecided.
- Do not change the runner's delivered behaviour: `Produce` stays non-blocking, `Warm` stays
  non-blocking, and a standby still clears the episode so a later `Warm` starts with eight fresh
  absent rows (decision 31).
- Do not change the frozen D5 contract, the seam, the `PolicyManager` protocol, `IsReady()`
  semantics, the 100 ms watchdog, or the command composition.
- Do not reintroduce the publisher's nominal-pose hold special case.
- Keep the four G5 watchdog sites: `grep -c 'now_ms / 1000LL'` must stay **4**.
- Do not run anything on PC2. No live engagement, simulator, DDS or controller launch. No GPU work.
- Do not add an engine cache or widen the execution provider.
- **If a missing asset blocks you, fail explicitly.** Never write a synthetic stand-in for a real
  asset: that is the invariant this whole workstream leans on.

## Acceptance bar

- The new real-closure test passes, and it fails when the runner-to-lane wiring is broken. Name that
  revert and its failure count.
- The replaced guard fails on revert with a **counted** failure, not a timeout.
- The existing suites still pass with 0 warnings under `-Wall -Wextra -Wpedantic`: the manager suite,
  the G1a command-path suite, G1b's runner suite, the VAE runner checks, the D5 runner and runtime
  suites, the safety-time suite, and both ORT suites.
- The canonical stream at `orchestration/g1a-baseline/canonical-command-stream.csv`, sha256
  `6766acf6…`, stays byte-identical.
- Record what you could **not** verify. The bounded sim rehearsal remains deferred, so G3 stays open.

## Handoff

Separately: what you implemented and where; the exact commands and results; evidence paths; what you
did not verify; every revert with its failure count, and any revert you judged insufficient. Cite file
and line for every claim about existing behaviour.
