# G2b brief: the runtime adopts the manager

You are the writer for gate **G2b**, the largest and most safety-relevant gate in this refactor. Parent
is the orchestrating agent. Work in the worktree you are given. **Do not commit**; the parent verifies
and commits. **Do not run the simulator**; the parent runs the rehearsal.

## Read first, in order

1. `/home/agiuser/projects/x2_docker/docs/plan/PLAN-runner-ownership-refactor.md` from the **absolute
   primary path** (it is not in this branch). Read all of it, but especially section 2 (target
   architecture: the seam, `IsReady()`, the ownership protocol, threading, the timing contract),
   section 3 (frozen invariants), **the G2b row of section 4**, section 6 (decisions 1 to 33),
   section 8 (the zero-fill relationship), section 10 and section 11 (risks).
2. On this branch: `orchestration/2026-10-09/G0-ACCEPTANCE.md`,
   `orchestration/2026-10-09/G1B-ACCEPTANCE.md`, `orchestration/2026-10-10/G2-ACCEPTANCE.md`,
   `orchestration/2026-10-10/G3A-ACCEPTANCE-PARENT.md`,
   `orchestration/2026-10-10/G3B-ACCEPTANCE-PARENT.md`,
   `orchestration/2026-10-10/G3C-ACCEPTANCE-PARENT.md`, and
   **`orchestration/2026-10-10/G1-LIVE-SMOKE.md`**, which is the first live evidence for this refactor.
3. The seam and the components you are wiring: `policy_runner.h`, `policy_manager.h`,
   `policy_observation_adapter.h`, `source_runners.{h,cc}`, `vae_runner.{h,cc}`,
   `diffusion_runner.{h,cc}`, `diffusion_lane_backend.cc`, `sim_harness_release_listener.{h,cc}`.
4. The runtime you are changing: `hardware_runtime.{h,cc}`. This gate is the one that finally touches
   it. Everything before it deliberately left it byte-unchanged.

## What this gate does

The runtime adopts the manager for **all six lanes whose runners now exist** — standing, the PPO
tracking lane, the 29-joint vendor lane, the `JOINT_DEFAULT` hold, the VAE lane, and the D5 lane. The
gate row lists it; do not reduce it.

1. `HardwareRuntime` gains a `PolicyManager`, registers the runners, and feeds them observations.
2. The policy-specific 50 Hz path is replaced by `Tick()`.
3. The publisher takes its command from `ReadPublishable()`.
4. **All ten direct `active_policy_` assignment sites become manager ownership requests**: the engage
   paths (`RequestStandingPolicy` `:3194`, `RequestTrackingPolicy` `:3344`,
   `RequestVendorTrackingPolicy` `:3526`, `RequestVaePolicy` `:3794`), the operator mid-RL switch
   (`SwitchActivePolicy` `:4162` and `:4187`), both `a`+6 handovers (`ExecuteVaeRecoveryHandover`
   `:3458`, `ExecuteRecoveryHandover` `:4565`), the D5 startup request
   (`ServiceDiffusionStartupRequest` `:3998`), and the observe-only session
   (`EnsureVaeObserveOnlySession` `:4290`). Line numbers are from the current tree; re-derive them.
5. The manager-owned harness release is wired to the manager's ownership-change listener.

**Do not adopt partially.** A hybrid where the manager owns five lanes and the D5 lane still assigns
`active_policy_` directly would leave two ownership mechanisms in one process, which is exactly the
two-authorities failure the plan names as risk 5. Either the manager owns a lane's ownership or the
old path does, and after this gate it is the manager for all six.

## The property this gate exists to protect

This is the change that finally puts the refactor between the policies and the robot. It must be a
**behaviour-preserving** change for the five already-wrapped lanes, and the evidence for that is
mechanical, not rhetorical:

- the canonical command stream must stay **byte-identical** to
  `orchestration/g1a-baseline/canonical-command-stream.csv`, sha256 `6766acf6…`, for every scripted
  scenario it covers;
- the offline suites must all still pass with 0 warnings.

## Invariants that must not move

- **The 500 Hz publisher never blocks** and never reads the manager under a lock a runner can hold. It
  reads the one atomic snapshot, as section 2.4 requires.
- **The 50 Hz manager never blocks.** No `Produce` waits; the G1b ruling is measured, not stylistic: a
  blocking `Produce` loses ownership.
- **`MarkAction` only on a genuinely fresh publish**, and the action watchdog stays exactly 100 ms.
- **The four G5 watchdog unit sites stay broken** (`grep -c 'now_ms / 1000LL'` must still be **4**).
  G5 is a later gate. Do not fix them, do not touch them.
- **No fabricated command, ever.** No zero action, standing action, nominal-pose substitute, safe hold,
  extra clamp, filter, delay, or automatic recovery. Missing or malformed assets fail explicitly.
- **Do not reintroduce the publisher's nominal-pose hold special case.** Section 8 explains why it is
  deleted: the predecessor runner keeps owning and keeps producing, so no exception is needed.
- **`IsReady()` remains the cadence-coverage guarantee**, not a warmup flag.
- Ownership moves only by **accept-then-swap**, and faults release ownership and command atomically.
- The frozen D5 contract does not move, and the bundle descriptor plus `diffusion_bundle.cc`'s `cpu_ort`
  requirement are unchanged.
- `safety_supervisor`, the command composition and the canonical-trace columns are unchanged.

## How to sequence it

This is too large to land as one unreviewable step in a single working session. Sequence it so the
parent can verify each stage, and **report the stages separately in your handoff**:

1. The manager member, runner registration and the observation feed, with no ownership change yet.
2. `Tick()` replacing the policy-specific path, and publishing from `ReadPublishable()`.
3. The ten ownership sites, one group at a time (engage, switch, `a`+6, D5 startup).
4. The harness-release listener wiring.

After **each** stage, the suites must pass and the canonical stream must stay byte-identical. If a
stage cannot hold that, stop and report; do not press on.

## Tests: the bar

- The offline suites, byte-identical canonical stream, 0 warnings under `-Wall -Wextra -Wpedantic`.
- Every converted ownership site with a test showing the manager's ownership record for that
  transition, and the absence of a direct assignment. **Assert on the manager's
  `ownership_intervals()`**, not on a log line.
- A test that the publisher's command comes from `ReadPublishable()` and that `MarkAction` fires only on
  a fresh publish.
- Every new behaviour lands with a revert proof: name the revert and its counted failure count. If a
  revert produces no failures, or hangs, **say so explicitly and do not count it** — two previous gates
  had exactly that problem and the honest handling was the valuable part.
- Do not write a test that can only pass by hanging.

## What you must not do

- Do not run the simulator, a DDS run, a controller launch, or anything on PC2. The parent runs the live
  rehearsal after you are done; a writer-authored live result is not acceptable evidence.
- Do not change `IsReady()` semantics, seams, or the manager protocol to make the wiring easier. If the
  wiring does not fit the seam, that is a finding: report it.
- Do not widen scope to G4 or G5.
- **If you need a decision:** stop that direction, state the question with the evidence that would
  settle it, and continue elsewhere in scope. A clean tree with a named gap beats a guess on the live
  command path.

## Handoff

Separately: the stages and what each changed; the exact commands and results; evidence paths; every
revert with its failure count and which ones you judged insufficient; what you did NOT verify; and any
question you paused on. Cite file and line for every claim about existing behaviour. State plainly if
you did not finish, and where you stopped.
