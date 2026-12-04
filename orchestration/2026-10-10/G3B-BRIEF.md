# G3b brief: the D5 runner behind the seam

You are the writer for gate G3b, the second half of gate G3. Parent is the orchestrating agent. Work
in the worktree you are given. **Do not commit**; the parent verifies and commits.

## Read first, in order

1. `/home/agiuser/projects/x2_docker/docs/plan/PLAN-runner-ownership-refactor.md` from the
   **absolute primary path** (it is not in this branch). Read sections 2, 3, the G3 row of section 4,
   section 6 decisions 24 to 33, **section 7** (the open question that governs your scope), section 8,
   section 10, section 11.
2. On this branch: `orchestration/2026-10-09/G1B-ACCEPTANCE.md` (the runner pattern you follow),
   `orchestration/2026-10-10/G2-ACCEPTANCE.md`, `orchestration/2026-10-09/G3A-ACCEPTANCE.md` and
   `orchestration/2026-10-10/G3A-ACCEPTANCE-PARENT.md`.
3. The seam: `policy_runner.h`, `policy_manager.h`, `policy_engine.h`, `source_runners.h`,
   `vae_runner.h` and `vae_runner.cc`. **Copy the `VaeRunner` shape**, which the parent has already
   verified: injected engine, own service thread, non-blocking `Produce`, history not carried across a
   standby, and a reference clock that advances only on an acceptance receipt.
4. The D5 lane: `diffusion_controller_lane.{h,cc}`, `diffusion_runtime.{h,cc}`,
   `diffusion_planner_worker.cc`, `diffusion_bundle.{h,cc}`, `diffusion_numerics.{h,cc}`.

## Scope: one runner, as an offline component

Wrap the `DIFFUSION_TRACKING` lane as a `PolicyRunner`. This is the sixth runner and the last lane.
The lane is simulation-only and stays behind `--simulation`; nothing here enables the robot.

**This gate delivers an offline component, not a live lane.** Section 7 of the plan records that no
gate makes the runtime adopt the manager, so the runtime has no manager member, no runner
registration, no observation feed, no `Tick()` call and no publishing from `ReadPublishable()`.
`gate G2b` is undecided. Therefore: **do not touch `hardware_runtime.cc` or `hardware_runtime.h`.**
Build the runner and prove it offline, exactly as G1b and G2 did. A clean tree with a named gap is
worth more than a half-wired runtime.

## The lane maps onto the seam already

The parent read the lane's phases from the integration test. Map them, do not re-invent them:

| Lane phase | Seam meaning |
|---|---|
| `Prepare` starts the lane against the retained closure | `Prepare()` / `Warm()` on the runner's own service thread |
| bootstrap records the eight committed pairs | part of prepare; zero-filled history for now, see below |
| the discarded warmup | part of prepare; **keep the discard semantics exactly** |
| the lane reports READY | `IsReady()` — a cadence-coverage guarantee, not a warmup flag |
| explicit activation | the manager's ownership commit |
| the owner dispatches an action | `Produce()`, one action per tick from the accepted plan |

G3a already separates `Preload` from `Start`, and preloads the encoder, decoder and planner worker at
startup before any thread exists. Reuse that; do not create a second way to start the lane.

## Requirements

1. **Non-blocking `Produce`.** Post, then return the latest completed candidate for the current
   generation or an explicit no-candidate. The parent has measured that a blocking `Produce` loses
   ownership for both the source runners and `VaeRunner`; do not reintroduce it.
2. **`Warm()` never blocks the manager thread**, and prepare runs on the runner's own service thread.
3. **Zero-filled history for now**, absent past rows rather than synthetic ones. Section 8 is explicit
   that this is superseded-by-design and that G4 removes it. **Do not reintroduce the publisher's
   nominal-pose hold special case**: the predecessor runner keeps owning and keeps producing, so no
   exception is needed. That special case is what invariant 3 forbids.
4. **History changes only after a matching successful command-path acknowledgement.** A receipt moves
   history; a plan that was merely produced does not.
5. **`IsReady()`** means an accepted plan with enough horizon left for the declared cadence. A runner
   that cannot yet sustain fresh commands must not report ready.
6. **No fabricated action.** No zero action, standing action, safe hold, nominal-pose substitute or
   automatic recovery. A missing or malformed asset, or an incompatible interface, fails explicitly.
7. **Exact cleanup**: `closed == true` and `worker_alive == false`, with the worker reaped.
8. **Reentry after a standby establishes fresh history** (decision 31). A runner must not continue
   from a previous run's history.
9. **The frozen D5 contract does not move**: 135 + 32 = 167 tokens, 99-D conditioning, 31-D action, a
   41-row window, 20 DDIM updates, 50 Hz, statistics-only normalisation with no projection matrix.
   `max_fallback_ticks` stays warning-only, with source age and plan horizon as the hard guards.

## Constraints

- Do not touch the four G5 watchdog unit sites: `grep -c 'now_ms / 1000LL'` must stay **4**.
- Do not change the seam, the `PolicyManager` protocol, `IsReady()` semantics, the 100 ms watchdog,
  `safety_supervisor`, the command composition, or the frozen canonical-trace columns.
- Do not change the bundle descriptor, the installed release, or `diffusion_bundle.cc`'s `cpu_ort`
  requirement.
- Do not add an engine cache, and do not widen the execution provider to sessions decision 29 keeps
  on the CPU.
- Do not run anything on PC2. No live engagement, simulator run, DDS run or controller launch.

## Tests: the bar

Every new behaviour lands with a test **shown to fail when its fix is reverted** (decision 19). Name
the revert and the failure count. A revert that produces no failures is a coverage gap: say so
explicitly instead of counting it as evidence.

At minimum: non-blocking `Produce` under a deliberately slow engine while the current owner keeps
producing; `Warm()` does not block and prepare runs on the runner's own thread; `IsReady()` false
until a plan is accepted with horizon; zero-filled history is absent rows, not synthetic ones; a
rejected or unacknowledged plan does not move history; the warmup discard behaves as before; a
faulted or reset lane produces no command and never becomes active; cleanup leaves `closed == true`
and `worker_alive == false`; and reentry does not reuse earlier history.

The existing suites must still pass: the manager suite, the G1a command-path suite, G1b's runner
suite, the VAE runner checks, the safety-time suite, and the two ORT suites. The canonical stream at
`orchestration/g1a-baseline/canonical-command-stream.csv`, sha256 `6766acf6…`, must stay
byte-identical.

## If you need a decision

Stop that direction, state the question and the evidence that would settle it, and continue with
something else in scope. Do not guess, do not invent a substitute for a missing asset, and do not
widen this gate into the runtime.

## Handoff format

Separately: what you implemented and where; the exact commands you ran with results; evidence paths;
what you did NOT verify; every revert you tried with its failure count and which ones you judged
insufficient; and any question you paused on. Cite file and line for every claim about existing
behaviour.
