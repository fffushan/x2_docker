# X2 diffusion runner — structure review

- Date: 2026-10-11, 14:16 (+08) (06:16 UTC).
- Repository: `/home/agiuser/projects/x2_docker`, commit `ca1b370`.
- Scope: read-only review of the D5 diffusion runner structure, before new features are added.
- Method: source reading only. No build, no simulator run, no code change.
- All line numbers refer to commit `ca1b370`.

## 0. Files read

| File | Lines | Role |
| --- | --- | --- |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_runner.h` | 262 | the runner seam (value types only) |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/policy_manager.h` | 229 | manager interface |
| `x2_controller/x2_rl_deploy_controller/src/policy_manager.cc` | 1432 | manager implementation |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_runner.h` | 203 | D5 runner interface |
| `x2_controller/x2_rl_deploy_controller/src/diffusion_runner.cc` | 703 | D5 runner implementation |
| `x2_controller/x2_rl_deploy_controller/src/diffusion_lane_backend.cc` | 284 | runner to lane bridge |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_controller_lane.h` | 245 | simulation lane interface |
| `x2_controller/x2_rl_deploy_controller/src/diffusion_controller_lane.cc` | 930 | simulation lane implementation |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_runtime.h` | 388 | owner runtime interface |
| `x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc` | 3263 | owner runtime, worker protocol, executor |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_types.h` | 303 | frozen value types and identities |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_numerics.h` | 267 | packing, statistics, DDIM, model wrappers |
| `x2_controller/x2_rl_deploy_controller/src/diffusion_planner_worker.cc` | 559 | spawned planner worker |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_sim_provider.h` | 92 | snapshot reader interface |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_bundle.h` | 149 | bundle payload |
| `x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc` | 4668 | host integration (D5 parts read in full) |
| `x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion_gpu.yaml` | — | the live D5 configuration |

Not examined: test bodies (only the suite list), the mjlab training side, the vendor shim
source, the aarch64 release path.

## 1. What the runner is

The D5 runner is one `PolicyRunner`. The manager owns arbitration. The runner owns inference
and adaptation. The manager gives the runner an observation and a manager tick. The runner
returns a command candidate or an explicit no-candidate result. The manager then accepts or
refuses that candidate. Only an accepted candidate changes the published command and the
safety watchdog.

Two rules define the runner design:

1. The manager thread performs all inference that must happen for a command. Only preparation
   (warmup and the first accepted plan) runs on a runner-owned thread.
2. Nothing consumes D5 history except a matching accepted command receipt.

## 2. Layer map

Nine layers exist. Each layer owns one concern.

| # | Layer | Type | Thread | Owns |
| --- | --- | --- | --- | --- |
| 1 | Manager | `PolicyManager` | owner thread | ownership, generation, one immutable published snapshot |
| 2 | Runner | `DiffusionRunner` | owner thread + one service thread | preparation state, held action, candidate, joint-command pipeline, previous action |
| 3 | Backend bridge | `DiffusionControllerLaneBackend` | both threads | nothing; it borrows the lane |
| 4 | Simulation lane | `DiffusionControllerLane` | owner thread + prepare thread | encoder, decoder, snapshot reader, receipt mailbox, reference motion, reset detection |
| 5 | Owner runtime | `DiffusionOwnerRuntime` | calling thread only | history, request scheduler, accepted plan, pending execution |
| 6 | Numerics | `HybridStatePacker`, `RunDdimSampler`, ORT wrappers | calling thread; the denoiser wrapper in the child | no state |
| 7 | Planner worker | `RunDiffusionPlannerWorkerMain` | own process | the only denoiser ONNX session |
| 8 | Measured-state provider | `DiffusionSimSnapshotReader` | calling thread | the last consumed sample id |
| 9 | Host integration | `HardwareRuntime` | owner thread, 500 Hz publisher, keyboard thread | the retained lane, the runner, the evidence record |

Composition happens in `HardwareRuntime`:

- `AdoptDiffusionPolicy` builds the lane configuration from the policy bundle and the
  `sim.diffusion` block (`src/hardware_runtime.cc:1015-1095`).
- `PreloadDiffusionLane` loads the encoder, the decoder and the planner worker during
  controller startup, before any engagement (`src/hardware_runtime.cc:1097-1126`).
- `RegisterDiffusionRunner` builds the runner and registers it with the manager
  (`src/hardware_runtime.cc:1528-1568`).
- `a`+`7` queues a bootstrap request; the owner thread services it
  (`src/hardware_runtime.cc:3876-3976`).

The backend bridge is thin on purpose. It translates runner calls into lane calls and nothing
else. That bridge is the only place where the two vocabularies meet.

## 3. One manager tick, end to end

The manager tick is the control cadence. `PolicyManager::Tick` runs these steps in this order
(`src/policy_manager.cc:1104`):

| Step | Action | Evidence |
| --- | --- | --- |
| 1 | Read the atomic snapshot. Return if the manager is latched. | `:1106-1121` |
| 2 | Give every live runner the current manager tick. | `:1122-1140` |
| 3 | Resolve the owner slot. A snapshot/registry mismatch latches the manager. | `:1145-1153` |
| 4 | Check the owner for a fault. A fault clears the warming slot. | `:1155-1165` |
| 5 | Try the successor first. Ask `IsReady()`. | `:1174-1196` |
| 6 | Resolve the predecessor handover context. | `:1215-1233` |
| 7 | Call `PrepareHandover` once per warming attempt. | `:1226-1232` |
| 8 | Call `Produce` for the successor. | `:1245-1255` |
| 9 | Evaluate and publish the candidate; commit the handover. | `:1262-1310`, `:1000-1097` |
| 10 | If no transfer happened, `Produce` for the owner and accept the candidate. | `:1320-1365` |
| 11 | Notify: `Acknowledge(true)` then `mark_action` for the safety watchdog. | `:888-928`, `:657-670` |
| 12 | The 500 Hz publisher reads only `ReadPublishable()`. | `:1377-1396` |

The successor-first order matters. A successful transfer commits one successor command in that
tick and returns. The owner is then not asked to produce. So the manager never computes an
owner action and then discards it.

### 3.1 The D5 path inside one tick

Active phase (the runner owns command output):

1. `DiffusionRunner::Produce` validates the observation tag, generation and finiteness
   (`src/diffusion_runner.cc:388-404`, `:126-165`).
2. The first `Produce` after preparation converts the held prepared action
   (`src/diffusion_runner.cc:405-415`). It does not touch the backend. The first command must
   reach its receipt before the runner steps again.
3. Later `Produce` calls build the input through `input_builder`, step the backend and convert
   the action, all in that tick (`:416-457`).
4. `DiffusionControllerLaneBackend::Step` selects the lane path: `ActiveStep` when the lane is
   ACTIVE, `PrepareStep` when it is READY (`src/diffusion_lane_backend.cc:156-173`).
5. `DiffusionControllerLane::RunStep` reads one coherent simulator snapshot
   (`src/diffusion_controller_lane.cc:775-782`), builds the 99-dim conditioning through the
   shared VAE adapter (`:788-795`), and calls the owner runtime (`:797-799`).
6. `DiffusionOwnerRuntime::Step` checks the measurement, builds the request, submits it,
   consumes results, validates the accepted plan, selects the current row and decodes it
   (`src/diffusion_runtime.cc:2895-3044`).
7. `BuildCandidate` runs the joint-command pipeline: action plus measured position plus gains
   become a named position command per joint (`src/diffusion_runner.cc:205-280`).
8. The manager accepts the candidate and calls `Acknowledge(true)`.
9. The receipt travels back: `DiffusionRunner::Acknowledge` (`:459-490`) to the backend
   (`src/diffusion_lane_backend.cc:175-194`), which posts to the mailbox and drains it
   (`src/diffusion_controller_lane.cc:542-600`). The owner runtime appends exactly one history
   row (`src/diffusion_runtime.cc:3046-3100`).

Preparation phase (before ownership):

1. `Warm` returns immediately and signals the service thread
   (`src/diffusion_runner.cc:300-323`).
2. The service thread calls `backend_->Prepare` (`:604-703`).
3. The backend starts the lane, enters bootstrap, runs the discarded warmup, then polls
   `PrepareStep` until one accepted-plan action exists
   (`src/diffusion_lane_backend.cc:52-154`).
4. The manager calls `IsReady` each tick. A ready successor transfers ownership on the next
   tick.

## 4. State machines and identities

### 4.1 The runner keeps four independent facts

| Fact | Meaning | Set by | Cleared by |
| --- | --- | --- | --- |
| `prepared_` | preparation finished; one held action exists | service thread | `SetGeneration`, standby, fault |
| `prepared_action_pending_` | the held action is not yet converted | service thread | the first `Produce` |
| `candidate_pending_` | one command awaits its receipt | `Produce` | `Acknowledge` |
| `owning_` | the manager committed ownership | `BeginOwnership` | `EndOwnership`, fault |

`IsReady()` is a plan-horizon test, not a warm flag. It requires a prepared runner, no candidate
in flight, and `valid_until_tick - current_tick >= minimum_ready_window_ticks`
(`src/diffusion_runner.cc:325-339`). The D5 configuration sets that window to **1 tick**
(`src/hardware_runtime.cc:1535`), while a plan carries 33 rows (0.66 s).

### 4.2 The lane lifecycle

`LOADING -> BOOTSTRAPPING -> WARMING -> READY -> ACTIVE`, with `FAULT` latching and `RELEASED`
and `SHUTDOWN` terminal (`include/x2_rl_deploy_controller/diffusion_runtime.h:41-74`).

- The lane adds one more gate: `started_` and `ready()`.
- The runtime configures `expected_source_frame` from the first live snapshot at `Start`
  (`src/diffusion_controller_lane.cc:333`). So the first snapshot pins the coordinate frame.
- A reset is reported through `reset_detected_` and never through an exception.

### 4.3 The identity counters

Each counter has one meaning. The runtime refuses a mismatch.

| Counter | Meaning | Owner |
| --- | --- | --- |
| `Generation` (manager) | engagement epoch; bumped by `Reengage` | manager |
| `PolicyGeneration` | the same value inside the D5 stack | runner, lane, runtime |
| `TrialGeneration` | simulator reset or model reload | the snapshot |
| `SampleId` | one measured simulator sample | the snapshot |
| `SourceTick` | control tick of the request | the manager |
| `RequestId` / `PlanId` / `ExecutionId` | planner request, accepted plan, dispatched action | the runtime |
| `RunId` | bootstrap/warmup counter | the runtime |

The generation chain is: `PolicyManager::Reengage` -> `PolicyRunner::SetGeneration` -> backend
-> lane -> owner runtime. When the lane is not started, the backend holds the value and applies
it at `Prepare` (`src/diffusion_lane_backend.cc:59-80`).

## 5. Threads, ownership and locks

| Thread | Period | Runs | Notes |
| --- | --- | --- | --- |
| Owner thread | 50 Hz | manager tick, owner inference, decode, receipt drain | one tick must stay short |
| Publisher thread | 500 Hz | `ReadPublishable()` only | lock-free; no clock test |
| Keyboard thread | event | queues `a`+`7` / `a`+`8` requests | no inference, no blocking |
| Runner service thread | event | `Prepare` only | stops after one held action |
| Planner worker process | request | 20 DDIM denoiser calls per request | strictly serial; one request at a time |

Locks:

| Lock | Guards | Taken by |
| --- | --- | --- |
| `DiffusionRunner::mutex_` | runner state | both threads |
| `DiffusionControllerLane::config_mutex` | adapter request build and step token | owner thread |
| `DiffusionControllerLane::decode_mutex` | the shared encoder/decoder session | owner thread |
| `DiffusionControllerLane::mail_mutex` | the receipt mailbox (bound 64) | publisher posts, owner drains |
| `DiffusionControllerLane::counters_mutex` | evidence counters | both |

The mailbox is the only channel from the 500 Hz path into the 50 Hz path. Its bound is 64 items.
An overflow is counted, not blocking (`src/diffusion_controller_lane.cc:548-553`).

No mutex is held across an inference call. The owner runtime has no lock: only one thread calls
it.

## 6. The frozen numerical contract

| Value | Value | Where |
| --- | --- | --- |
| Control period | 0.02 s (50 Hz) | `diffusion_types.h:44` |
| State / latent / token | 135 / 32 / 167 | `diffusion_types.h:27-29` |
| Conditioning / action | 99 / 31 | `diffusion_types.h:30-31` |
| Window | 41 rows = 8 past + current(8) + 32 future | `diffusion_types.h:33-36` |
| Plan rows | 33 | `diffusion_types.h:39` |
| Bootstrap pairs | 8 | `diffusion_types.h:41` |
| DDIM updates | 20 at eta 0, 1001 schedule levels | `diffusion_types.h:45-46` |
| Source-age limit | 0.5 s | `diffusion_types.h:50` |
| Future-skew limit | 0 s | `diffusion_types.h:51` |
| Fallback warning | 4 ticks; warning only, never a cutoff | `diffusion_types.h:49` |
| Clean mask | state rows 0..8, latent rows 0..7 | `diffusion_numerics.h:73` |
| Worker frame limit | 8 MiB | `diffusion_types.h:54` |
| Readiness window W | 1 tick (D5 configuration) | `hardware_runtime.cc:1535` |
| Action watchdog | 100 ms, outside the runner | `safety_supervisor.h` |

Short file names in this table are under `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/`.

## 7. Where a new feature attaches

| Need | Attachment point | Present state |
| --- | --- | --- |
| Another denoiser model or cohort | bundle descriptor plus `denoiser_bytes`; the loader pins `denoiser_sha256` | one denoiser per bundle; a new bundle per model |
| Another execution provider | `sim.diffusion.execution_provider` | `cpu`, `cuda` (validated), `tensorrt` (stub provider library) |
| Another robot or action contract | `VaeDeploymentContract` inside the bundle (`bootstrap_vae`) | joint order, kp/kd, action scales and default pose all come from there |
| Another sampler or schedule | `alpha_bars` in the contract; `RunDdimSampler` | 20 updates, eta 0, frozen in `diffusion_types.h:45-47` |
| Task guidance or steering | `DiffusionTaskMode` | one value (`UNGUIDED_CONTINUATION`); the worker refuses anything else (`diffusion_planner_worker.cc:286-296`) |
| New conditioning or observation terms | `VaeTrackingAdapter::BuildRequest` (one spelling for the VAE and D5 lanes) | 99 values, shared with the VAE lane |
| Another measured-state source | `DiffusionRunnerInputSource` plus a provider implementation | simulator snapshot only; the integration layer refuses hardware for this family |
| Longer memory or a longer horizon | `kPastSteps`, `kFutureSteps`, `kPlanRows` | frozen; a change needs a contract revision |
| Another readiness rule | `Cadence::minimum_ready_window_ticks` and `IsReady` | 1 tick for D5 |
| A second D5 runner in one process | `diffusion_lane_` and the runner registration | one lane, one D5 policy at a time |
| Restart after a fault | `PolicyManager::RegisterRunner` and `MarkFault` | no unregister and no restart exist |
| Inference telemetry | `inference_trace` and the `diagnostic_trace` config block | records are produced by the VAE path only; the D5 path does not feed the trace |

Short file names in this table are under `x2_controller/x2_rl_deploy_controller/`.

## 8. Findings

Each finding names the evidence and the consequence. Severity is my assessment, not a measured
result.

### F1 — A fault cleans up the worker inside the manager tick (high)

- Evidence: `DiffusionRunner::Fault` retires the backend inline
  (`src/diffusion_runner.cc:94-124`). `Fault` is called from the owner thread in `Produce`
  (`:418-431`, `:444`) and in `Acknowledge` (`:474`). The backend retire path
  reaches `SpawnedPlannerExecutor::RequestShutdown` with `planner_shutdown_timeout_ms` (2000 ms
  in the live configuration) plus `terminate_grace_ms` (500 ms).
- Consequence: one tick can block for about 2.5 s. The action watchdog (100 ms) then latches
  damping. A fault therefore also costs the run.
- Scope: not measured live; no live D5 runner fault was observed. The code path is certain.

### F2 — Preparation has no deadline (high)

- Evidence: the backend prepare loop never gives up (`src/diffusion_lane_backend.cc:102-154`).
  Each poll sleeps 1 ms. The exits are a produced action, a source error, or a terminal status.
  `DiffusionRunner::Warm` returns true unconditionally (`src/diffusion_runner.cc:300-323`).
- Consequence: a lane that never becomes ready keeps the predecessor as owner forever. The run
  shows "warming" with no refusal and no fault. The visible signals are the 1 Hz `[D5-diag]` line
  and the `[D5-prepare]` trace only.
- Note: `planner_ready_timeout_ms` bounds the worker READY frame, not this loop.

### F3 — An unacknowledged candidate never expires (medium)

- Evidence: `Produce` sets `candidate_pending_` and `candidate_delivered_`
  (`src/diffusion_runner.cc:450-456`). Only `Acknowledge` clears them (`:459-490`). `IsReady`
  returns false while either flag is set (`:328-330`).
- Manager behaviour: the manager always acknowledges a returned candidate, on both paths
  (`Acknowledge(false)` in `RejectCandidate`, `src/policy_manager.cc:866-886`;
  `Acknowledge(true)` in `AcceptOwnerCandidate` `:888-928` and `CommitInitialOwnership`
  `:930-998`).
- Consequence: if the manager latches or faults between the candidate and the acknowledgement,
  the runner stays stuck. There is no runner-side expiry and no restart. The lane is then
  unusable for the rest of the process.

### F4 — A tag mismatch is a permanent fault, not a one-tick refusal (medium)

- Evidence: `ValidateObservation` refuses a wrong adaptor or a wrong generation
  (`src/diffusion_runner.cc:126-165`); `Produce` turns that refusal into
  `ProduceResult::Fault` (`:390-393`); the manager marks the runner faulted (`:1338`, `:1246`).
- Consequence: one mismatched observation during a re-engage race ends the runner for the process
  lifetime, because no unregister or restart exists.

### F5 — A runner fault is absent from the evidence record (medium)

- Evidence: `Fault` writes one stderr line (`src/diffusion_runner.cc:114`). The manager keeps its
  record in memory (`src/policy_manager.cc:737`). The run manifest holds
  `diffusion_cleanup_confirmed` and the lane events, but no runner-fault field
  (`src/hardware_runtime.cc:827-835`). A simulator reset is recorded by name
  (`src/hardware_runtime.cc:1166-1175`).
- Consequence: a D5 runner fault is visible in the controller log only. A post-run reader of the
  manifest cannot tell a faulted runner from a slow one.

### F6 — No deadline on one planner request (medium)

- Evidence: the worker serves requests strictly one at a time
  (`src/diffusion_planner_worker.cc:507-556`). The startup path has a timeout, the steady-state
  path has none: `Step` returns `WAITING_FOR_PLAN` until the plan horizon expires
  (`src/diffusion_runtime.cc:2988-2994`).
- Consequence: a hung or slow worker is not named. The owner returns no candidate, the manager
  republishes the last command, and the 100 ms action watchdog latches about 100 ms later. The
  cause appears only in the plan-expiry status.

### F7 — Two spellings of the sensor width (low)

- Evidence: `options.observation_size = 0` disables the runner width check
  (`src/diffusion_runner.cc:141-146`, set at `src/hardware_runtime.cc:1534`). The runtime enforces
  the width `17 + 2N` in `DecodeSensorSnapshot` (`src/hardware_runtime.cc:294-299`).
- Consequence: one enforcement point, in the runtime. Correct today, but the runner field looks
  unused.

### F8 — The readiness window is loose (low)

- Evidence: W = 1 tick (`src/hardware_runtime.cc:1535`), while the plan holds 33 rows and the
  first consume re-validates age, skew and horizon (`src/diffusion_runtime.cc:2150-2205`).
- Consequence: the handover can be admitted on a plan with almost no remaining horizon. The
  guard then refuses the first action, and the predecessor keeps owning. Not a defect, but the
  transfer gate is weaker than it looks.

### F9 — The runtime state machine is hand-maintained (medium, structural)

- Evidence: `struct DiffusionOwnerRuntime::Impl` holds about 45 data members and helpers, identities and counters
  (`src/diffusion_runtime.cc:1670-2320`).
- Consequence: the invariants are implicit. For example, `has_pending_execution` must imply
  `pending_execution_id != kNoExecutionId`. Every new feature must maintain those invariants by
  hand. This is the main structural cost of feature growth.

### F10 — One request is large and repeated every tick (low, informational)

- Evidence: one request carries `clean_tokens` (41x167 float32, 27 KB), `initial_noise` (27 KB)
  and `alpha_bars` (1001 floats, 4 KB) (`include/x2_rl_deploy_controller/diffusion_types.h:190-213`).
  One result carries 27 KB.
- Consequence: about 58 KB out and 27 KB back per tick, 50 times per second, over the private
  socket. This is the price of the explicit, testable request. Size any payload increase with
  this in mind.

### F11 — No restart path and a coarse reset (medium)

- Evidence: a reset latches damping and needs a controller restart plus `a`+`7`
  (`src/hardware_runtime.cc:1160-1175`). Retired lanes are retained, not reused
  (`src/hardware_runtime.cc:1108`).
- Consequence: no hot policy swap and no automatic re-bootstrap. A feature that must try another
  model inside one run needs new lifecycle machinery.

### F12 — Preparation depends on the manager observation cache (low)

- Evidence: `options.prepare_source` copies `manager_diffusion_observation_` under a mutex and
  reads `policy_manager_tick_` (`src/hardware_runtime.cc:1550-1563`). The owner thread fills that
  cache each tick (`:2111`).
- Consequence: preparation and the manager tick are coupled. If the manager stops producing
  observations, preparation stalls silently. Finding F2 then hides it.

### F13 — The trace exists but the D5 path does not feed it (low)

- Evidence: trace records are enqueued in the VAE acceptance path only
  (`src/hardware_runtime.cc:4246-4270`, `policy_family = "vae_tracking"`). The D5 path records
  evidence rows and events, not trace records.
- Consequence: a D5 run has no per-decision trace today. The capture, drop and IO counters are
  reported, so the plumbing is ready for a D5 producer.

### F14 — Warmup is exempt from the source-age gate (informational, decided)

- Evidence: `CheckMeasurement` takes `enforce_source_age`, cleared by the discarded warmup only
  (`src/diffusion_runtime.cc:1803-1867`).
- Consequence: none for command output. Warmup output is discarded. Recorded here because the
  asymmetry is visible in the code.

### F15 — Duplicate generation-apply block (cosmetic)

- Evidence: the same `pending_generation_ != 0 && lane_->started()` block appears before and after
  `lane_->Start` (`src/diffusion_lane_backend.cc:59-80`).
- Consequence: the second block covers both cases. The first is dead weight.

## 9. Test topology

The package registers **16** tests with `add_test` (`x2_controller/x2_rl_deploy_controller/CMakeLists.txt`).
The container `ctest` runs those 16 plus the 5 `ament` style linters, so it reports 21 tests. The
style linters and `loader_contract_tests` fail on the base commit too
(`orchestration/2026-10-10/CONTAINER-BUILD.md`).

| Registered test | Covers | D5 |
| --- | --- | --- |
| `policy_manager_tests` | ownership protocol, handover, failure fallback, generations | indirect |
| `runner_tests` | the generic runner seam and lifecycle | indirect |
| `diffusion_runner_tests` | D5 runner states, preparation, receipts, cleanup | yes |
| `diffusion_runtime_tests` | owner runtime, scheduler, history, guards, warmup | yes |
| `diffusion_numerics_tests` | packing, statistics, DDIM, model wrappers | yes |
| `diffusion_sim_provider_tests` | snapshot reads: torn, stale, duplicate, reset, liveness | yes |
| `command_path_tests` | the canonical command stream (byte-compared in validation) | indirect |
| `hardware_logic_tests` | host integration logic and configuration | indirect |
| `safety_time_tests` | watchdog units and latches | indirect |
| `loader_contract_tests` | policy and bundle loading contracts | indirect |
| `vae_core_tests`, `vae_runtime_tests` | the VAE lane that D5 reuses | indirect |
| `inference_trace_tests` | the trace writer and schema | no |
| `ort_provider_config_tests`, `ort_session_options_tests` | provider configuration | yes |
| `diffusion_preload_measurement` | startup cost; needs an external bundle store | yes |

Three D5 binaries are built but deliberately not registered as tests, because they need an
externally prepared bundle store or a fixture path:

- `x2_diffusion_bundle_tests` (bundle parsing, closure verification, member selection),
- `x2_diffusion_integration_tests` (the production backend end to end),
- `x2_diffusion_numeric_harness` (numerical parity against an independent oracle),
- `x2_diffusion_planner_fixture` (a deterministic sibling worker for the runtime tests).

## 10. Limits of this report

- This review is static. No behaviour was measured.
- The contract values in section 6 are read from the headers and the configuration file. They are
  not re-verified by execution.
- Severity labels are my judgement. They are not measured risk.
- The hardware path is not examined. The D5 family is simulation-only today. Hardware behaviour
  is **not tested** and **not authorized**.
- Findings F1, F3, F4 and F6 describe code paths that a live run has not yet exercised. They are
  **not observed failures**.
