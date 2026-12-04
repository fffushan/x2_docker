# Diffusion validation — final parent disposition

Date: 2026-10-10 20:15 (+08). Updated after Monitor #9 at 21:37 (+08).
Scope: X2 zero-fill simulation path. No hardware validation.
Status: **Software checks pass with limitations. The live D5 handover gate fails: no handover occurred.**

## Implementation and review

Primary checkout: `/home/agiuser/projects/x2_docker`.
Branch: `fxy/g6-sync-20261010T165100+0800`, base commit `2bcc49d`.
Eight source/test files implement the evidence repair and generation-cache fix in this milestone.
The patch records post-tick owner identity, generation, runner input, accepted action and manager duration together.
The input cache is cleared each tick. Missing input stays absent.
Manifest labels identify `runner_input` and `policy_manager_tick_wall_time`.

Three delegated agents used `ds-oc/deepseek-flash` with high thinking.
Workflow: `0baf6286-3063-4dcb-82e7-36ace40a80e4`.
Independent review: **OK with notes; no P0/P1 defect found in the evidence-repair diff**.
Validation verdict: **PASS WITH LIMITATIONS**.
This verdict does not accept live controller behavior or hardware safety.

Parent disposition of the six P2 notes:
- Preserve original child reports. This record supersedes their stale summary/hash statements.
- Executed probe hashes are recorded below, not the earlier worker draft hashes.
- The AimDK CLI failure concerns Python imports. Monitor #6 later received leg state and started the C++ controller.
- Header comments now identify observations as manager inputs before handover entry refresh.
- `time_step` is an unpopulated legacy column in the synchronous manager path.
- Host and container compiler warnings are different. Neither warning list establishes a warning-free build.

The post-review revision-2 update changed header comments only. Monitor #8 later validated the generation-cache repair below.
The revision-2 header hash differs from the final header; Monitor #8's source manifest matches the final source.
This milestone includes the source repairs and validation records. No push or shared-controller replacement is authorized.
No model or gain change occurred. G4 and G5 remain unchanged.

## Software validation evidence

| Check | Result | Scope |
|---|---|---|
| Monitor #2 private package build | Exit 0 | First evidence-repair revision |
| Monitor #3 incremental package build | Exit 0, 13.7 s | Revision 2 |
| Seven focused suites | 7/7, 1.84 s | Manager, hardware logic, command path, runners, VAE and diffusion runtime |
| Canonical command trace | Byte-identical | Scripted covered cases only |
| Simulation preflight | Exit 0 | Publisher-free |
| Hardware D5 preflight | Exit 4 | Expected simulation-only refusal |
| Missing `sim.diffusion` preflight | Exit 1 | Expected refusal |
| Real-model direct lane integration | Exit 0 | Frozen models, real CPU ORT and spawned worker |
| Runner/lifecycle integration arms | Pass | Deterministic planner fixture |
| Snapshot selftest | 27/27 | Vendor MuJoCo model, link-origin numerical checks |
| Harness selftest | 38/38 | Release/reset contract |
| Runtime test functions | 16/16 | Deterministic stale/reset/receipt/exhaustion checks |

Canonical SHA-256: `6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`.
Private build binary SHA-256: `33617b68fee268321eb096f020a74b21f0f12e29a09f676ceea9af3418daf9d7`.
Private installed binary SHA-256: `7f745bcba6314b1875701cb4da8b4fcf00806780c7fed08e05154deda136071f`.
Installation processes the binary's runtime library path. Record the exact binary used by each test.

CPU ORT measurements: decoder first call median **0.275 ms**; first valid plan median **257.769 ms**.
These measurements do not prove a live 20 ms manager budget.
The contention test's loop jitter is not controller cadence.

## Simulator attempts

### Monitor #4: nominal setup failed

Docker attach/container exits: **3/3**. Host monitor exits **1**.
The readiness command received no odometry within 90 seconds.
The simulator reached its startup state. Final harness state was `hold ready=1`, pelvis height **0.674 m**.
A valid 20-body snapshot existed. The controller never started. No diffusion command was sent.
The failed readiness command suppressed stderr. Its exact error cannot be recovered.
The failure cause remains **unknown**.
No fall retry ran. The later user-approved corrected nominal attempt is recorded under Monitor #6.

### Monitor #5: simulator-only diagnostic completed

Docker attach/container exits: **0/0**. No controller or joint-command publisher ran.
Node/topic discovery and default/BEST_EFFORT odometry reads pass.
Snapshot validity, freshness, body order, stable model/trial and sample/time advancement pass.
Leg-state echo exits **1**: Python cannot import `aimdk_msgs/msg/JointStateArray`.
The bounded odometry-rate measurement reports approximately **439–446 Hz**, then exits **124** at its limit.
The diagnostic is not an all-green controller validation.
It does not reproduce Monitor #4's odometry readiness failure.
Both simulator and CLI use domain 71 and Cyclone DDS. Neither uses the shared workspace setup.
The missing-workspace-setup hypothesis is not established as the earlier failure cause.

Executed probe hashes:
- `probe-sim-dds.sh`: `2d02fff5cc5c838d1a76b9b567f81cd7c9c9640eefbf0e5dbb33518e1bf7ce25`.
- `run-probe.sh`: `17aa8efda2baa715b07e259f68216d76d361629209543e66e103b187b75bc7d0`.

### Monitor #6: controller started; validation harness stopped too early

The user authorized one corrected nominal attempt after the independent review.
Docker attach/container exits: **4/4**. Host monitor exits **1**.
Container finished at exact `2026-10-10T12:31:33.472550063Z` = **20:31:33.472 (+08)**.
Odometry and AimDK leg-state readiness both exit **0**. Snapshot checks pass.
The copied AimDK Python path fixes the CLI leg import in this private environment.
The C++ controller starts, receives joints and completes JOINT_DEFAULT.
Initial missing-joint warning clears; completion occurs after **3.002 s**.
Recorded event: `1791635486.853` = **20:31:26.853 (+08)**, `joint_default_complete`.

The harness reports `joint_default_expired` at **20:31:31 (+08)**. This is a harness defect, not a controller completion failure.
`EvidenceLog::Event()` stores events in memory. `Finalize()` writes the event file only after stop.
The harness incorrectly polls that absent file for live completion.
Its file-based live fault checks have the same defect and must also change before another attempt.
Use existing flushed controller-log markers for completion and faults; retain event files as post-run evidence.
No event-stream framework or production recorder change is required.

The harness sends stop key `0`. The resulting `operator_stop` latch is deliberate.
No `a+7` was sent. No D5 action ran. The harness remains held; final pelvis height is **0.673 m**.
The saved CSV has **342 rows**. It records hold commands, not D5 inference.
A missing GetSystemState service warning is recorded; the simulator still completes JOINT_DEFAULT.

Exact private container: `b3cf4bc9feb97e49aa3ac1768ccfb1c2e764a525588a1ccd3ecbb90b84a68bf9`.
It exited without OOM and was removed. The parent rechecked its absence.
Frozen script hashes match executed hashes. Executable source/binary checks pass; only reviewed header comments differ.
Artifacts: `/tmp/x2-d5-nominal-retry-20261010T2030+0800-adZgf3/`, including `live/parent-analysis.json` and `final-artifact-hashes.json`.
No further attempt ran under that approval. The later log-guard trial is recorded below.

### Monitor #7: command execution completed; D5 handover gate failed

The user approved private guard repair and one further bounded attempt.
Saved-log playback and narrow fault controls pass **21 checks**.
Live guards use existing console output. Shutdown-only event files are post-run evidence.

Host monitor, Docker attach and container exits: **0/0/0**.
Container finished at exact `2026-10-10T12:43:12.097659257Z` = **20:43:12.097 (+08)**.
This proves normal harness completion, not a successful D5 handover.
Odometry, AimDK leg receipt and coherent/fresh snapshot checks pass.
JOINT_DEFAULT completes. The controller accepts `a+7` at `1791636181.458` = **20:43:01.458 (+08)**.
It records mode `RL_BLEND`, then stays with the predecessor until the budget stop.
The deliberate stop occurs at `1791636190.496` = **20:43:10.496 (+08)**, **9.038 s** after the request.

CSV evidence has **542 rows**, including **389** after the D5 request.
Every post-request row reports predecessor identity `standing`, generation **2**.
JOINT_DEFAULT uses this identity because it commands the standing contract.
No row reports `tennis-d5-cpu`. No D5 command ownership or action is proven.
Published positions stay identical in all **389** sampled post-request rows.
The harness is never released; final pelvis height is **0.673 m** under harness support.
This is not released-robot stability evidence.
The run records no autonomous safety latch before the deliberate operator stop.
A successor fault can be quarantined without a safety latch or console message; the logs cannot exclude this state.

**Confirmed source defect: cached prepare-input generation differs from the manager generation.**
The source assigns generations globally in `PolicyManager::Reengage()`.
Runtime cache hints instead increment separately for each lane.
For this request sequence, JOINT_DEFAULT gets **2**; D5 gets **3**; the cached D5 input gets **2**.
The normal adapter submission uses the manager's true generation. The separate prepared-input cache does not.
`DiffusionRunner::ValidateObservation()` rejects a prepared input with the wrong generation.
`PolicyManager::MarkFault()` quarantines a warming successor and preserves the healthy predecessor.
That fault reason is kept in manager memory, not the current console/CSV evidence.
This is a concrete static wiring defect consistent with the failed handover.
The exact live internal fault reason is **not captured**; do not claim a traced causal confirmation.

Source references below describe the frozen Monitor #7 revision, before the generation-cache repair:
- `src/hardware_runtime.cc:1381`: initialize each hint to 1.
- `src/hardware_runtime.cc:2253`: increment the requested lane's hint.
- `src/hardware_runtime.cc:2101`: copy that hint into cached VAE/D5 input.
- `src/hardware_runtime.cc:1533-1556`: D5 prepare source returns the cached input.
- `src/policy_manager.cc:244-245,288-292`: global generation allocation.
- `src/diffusion_runner.cc:133-136,656-662`: generation validation after preparation.
- `src/policy_manager.cc:734-789`: preserve predecessor on warming-successor fault.
All paths are under `x2_controller/x2_rl_deploy_controller/`.

Exact container `7309d27d5f172972d928c675d61a1df6efd6eaaa84de36aa71ce847b7685acce` is removed; no OOM.
Manifest reports `diffusion_cleanup_confirmed=true`. Executed script and consumed-asset hashes agree.
Source remains unchanged except the previously reviewed header comments. No production repair or retry ran.
Artifacts: `/tmp/x2-d5-logguard-20261010T2042+0800-FsYYaq/`, including `live/parent-analysis.json` and `final-artifact-hashes.json`.

The parent verified all exact temporary containers were absent after cleanup.
The shared container and installed binary were not changed by these tests.

## Minimal generation-cache repair — software validated

The user authorized the quickest focused repair. No generation-design expansion occurred.
`PolicyManager::SubmitObservation()` now optionally returns its exact accepted tagged observation.
`HardwareRuntime` moves that observation into the existing VAE/D5 preparation cache.
The duplicate `manager_generation_hint_` map and all its counter updates are removed.
Existing stale-generation checks remain unchanged.

One new focused test covers JOINT_DEFAULT generation 2 followed by D5 generation 3.
It verifies that the cache receives generation 3 while the predecessor still owns generation 2.
It also verifies rejection of stale generation 2 and a valid handover with generation 3.
The test uses fake runners. It is not a live D5 handover result.

Monitor #8 host/attach/container exits: **0/0/0**.
Private ROS package build passes in **13.8 s**. Seven focused suites pass in **1.84 s**.
The new cross-lane regression is included in `policy_manager_tests`.
Canonical command trace remains byte-identical: `6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`.
All **118** frozen source hashes match the current checkout.
The build retains the existing test range-loop warning and AimDK environment-prefix warning.
Exact container `2ae2e7e82b4fae6b2293bb5fc73f2d3da6943fefcba05feae332e5ae39737566` is removed; no OOM.
Finished at exact `2026-10-10T13:11:25.123515965Z` = **21:11:25.123 (+08)**.

Private build binary SHA-256: `e2d893df0121d56ce91a6c0501380b4ac762738fc87f5dffe8b5ab3f648221e6`.
Private installed binary SHA-256: `478e5718ea1cd55bcda3b739ac33a3cdaf4503fa680b5460765c1d32bd3bf73a`.
Artifacts: `/tmp/x2-generation-fix/`.
The old validated binaries remain preserved. The shared installed controller is unchanged.
The repair is committed as `f77be2a`. Its corrected-binary live trial is recorded below.

## Corrected-binary delegated trial — handover still failed

Worker: `c12902c9-f2c9-4e8a-acb7-66c1f3838449`, `ds-oc/deepseek-flash:high`.
Report: `/tmp/x2-d5-postfix-subagent-report.md`.
Parent launched the child's frozen script through Monitor #9. Only one trial ran.
Monitor/attach/container exits are **0/0/0**. The handover gate is **FAIL**, not PASS.
Exact consumed build binary is the Monitor #8 `e2d893df…` binary.
Commit stays `f77be2a`; all 118 source hashes and frozen closure hashes match.

D5 request: exact event `1791639271.212` = **21:34:31.212 (+08)**.
Deliberate stop: exact event `1791639280.249` = **21:34:40.249 (+08)**.
The preparation-plus-active test window is **9.037 s**.
Odometry, leg-state receipt, fresh snapshot and 21 guard-playback checks pass.

The CSV contains **535 rows** and **387 post-request rows**.
All post-request rows keep predecessor identity `standing`, generation **2**, mode `RL_BLEND`.
This identity represents the JOINT_DEFAULT hold, not proof of standing-policy neural inference.
No row reports D5 ownership. The raw-action block has width **0**.
Observed 102-value inputs belong to the standing contract. No D5 79-value input is recorded.
No D5 cadence, first-action, receipt/history or decoder-conditioning claim is supported.
The harness never releases; final pelvis height is **0.673 m** under support.
No autonomous latch is recorded before deliberate operator stop. This is not safety qualification.

Exact private container `47f27091a228acbc2e054f5e99292bc66dc8a1f3a246a11d4b88ea75adc84159` is removed; no OOM.
Finished at exact `2026-10-10T13:34:42.308967675Z` = **21:34:42.308 (+08)**.
The manifest reports `diffusion_cleanup_confirmed=true`.
Trial base: `/tmp/x2-d5-postfix-20261010T2132+0800-l5zvAp/`.
Analysis: `postrun-analysis.json`; raw inputs stay preserved.

**Cause: unknown.** The generation-cache source defect is fixed, but that fix did not make this trial hand over.
Do not infer that no handover means prepared-input validation never ran.
The live validation call and its result are not recorded.
`PolicyManager::fault_records()` retains quarantined-successor reasons only in memory.
No runtime code copies these reasons into console, CSV or manifest evidence.
Thus no fault log cannot exclude a quarantined successor.
Existing D5 getters expose some lifecycle/prepared/fault state; they were not captured in this run.
The 10,000 ms internal warmup timeout exceeds this 9.037-second observation window.
That is a diagnostic limitation, not proof of slow warmup or a reason to extend the budget automatically.

Parent disposition of child claims:
- Accept handover FAIL, clean resource teardown and frozen binary/source attribution.
- Do not interpret predecessor sequence rate as D5 cadence or as standing-model inference.
- Treat exact live prepared-input validation status as unknown, not never called.
- Treat the 99-value conditioning note as a schema limitation; this CSV contains only predecessor input.
- Keep deterministic stale/exhaustion checks in fake-planner scope. They do not close the live command gate.

Smallest next proposal: capture existing manager fault records and safe D5 preparation/lifecycle status once in existing evidence.
This needs focused source-edit authority and private build validation. No new telemetry framework is proposed.
Keep the same ten-second maximum. Do not extend the budget before the missing state identifies the blocker.
No production change or retry followed this test.

## Diagnostic trial — exact cause of the missing D5 handover

User authorized a diagnostic pass: inject the existing internal state, rebuild, run sim.
No command, model, gain, threshold or timing changed. The diagnostic only prints state that
was already in memory, so the result stays a measurement of the unmodified behaviour.

Private build (Monitor #10): attach/container **0/0**, no OOM, container absent.
Seven focused suites pass in 1.84 s. Canonical command trace stays byte-identical `6766acf6…`.
Diagnostic build binary `b4d6bfcf0284f2d91a03a53e714d04a19bd38c6d19e80560411ffe9190388bfe`.
Diagnostic install binary `9f1d19a0fcfe73f2a7a1b3c8bc62b0419012b953d0a5274d6bf4f807dfb55cf7`.
Planner worker unchanged `5f22426a…`. The shared install and the frozen closure are unchanged.

Live trial (Monitor #11) uses the byte-identical Monitor #9 harness, the same 9.5-second stop
and the same isolated container limits. Host/attach/container exits **0/0/0**; no OOM.
Exact private container `091595f567d8b89a0108d3db88acb5115e5de8925b23b2e0aaa36545365d51bd` removed.
D5 request exact `1791640384.925` = **21:53:04.925 (+08)**.
Deliberate stop exact 9.01 s later; `STOP_REASON=d5_window_complete`; `RELEASED=0`.
CSV: 535 rows, **386 post-request rows**, all `standing` generation 2, no D5 owner, action width 0.
So the handover gate fails again, exactly as in the corrected-binary trial.

**Cause: the D5 owner runtime rejects its own warmup plan as stale.**
Exact console line, 1.0 s after the request:

```text
[D5-runner] fault: D5 warmup rejected: planner warmup returned an invalid plan:
plan source timestamp exceeded its age limit
```

`[D5-diag]` at that moment: `warming=-` (the manager already dropped the successor),
`warming_state=5` (faulted), `faulted=1`, `faults=1{diffusion:…}`.
The predecessor `joint_default` keeps ownership for the rest of the window.

What the diagnostic proves about the wiring:

- The manager accepted the D5 warm request and kept the predecessor as owner (correct).
- `obs_valid=1` with `obs_error=""`: the per-tick diffusion observation and its exact
  manager generation tag are correct, so the generation-cache repair works in the live path.
- The runner reached `prep_running=1`, `gen=3`, and `[D5-prepare] bootstrap entered pairs=8`:
  the preparation thread started, the lane bootstrapped with eight zero-fill pairs, and the
  discarded warmup ran. The failure is after that, inside the warmup plan check.

Code path: `src/diffusion_runtime.cc:2666` calls `ValidateAcceptedPlan(state.clock(), frame)`.
The plan's `source_time_us` is the captured sample time of the warmup request
(`BuildRequest` copies the observation capture time), and the check rejects when
`now - source_time_us > max_source_age_seconds` (`n_seconds`, default **0.5 s**).
The rejection is `SOURCE_TOO_OLD`; `Warmup` converts it into a lane fault.

Both components of that age are individually inside their own limits:

| Component | Limit | Measured value |
|---|---|---|
| Sample staleness at warmup | 0.5 s (same check, passed) | not measured exactly; ≤0.5 s |
| Warmup decode plus planner round trip | 10 s warmup timeout | 0.30–0.32 s offline ([FINAL-ACCEPTANCE](../logs/diagnostics/diffusion-d5-sim-20261008/FINAL-ACCEPTANCE.md)) |
| Sum of the two | **0.5 s** plan source-age limit | **>0.5 s → rejected** |

The exact split is not logged, so the sum overshoot is inferred, not measured.
An earlier qualification already recorded the same CPU timing ceiling:
`live_blocker: CPU warmup/first-plan gap exceeds existing action watchdog`,
with the warmup at 0.30–0.32 s against an unchanged 0.100 s action watchdog.

Consequences and limits:

- The generation fix, the evidence repair and the synchronous manager seam are **not** implicated.
  They behaved correctly in this measurement.
- This is a **timing-budget** failure on the CPU backend, not a wiring failure.
- The warmup plan is discarded, yet its staleness faults the whole lane. That behaviour is the
  reason the predecessor silently continues.
- No live source-age number, no snapshot-staleness number and no D5 command cadence exist yet.
- Live stale-plan behaviour, live plan exhaustion, first-action source age, the exact 99-value
  conditioning, stability and hardware behaviour were **closed by decision** on 2026-10-11 as not
  required: the operator wants no further tests. The stale/exhausted-plan logic stays covered by the
  offline fixtures only; hardware is **not tested** and **not authorized**.

Candidate next steps, in increasing cost, all requiring new authority:

1. Print `now`, `capture_time_us` and the limit at the two plan-age rejections, then re-run once.
   This makes the overshoot exact and decides between the two components.
2. Reduce the pre-request staleness, or re-request the discarded warmup plan once, so the
   discarded plan cannot fault the lane. Bounded and behaviour-visible; needs design review.
3. Raise the plan source-age limit for the simulation CPU lane. This is a threshold change and
   is **not authorized**. The 0.100 s action watchdog contract is also unchanged.

Artifacts: `/tmp/x2-d5-debug-live-20261010T2150+0800/` (private build `/tmp/x2-d5-debug-20261010T2150+0800/output`,
live logs under `live/`, analyzer `postrun-analysis.json`).
The diagnostic source edit is uncommitted in the primary checkout (five files); the shared
installed controller is untouched.

## Warmup no longer judges age — blocker moved to the used-plan path

Following the user's direction, the discarded rehearsal no longer rejects a measurement or a plan
because of its timestamp. `CheckMeasurement` and `ValidateAcceptedPlan` gained an
`enforce_source_age` argument that only the warmup clears. Structure, identity, frame and
finite-value checks stay enforced, the future-skew guard stays, and the command path keeps the
0.5 s limit unchanged. One focused test pins this:
`WarmupIgnoresSourceAgeWhileTheCommandPathEnforcesIt`.

Private build (Monitor #12): attach/container 0/0, no OOM, container absent, 7/7 suites pass,
canonical command trace byte-identical `6766acf6…`.
Build binary `9bc6351f321643dff087704646998f6a86b3e33746ffbb5afdc04430043bc774`.
Install binary `60457fc53d269ac6da965ab8ab6d0a0063a55e514d03e75b0e9ba52e8e05c9a1`.

Live trial (Monitor #14), isolated container, frozen harness, 9.5 s window:
host/attach/container exits 0/0/0, no OOM, container absent, `STOP_REASON=d5_window_complete`,
`RELEASED=0`. Exactly consumed build binary `9bc6351f…`.
Request exact `1791641916.279` = **22:18:36.279 (+08)**. Operator stop exact `1791641925.3` = **22:18:45.3 (+08)**.

What changed for the better:

- The warmup now succeeds. From `1791641917.279` the prepare trace reports
  `lifecycle=ready ready=1 warmup_pending=0 pairs=8 faulted=0`, and the manager diagnostic reports
  `warming=diffusion warming_state=2 faulted=0 faults=0` with `obs_valid=1`.
- No `SOURCE_TOO_OLD` rejection is recorded at any point, and the lane is never faulted during
  the window. The warmup fix did what it was meant to do.

What still blocks the handover:

- The preparation thread stays in `stage=planner_poll` for the remaining ~8 s. It polls roughly
  680 times per second (`samples` 273 → 5732) and never obtains an accepted action.
- No D5 command is produced: CSV 510 rows, 422 post-request rows, all owner `standing`
  generation 2, zero D5 rows. The predecessor holds for the whole window.
- The harness never releases, so no physical claim is made.
- After the deliberate stop the lane leaves READY; the still-running prepare loop then fails the
  `lane_->ready()` check and prints `[D5-runner] fault: D5 lane did not report READY after
  discarded warmup`. This is a shutdown-time artifact after the operator stop, not the live blocker.

Interpretation (mechanism, not yet measured): the used-plan path accepts a plan only when its
source sample is at most 0.5 s old. The plan horizon is 33 rows at 20 ms = 0.66 s. The warmup
round trip alone was about 1 s in Monitor #11. If the planner round trip exceeds 0.5 s, every
accepted plan is refused as stale before its row can be selected, so the loop can only retry
forever — which is exactly the observed spin. The alternative explanation is that no plan is ever
returned (`WAITING_FOR_PLAN`). The current log does not separate the two.

Status labels: D5 handover in the live zero-fill path is **still not achieved**; the warmup-age
defect is **fixed and software-validated**; the remaining blocker is **not measured** and is a
timing budget, not wiring, ownership, generation or evidence.

Artifacts: `/tmp/x2-d5-warmupfix-20261010T2212+0800/` (build) and
`/tmp/x2-d5-warmupfix-live-20261010T2212+0800/` (live logs, analyzer `postrun-analysis.json`).
The source edit (seven files, including the focused test) is uncommitted; the shared installed
controller is untouched.

## GPU provider probe — CUDA works, but the first call costs 26 s

User decision: use the GPU for inference. The host has an RTX 5080 Laptop (16 GB, driver 595.99,
CUDA 13.2) and Docker exposes it (`nvidia` runtime, `nvidia.com/gpu=all`). The controller code
already supports `cuda` and `tensorrt` for the D5 denoiser; the provider is chosen by config, and
the bundle descriptor stays `cpu_ort`, so no model artifact changes.

The image `x2-humble` ships a CPU-only ONNX Runtime (no CUDA symbols, no CUDA libraries), so the
matching GPU runtime was fetched separately:
`onnxruntime_gpu-1.23.2-cp310-manylinux_2_27_x86_64.whl`, 300,525,411 bytes, SHA-256
`18de50c6c8eea50acc405ea13d299aec593e46478d7a22cd32cdbbdf7c42899d` (matches the mirror's declared
hash), from the Tsinghua PyPI mirror. Its core library reports version `1.23.2`, the same version the
controller is built against. The CUDA provider library is present; the TensorRT provider library is
a 760 KB stub and `libnvonnxparser.so.10` is absent, so TensorRT is not usable on this host.

All CUDA dependencies already exist on this machine in the mjlab virtual environment:
`libcudart.so.12`, `libcublas.so.12`, `libcublasLt.so.12`, `libcudnn.so.9` plus the cuDNN 9
sub-libraries, `libcurand.so.10`, `libcufft.so.11`. No missing library remains.

Probe result (isolated container, `--network none --ipc private`, GPU device, no simulator):

| Measure | Value |
|---|---|
| GPU device inside the container | present (`/dev/nvidia0`, `/dev/nvidiactl`, `/dev/nvidia-uvm`) |
| Providers reported by ONNX Runtime 1.23.2 | TensorRT, CUDA, CPU |
| Session created with CUDA only | yes, in 2533 ms |
| Session active providers | `CUDAExecutionProvider`, `CPUExecutionProvider` |
| **First denoiser inference** | **26224 ms** |
| Warm denoiser inference (mean of 3) | **0.7 ms** |
| Denoiser inputs | `noisy_tokens` float [batch,41,167], `step_ids` int64 [batch,41,2] |

The warm figure is what matters for the live loop: one plan is 20 denoiser calls, about **14 ms**,
far inside the 0.5 s freshness budget that the CPU backend could not meet.

The first-call figure is the new blocker: **26224 ms is a one-time cost that would land inside the
warmup planner request**, whose bound is `kWarmupTimeoutMs = 10000`. A CUDA run with the current
configuration would therefore time out in warmup and fault the lane before the first plan.

### The one-time cost is CUDA driver PTX-to-SASS compilation, cached in ComputeCache

The first hypothesis (cuDNN exhaustive algorithm search) was tested and **refuted**:

| Fresh container, first ever run | Cold first inference | Warm |
|---|---|---|
| provider options as the controller sets them (device id only) | 24698 ms | 2.8–3.0 ms (profiling on) |
| `cudnn_conv_algo_search = HEURISTIC` | 24551 ms | 0.61–0.77 ms |
| `cudnn_conv_algo_search = DEFAULT` | 25739 ms | 0.57–0.73 ms |

Within one container the first run cost ~25 s and every later run cost ~0.3 s, so the option order in
that first experiment was a confound. With each variant in its own fresh container, both options pay
the full cost. The option is irrelevant.

The only files any run created were under `$HOME/.nv/ComputeCache` — the CUDA driver's compute
cache (`CUDA_CACHE_PATH`). With an explicit cache path the effect is unambiguous:

| Run | Cache directory state | Cold first inference |
|---|---|---|
| A | empty | **25120 ms** |
| B | empty (control) | **26545 ms** |
| C | populated from A | **304 ms** |

Cache contents, host side: **83 MiB**, `index` plus ten hashed entries, the largest 76,591,976 bytes.
The blobs carry PTX text (`\.version 8.2`, `\.target sm_90`) together with an `sm_120` tag. That is
the CUDA driver compiling PTX to SASS for this Blackwell part and caching the result.

The per-node profile agrees: the cost sits on the **first execution of each node kind**
(`/encoder/layers.0/self_attn/Mul_2` 20942 ms, `Softmax` 1643 ms, `input_projection/Add` 1183 ms),
not on repeated calls of the same node, and not on a convolution anywhere.

What CUDA does during those 25 s, in its own terms: process init and primary context creation, then
module loading for a device for which the shipped cubin set has no entry, which makes the driver
compile the embedded PTX (`cuModuleLoadData` with PTX) to `sm_120` SASS, and write the compiled
kernels into the compute cache. Session creation (~2.1–2.5 s) separately covers context creation,
BFC arena allocation, and cuBLAS/cuDNN handle creation. Steady state per denoiser call is 0.6–0.8 ms.

Consequences:

- With a populated cache, a plan costs about 20 x 0.6–0.8 ms ≈ 12–16 ms, far inside the 0.5 s
freshness limit, and the first call is ~0.3 s, far inside the 10 s warmup bound. The GPU path fits
both budgets once the cache exists.
- The cache is per machine and driver, not per process or container. A trial container can mount a
host directory as `CUDA_CACHE_PATH` and start warm. A cold machine pays ~25 s once.
- Raising `kWarmupTimeoutMs`, reducing the warmup work, or warming the session at startup would all
hide or move a cost that a persistent cache removes. They are not needed while the cache can be
mounted, and they remain unauthorised.

Corrected status: the 26224 ms first-call cost is **measured and attributed** to CUDA driver PTX JIT
caching. Earlier text in this file that suggested cuDNN algorithm search is superseded by this
section. Deliverable for the next step: a populated 83 MiB cache mounted at `CUDA_CACHE_PATH`.

Status labels: CUDA execution on this host is **proven for the D5 denoiser graph**; the D5 live
handover is **still not achieved**; the one-time first-call cost is **measured** (26224 ms) but
**not yet absorbed**; TensorRT is **unavailable** here. No simulator run, controller rebuild,
model change, gain, threshold, horizon, watchdog or hardware change occurred in this step.

Artifacts: `/tmp/x2-d5-gpu-20261010T2240+0800/` (`wheel/`, `ort-extract/`, `probe/`).
Containers `92e60e1d…` (probe 1) and the probe-2 / probe-3 containers were removed;
`CONTAINER_ABSENT` is recorded for each. No OOM occurred.

## GPU denoiser: live handover achieved, then the robot toppled

User decision: run D5 inference on the GPU. Two changes were needed, and both were found by
measurement rather than assumption.

### 1. The crash that blocked it

`VerifyOrtSessionProvider` called ONNX Runtime's EP-device query (`Session::GetEpDeviceForInputs`).
With a provider loaded from a **shared provider library** (CUDA) that call kills the process
immediately after the session reports `Session successfully initialized`; the session stage trace
placed it exactly there, and the pre-change worker binary crashed identically. The query now runs
only for the CPU provider, where it is proven safe and the frozen behaviour is unchanged. For a
shared provider the append itself is the verification, and one startup line states that the
placement re-check was skipped. **Limitation, stated:** with CUDA the input placement is no longer
proven; the signals that would expose a silent CPU fallback are the cold compile duration and the
plan latency.

### 2. The launch-time compile

The planner worker now performs one discarded denoiser call before its READY frame, so the driver's
PTX-to-SASS compilation for this device is paid while the controller starts, before any policy is
engaged: `denoiser warm call (cuda): N ms`. Measured: cold cache **24 707 ms**, warm cache **224 ms**;
worker READY at 25 928 ms cold and 1 438 ms warm. `sim.diffusion.planner_ready_timeout_ms` was added
to the config for this bound (the GPU variant uses 180 s).

Provider evidence: the build of ONNX Runtime is `1.23.2`, matching the version the controller is
compiled against; `libonnxruntime_providers_cuda.so` is present; the CUDA runtime comes from the
local mjlab installation (`libcudart.so.12`, `libcublas.so.12`, `libcublasLt.so.12`, `libcudnn.so.9`
and the cuDNN 9 sub-libraries); the `CUDA_CACHE_PATH` directory holds 83 MiB, `index` plus ten
hashed entries whose contents carry PTX (`\.version 8.2`, `\.target sm_90`) with an `sm_120` tag.
TensorRT is unavailable here (the wheel's provider library is a stub and `libnvonnxparser.so.10`
is absent).

### 3. Plan latency solved

Production measurement tool, real closure and real worker:

| Cache | `planner_start` | `first_valid_plan` |
|---|---|---|
| cold | 24 905 ms (the compile) | 15.6 ms |
| warm | 649 / 761 / 1 823 ms | 14.9 / 15.3 / 16.3 ms |

One plan costs about 15 ms against a 0.5 s freshness limit. The CPU backend never produced an
acceptable plan at all.

### 4. The live GPU trial

Harness `/tmp/x2-d5-gpu-live-20261010T2320+0800`: the frozen Monitor #9 script with three additions
(GPU D5 config, GPU ORT and CUDA library paths, `CUDA_CACHE_PATH`), plus the GPU device and three
read-only library mounts; the guards `snapshot_check.py`, `live-guards.sh`, `test-live-guards.sh`
are byte-identical to the frozen harness; limits unchanged (`--network none --ipc private`, 4 CPUs,
4 GiB, 512 pids); same 9.5 s window.

Results:

- `[D5] execution provider 'cuda' attached` at startup; `denoiser warm call (cuda): 419.761 ms`.
- Manifest records `diffusion_denoiser_execution_provider = cuda`, `diffusion_zero_fill_history = true`,
  `diffusion_bootstrap_member = tennis_001`, `diffusion_cleanup_confirmed = true`.
- **`[manager] ownership transferred: owner=diffusion generation=3`** at exact `1791645111.880922414`
  = **23:11:51.880 (+08)**. This is the first live D5 handover recorded.
- CSV: 277 rows; **125 rows owned by `tennis-d5-cpu`, generation 3**, from exact `1791645111.892673`
  = **23:11:51.892 (+08)** to `1791645114.980963` = **23:11:54.981 (+08)** — a **3.088 s** D5 command
  interval at a median sample gap of 21.9 ms (largest gap 79.5 ms, under the 100 ms watchdog).
  Manager tick cost 0.69 / 1.59 / 16.22 ms (min/median/max).
- The controller released the harness (`harness_release`, `mode RL_ACTIVE`, `settle_end` after
  1.0018 s), so for the first time the robot was not held while D5 commanded.
- **The robot toppled.** Pelvis tilt from the recorded quaternion: 2.0° at handover, 2.7° at +25%,
  9.7° at half, 32.9° at +75%, **109.6°** in the last D5 row. Final simulator state
  `mode=release pelvis_z=0.137` (13.7 cm). Harness verdict `STOP_REASON=fall`, `RELEASED=1`.
- The controller's own watchdog did not latch first; the only latch is the harness's `operator_stop`.
- Cleanup: `CONTAINER_ABSENT`, no OOM, `diffusion_cleanup_confirmed=true`. Attach/container exit 4,
  which is the harness's verdict for a stop that is not `d5_window_complete`.

Conclusion: the GPU migration is complete and the D5 handover works in the live simulation. What
remains is a **control** problem: with the support removed, the first 3 s of D5 commands took the
robot from 2° to 110° of tilt. That is a different class of failure from everything before it, and
it is now reachable because D5 actually commands.

Not measured, and therefore unknown: the values of the 31 D5 commands (the recorder writes the
observation block only, so no action columns exist for the D5 rows), the published joint gains, the
joint torque limits, the anchor and IMU-frame terms used by the live conditioning, and any
comparison against the mjlab evaluation of the same checkpoint.

Artifacts: config `config/hardware/x2_sim_diffusion_gpu.yaml`; live base
`/tmp/x2-d5-gpu-live-20261010T2320+0800/`; offline probes under
`/tmp/x2-d5-gpu-offline-20261010T2305+0800/`; ONNX Runtime GPU wheel and its checksum under
`/tmp/x2-d5-gpu-20261010T2240+0800/`.

## Shared container now runs D5 on the GPU (authorized change)

The user authorized fixing the two blockers that stopped the normal launcher from running D5 on the
GPU. Both are done; nothing was deleted and every step is reversible.

1. **The controller build in the shared workspace is the new one.** The installed package at
   `~/ws/install/x2_rl_deploy_controller` (inside the container) now holds the build that was
   validated here: controller `f2759dee…`, planner worker with the launch-time warm call and the
   provider-verification fix. The previous install is kept as
   `~/ws/install/x2_rl_deploy_controller.pre-gpu-20261010` (controller `b1494443…`).
2. **The shared container has the GPU and a CUDA-capable ONNX Runtime.** The image ships a CPU-only
   Runtime, and Docker cannot add a device to an existing container, so the container was
   snapshotted, recreated and started again under the same name:
   - committed image `x2-humble-gpu:20261010` (`sha256:280be17e…`), which keeps `~/ws` and all
     other in-container state;
   - the previous container is kept, stopped, as `x2-humble-idle-20261010-backup`;
   - the new `x2-humble` keeps the original settings (host network, `/work`, `/tmp/.X11-unix`,
     `DISPLAY`, the NVIDIA variables, `sleep infinity`) and adds `--device nvidia.com/gpu=all`,
     `/dev/dri`, and three read-only/private mounts: `/opt/ort-gpu` (CUDA build of ONNX Runtime
     1.23.2 from `/home/agiuser/gpu-runtime/ort-gpu`), `/opt/cuda-libs` (the CUDA and cuDNN
     libraries already installed for mjlab), and `/opt/cuda-cache` (writable driver kernel cache,
     pre-populated with the 83 MiB compiled kernel set).
3. **The launcher picks the GPU runtime up automatically.** `~/ws/gpu_env.sh` inside the container
   puts `/opt/ort-gpu` and the CUDA libraries ahead of `/usr/local/lib` and sets
   `CUDA_CACHE_PATH=/opt/cuda-cache`. `start_controller.sh` sources that file when it exists
   (`X2_GPU_ENV` overrides the path). Without the file, every launch is exactly as before.

Verified in the shared container, read-only or measurement only (no trial):

- the installed worker starts on CUDA with the mounted cache: `denoiser warm call (cuda): 226.954807 ms`,
  READY frame after 1 459 ms, no crash;
- the launcher's own simulation preflight on the installed build passes:
  `config check: PASS`, `launch mode simulation: eligible`;
- `sim.sh` (host side) is unaffected: it manages Xvfb and the simulator by `docker exec` into
  `x2-humble`, which is still the container's name.

How to launch it:

```bash
# host
./sim.sh start
# container
cd /work/x2_docker
./start_controller.sh --simulation \
  --config x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion_gpu.yaml \
  --tracking-policy tennis-d5-cpu
```

The config flag is required: the launcher's `--simulation` default is the CPU config, and with the
CPU provider the D5 planner never returns an acceptable plan.

Out of scope by the user's decision, and still true: D5 topples the robot within about three
seconds of taking ownership, the input-placement re-check is skipped for CUDA, and a cold kernel
cache costs about 25 s at controller startup (the shared cache is pre-populated).

## start_controller.sh: previous-controller guard repaired (user request)

The launcher refused to start whenever a previous controller had exited abnormally:
`error: previous controller did not exit within 3 seconds after SIGINT`.  Two defects caused it.

1. **A gone pid counted as running.** `controller_running()` read `ps -o stat= -p <pid>` and treated
   anything that did not start with `Z` as running.  When `ps` returns empty (the pid vanished
   between `pgrep` and `ps`, or is not visible here) the comparison `[[ "" == Z* ]]` was false, so
   the function reported a live controller.  Worse, the container's PID 1 is `sleep infinity` and
   never reaps orphans, so a dead controller stays visible to `pgrep` for the container's whole
   life.  An empty state and a `Z` state are now both "not running".
2. **The pattern matched the caller.** `CONTROLLER_PATTERN='[x]2_rl_deploy_controller'` is a
   substring match on the whole command line, and the controller directory name appears in the
   config path passed to this script.  The launcher's own shell therefore matched its own guard;
   the guard signalled it, and with escalation it would `SIGKILL` its own caller.  The pattern is
   now anchored to the first command-line token, which is how `ros2 run` starts the binary:
   `'^[^ ]*x2_rl_deploy_controller( |$)'`.
3. **The hard stop is gone, as requested.** A previous controller is signalled but never blocks
   the launch: after a 3 s `SIGINT` wait the launcher escalates to `SIGKILL`, waits 2 s more, and
   then launches anyway with a warning.  Anything that survives `SIGKILL` (an unreaped zombie) is
   not code that can publish commands.

Verified in the shared container with a stub `ros2` on `PATH`, so no controller was launched:
negative case (nothing matching) starts cleanly with no warning; a matching process that ignores
`SIGINT` is removed by `SIGKILL` and the launch proceeds; the invoking shell, whose argument
contains the controller path, is no longer matched; and a process started with the full install
path as its first token is still matched.

## a+7 faulted: lane-start liveness read consumed the sample identity (fixed)

The first launcher-path attempt on the GPU faulted at `a+7`:

```text
reason="D5 simulator snapshot rejected: duplicate snapshot: sample id 34101 is not newer than 34101"
```

The shim publishes a new `sample_id` at the top of **every `mj_step`**, and the reader required a
strictly newer sample on **every** read.  At engagement the lane reads the channel twice in a row:
`Start()` as a liveness and identity check, then `Warmup()` a moment later to take the sample.  If
the simulator did not step between the two reads, both see the same id, and `Warmup` treated it as
a lane fault.  It is a race on the simulator's step rate, which is why the isolated trial passed
and the interactive run did not.  The lane's own comment already classified that case as transient
("Transient staleness / torn read / duplicate sample: no action, keep the lane state"), but warmup,
being a one-shot call, turned it into a fault.

Fix: a liveness check must not consume the sample identity.

- `DiffusionSimSnapshotReader::ReadLiveness()` runs every validation but accepts a sample equal to
the last **consumed** one and does not move the consumed identity; `ReadLatest()` keeps the strict
rule for real consumption.
- `DiffusionControllerLane::Start()` uses the liveness read; `Warmup()`, the reference bootstrap
command and the per-step path keep the consuming read.
- New focused case in `tests/diffusion_sim_provider_tests.cc` reproduces the collision
deterministically: liveness read, then a consuming read of the same sample must succeed, a second
consuming read of it must still fail, and the next sample is accepted.

Build (Monitor #44): attach/container 0/0, container absent, no OOM.  Suites **9/9 passed**,
including the new liveness case.  Canonical command trace byte-identical `6766acf6…`.
Installed into the shared container: controller `2cab2c21d50b0366edbd4c4cd175c97c840d41ad400c0c5ba1c8d533edfb48f6`,
worker `2b96791b61c98c9e50a478bae9ef3b35a2ef0b8c1ff7128d2628f547623e0f0c` (both byte-identical to the
verified private install tree).  The previous install is kept as
`x2_rl_deploy_controller.pre-liveness-20261010`.  The launcher's simulation preflight passes:
`config check: PASS`, `launch mode simulation: eligible`.

D5 topples the robot about three seconds after taking ownership. **Operator determination
(2026-10-11): that is a model-quality matter, not a controller defect.** The controller side did what
it must in that run: it handed over, decoded a current row on each 50 Hz tick, and published commands
from a plan 15 ms old against a 0.5 s limit. Do not attribute the fall to the controller and do not
carry it as a controller item; judge it from the recorded command stream, gains and observation.
Attribution of the two falls (`tennis-d5-cpu` at about 3 s and `vgk8-baseline` at 34 s) is **closed**
by decision on 2026-10-11 as model work that is not required.

Two controller-side notes stay true here: the CUDA input-placement re-check is skipped (the execution
provider device query aborts the worker), and the D5 command values **are** now recorded - schema 2
writes `act`, `tgt`, `pub`, `kp` and `kd`, which supersedes the earlier "not recorded" statement.

## Remaining gates and authority

### Status update 2026-10-11 (+08) — the handover gate is met

The bullets below are the 2026-10-10 disposition and are retained as history. They are no longer
the current status. Changes since that disposition:

- The live handover **succeeded** (Monitor #43): `[manager] ownership transferred: owner=diffusion
generation=3`, 125 D5 rows, generation 3, median command gap 21.9 ms. The predecessor-continuity
gate is met.
- The CPU plan-latency blocker is resolved by the GPU path: one plan takes about 15 ms against the
  0.5 s source-age limit. The CUDA kernel compile runs once at controller launch, before any policy
  is engaged.
- A lane-start race was found and fixed: the liveness read consumed the snapshot sample identity,
  so a warmup read that saw the same sample id faulted the lane. `ReadLiveness()` no longer consumes
  it. See the section above.
- Three VGK8 diffusion policies are installed and load-verified
  (`vgk8-baseline`, `vgk8-dropout20`, `vgk8-dropout50`); see
  [VGK8-DIFFUSION-BUNDLES-INSTALL-20261011.md](../2026-10-11/VGK8-DIFFUSION-BUNDLES-INSTALL-20261011.md).
- Operator report 2026-10-11: `vgk8-baseline` behaves as expected in simulation. This is an operator
  report, not a measured record. The trial is `not measured` here: duration, handover timestamp,
  whether the robot stayed upright for the whole motion, and cleanup evidence are all unrecorded in
  this repository.

Still unmeasured or untested after that milestone:

- D5 commands and gains ARE recorded now: the schema-2 evidence CSV carries `act`, `tgt`, `pub`,
  `kp` and `kd` for every diffusion row, and 79 live observation channels. A repeat fall can
  therefore be attributed to the command stream, the gains or the observation with the existing
  recorder. Still missing: the exact 99-value decoder conditioning and the rich inference trace.
  Measurement: [G6-LIVE-MEASUREMENT-20261011.md](../2026-10-11/G6-LIVE-MEASUREMENT-20261011.md).
- Manager tick rate and cost are measured for the diffusion owner: **49.98-49.99 Hz of accepted
  commands**, tick wall time median 1.7 ms, p99 3.5 ms. The `inference_seq` counter increments only
  on acceptance, so this is the control cadence, not a tick-attempt rate. The evidence CSV is written
  by a *sampler* (20 ms test evaluated once per 2 ms loop iteration), so its 21.1 ms / 47.4 Hz row
  cadence and its 20/22 ms interval alternation are recording artefacts - not the command cadence and
  not repeated commands. The recorded action age is a sampled phase: only its maximum is meaningful
  (20.7 ms, about one refresh interval), and its ~10 ms median is **not** latency.
- The rich inference trace and the exact 99-value decoder conditioning remain unpopulated, and this is
  **closed** by decision on 2026-10-11: the trace exists behind `diagnostic_trace.enabled` and was not
  enabled. No further tests are wanted.
- Live stale-plan and exhausted-plan command behaviour: **not tested**, and **closed** by decision on
  2026-10-11. The logic stays covered by the offline fixtures.
- A deterministic failed-handover record with an exact fault reason: **not captured**, and **closed**
  by decision on 2026-10-11 as not required. The fallback contract is proven by the offline
  `policy_manager_tests` and `runner_tests` suites; re-open if a live successor fault occurs and the
  record cannot show which lane published.
- The `head` sensor group goes silent for about 502 ms and used to latch `sensor_stale`. It recurs
  across runs since 2026-09-27 in diffusion and non-diffusion runs. **Cause resolved (2026-10-11,
  operator statement):** the simulator is closed first, while the controller still runs. The physics
  steps then stop, so the lane loses its plan source and the head group stops publishing. The
  observation builder does not fail on a stale joint (only on one never received), so a stale head
  group does not by itself block the observation. **The head is no longer checked** (2026-10-11):
  `unmonitored_sensor_groups: [head]`, the upper body (`arm`, `chest_imu`) is report-only at 500 ms,
  and `leg`/`waist`/`torso_imu` latch at **100 ms**. The same operator action now ends the run about
  400 ms earlier as `action_stale`, which points at the real cause.
- Plan-latency p99, command jitter and action-coverage evidence as a set: **partially measured**
  (action cadence and age, above).
- G5 action-watchdog unit defect: **fixed and software-validated** on 2026-10-11. All four
  `hardware_runtime.cc` call sites passed seconds to a millisecond API, so the age
  `now_ms/1000 - last_action_ms` was a large negative number and the 100 ms limit could never be
  exceeded: the watchdog was dead in every RL mode after the first accepted action. The sites are
  now one call with the strongly typed millisecond value, `mark_action` uses the typed conversion,
  and `safety_time_tests` reproduces the old arithmetic. 10/10 suites pass and the canonical
  command stream is byte-identical. Consequence: a gap above 100 ms between accepted actions in an
  RL mode now latches `action_stale` and damping, irreversibly. Watchdog *qualification* against a
  real stall (hardware or a deliberate live stall) is still **not measured**.
- G4 reference-pair bootstrap: **paused**; the production runner requires zero-fill history, which
  deviates from the contract's eight actual VAE pairs and `history_from_standing_policy: forbidden`.
- Hardware root-motion estimation (D6), TensorRT and aarch64 packaging: **not authorized**.

The earlier failure analysis follows, for history.

### 2026-10-10 disposition (historical)

- Corrected-binary live D5 request: **tested**; handover gate **failed** within the 9.037-second window.
- Predecessor commands continue in recorded samples. No D5 owner, action cadence, receipts or history is measured.
- First-action conditioning freshness and source age: **not measured**.
- Live stale/exhausted-plan command behavior: **not tested**.
- G5 action-watchdog qualification: **excluded**; four callers still have the unit defect.
- G4 reference-pair bootstrap: **paused**; the production runner requires zero-fill history.

VAE/D5 CSV observation has 79 runner-input values, not the 99-value decoder conditioning.
It precedes handover entry seeding and can differ from a prepared first-action input.
`action_age_us` measures age since acceptance, not age of the inference input.
The rich inference trace remains unpopulated.
Do not infer source freshness or physical actuator execution from these fields.

The minimal generation-cache repair and focused software validation are complete.
The corrected-binary live trial still failed. A diagnostic trial named the cause:
the D5 warmup plan was rejected as stale (`SOURCE_TOO_OLD`, 0.5 s plan source-age limit).
The warmup age gate is now removed by decision and software-validated, but the live handover
still does not occur: the used-plan path never obtains an acceptable plan inside the 9.5 s window.
The exact reason (plan too old versus no plan) is not measured; adding that one status line is the
cheapest next step. G4/G5/model/gain/threshold scope stays unchanged.

## Artifact references

- Private build/test logs: `/tmp/x2-evidence-validation-cWnzKj/` and `revision2/`.
- Offline, failed nominal and diagnostic logs: `/tmp/x2-d5-validation-20261010T195414+0800/`.
- Corrected nominal attempt stopped by harness defect: `/tmp/x2-d5-nominal-retry-20261010T2030+0800-adZgf3/`.
- Completed log-guard nominal attempt with failed handover gate: `/tmp/x2-d5-logguard-20261010T2042+0800-FsYYaq/`.
- Generation-cache repair build and focused tests: `/tmp/x2-generation-fix/`.
- Corrected-binary delegated trial/report: `/tmp/x2-d5-postfix-20261010T2132+0800-l5zvAp/`, `/tmp/x2-d5-postfix-subagent-report.md`.
- Child reports: `/home/agiuser/.pi/agent/sessions/--home-agiuser-projects--/subagent-artifacts/outputs/0baf6286-3063-4dcb-82e7-36ace40a80e4/diffusion-validation/{evidence,runtime,review}.md`.
- Workflow receipt: `/tmp/pi-subagents-uid-1001/async-subagent-runs/0baf6286-3063-4dcb-82e7-36ace40a80e4/workflow-receipt.json`.

Temporary and session-managed artifact paths are retained now. They are not permanent release evidence.
