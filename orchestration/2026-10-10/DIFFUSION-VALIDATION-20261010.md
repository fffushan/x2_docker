# Diffusion validation — zero-fill simulation path

Date: 2026-10-10 (+08).
Authority: user requested remaining validation with `ds-oc/deepseek-flash:high` subagents.
Repository: `/home/agiuser/projects/x2_docker`, branch `fxy/g6-sync-20261010T165100+0800`, base `2bcc49d`.
The primary checkout is the source authority. Use serial writers. Do not create source worktrees.

## Scope

1. Repair only evidence fields needed for owner identity, true observation/action data and measured inference duration.
2. Validate the selected real CPU bundle, coherent simulator snapshots, preparation/first-action handover, current-state decoding, receipt-backed history, stale/exhausted plans and cleanup.
3. Independently inspect the final diff and evidence.

The runner architecture is already implemented. No new scheduler, telemetry framework, model change, gain change or speculative rollback.
G4 reference bootstrap, four G5 watchdog sites, TensorRT, hardware, remote GPU, deployment, commit and push remain outside scope.
Preserve the current dirty `orchestration/2026-10-10/G6-SOFTWARE-HANDOVER.md` and the named stash.

## Exclusive edit boundaries

- Evidence worker: `hardware_runtime.{h,cc}`, existing evidence/inference trace interfaces and their focused tests only.
- Validation worker: validation utilities/tests and simulation-only scratch configs only. No production runtime repair without parent approval.
- Reviewer: read-only source and final evidence inspection.
- Parent: integration decisions, monitored long execution and final acceptance/status records.

## Validation boundaries

Use the primary checkout but private build/install/test state. Do not use shared `~/ws/build` or replace the installed binary.
Before a long command, give the parent a frozen explicit-Bash script, expected runtime, output directory, resource limits and exact cleanup.
The parent runs long builds/experiments through MonitorCreate. Do not start untracked background processes.
A live test must isolate DDS/network/IPC, snapshot, harness control/state/debug, simulator working directory, controller logs and process ownership.
Never invoke a launcher that can stop existing processes. Never signal shared simulator/controller processes.
Prerecord one short nominal trial budget, stop conditions and one deterministic stale/exhaustion test. Do not retry falls to improve outcomes.
Require publisher-free preflight and relevant software checks before live command execution.
Keep all frozen model assets unchanged. `tennis-d5-cpu` uses its matching frozen VAE/statistics, not the newer VGK8 bundle.
The current zero-fill `a+7` request prepares then transfers automatically after a valid first command; `a+8` is not a second activation gate.
G5 is still defective. These tests cannot claim action-watchdog qualification or hardware safety.

## Evidence-repair validation

Monitor #2 validated the first frozen revision on 2026-10-10, ending 19:45:16.693 (+08).
Private package build exits 0. Seven focused suites pass in 1.84 seconds.
The canonical command trace remains byte-identical: SHA-256 `6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`.
All 118 recorded source hashes match. The exact private container was removed; `OOMKilled=false`.
Artifacts: `/tmp/x2-evidence-validation-cWnzKj/`; build/install outputs remain under `output/`.

Accepted scope: VAE/D5 CSV observation is the 79-value runner input, not the 99-value decoder conditioning.
`inference_ms` is manager-tick wall time, not ONNX-only duration. Rich trace wiring remains deferred.
The writer confirmed a handover-evidence mismatch: pre-tick owner observation could pair with successor action/generation.
Revision 2 implements post-tick owner selection and one mutex-coherent evidence bundle.
Monitor #3 validated it on 2026-10-10, ending 19:52:46.211 (+08).
Incremental build exits 0 in 13.7 seconds. Seven focused suites pass in 1.84 seconds.
The canonical trace remains byte-identical. All 118 source hashes match; exact private container cleanup is verified.
Artifacts: `/tmp/x2-evidence-validation-cWnzKj/revision2/`; private build/install retained under `output/`.
Private installed binary SHA-256: `7f745bcba6314b1875701cb4da8b4fcf00806780c7fed08e05154deda136071f`.
The build-tree binary has a different hash because installation processes its runtime library path.
The CSV input still precedes handover entry seeding and may differ from a prepared first-action input.
Helper tests do not prove live runtime recording or exact decoder-conditioning capture.
The validation child now owns the authorized next checks. Live diffusion validation has not started.
G4 and G5 remain unchanged.

## Offline diffusion validation and live preparation

Worker artifacts: `/tmp/x2-d5-validation-20261010T195414+0800/`.
The private offline run exits 0 at 19:54:53 (+08). All recorded command exit codes match expectations.
Simulation preflight passes. Hardware mode exits 4; missing `sim.diffusion` exits 1.
The real-model direct lane integration passes. Lifecycle and runner-backend arms use a deterministic fixture.
Preload first-valid-plan median is 257.769 ms; this is not live manager-step timing.
Snapshot selftest passes 27 checks. Harness selftest passes 38 checks.
All 118 source hashes still match the parent-validated revision. The exact offline container is removed.

The proposed nominal trial is within authorized simulation scope, but has not run.
Parent requires harness-only corrections before launch: exact latch detection, owned-ID cleanup,
exit-status propagation, coherent/fresh snapshot validation, consumed-shim attribution and an exact startup deadline.
The active diffusion window stays at most 10 seconds. No fall retry, threshold change or G4/G5 work is authorized.

## First nominal setup attempt

Monitor #4 ended on 2026-10-10 at 20:03:35.323 (+08), before controller startup.
Docker attach and container exit codes are both 3. The host monitor exits 1.
The readiness command received no `/aima/hal/odom/state` sample within the 90-second budget.
The simulator reached its startup state and wrote a valid 20-body snapshot in hold mode.
Final shim state: simulation time 63.398 seconds, pelvis height 0.674 m, harness `hold ready=1`.
No controller log or command-run evidence exists. No diffusion action or live gate was tested.
The exact private container was removed. No OOM occurred. All 118 source hashes remain unchanged.
Artifacts: `/tmp/x2-d5-validation-20261010T195414+0800/live/` and `live-run.log`.
A log warning says loopback multicast is disabled. The cause of the readiness failure is not established.
The validator must diagnose a small publisher-free transport/readiness probe before proposing a retry.
Do not rerun the identical command, extend its timeout, or use host networking.

## Read-only DDS diagnostic result

Monitor #5 completed at 20:09:21.665 (+08) with Docker attach/container exit 0/0.
The exact private container was removed; no OOM. All 118 source hashes still match.
Artifacts: `/tmp/x2-d5-validation-20261010T195414+0800/probe/` and `probe-run.log`.
The vendor node/topics are visible. Default and BEST_EFFORT odometry reads both exit 0.
Snapshot validity, freshness, body order, model/trial consistency and sample/time advancement pass.
Leg-state echo exits 1 because Python cannot import `aimdk_msgs/msg/JointStateArray`.
The bounded odometry-rate measurement reports approximately 439–446 Hz, then exits 124 at its limit.
This is diagnostic evidence, not an all-green live controller test or controller-cadence measurement.
The prior odometry-readiness failure was not reproduced. Its cause remains unknown.

The validation worker completed its report. The independent reviewer is now active.
Saved validation report: session-managed `diffusion-validation/runtime.md` under workflow `0baf6286-3063-4dcb-82e7-36ace40a80e4`.
The parent identified stale bottom-of-report statements about probe execution/hashes and the earlier setup hypothesis.
The reviewer was given the exact executed probe artifacts and evidence boundaries.
No nominal retry is authorized yet. No live diffusion command has been tested.

## Final disposition

All three workflow children completed. Independent review found no P0/P1 defect in the evidence patch.
The software verdict is PASS WITH LIMITATIONS. Live controller validation remains incomplete.
See [final parent result](DIFFUSION-VALIDATION-RESULT-20261010.md) for P2 dispositions and exact evidence scope.
The parent corrected comments only after revision-2 validation. No executable behavior changed.
No nominal retry is authorized. One bounded retry with the observed-working readiness ordering needs user approval.
G4/G5/hardware/model/gain/deployment scope is unchanged.

## Authorized nominal retry

User approval: 2026-10-10 (+08), one corrected isolated nominal attempt.
Parent runs the frozen explicit-Bash harness at `/tmp/x2-d5-nominal-retry-20261010T2030+0800-adZgf3/`.
Use the existing verified build binary; only reviewed header comments differ from its source manifest.
Use shim readiness, ten-second discovery settle, explicit odometry type/BEST_EFFORT QoS and retained errors.
Verify leg-state receipt with the copied AimDK Python path before controller startup.
Send `2` only after controller help; send `a+7` only after JOINT_DEFAULT completes within eight seconds.
D5 stop begins near nine seconds. Independent timer bounds the owned controller group by 9.9 seconds.
No timeout increase, threshold/model/gain change, shared install change, fall retry or additional nominal attempt.

## Corrected nominal attempt outcome

Monitor #6 finishes at `2026-10-10T12:31:33.472550063Z` = 20:31:33.472 (+08).
Host monitor exit 1; Docker attach/container exits 4/4. Stop reason: `joint_default_expired`.
Odometry, leg-state receipt and coherent snapshot checks pass. The C++ controller starts.
JOINT_DEFAULT completes in 3.002 s, but the private harness misses completion.
Confirmed harness defect: Event stores records in memory; Finalize writes them to disk only after stop.
Both live completion and live fault predicates incorrectly rely on the disk event file.
No D5 request was sent. No release occurred. Final pelvis height is 0.673 m under the harness.
Exact private container is absent; no OOM. Frozen executable inputs and executed script hashes match.
Raw failed attempt and parent analysis remain at `/tmp/x2-d5-nominal-retry-20261010T2030+0800-adZgf3/`.
No automatic retry. A private log-based predicate correction and offline playback check must precede any further user-approved trial.

## Log-based guard correction and approved next attempt

User approved private guard correction and the proposed further bounded trial on 2026-10-10 (+08).
New harness: `/tmp/x2-d5-logguard-20261010T2042+0800-FsYYaq/`.
Both live completion and fault checks now use existing controller console markers.
Saved-log playback and focused refusal/latch/error controls pass 21 checks.
The harness no longer polls finalized event files. Simulator exit also stops the attempt.
No production source, model, gain, timeout or threshold changed. The D5 maximum remains ten seconds.
The parent will launch one monitored attempt, then inspect all raw evidence. No automatic retry.

## Log-guard nominal result

Monitor #7 completed with host/attach/container exits 0/0/0 at 20:43:12.097 (+08).
Command completion is not validation acceptance. The live D5 handover gate failed.
The controller accepted a+7 at 20:43:01.458 (+08), then stayed in RL_BLEND until deliberate stop 9.038 s later.
All 389 post-request CSV rows report the predecessor identity `standing`, generation 2; commands remain held.
No D5 owner appears; the harness never releases. Final pelvis height is 0.673 m under harness support.
Confirmed static generation defect: the manager allocates global D5 generation 3, but the lane-local cached D5 input tag is 2.
Prepared-input validation rejects that mismatch. A warming fault keeps the predecessor and need not produce a console latch.
The exact live internal fault reason is not recorded. It is consistent with this source defect, not traced causal proof.
No production repair or retry ran. The private container is removed; cleanup manifest true; source/assets/script hashes agree.
Details: [final parent result](DIFFUSION-VALIDATION-RESULT-20261010.md).
Next: user approval for a focused authoritative-generation cache repair, cross-lane regression and private rebuild before another trial.

## Generation-cache repair result

User authorized a minimal fix only. No additional live trial is authorized.
The runtime now caches the exact manager-tagged observation returned by SubmitObservation.
Duplicate generation hints are removed; the existing stale-generation checks remain.
A focused cross-lane regression covers owner generation 2 and D5 generation 3.
Monitor #8 exits 0; private package build passes in 13.8 s; seven focused suites pass in 1.84 s.
Canonical bytes remain unchanged. All 118 source hashes match; exact private container removed; no OOM.
Artifacts: `/tmp/x2-generation-fix/`. Shared install, G4/G5, model/gain/thresholds remain unchanged.
Live acceptance after this repair remains untested.

## Post-fix delegated trial

User authorized a test subagent; DeepSeek Flash high worker `c12902c9-f2c9-4e8a-acb7-66c1f3838449` completed.
Parent Monitor #9 executes one frozen trial on the corrected `e2d893df…` binary at commit `f77be2a`.
Monitor/attach/container exits 0/0/0; the live handover gate fails again.
D5 request-to-deliberate-stop is 9.037 s. All 387 post-request rows retain the JOINT_DEFAULT predecessor and generation 2.
No D5 owner/action appears; no release. Private container removed/no OOM; all source/closure hashes agree.
Exact internal preparation/fault state remains unknown; no source edits or retry followed.
Child report: `/tmp/x2-d5-postfix-subagent-report.md`.
Artifacts: `/tmp/x2-d5-postfix-20261010T2132+0800-l5zvAp/`.
Next proposal requires authority: record existing manager fault records and safe D5 status once, with no framework or timeout extension.

## Evidence and stop conditions

Save full raw commands, exit codes, source/config/binary hashes and owned-process IDs. Keep original failures.
Report implementation, numerical/software evidence, live observations and limitations separately.
Use UTC+8 and short controlled-English sentences. Machine log timestamps stay exact beside converted times.
If a concrete source defect, unsupported interface, missing isolation or safety prerequisite blocks validation, report it and ask the parent.
Do not expand production scope or weaken tests/thresholds. Parent acceptance is required before declaring completion.
