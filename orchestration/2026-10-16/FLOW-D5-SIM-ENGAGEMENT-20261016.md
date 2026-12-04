# D5 flow lane — first vendor-simulator engagements

Date: 2026-10-16 (+08), 23:14-23:20. Repo: `x2_docker`, worktree
`/home/agiuser/projects/worktrees/x2_docker/flow-d5-20261016`, branch `fxy/flow/d5-euler-lane`.
Container: `x2-flow-d5-sim` (image `x2-humble-gpu:20261010`, **no GPU requested**, software GL).
Evidence: `/home/agiuser/projects/flow-d5-sim-20261016/<arm>.{controller,watch}`.

Status: **the flow bundles load, engage, plan and execute in the vendor simulator. Every arm ended
in a controller latch. No policy comparison is supported by this run.** No robot was involved.

## Procedure

For each arm, in a **fresh** simulator session, one bounded engagement with an identical procedure:

1. `sim.sh stop`, then `sim.sh start --robot x2_suspended` with
   `X2_DIFFUSION_SNAPSHOT=/tmp/x2_d5_snapshot.bin`. The shim reports `mode=hold ready=1`,
   `pelvis_z=0.673`, `force=220 N` (hanging in the shoulder harness) before each arm.
2. `start_controller.sh --config x2_sim_diffusion.yaml --tracking-policy <arm>` with the policy
   store beside the config (`config/rl_model/`, installed with `install_d5_bundle.sh`).
   The denoiser execution provider is `cpu` in that configuration.
3. Keys over a FIFO held open by the driver (`exec 9<>`), the method the keyframe-guidance
   `live-trial.sh` uses: `2` (JOINT_DEFAULT) then `a`+`7` (D5 zero-fill start).
4. Record 40 s or until a latch; then stop the exact controller pid and the simulator.

The first attempt is void and is not reported: it latched `terminal_lost (stdin EOF)` because the
driver used a background writer instead of `exec 9<>`, and it left the robot fallen in the
simulator, which contaminated the run after it. Both were fixed before the three arms below; each
of those started from `mode=hold, pelvis_z=0.673`.

## Results

| Arm | Family / sampler | Accepted plans during warmup | Warmup `waiting_for_plan` ticks | Logged latch (`[safety]`) | Release to 10 % height loss | Release to latch | Min `pelvis_z` |
|---|---|---|---|---|---|---|---|
| `flow36-baseline` | flow, `euler_x0`, 6 steps | 1 | 9 | `tilt_exceeded` (89.2 deg) | 0.65 s | ~1.5 s | **0.063** |
| `flow36-dropout20` | flow, `euler_x0`, 6 steps | 4 | 6 | `tilt_exceeded` (88.1 deg) | 0.76 s | ~1.5 s | **0.060** |
| `vgk36-baseline` | diffusion, 20 DDIM updates | 0 | 10 | `action_stale` (102 ms of a 100 ms bound) | 0.33 s | ~0.1 s | 0.330 |

Read the `waiting_for_plan` column with the caveat in the next section: those ticks are the
**warmup** interval only, before the harness releases. The `[d5step]` diagnostic prints the first
ten steps of the lane and afterwards only a step that takes 30 ms or more, so it cannot report the
plan cadence after the release.

All three arms: harness released (`mode=release`, `force=0.00 N`), ownership transferred to
`owner=diffusion` generation 3, and the bundle loaded from the store.

## The safety logs, and which watchdog actually fired

The complete set of `[safety]` lines, one per arm:

```
flow36-baseline   [safety] LATCH: tilt_exceeded (pelvis tilt 89.2 deg (limit 60.0) sustained 500 ms (limit 500 ms))
flow36-dropout20  [safety] LATCH: tilt_exceeded (pelvis tilt 88.1 deg (limit 60.0) sustained 500 ms (limit 500 ms))
vgk36-baseline    [safety] LATCH: action_stale (no fresh valid action for 102 ms (limit 100 ms))
```

So the two flow arms latched on **tilt**, and there is no `action_stale` line in either flow log at
all. The flow arms did receive actions: `action_stale` has a 100 ms bound and would have fired long
before a 500 ms sustained tilt. The diffusion arm latched on `action_stale` exactly as predicted.

Supporting facts from the same logs:

- **The sensor path was healthy at the latch.** The receive diagnostics report `in_flight=0` on
every group, sample ages of 783-946 us, and `stamp=ok`. The latch was not a communications fault.
- **The 50 Hz lane never stalled.** `[d5step]` prints a line when a cycle takes 30 ms or more (and
  for the first ten steps). After the first accepted plan, no further line appears during the
  ~1.5 s before the latch, so no owned cycle reached 30 ms.
- **Each flow arm held about one plan horizon, then collapsed.** The plan holds 33 rows, that is
  660 ms at 50 Hz. Measured from the harness release, `pelvis_z` lost 10 % of its height at 0.65 s
  (`flow36-baseline`) and 0.76 s (`flow36-dropout20`), then the body collapsed over about 1 s.
- **The diffusion arm free-fell from the start** (10 % height lost at 0.33 s) with no action at all.
- Post-latch the runner reports `D5 measured state rejected: simulator reset: snapshot is
  invalidated`, which is the fallen simulator, not a second fault.

**Withdrawn claim.** An earlier version of this record said the flow planner was starved, citing 1
and 4 accepted actions against 9 and 6 waiting ticks. That evidence is from the **warmup** window,
because the diagnostic stops printing fast cycles once the lane has taken ten steps. The counts do
not describe the engagement, and they do not show starvation. The claim is withdrawn.

**Hypothesis that remains open, and is not proven here.** The hold times (0.65 s, 0.76 s) sit close
to the 660 ms plan horizon. That is consistent with the executed plan running out before the next
one arrived, which would mean a CPU plan latency above one horizon once the lane, at 50 Hz, competes
for CPU with the sensor callbacks and the simulator. It is equally consistent with a plan that was
executed correctly and was simply not good enough to hold the body. **These logs cannot separate
the two**, because no per-plan request-to-accept latency is recorded after the release.

## What this establishes

1. **The flow lane runs end to end in the vendor simulator.** A `flow_tracking` / `schema_version: 2`
   bundle loads through the real policy store, engages, releases the harness, and produces accepted
   plans and decoded actions on the execution tick (`[d5step] ... status=action detail=raw latent
   decoded at the execution tick`). This is the first closed-loop evidence for the flow family
   anywhere outside mjlab.
2. **The flow arms fell within 3-4 s** of the harness release, twice, in fresh sessions.
3. **The diffusion control could not plan at all**: 0 accepted actions, 10 `waiting_for_plan`
   ticks, and an `action_stale` latch at 102 ms. This reproduces the limitation the launcher
   itself documents: *"The D5 denoiser needs the GPU: on the CPU provider its planner never
   returns an acceptable plan inside the D5 window."*

## What this does NOT establish

- **No policy comparison, and no ranking.** The control arm produced no plan, so the two families
  are not measured under the same conditions. The comparison this run was meant to make is
  **not measured**.
- **The flow falls are not attributable to the policy.** The provider was CPU, the harness release
  drops the robot with no support, and the executed plan ran out on timescales close to its own
  horizon. But the logs cannot separate a late plan from a poor plan, and no repetition was run. A
  fall under those conditions says little about the policy itself.
- One engagement per arm, no repetition, no variance, no statistics.
- No GPU, no TensorRT, no aarch64, no hardware, no TF32 measurement. This host's GPU is
  unavailable (`nvidia-smi` fails; the shared `x2-humble` container cannot start because
  `nvidia.com/gpu=all` no longer resolves).
- The 6-step grid was not re-measured here; the latency evidence for it comes from the Orin run.

## Next action, with its requirement

Restore the local GPU (or run on a GPU host), then repeat with the `_gpu` simulator configuration
and at least five engagements per arm, so the diffusion control can actually plan. Only then is a
family comparison meaningful. No robot, no aarch64 and no hardware work follows from this record.
