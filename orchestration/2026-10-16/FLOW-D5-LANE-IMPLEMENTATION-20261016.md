# D5 flow-matching (x0 Euler) lane — implementation record

Status: **implemented, reviewed, and accepted in software, 2026-10-16 (+08).** Everything is in the
working tree; **nothing is committed and nothing is pushed.** No simulator engagement, no
controller launch, no ROS node, no robot command and no policy-store install was performed.

Repo: `x2_docker`, worktree `/home/agiuser/projects/worktrees/x2_docker/flow-d5-20261016`, branch
`fxy/flow/d5-euler-lane`, base `2cb74d4`.
Plan: `docs/plan/PLAN-d5-flow-matching-sampler.md`. Brief: `orchestration/2026-10-16/FLOW-D5-LANE-BRIEF-20261016.md`.

## Goal

Let the existing D5 simulation-only lane sample the trained x0 flow-matching checkpoints. The
history, clean mask, statistics, bootstrap VAE, decoder, scheduler, payload framing and evidence
stay as they were; only the update rule is new.

## What was implemented

Nine serial stages, five writers and two independent read-only reviews, all on
`ds-oc/deepseek-flash:high` under a parent supervisor.

| Stage | Scope |
|---|---|
| S1 | `SamplerMethod`, `kMaxFlowUpdates`, `FlowGrid`, `BuildFlowGrid`, `RunEulerFlowSampler`, `FlowDiagnostics` |
| S2 | Descriptor: `flow_tracking`, `schema_version: 2`, the strict `sampler` block, `step_updates`, every family/schema/sampler refusal |
| S3 | Request fields and payload block, runtime-config validation, worker dispatch, lane copy |
| S4 | `PolicyFamily::FLOW_TRACKING`, truthful sampler reporting, four flow guidance refusals |
| S5 | Tooling: builder flags, flow fixture cases, the flow oracle fixture, harness `--sampler euler_x0` |
| S6 | Independent read-only review of the whole diff against the plan and the brief |
| S7 | The six review fixes |
| S8 | The real flow oracle run plus the C++ harness comparison (gate G2) |
| S9 | Real-asset integration coverage for findings 3 and 4 |

One approved scope extension: the grid code lives in a new ONNX-Runtime-free header
`include/x2_rl_deploy_controller/diffusion_flow_grid.h`. Reason: `diffusion_bundle.cc` is compiled
by five closure/preflight targets that do not link `diffusion_numerics.cc`, and `diffusion_types.h`
must not include the sampler/model-wrapper header. `diffusion_types.h` carries a `static_assert`
tying `kMaxFlowLevel` to `kScheduleLevels - 1` so the ceiling cannot drift silently.

## Numeric contract (parity with mjlab)

`level[i] = round_half_to_even(max_level * (steps - i) / steps)` in double, rounded with
`nearbyint` (`1000/16 = 62.5` gives 62, not 63). The update is float32 in this order:
`ratio = (destination / max_level) / (source / max_level)`, then
`ratio * sample + (1 - ratio) * x0_hat`, with **no** `destination == 0` special case. Step ids are
`clean ? 0 : source` per row and per block, identical to DDIM and to mjlab. Fixed entries are
restored after the initial mask and after every update; the network is never called at source
level 0. A test pins the float32 order so a later "simplification" to `destination / source`
fails, and swapping `nearbyint` for `lround` produces 8 test failures.

## Acceptance (cold build, fresh bases, 2026-10-16 22:5x +08)

| Suite | Baseline `2cb74d4` | Final |
|---|---|---|
| `colcon build` (cold, fresh bases) | `COLCON_RC=0`, 54.6 s | `COLCON_RC=0`, 1 min 27 s |
| `x2_diffusion_numerics_tests` | `failures=0 skipped=2` | identical |
| `x2_diffusion_bundle_tests` (fixture) | `all passed (217 checks)` | `all passed (277 checks)` |
| `x2_diffusion_runtime_tests` | all passed | all passed |
| `x2_diffusion_runner_tests` | rc=0 | rc=0 |
| `x2_diffusion_guidance_tests` | `all passed (3845 checks)` | identical |
| `x2_hardware_logic_tests` | all passed | all passed |
| `x2_policy_manager_tests` | all passed | all passed |
| `x2_loader_contract_tests` | rc=2 **pre-existing** | rc=2, unchanged |
| tool tests | 919 / 125 / 44 checks | 965 / 150 / 44 checks |
| `x2_diffusion_integration_tests` (DDIM bundle) | 2 failures at base | 1 failure, the pre-existing one below |
| `x2_diffusion_integration_tests` (flow bundle) | not applicable | **`all passed (0 failures)`, rc=0** |

Two pre-existing integration failures, both present at base `2cb74d4` and neither caused by this
work: a stale expected substring (corrected in the same test file, so the DDIM invocation fell
from 2 failures to 1), and `the owner dispatches an action after activation`, which is a
CPU-only-host timing limit (measured round trips: base 0.748 s, single sample; HEAD 0.729 / 0.756 /
0.771 s over three runs) against the frozen 0.500 s plan source-age limit. The limit was **not**
relaxed to make the test pass.

## Gate G2 — the flow sampler against an independent reference

`emit_oracle_fixture.py --sampler euler_x0 --flow-steps 6` ran on the host with the real flow
denoiser (`c4736acf…`, 80,687,086 bytes, `x0_linear_flow` / `euler_x0` / `max_level 1000`), and the
C++ harness then recomputed the same window. Over all six updates: `x0_hat` and `final_tokens`
`max_abs = 0`, `step_ids` and both clean masks `max_abs = 0`, with the optional decoder comparison
at `1.19e-06`.

Limits of that gate: both sides run the same exported ONNX bytes, so it proves the **C++ sampler,
step-id rule, mask restore and ladder** match an independent Python implementation. It does **not**
prove the exported graph equals the trained torch model, and it is one fixture, one seed
(20261008), one grid.

## The two real bundles

Built with `build_bundle.py`, not installed anywhere.

| | `flow36-baseline` | `flow36-dropout20` |
|---|---|---|
| Denoiser ONNX sha256 | `c4736acf…` | `7592f2ea…` (exported in this work, checkpoint step 171423) |
| `family` / `schema_version` | `flow_tracking` / 2 | `flow_tracking` / 2 |
| `sampler` | `euler_x0`, `max_level 1000`, `steps 6`, levels `[1000,833,667,500,333,167,0]` | identical |
| `dimensions` | `step_updates: 6`, no `ddim_updates` | identical |
| `schedule`, `guidance_references` | absent, none | absent, none |
| `--check-config` | PASS, `command readiness: allowed`, `launch mode hardware: eligible` | same |

All non-denoiser assets are byte-for-byte copies of the installed `vgk36-baseline` bundle
(`stats.json`, `encoder.onnx`, `decoder.onnx`, `motion.json`, `vae_contract.json`,
`vae_descriptor.json`). The statistics identity `2fdd8236…` equals the flow runs' projection
statistics identity, so reuse was expected and is now verified.

**Correction to the plan:** both flow arms carry the **same** `task.model_identity`
(`8ca3a677…`), because that hash covers the model description, not the weights. The field is
provenance; the arms are distinguished by the denoiser digest and by the ONNX metadata
`checkpoint_step` (155097 / 171423), and by their policy names.

Bundle location: `/home/agiuser/.pi/agent/flow-d5-bundles-20261016/`.

## Review findings and dispositions

Verdict: **ACCEPT WITH FIXES**. No finding touched the update rule.

| Finding | Severity | Disposition |
|---|---|---|
| New production header outside every stage allowlist | major (paper) | Recorded as the approved extension in the plan and the brief, plus the `static_assert` guard |
| Test depended on directory iteration order | minor | Fixed: lookup by name |
| Lane-level guidance refusal untested at the call site | minor | **Fixed**: real lane, real closure, both families; the flow refusal fires only for flow |
| Flow `LoadedPolicyJson` untested | minor | **Fixed**: asserts the emitted text for both families |
| Two in-loop refusals unreachable | minor | Kept as defence-in-depth, marked, and documented as untested |
| DDIM harness key `ddim_ran` renamed | minor | Fixed: kept as an additional key |
| DDIM oracle fixture bytes changed | minor | **Closure: the premise was wrong.** A controlled A/B of the base tool against the current tool on identical inputs gives byte-identical fixtures (`cdeab53f…`, 5,702,896 bytes). My first comparison differed only because I omitted `--world-motion`, so the tool used its synthetic probe |

A useful friction point: S7 pushed back on my instruction to restore `sort_keys`, with evidence
that the base never sorted this payload. The A/B above confirms S7 and corrects the reviewer.

## Limits

- **One engagement per flow bundle has now been run.** See
  `orchestration/2026-10-16/FLOW-D5-SIM-ENGAGEMENT-20261016.md`. Both flow arms loaded, engaged, planned and
executed accepted actions in the vendor simulator, and both fell in 3-4 s under a starved planner
on the CPU provider. The diffusion control accepted no plan at all. **Those runs support no policy
comparison, no ranking and no stability claim.**
- No robot, no aarch64 package, no cross-build, no GPU measurement, no TF32 measurement.
- One flow oracle fixture and one grid; `steps = 6` is frozen per bundle and is not re-measured
  here.
- The DDIM path is unchanged by inspection and by the suites, but the integration suite is red on
  this host for the pre-existing reasons above.
- The local host GPU was unavailable during this work (`nvidia-smi` fails, the shared `x2-humble`
  container cannot start: `unresolvable CDI devices nvidia.com/gpu=all`). All work used a private
  CPU-only container `x2-flow-d5-20261016`.

## Next actions, with the authority each needs

1. ~~Commit decision~~ — **closed**: seven commits on `fxy/flow/d5-euler-lane`, starting at
   `26cac35`; not pushed.
2. ~~Engagement in simulation~~ — **closed, with a negative result**: see
   `orchestration/2026-10-16/FLOW-D5-SIM-ENGAGEMENT-20261016.md`. A comparison still needs the GPU.
3. ~~Bundle installation into a policy store~~ — **closed**: all three bundles are installed in the
   worktree store `config/rl_model/` (Git-ignored) and were exercised by the engagements.
4. **Hardware path** — not authorized and not ready: the aarch64 release, the GPU runtime
   packaging and an observe-only trial are separate work.
