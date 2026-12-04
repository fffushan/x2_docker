# Brief: D5 flow-matching (x0 Euler) sampling lane — implementation stages

Owner: parent agent. Workers: `worker` on `ds-oc/deepseek-flash:high`, **serial, one writer at a
time**. This file is the single source of truth for every stage. It is also the review checklist.

**Stage status, 2026-10-16 (+08): S1-S9 complete.** Software acceptance passed; the record is
`orchestration/2026-10-16/FLOW-D5-LANE-IMPLEMENTATION-20261016.md`. Nothing is committed or pushed, no
simulator engagement and no robot run was started. Two approved deviations from the stage lists
below are recorded here: S1 also created
`include/x2_rl_deploy_controller/diffusion_flow_grid.h` (supervisor-approved scope extension,
2026-10-16), and S9 added the real-asset integration coverage for review findings 3 and 4 in
`tests/diffusion_integration_tests.cc`.

Plan of record: `docs/plan/PLAN-d5-flow-matching-sampler.md` (read it first; it holds the
evidence table for what already fits and why).

## 1. Objective

Let the existing D5 simulation lane sample the trained x0 flow-matching checkpoints. The history,
clean mask, statistics, bootstrap VAE, decoder, scheduler, payload framing and evidence stay as
they are. Only the update rule is new: a bounded Euler x0 loop replaces the frozen 20-jump DDIM
loop.

Authority: software only. **No simulator run, no ROS node, no controller launch, no robot
command, no bundle installation into a policy store, no commit, no push, no branch change.**
Leave every change in the working tree for the parent to accept.

## 2. Frozen decisions

| # | Decision |
|---|---|
| D1 | The descriptor accepts `family: "flow_tracking"` in `schema_version: 2`. Schema 1 stays `diffusion_tracking` with `schedule`. A family/schema/sampler contradiction is refused. |
| D2 | The Euler step count is frozen **per bundle** in the descriptor (`sampler.steps`). There is no runtime or config override. |
| D3 | **Deferred, do not implement:** verifying the ONNX custom metadata at load. The declared asset digest remains the binding, and `sampler.method` remains the stated intent. |

## 3. Environment (identical for every stage)

Repository (worktree, the only place to edit):
`/home/agiuser/projects/worktrees/x2_docker/flow-d5-20261016`
branch `fxy/flow/d5-euler-lane`, base `2cb74d4`. Inside the container the same tree is
`/work/worktrees/x2_docker/flow-d5-20261016`.

Private container (CPU only; the host GPU is currently unavailable, `nvidia-smi` fails):
`x2-flow-d5-20261016`, image `x2-humble-gpu:20261010`. Start it if it is stopped:
`docker start x2-flow-d5-20261016`.

Build (incremental; private bases, never the shared `build/` or `install/`):

```bash
docker exec --user dev --workdir /work x2-flow-d5-20261016 bash -lc '
  set -uo pipefail
  set +u; . /opt/ros/humble/setup.bash; set -u
  export AMENT_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:${AMENT_PREFIX_PATH:-}
  export CMAKE_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:/usr/local:${CMAKE_PREFIX_PATH:-}
  cd /work/worktrees/x2_docker/flow-d5-20261016/x2_controller
  colcon build --build-base /tmp/flow-d5-build --install-base /tmp/flow-d5-install \
    --packages-select x2_rl_deploy_controller --cmake-args -DBUILD_TESTING=ON 2>&1 | tail -6
  echo "COLCON_RC=${PIPESTATUS[0]}"'
```

Focused suites (binary directory `B=/tmp/flow-d5-build/x2_rl_deploy_controller`):

```bash
docker exec --user dev --workdir /work x2-flow-d5-20261016 bash -lc '
  B=/tmp/flow-d5-build/x2_rl_deploy_controller
  $B/x2_diffusion_numerics_tests
  $B/x2_diffusion_bundle_tests /tmp/flow-d5-fixture /tmp/flow-d5-scratch
  $B/x2_diffusion_runtime_tests $B/x2_diffusion_planner_fixture
  $B/x2_diffusion_runner_tests
  $B/x2_diffusion_guidance_tests
  $B/x2_hardware_logic_tests
  $B/x2_policy_manager_tests'
```

Bundle fixture, regenerate after it is lost or after `make_bundle_fixture.py` changes:

```bash
docker exec --user dev --workdir /work/worktrees/x2_docker/flow-d5-20261016/x2_controller/x2_rl_deploy_controller \
  x2-flow-d5-20261016 bash -lc 'rm -rf /tmp/flow-d5-fixture /tmp/flow-d5-scratch; mkdir -p /tmp/flow-d5-scratch; \
  python3 tools/diffusion_d5/make_bundle_fixture.py /tmp/flow-d5-fixture'
```

Python tooling tests (host paths inside the container):

```bash
docker exec --user dev --workdir /work/worktrees/x2_docker/flow-d5-20261016/x2_controller/x2_rl_deploy_controller \
  x2-flow-d5-20261016 bash -lc 'for t in test_bundle_tools test_fixture_schema test_guidance_reference; do \
  echo "== $t"; python3 tools/diffusion_d5/tests/$t.py /tmp/flow-d5-scratch; done'
```

## 4. Baseline at `2cb74d4` (measured by the parent; a change here is a regression)

| Suite | Baseline result |
|---|---|
| colcon build | `COLCON_RC=0`, 54.6 s cold, stderr only warnings |
| `x2_diffusion_numerics_tests` | `PASS ... failures=0 skipped=2` |
| `x2_diffusion_bundle_tests` (fixture) | `all passed (217 checks)` |
| `x2_diffusion_runtime_tests` (fixture arg) | `diffusion runtime tests: all passed` |
| `x2_diffusion_runner_tests` | rc=0 |
| `x2_diffusion_guidance_tests` | `all passed (3845 checks)` |
| `x2_hardware_logic_tests` | `hardware logic tests: all passed` |
| `x2_policy_manager_tests` | `policy manager tests: all passed` |
| `x2_loader_contract_tests` | **rc=2, PRE-EXISTING failure** (documented in `orchestration/2026-10-10/CONTAINER-BUILD.md`). Never report it as a regression |
| `test_bundle_tools.py` | `all passed (919 checks)` |
| `test_fixture_schema.py` | `all passed (125 checks)` |
| `test_guidance_reference.py` | `all passed (44 checks)` |

## 5. Global rules

1. Edit **only** the files listed for your stage. If a stage genuinely needs another file, stop
   and report instead of widening the scope.
2. Never run `git commit`, `git push`, `git checkout`, `git restore`, `git stash`, or
   `git clean`. Never touch the primary checkout `/home/agiuser/projects/x2_docker`.
3. Keep the tree building after every stage. Do not leave a half-finished rename.
4. Preserve the diffusion (schema 1, DDIM) behaviour exactly: same numbers, same error text,
   same JSON keys. The flow path must be additive.
5. Fail closed. A malformed descriptor, grid, request or sampler must be refused with a clear
   message and no partial result. Never substitute or guess a value.
6. No new third-party dependency. C++17, existing helpers only.
7. Match the surrounding style: the frozen-contract commentary style of
   `diffusion_numerics.h`, the strict validation style of `diffusion_bundle.cc`, the fail-closed
   `Fail(error, "...")` pattern.
8. Run the focused suites for your stage. Report exact command output lines, not paraphrases.
9. Report at the end: files changed (`git diff --stat`), scratch files, build result, every
   suite result, what you did not verify, and `git status --short`. Then stop.

## 6. Numeric requirements (parity with mjlab — these are not stylistic)

The mjlab reference is `src/mjlab/tasks/tracking/flow_matching/sampler.py`, functions
`FlowGrid.uniform`, `euler_x0_update`, `_step_ids`, `sample_trajectory`.

1. Grid: `levels[i] = round_half_to_even(max_level * (steps - i) / steps)` for `i` in `0..steps`,
   computed in **double** (integer division would be wrong), rounded with
   `std::nearbyint` (default `FE_TONEAREST`, that is half-to-even).
   `1000/16 = 62.5` must give **62**; `std::lround` gives 63 and is wrong. Six steps over
   `max_level = 1000` must give `[1000, 833, 667, 500, 333, 167, 0]`.
2. Level order: strictly descending, distinct, first equals `max_level`, last equals 0.
3. The ratio and the update, in **float32 and in this order**:
   `ratio = (destination / scale) / (source / scale)`, then
   `stepped = ratio * sample + (1.0f - ratio) * x0_hat`, with `scale = (float) max_level`.
   Two separate divisions by the same scale — **not** `destination / source`.
4. Do **not** special-case `destination == 0`. The general formula returns `x0_hat` exactly,
   because the ratio is exactly zero. The DDIM special case at `src/diffusion_numerics.cc:871`
   stays DDIM-only.
5. Step ids: `state = clean_state ? 0 : source`, `latent = clean_latent ? 0 : source`, one
   `[row][state, latent]` pair per window row. Identical to the DDIM rule and to mjlab.
6. Clean entries are restored from `conditions.clean_tokens` after the initial mask application
   and after **every** update, exactly as DDIM does.
7. The denoiser is never called at source level 0. Reject `source <= 0` and
   `destination >= source`.
8. Use `ValidateRequestCleanMask(..., /*allow_unknown_history=*/true)`, the same call the DDIM
   sampler makes.

## 7. Stages

### S1 — numerics: the flow grid and the Euler sampler (task T1)

Files: `include/x2_rl_deploy_controller/diffusion_flow_grid.h`,
`include/x2_rl_deploy_controller/diffusion_numerics.h`, `src/diffusion_numerics.cc`,
`tests/diffusion_numerics_tests.cc`.

**Supervisor-approved scope extension, 2026-10-16.**  This list originally named only
`diffusion_numerics.{h,cc}` and `tests/diffusion_numerics_tests.cc`.  The sampler selector and the
flow grid were split into the new header
`include/x2_rl_deploy_controller/diffusion_flow_grid.h`.  Reason: the closure loader
(`diffusion_bundle.{h,cc}`) and the shared value types (`diffusion_types.h`) must stay
ONNX-Runtime-free, so they cannot include `diffusion_numerics.h`, which declares the
ONNX-Runtime model wrappers (`DenoiserModel`, `MakeOrtDenoiserFactory`).  The bundle and runtime
test targets also do not link `diffusion_numerics.cc`, so `FlowGrid` and `BuildFlowGrid` are
header-inline.  The new header is inert: pure integer/double arithmetic with standard headers
only, no project header and no ONNX Runtime type.

Deliverables:

- `enum class SamplerMethod { DDIM, EULER_X0 };` plus `const char* SamplerMethodName(SamplerMethod)`.
- `inline constexpr int kMaxFlowUpdates = 64;` (bounds the descriptor, the request payload and the
  diagnostics arrays).
- `struct FlowGrid { int max_level; int steps; std::array<int, kMaxFlowUpdates + 1> levels{}; bool valid; };`
- `bool BuildFlowGrid(int max_level, int steps, FlowGrid* grid, std::string* error);` — build and
  validate per section 6. Refuse `steps < 1`, `steps > kMaxFlowUpdates`, `max_level < steps`,
  `max_level < 1`, `max_level > kScheduleLevels - 1`.
- `struct FlowDiagnostics { SamplerMethod method; int denoiser_calls; int updates;
  std::array<int, kMaxFlowUpdates> source_ids_seen{}; int final_level; };`
- `bool RunEulerFlowSampler(const DenoiserCall& denoiser, const FlowGrid& grid,
  const SamplerConditions& conditions, const TokenWindow& initial_noise, TokenWindow* tokens_out,
  FlowDiagnostics* diagnostics, std::string* error);`
- **Do not change `DdimDiagnostics`, `DiffusionSchedule`, `BuildFrozenSchedule` or
  `RunDdimSampler`**, except that nothing in them may break.

Tests to add in `tests/diffusion_numerics_tests.cc` (follow the existing style; the file uses a
small `CHECK` macro):

1. `BuildFlowGrid` for steps 1, 2, 3, 5, 6, 8, 10, 16, 20, 64 at `max_level = 1000`: assert
   `levels[0] == 1000`, `levels[steps] == 0`, strictly descending, distinct, and the exact
   expected grid for steps 6 and 16 (half-to-even: 62, not 63).
2. Refusals: steps 0, 65, `max_level < steps`, `max_level = 0`, `max_level = 1001`, null output.
3. Sampler call accounting: `denoiser_calls == steps`, `updates == steps`,
   `source_ids_seen[i] == levels[i]`, `final_level == 0`.
4. Step-id rule: a recording denoiser captures the ids; clean state rows 0..8 send `0` on the
   state block, clean latent rows 0..7 send `0` on the latent block, and generated rows send the
   source level.
5. Clean rows are bit-identical to `conditions.clean_tokens` after every step, including the last.
6. The denoiser is never called with source level 0 (assert over every recorded call).
7. Fail-closed: empty denoiser, invalid grid, non-finite clean tokens, non-finite initial noise,
   a denoiser that returns false, a denoiser that returns non-finite tokens, an invalid clean mask
   for the request mode.
8. A fully clean mask leaves every row clean and the sampler still walks the grid (document the
   observed behaviour; mjlab returns early only when **no** slice is unknown — reproduce the D5
   equivalent or explain in the report why not).
9. The float32 update order is pinned by one numeric assertion computed by hand or by an inline
   double reference, so a later "simplification" to `destination / source` fails the test.

Acceptance: build `COLCON_RC=0`; `x2_diffusion_numerics_tests` reports `failures=0 skipped=2`;
every other suite in section 4 still matches its baseline line.

### S2 — descriptor and closure (task T3)

Files: `include/x2_rl_deploy_controller/diffusion_bundle.h`, `src/diffusion_bundle.cc`,
`tests/diffusion_bundle_tests.cc`.

Depends on S1 (`FlowGrid`, `SamplerMethod`).

Deliverables:

- `DiffusionBundleContract` gains `SamplerMethod sampler_method{SamplerMethod::DDIM};` and
  `FlowGrid flow_grid{};`.
- Accepted families: `diffusion_tracking` (schema 1) and `flow_tracking` (schema 2). The exact
  pairing rule, all fail-closed:
  - schema 1 ⇒ `family` must be `diffusion_tracking`, `schedule` **required**, `sampler` refused;
  - schema 2 ⇒ `family` must be `flow_tracking`, `sampler` **required**, `schedule` refused;
  - any other `schema_version` value is refused as today.
- Root key set: the existing keys plus the optional `sampler`.
- `ParseSampler(node, where, contract, error)` with strict keys
  `{method, max_level, steps, levels}`: `method == "euler_x0"`, `max_level` in `[1, 1000]`,
  `steps` in `[1, kMaxFlowUpdates]`, `levels` has exactly `steps + 1` integers, and the declared
  levels must **equal** the values `BuildFlowGrid(max_level, steps, ...)` derives. A mismatch is
  refused (the grid must be reproducible from the pair, not merely plausible).
- `dimensions`: schema 1 keeps `ddim_updates` (must be 20). Schema 2 requires `step_updates`
  instead, and it must equal `sampler.steps`; `ddim_updates` in schema 2 is refused.
- The DDIM path keeps `contract.sampler_method = SamplerMethod::DDIM` and an invalid `flow_grid`.
- Update the header comment block that documents the descriptor schema.

Tests to add in `tests/diffusion_bundle_tests.cc` (the suite is driven by
`make_bundle_fixture.py` fixtures and takes `<fixture_root> <scratch_dir>`; add cases in the same
style, either as new fixture cases or by writing a descriptor into the scratch directory):

1. A valid flow descriptor is accepted: `sampler_method == EULER_X0`, `flow_grid.valid`,
   `steps`, `max_level` and every level as declared.
2. Refusals, one case each: unknown `method`; `steps` 0 and 65; `max_level` 0 and 1001;
   `levels` with the wrong length; levels that are not strictly descending; a duplicate level;
   levels that do not start at `max_level`; levels that do not end at 0; a declared grid that
   differs from the derived grid by one level; schema 2 with `schedule`; schema 2 without
   `sampler`; schema 2 with `ddim_updates`; schema 2 with `family: diffusion_tracking`;
   schema 1 with `sampler`; schema 1 with `family: flow_tracking`.
3. Every existing fixture case still loads or is refused exactly as before (the suite's check
   count may only grow).

Acceptance: `x2_diffusion_bundle_tests ... all passed (N checks)` with `N >= 217`; build
`COLCON_RC=0`; the Python tool tests still match their baselines.

### S3 — request, runtime config and worker dispatch (task T2)

Files: `include/x2_rl_deploy_controller/diffusion_types.h`,
`include/x2_rl_deploy_controller/diffusion_runtime.h`, `src/diffusion_runtime.cc`,
`src/diffusion_planner_worker.cc`, `src/diffusion_controller_lane.cc`,
`tests/diffusion_runtime_tests.cc`. Add `tests/diffusion_planner_fixture.cc` only if the fixture
must carry the new fields.

Depends on S1 and S2.

Deliverables:

- `PlannerRequest` gains `SamplerMethod sampler_method{SamplerMethod::DDIM};` and
  `FlowGrid flow_grid{};`.
- Payload: after the existing `alpha_bars` block, append the sampler method as `u32`, `steps` as
  `u32`, then `steps + 1` levels as `i32`, and read them back in the same order. Add the small
  `AppendI32`/`ReadI32` helpers if `diffusion_runtime.cc` lacks them. The decode keeps its
  `AtEnd()` strictness. Owner and worker are always built together, so one layout is enough.
- `DiffusionRuntimeConfig` gains `sampler_method` and `flow_grid`.
- `DiffusionOwnerRuntime::Init`: replace the bare `AlphaBarsAreStructurallyValid(config.alpha_bars)`
  check with a sampler-aware validation. DDIM keeps the exact current rule and **the exact current
  error text**; `EULER_X0` requires a valid `flow_grid` (and that its levels agree with
  `BuildFlowGrid(max_level, steps)`); an unknown method, or a config that carries a diffusion
  schedule for a flow sampler or the reverse, is refused.
- `BuildRequest` copies the method and grid into every request.
- `RunPlannerRequest` (`src/diffusion_planner_worker.cc`, around line 530) dispatches:
  `DDIM` keeps `BuildFrozenSchedule` + `RunDdimSampler` and their current error strings;
  `EULER_X0` validates the request grid and calls `RunEulerFlowSampler`. An unknown method fails
  the request closed. The plan dump, the result fields and the emulated-delay switch are unchanged.
- `diffusion_controller_lane.cc:363`: copy `payload_->contract.sampler_method` and
  `payload_->contract.flow_grid` into the runtime config beside `alpha_bars`.

Tests to add:

1. A request encode/decode round trip for both methods, asserting the method, `steps` and every
   level survive, and that a truncated payload is refused.
2. A runtime test that a config with `sampler_method = EULER_X0`, a 6-step grid and a synthetic
   denoiser completes a plan: assert the plan is produced, the decoded action path runs, and the
   sampler accounting is `steps` denoiser calls (add the hook if the runtime test needs one).
3. Refusals: an invalid flow grid in the config; a flow method with a diffusion schedule only;
   a DDIM method with a flow grid only.

Acceptance: `x2_diffusion_runtime_tests $B/x2_diffusion_planner_fixture` reports
`diffusion runtime tests: all passed`; `x2_diffusion_runner_tests` rc=0; build `COLCON_RC=0`; the
DDIM paths' error text is unchanged (state the evidence).

### S4 — policy family, reporting and the guidance refusal (tasks T4 and T5)

Files: `include/x2_rl_deploy_controller/policy_catalog.h`, `src/policy_catalog.cc`,
`src/policy_loader.cc`, `src/diffusion_controller_lane.cc`, `src/hardware_config.cc` (only if the
refusal belongs there), `tests/diffusion_bundle_tests.cc`, and one of
`tests/hardware_logic_tests.cc` / `tests/diffusion_runtime_tests.cc` for the refusal cases.

Depends on S2 and S3.

Deliverables:

- `PolicyFamily::FLOW_TRACKING` plus `PolicyFamilyName`. Both diffusion families load into the
  **same** payload member; one lane, one closure, one graph contract.
- `--check-config` / `--list-policies` reporting: the `family` value is truthful. A flow bundle
  reports a `sampler` object (`method`, `max_level`, `steps`, `levels`, `updates`) and
  `window.step_updates`; it must **not** report a DDIM update count. A DDIM bundle keeps
  `window.ddim_updates` exactly as today, so no existing report reader changes meaning.
- Guidance refusal for flow, early and explicit, each case with its own test:
  a selected guided reference (`DiffusionControllerLane` guidance selection), `history_init:
  reference_pairs`, `history_injection`, and `current_state_from_reference`. The message must
  name the reason. `history_init: zero_fill`, `history_init: init_noise_k1000` and
  `history_init: plan_chain` stay allowed for flow and are not touched.
- Do not change the guidance implementation, the keyframe path, the chaining path or the
  reference tables. Only refuse them for a flow sampler.

Acceptance: `x2_policy_manager_tests` all passed; `x2_hardware_logic_tests` all passed;
`x2_diffusion_bundle_tests` still all passed; build `COLCON_RC=0`; each refusal has a test that
fails when the refusal is removed (state how you checked).

### S5 — tooling: bundle builder, fixtures and the flow oracle fixture (task T6)

Files: `tools/diffusion_d5/build_bundle.py`, `tools/diffusion_d5/make_bundle_fixture.py`,
`tools/diffusion_d5/fixture_schema.py`, `tools/diffusion_d5/emit_oracle_fixture.py`,
`tools/diffusion_d5/tests/test_bundle_tools.py`, `tools/diffusion_d5/tests/test_fixture_schema.py`,
`tests/diffusion_numeric_harness.cc`, `tools/diffusion_d5/README.md`.

Depends on S1 and S2 (mirror their rules exactly).

Deliverables:

1. `build_bundle.py`: emit either descriptor shape. New flags, for example
   `--sampler-method {ddim,euler_x0}`, `--flow-steps N`, `--flow-max-level M`. A flow build emits
   `family: flow_tracking`, `schema_version: 2`, the `sampler` block, `step_updates`, and no
   `schedule`. Emit the derived `levels` from the same half-to-even rule. Refuse ambiguous or
   contradictory combinations with the same rules as `diffusion_bundle.cc`. The DDIM output must
   stay byte-compatible with today's output for the same inputs (say how you verified it).
2. `make_bundle_fixture.py`: add a valid flow case and at least three flow refusal cases, so the
   C++ closure suite can accept and refuse a flow descriptor end to end.
3. A **flow oracle fixture**: extend `fixture_schema.py` (a `sampler` block, or a v2 schema) so a
   fixture can declare the grid and expected final tokens, and add the flow path to
   `emit_oracle_fixture.py` that computes the expected tokens with a Python Euler reference that
   follows section 6 exactly. `tests/diffusion_numeric_harness.cc` gains
   `--sampler euler_x0`, recomputes the window through the C++ sampler and compares it with the
   declared expected values, printing a bounded relative error like the DDIM path does.
4. Tool tests for all of the above; the harness path must be exercised by a real run whose output
   you report.

The real ONNX models for the oracle are available read-only inside the container:
the flow denoiser at `/work/mjlab/logs/diagnostics/flow-onnx-latency-20261015-a/denoiser.onnx`
(sha256 `c4736acfb6bfc314b84d6efa4ee2eef7ea8e03313d5458a153a6165c82454fcb`, metadata
`model_family=x0_linear_flow`, `sampler_method=euler_x0`, `process_max_level=1000`,
`checkpoint_step=155097`). The VAE and statistics artifacts for the DDIM oracle path are the ones
the existing script already uses. If a real flow oracle run needs host-only tooling (`uv`, torch),
do not install anything: instead produce the flow fixture with the parts available here and report
exactly which step the parent must run on the host.

Acceptance: `test_bundle_tools.py`, `test_fixture_schema.py` and `test_guidance_reference.py` all
pass with a check count that is at least the baseline; the C++ closure suite still passes; a real
harness run of the flow oracle path prints the comparison and exits 0 (or the report states
precisely why the parent must run it and what remains unverified).

### S6 — independent review (read-only)

Agent: `reviewer`, fresh context. **Read-only: no file may be created or modified, including
scratch files. Running the suites is allowed.**

Read the brief, the plan, and the whole diff (`git diff 2cb74d4` plus untracked files). Then:

1. Re-derive the Euler arithmetic from mjlab's `sampler.py` and check the C++ against section 6
   line by line: the double-precision grid expression, half-to-even rounding, the two-division
   float32 ratio, the absent `destination == 0` special case, the step-id rule, the mask restore
   points, and the level-0 refusal.
2. Check every refusal path has a test that would fail if the refusal were removed.
3. Check the DDIM path is behaviourally unchanged: the schedule, the sampler, the error strings,
   the reporting keys and the runtime checks.
4. Check the changed-file list against the stage scopes: any edit outside the allowed files is a
   finding.
5. Re-run the suites and compare each result with section 4. Report any drift.
6. Check the request payload contract for a silent truncation, a wrong width, or a missing
   bounds check, and check the descriptor for a path that could accept a grid different from the
   derived one.
7. Report findings with file and line, severity (blocker/major/minor), the exact evidence, and the
   fix you would make. Separate "verified" from "not verified" explicitly. Do not fix anything.

## 8. Parent-owned stages after the review (not delegated)

- Consolidated acceptance: rebuild from the frozen tree, run every suite and the Python tool
  tests, compare with section 4.
- T7: build the two real flow bundles (`flow36-baseline`, `flow36-dropout20`) with
  `build_bundle.py` from the real flow checkpoints, reusing the installed `vgk36-*` assets
  (statistics identity matches: `2fdd8236...`), then `--check-config` each bundle in the
  container. No install into a policy store.
- The host-side cross-check of the Python oracle against mjlab's `sample_trajectory`.
- T9: docs (`docs/plan/D5_SIM_INTERFACES.md`, `tools/diffusion_d5/README.md`, this brief's status,
  the plan status) and `research/NOW.md`.
- The commit decision goes to the operator.
