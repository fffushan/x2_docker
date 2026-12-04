# Phase 4 — remaining test cases and the full gate

Date: 2026-10-23
Branch: `fxy/test/flow-runner`, HEAD `800871e` (phase 1-3 changes in the working tree)
Scope: plan `docs/plan/PLAN-d5-velocity-guidance.md`, phase 4 of 4. This phase completes the
spec's test table and proves the full gate. It does not wire the a+9 lane seam.

## Result

Phase 4 is complete. All requested test cases exist and pass. The full gate is unchanged against
the baseline: `ctest -I 1,29` is 27/29, and the only failures are the two pre-existing ones.
`strength = 0` stays bit-identical to the unguided sampler. `structure_check` has the same 10 FAIL
lines before and after this phase. A file diff of the two structure reports is empty.

## Files changed

Test files:

- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_codec_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_guidance_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_numerics_tests.cc`

Test wiring:

- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_harness.h`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_tests_main.cc`

Source corrective edit:

- `x2_controller/x2_rl_deploy_controller/src/diffusion_numerics.cc`

Report:

- `orchestration/2026-10-23/velocity-guidance/PHASE-4.md`

No new file. No CMake change. No allowlist change.

## Tests added

### 1. `diffusion_runtime_codec_tests.cc` — `VelocityGuidanceRequestCodec()`

- Version 4 round trip. The test reads the first little-endian `u32` and checks it is exactly 4.
  It decodes a velocity request and checks every spec field: `active`, both `goal_ch`, both
  `mean`, both `std`, `strength`, `first_row` and `last_row`.
- Version 3 is refused. The test patches the version word of a valid payload to 3 and checks the
  exact error text `planner request payload version is not supported`.
- A spec on an unguided request is refused at encode time, with the exact text
  `a non-velocity planner request must not carry a velocity guidance spec`.
- The same contradiction on the wire is refused at decode time. The test patches the guidance
  mode word of a valid velocity payload to `UNGUIDED_CONTINUATION` and checks the same text. The
  mode offset is derived from the documented layout: 4 version bytes, seven 8-byte fields, two
  task-identity flags and six length-prefixed identity strings.

### 2. `diffusion_runtime_guidance_tests.cc` — three cases

- `VelocityGuidanceAdmissionRefusals()`:
  - an uninitialized runtime refuses `BeginVelocityGuidance` with `not initialized`;
  - an engagement installed after warmup is refused with `before warmup`;
  - the refused call leaves `velocity_guidance_active()` false.
- `GuidanceModeTransitions()`:
  - no engagement: the preparation request is `UNGUIDED_CONTINUATION` and carries no spec;
  - keyframe engagement: the request is `KEYFRAME_INPAINTING`; after `EndGuidance` the next
    request is `UNGUIDED_CONTINUATION`;
  - velocity engagement: the request is `VELOCITY_GUIDANCE` with an active spec; after
    `EndVelocityGuidance` the next request is `UNGUIDED_CONTINUATION` with an inactive spec.
- `VelocityGuidanceRejectsAPlanFromThePreviousEngagement()`:
  - a velocity request is in flight, then the engagement ends;
  - the old completion is polled back but is not accepted;
  - the next tick submits an unguided request and returns `WAITING_FOR_PLAN`, never an action
    from the previous engagement.

The direct `ValidateAcceptedPlan` mode comparison cannot be observed from the public API. Every
engaged begin/end call invalidates the scheduler generation first, so a stale completion fails the
generation check before the mode check can run. The phase-2 report records this order. The new
test proves the observable contract: a plan from the previous engagement never becomes an action.
The source comment states that the mode check remains the second authority.

### 3. `diffusion_numerics_tests.cc` — `VelocityGuidedSamplers()` extended

- The live synthetic denoiser now also runs at `strength = 2.0` with an active velocity spec.
  Rows 0..8 and every latent column are bit-identical to the unguided run, for DDIM and for flow.
  The first guided state row differs from the unguided run, so the clean-row checks are not
  vacuous.
- A new maximum-strength block runs both samplers at `strength = 5.0`, the configuration upper
  bound. Every one of the 41 x 167 token values is finite in both families. Rows 0..8 and every
  latent column stay bit-identical to the unguided run. The guided channel still moves.

## Source corrective edit

`ValidateRequestCleanMask` in `src/diffusion_numerics.cc` used the combined refusal text
`the unguided or velocity request clean mask must be the frozen clean mask`. That changed the
existing unguided refusal message. The hard rule says the unguided path must not change. The
function now emits:

- the exact baseline text for `UNGUIDED_CONTINUATION`:
  `the unguided request clean mask must be the frozen clean mask`;
- a velocity-specific text for `VELOCITY_GUIDANCE`:
  `the velocity guidance request clean mask must be the frozen clean mask`.

The comment above the history-fill gate was compressed by two lines to pay for the new branch.
`src/diffusion_numerics.cc` stays at exactly 1222 lines. `HybridStatePacker::Pack` stays at
exactly 126 lines. No recorded length was raised.

## Commands and results

Build:

```
./build_controller.sh sim
```

Result: exit 0. The only warning is the pre-existing unused `SameCleanMask` warning.

Host tests:

```
./build_controller.sh sim --test
```

Result: exit 0. `hardware logic tests: all passed`; `policy family host tests: all passed`.

ctest subset, inside the container:

```
./x2-dev.sh run 'source /opt/ros/humble/setup.bash >/dev/null 2>&1; source ~/ws/install/setup.bash >/dev/null 2>&1; cd ~/ws/build/x2_rl_deploy_controller && ctest -I 1,29 --output-on-failure'
```

Result: `93% tests passed, 2 tests failed out of 29` (27/29).

Failed tests:

1. `#26 diffusion_preload_measurement`. Message:
   `measurement blocked: bundle directory is not available:
   ".../config/rl_model/tennis-d5-cpu"`.
2. `#27 structure_check`.

This is the same failing set as the baseline measured at HEAD `800871e` and the same set measured
at the start of this phase, before any phase-4 edit.

Structure gate, from the package directory:

```
python3 tools/check_structure.py --root .
```

Result: exit 1, `structure check: FAIL (files=4 functions=28 allowlisted=22)`, 10 FAIL lines.
`diff -u` between the report before this phase and the report after this phase is empty.

The 10 FAIL lines, which are all pre-existing at HEAD:

- file `src/diffusion_runtime.cc` 3017 > 1200 (recorded 2736);
- file `src/hardware_runtime.cc` 1512 > 1200 (recorded 1429);
- function `Consume` 141 > 120 (not allowlisted);
- function `BuildRequest` 176 > 120 (recorded 171);
- function `DiffusionOwnerRuntime::Step` 322 > 120 (recorded 308);
- function `HardwareRuntime::AdoptDiffusionPolicy` 194 > 120 (recorded 171);
- function `HardwareRuntime::ConfigurePolicyManager` 291 > 120 (recorded 280);
- function `LoadHardwareConfigBase` 962 > 120 (recorded 921);
- function `HardwareRuntime::InferenceLoop` 243 > 120 (recorded 218);
- function `LoadedPolicyJson` 208 > 120 (recorded 207).

The five functions that the task names as already over their recorded length
(`AdoptDiffusionPolicy` 194, `ConfigurePolicyManager` 291, `LoadHardwareConfigBase` 962,
`InferenceLoop` 243, `LoadedPolicyJson` 208) have exactly the same measured sizes before and after
this phase. The other five FAIL lines (two files, `Consume`, `BuildRequest`, `Step`) are also
pre-existing at HEAD and unchanged by this phase.

Recorded lengths that changed, compared to HEAD `800871e`:

- `BuildRequest` 175 -> 176. This change belongs to phase 2, not phase 4.
- `src/diffusion_runtime.cc` 2826 -> 3017 lines. This change belongs to phases 1-3.
- `src/hardware_runtime.cc` 1471 -> 1512 lines. This change belongs to phase 3.

Phase 4 changed no recorded function length and no file size. `src/diffusion_numerics.cc` is
1222 lines at HEAD and 1222 lines after phase 4.

## Mutation checks (temporary edits, all reverted)

1. Removed the non-velocity spec refusal from `ValidateVelocityGuidanceSpec`. The runtime suite
   reported 4 failures, all at the new codec checks (encode and decode of the mismatched mode,
   each with its exact message). Reverted.
2. Mapped `CurrentGuidanceMode()` for an active velocity engagement to `UNGUIDED_CONTINUATION`.
   The runtime suite failed, including the new mode-transition checks and the new stale-plan
   checks. Reverted.
3. Injected a NaN at `strength == 5.0` in `ApplyVelocityGuidanceUpdate`. The numerics suite
   failed at `ddim_nonfinite == 0` and `flow_nonfinite == 0`. This proves the maximum-strength
   block runs. Reverted.

Each mutation was applied to a temporary copy and restored. The reverted tree builds and passes.

## Sanity check of the whole diff

- Frozen DDIM jump arithmetic: extracted from HEAD and from the working tree and compared as a
  text block. Identical.
- Frozen flow step arithmetic: the same block comparison. Identical.
- `a+7` and `a+8` paths: `git diff -U0` for `hardware_console.cc`,
  `hardware_diffusion_host.cc` and `runtime_policy_logic.cc` has no removed line in those paths.
  The changes are additions only. The single pair of removed lines in `hardware_console.cc` is
  the status format string and its argument list, which now also print the a+9 note.
- Existing refusal messages: a scan of every removed `Fail(error, ...)` line found exactly one
  changed message, the clean-mask text. It is restored to the exact baseline text for the
  unguided mode. The protocol mode-domain check widened from `KEYFRAME_INPAINTING` to
  `VELOCITY_GUIDANCE`; no existing refusal text changed there.
- `strength = 0` bit identity: the phase-2 test still checks all 6,847 tokens of both families
  against the unguided run and reports 0 mismatches.

## Decisions taken

1. **One new codec case, wired through the existing seam.** The cases live in a new
   `VelocityGuidanceRequestCodec()` in the existing codec translation unit. The suite already
   declares every case in `diffusion_runtime_harness.h` and calls it from
   `diffusion_runtime_tests_main.cc`, so the new function follows that seam.
2. **The stale-plan test asserts the observable refusal.** The generation check is the first
   authority and the mode check is the second. The test name describes what an operator can
   observe: the old plan is refused.
3. **Maximum strength is 5.0.** That is the upper bound the parser enforces. The test checks
   finiteness over the whole window, not only the guided channels.
4. **The clean-row case runs twice.** Once on the frozen zero denoiser at every strength that the
   existing loop uses, and once at maximum strength; and once on the live synthetic denoiser at
   strength 2.0, where the guided and unguided runs genuinely differ.
5. **The unguided refusal text is restored verbatim.** A new velocity-specific text does not
   change the unguided path. The comment compression keeps the file at its recorded 1222 lines.

## New failures versus the baseline

None.

- Test state changes: none. All tests that passed before phase 4 still pass. The new checks are
  inside `diffusion_numerics_tests` (#21) and `diffusion_runtime_tests` (#23); both pass.
- Structure FAIL line changes: none. The report is byte-identical before and after.
- Recorded function length growth in phase 4: none.

## What the next phase must know

1. **a+9 still does not install a lane engagement.** `HardwareRuntime::RequestVelocityGuidance`
   arms the modal console, records evidence and refreshes the manifest. It does not queue a
   velocity preparation, and it does not call `DiffusionOwnerRuntime::BeginVelocityGuidance`.
   That seam exists and its admission, refusal, mode and stale-plan behavior are now tested. The
   hardware host must call it from the owner thread inside LOADING/BOOTSTRAPPING, through a
   `DiffusionControllerLane` seam, before the first planner request.
2. **The runtime tuning is not transported.** `DiffusionRuntimeConfig::velocity_guidance_speed_mps`,
   `..._strength`, `..._first_row` and `..._last_row` are still at their defaults at the lane.
   `gradient_clip_norm` does not reach the sampler; the sampler uses the frozen 1.0 constant.
   The manifest still prints `velocity_yaw0 = not latched` and both gradient norms as
   `not measured`.
3. **No simulator or hardware run was made.** The evidence is unit-level and host-level only.
4. **`ValidateRequestCleanMask` must keep the exact unguided text.** If a later change needs one
   shared message, add a separate branch; do not change the unguided path.
5. **`diffusion_numerics.cc` is at exactly 1222 lines and `HybridStatePacker::Pack` at exactly
   126.** Any later sampler change must pay for its own lines.
