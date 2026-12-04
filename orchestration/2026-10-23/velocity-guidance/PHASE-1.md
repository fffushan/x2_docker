# Phase 1 — contract, protocol and the pure guidance unit

Date: 2026-10-23
Branch: `fxy/test/flow-runner`, HEAD `800871e`
Scope: plan `docs/plan/PLAN-d5-velocity-guidance.md`, phase 1 of 4. The samplers are not changed.

## Result

Phase 1 is complete. The build and every gate pass. The two baseline test failures are unchanged.

## Files changed

Modified:

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_types.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_protocol.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_numerics.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_protocol.cc`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_numerics.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_numerics_tests.cc`
- `x2_controller/x2_rl_deploy_controller/CMakeLists.txt`

New:

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_velocity_guidance.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_velocity_guidance.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_velocity_guidance_tests.cc`

## What changed

1. `diffusion_types.h`
   - `DiffusionTaskMode::VELOCITY_GUIDANCE = 2`.
   - `IsSupportedGuidanceMode` accepts the new mode.
   - New `VelocityGuidanceSpec`: `goal_ch[2]`, `mean[2]`, `std[2]`, `strength`, `first_row`,
     `last_row`, `active`.
   - `PlannerRequest` and `AcceptedPlan` carry the spec.
2. `diffusion_protocol.h/.cc`
   - `kPayloadVersion` is `4`.
   - One fixed 40-byte spec block is appended and read directly after `guidance_mode`.
   - Encode and decode refuse a spec on a non-velocity request, and refuse a velocity request
     with an inactive, non-finite, non-positive-std or out-of-range-row spec.
   - The version check stays exact (`!=`).
3. `diffusion_numerics.h/.cc`
   - `ValidateRequestCleanMask` accepts `VELOCITY_GUIDANCE` with the frozen measured mask.
   - New `HybridStatePacker::Statistics()` returns the stored `StateLatentStats`.
4. New `diffusion_velocity_guidance.h/.cc`
   - `ComputeVelocityGuidanceGradient`: closed-form `std[c]^2 * (u - u_goal)`.
   - `ApplyVelocityGuidanceUpdate`: clean-mask sparse update, L2 clip, then
     `x0 -= strength * sigma_squared * clipped_gradient`.
   - `DdimGuidanceSigmaSquared` = `1 - alpha_bar[source]`.
   - `FlowGuidanceSigmaSquared` = `(level / max_level)^2`.
   - `strength == 0` and `sigma_squared == 0` return before any write.
5. `tests/diffusion_velocity_guidance_tests.cc` registered as `x2_diffusion_velocity_guidance_tests`.
   - Closed-form gradient equals central differences on a synthetic window.
   - Zero gradient when the token velocity equals the goal.
   - Sparsity, z channel, latent columns, rows outside the range and clean entries stay zero.
   - The L2 clip binds above the bound and preserves direction.
   - `sigma_squared` is monotone and exactly zero at level 0.
   - Refusal boundaries for inactive specs, bad rows and bad update inputs.

## Decisions taken

1. **Spec wire position.** The spec block sits after `guidance_mode`, before `clean_tokens`. The
   sampler block and the two horizon fields keep their relative offsets. This preserves the
   existing codec offset test and keeps the flow payload size delta at one level per step.
2. **Protocol validation is structural.** The protocol checks the active flag, finite cost values,
   positive std, non-negative finite strength and rows `9..40`. Tuning bounds (`strength <= 5`,
   clip range) stay in the controller config.
3. **Gradient representation.** The gradient is a full `TokenWindow` with exact zeros outside
   the 64 guided entries. The samplers already index token windows, so this keeps the update
   readable and makes the sparsity contract explicit.
4. **Exact goal match.** The normalized goal is computed in float as
   `(goal - mean) / std`. A token built with the same expression gives an exactly zero gradient.
5. **Clip norm.** `kVelocityGuidanceGradientClipNorm = 1.0f` is the default. The update takes
   the clip as a parameter, so the config value can be passed later without an API change.
6. **Uninitialized packer.** `Statistics()` returns a static invalid object, not a null
   dereference.
7. **Build wiring.** `diffusion_velocity_guidance.cc` is in `X2_D5_NUMERICS_SOURCES` now, so the
   controller and worker compile it before phase 2 wires it into the samplers.
8. **Test registration order.** The new test is registered last. It is ctest number 30, so
   `ctest -I 1,29` still covers exactly the baseline test set.
9. **Size gate held exactly.** `diffusion_numerics.cc` stays at its recorded 1222 lines.
   `DecodePlannerRequestPayload` stays at its recorded 123 lines. No allowlist entry was edited.
   A redundant file-header comment in `diffusion_numerics.cc` was compressed to pay for the new
   accessor and the mask branch.

## Commands and results

Build:

```
./build_controller.sh sim
```

Result: exit 0. `x2_rl_deploy_controller` finished. The only warnings are the pre-existing
unused `SameCleanMask` warning.

Host tests:

```
./build_controller.sh sim --test
```

Result: exit 0. `hardware logic tests: all passed`. `policy family host tests: all passed`.

ctest subset, inside the container:

```
./x2-dev.sh run 'source /opt/ros/humble/setup.bash >/dev/null 2>&1; source ~/ws/install/setup.bash >/dev/null 2>&1; cd ~/ws/build/x2_rl_deploy_controller && ctest -I 1,29 --output-on-failure'
```

Result: 27 of 29 pass. The same two baseline failures:
`#26 diffusion_preload_measurement` (bundle directory absent) and
`#27 structure_check` (pre-existing allowlist mismatches).

New test:

```
./x2-dev.sh run '... cd ~/ws/build/x2_rl_deploy_controller && ctest -R "^diffusion_velocity_guidance_tests$" --output-on-failure'
```

Result: test #30 passed. Direct binary output: `all passed (16484 checks)`.

Numerics test (includes the new `Statistics()` assertions):

```
ctest -R "^diffusion_numerics_tests$" --output-on-failure
```

Result: test #21 passed.

Supplementary protocol check (temporary program outside the repository, not committed):

- Version 4 unguided and velocity round trip.
- Version 3 payload refused.
- Inactive velocity spec and active non-velocity spec refused.
- Row 8, row 41, zero std and `active = 2` refused.
- Result: all passed.

## Baseline comparison

The measured baseline at HEAD `800871e` has 10 FAIL lines in `structure_check`, not five. The
new code reproduces the same 10 FAIL lines and the same `allowlisted=22` count. It adds no
structure violation.

No new test failure. No test was disabled or skipped.

## What the next phase must know

1. `SamplerConditions` does not carry the spec yet. Phase 2 must add it and call
   `ComputeVelocityGuidanceGradient` / `ApplyVelocityGuidanceUpdate` between `x0_hat` and the
   jump.
2. The update needs the source level's `sigma_squared`. Use `DdimGuidanceSigmaSquared` and
   `FlowGuidanceSigmaSquared` from the new unit. Do not re-derive either expression in a sampler.
3. Pass the configured `gradient_clip_norm` explicitly. The default constant is only the plan
   value.
4. `PlannerRequest` and `AcceptedPlan` already carry the spec. Phase 3 must fill it in
   `BuildRequest`, copy it to the plan, clear it at close, and compare it on acceptance.
5. Wire version 4 is a hard break. The owner and the worker must be built together.
6. The new test is not in `ctest -I 1,29`. Run it by name or by its full number.
7. Do not grow `diffusion_numerics.cc` or `DecodePlannerRequestPayload` without moving code out.
   Their allowlist entries require the exact measured size.

## Limitations

- No sampler path calls the new unit yet. A `VELOCITY_GUIDANCE` request is accepted by the
  protocol and the mask rule, but it samples exactly like the unguided mode until phase 2.
- No hardware or simulator engagement was run.
- The new unit was not measured against a real D5 checkpoint. The gradient contract is verified
  on synthetic windows only.
