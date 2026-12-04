# Phase 2 — apply the guidance in both samplers and carry the spec to them

Date: 2026-10-23
Branch: `fxy/test/flow-runner`, HEAD `800871e` (phase 1 changes in the working tree)
Scope: plan `docs/plan/PLAN-d5-velocity-guidance.md`, phase 2 of 4. No console, no config
parsing, no `a+9`.

## Result

Phase 2 is complete. Both samplers apply one frozen guidance update between the denoiser call
and their own unchanged jump. The worker validates the spec and passes it to the sampler. The
owner runtime builds `goal_ch` from the latched engagement frame and clears the overlay with the
engagement. The build and the gate pass, and the two baseline test failures are unchanged.

## Files changed

Modified:

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_numerics.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_numerics.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_runtime.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_planner_worker.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_numerics_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_guidance_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_tests_main.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_harness.h`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_planner_fixture.cc`

Report: this file.

No CMake change. No new source file.

## What changed

1. `diffusion_numerics.h`
   - `SamplerConditions` carries `VelocityGuidanceSpec velocity_guidance`. Inactive by default,
     so every existing caller keeps the unguided path.
2. `diffusion_numerics.cc`
   - `RunDdimSampler`: between the denoiser call and the jump, when
     `conditions.velocity_guidance.active`, it re-applies the clean mask to `x0_hat` and calls
     `ApplyVelocityGuidanceUpdate` with `DdimGuidanceSigmaSquared(schedule.alpha_bar, source)`.
   - `RunEulerFlowSampler`: the same seam with
     `FlowGuidanceSigmaSquared(source, grid.max_level)`.
   - The jump arithmetic, the level validation, the diagnostics, the per-update clean restore
     and the `strength = 0` path are untouched. `strength = 0` writes no token, and the mask
     re-application is provably output-neutral (every jump is elementwise and the post-jump mask
     restores the same entries), so the unguided output stays bit-identical.
3. `diffusion_planner_worker.cc`
   - New local `ValidateVelocityGuidance`: the spec is active on exactly the velocity mode,
     cost values are finite with a positive std, the strength is non-negative and finite, and
     the rows lie inside the generated rows. `ValidateRequest` calls it before the mask rule;
     every existing refusal is unchanged and an unsupported mode is still refused.
   - `RunPlannerRequest` copies `request.velocity_guidance` into `SamplerConditions`.
4. `diffusion_runtime.h`
   - New `VelocityGuidanceDirection` (FORWARD, BACKWARD, LEFT, RIGHT).
   - `DiffusionRuntimeConfig` gains `velocity_guidance_speed_mps` (0.5),
     `velocity_guidance_strength` (0.0), `velocity_guidance_first_row` (9) and
     `velocity_guidance_last_row` (40).
   - New owner seam: `BeginVelocityGuidance`, `SetVelocityGuidanceDirection`,
     `EndVelocityGuidance`, `velocity_guidance_active`.
5. `diffusion_runtime.cc`
   - `CurrentGuidanceMode` is three-valued: velocity, else keyframe, else unguided.
   - `WriteVelocityGuidance` (called by `BuildRequest`) latches `velocity_yaw0 = rebase.yaw` on
     the first request that carries a goal, then fills
     `goal_ch = R_z(rebase.yaw)^T (g_w - rebase.linear_velocity)` with
     `g_w = speed * R_z(velocity_yaw0) * d0`, and `mean`/`std` from
     `packer->Statistics()` channels 9 and 10.
   - `ClearGuidanceSession` clears the mode flag, the direction, the latch and the in-flight
     spec. Close, standby, reset, policy switch, shutdown and both begin calls use it.
   - `BeginGuidance` refuses while a velocity engagement is installed; `BeginVelocityGuidance`
     refuses while a keyframe engagement is installed, for an unknown direction, for tuning
     outside the plan bounds, and outside LOADING/BOOTSTRAPPING.
   - The dispatched spec is retained and copied onto `AcceptedPlan::velocity_guidance`.
     `ValidateAcceptedPlan` still compares `accepted.guidance_mode` with `CurrentGuidanceMode`.
6. Test doubles
   - `tests/diffusion_runtime_harness.h` and `tests/diffusion_planner_fixture.cc` implement
     `HybridStatePacker::Statistics()`, which the runtime now calls.
7. Tests
   - `diffusion_numerics_tests.cc`, section 5f: `strength = 0` with an active spec is
     bit-identical to the unguided run for DDIM and for flow; the mean planar speed of rows
     9..40 rises strictly with strength 0, 0.5, 1.0, 2.0 on a frozen window for both families;
     rows 0..8 and every latent column stay bit-identical at every strength; a non-zero strength
     demonstrably changes the guided channel.
   - `diffusion_runtime_guidance_tests.cc`, `VelocityGuidanceEngagement` (registered in
     `diffusion_runtime_tests_main.cc` and declared in the harness): tuning refusals, unknown
     direction, install-only-before-warmup, mutual exclusion in both directions, the three-valued
     mode, the first-request latch, the exact `goal_ch` at yaw 0 and at yaw 90 degrees,
     retargeting without moving the latch, clearing on end, and a new engagement latching a new
     frame.

## Decisions taken

1. **One seam per sampler, no wrapper.** Each sampler calls the phase-1 frozen
   `ApplyVelocityGuidanceUpdate` directly, guarded by `spec.active`. Both families therefore use
   the same helper, and no new public function was needed. A single shared wrapper that takes
   `SamplerConditions` cannot live in the pure guidance unit (it must not include
   `diffusion_numerics.h`, which needs ONNX Runtime headers), and a wrapper in
   `diffusion_numerics.cc` would cost lines the file's allowlist entry does not allow.
2. **Clip norm is the frozen constant.** The samplers pass
   `kVelocityGuidanceGradientClipNorm` (1.0). The v4 payload block does not carry
   `gradient_clip_norm` and the runtime config does not define it yet, so a configured clip needs
   a wire or worker-argument change. This is a handoff item, not a silent choice.
3. **Engagement tuning lives in `DiffusionRuntimeConfig`.** Speed, strength and rows are owner
   runtime settings with the plan defaults. Phase 4 fills them from the config file; the parser
   and the `enabled` gate are not touched here.
4. **The engagement must be installed before warmup.** `BeginVelocityGuidance` requires
   LOADING/BOOTSTRAPPING, exactly like `BeginGuidance`, so the mode owns the first planner
   request and the frame latch starts from the first request, not from a later one.
5. **Two overlays are mutually exclusive.** The mode of one request is exactly one of three.
   Both begin calls refuse the other mode, so `CurrentGuidanceMode` can never be ambiguous.
6. **The accepted plan carries the spec.** The in-flight spec is copied onto the plan so evidence
   can name the cost a plan was denoised under. The acceptance check itself still compares the
   mode only, as the deliverable requires.
7. **Line budget held.** `diffusion_numerics.cc` is at exactly its recorded 1222 lines;
   `HybridStatePacker::Pack` is at exactly its recorded 126 lines. Behaviour-neutral comment
   compression paid for the new sampler lines. No allowlist entry was edited, and no recorded
   length was raised.
8. **`BuildRequest` did not grow into a new problem.** The goal fill is a helper
   (`WriteVelocityGuidance`, 42 lines); `BuildRequest` gained one call line (measured 175 -> 176).
   That function was already a baseline FAIL with a recorded 171, so the FAIL set is unchanged.

## Commands and results

Build:

```
./build_controller.sh sim
```

Result: exit 0. Only the pre-existing unused `SameCleanMask` warning appears when
`diffusion_numerics.cc` is compiled. No new warning.

Host tests:

```
./build_controller.sh sim --test
```

Result: `hardware logic tests: all passed`; `policy family host tests: all passed`.

ctest subset, inside the container:

```
./x2-dev.sh run 'source /opt/ros/humble/setup.bash >/dev/null 2>&1; source ~/ws/install/setup.bash >/dev/null 2>&1; cd ~/ws/build/x2_rl_deploy_controller && ctest -I 1,29 --output-on-failure'
```

Result: 27 of 29 pass (`93% tests passed`). The same two baseline failures only:
`#26 diffusion_preload_measurement` (bundle directory absent) and `#27 structure_check`
(pre-existing allowlist mismatches).

Targeted tests:

```
ctest -R "^(diffusion_numerics_tests|diffusion_runtime_tests|diffusion_velocity_guidance_tests)$"
```

Result: 3 of 3 pass.

- `#21 diffusion_numerics_tests`: `PASS diffusion_numerics_tests failures=0 skipped=2`, with
  `velocity guidance: ddim_mean_speed=0.0172514 flow_mean_speed=0.000883884` at strength 2.0.
- `#23 diffusion_runtime_tests`: `diffusion runtime tests: all passed`.
- `#30 diffusion_velocity_guidance_tests`: phase-1 suite, unchanged, still passes.

Structure check:

```
python3 tools/check_structure.py --root .
```

Result: `structure check: FAIL (files=4 functions=28 allowlisted=22)`, 10 FAIL lines. That is the
measured baseline set exactly, including the same file set; no new FAIL line and no changed
allowlist entry. `diffusion_numerics.cc` and `HybridStatePacker::Pack` are ALLOW at their recorded
sizes.

## Baseline comparison

- New test failures versus the baseline: none. The two failing tests are the baseline failures.
- New structure violations: none. The FAIL set is unchanged. Measured sizes of two already-failing
  items grew (`diffusion_runtime.cc` 2826 -> 3042 and `BuildRequest` 175 -> 176); their allowlist
  entries were already unsatisfiable at the baseline and were not edited either way.
- `a+7`, `a+8`, the unguided path and the DDIM/flow jump arithmetic are unchanged. The
  `strength = 0` test proves the sampler output is bit-identical.

## What the next phase must know

1. `gradient_clip_norm` is not configurable yet. The sampler uses
   `kVelocityGuidanceGradientClipNorm` (1.0). To make it a tuning knob, either add the value to
   the request payload (a version bump) or pass it to the worker on its command line. Do not
   silently reinterpret a config key that never reaches the sampler.
2. Phase 4 fills `DiffusionRuntimeConfig::velocity_guidance_speed_mps`, `..._strength`,
   `..._first_row` and `..._last_row` from the config file, and adds the `enabled` gate plus the
   `a+9` console path. The owner seam is `BeginVelocityGuidance` /
   `SetVelocityGuidanceDirection` / `EndVelocityGuidance`.
3. `VelocityGuidanceDirection` is 0..3: FORWARD, BACKWARD, LEFT, RIGHT. The `w`/`s`/`a`/`d`
   mapping belongs to phase 4.
4. The engagement must be installed in LOADING/BOOTSTRAPPING, before warmup, exactly like the
   keyframe engagement. Installing it after the preparation request is refused.
5. The samplers trust `SamplerConditions.velocity_guidance` (guarded by `active`); the mode/spec
   pairing is enforced by the protocol codec and the worker. An in-process caller that sends an
   inactive spec on the velocity mode samples unguided instead of failing. No production path can
   do that.
6. `diffusion_numerics.cc` must stay at exactly 1222 lines and `HybridStatePacker::Pack` at
   exactly 126 lines. The allowlist entries require the exact measured size. Adding sampler code
   means moving code out or compressing comments, not editing the entries.
7. Phase 3 must not use the simulator to validate the guidance magnitude before checking the
   plan-level planar velocity. The update is reconstruction guidance, not input-VJP, so a D4a
   strength does not transfer.

## Limitations

- No simulator or hardware engagement was run. The effect is measured on a synthetic frozen
  window and a synthetic denoiser only.
- The runtime test uses the fake executor, so a runtime-built velocity request was not carried
  over the v4 wire in a test. Phase 1 tested the v4 encode/decode of a velocity spec directly.
- The mean planar speed effect is small at the plan's DDIM last-level sigma squared
  (0.0173 m/s at strength 2.0 against a 0.5 m/s goal on the frozen window). This is expected for
  reconstruction guidance and is a tuning question for the simulator lane.
- The accepted-plan mode check is unchanged, but `EndGuidance`/`EndVelocityGuidance` bump the
  scheduler generation, so a stale completion is dropped as a generation mismatch before the
  mode check can fire. The check remains as the second authority.
