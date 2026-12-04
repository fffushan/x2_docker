# Phase 7 — closing the review test gaps

Date: 2026-10-23
Branch: `fxy/test/flow-runner`, HEAD `800871e` (phases 1-6 and this phase are uncommitted)
Scope: plan `docs/plan/PLAN-d5-velocity-guidance.md`. This phase closes the four test gaps of the
phase-6 review. No commit, stage or amend.

## Result

All four requested gaps are closed. One real defect was found and fixed: the planner worker's
local `ValidateVelocityGuidance` did not check `gradient_clip_norm` and had drifted from the wire
codec. The two copies are now one shared function, so the worker and the codec cannot disagree.
No reachable behaviour changed, because the decoder already refused a bad clip before the worker
saw it; an in-process request to the worker now refuses it as well.

The build exits 0. The host suites pass. `ctest -I 1,29` is 27/29 with only the two baseline
failures. `structure_check` keeps the same 10 FAIL lines as the phase-4 baseline; the only output
difference is the line number of two allowlisted functions in files this phase shortened above
them. No recorded function length changed.

## 1. Protocol refusal tests for the spec block

`tests/diffusion_runtime_codec_tests.cc`, new case `VelocityGuidanceSpecRefusals()` (called from
`tests/diffusion_runtime_tests_main.cc`):

- Encode-time guards, each with the exact error text:
  - inactive spec on a velocity request;
  - active spec on an unguided request and on a keyframe request;
  - cost section: `goal_ch` NaN and +inf, `mean` -inf, `std` 0, negative and NaN;
  - strength negative, NaN and +inf;
  - gradient clip 0, negative, NaN and +inf;
  - row range: `first_row = kCurrentRow`, `last_row = kWindowRows`, and `first_row > last_row`.
- Decode-time guards, mutated on a valid payload at the computed 44-byte spec block offset:
  - negative strength, zero clip, zero std and `first_row = kCurrentRow` are refused by the same
    rule at decode;
  - active flag 0 gives the inactive-spec refusal and flag 2 gives
    `velocity guidance active flag is not a 0/1 value`;
  - truncation inside the cost section gives the truncated-cost message; truncation one field
    before the active flag gives the truncated-spec message.
- The valid request still round-trips, so the refusals are caused by the mutation.

The shared structural rule was also moved out of the two anonymous namespaces; it is tested
directly in `tests/diffusion_velocity_guidance_tests.cc`, new case `OverlayValidationRefusals()`:
presence on each of the three modes, the six cost refusals, strength, clip, the three row-range
refusals, and acceptance of both inclusive row boundaries. The codec tests then prove the wire
layer calls the same function.

## 2. Test-double parity for the clean-mask rule

The defect: `tests/diffusion_planner_fixture.cc` special-cased only `UNGUIDED_CONTINUATION`, so the
fixture worker accepted a fixed future state row on a `VELOCITY_GUIDANCE` request while production
refuses it. The fix mirrors `src/diffusion_numerics.cc` exactly:

- the unguided/velocity branch and its two exact messages are the same conditional;
- the history-fill message is now the production text, so the double no longer differs there;
- the unused frozen mask that the double built but never read was removed.

Parity is now driven by one list, new file `tests/diffusion_clean_mask_cases.h`:

- eight cases: frozen velocity, frozen unguided, first and last generated state row fixed under
  velocity, first generated state row fixed under unguided (all refused), the same row fixed under
  keyframe (accepted), a generated future latent fixed, and the current state row cleared;
- each case carries the mode, the mask and the exact expected error text;
- `tests/diffusion_numerics_tests.cc`, new case `VelocityRequestMaskRules()`, applies the list to
  production `ValidateRequestCleanMask`;
- `tests/diffusion_runtime_guidance_tests.cc`, new case
  `VelocityCleanMaskParityThroughSpawnedWorker()`, sends the same list to the real spawned fixture
  worker, one request per case, and asserts the same acceptance and the same error text. The worker
  case proves the fixture's copy refuses the velocity row; the numerics case proves production
  does. The same table means one case cannot silently diverge.
- The non-0/1 byte and the unsupported mode stay in the numerics suite: the codec refuses both
  before a worker can receive them, so they cannot be parity cases.

The shared structural rule also closed the worker drift described in the Result.

## 3. `gradient_clip_norm` bound

`tests/diffusion_numerics_tests.cc`, new case `VelocityGuidanceGradientClipBound()`, at the sampler
level for both DDIM and Euler x0, on the frozen zero-output denoiser:

- the free norm is measured with the same unit the samplers call; it is about 2.83;
- two different clips above the free norm (`2 * norm` and `4 * norm + 10`) produce **bit-identical**
  plans, so an above-norm configured clip leaves the update unchanged;
- a clip below the free norm (`0.4 * norm`) binds: for all 64 guided entries the plan difference
  from the unguided plan equals the free difference scaled by `clip / norm` within 1e-4;
- the bound run differs from the free run at the first guided row, so the case is not vacuous.

The existing pure-unit case `ClipBindsAndPreservesDirection` still covers the same two directions
on one update. The sampler case proves the configured value reaches the step.

## 4. Direction change keeps the latched frame

`tests/diffusion_runtime_guidance_tests.cc`, new case
`VelocityGuidanceDirectionChangeKeepsTheLatchedFrame()`:

- the episode latches `yaw0 = 0` at warmup; the evidence reports it;
- the robot turns to 0.75 rad, then RIGHT is selected mid-engagement; the next request uses the
  RIGHT direction in the **latched** frame, so its `goal_ch` equals
  `ExpectedChannelGoal(0.0, 0.75, 1.0, 0.0, right)`;
- the evidence `yaw0` is still 0, the world goal is `(0, -0.5)`, not the goal in the current pose;
- a second change to BACKWARD gives world goal `(-0.5, 0)` with `yaw0` still 0.

## Files changed in this phase

- `include/x2_rl_deploy_controller/diffusion_velocity_guidance.h`
- `src/diffusion_velocity_guidance.cc`
- `src/diffusion_protocol.cc`
- `src/diffusion_planner_worker.cc`
- `tests/diffusion_clean_mask_cases.h` (new)
- `tests/diffusion_planner_fixture.cc`
- `tests/diffusion_runtime_codec_tests.cc`
- `tests/diffusion_runtime_guidance_tests.cc`
- `tests/diffusion_runtime_harness.h`
- `tests/diffusion_runtime_tests_main.cc`
- `tests/diffusion_numerics_tests.cc`
- `tests/diffusion_velocity_guidance_tests.cc`

No CMake, config, console, host or lane file changed. Nothing is staged.

## Commands and results

```
./build_controller.sh sim
```
Result: exit 0. No error.

```
./build_controller.sh sim --test
```
Result: exit 0. `hardware logic tests: all passed`; `policy family host tests: all passed`.

```
./x2-dev.sh run '... ctest -I 1,29 --output-on-failure'
```
Result: `93% tests passed, 2 tests failed out of 29` (27/29). The failures are the two baseline
ones, `#26 diffusion_preload_measurement` and `#27 structure_check`. No other test failed.

```
./x2-dev.sh run '... ctest -R diffusion_velocity_guidance_tests --output-on-failure'
```
Result: `1/1` pass. This suite is CTest number 30, outside the `-I 1,29` range of the gate, so it
was run explicitly. `diffusion velocity guidance tests: all passed (16536 checks)`.

```
python3 tools/check_structure.py --root .
```
Result: `FAIL (files=4 functions=27 allowlisted=21)` with exactly the same 10 FAIL lines as the
phase-4 baseline. The full diff against the pre-phase run is only:

```
-ALLOW function src/diffusion_planner_worker.cc:670 RunDiffusionPlannerWorkerMain 200 > 120
-ALLOW function src/diffusion_protocol.cc:454 DecodePlannerRequestPayload 123 > 120
+ALLOW function src/diffusion_planner_worker.cc:638 RunDiffusionPlannerWorkerMain 200 > 120
+ALLOW function src/diffusion_protocol.cc:411 DecodePlannerRequestPayload 123 > 120
```

The line numbers moved because the two functions above them shrank; both files stay under the
1200-line file limit and no measured function length rose. No new FAIL line.

## Mutation checks (temporary edits, all reverted)

1. Fixture double back to the unguided-only branch. `diffusion runtime tests` failed the two
   velocity fixed-row parity cases (`success` 1 vs expected 0, and the error text). This is the
   exact original defect, now caught.
2. Removed the gradient-clip guard from the shared spec rule. The codec case failed at four encode
   refusals and one decode refusal; the unit case failed at the three clip points.
3. Made `SetVelocityGuidanceDirection` clear `has_velocity_yaw0`. The new direction case failed at
   both `goal_ch` checks, `yaw0`, and both world-goal checks; the existing engagement retarget case
   also failed.
4. Made the clip scale always 1.0. The new bound case failed for both samplers at all 64 scaling
   checks, and the existing ladder failed.

## Decisions taken

1. The worker's local spec rule was merged into one shared
   `ValidateVelocityGuidanceSpec` in the pure guidance unit. The codec and the worker call it, so
   the rule and its messages cannot drift. This adds the missing clip check to the worker. The
   change is defensive only: the decoder already refuses a bad clip, so no payload that crossed
   the wire changes result.
2. Parity uses one shared case list rather than two hand-copied tests. The list holds only masks
   the wire codec admits; the codec-refused inputs stay in the numerics suite.
3. The pure guidance suite is CTest 30 and is outside the gate range. It was run explicitly and
   passes. The gate counts are unchanged.

## What remains, and is not proven here

- No D5 bundle in this checkout, so no lane start, no worker round trip with a real model, and no
  hardware runtime run. As in phase 6, the lane and host glue is proven by text and the owner
  contract by behaviour.
- No simulator or hardware run. The direction change, the clip bound and the parity cases are
  software tests only.
- The worker's spec rule cannot be reached a second time from the wire, because the decoder applies
  the same shared rule first. The unit case tests the rule directly; the worker call is a
  one-line delegation to it.
