# Phase 8 — parent review fixes

Status: applied by the supervisor after the second review returned CHANGES REQUIRED.
All changes are uncommitted.

## Fixes

| Finding | Fix | File |
|---|---|---|
| F1 evidence did not reach the manifest | The owner tick publishes when the refreshed evidence changed (new plan, or the frame just latched) instead of only on a direction change. The close no longer clears the cache, so the values survive to `Finalize`. A new `a+9` starts a fresh record. | `hardware_diffusion_host.cc`, `hardware_runtime.h` |
| F2 owner-runtime access raced the prepare thread | The direction forward and the evidence refresh return early while `diffusion_warm_pending_` is set. The armed direction waits in its atomic and is forwarded on the first tick after the handover. | `hardware_diffusion_host.cc` |
| F3 `a+8` was reachable but always refused | The `a+8` commit clears the velocity selection before installing the keyframe one. | `hardware_diffusion_host.cc` |
| F4 a refused preparation left the modal console armed | The service-time refusal path closes the console and drops an installed velocity selection. `0`/`1`/`2` are unaffected. | `hardware_diffusion_host.cc` |
| F5 the discarded warmup plan was counted | `RecordVelocityGuidancePlan` ignores plans accepted before `has_warmup_end`, so a discarded rehearsal cannot set the count or the maximum applied norm. | `diffusion_runtime.cc` |
| F6 the new suite sat outside the recorded gate | The plan now records `ctest -I 1,30` and names suite 30. | `docs/plan/PLAN-d5-velocity-guidance.md` |

## Test adjusted with F5

`VelocityGuidanceTuningReachesTheFirstRequest` asserted `plans == 1` after the warmup
rehearsal. That assertion encoded the defect. It now expects `plans == 0` with both norms at
zero after the rehearsal, and `plans == 1` with a non-zero applied norm after the first
post-warmup plan. The latched frame and the world goal are still asserted after the rehearsal,
because the engagement's first request sets them, not the plan.

## Gate

| Command | Result |
|---|---|
| `./build_controller.sh sim` | exit 0 |
| `./build_controller.sh sim --test` | exit 0, both host suites pass |
| `ctest -I 1,30` | 28/30, only the two baseline failures |
| `structure_check` | the same 10 FAIL lines as HEAD, no allowlist edit |

The two baseline failures stay: `diffusion_preload_measurement` (the `tennis-d5-cpu` bundle is
absent) and `structure_check` (recorded lengths already exceeded at HEAD).

## Still not verified

- No simulator engagement. No plan has carried `VELOCITY_GUIDANCE` outside the test harness.
- No single executed test carries a YAML value through the lane into a sampler output. The
  links are covered by separate tests and by `runtime_wiring_tests` source-text assertions.
- F5 is a behaviour change in evidence only. It was not reviewed by a third party.
- Structure debt grew: `diffusion_runtime.cc` 3079 against a recorded 2736, `hardware_runtime.cc`
  1480 against 1429. Both entries already failed at HEAD. No new FAIL line.
