# Phase 3 — operator surface

Date: 2026-10-23
Branch: `fxy/test/flow-runner`, HEAD `800871e`
Scope: plan `docs/plan/PLAN-d5-velocity-guidance.md`, phase 3 of 4. The console key, the config
block, the manifest fields and the help text are implemented. The sampler and owner runtime
arithmetic is not changed.

## Result

Phase 3 is complete. The build exits 0. The host test suites pass. `ctest -I 1,29` is 27/29 with
only the two baseline failures. The sim harness config still passes `--check-config`.

One scope boundary is important. `a+9` arms the modal console and records the request. It does
**not** queue a lane preparation yet. The owner-thread installation of the velocity engagement
(`DiffusionControllerLane` seam and `DiffusionRuntimeConfig::velocity_guidance_*`) is phase 4.
See "What the next phase must know".

## Files changed

Modified:

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_config.h`
- `x2_controller/x2_rl_deploy_controller/src/hardware_config.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/runtime_policy_logic.h`
- `x2_controller/x2_rl_deploy_controller/src/runtime_policy_logic.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_types.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_runtime.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_velocity_guidance.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_runtime.h`
- `x2_controller/x2_rl_deploy_controller/src/hardware_diffusion_host.cc`
- `x2_controller/x2_rl_deploy_controller/src/hardware_console.cc`
- `x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc`
- `x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_harness.yaml`
- `x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion_gpu.yaml`
- `x2_controller/x2_rl_deploy_controller/tests/hardware_logic_core_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/hardware_logic_config_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/hardware_logic_fixtures.h`

No new file is added in this phase. No CMake change is needed in this phase; the CMake change
in the working tree belongs to phase 1.

## What changed

### 1. Console key `a+9` (`hardware_diffusion_host.cc`)

- New `HardwareRuntime::RequestVelocityGuidance()`.
- Refusal order:
  1. no D5 bundle selected;
  2. `diffusion.velocity_guidance.enabled` is not true;
  3. observe-only;
  4. safety latched (the detail appends `safety_.reason()`);
  5. the D5 lane is already engaged (diffusion or flow active policy);
  6. a D5 lifecycle request is already queued.
- The mode is reference-free. No reference clip and no a+8 selection are required.
- On admission the method resets the direction to forward, arms the console, refreshes the
  manifest and records exactly one `velocity_guidance_prepared` evidence event with the speed,
  the strength and the row range.
- New `SetVelocityGuidanceDirection()` and `CloseVelocityGuidanceConsole()`. Both are no-ops
  unless the console is armed.
- `InvalidateDiffusionCommands()` closes the console, so every stop, policy switch, reset and
  latch closes it. `RequestManagerOwnership()` closes it when the new owner is not a plan family,
  so `2` (JOINT_DEFAULT) and `a+3` close it too.

### 2. Modal guard (`hardware_console.cc`)

- One guard directly after the existing `menu_open_` guard. `RouteVelocityGuidanceConsoleKey()`
  is the one decision point.
- While armed, `w`/`a`/`s`/`d` (either case) set the direction and return early. They never reach
  the arm modifier or the help/status switch. `a` therefore cannot open the arm window and `s`
  cannot print status.
- `0`, `1` and `2` return `NORMAL`. The stop and JOINT_DEFAULT paths stay outside the guard and
  always work.
- `a+9` is added to the arm-modified key chain, next to `a+7` and `a+8`.
- `PrintHelp()` names the mode, the config gate and the consequence: while armed, `a+3`..`a+8`
  and `s` are unavailable; `0`/`1` stop and `2` JOINT_DEFAULT still work.
- `PrintStatus()` appends `velocity_guidance=armed direction=<name> strength=<value>`.

### 3. Config (`hardware_config.{h,cc}` and two YAML files)

- New `HardwareConfig::VelocityGuidance` with `enabled`, `speed_mps`, `strength`,
  `gradient_clip_norm`, `first_row`, `last_row`.
- The YAML block is top-level `diffusion.velocity_guidance`. This matches the plan's snippet and
  works for both the sim harness config (which declares no D5 lane block) and the D5 example.
- New anonymous-namespace helper `ParseVelocityGuidance()`. It checks every key strictly and
  enforces the plan ranges:
  - `speed_mps` in `[0, 3]`;
  - `strength` in `[0, 5]`;
  - `gradient_clip_norm` in `(0, 100]`;
  - `first_row` and `last_row` in `[kCurrentRow + 1, kWindowRows - 1]` = `[9, 40]`;
  - `last_row >= first_row`.
- `LoadHardwareConfigBase` gains one call line and loses one blank line. Its measured size stays
  exactly 962 lines, the same value as the baseline.
- `x2_sim_harness.yaml` and `x2_sim_diffusion_gpu.yaml` both declare the block with
  `enabled: true`, `speed_mps: 0.5`, `strength: 0.0`, `gradient_clip_norm: 1.0`,
  `first_row: 9`, `last_row: 40`. The comments state that `strength` is not an mjlab D4a value.

### 4. Manifest (`hardware_runtime.cc`)

New `PublishVelocityGuidanceManifest()` writes:

| Field | Value in this phase |
|---|---|
| `diffusion_guidance_mode` | `none` (no bundle), `unguided`, or `velocity_guidance` (armed) |
| `velocity_direction` | `forward` / `backward` / `left` / `right` |
| `velocity_goal_world_xy` | `speed * d0` with an identity rotation |
| `velocity_yaw0` | `not latched` |
| `velocity_strength` | the configured value |
| `velocity_grad_norm_last` | `not measured` |
| `velocity_grad_norm_max` | `not measured` |

The manifest is published at runtime construction and on every a+9, direction and close change.
The owner runtime owns the latched frame and the plan trace owns the gradient norms. Phase 4 must
replace `not latched` / `not measured` when those seams report.

### 5. Shared direction type

- `VelocityGuidanceDirection` moved from `diffusion_runtime.h` to `diffusion_types.h`. The
  ROS-free console and policy-logic seams need the enum without the owner/runtime header. No
  behaviour changes; every consumer already includes `diffusion_types.h` through
  `diffusion_runtime.h`.
- New inline `VelocityGuidanceDirectionUnitVector()` in `diffusion_velocity_guidance.h`. The
  owner runtime, the console and the manifest use one direction spelling. The local copy in
  `diffusion_runtime.cc` is removed.

### 6. Tests

- `hardware_logic_core_tests.cc`: new `TestVelocityGuidanceConsole()`.
  - The refusal order and every verdict text.
  - `w`/`a`/`s`/`d` and their uppercase forms set the four directions and are consumed.
  - `0`/`1`/`2`/`h`/`?` return `NORMAL`, so they still reach the stop/reset/help switch.
  - The four direction names.
- `hardware_logic_config_tests.cc`: new block in `TestHardwareConfig()`.
  - Absent block gives the disabled default and the plan default values.
  - A full valid block parses every key.
  - Eleven invalid cases are refused and the error names the failing key: speed high/low,
    strength high, clip at 0 and above 100, `first_row` 8, `last_row` 41, reversed rows, a
    misspelt key, a non-map block and an unknown top-level field.

## Commands and results

Build:

```
./build_controller.sh sim
```

Result: exit 0. No warning from a changed file. The only warnings are the two pre-existing
ones (`SameCleanMask` unused and the `policy_catalog.cc` unused lambda parameter).

Host tests:

```
./build_controller.sh sim --test
```

Result: exit 0.

- `x2_hardware_logic_tests`: all passed, including the new console and config cases.
- `x2_policy_family_host_tests`: all passed.

ctest subset, inside the container:

```
./x2-dev.sh run 'source /opt/ros/humble/setup.bash >/dev/null 2>&1; source ~/ws/install/setup.bash >/dev/null 2>&1; cd ~/ws/build/x2_rl_deploy_controller && ctest -I 1,29 --output-on-failure'
```

Result: 27/29 passed, 93%.

Only the two baseline failures remain:

1. `diffusion_preload_measurement` (the `config/rl_model/tennis-d5-cpu` asset is absent).
2. `structure_check` (the same 10 baseline FAIL lines).

Config check, exact command:

```
./x2-dev.sh run 'source /opt/ros/humble/setup.bash && source ~/ws/install/setup.bash && ~/ws/install/x2_rl_deploy_controller/lib/x2_rl_deploy_controller/x2_rl_deploy_controller --check-config /work/x2_docker/x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_harness.yaml'
```

Result: exit 0.

```
config check: PASS
command readiness: allowed
launch mode simulation: eligible
```

The same command on `x2_sim_diffusion_gpu.yaml` also returns exit 0 and `config check: PASS`.

A deliberate `speed_mps: 9.5` in the shipped harness file made the same command exit 1 with:

```
error: diffusion.velocity_guidance.speed_mps must be in [0, 3] m/s (got 9.500000)
```

The file was restored and the check passed again. This proves the parser is on the real config
path, not only in the unit test.

Structure gate:

```
python3 tools/check_structure.py --root .
```

Result: FAIL, the measured baseline set, unchanged:

- 10 FAIL lines: the two over-size files and the eight over-size functions.
- `allowlisted=22`, `files=4`, `functions=28` — identical to the baseline.
- `LoadHardwareConfigBase` measured 962, exactly its task baseline value.
- `ConstructRuntime` measured 416, exactly its allowlist value.
- `diffusion_numerics.cc` and `HybridStatePacker::Pack` are untouched.

Two measured sizes changed, and both were already failing entries:

- `hardware_runtime.cc`: 1471 -> 1512 lines (the new manifest helper and the handover close).
- `diffusion_runtime.cc`: 3042 -> 3017 lines (the direction helper moved to the shared header).

No allowlist entry was edited.

Mutation checks (temporary edits, reverted):

- Mapping `a` to RIGHT instead of LEFT and disabling the `enabled` refusal made the host suite
  print 4 failures, including both new config-gate checks. The tests are not vacuous.
- The reverted tree builds and passes again.

## Decisions taken

1. **The YAML block is top-level `diffusion.velocity_guidance`.** The plan's snippet uses this
   name. A block under `sim.diffusion` would force the sim harness config to declare a snapshot
   it does not have. The operator surface is independent of the measured-state source.
2. **`enabled` defaults to false in the struct.** A config without the block refuses a+9. Both
   shipped configs set `true`.
3. **The config gate is checked before observe-only.** If the mode is not enabled, an observe-only
   launch would still refuse it after a restart. The earlier refusal names the real blocker.
4. **The direction enum lives in `diffusion_types.h`.** The console and policy logic are ROS-free
   and must not include the owner runtime header for one enum.
5. **The owner-thread installation is phase 4.** This phase owns the operator surface. `a+9`
   admits, arms and records; it does not queue `PREPARE_BOOTSTRAP`, because that would start an
   unguided plan and silently ignore the velocity mode.
6. **The console is closed by the existing invalidation seam.** `InvalidateDiffusionCommands()`
   already runs on every stop, switch, reset and latch, so one call there covers all of them.

## New failures versus the baseline

None. The failing set is exactly the two baseline tests. The structure FAIL line set is identical.

## What the next phase must know

1. **`a+9` does not start an engagement yet.** `RequestVelocityGuidance()` arms the console and
   records evidence only. Phase 4 must queue a velocity preparation and install the engagement
   through `DiffusionOwnerRuntime::BeginVelocityGuidance` before the first planner request. A
   `DiffusionControllerLane` seam is needed, because `BeginBootstrap` alone would run unguided.
2. **The manifest dynamic fields are placeholders.** `velocity_yaw0` reads `not latched`;
   `velocity_grad_norm_last` and `velocity_grad_norm_max` read `not measured`. Phase 4 must
   publish the owner's latched frame and the plan-trace norms.
3. **`gradient_clip_norm` is parsed but not on the wire.** The sampler still uses the frozen
   `1.0`. Phase 4 must decide the transport (payload version bump or worker argument) before a
   config value can change the update.
4. **`DiffusionRuntimeConfig::velocity_guidance_speed_mps`, `..._strength`, `..._first_row` and
   `..._last_row` are still at their defaults.** Phase 4 must copy them from
   `HardwareConfig::VelocityGuidance` through `DiffusionLaneConfig` in `Start()`.
5. **The a+9 direction retarget does not reach the lane.** `SetVelocityGuidanceDirection()` only
   stores the host-side direction. Phase 4 must forward it to
   `DiffusionOwnerRuntime::SetVelocityGuidanceDirection` once the engagement is active.
6. **The modal console hides `a+3`..`a+8` and `s` by design.** The help text states this. Phase 4
   must not add an exception without changing the plan's keyboard-precedence decision.
7. **Do not use the simulator to tune `strength` from a D4a value.** This path is reconstruction
   guidance, not input-VJP. First check the plan-level planar velocity over rows 9..40 at
   `strength = 0`, then raise it.
8. **`ConstructRuntime` is exactly at its allowlist size (416).** Any new startup line must be
   paid for by removing another line or by moving the work into a helper.
