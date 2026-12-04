# Hardware D5 root-state integration: implementation handoff

Date: 2026-10-12 (+08). Repository: `/home/agiuser/projects/x2_docker`, branch `main`.
Baseline commit: `46907d2`. Writer: Integration lane only (serial primary checkout).
Revised 2026-10-12 by the acceptance-repair writer (§10): the provider sensor age, the
cancellation lifecycle and the hinge stamps were repaired, and the guided vertical frame was
resolved by supervisor authorization.  Sections 3, 4, 6, 7 and 8 below state the current code.
Scope: implementation and software evidence. No commit, push, install, package, deploy, remote
connection, robot operation, training, gain change, filter tuning or raw-UWB speed gate.

## 1. What this lane delivers

A hardware launch can now run the D5 diffusion lane on a complete measured world state.

| Piece | Where |
| --- | --- |
| Complete 135-value `WorldState` assembly | `src/hardware_world_state.cc`, `include/.../hardware_world_state.h` (new) |
| Hardware state source at the existing `ReadSnapshot` seam | `DiffusionControllerLane::ReadMeasuredState`, `DiffusionLaneConfig::hardware_state_source` and `hardware_state_reader` |
| Runtime reader and provenance | `HardwareRuntime::ReadHardwareStateSnapshot` |
| Admission for a+7 and a+8 | `HardwareRuntime::HardwareStateAdmissible`, `ServiceDiffusionStartupRequest` |
| Failure to standing | `HardwareRuntime::ServiceHardwareStateLoss`, `ClassifyHardwareStateLoss` |
| Declaration and launch-mode rules | `ClassifyDiffusionStateSource`, `DiffusionStateDeclarationRefusal`, `DiffusionLaunchModeRefusal` |
| Opt-in hardware config | `config/hardware/x2_standing_root_state.yaml` (adds `hardware.diffusion`) |

State source per field:

| `WorldState` field | Source |
| --- | --- |
| root `x`, `y` | root-state estimator topic, validated by `HardwareStateProvider` |
| root `vx`, `vy` | estimator topic |
| root yaw | estimator topic (pure-yaw quaternion, recovered with `atan2`) |
| root roll, pitch | measured pelvis IMU attitude; its own yaw is discarded |
| root relative height and vertical velocity | inertial propagation of the measured body acceleration, rotated into the world frame with the measured attitude and gravity removed |
| root angular velocity | measured pelvis IMU gyro, rotated by the composed root orientation into the world frame |
| 20 body origins, 20 world linear velocities | `x2::kinematics::ComputeTrackedBodyState` over the 31 measured hinges, by name |

The HAL topic named `torso` is the pelvis/root IMU in this runtime, not the chest. Evidence from
source: `hardware_runtime.h` `SensorBoard` comment and `CreateSubscriptions`, which state that
`/aima/hal/imu/torso/state` is the pelvis and `/aima/hal/imu/chest/state` is the physical torso
mount; `analysis/root_state_estimator/README.md` subscribes to the same `torso` topic for the
planar state. The chest/`torso_link` IMU is never read by this path.

## 2. Declaration rules (fail closed)

`ClassifyDiffusionStateSource(sim_snapshot, hardware_root_state)`:

| Declaration | Result |
| --- | --- |
| `sim.diffusion.snapshot` only | `SIMULATION` |
| `hardware.root_state` only | `HARDWARE`, and `hardware.diffusion` is then required |
| both | `CONFLICT`: refused, because the lane would have to choose silently |
| neither | `NONE`: refused by the resolver, the loader gate and the runtime |

`DiffusionLaunchModeRefusal(mode, source)` adds the launch agreement:

| Launch mode | Declaration | Result |
| --- | --- | --- |
| `--hardware` | `SIMULATION` | refused: a simulation state source never authorises hardware |
| `--simulation` | `HARDWARE` | refused: a hardware declaration never runs as simulation |
| `--hardware` | `HARDWARE` | accepted |
| `--simulation` | `SIMULATION` | accepted |

The same rules run in `ResolveNamedPolicy` (catalog), `LoadResolvedPolicy` and
`ValidateLoadedPoliciesCommandReady` (loader), `HardwareRuntime::AdoptDiffusionPolicy` (runtime
adoption) and `LaunchModeRefusal` in `main.cc` (before `rclcpp::init`). One spelling, four call
sites.

## 3. Freshness, coherence and refusal

Every `Assemble` call refuses with a named reason and leaves the output untouched on:

- a non-finite root field, or a root state with no measured sensor stamp;
- a non-finite, absent or zero-quaternion pelvis IMU sample, or one with no message stamp;
- a pelvis IMU sensor age above `hardware.root_state.max_age_ms`, measured on the node ROS clock
  against the IMU header stamp (not against the receipt time).  The provider checks the age twice:
  at accept time, and again on EVERY read, so a sample accepted at 80 ms of age stops being usable
  20 ms later even though its receipt is fresh, and `HardwareRootState::sensor_age_us` is the age of
  the read that returned it;
- an IMU stamp ahead of the node ROS clock;
- an IMU stamp further than `max_age_ms` from the estimator's newest IMU sample (coherence);
- an empty hinge set, a non-finite hinge, or a REQUIRED model hinge (the 31 the forward kinematics
  needs) whose measured message stamp is missing, ahead of the node ROS clock, or older than
  `max_age_ms`, or whose local receipt is older than `max_age_ms`.  The stamp is aged against the
  node ROS clock and the receipt against the monotonic instant of THIS read, so a hinge is never
  aged from the older root capture;
- an IMU stamp older than the last propagated step, or a step longer than 50 ms;
- any root field that forward kinematics refuses (missing or repeated model joint, degenerate
  orientation).

No value is invented: there is no zero fill, no stale value, no reference pose and no substitution
of the estimator's `position.z` (which the node publishes as a constant zero).

Relative height is an inertial propagation, not a measurement of an absolute height:

- the origin is created only by an explicit `Reset()`; the caller resets at admission and after
  every refused read;
- the world vertical acceleration is `R(attitude) * a_body - g * z`;
- one semi-implicit step per new IMU stamp: `v += a_z * dt`, then `h += v * dt`.

`WorldState.root_position.z` is therefore the height above the last reset origin. It is not an
absolute height, and no absolute height source exists on this robot.

## 4. Admission, engagement and failure behaviour

- `require_ready` gates BOTH a+7 and a+8, because both are serviced by
  `ServiceDiffusionStartupRequest`; the provider's `require_ready` check is the gate, and the
  preparation is refused with the provider's own reason.
- The admission also creates the fresh relative-height origin, so an engagement never inherits the
  propagation of a previous episode.
- a+8 keeps its existing shape: standing owns command output through the whole preparation and the
  manager commits the D5 lane only on the first accepted guided action. `hardware.diffusion`
  requires `history_init: zero_fill`, so a+7 keeps standing ownership too and the lane never drives
  the robot from the reference VAE before its first planned action.
- On a measured-state loss (`ClassifyHardwareStateLoss`):
  - D5 owns command output: cancel the queued lifecycle request and the D5 mailbox identity, stop
    the D5 dispatch (the lane returns before the owner runtime when its state read fails), and
    request the standing policy through the existing `RequestManagerOwnership("standing")` path.
  - D5 is preparing while standing owns: cancel the preparation IN FACT through
    `PolicyManager::CancelWarming("diffusion", kRequested)`.  The manager clears its warming
    successor and asks the D5 runner to leave the preparation, and the runner's cancellation epoch
    discards a `Prepare` that was still in flight, so a recovered state cannot promote a plan built
    before the loss.  A cancelled preparation needs a fresh explicit operator request.
  - The standing one-shot is consumed ONLY by an ACCEPTED request.  A refusal is reported and
    retried at a bounded rate (20 ms, one log line per second) with the attempt counters in the
    evidence, so a transient refusal cannot silently disable every later attempt.
  - Latched, or already handed over: no action.
- Stop keys and the safety latch keep their existing paths; the new service never runs while the
  safety supervisor is latched.
- No gain, filter, model, launcher or raw-UWB gate changes. Section 3.3.1 of the plan stays
  unimplemented by operator instruction: large raw UWB displacements are real motion.

## 5. Changed files (this lane)

| File | Change |
| --- | --- |
| `include/x2_rl_deploy_controller/hardware_world_state.h`, `src/hardware_world_state.cc` | New. The measured-state assembly, its config and its refusal contract |
| `include/x2_rl_deploy_controller/hardware_runtime.h`, `src/hardware_runtime.cc` | Pelvis acceleration slot, the hardware reader, admission, failure-to-standing, evidence, manifest |
| `include/x2_rl_deploy_controller/diffusion_controller_lane.h`, `src/diffusion_controller_lane.cc` | Two declared state sources, the hardware reader seam, the strictly-newer rule, the rename of the factual `PreparedLaunchSelectsDiffusion` predicate |
| `include/x2_rl_deploy_controller/hardware_state_provider.h`, `src/hardware_state_provider.cc` | §10 repair 1: the per-read sensor age (refused above the limit) and the stored `capture_mono_us` |
| `include/x2_rl_deploy_controller/policy_manager.h`, `src/policy_manager.cc` | §10 repair 3: the explicit `CancelWarming` preparation-cancellation seam |
| `include/x2_rl_deploy_controller/diffusion_runner.h`, `src/diffusion_runner.cc` | §10 repair 3: the preparation cancellation epoch (a late `Prepare` cannot revive, a new `Warm` re-arms); repair 8: request retention across a superseded in-flight preparation, the mutex-guarded standby read, and the tombstone check before validation |
| `include/x2_rl_deploy_controller/diffusion_guidance.h`, `src/diffusion_guidance.cc` | §10 repair 6: `GuidanceHeightFrame`, the `MEASURED_RELATIVE` coordinate-origin alignment, the source-to-convention mapping; the default keeps the reference-absolute behaviour |
| `include/x2_rl_deploy_controller/hardware_config.h`, `src/hardware_config.cc` | The `hardware.diffusion` lane block |
| `include/x2_rl_deploy_controller/runtime_policy_logic.h`, `src/runtime_policy_logic.cc` | The shared declaration, launch-mode and state-loss rules |
| `src/policy_loader.cc`, `src/policy_catalog.cc`, `src/main.cc` | The same measured-state rules at the resolver, the loader and the pre-ROS launch gate |
| `config/hardware/x2_standing_root_state.yaml` | The opt-in `hardware.diffusion` block |
| `CMakeLists.txt` | New `src/hardware_world_state.cc` and `src/x2_body_kinematics.cc` in the executable, the new test target, `runtime_policy_logic.cc` linked into every target that compiles `policy_catalog.cc` or `policy_loader.cc` |
| `tests/hardware_world_state_tests.cc` | New focused suite |
| `analysis/root_state_estimator/run_node_test.sh`, `analysis/root_state_estimator/README.md` | §10 repair 7: the always-present `container_rc` status record, its host-side print and its documentation |
| `analysis/tests/tooling/test_root_state_node_test.sh` | §10 repair 7: the mocked harness test (18 checks) |
| `tests/hardware_state_provider_tests.cc` | §10 repair 1: the held-sample sensor age and the stable capture instant |
| `tests/policy_manager_tests.cc` | §10 repair 3: the cancel sequence (prepare -> cancel -> no promotion -> new request -> promotion -> standing) |
| `tests/diffusion_runner_tests.cc` | §10 repair 3: the cancellation race (a gated `Prepare` and `Standby`); repair 8: three lifecycle tests (request during a blocked `Prepare`, request during a blocked `Standby`, stale-tag completion) plus a backend `prepare_calls` counter |
| `tests/diffusion_guidance_tests.cc` | §10 repair 6: the measured-relative alignment and the reference-absolute regression |
| `tests/hardware_logic_tests.cc` | Declaration, `hardware.diffusion` parsing, state-loss and handover-gate cases |
| `tests/diffusion_integration_tests.cc` | The renamed predicate and the declaration/cross-use cases |
| `docs/plan/PLAN-hardware-root-state-integration.md` | Status update |

No frozen VAE or D5 contract changed.  `diffusion_types.h`, `diffusion_bundle.*`,
`diffusion_numerics.*` (including `HybridStatePacker`) and `diffusion_runtime.*` are untouched, so no
bundle, packer or numeric-contract revision is involved.  `diffusion_guidance.*` gained an explicit
vertical convention whose default is today's behaviour; the simulation path passes the default and
is unchanged.  `x2_standing.yaml` and the simulation configs are untouched.

## 6. Software evidence (all commands exited 0)

The `x2-humble` container mounts `~/projects` at `/work`. The build is the existing
`~/ws/build/x2_rl_deploy_controller`; every target below was rebuilt after the change.

| # | Command | Result |
| --- | --- | --- |
| 1 | container: `make -j6 x2_rl_deploy_controller` | built, one pre-existing warning in `policy_catalog.cc` (`unused parameter 'key'`) |
| 2 | host: `g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I include -I /usr/include/eigen3 tests/hardware_world_state_tests.cc src/hardware_world_state.cc src/x2_body_kinematics.cc -lyaml-cpp -o /tmp/x2_hardware_world_state_tests` | no warning, exit 0 |
| 3 | host: `/tmp/x2_hardware_world_state_tests` | `all passed`, exit 0 |
| 4 | host: hardware-logic recipe from the Freshness handoff (`g++ ... $sources -lyaml-cpp`) | `hardware logic tests: all passed`, exit 0 |
| 5 | container: `ctest -R "hardware_logic_tests|hardware_state_provider_tests|hardware_world_state_tests|body_kinematics_tests|diffusion_runner_tests|diffusion_sim_provider_tests|diffusion_guidance_tests|diffusion_runtime_tests|loader_contract_tests|vae_core_tests|vae_runtime_tests|command_path_tests|runner_tests|policy_manager_tests" --output-on-failure` | 14 of 14 passed, 4.9 s, exit 0 |
| 6 | container: `--check-config config/hardware/x2_standing_root_state.yaml --tracking-policy tennis-d5-cpu --policy-dir <abs>/config/rl_model --launch-mode hardware` | `config check: PASS`, `command readiness: allowed`, `launch mode hardware: eligible`, exit 0 |
| 7 | container: the same with `--launch-mode simulation` | `launch mode simulation: refused: diffusion_tracking with a hardware.root_state source is refused in --simulation mode...`, exit 4 |
| 8 | container: `--check-config config/hardware/x2_sim_diffusion.yaml --tracking-policy tennis-d5-cpu --launch-mode hardware` | `launch mode hardware: refused: ... with only a sim.diffusion snapshot: a simulation state source can never authorise a hardware launch...`, exit 4 |
| 9 | container: `--check-config config/hardware/x2_standing.yaml --tracking-policy tennis-d5-cpu --launch-mode hardware` | `error: diffusion_tracking policy 'tennis-d5-cpu': diffusion_tracking requires an explicit measured-state declaration...`, exit 1 |
| 10 | `git diff --check` | clean, exit 0; no staged files |

Focused coverage added:

- valid hardware source: root x/y/velocity/yaw, provenance, body 0 equals the root;
- complete state/frame parity: all 20 body names equal the frozen contract order, all rows finite,
  a hinge moves only the bodies downstream of it;
- world-frame gyro: a 90 degree roll maps body `+z` to world `-y`;
- relative height: one semi-implicit step of `-g dt^2`, a repeated stamp adds nothing, `Reset()`
  starts a fresh origin;
- no reference defaults: every refusal leaves the caller's output untouched (sentinel preserved);
- freshness and readiness loss: sensor age, future stamp, coherence skew, stale hinge, lost IMU
  stream, rewind;
- undeclared source and hardware/sim cross-use: the declaration rules and the three refusal paths
  above, run against the production entry point;
- admission paths: a+7 and a+8 share one admission gate; the guided menu keeps its standing-only
  rule;
- standing fallback: the state-loss verdict table (engagement vs preparation vs latched vs
  one-shot).

Regression evidence for the simulation path: the existing focused suites pass unchanged
(`diffusion_runner_tests`, `diffusion_runtime_tests`, `diffusion_sim_provider_tests`,
`diffusion_guidance_tests`, `loader_contract_tests`, `command_path_tests`, `runner_tests`,
`policy_manager_tests`), the D5 lane keeps its snapshot reader for a simulation declaration, and
the manifest now names the source (`diffusion_state_source`).

## 7. Limitations and untested behaviour

- Software evidence only. No robot test, no deployment, no physical tracking-quality claim.
- `not run`: the aarch64 cross build (`BUILD_TESTING=OFF`), `x2_diffusion_integration_tests` (it
  needs an externally prepared oracle fixture, which this checkout does not contain), the real-time
  replay and watchdog tests, the full package gate, and every physical test.
- The relative height is unvalidated against any ground truth. The IMU vertical channel and the
  attitude quality during motion are the dominant error terms (see
  `docs/plan/ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md`, section 6).
- The gravity removal uses a fixed `9.80665 m/s^2`; no accelerometer bias is estimated. A bias
  appears directly as a height drift.
- The IMU acceleration is assumed to be the vendor's measured specific force. A HAL that fills
  `linear_acceleration` with zeros is not detected; the assembly would then integrate `-g`.
- The capture time handed to the D5 owner is `HardwareRootState::capture_mono_us`, a stored property
  of the sample (the real receipt instant minus the sensor age measured at receipt).  It does not
  advance while the sample is held.  This assumes the provider's `steady_clock` receipt and the
  controller's `CLOCK_MONOTONIC` share one domain (true on Linux glibc); the runtime refuses a
  capture instant ahead of its own monotonic clock instead of ageing a wrong value.
- A repeated estimator sample is a hold: the lane refuses the second read and the manager
  republishes the last accepted command. With a 50 Hz estimator and a 50 Hz owner tick, roughly
  half the ticks can hold. The accepted plan horizon (32 ticks) and the source-age limit (0.5 s)
  cover this, but the D5 command cadence on hardware is `not measured`.
- If the measured state is lost between the admission check and `lane->Start()`, the D5 runner
  faults permanently, exactly as a failed `Start` does on the simulation path today. Recovery needs
  a controller restart. A retryable start is a new decision and is not implemented.
- A measured-state loss during preparation is now cancelled in fact (§4), and the manager's
  cancellation seam is exercised by a focused sequence test and a runner race test.  Remaining
  cancellation limits, stated as limits: the cancel is asynchronous by one owner tick (the D5
  dispatch already stops in the same tick, because the lane returns before the owner runtime when
  its measured-state read fails); a cancel refused because D5 acquired command output between the
  classification and the call is reported and re-classified on the next tick, which then takes the
  standing-handover path; and no attempt can cancel a `Prepare` that has already been COMMITTED to
  command output, which the standing handover handles instead.
- Preparation-request semantics (repair 8): an explicit `Warm()` supersedes every preparation that
  started earlier and retains exactly one request, so a request that arrives while a superseded
  `Prepare` is in flight, or while the backend standby runs, still starts exactly one fresh
  preparation.  A superseded completion is discarded before it is validated, so a result that
  carries the old generation's observation tag can neither become ready, nor command, nor fault the
  current generation.  `Warm()` stays idempotent when a preparation is already prepared or queued,
  and a cancel still drops a pending request: a cancelled preparation needs a fresh explicit
  request.  The request flag is read and written only under the runner mutex.
- The guided (a+8) vertical frame is a coordinate-origin alignment, not an absolute-height
  estimate: on a hardware source the reference clip's frame-zero root height is mapped onto the
  measured relative engagement height, so the fixed keyframes carry the clip's own height
  differences and no absolute-height term.  The physical consequence is NOT measured: how far the
  measured relative height drifts between the alignment instant and a later keyframe row is
  unmeasured, and no test in this checkout bounds it.
- Reusing one diffusion bundle on hardware: the bundle descriptor still declares
  `simulation_only: true` (a frozen closure-format invariant). The runtime gate, not the descriptor,
  decides the launch mode. This matches the approved plan section 3.2; if the operator wants the
  bundle format to separate the two uses, that is a new bundle-format decision. The packaging lane
  treats `simulation_only` the same way: it neither accepts nor rejects a bundle for it, and only
  the config declaration with `--launch-mode hardware` authorizes the launch.
- ~~`cross-aarch64/container/package_policy_assets.py` has no diffusion-bundle branch~~ RESOLVED in
  section 11: the helper now inspects and copies a D5 directory bundle closure and `package.sh`
  and `verify.sh` gate it against the opt-in root-state config. This lane did not package, build or
  deploy anything; the aarch64 cross build and `verify.sh --bundle` remain parent-owned.

## 8. Operator instructions (hardware rehearsal)

Not authorized by this lane. When the parent authorizes a rehearsal:

1. Build the release as usual; the estimator files ship as the Freshness lane configured them.
2. Select the config `config/hardware/x2_standing_root_state.yaml` (it declares both
   `hardware.root_state` and the `hardware.diffusion` lane) and the diffusion bundle by name, for
   example `--tracking-policy <d5 bundle name>`.
3. Before the launch, check the mode agreement without ROS:
   `<binary> --check-config <config> --tracking-policy <name> --policy-dir <store> --launch-mode hardware`
   (this is exactly the gate `package.sh` and `verify.sh` run for a D5 selection).
   Exit 0 means the declaration and the mode agree; exit 4 means the launch mode is refused.
4. On the robot, `--observe-only` first: confirm the evidence line `root_state` reports finite
   values, `ready=1`, a `sensor_age_ms` below 100, and an advancing `sample_seq`.
5. Then `--hardware`: `a`+`3` for standing, and only then `a`+`7` (unguided) or `a`+`8` (guided).
   The preparation is refused while the measured state is unusable, and the log names the reason.
6. Stop from the keyboard: `a`+`0`/`a`+`1` keep their existing priority. A `hardware_state_handover`
   evidence line means the controller returned command ownership to standing because the measured
   state was lost; the D5 lane then needs a fresh explicit preparation.

## 9. Next steps

1. Parent: review this diff and run the review gate.
2. Parent: run the monitored aarch64 cross build and the real-time replay and watchdog tests; this
   lane could not run them inside its 120 s command budget.
3. Next stage, if the operator requires it: a retryable lane start, and a public manager
   cancel-warming seam for a state loss during preparation.
4. Release: `package.sh --include-policy <d5 name>` now ships the D5 closure and gates it (see
   section 11). The aarch64 cross build and `verify.sh --bundle` remain parent-owned.
5. Physical test: the operator's, after explicit authorization. No test result here authorizes
   hardware operation or establishes tracking quality.

## 10. Acceptance repairs (2026-10-12, second writer)

The first implementation was reviewed and not accepted.  Five accepted defects are repaired here,
and the guided vertical frame was resolved by supervisor authorization.  Each repair has a test
that FAILS against the pre-repair behaviour; the failing runs are recorded below.

| # | Defect | Repair | Test that fails before the repair |
| --- | --- | --- | --- |
| 1 | `Latest()` repeated only the accept-time sensor age, so a held sample could be served past the 100 ms rule; the capture provenance advanced on every read | `Latest()` recomputes `now_ros - sensor_stamp_ns` on every read, refuses above the limit, returns the current `sensor_age_us`; the sample carries a stored `capture_mono_us` (real receipt minus the accept-time age) | provider suite: the held 80 ms sample read after 30 ms was ACCEPTED and `capture_mono_us` had no stable value (5 of 81 checks failed) |
| 2 | `ServiceHardwareStateLoss` consumed the standing one-shot before it branched, so a preparation-time cancel made a later real loss unactionable | the one-shot is consumed only by an ACCEPTED request; a refusal is reported and retried at a bounded rate with attempt counters | `HardwareStateRetryDue`/`RecordHardwareStateAttempt` did not exist; the gate test asserts the retry and the consumption rule |
| 3 | Clearing a runtime flag did not stop the manager's warming D5 runner, so a recovered state could promote D5 with no fresh request | `PolicyManager::CancelWarming(runner, reason)` clears the warming successor and asks the runner to leave the preparation; `DiffusionRunner` gained a cancellation epoch, and a new `Warm()` re-arms it | runner suite: with the epoch removed, the window after the in-flight `Prepare` returned reported `prepared()==true`, `IsReady()==true` and produced a candidate (3 failures) |
| 4 | The assembler dropped the measured hinge stamp and aged hinges from the older root capture | required hinges must carry a measured stamp, aged against the node ROS clock, with the receipt aged against the monotonic instant of THIS read; missing, delayed and future stamps are refused by name | assembler suite: with the stamp block removed, 28 checks failed (the assembly accepted stale/stamp-less hinges) |
| 5 | The acceleration convention and the relative-height state were not observable | the once-per-second `root_state` evidence line now carries `accel_m_s2`, `accel_norm`, `height_origin` and `rel_height_m` | report-only; the line is exercised by the runtime build and the assembler accessor test |
| 8 | A fresh explicit request that arrived while a superseded D5 preparation was in flight, or while the backend standby was running, was dropped: `Warm()` advanced the cancellation epoch and returned without retaining the request, and the standby read `warm_requested_` outside the mutex before the call.  A superseded completion was also validated before the tombstone, so a stale observation tag faulted the newer generation | `Warm()` retains exactly one request when it supersedes an in-flight preparation and stays idempotent otherwise; the standby reads the request under the mutex AFTER the call and the episode reset preserves it; the supersession tombstone is checked BEFORE the completion is validated or reported | three new runner tests with the existing Prepare/Standby gates and a source-tag gate (fresh request during a blocked Prepare, fresh request during a blocked Standby, stale-tag completion): each fails against its pre-fix line and all pass after it |
| 7 | `run_node_test.sh` wrote quoted shell literals into `container_rc`, so a non-zero replay-command exit could not be attributed (parent monitor 64 exited 1 while `check.log` ended `[check] PASS`) | the container command writes one always-present record from an EXIT trap, and the host prints it; the exit-code policy is unchanged (the checker's status) | the new mocked harness test asserts the recorded fields, the propagated exit codes 0/1/3 and the absence of quoted literals |
| 6 | Hardware guided keyframes kept the reference clip's absolute height while the measured z is a relative height | supervisor-authorized hardware-only coordinate-origin alignment: `GuidanceHeightFrame::MEASURED_RELATIVE` maps the reference frame-zero root height onto the measured engagement height, one constant vertical translation of every reference root and body position, velocities untouched; the default keeps `REFERENCE_ABSOLUTE`, so simulation is unchanged | guidance suite: 3845 checks cover nonzero measured z, frame-zero z equals the measured z, `dz == ref_z - ref_z0`, root-equals-pelvis, body-root offsets and velocities identical to the reference-absolute alignment, channel invariance to a global +10 m reference shift, both +16/+30 targets (rows 24 and 38), and the source-to-convention mapping |

Repair evidence (all commands exited 0 unless stated):

| # | Command | Result |
| --- | --- | --- |
| 1 | container: `make -j8 x2_hardware_state_provider_tests` then the binary | 81/81 checks pass; with repair 1 temporarily reverted: 5 failures |
| 2 | container: `make -j8 x2_policy_manager_tests` then the binary | all pass, including the sequence prepare -> cancel -> no promotion -> new request -> D5 owns -> second loss -> standing |
| 3 | container: `make -j8 x2_diffusion_runner_tests` then the binary | PASS; with the cancellation epoch temporarily reverted: 3 failures |
| 4 | host: `g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I include -I /usr/include/eigen3 tests/hardware_world_state_tests.cc src/hardware_world_state.cc src/x2_body_kinematics.cc -lyaml-cpp` then the binary | `all passed`; with the hinge-stamp block temporarily reverted: 28 failures |
| 5 | host: hardware-logic recipe (`g++ ... $sources -lyaml-cpp`) then the binary | `all passed` (declaration rules, `hardware.diffusion` parsing, the handover gate and the state-loss verdicts) |
| 6 | container: `make -j8 x2_diffusion_guidance_tests` then the binary | `all passed (3845 checks)` |
| 7 | container: `ctest -R "hardware_logic_tests\|hardware_state_provider_tests\|hardware_world_state_tests\|body_kinematics_tests\|diffusion_runner_tests\|diffusion_sim_provider_tests\|diffusion_guidance_tests\|diffusion_runtime_tests\|loader_contract_tests\|vae_core_tests\|vae_runtime_tests\|command_path_tests\|runner_tests\|policy_manager_tests\|safety_time_tests\|ort_provider_config_tests\|inference_trace_tests"` | 17 of 17 passed, 5.0 s |
| 8 | container: `make -j8 x2_rl_deploy_controller` | built, exit 0 |
| 9 | container: the `--check-config --launch-mode` matrix on the three configs | 0 / 4 / 4 / 0 / 1, unchanged from §6 |
| 10 | host: `bash analysis/tests/tooling/test_root_state_node_test.sh` | `all 18 checks passed` (mocked `docker` and `python3`; no ROS, no replay) |
| 11 | container: `make -j8 x2_diffusion_runner_tests` then the binary | `PASS`; with the Warm request retention reverted: 10 failures; with the mutex-guarded standby read reverted: 5 failures; with the pre-validation tombstone reverted: 7 failures, including `[D5-runner] fault: D5 observation generation tag mismatch` |
| 12 | `git diff --check` | clean; no staged files |

### Repair 7 in detail (harness status propagation)

`analysis/root_state_estimator/run_node_test.sh` used to write the quoted literals
`'$RC' '$(kill -0 $NODE_PID ...)'` into `<outdir>/container_rc`, so the file recorded nothing and a
non-zero command exit (parent monitor 64: exit 1 with `[check] PASS` in `check.log`) could not be
attributed.  The container command now defines one `final_status` function and traps it on EXIT, so
it always writes

```
exit=<container exit code> stage=<phase> checker_rc=<checker code|unset> node=<node-alive|node-gone>
```

`stage` is updated at every phase (`start`, `node_start`, `checker_start`, `replay`, `wait_checker`,
`stop_node`, `done`), which names the phase that was running when the container ended, including an
early abort under `set -e` — the case that previously left no record at all.  The host prints the
file.  The exit-code policy is unchanged: the container still exits with the checker's status, so the
monitored semantics are identical and only the diagnosis improves.  No ROS-only line, tolerance,
metric or gate was changed and the full replay was not rerun here.

Evidence: `analysis/tests/tooling/test_root_state_node_test.sh` (new) mocks `docker` and `python3`
and runs the real script for three cases: a passing checker (exit 0, `stage=done`, `checker_rc=0`,
an evaluated node field, no quoted literal), a failing checker (exit 1 with `checker_rc=1`, i.e. the
previously unknown failure mode is now attributed) and a failing replay (exit 3 with `stage=replay`
and `checker_rc=unset`, i.e. the early-abort path still writes the record).  It also checks the
container name and the single `bash -lc` shape.  The first version of this write's own patch put
backticks inside the host double-quoted container command; the mocked test caught it as a host-side
command substitution before any monitor run.

The temporary reverts above were restored and verified by md5sum before the final test run, so the
tree contains the repaired code.  Section 7's limitation list is the current one: the remaining
cancellation limits and the unmeasured relative-height drift are stated there, not claimed to be
bounded.

## 11. D5 package support (2026-10-12, third writer)

The packaging lane can now ship a D5 diffusion bundle in an aarch64 hardware release, and it gates
that bundle the same way the runtime authorizes it.  Software evidence only: no build, no package.sh
end-to-end run, no release, no deployment, no robot.

### What changed

| File | Change |
| --- | --- |
| `cross-aarch64/container/package_policy_assets.py` | `inspect` and `copy` now select a directory bundle `<store>/<name>/descriptor.json` whose `family` is `diffusion_tracking` (the same rule the C++ catalog uses) and copy exactly the declared closure: the descriptor, the seven `assets`, and every optional `guidance_references` table. Each declared path is resolved against the bundle directory (no escape, no `..`, no alias of the descriptor), each declared SHA-256 is checked, and a duplicate source, duplicate reference id/path or destination collision is refused. The descriptor's `simulation_only` field is not read: it is a closure-format invariant, not hardware authorization. |
| `cross-aarch64/versions.env` | New `ROOT_STATE_CONFIG` (`X2_ROOT_STATE_CONFIG` overridable) naming the opt-in hardware config `x2_standing_root_state.yaml`. |
| `cross-aarch64/package.sh` | Per-name family detection; D5 selections gate against the shipped `SHIPPED_ROOT_STATE_CONFIG` with `--launch-mode hardware`; a D5 selection without `ROOT_STATE_CONFIG` is refused before Docker; the manifest records `config/rl_model/<name>/descriptor.json`; `VERIFY.txt` emits the descriptor, asset and reference hashes and the packaged bundle is re-resolved through the helper. Legacy PPO/VAE selections keep the unchanged default-config invocation. |
| `cross-aarch64/verify.sh` | Gate F2 repeats the D5 gate from an extracted bundle: `--check-config <bundle>/config/hardware/x2_standing_root_state.yaml --launch-mode hardware`. |
| `cross-aarch64/templates/RELEASE_README.hardware.md` | Release operator doc: D5 closure layout, the `X2_LAUNCH_CONFIG` selection, the hardware-declaration rule and the D5 preflight. |
| `cross-aarch64/tests/test_package_diffusion_bundles.py` (new) | Helper suite: exact copies, byte-preservation, guidance references, missing/altered/escaping/aliasing/duplicate assets, descriptor closure shape, duplicate identity, unchanged PPO and VAE v2 selection, optional real-fixture mode. |
| `cross-aarch64/tests/test_package_diffusion_bundle_mock.sh` (new) | `package.sh` through mocked Docker/tar: closure and gate shape, manifest name resolution, VERIFY/SHA256SUMS coverage, gate-failure propagation, root-state-config refusal before Docker. |
| `cross-aarch64/tests/test_package_vae_bundles.py` | Pre-existing stale assertion repaired and a complete v3 cohort case added; see "Pre-existing defect" below. |
| `cross-aarch64/README.md` | Packaging, gate and layout documentation for the D5 directory bundle. |

### Contract

The C++ `LoadDiffusionBundleClosure` stays the schema and ONNX authority.  The helper reads only the
`family` (selection) and the declared closure (copy).  Asset paths are bundle-relative, so the
package layout is `<dest>/<name>/descriptor.json` plus `<dest>/<name>/<declared path>`; the selected
directory name and every declared relative path are preserved, and the C++ resolver finds the bundle
at `<store>/<name>/descriptor.json` exactly as before.  Installing the closure does not select or
enable a policy; the operator still passes `--tracking-policy <name>`.

### Hardware-declaration gating (evidence, real binary)

Container `x2-humble`, current build binary
`~/ws/build/x2_rl_deploy_controller/x2_rl_deploy_controller` (the `~/ws/install` copy is older and
still carries the pre-root-state refusal text; do not use it for these checks).  A structural D5
fixture was generated with `tools/diffusion_d5/make_bundle_fixture.py` and copied with the new helper
(`python3 cross-aarch64/container/package_policy_assets.py copy --store <fixture> --name valid --dest
<store> --hardware`); `diff -r` reported the copied `valid/` tree byte-identical to the source.

| Check | Command | Result |
| --- | --- | --- |
| copied closure loads and is authorized | `--check-config x2_standing_root_state.yaml --tracking-policy valid --policy-dir <store> --launch-mode hardware --json` | exit 0, `launch_eligible: true` |
| a truncated closure is refused | same, after removing `decoder.onnx` | exit 1, `bundle file is missing: .../decoder.onnx` |
| the default config refuses a D5 selection | `--check-config x2_standing.yaml --tracking-policy valid --policy-dir <store> --json` | exit 1, `requires an explicit measured-state declaration` |
| a hardware declaration is refused as a simulation launch | same as the first row with `--launch-mode simulation` | exit 4, `launch_refused` names the mismatch |
| the packaged bundle is catalogued | `--list-policies --policy-dir <store> --json` | exit 0, `valid` listed as `diffusion_tracking`, `valid: true` |

Software-only: the fixture graphs are structural placeholders, so this does not establish D5 numerics
or tracking quality.  The aarch64 cross build, `verify.sh --bundle` and the real closure from a
prepared model store are parent-owned.

### Pre-existing defect repaired here

`tests/test_package_vae_bundles.py` was already red at baseline `46907d2`: it asserted that an
incomplete version-3 descriptor fails with `cannot resolve selected model`, but the helper has
recognized v3 since `fba63e1`/`bee02ca` and refuses it with `VAE descriptor names unsupported bundle
file(s) ...`.  The pristine helper fails the same assertion (verified by running the test against
`git show HEAD:cross-aarch64/container/package_policy_assets.py`), so the failure is not caused by
this lane.  The assertion now matches the real rule and a complete v3 cohort fixture covers the
shared-graph plus per-member-triple closure.
