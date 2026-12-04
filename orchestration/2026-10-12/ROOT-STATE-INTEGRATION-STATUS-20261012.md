# Estimator integration: status check

Date: 2026-10-12 11:16 (+08).
This check supplements `ROOT-STATE-INTEGRATION-STAGE-A-20261011.md`.
Scope: local source inspection and software tests only.

## Method

I inspect the current checkout at `/home/agiuser/projects/x2_docker`.
I inspect the provider, runtime calls, launcher, package script, config, and test source.
I repeat the launcher test and six focused test suites.
I make no robot connection and start no controller engagement.

## Integrity

The checkout remains on `main` at commit `5553616`.
The integration files remain uncommitted.
The staged diff is empty.
The provider test binary has a modification time after its source and test files.
I reuse the existing x86 build at `/tmp/stage-a-build/x2_rl_deploy_controller`.
I do not rebuild, package, install, or deploy this work.

## Results

| Component | Current implementation | Evidence |
| --- | --- | --- |
| Estimator node | Python node publishes planar position and velocity | Earlier replay and standalone robot records; no new robot test |
| Launcher | Starts estimator before controller when `hardware.root_state` exists; stops both on SIGINT | Launcher test: 32/32 checks pass |
| Provider | Subscribes to odometry and diagnostics; validates finite values and stamp order | Provider test passes within 6/6 focused suites |
| Runtime | Reads provider for evidence at 1 Hz only | `hardware_runtime.cc:3189`, `:3263` |
| Body state | Generated table and Python reference exist; C++ complete-body assembly absent | Source inspection |
| D5 lane | Still requires simulation state | `hardware_runtime.cc:1046`; hardware refusal remains |
| Release | Package script copies two estimator files | Copy code exists; full package test absent |

The six suites pass in 3.38 s.
The launcher test reports that all child processes exit.
The changed shell scripts pass `bash -n`.
The tracked changes pass `git diff --check`.

## Findings

### F1. The 100 ms check measures receipt age, not sensor age

`hardware_state_provider.cc:194` sets `received_at` when the callback accepts the message.
`hardware_state_provider.cc:232` calculates age from that receipt time.
The message stamp controls order only; it does not control freshness.
The provider has no check for future stamps.

The current unit test accepts a message with a stamp of 1.0 s.
See `hardware_state_provider_tests.cc:174`.
That test checks receipt age, not age against the sensor clock.
Delayed messages can therefore pass when their stamps increase.
This gap does not affect commands today because the provider supplies evidence only.

### F2. The readiness flag has no expiry

`hardware_state_provider.cc:214` stores the last readable diagnostics values.
`Latest()` uses the stored flag without a diagnostics age check.
Unreadable diagnostics leave the last flag unchanged.
Continued odometry can therefore remain usable after diagnostics stop, if the last flag is true.
This path is not safe evidence for future engagement gates.

### F3. Initial watchdog limits differ

The node default for `--no-subscriber-grace` is 300 s.
The launcher explicitly sets 600 s at `launch.hardware.sh:155`.
The loss-of-consumer limit remains 10 s.
The plan and launch setting need reconciliation before release.

### F4. Earlier motion-cause claims need correction

The operator confirms that large raw UWB displacements represent actual robot motion.
Here UWB means ultra-wideband position measurement.
Those displacements do not establish a measurement fault.
The recorded filter output still contains discontinuous corrections.
The exact contribution of each filter update remains unknown without direct update traces.

No direct measurement validates the earlier claim of approximately three seconds of accumulated drift.
An error over a one-second interval does not establish a constant error growth rate.
The process-noise sweep does not establish removal of the motion-phase steps.
No process-noise change or motion-based rejection gate exists in the current code.

## Established

Stage A implements process lifetime control, subscription, and evidence output.
Stage A does not supply a complete `WorldState` to a policy.
Stage B and Stage C have no implementation evidence in this checkout.
The controller still refuses the D5 lane on hardware.
The earlier standalone estimator deployment is separate from this controller integration.
Current robot processes and deployment bytes are unknown because this check makes no remote connection.

## Open items

1. Correct the provider freshness contract before any policy consumes its state.
2. Define diagnostics expiry and test loss of diagnostics with continued odometry.
3. Reconcile the 300 s node default with the 600 s launcher setting.
4. Add the C++ body assembly, relative height, world-frame velocities, and sample provenance for Stage B.
5. Complete the D5 source selection and failure-to-standing path for Stage C under explicit authorization.
6. Test the aarch64 build, full package, replay with the controller, and startup failure paths.
7. Measure motion-phase filter corrections directly before a filter change or rejection gate.

This status request does not authorize code changes, deployment, or hardware engagement.
The prose follows ASD-STE100 sentence rules; no approved-word dictionary is available for certification.
