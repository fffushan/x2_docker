# X2 D5 hardware package and observe-only diagnostic

Date: 2026-10-12 (+08).
Target: `agi@172.21.204.234`.
Policy: `tennis-d5-cpu`.
This record covers package generation, deployment, and one bounded observe-only run.
It does not cover command-mode operation or physical policy quality.

## Authorization and source

The operator authorized package generation, deployment to the target, and an observe-only diagnostic.
No commit, push, mode migration, command-mode launch, or motion request was authorized.
The package used `HEAD=140d78762feee7ddaf1a61203efe91ecdb1f18d6`.
The sensor-watchdog repair was uncommitted during the build.
The source diff passed `git diff --check`.
The source status after the build matched the status before the build.
No source file was changed by package generation.

## Package

Release identifier: `d5-hardware-observe-20261012-1543`.
Local bundle:
`/home/agiuser/projects/x2_docker/dist-aarch64/x2-policy-d5-hardware-observe-20261012-1543/`
Local archive:
`/home/agiuser/projects/x2_docker/dist-aarch64/x2-policy-d5-hardware-observe-20261012-1543.tar.gz`

Package interval: `15:43:02` to `15:47:28 (+08)`.
The build used the aarch64 Ubuntu 22.04 image under QEMU.
The build container used `--network none` for the source build.
The controller and AimDK message package built successfully.

The bundle contains:

- The root-state launcher and estimator files.
- The sensor-watchdog repair.
- The hardware root-state configuration.
- The `tennis-d5-cpu` diffusion closure.
- The standing and legacy tracking assets.
- ONNX Runtime 1.23.2 for aarch64.

Package checks:

| Check | Result |
| --- | --- |
| Aarch64 build | PASS |
| Structural hardware configuration | PASS |
| Controller loader gate | PASS |
| Named D5 closure gate | PASS |
| Extracted bundle verification | PASS; `ALL GATES PASS` |
| Bundle checksum | PASS; 1897 files |
| Manifest D5 family | `diffusion_tracking` |
| Manifest hardware readiness | `true` |
| Archive SHA-256 | `feacf8e9a314856bdcbce85cf446fe1ee707e5e109e77c15e3a1e02663e034c9` |
| D5 descriptor SHA-256 | `b14bf86ec5c63843820e9adefb95c7b14036a3cb6400a1a02886b20f0942b1fd` |

The package log contains compiler warnings from existing code.
The warnings did not fail the build or the gates.

## Deployment

Deployment started at `15:48:28 (+08)`.
The archive size was about 106 MB.
The target release path is:

`/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/`

Remote checksum verification passed:

`1897/1897 files OK`

The deployment smoke check ran `bin/launch.sh --check-config`.
It reported `config check: PASS` and `command readiness: allowed`.
This smoke check used the default standing configuration.
A separate D5 check used:

```text
config/hardware/x2_standing_root_state.yaml
--tracking-policy tennis-d5-cpu
--policy-dir config/rl_model
--launch-mode hardware
--json
```

The D5 check returned exit code 0.
It reported `launch_eligible=true` and `command_mode=allowed`.
The later runtime manifest records `selected_policy_family=diffusion_tracking` and `selected_policy_name=tennis-d5-cpu`.

The deployment tool started no controller.

## Observe-only run

The observe-only run started at `15:49:50 (+08)`.
The launcher used:

```text
X2_LAUNCH_CONFIG=<release>/config/hardware/x2_standing_root_state.yaml
<release>/bin/launch.sh --observe-only --tracking-policy tennis-d5-cpu
```

The run used no `--hardware` flag.
No migration service was called.
The controller read the system state and reported `Develop_MC (IN_READY)`.
This was a read-only state query.

The launcher started the root-state estimator.
It published `/x2_root_state/odometry`.
The estimator summary reported:

- 2830 odometry messages at 50 Hz.
- 28691 IMU samples.
- 57 UWB samples.
- 56 estimator updates.
- 0 rejected updates.
- 0 escapes.
- `psi +10.13 deg +- 8.36 deg`.

The controller evidence reported:

- `diffusion_startup_preloaded`: encoder, decoder, and planner worker ready.
- `observe_only`: zero command publishers constructed.
- Hardware root-state subscription on `/x2_root_state/odometry`.
- 55 one-second receive-diagnostic lines.
- 55 callback samples for each checked HAL group after startup.
- Completed-update counts matched callback counts in the retained lines.
- The first populated diagnostic line showed startup receipt ages of about 319-324 ms.
- Later lines showed receipt ages up to about 12.7 ms in the retained window.
- No sensor-stale latch record occurred.
- No policy command publisher existed before or after the run.

The bounded timeout returned `124` after the observe-only interval.
This is a timeout result, not a controller crash result.
The owned controller process remained briefly after the timeout.
The parent stopped that exact process with `SIGINT`.
The process then exited.
No owned controller or estimator process remained.
The final remote check passed.

The remote observe-only evidence manifest reports:

```text
observe_only=true
selected_policy_name=tennis-d5-cpu
selected_policy_family=diffusion_tracking
diffusion_state_source=hardware_root_state
diffusion_snapshot_path=none
diffusion_startup_preloaded=true
diffusion_cleanup_confirmed=true
samples=none recorded (no cycle produced a sample)
stop_reason=normal_end
```

Observe-only did not activate `a+7` or `a+8`.
It therefore did not produce a D5 action, plan, command, or complete 135-state sample.
It validated startup loading, estimator publication, ROS sensor receipt, diagnostics, and publisher refusal.
It did not validate D5 closed-loop inference, command cadence, relative-height quality, balance, or stability.

## Final safety checks

At `15:52:23 (+08)`:

- No owned controller process remained.
- No root-state estimator process remained.
- Arm, leg, waist, and head command topics each reported `Publisher count: 0`.
- The root-state estimator topic had no remaining publisher.
- The target remained untouched by command publishers.

The target release remains installed.
It is inactive.
No `--hardware` launch occurred.
No robot mode change occurred.
No joint command was published by this diagnostic.

## Evidence

Local evidence directory:

`/home/agiuser/projects/x2_docker/orchestration/d5-hardware-observe-20261012/`

Important files:

- `build-package.log`
- `deploy.log`
- `package/manifest.json`
- `package/VERIFY.txt`
- `package/SHA256SUMS`
- `remote-diagnostic/observe-console.log`
- `remote-diagnostic/estimator-20261012T074957Z.log`
- `remote-diagnostic/sha256-check.log`
- `remote-evidence/hardware_runs/events_20261012T075003Z.jsonl`
- `remote-evidence/hardware_runs/manifest_20261012T075003Z.json`
- `final-remote-check.log`

The raw archive remains in the local `dist-aarch64` directory.
The remote release and remote diagnostic files remain under `/home/agi/xyfff/`.

## Status and next action

Software package generation: **PASS**.
Deployment integrity: **PASS**.
Observe-only startup and cleanup: **PASS with timeout status 124**.
No-command guarantee: **PASS** for the checked joint command topics.
D5 closed-loop execution: **not tested**.
Physical policy quality: **not measured**.
Historical sensor-stall cause: **unknown**.

A separate authorization is required for any `--hardware` launch or motion trial.
A command-mode trial must also define physical safeguards, an independent stop, duration, and acceptance limits.
