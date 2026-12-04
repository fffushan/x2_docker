# Receive-stall debug controller deployment — 2026-10-12 (+08)

## Deployment status

**PASS: installed on `.132` and `.234`. Neither deployment starts a controller.**

Target: `agi@172.21.204.132`.
Release: `/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/`.
Deployment interval: `19:27:34`–`19:27:38 (+08)`.

Only `install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller` is replaced.
The diagnostic usage document is copied to:
`/home/agi/xyfff/x2_policy_deploy/diagnostics/receive-debug-deploy-20261012/RECEIVE-STALL-DEBUG.md`.

| Artifact | SHA-256 |
|---|---|
| New controller | `1c8ec0d0e885a1ac3a42d46672b361bf6583c502d117b94533a8ad5a7e3798cd` |
| Previous controller | `5b13771c98321731093f9263220c4d266692ac53d4360c714ca0d9244a8c2b65` |

Rollback controller:
`<release>/.binary-history/receive-debug-20261012T192738+0800/controller`.

Launcher, planner worker, recorder executable, and default standing YAML have unchanged checksums.
No policy assets, package archive, shared install, or vendor files are changed.
The installed executable differs from the original package archive.
### `.234` deployment

The operator reports that the stall does not reproduce on `.132`.
No run logs or duration accompany that report. It does not establish that the defect is absent.

The same aarch64 executable is installed on `agi@172.21.204.234` at `19:35:56`–`19:35:58 (+08)`.
Monitor `88` returns exit `0`. Staged and installed standing configuration checks pass.
Rollback: `<release>/.binary-history/receive-debug-20261012T193557+0800/controller`.
The active checksum matches `.132`: `1c8ec0d0e885a1ac3a42d46672b361bf6583c502d117b94533a8ad5a7e3798cd`.
Launcher, planner worker, recorder executable, and standing YAML remain byte-unchanged.
No VGK8 check is run: `vgk8-baseline/descriptor.json` is absent on `.234`. No policy asset is copied.
Final independent check at `19:36:29.030685 (+08)` finds no controller, planner worker, estimator, or recorder.
No controller launch or mode change occurs. The vendor command-publisher state is not queried in this file-only deployment.

Evidence: [receive-debug-deploy-20261012/234/](../receive-debug-deploy-20261012/234/).

## Validation evidence

- Private aarch64 build, monitor `86`: exit `0`, `BUILD_TESTING=OFF`.
- Copied source and headers match the current local diagnostic implementation.
- Executable: ARM aarch64, Build ID `8416c1d05e842df8656fd96cee3ab4bdbb62c57c`.
- Staged standing configuration check: **PASS**.
- Staged `vgk8-baseline` with root-state YAML and `--launch-mode hardware`: **PASS**, eligible.
- Installed standing configuration check: **PASS**.
- These `--check-config` commands are ROS-free. They construct no ROS node or command publisher.
- Deployment monitor `87`: exit `0`, remote checksum matches, rollback preserved.
- Final process check at `19:28:04.676525 (+08)`: no controller, planner worker, estimator, or recorder.
- No unit tests are added or run.

Artifacts: [receive-debug-deploy-20261012/](../receive-debug-deploy-20261012/).
Private build workspace: `/tmp/x2-receive-debug-deploy-0kak3v8F/`.

## Operator use

From the installed release directory:

```bash
X2_RECEIVE_DEBUG=1 bin/launch.sh --observe-only
```

The controller prints the debug file path at startup.
Files are written beneath the configured evidence directory, usually:
`logs/hardware_runs/receive-debug-<pid>-<steady_us>.log`.

See [usage, fields, and limitations](../../docs/operator/RECEIVE-STALL-DEBUG.md).

## Limits and next action

No controller is launched during this deployment. No robot mode change occurs.
Fast DDS receive-stall capture, callback activity, hardware overhead, and the stall cause remain **not tested/unknown**.
The existing private Cyclone DDS smoke proves log plumbing only.
A bounded observe-only robot reproduction needs separate execution authority.
Diagnostic source changes remain uncommitted.
