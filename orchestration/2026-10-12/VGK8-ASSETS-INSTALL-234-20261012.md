# VGK8 policy assets installed on X2 `.234`

Date: 2026-10-12 (+08).
Target: `agi@172.21.204.234`.
Operator owns the later physical test. This operation installs assets and performs offline checks only.

## Installed

Store:
`/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/config/rl_model/`.

| Policy | Type | Members/references |
|---|---|---|
| `vgk-8t-8192-cov-nc` | VAE | 8 teachers, `vgk000`–`vgk007` |
| `vgk8-baseline` | Diffusion baseline | bootstrap `vgk001`, 8 guidance references |
| `vgk8-dropout20` | Diffusion, 20% history dropout | bootstrap `vgk001`, no guidance references |

The VAE sidecar `vgk-8t-8192-cov-nc.yaml` is included.
All four destination entries are absent before installation. No previous policy is overwritten.
Files are copied directly with SCP to a staging store. No package or archive is produced.

Copy starts at `19:42:30 (+08)`. Installation completes at `19:43:53 (+08)`.
Monitor `89` returns exit `0`.

## Integrity and loading

- **51 files**, **244,625,385 bytes**; local, staged, and installed manifests match exactly.
- Every declared VAE file hash passes: 2 shared files plus 3 files for each of 8 teachers.
- Each diffusion bundle has 7 verified declared assets.
- Baseline's 8 guidance references are verified. Dropout20 has none; no references are fabricated.
- VAE staged and installed checks pass with `x2_standing.yaml`.
- Both diffusion staged and installed checks pass with `x2_standing_root_state.yaml` and `--launch-mode hardware`.
- Every check uses the controller's ROS-free `--check-config` path.
- The checks report `command readiness: allowed`; diffusion reports `launch mode hardware: eligible`.
- Offline admission is not physical validation or a measured control-cadence result.

Denoiser hashes:

```text
baseline:  0d3e6348bcbcb656427a36210f1fa74cba1140e985688a8d6dcee1d503b401d9
dropout20: 266429a7c6d5fe9a7f44eac571ec7a184cce1751ff0b78afaffe0ba2b0d8e123
```

VAE shared model hashes:

```text
encoder: cee0ff95aabb67ad4b72e1783712afc3b74a9b49f367dd1b16bb72dfb7915551
decoder: 9f71a8b2a1f4df3a57d064f4b268de8ecacca9aedfbd526c41194f778fa4d485
```

## Unchanged and inactive

Controller remains the diagnostic executable:
`1c8ec0d0e885a1ac3a42d46672b361bf6583c502d117b94533a8ad5a7e3798cd`.

Controller, launcher, planner worker, standing YAML, and root-state YAML checksums remain unchanged.
No controller, planner worker, or estimator is active in the final installation scan.
No agent controller launch, mode migration, activation key, or motion occurs.

These added bundles are outside the original package manifest.
Their separate full hash inventory is retained in `ASSET_SHA256SUMS` in the diagnostic directory.

## Operator notes

- Add `X2_RECEIVE_DEBUG=1` to the shell invocation for the test. The controller prints the debug-log path.
- Select the exact policy name with `--tracking-policy`.
- Diffusion requires `X2_LAUNCH_CONFIG=config/hardware/x2_standing_root_state.yaml` from the release directory.
- Baseline and dropout20 use each bundle's own VAE/statistics, not the separately selected standalone VAE.
- Dropout20 supports the unguided path; it has no guidance-reference menu entries.
- VGK8's action contract uses vendor gains, including `kp[0]=120`, `kd[0]=5`; standing uses `100/4` there.
- Preserve the debug file and normal evidence after Ctrl+C, whether the stall occurs or not.
- Operator reports no reproduction on the two robots; run duration/logs are not supplied. Cause remains unknown.

## Evidence

Local: [vgk8-assets-install-234-20261012/](../vgk8-assets-install-234-20261012/).
Robot: `/home/agi/xyfff/x2_policy_deploy/diagnostics/vgk8-assets-20261012-1940/`.
Private transfer workspace: `/tmp/x2-vgk8-assets-234-FjsKaTxe/`.

Physical behavior, stability, D5 control cadence, hardware overhead, and receive-stall cause are not measured here.
