# VGK8 assets installed on X2 `.132`

Date: 2026-10-12 (+08).
Target: `agi@172.21.204.132`.
Operator instruction: install the 8-teacher VAE, the 8-teacher diffusion baseline, and the
20 percent dropout model. Do not repackage. Copy the engine files directly.

## Installed assets

Destination:

```text
/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/config/rl_model/
```

| Policy name | Kind | Size | Source |
| --- | --- | --- | --- |
| `vgk-8t-8192-cov-nc` | VAE, 8 teachers | 27 MB | `config/rl_model/vgk-8t-8192-cov-nc/` + `vgk-8t-8192-cov-nc.yaml` |
| `vgk8-baseline` | diffusion, 8 teachers | 108 MB | `config/rl_model/vgk8-baseline/` |
| `vgk8-dropout20` | diffusion, 20 percent history dropout | 100 MB | `config/rl_model/vgk8-dropout20/` |

Total copied: 234 MB, at `16:55:33`–`16:56:59 (+08)`.

No package was built. No archive was made. The files were copied with `scp -r`.

## Local asset check

Every declared asset hash was recomputed on the workstation before the copy.
All matched the descriptor values.

```text
vgk8-baseline       denoiser 0d3e6348… encoder ab0fcff6… decoder 2b68e1fe…
vgk8-dropout20      denoiser 266429a7… encoder ab0fcff6… decoder d6c7fc32…
vgk-8t-8192-cov-nc  encoder cee0ff95… decoder 9f71a8b2…
LOCAL_ASSET_INTEGRITY=PASS
```

## Remote result

The copy passed (`ASSET_SCP_RC=0`).
Remote sizes match: 108 MB, 100 MB, 27 MB.
`vgk8-baseline/references/` holds 8 reference files.

Remote hashes match the local values:

```text
vgk8-baseline/denoiser.onnx                        0d3e6348bcbcb656427a36210f1fa74cba1140e985688a8d6dcee1d503b401d9
vgk8-dropout20/denoiser.onnx                       266429a7c6d5fe9a7f44eac571ec7a184cce1751ff0b78afaffe0ba2b0d8e123
vgk-8t-8192-cov-nc/shared/encoder.onnx             cee0ff95aabb67ad4b72e1783712afc3b74a9b49f367dd1b16bb72dfb7915551
vgk-8t-8192-cov-nc/vgk001/motion.json              ba17fbc4786d16c6aad8c0b8d391a59fbe5f8315fb5b75d55293443a4acc7eb8
```

## Load check on the robot

All checks below are offline. They create no ROS or DDS objects, start no estimator, and
command no joint.

The VAE policy loads:

```text
policy: vgk-8t-8192-cov-nc
  adapter: vae_tracking
  obs: 99 actions: 31
config check: PASS
command readiness: allowed
```

Both diffusion policies resolve by name and pass the check with the root-state config:

```text
X2_LAUNCH_CONFIG=<release>/config/hardware/x2_standing_root_state.yaml
vgk8-baseline    LOAD_RC=0  config check: PASS
vgk8-dropout20   LOAD_RC=0  config check: PASS
```

With the default standing config, the two diffusion policies are refused by design:

```text
error: diffusion_tracking policy 'vgk8-baseline': diffusion_tracking requires an explicit
measured-state declaration: hardware.root_state for a hardware launch, or a sim.diffusion
snapshot for a simulation launch
```

This is the intended contract gate, not an asset fault. A diffusion policy needs a declared
measured-state source.

## Artifact differences that matter

- `vgk8-dropout20` has **no** `guidance_references` list and no `references/` directory.
  `vgk8-baseline` has 8 guidance references with `references/vgk000.json` … `vgk007.json`.
  This difference comes from the export, and it is not changed here.
- The three VGK8 policies use the vendor-gains action contract: `kp[0] = 120`, `kd[0] = 5`.
  The standing configuration publishes `kp[0] = 100`, `kd[0] = 4`.
- The `vgk8-*` descriptors carry their own VAE statistics. The statistics identity
  `d052f43e…` differs from the earlier deployed identity `7711a753…`. A diffusion policy must
  use its own VAE and its own statistics.

## Status and limits

Installed: yes. Load-checked offline: yes.
Not measured: closed-loop behavior, control cadence, stability, and physical readiness.
Not authorized and not performed: controller launch, mode migration, and any motion.

The release directory on `.132` now holds three policy bundles that are not part of its
packaged manifest. The earlier `1897/1897` checksum result applies to the packaged files only.
A future deployment or verification must account for these added directories.

Local evidence:

`/tmp/x2-capture-estimator-20261012/robot-132/`
(`asset-scp.log`, `verify-assets.log`, `load-assets.log`, `load-assets2.log`, `load-assets3.log`)
