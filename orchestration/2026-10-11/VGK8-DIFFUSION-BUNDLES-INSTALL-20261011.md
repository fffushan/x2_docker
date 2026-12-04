# VGK8 diffusion bundles — build, install and load verification

Date: 2026-10-11 (+08). Author: assistant session, operator instruction.

## 1. Scope and authorization

The operator asked to install three trained diffusion models into the X2 controller policy store
under fixed names. The operator supplied the names.

| Training run | Installed policy name |
| --- | --- |
| `d2-vgk8-double-20261009` | `vgk8-baseline` |
| `d2-vgk8-history-dropout20-20261009` | `vgk8-dropout20` |
| `d2-vgk8-history-dropout50-20261009` | `vgk8-dropout50` |

This work installs and validates assets only. It does not launch a simulator, does not move the
robot, and does not change a trained model. The earlier constraint in
`DIFFUSION-VALIDATION-20261010.md` ("keep the frozen model assets unchanged, `tennis-d5-cpu` uses
its matching frozen VAE") still holds: the `tennis-d5-cpu` bundle is byte-unchanged. The three new
policies are separate bundles.

## 2. Provenance chain

The three models are **not** children of the deployed `tennis-d5-cpu` VAE. They use the VGK8
eight-teacher vendor-gains VAE.

| Stage | Artifact | Identity |
| --- | --- | --- |
| Teachers | `vgk000` … `vgk007` (8 members, `x2_tennis_vendor_gains_dr_waist_kd4_v1.yaml`) | manifest `565c63b9…` |
| VAE | `logs/distillation/vae-cov-10k-20261008T154401Z/vae-vgk8-cov-on/output/checkpoint-final.pt` | file `68d8eafe…`, bundle `model_id` `5773e657…` |
| Dataset | `/home/fushan/mjlab/logs/diffusion/d1-vgk8-double-20261009` | 101 412 train windows |
| Statistics | `d1-vgk8-double-20261009/offline/projection.npz` | source identity `d052f43e…` |
| Design contract | `docs/plans/beyondmimic_diffusion_d1_no_mixtures_vgk8_contract.yaml` | identity `00c79153…` |

The VAE cohort bundle already existed at
`/home/agiuser/.pi/agent/vae-x2-cov-8t-export-20261009/export-vgk-cov-on/`. It was exported with a
verified checkpoint hash of `68d8eafe…`, which is the checkpoint the VGK8 contract pins. Its
`model_id` `5773e657…` equals the installed VAE policy `vgk-8t-8192-cov-nc`. No new VAE export was
necessary.

The installed statistics identity `d052f43e…` differs from the deployed `7711a753…`. This is
expected: a different VAE has different latent and state statistics.

## 3. Export evidence

Each denoiser was exported to ONNX (opset 18) and compared against the native PyTorch path by
`scripts/experiments/diffusion_d5_parity/validate.py` in the mjlab checkout, with the VGK8 contract,
the VGK8 VAE and member `vgk001`.

| Policy | Checkpoint sha256 | `denoiser.onnx` sha256 | DDIM vs ONNX max abs | Decoder vs torch max abs |
| --- | --- | --- | --- | --- |
| `vgk8-baseline` | `f01b976e…` | `0d3e6348…` | 5.722e-06 | 1.907e-06 |
| `vgk8-dropout20` | `b4673a3e…` | `266429a7…` | 5.484e-06 | 1.907e-06 |
| `vgk8-dropout50` | `ea95fa1f…` | `d0b7b787…` | 6.914e-06 | 1.907e-06 |

All three reports have `status = pass`, at `atol = rtol = 1e-05`. Fixed conditioning entries are
exact (`fixed_entry_max_abs = 0.0`). Each report uses 20 DDIM updates and 5376 unknown entries.
The statistics roundtrip is at float64 epsilon and the legacy projection path reports as not
applied.

Bootstrap encoder for member `vgk001`: `encoder.onnx` sha256 `ab0fcff6…`, `reference[1,68] →
latent[1,32]`, opset 18, ONNX vs torch max abs 3.815e-06.

Dropout probabilities, read from each resolved configuration: baseline has no dropout field,
`vgk8-dropout20` has `history_state_dropout_probability = 0.2`, `vgk8-dropout50` has `0.5`.

Scope labels for these numbers: `simulator = not_run`, `hardware = not_run`,
`quality = not_assessed`. They are software parity results only.

## 4. Control semantics change

The three policies use the **vendor-gains** action contract of the VGK8 cohort. The frozen
deployed bundle publishes `kp[0] = 100`, `kd[0] = 4`. The VGK8 bundles publish `kp[0] = 120`,
`kd[0] = 5`, taken from the cohort member contract. Joint order, default positions and action
scales are identical. All eight VGK8 members share one action contract, so the member choice
does not change control gains.

Member `vgk001` was selected as the bootstrap member because its reference motion is byte-identical
to the deployed `tennis_001` reference (`motion.json` sha256 `ba17fbc4…`). The reference-pair mode
is dormant in the current simulated path, which uses zero-filled history.

## 5. Loader change required to load a cohort member

`src/diffusion_bundle.cc` froze the declared bootstrap member to the literal string `tennis_001`
and rejected every other value:

```text
error: bootstrap_member must be 'tennis_001'
```

The VGK8 cohort names its members `vgk000` … `vgk007`, so no VGK8 bundle could load. The literal
comparison was removed. The declared member must now be non-empty and must be the unique member of
the source VAE descriptor that carries the loaded contract and motion hashes. The existing checks
that enforce this binding were not changed:

- the v3 member lookup, which fails when no member matches the declared name;
- the check that the loaded member contract `teacher_id` equals the declared member;
- the check that the member `contract.json` and `motion.json` hashes equal the loaded assets.

Renaming a VGK8 member to `tennis_001` was rejected as an option. That would record false
provenance.

Documentation updated with the change: `docs/plan/D5_SIM_INTERFACES.md` and
`tools/diffusion_d5/README.md`.

## 6. Validation of the change

Build monitor #46, private container, image `66119957…`, no network access.

| Check | Result |
| --- | --- |
| ctest suites | 9/9 passed |
| Canonical command stream | byte-identical, sha256 `6766acf6…` |
| `diffusion_bundle_tests` | 184/184 checks passed |
| Docker attach / container exit | 0 / 0, container absent, no OOM |

New fixture case `v3_other_member` loads a bundle whose declared member is `tennis_000`. The
fixture generator gained a `bootstrap_member` parameter, and the member contract asset now carries
the matching `teacher_id`. The previous "reject any member other than `tennis_001`" descriptor case
became "reject an empty member". The closure case `v3_wrong_member_teacher` still rejects a member
that the source descriptor does not contain.

One fixture defect was found and fixed during this work: the fixture member contract hard-coded
`teacher_id: tennis_001`, which the loader correctly refused for a `tennis_000` case.

## 7. Installed bundles

Store: `x2_controller/x2_rl_deploy_controller/config/rl_model/<name>`. Each bundle holds 8 files
and no `bundle.json`.

| Policy | descriptor sha256 | denoiser | encoder (shared) | decoder |
| --- | --- | --- | --- | --- |
| `vgk8-baseline` | `aa846174…` | `0d3e6348…` | `ab0fcff6…` | `2b68e1fe…` |
| `vgk8-dropout20` | `fda03f6e…` | `266429a7…` | `ab0fcff6…` | `d6c7fc32…` |
| `vgk8-dropout50` | `ea81d1d8…` | `d0b7b787…` | `ab0fcff6…` | `0f374da2…` |

Shared by all three: `stats.json` `18dec3fa…`, `motion.json` `ba17fbc4…`,
`vae_contract.json` `488a8008…`, `vae_descriptor.json` `1c7cdb6d…`.

The three decoder files differ in metadata only. Their ONNX graphs are byte-identical, because the
export records the denoiser checkpoint identity of its own arm. Encoders are byte-identical.

Independent verification: every declared asset hash matches the bytes on disk (7/7 per bundle);
the descriptor statistics block equals the stats artifact; the descriptor declares
`bootstrap_member: vgk001`; the v3 source descriptor lists 8 members and exactly one carries the
declared contract identity; the encoder, decoder and denoiser graph inputs and outputs are
identical to the deployed bundle.

The controller also runs with the relaxed loader. The shared install
`~/ws/install/x2_rl_deploy_controller` was updated to that build. The previous install is kept as
`x2_rl_deploy_controller.pre-vgk8-20261011`. The aarch64 mirror store
`.cross-aarch64/...` was not changed: it does not carry the D5 bundle convention.

## 8. Load verification

Run in the shared container `x2-humble` with the GPU simulation configuration.

| Check | Result |
| --- | --- |
| `--list-policies` | `tennis-d5-cpu`, `vgk8-baseline`, `vgk8-dropout20`, `vgk8-dropout50` all `valid` |
| `--check-config` for all four names | `config check: PASS`, `command readiness: allowed`, `launch mode simulation: eligible` |
| Real-bundle closure load, each of the three | `real-source closure accepted: version 3, member vgk001, motion frames 340`, 184/184 checks |
| Negative: one flipped byte in `denoiser.onnx` | refused: `assets.denoiser_onnx declared sha256 does not match the bytes actually loaded` |
| Negative: member contract `teacher_id` changed | refused: `VAE contract teacher_id does not match the declared bootstrap member` |

The two negative controls prove that the preflight loads the D5 bundle closure and hashes its
assets. Without them the passing preflight would be weak evidence, because `--check-config` does
not print the selected diffusion policy.

Reporting gap, not a defect: `RunConfigCheck` in `src/main.cc` pushes the standing, tracking,
vendor and VAE policies into its report but not `prepared.diffusion`. The bundle is loaded and
validated, but the check output does not show it. A four-line addition would close the gap. This
change was not made in this work.

## 9. Limitations

- No simulator engagement was run. Closed-loop behaviour of these three policies is `not tested`.
- No hardware was used. Hardware behaviour is `not tested` and `not authorized`.
- Model quality is `not_assessed`. Parity to PyTorch is not a performance claim.
- The VGK8 VAE records `user_confirmed_real_robot_validation: false`, unlike the deployed mixed
  VAE, which records `true`.
- The vendor gains are installed as trained. They are not validated on the robot.
- The simulated start still uses zero-filled history. The history-dropout arms were trained to
  tolerate absent history, but the controller encodes absent rows as raw-zero tokens with a clean
  mask. It is `unknown` whether that presentation matches the training dropout condition.
- The first three operator trials of these policies are analysed in
  [G6-LIVE-MEASUREMENT-20261011.md](G6-LIVE-MEASUREMENT-20261011.md): `vgk8-baseline` fell after
  34 s, `vgk8-dropout20` ran 41 s and was stopped by the operator with no fall, and
  `vgk8-dropout50` held 10.6 deg maximum tilt for 53 s and ended on a head-sensor stall.
  One trial each, so this is not a stability or quality result.
- The `len 340` motion-reference frames belong to the dormant reference-pair mode.

## 10. Next action

Run one bounded simulated engagement per policy to compare them, using the normal launcher. Each
run needs operator authorization, the 10-second window limit, and the existing stop rules.
