# X2 diffusion keyframe guidance — implementation and validation

Date: 2026-10-11 (+08).
Baseline: `main`, `ca1b3703d6308aed44637cb88c2099e5efb99888`.
Status: implementation complete; focused software checks and one simulation rehearsal pass.
Changes remain uncommitted. Simulation installation was authorized and completed on 2026-10-11 (+08).
No commanding runtime or hardware operation was started during installation.

## Implemented behaviour

- Start from standing. `a+8` opens the reference picker.
- Select the generated `r<id>` token and press Enter, as in the VAE picker.
- Display names can contain `0` or `1`; these remain stop keys, not selection digits.
- Standing keeps command ownership during selection and guided preparation.
- The selected reference conditions warmup and every actionable preparation request.
- The manager transfers ownership on the first accepted guided action.
- That receipt starts the reference clock at frame zero.
- Subsequent reference frames follow control ticks, independent of planner completion count.
- Fix full 135-channel state rows at offsets `+16` and `+30`; generate their 32-channel latents.
- Align horizontal position and yaw once. Preserve height and subsequent reference movement.
- Convert each target using the request's current measured position, yaw, and velocity context.
- Remove `+30` when its reference index is out of range.
- Request standing once when `+16` is out of range. Do not apply a near-stillness gate at that endpoint.
- Stop new planning at the endpoint; clear an unsubmitted pending request.
- During handover, only an already-valid guided plan can remain as the diffusion fallback.
- Clear guidance through the existing standby/reset/release path.
- Keep the unconditional `a+7` path available and separate.

## Code structure

| Component | Responsibility |
| --- | --- |
| `diffusion_guidance.{h,cc}` | Full-state reference validation, fixed alignment, rolling target selection |
| `diffusion_bundle.{h,cc}` and bundle tools | Optional hashed references bound to the frozen VAE cohort |
| `diffusion_numerics.{h,cc}` | One packing implementation; validated request mask used in all DDIM updates |
| `diffusion_runtime.{h,cc}` | Guidance engagement, clock, owned requests, old-result refusal, endpoint latch |
| `diffusion_controller_lane.{h,cc}` / backend | Selection before preparation and existing receipt/lifecycle bridge |
| `hardware_runtime.{h,cc}` / existing menu helpers | Standing admission, reference picker, preparation queue, standing endpoint request |

No new runner, plugin registry, task scheduler, or gradient engine was added.
Future velocity and position objectives can extend the guidance/request boundary.
Partial objectives must not be represented as complete-state hard constraints.
Loaded model identity remains separate from the request's guidance mode.
Planner payload version is now 2. Controller and worker must use the same version.

The source VAE motion table contains only joint values and anchor orientation.
The new optional references contain full root/body pose and velocity data from original motion NPZ files.
Non-bootstrap members embed their exact original contract text.
Its digest must match that member in the unchanged source VAE descriptor.
All references use the same frozen model and tracked-body order.
The loaded action contract, gains, decoder, normalization statistics, and tensor widths do not change.

## Software validation

Evidence: [full build and focused tests](../keyframe-guidance-evidence/build-tests.log).
Monitor #51 process exit: 0. Docker attach/container exit: 0/0.
The complete ROS/AimDK controller and sibling planner worker built successfully.

| Check | Result |
| --- | --- |
| `policy_manager_tests` | PASS |
| `hardware_logic_tests` | PASS |
| `diffusion_numerics_tests` | PASS |
| `diffusion_guidance_tests` | PASS |
| `diffusion_runtime_tests` | PASS |
| Bundle fixture tests | PASS, 217 checks |
| Reference export tooling | PASS, 44 checks in the component gate |
| Bundle tooling | PASS, 919 checks in the component gate |
| Read-only DeepSeek Flash/high follow-up review | No P0/P1 findings; remaining P2 notes concern unsupported/theoretical inputs and comments |

The numerics suite uses an instrumented denoiser to check all 20 calls.
It checks fixed-state IDs, exact restored state values, and unknown future latent IDs.
The original unguided packing also passed a byte comparison against the baseline implementation.
Real-asset oracle checks were not included in the short numerics CTest invocation.
The separate real-worker probe below uses the actual model bytes.

Built controller SHA-256:
`3d7b0d0e075497a32e7b565089035df256f0bee4da95c54aa4e0a0665f0c8be7`.
Built worker SHA-256:
`68961ad657268bf13f6d641aa4cc3d9760559277a722d973940c27ddf4bc1c73`.

Source snapshot: [hash manifest](../keyframe-guidance-evidence/source-sha256.json).
Executable source matches that frozen build snapshot.
Build and probe containers were removed by exact container ID.
No shared build/install path was changed.

## Real artifacts and GPU probe

Evidence: [reference export](../keyframe-guidance-evidence/real-export.log),
[real worker/lane probe](../keyframe-guidance-evidence/real-probe.log).
Monitor #55 process exit: 0. Probe result: 0 failures. Docker attach/container exit: 0/0.

- All eight `vgk000`–`vgk007` references exported from digest-matched original NPZ files.
- All eight loaded through the C++ bundle and guidance loaders.
- Seven references belong to non-bootstrap members of the same VAE cohort.
- Two-keyframe real GPU request: 15.664 ms in this probe.
- One-keyframe real GPU request: 14.461 ms in this probe.
- Fixed state rows were exact in the completed real-model plans.
- Future latents remained generated.
- Real guided zero-fill warmup passed.
- Warmup and preview did not start the reference clock.
- First accepted guided receipt committed `t0=2`.
- The worker closed and was reaped.

The probe supplies constructed sensor input and a coherent synthetic snapshot packet.
It runs no physics. These latency values are single probe measurements, not live control timing.
The endpoint probe jumps directly to tick 298.
The endpoint latch passes, while the old plan reports `plan_exhausted` as expected after that jump.
This does not establish standing handover in physics.

Private candidate bundle:
`/tmp/x2-keyframe-guidance-20261011T1648+0800/guided-vgk8-dropout50`.
Its descriptor SHA-256 is
`4498c94c64592eff1a31f1b40730bf2f418772f9b5b83ac8803aba82b899b371`.
A contained copy also exists in this validation directory's `private-policy-store/`.
Neither candidate was installed during the validation trials. The normal store installation is recorded below.

## Simulation rehearsal

Monitor #59 process exit: 0. Docker attach/container exit: 0/0.
Result: PASS for standing-to-guided-to-standing behaviour in this single trial.
Evidence: [controller log](../keyframe-guidance-evidence/live-controller.log),
[trial summary](../keyframe-guidance-evidence/live-summary.txt),
[recording analysis](../keyframe-guidance-evidence/live-analysis.json).

Selected motion: `vgk007`, 312 frames at 50 Hz; picker token `r33`.
No unconditional `a+7` request was sent.
Standing continued during the guided preparation.

| Event | Exact machine epoch | Time (+08) |
| --- | --- | --- |
| Standing took ownership | `1791712971.944332558` | 18:02:51.944 |
| Guided diffusion took ownership | `1791712974.024190001` | 18:02:54.024 |
| Standing resumed at the guided endpoint | `1791712980.325089033` | 18:03:00.325 |

Guided ownership lasted 6.301 s.
Selection to resumed standing took 6.469 s, within the 10-second guided window.
There was one `guidance_menu_select` and one `guidance_endpoint_handover` event.
No fall guard triggered. The only latch was `operator_stop`, after standing resumed.
The exact owned controller, simulator, Xvfb, timer, and container were cleaned up.

Timing scope:

- The recorded `inference_seq` span gives 46.426 accepted commands/s in this resource-limited trial.
- This is below the configured 50 Hz target. No timing tuning was performed.
- The maximum sampled action age was 98.166 ms. It is an age sample, not inference latency.
- Maximum sampled pelvis tilt was 20.589 degrees. This single trial establishes no stability or tracking-quality result.
- The live log does not record each request's target mask. The `+30` removal is proved by focused tests and the real one-target worker probe.

One nominal guided engagement occurred. No nominal motion trial was repeated.
The independent timer bounded guided preparation plus active execution below 10 seconds.
Standing startup and simulator readiness had separate bounded deadlines.

Pre-command setup failures are preserved under the private validation directory:

- GPU image contained inherited channel files; isolation refused before simulator/controller start.
- Temporary profile path was prohibited; controller refused before accepting commands.
- Policy symlink escaped the private store; publisher-free preflight refused before simulator start.

The corrected rehearsal used the known clean image, a private profile copy, and contained policy files.
It did not modify the shared container, simulator, installed controller, or installed policies.

## Simulation installation

User authorization: 2026-10-11 (+08), after the implementation handoff.
Installed at 19:13 (+08). Read-only launcher and simulation-mode preflight pass.
Evidence: [installation manifest](../keyframe-guidance-evidence/installation/manifest.json),
[final verification](../keyframe-guidance-evidence/installation/final-verification.log).

- Shared container: `x2-humble`.
- Controller: `/home/dev/ws/install/x2_rl_deploy_controller/lib/x2_rl_deploy_controller/x2_rl_deploy_controller`.
- Matching planner worker is installed beside it.
- Installed binaries are byte-identical to the validated build hashes listed above.
- Host install mirror `/home/agiuser/gpu-runtime/x2-install/` carries the same pair.
- Previous files remain beside both pairs with suffix `.pre-keyframe-20261011T191347+0800`.
- Named bundle: the eight references are declared in the existing store bundles
  `config/rl_model/vgk8-baseline/` and `config/rl_model/vgk8-dropout50/`. Their denoiser,
  encoder, decoder, statistics, motion, and action-contract files are unchanged.
- All eight reference hashes and all core asset hashes match the validated candidate.
- `--list-policies` reports both bundles as valid.
- Publisher-free simulation preflight reports `config check: PASS`, `command readiness: allowed`, and `launch mode simulation: eligible`.
- No controller process was started or stopped. No simulator or hardware operation occurred.

## Policy-name consolidation

The separate name `guided-vgk8-dropout50` held no different learned model.
Its descriptor differed from `vgk8-dropout50` only by the `guidance_references` list.
The user asked to keep the original names.
The references were therefore moved into the existing bundles, and the duplicate name was removed.

Evidence: [consolidation log](../keyframe-guidance-evidence/consolidation/preflight.log),
[baseline preflight](../keyframe-guidance-evidence/consolidation/baseline-preflight.log),
[reference validation test](../keyframe-guidance-evidence/consolidation/reference-validation.log).
Backups of the two original descriptors are in
`logs/diagnostics/keyframe-policy-consolidation-20261011T194623+0800/`.

- `vgk8-dropout50`: descriptor unchanged except the added reference list; assets unchanged.
- `vgk8-baseline`: descriptor unchanged except the added reference list; assets unchanged.
- Removed `guided-vgk8-dropout50` from the source store.
- The cross-build mirror lists no `vgk8` bundle. No hardware policy bundle was created.
- A negative test copies `vgk8-baseline` to a temporary policy directory and changes one byte of
  `references/vgk007.json`. The loader then refuses with
  `guidance_references[7] declared sha256 does not match the bytes actually loaded`.
  This proves that the reference bytes are verified at load time.
- A running controller keeps the bundle it loaded at startup. A controller that loaded
  `vgk8-baseline` before this change must restart to see the references.

Inside the simulation container, from `/work/x2_docker`:

```bash
./start_controller.sh --simulation \
  --config x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion_gpu.yaml \
  --tracking-policy vgk8-baseline
```

With the usual simulator/harness running, use `2` and wait for JOINT_DEFAULT completion.
Then engage standing with `a+3`, open the picker with `a+8`, and select an `r<id>` token plus Enter.
Token `r33` selects the validated `vgk007` clip.

## Limits and next action

Software implementation, the single rehearsal, and simulation installation are complete.
Physical tracking quality and stability are not established. The 50 Hz timing target was not met in the isolated trial.
The user can now try the feature through the normal simulation launcher.
Hardware, model training, gain changes, Git commit, and push remain outside this work.

Sources: [approved plan](../../docs/plan/PLAN-diffusion-keyframe-guidance.md),
[delegated component boundaries](KEYFRAME-GUIDANCE-SCOPE-20261011.md),
[final source review](../keyframe-guidance-evidence/review.md).
