# Review — keyframe-guidance follow-up (baseline `ca1b370`, primary checkout, read-only)

Scope of this pass: the four findings from the previous review, the new cohort-association feature, and
the menu selection/admission change. I read the current diffs of `diffusion_bundle.{h,cc}`,
`diffusion_guidance.{h,cc}`, `diffusion_runtime.{h,cc}`, `diffusion_controller_lane.cc`,
`hardware_runtime.{h,cc}`, `runtime_policy_logic.{h,cc}`, the bundle/guidance tooling and the tests.
I also read the parent's evidence artifacts. I ran no build, test, or edit.

## Review

### Correct

1. **Previous P2 (ClearGuidance ordering) is resolved.** `src/diffusion_controller_lane.cc:530-536`
   now runs `impl.owner.EndGuidance(nullptr)` (line 533) before it clears the lane-owned
   `selected_reference` / `selected_alignment`. That matches the sibling paths: `Standby` calls
   `owner.Standby` first, and `Release` calls `owner.Release` first. The owner's borrowed pointer
   can no longer outlive the table it points to on this path.
2. **Previous P2 (endpoint pending request) is resolved.** `src/diffusion_runtime.cc:3230-3236`: the
   endpoint branch sets `state.guidance_endpoint_reached = true` and now also clears
   `state.has_pending` (line 3235) before `Consume` can submit it. Only a request already in flight
   can still complete. No unguided request is built after the latch.
3. **Previous P2 (stale a+8/ACTIVATE contract) is resolved.** `diffusion_runtime.h:121-137` now maps
   a+8 to the reference menu, the `ACTIVATE` enumerator and `kDiffusionExplicitActivationKey` are
   removed, and a repo-wide search finds no remaining `ACTIVATE` reference. No dead producer or
   consumer remains.
4. **Previous P2 (display id used as a path) is resolved on both sides.** The C++ descriptor parser
   enforces a plain file-name token (`IsDisplayId`, `src/diffusion_bundle.cc:517-527`;
   `ParseGuidanceReferences`, `:532-566`), and the Python tool enforces the same alphabet and the
   same `.`/`..` exclusion (`guidance_reference.validate_display_id`, called at
   `build_bundle.py:449-451`). Tests cover it: `guidance_id_traversal` in `diffusion_bundle_tests.cc`,
   and "refuse a path-traversal display id" plus "a refused display id must not create a file" in
   `test_guidance_reference.py`.
5. **Cohort association (new) is sound.** Any cohort member may now supply a reference, and the
   binding is exact:
   - `LoadGuidanceReferences` resolves each table against its own member: bootstrap -> the bundle
     contract; non-bootstrap -> the embedded contract, with `teacher_id` == table member,
     `model_id` == `task.vae_identity`, and the bootstrap body order (`src/diffusion_guidance.cc:365,
     407-421`). Then `ParseGuidanceReference` binds the table's member id, source-motion digest and
     body list to that binding.
   - The closure binds the embedded bytes to the UNCHANGED source descriptor before the table is
     accepted: `member_id` must equal the declaration, a non-bootstrap table must embed its contract,
     and SHA-256(embedded) must equal that member's `files["contract.json"].sha256`
     (`src/diffusion_bundle.cc:568-600, 1114-1180`). A foreign member fails at `:1171-1176`.
   - `task.vae_identity` is a valid shared-model key: `ValidateVaeContract` already forces the loaded
     contract's `model_id` to equal it (`src/diffusion_bundle.cc:723`), and the VAE loader forces all
     cohort member contracts to share one model id (`src/policy_loader.cc:237`).
   - Real-data cross-check (read-only): all eight `config/rl_model/vgk-8t-8192-cov-nc/vgk*/contract.json`
     files declare the same `model_id` (`5773e657…`), the same `tracked_bodies`, and the same
     `tracked_body_indices` (`0,2,4,…,31`). Each lowercase `provenance.motion_sha256` equals the
     matching exported table's `source_motion_sha256` (vgk000: `d909e29b…`), and the real
     export + `build_bundle` run accepted 8 references of which 7 are non-bootstrap
     (`real-export.log`, `REAL_REFERENCE_BUNDLE_RC=0`).
6. **Menu selection/admission is coherent with the generated tokens.**
   `PrintGuidanceReferenceMenu` prints `VaeMemberRid(index)` and resolves with
   `ParseVaeMemberRid(token, guidance_references_.size(), &index, …)`
   (`src/hardware_runtime.cc:3810, 3824`). Tokens are `r` + base-7 digits in `{3..9}`
   (`src/vae_tracking_adapter.cc:119-131`), and the shared byte table reserves `0`/`1` for stop and
   never returns them as id bytes (`src/runtime_policy_logic.cc:224-235`). So a cohort whose ids
   contain `0`/`1` (for example `vgk000`, `vgk001`) is still selectable, and no token collides with a
   stop or mode key. The commit range-checks the index against the list before use, and the
   standing-only admission (open and again on the owner thread) is unchanged.
7. **Container evidence supports the change set.** `/tmp/x2-keyframe-guidance-20261011T1648+0800/build-tests.log`
   records 5 of 5 ctest suites passed (`policy_manager`, `hardware_logic`, `diffusion_numerics`,
   `diffusion_guidance`, `diffusion_runtime`), the bundle suite "all passed (217 checks)", and a
   successful ROS controller and planner-worker build (`GUIDANCE_BUILD_TEST_RC=0`).

### Fixed

None. This is a read-only review, so I changed nothing.

### Finding: P2 — the exporter trusts the member's NPZ body mapping; the table carries names only

Location: `tools/diffusion_d5/export_guidance_reference.py` (uses
`binding.body_indices` for `world_motion.load_reference_frames`) and
`tools/diffusion_d5/build_bundle.py:413-417` (compares `body_names` only).

Evidence: the reference table stores `body_names`, never the source NPZ indices. The loader can only
compare names (`src/diffusion_guidance.cc:411-421`). A cohort member contract whose 20 `tracked_bodies`
names match but whose `tracked_body_indices` order differs would therefore produce a table with the
wrong source bodies in the D5 slots, and every later check (names, digest, cohort binding) would still
pass. This is hardening, not a live defect: the eight real cohort contracts all use
`0,2,4,6,8,10,12,15,17,19,20,21,22,24,26,27,28,29,30,31`.

Smallest fix: in `_resolve_guidance_binding`, reject a non-bootstrap member whose
`body_indices != bootstrap.body_indices`.

### Finding: P2 — hex-digest case is normalised in the tooling but compared exactly in the loader

Location: `src/diffusion_guidance.cc` (`ExtractGuidanceBinding` stores
`provenance.motion_sha256` as written; `ParseGuidanceReference` compares it with `!=`) versus
`guidance_reference.py` (`binding_from_contract` and `validate_document` lowercase both sides).

Evidence: a member contract with an uppercase `provenance.motion_sha256` would pass
`build_bundle.py` (Python lowercases both sides) and would then be refused at adoption with
"source_motion_sha256 does not match the selected member contract". The real contracts are lowercase,
so this is theoretical today.

Smallest fix: lowercase the digest in `ExtractGuidanceBinding` (the descriptor path already uses
`Lowercase`).

### Finding: P2 — one stale comment about what the a+8 menu lists

Location: `include/x2_rl_deploy_controller/hardware_runtime.h` (`guidance_references_` member comment:
"The a+8 menu lists their display ids …").

Evidence: the picker lists the generated `r<id>` tokens and shows the display id only as a label
(`src/hardware_runtime.cc:3810`). Cosmetic only; the README files also do not mention the token form.
Smallest fix: reword the comment.

### Merge verdict: OK WITH NOTES

No P0 and no P1 finding. All four previous findings are resolved with source proof. The new
cohort-association rules are enforced at both the closure and the guidance boundary, and they agree
with the tooling. The remaining three findings are P2 and report-only.

## Scope of evidence and limits

- Source review only for the C++ behaviour I re-inspected: I ran no build, no test, and no edit.
- The container log and the real export/build log are the parent's artifacts. I read them but did
  not reproduce them. The real guided bundle was not loaded through the closure or the guidance
  loader: `build-in-container.sh:21` runs the bundle suite without its optional extra-closure
  argument, so the real 8-member association is evidenced by the build-side `RC=0`, the real
  contract inspection, and the synthetic two-member cohort fixture.
- `not tested` by me: real-model inference, any simulated engagement, and all physical behaviour.
- The `diffusion_numerics_tests` ctest run takes 0.03 s, so the real-asset numeric oracle checks stay
  outside that run (they need external ONNX assets). That matches the earlier scope, not a regression.