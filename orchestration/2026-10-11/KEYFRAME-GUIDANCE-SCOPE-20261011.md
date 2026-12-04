# Keyframe guidance — delegation boundaries

Date: 2026-10-11 (+08).
Baseline: `main`, `ca1b3703d6308aed44637cb88c2099e5efb99888`.
Approved feature: [plan](../../docs/plan/PLAN-diffusion-keyframe-guidance.md).
Implementation topology: multi-seam; independent asset, numerical/runtime, and operator contracts.
Execution: serial component writers in the primary checkout, then integration-only writer and read-only review.
This preserves the operator's primary-checkout preference. No concurrent writers share this checkout.
All children use `ds-oc/deepseek-flash:high`. Child reports use managed workflow artifacts.

| Lane | Decision / edit boundary | Isolation / cwd | Focused gate | Durable handoff |
| --- | --- | --- | --- | --- |
| A: references | Full world-state reference schema, bundle loading/export, pure fixed alignment and target selection; new diffusion_guidance.{h,cc}, diffusion_bundle.{h,cc}, tools/diffusion_d5, corresponding small tests. No runtime, sampler, or UI edits. | Sole writer, /home/agiuser/projects/x2_docker | Reference fixture/export/load, boundary selection; report missing build links | Managed references.md; public types/API for B and C |
| B: planning core | State packing reuse, guided task/protocol, sampler mask, runtime conditioning, lane/runner preparation and first accepted action clock. diffusion_types/runtime/numerics/planner_worker/controller_lane/lane_backend/runner and their tests. No bundle/export or hardware UI edits. | Sole writer, same primary checkout, after A | Mask/noise IDs, unguided parity, serialized request, preparation/receipt clock | Managed planning-core.md; exact host-facing API for C |
| C: operator | Standing-only a+8 menu, selection admission, startup, endpoint standing request; hardware_runtime.{h,cc}, focused host/menu tests, README/help. No planner, guidance, or asset implementation edits. | Sole writer, same primary checkout, after B | Menu/ownership/endpoint logic; explicit handoff proof | Managed operator.md |
| I: integration only | Connect delivered component APIs and CMake target dependencies; fix interface/build-link omissions only. No independent redesign or new feature. | Sole writer, same primary checkout, after A/B/C | Prepare exact isolated build/test commands; short checks if practical | Managed integration.md |
| R: review | Read-only review of the feature diff against the approved plan; concrete current failures and avoidable complexity only. | Read-only, same primary checkout, after I | Source and focused test inspection; no build/run | Managed review.md |

Parent owns acceptance, full controller build, monitored long commands, trial budget, and publication.
No child may launch subagents, commit, push, install a binary, mutate a shared container, launch simulation, use remote GPUs, or edit NOW.md.
Short commands use 30 s; individual tests 60 s; focused suites 120 s. Ask the parent to manage longer jobs.
Do not rerun an unchanged timed-out command or inflate its timeout.
Keep model/gains/decoder/history/safety behaviour unchanged except for the approved task conditioning and menu/endpoint feature.
Preserve pre-existing untracked plan and structure-review documents. Do not reopen closed refactor items.
Escalate an incompatible public API or scope decision instead of editing another lane's component.
