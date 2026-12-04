# Orchestration records — index

Historical records of the X2 controller work: gate briefs, acceptance records, reports, reviews
and run logs. One folder per date. Design and plan documents are kept in
[`docs/plan/`](../docs/plan/); this folder holds the record of what was done.

Reorganised on 2026-10-17. Nothing here is code: no record is read by a build, a test or a config.

## How to read this folder

- **Date folder.** The date is the `YYYYMMDD` in the file name when the name carries one.
  Otherwise it is the date the document states for itself. Nine documents give no unambiguous
  date of their own; those are dated from the Git commit that added them and are marked
  *(inferred)* below.
- **Evidence stays at the top level.** Recorded run artefacts keep their directory names here,
  next to the date folders, and each record links to its own evidence. `g1a-baseline/` must not
  move: `tests/` in the controller `CMakeLists.txt` reads
  `g1a-baseline/canonical-command-stream.csv` by path.
- **Designs and plans live in `docs/plan/`** — see the second table for which, and why.

## Records by date

| Date | Record | Subject |
| --- | --- | --- |
| 2026-10-09 | [G0-ACCEPTANCE.md](2026-10-09/G0-ACCEPTANCE.md) *(inferred)* | Gate G0 accepted: the policy runner and the ownership seam. |
| 2026-10-09 | [G1-MEASURE-PRELOAD.md](2026-10-09/G1-MEASURE-PRELOAD.md) | Startup preload cost of the three 98.7 MiB D5 weight files. |
| 2026-10-09 | [G1-RECON.md](2026-10-09/G1-RECON.md) *(inferred)* | Read-only reconnaissance for gate G1, before the four source runners. |
| 2026-10-09 | [G1A-ACCEPTANCE.md](2026-10-09/G1A-ACCEPTANCE.md) | Gate G1a accepted: the command path made observable and drivable offline. |
| 2026-10-09 | [G1B-ACCEPTANCE.md](2026-10-09/G1B-ACCEPTANCE.md) *(inferred)* | Gate G1b accepted: the four source runners behind the seam. |
| 2026-10-09 | [G3A-ACCEPTANCE.md](2026-10-09/G3A-ACCEPTANCE.md) | Gate G3a writer record: ORT engine factory and D5 startup preload. |
| 2026-10-09 | [REVISION-BRIEF.md](2026-10-09/REVISION-BRIEF.md) | G0 revision brief: repair the review blockers, then rerun. |
| 2026-10-09 | [REVISION2-BRIEF.md](2026-10-09/REVISION2-BRIEF.md) | G0 revision 2 brief: four new blockers from review round 2. |
| 2026-10-09 | [handoff.md](2026-10-09/handoff.md) *(inferred)* | G0 revision 2 writer handoff: status and file hashes. |
| 2026-10-10 | [CONTAINER-BUILD.md](2026-10-10/CONTAINER-BUILD.md) | The branch builds under ROS Humble / ament in a container; one pre-existing suite failure. |
| 2026-10-10 | [DIFFUSION-VALIDATION-20261010.md](2026-10-10/DIFFUSION-VALIDATION-20261010.md) | Tasks and method for validating the D5 zero-fill simulation path. |
| 2026-10-10 | [DIFFUSION-VALIDATION-RESULT-20261010.md](2026-10-10/DIFFUSION-VALIDATION-RESULT-20261010.md) | Final disposition: software checks pass, the live D5 handover gate fails. |
| 2026-10-10 | [FLAKE-SWEEP.md](2026-10-10/FLAKE-SWEEP.md) | Flake sweep of every offline suite after the G3c fix. |
| 2026-10-10 | [G1-LIVE-SMOKE.md](2026-10-10/G1-LIVE-SMOKE.md) | First live simulator run of the refactored controller (gate G1). |
| 2026-10-10 | [G2-BRIEF.md](2026-10-10/G2-BRIEF.md) *(inferred)* | Gate G2 brief: the VAE runner, the manager-owned release, and a+6 routing. |
| 2026-10-10 | [G2-ACCEPTANCE.md](2026-10-10/G2-ACCEPTANCE.md) | Gate G2 accepted: VAE runner and manager-owned harness release, reduced scope. |
| 2026-10-10 | [G2B-BRIEF.md](2026-10-10/G2B-BRIEF.md) *(inferred)* | Gate G2b brief: the runtime adopts the manager. |
| 2026-10-10 | [G2B-HANDOVER.md](2026-10-10/G2B-HANDOVER.md) | Gate G2b handover: a live 25 Hz VAE regression keeps the gate open. |
| 2026-10-10 | [G3A-BRIEF.md](2026-10-10/G3A-BRIEF.md) *(inferred)* | Gate G3a brief: ORT engine factory with a config-selected provider. |
| 2026-10-10 | [G3A-ACCEPTANCE-PARENT.md](2026-10-10/G3A-ACCEPTANCE-PARENT.md) | Gate G3a parent acceptance: factory, provider selection and startup preload. |
| 2026-10-10 | [G3B-BRIEF.md](2026-10-10/G3B-BRIEF.md) *(inferred)* | Gate G3b brief: the D5 runner behind the seam. |
| 2026-10-10 | [G3B-ACCEPTANCE.md](2026-10-10/G3B-ACCEPTANCE.md) | Gate G3b writer record: the D5 runner behind the seam. |
| 2026-10-10 | [G3B-ACCEPTANCE-PARENT.md](2026-10-10/G3B-ACCEPTANCE-PARENT.md) | Gate G3b parent acceptance: the D5 runner behind the seam. |
| 2026-10-10 | [G3C-BRIEF.md](2026-10-10/G3C-BRIEF.md) *(inferred)* | Gate G3c brief: close the two G3b verification gaps. |
| 2026-10-10 | [G3C-ACCEPTANCE-PARENT.md](2026-10-10/G3C-ACCEPTANCE-PARENT.md) | Gate G3c parent acceptance: both gaps closed, plus a flaky test. |
| 2026-10-10 | [G6-SOFTWARE-HANDOVER.md](2026-10-10/G6-SOFTWARE-HANDOVER.md) | Gate G6 software validation and handover; diffusion live startup untested. |
| 2026-10-10 | [PLAN-REVIEW.md](2026-10-10/PLAN-REVIEW.md) | Review of the runner/ownership plan; names the G2b design defect. |
| 2026-10-10 | [SIM-EQUIVALENCE.md](2026-10-10/SIM-EQUIVALENCE.md) | Behaviour equivalence measured: method, noise floor and pass criterion. |
| 2026-10-11 | [DIFFUSION-RUNNER-STRUCTURE-REVIEW-20261011.md](2026-10-11/DIFFUSION-RUNNER-STRUCTURE-REVIEW-20261011.md) | Read-only structure review of the D5 diffusion runner before new features. |
| 2026-10-11 | [G6-LIVE-MEASUREMENT-20261011.md](2026-10-11/G6-LIVE-MEASUREMENT-20261011.md) | First synchronous-manager numbers: 49.98 Hz accepted, 1.7 ms median tick. |
| 2026-10-11 | [KEYFRAME-GUIDANCE-SCOPE-20261011.md](2026-10-11/KEYFRAME-GUIDANCE-SCOPE-20261011.md) | Keyframe guidance delegation boundaries: approved feature and seam ownership. |
| 2026-10-11 | [KEYFRAME-GUIDANCE-IMPLEMENTATION-20261011.md](2026-10-11/KEYFRAME-GUIDANCE-IMPLEMENTATION-20261011.md) | Keyframe guidance implemented, with one simulation rehearsal. |
| 2026-10-11 | [LEVEL1-ROOT-STATE-ESTIMATOR-20261011.md](2026-10-11/LEVEL1-ROOT-STATE-ESTIMATOR-20261011.md) | Level 1: the planar root-state EKF checked against synthetic ground truth. |
| 2026-10-11 | [LEVEL2-ROOT-STATE-PACKAGING-20261011.md](2026-10-11/LEVEL2-ROOT-STATE-PACKAGING-20261011.md) | Level 2: history tokens from recorded data, and one open design decision. |
| 2026-10-11 | [ROOT-STATE-INTEGRATION-STAGE-A-20261011.md](2026-10-11/ROOT-STATE-INTEGRATION-STAGE-A-20261011.md) | Stage A of the hardware root-state integration: implementation and evidence. |
| 2026-10-11 | [ROOT-STATE-SOURCE-AUDIT-20261011.md](2026-10-11/ROOT-STATE-SOURCE-AUDIT-20261011.md) | Which robot topics can supply the D5 root state; capture analysis and probes. |
| 2026-10-11 | [VGK8-DIFFUSION-BUNDLES-INSTALL-20261011.md](2026-10-11/VGK8-DIFFUSION-BUNDLES-INSTALL-20261011.md) | Three VGK8 diffusion bundles built, installed and load-verified. |
| 2026-10-12 | [CTRLC-ROBOT-DIAGNOSIS-20261012.md](2026-10-12/CTRLC-ROBOT-DIAGNOSIS-20261012.md) | Why the controller did not shut down on Ctrl+C on `.132`. |
| 2026-10-12 | [CTRLC-REPAIR-ROBOT-VALIDATION-20261012.md](2026-10-12/CTRLC-REPAIR-ROBOT-VALIDATION-20261012.md) | Ctrl+C repair on hardware: pass on `.132`, blocked on `.234` by a vendor publisher. |
| 2026-10-12 | [D5-HARDWARE-OBSERVE-ONLY-20261012.md](2026-10-12/D5-HARDWARE-OBSERVE-ONLY-20261012.md) | D5 hardware package built, deployed and run observe-only on `.234`. |
| 2026-10-12 | [D5-READINESS-REFUSAL-234-20261012.md](2026-10-12/D5-READINESS-REFUSAL-234-20261012.md) | Why `.234` refuses the D5 guidance request: the estimator reports `ready:false`. |
| 2026-10-12 | [RECEIVE-DEBUG-DEPLOY-20261012.md](2026-10-12/RECEIVE-DEBUG-DEPLOY-20261012.md) | Receive-stall debug controller deployed to both robots; neither starts a controller. |
| 2026-10-12 | [RECEIVE-DIAGNOSTICS-LOG-ONLY-20261012.md](2026-10-12/RECEIVE-DIAGNOSTICS-LOG-ONLY-20261012.md) | The 1 Hz receive-diagnostics line moved from the console to the log. |
| 2026-10-12 | [ROOT-STATE-INTEGRATION-ACCEPTANCE-20261012.md](2026-10-12/ROOT-STATE-INTEGRATION-ACCEPTANCE-20261012.md) | Parent acceptance of the hardware D5 root-state integration. |
| 2026-10-12 | [ROOT-STATE-INTEGRATION-IMPLEMENTATION-20261012.md](2026-10-12/ROOT-STATE-INTEGRATION-IMPLEMENTATION-20261012.md) | Implementation handoff for the hardware D5 root-state integration. |
| 2026-10-12 | [ROOT-STATE-INTEGRATION-STATUS-20261012.md](2026-10-12/ROOT-STATE-INTEGRATION-STATUS-20261012.md) | Status check of that integration, from source inspection and software tests. |
| 2026-10-12 | [SENSOR-WATCHDOG-ACCEPTANCE-20261012.md](2026-10-12/SENSOR-WATCHDOG-ACCEPTANCE-20261012.md) | Sensor-watchdog repair: software acceptance, 10/10 suites pass. |
| 2026-10-12 | [UWB-AUTHORITY-IMPLEMENTATION-20261012.md](2026-10-12/UWB-AUTHORITY-IMPLEMENTATION-20261012.md) | UWB-authoritative position, and initialization readiness. |
| 2026-10-12 | [VGK8-ASSETS-INSTALL-132-20261012.md](2026-10-12/VGK8-ASSETS-INSTALL-132-20261012.md) | Eight-teacher VAE, diffusion baseline and dropout model installed on `.132`. |
| 2026-10-12 | [VGK8-ASSETS-INSTALL-234-20261012.md](2026-10-12/VGK8-ASSETS-INSTALL-234-20261012.md) | The same VGK8 assets installed on `.234`; offline checks only. |
| 2026-10-12 | [X2-CAPTURE-ESTIMATOR-20261012.md](2026-10-12/X2-CAPTURE-ESTIMATOR-20261012.md) | Recorder update and the estimator capture made on `.234`. |
| 2026-10-14 | [CHEST-IMU-SIM-VARIANT-20261014.md](2026-10-14/CHEST-IMU-SIM-VARIANT-20261014.md) | Torso (chest) IMU in the simulator: model patch, implemented and verified. |
| 2026-10-14 | [ESTIMATOR-IN-SIM-20261014.md](2026-10-14/ESTIMATOR-IN-SIM-20261014.md) | The root-state estimator in simulation: test bed and first results. |
| 2026-10-14 | [LK129-D5-BUNDLE-20261014.md](2026-10-14/LK129-D5-BUNDLE-20261014.md) | 129-D local-kinematic D5 bundle exported, built, installed and load-verified. |
| 2026-10-14 | [SIM-MEASURED-STATE-MODE-20261014.md](2026-10-14/SIM-MEASURED-STATE-MODE-20261014.md) | The `sim.measured_state: estimator` mode for D5 simulation launches. |
| 2026-10-16 | [FLOW-D5-LANE-BRIEF-20261016.md](2026-10-16/FLOW-D5-LANE-BRIEF-20261016.md) | Brief and review checklist for the D5 flow-matching lane, stages S1-S9. |
| 2026-10-16 | [FLOW-D5-LANE-IMPLEMENTATION-20261016.md](2026-10-16/FLOW-D5-LANE-IMPLEMENTATION-20261016.md) | The D5 flow-matching lane implemented, reviewed and accepted in software. |
| 2026-10-16 | [FLOW-D5-SIM-ENGAGEMENT-20261016.md](2026-10-16/FLOW-D5-SIM-ENGAGEMENT-20261016.md) | First vendor-simulator engagements of the D5 flow lane. |

## Design and plan documents, kept in `docs/plan/`

These three state a design and the work to be done. They are not evidence about work already
done, so they sit with the other plans instead of in a date folder.

| Date | Document | Subject |
| --- | --- | --- |
| 2026-10-09 | [G1-PLAN.md](../docs/plan/G1-PLAN.md) | The settled design of gate G1 and its G1a/G1b split. |
| 2026-10-10 | [G6-SYNCHRONOUS-PLAN.md](../docs/plan/G6-SYNCHRONOUS-PLAN.md) | The synchronous 50 Hz manager cycle, and the decisions that authorize it. |
| 2026-10-11 | [ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md](../docs/plan/ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md) | What the D5 controller consumes, and which estimator design the evidence supports. |
