# G6 — software validation and handover

Date: 2026-10-10 17:52 (+08).
Status: implementation complete; focused software validation passes.
Update: 2026-10-10 (+08). Primary checkout adoption and VAE rehearsal are verified below.
Diffusion live startup and timing remain untested.

## Code location

- Tree: `/home/agiuser/projects/x2_docker` (container `/work/x2_docker`).
- Branch: `fxy/g6-sync-20261010T165100+0800`, commit `2bcc49d203b9995b59d94975de8818ac7363e4ab`.
- This commit includes the preserved G2b patch plus G6 changes.
- The original runner-seam tree remains preserved. The G6 worktree was removed after its authorized commit.
- Prior primary launcher/plan edits remain in the named `pre-g6-main-checkout-20261010T1828+0800` stash.
- Primary-path build passed. The cache names `/work/x2_docker/x2_controller/x2_rl_deploy_controller`.
- Installed binary SHA-256: `b1494443e9a6cabe1da3a12334018b93c03183eed16446926e51b4ab099abbb9`.
- No push, hardware operation or PC2 deployment occurred.

## Implementation

- The manager calls standing, PPO, vendor and VAE inference synchronously.
- VAE acknowledgement advances accepted action/reference state within the same tick.
- Diffusion preparation remains in the background.
- Diffusion input construction, decoding and acknowledgement run in the manager tick.
- The existing denoising worker and planner scheduler remain unchanged. No 10 ms wait exists.
- The manager tries an eligible successor before computing the predecessor action.
- Failed successor output or invalid observation leaves the healthy predecessor running.
- A successful transfer does not compute a discarded predecessor action.
- A small entry hook applies previous-action seed and gain/pose blend before first successor inference.
- Committed activation remains separate. The entry hook does not activate diffusion.
- The successor's accepted action survives ownership commit and feeds the next observation.
- The blocking helper exists only in tests. No public controller/config switch was added.

Obsolete fast inference request/completion mailboxes were removed.
One-time fast-policy preparation threads remain. No separate fast inference loops were added.

## Parent validation

Private package build/install: `/tmp/g6int-build`, `/tmp/g6int-install` in `x2-humble`.
The package build completed in 34.1 seconds with exit 0.
One existing hardware test warning and an environment-prefix warning were visible; they were not repaired.

Seven existing suites pass, 0 failures, total 1.93 seconds:
`policy_manager_tests`, `hardware_logic_tests`, `command_path_tests`, `runner_tests`,
`diffusion_runner_tests`, `vae_runtime_tests`, `diffusion_runtime_tests`.

The canonical runner comparison passes. An independent command-path trace comparison also passes.
The baseline remains unchanged: SHA-256 `6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`.
The vendor fixture now maps the same physical measured pose by joint name.
The separate unequal-gain/distinct-pose handover test remains active.

The existing `x2_diffusion_integration_tests` exits 0 with zero failures.
It uses the real installed closure and accepted offline state fixture.
Its direct lane arm runs the real denoiser/encoder/decoder.
Its focused lifecycle and runner-backend arms use the existing deterministic planner fixture.
All tested workers close and are reaped. This is not a closed-loop simulator run.

Evidence:
- [package build and seven suites](../g6-evidence/parent-build-tests.log)
- [offline diffusion integration](../g6-evidence/parent-diffusion-integration.log)
- [final source patch](../g6-evidence/final-source.patch)

Two monitor setup attempts failed before compilation: `sh` rejected `pipefail`, then ROS setup rejected `nounset`.
The corrected explicit-bash command sources ROS before enabling `nounset`. The successful build is monitor #3.
The offline integration run is monitor #4. Neither earlier failure is a test result.

## Live VAE evidence and remaining work

The earlier 25 Hz run used G2b, not G6. A stale colcon CMake cache caused that mismatch.
`build_controller.sh` now clears the CMake cache and verifies the selected source directory.

Operator report: the rebuilt controller runs normally, as before.
Run `20261010T103030Z` records eight member selections and eight VAE-to-standing recovery handovers.
The retained sample buffer covers complete episodes for `vgk004` through `vgk007`.
Their accepted-action sequence rates are 50.058, 50.015, 49.924 and 50.017 Hz, respectively.
Earlier member samples are absent from the retained buffer. Events alone do not measure their cadence.
The final latch is `sensor_stale: head silent for 501 ms (limit 500 ms)`.
It occurs after all eight handovers. The reason for the missing sensor data is unknown.

Evidence: `x2_controller/x2_rl_deploy_controller/logs/hardware_runs/`:
- `events_20261010T103030Z.jsonl`
- `samples_20261010T103030Z.csv`
- `manifest_20261010T103030Z.json`

The diffusion runner is already manager-wired and offline-tested. Live diffusion behavior remains untested.
Its production backend currently requires `zero_fill`; it explicitly refuses `reference_pairs` until G4.
G4 remains paused. It does not block a zero-fill simulation test.
The current `a+7` path requests preparation and automatic accepted-action handover.
Activation occurs in `BeginOwnership`. Old instructions requiring `a+8` as the activation gate are superseded.

Before live diffusion qualification:
- Evidence repair is implemented and software-tested. See [final validation disposition](DIFFUSION-VALIDATION-RESULT-20261010.md).
- Coherent snapshot selftests and real-model offline integration pass. The live diagnostic snapshot check also passes.
- Real live manager timing is now measured: 49.98-49.99 Hz of accepted commands, p99 tick wall time
  3.5 ms, in the three operator trials of 2026-10-11. Predecessor continuity on a *failed* handover,
  first-action conditioning and the receipt/history rows stay unmeasured, and the operator **closed**
  them on 2026-10-11 as not required. See [G6 live measurement](../2026-10-11/G6-LIVE-MEASUREMENT-20261011.md).
- The first nominal attempt failed before controller startup. Its odometry readiness failure was not
  reproduced, and the item is **closed** as a single unreproduced event.
- The authorized corrected attempt passed transport checks and completed JOINT_DEFAULT, but a private harness predicate missed completion.
- The predicate polls events that are buffered until stop. It also cannot detect live faults from that file.
- Both private predicates now read existing console logs; 21 saved-log controls pass.
- The next approved nominal attempt accepted a+7 but never handed over within 9.038 s. It kept the predecessor and the harness.
- Source audit confirms a cached generation mismatch: manager D5 generation 3, cached prepare-input tag 2.
- No exact live fault reason was captured. The user authorized a minimal cached-tag repair.
- The cache now receives the exact manager-submitted observation; duplicate generation hints are removed.
- Monitor #8 private build and seven focused suites pass, including the cross-lane regression.
- Monitor #9 then tests the corrected binary. No D5 ownership appears in 387 post-request rows over 9.037 s.
- The internal preparation/fault cause remains unknown. Next proposed work is one existing-state diagnostic, not a longer trial.

G5 is fixed: the four action-watchdog callers in `hardware_runtime.cc` passed seconds to a
millisecond API, so the 100 ms limit could never be exceeded and the watchdog was dead in every RL
mode after the first accepted action. The call site now passes `safety_time::MonotonicTimeMs(now_ms)`
(the same monotonic milliseconds every other watchdog in the loop takes), `mark_action` uses the
typed conversion, and `tests/safety_time_tests.cc` reproduces the old arithmetic as a regression.
Validation: 10/10 suites including the safety seam (23 assertions), canonical command stream
byte-identical `6766acf6`, container exit 0, shared install updated to the fixed build
(`254cd11b…`, previous kept as `.pre-g5-20261011`). Consequence: an action gap above 100 ms in an RL
mode now latches `action_stale` and damping, with no clear path. That is the intended watchdog
behaviour and it must be expected in the next live trial; a warming D5 successor uses the
predecessor, so the transfer path does not create a gap.
Standing settle diagnosis, legacy key behavior, G4, TensorRT, hardware qualification and
faulted-runner recovery are all **closed** by decision on 2026-10-11 as not required. None is
implemented: there is no automatic runner recovery, the G4 reference bootstrap is absent and the lane
keeps `zero_fill`. The refactor owes nothing further. See
[G6 live measurement](../2026-10-11/G6-LIVE-MEASUREMENT-20261011.md).
The delegated validation phase is complete with software acceptance and live limitations.
No live diffusion action ran. No model, gain, G4, G5 or shared installed binary changed.
This source milestone includes the evidence/generation repairs and their validation records.
