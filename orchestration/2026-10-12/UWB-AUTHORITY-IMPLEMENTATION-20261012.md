# UWB-authoritative position and initialization readiness

Date: 2026-10-12 (+08).
Operator instruction: remove the frame-confidence gate and use UWB when IMU prediction disagrees.

## Implementation

- `analysis/root_state_estimator/planar_ekf.py` always applies finite UWB position updates.
- Large normalized innovation squared (NIS) is diagnostic only. No residual rejection or 25-fold covariance inflation remains.
- At each UWB update, root x/y becomes UWB x/y minus the current rotated sensor offset.
- IMU prediction continues between updates. Filter corrections still update velocity, bias, and frame rotation.
- The update uses Joseph covariance form, then maps covariance to the anchored position with UWB noise and frame-offset uncertainty.
- `root_state_kf_node.py` readiness requires initialized finite state/covariance and a genuinely integrated IMU sample.
- Frame-offset uncertainty is reported, not used as a readiness threshold.
- `--ready-psi-sigma` remains accepted for CLI compatibility but no longer gates readiness.
- Diagnostics identify the new readiness policy and position reference and count disagreements without rejecting them.
- Controller initialization/readiness, sensor freshness, diagnostic expiry, finite-field and timestamp checks remain active.
- Root-state YAML's `require_ready` remains true; only its explanatory comment changes. No C++ readiness bypass is added.

UWB is the selected position reference, not independently validated physical ground truth.
UWB does not provide measured root velocity or height. Its sensor offset and frame rotation remain estimated.
Position corrections can step at 1 Hz; their physical effect is not measured.

## Offline validation

One-off check outside the repository; no unit test is added or run.

- Python syntax and `git diff --check`: **PASS**.
- Deliberately wrong, overconfident prediction: NIS approximately **1,006,233**; UWB anchor applied exactly, no rejection/escape.
- **80-degree** frame uncertainty does not block readiness; missing integrated IMU and nonfinite state do.
- Duplicate, delayed, future, and nonfinite timestamps remain refused.
- Existing capture: **51,477 IMU rows**, **102 accepted UWB measurements**, including **19 high-NIS corrections**.
- Maximum sensor-offset-corrected anchor error: **8.88e-16 m**.
- Minimum covariance eigenvalue at updates: **1.22e-6**, finite and positive.
- Covariance escapes: **0**.
- Checked source bytes match local source.

First recorded-data check stops on inactivity timeout: repeated NPZ key access decompresses full arrays at each sample.
The diagnosed retry loads arrays once and finishes with monitor `91`, exit `0`. Failed output is preserved.
These checks establish implementation behavior only. They do not establish frame/velocity accuracy or physical readiness.

## Operational status

Local source remains uncommitted. Authorized deployment monitor `92` installs both Python
files on `.234` at `20:06:36 (+08)`, in the active release's `bin/estimator/` and the
standalone `/home/agi/xyfff/x2_policy_deploy/root_state_estimator/` directory.

Installed hashes:
- `planar_ekf.py`: `0f203ceb232c5f88dfcfbe78758c64c6d7a37e54d5a7ac2336b7a5c707f712fb`.
- `root_state_kf_node.py`: `73aad9f92f48420c7de236c1aa46d571de71a284cb1f174a4d7677c726c2db10`.

Remote syntax and hash checks pass. Original files are preserved under the release:
`.binary-history/uwb-authority-20261012T200636+0800/{release,standalone}/`.
Controller, planner worker, launcher, and root-state YAML stay unchanged.
No estimator or controller is active during deployment. No process or mode change is started.
`.132` is not updated. Hardware behavior remains not tested by this deployment.
The `.234` operator trial remains owned by the operator.

Deployment evidence: [uwb-authority-validation-20261012/deploy-234/](../uwb-authority-validation-20261012/deploy-234/).

Evidence: [uwb-authority-validation-20261012/](../uwb-authority-validation-20261012/).
Usage and limitations: [estimator README](../../analysis/root_state_estimator/README.md).
