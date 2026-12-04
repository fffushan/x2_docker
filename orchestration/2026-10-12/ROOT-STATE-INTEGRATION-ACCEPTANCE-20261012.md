# Estimator integration: parent acceptance record

Date: 2026-10-12 13:29 (+08).
This record supplements `ROOT-STATE-INTEGRATION-IMPLEMENTATION-20261012.md`.
Baseline commit: `46907d2`. This record accompanies the completed integration commit.

## Method

The parent reads the three implementation handoffs and three review results.
All delegated stages use `ds-oc/deepseek-flash:high` in the primary checkout.
The parent repeats focused tests and checks current source hashes.
The parent builds the current controller and planner worker for aarch64.
No test uses the robot.

## Integrity

The frozen packer, diffusion runtime, bundle loader, types, and default hardware config match the baseline bytes.
The parent records 137 source, test, and config hashes in `root-integration-validation-20261012/parent-source-sha256.txt`.
The aarch64 source hashes match before and after the build.
The current build artifacts differ from the earlier installed controller.
No installation, release generation, deployment, or push occurs.

## Results

| Check | Result | Scope |
| --- | --- | --- |
| Final independent review | No P0/P1; one rare P2 failure-latch race | Source inspection only |
| Parent focused C++ suites | 19/19 pass; 5.08 s | x86 software |
| Kinematics reference checks | 7/7 pass; header and 14-case fixture current | Model parity, not physical geometry |
| Node input validity | 36/36 pass | Synthetic inputs |
| Launcher mock | 40/40 pass | Process start, signal, self-exit, skip paths |
| Replay harness mock | 19/19 pass | Exit propagation and non-login shell |
| Package helper tests | PPO, VAE v2/v3, and D5 pass | Declared closure and containment |
| D5 package mock | Pass | Asset paths, hashes, manifest, explicit hardware config gate |
| Estimator watchdog | 9/9 pass; monitor 63 exit 0 | Shortened delays in isolated container |
| Final estimator replay | 50.00 Hz; monitor 66 exit 0 | Runtime node versus offline filter |
| Aarch64 target build | Controller and worker pass; monitor 69 exit 0 | Release optimization; build artifacts only |
| Aarch64 launch-source matrix and dependency check | 6/6 expected exits; monitor 70 exit 0; no missing or forbidden dependencies | Real existing bundles; no controller engagement |
| Full release verification | Not run | Requires release generation authorization |
| Integrated guided hardware engagement | Not run | Operator physical test remains separate |

The replay position RMS difference is 0.0154 m.
The replay velocity RMS difference is 0.0068 m/s.
These differences compare two filter implementations, not measured ground truth.
The fast-motion maximum remains timing-sensitive; no repeatability claim follows.

Aarch64 build hashes:

| Artifact | SHA-256 |
| --- | --- |
| Controller | `5e1e1e7bd7bdf5503d4563a5cbae26ef4237ac35a3db086ae40034c67bcb0340` |
| Planner worker | `6004904aaac25891c2410673d574fb8463d644fe7d8e4a661067bb0f144dcb10` |

## Established

The launcher starts the estimator for the explicit root-state config and stops its owned child.
The provider checks current sensor age, receipt age, stamp order, future stamps, and diagnostics expiry.
The controller constructs all 135 world-state values from estimator, IMU, and named hinge data.
IMU means inertial measurement unit.
The controller computes 20 tracked body positions and velocities in C++.
Hardware D5 requires explicit hardware state and lane declarations.
Simulation state cannot authorize hardware operation.
Both entry paths check readiness when the config requires it.
State loss cancels preparation or requests standing through the manager.
Cancelled preparation cannot promote itself after state recovery.
A fresh request survives old preparation and standby operations.
Hardware guidance maps reference height onto the measured relative origin.
Simulation keeps its earlier absolute reference-height alignment.
The release helper copies the complete declared D5 asset closure. It does not enable the policy.

## Open items

1. A rare failure path can fault a newer preparation between its identity check and fault latch.
   The reviewer classifies this as P2. The affected episode can require a restart.
2. Relative height has no absolute source or measured drift bound.
   Acceleration bias and attitude error remain physical limitations.
3. The integrated guided hardware path has no end-to-end execution evidence.
4. Hardware command cadence and estimator sensor age during engagement remain unmeasured.
5. Full release verification remains untested; no installable package exists for this integration.
6. The real-model integration suite needs its external numerical oracle fixture and remains unrun here.

## Operational status and next action

Software implementation is complete within the recorded scope.
The parent accepts the implementation with the open items above.
All six arm64 offline checks return the expected exit codes.
Both arm64 executables resolve all required libraries. Neither executable loads a forbidden library.
Hardware readiness and physical policy quality remain not measured.
The operator authorizes the completed integration commit on 2026-10-12 (+08).
The operator explicitly refuses aarch64 release generation for this action.
Deployment and robot operation require their own explicit authorization.
No runtime defaults, gains, or filter tuning change outside the integration scope.

Evidence lives under `orchestration/root-integration-validation-20261012/`.
The prose follows controlled-English rules; no approved-word dictionary is available for certification.
