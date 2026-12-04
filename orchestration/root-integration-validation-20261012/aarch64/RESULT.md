# Current aarch64 build: PASS

Checked: 2026-10-12 13:29 (+08).
Scope: current build artifacts and offline checks. No release or robot operation.

Monitor 69 builds both targets and exits 0.
Monitor 70 checks both targets and six launch cases and exits 0.
The source hashes match the initial snapshot.
Both files are ARM aarch64 executables.
Neither executable has missing or forbidden dependencies in the arm64 builder environment.
The prior installed controller remains unchanged.

| Case | Actual exit | Required exit |
| --- | --- | --- |
| Hardware state, hardware launch | 0 | 0 |
| Hardware state, simulation launch | 4 | 4 |
| Simulation state, hardware launch | 4 | 4 |
| Simulation state, simulation launch | 0 | 0 |
| No declared state, hardware launch | 1 | 1 |
| Guided bundle `vgk8-baseline`, hardware declaration | 0 | 0 |

The last case checks load eligibility only. It does not execute guidance or command the robot.
The checks use the current build binaries, not the older install binaries.
The dependency check uses ROS Humble, installed AimDK libraries, and ONNX Runtime 1.23.2 in arm64 userspace.
No physical performance, safety, or readiness result follows from these checks.

Sources: `direct-target-build.log`, `preflight.log`, `launch-matrix.tsv`, per-case JSON files, and dependency logs in this directory.
Final parent acceptance: `../../2026-10-12/ROOT-STATE-INTEGRATION-ACCEPTANCE-20261012.md`.
