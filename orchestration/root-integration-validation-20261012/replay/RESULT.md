# Estimator replay: validation result

Checked: 2026-10-12 12:14 (+08).
Scope: standalone estimator with a local replay. No controller engagement or robot operation.

## Execution result

Monitor 64 reports exit code **1**.
The command does not time out.
The overall replay command therefore fails; it is not a passing validation gate.
The checker log ends with `[check] PASS`.
The reason for the difference between the checker result and command exit remains unknown.
No repeat run occurs.

## Recorded checker results

| Quantity | Result |
| --- | --- |
| Output messages | 5229 |
| Diagnostics messages | 107 |
| Publication rate | 50.00 Hz |
| Publication interval, median | 20.00 ms |
| Publication interval, p99 | 20.19 ms |
| IMU samples | 51477 |
| IMU skipped steps / invalid samples | 0 / 0 |
| UWB samples | 112 |
| Late startup samples | 10 |
| Updates / rejected updates / escapes | 101 / 7 / 2 |
| Final readiness | true |
| Frame offset / uncertainty | +40.678 deg / 2.381 deg |
| Accelerometer bias | [0.00718, 0.00175] |
| Position RMS difference from offline filter | 0.0127 m |
| Velocity RMS difference from offline filter | 0.0073 m/s |
| Maximum position difference, 20–34 s | 0.5632 m |
| Maximum position difference outside motion | 0.1353 m |
| Maximum velocity difference outside motion | 0.0492 m/s |

The fast-motion window has earlier run-to-run variation.
This result does not establish repeatability or physical accuracy.
The checker comparison uses the offline filter, not independent ground truth.

## Harness defect

`run_node_test.sh:52` writes literal shell expressions to `container_rc`.
The file contains `$RC $(kill -0 $NODE_PID 2>/dev/null && echo node-alive || echo node-gone)`.
Those quoted expressions do not record the actual exit code or node status.
This defect removes useful diagnostics; it does not by itself explain monitor exit code 1.
The active implementation worker owns source changes; this check modifies no test script.

## Cleanup and next action

The named container `x2-kf-node-test` no longer exists.
No container cleanup is necessary.
Inspect command-status propagation and add a small harness test before another full replay.
Keep the original logs and monitor exit code unchanged.

Sources: `check.log`, `node.log`, `replay.log`, `container_rc` in this directory.
