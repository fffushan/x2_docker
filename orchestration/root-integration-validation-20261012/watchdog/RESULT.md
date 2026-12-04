# Estimator watchdog: validation result

Checked: 2026-10-12 12:13 (+08).
Scope: standalone estimator in a local container. No robot or controller engagement.

Monitor: 63. Exit code: 0. Result: 9/9 checks pass.

| Check | Result |
| --- | --- |
| Container command exits with code 0 | PASS |
| No initial consumer: node stops at the grace limit | PASS |
| Grace-limit shutdown includes the node summary | PASS |
| Node stays alive before its first consumer in case B | PASS |
| Node stays alive with a consumer | PASS |
| Node stops after consumer loss | PASS |
| Case B exits with code 0 | PASS |
| Diagnostics report a consumer | PASS; six messages report `consumers: 1` |
| Consumer receives odometry | PASS; 301 messages |

Case A uses a 3 s initial grace and stops at 3.0 s.
Case B uses a 3 s loss limit and reports shutdown at 4.0 s after consumer loss.
The one-second watchdog timer and subscription discovery affect the observed delay.
The test uses capture replay at four times real-time speed.
These shortened limits test the watchdog paths, not the exact 300 s and 10 s production delays.

The named container `x2-kf-watchdog-test` no longer exists after the test.
No cleanup or repeat run is necessary.

Sources: `watchdog.log`, `case-a.log`, `case-b.log`, `consumer.log` in this directory.
The monitor stores the command exit code and the nine checker results.
