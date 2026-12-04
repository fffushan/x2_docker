# Final estimator replay: PASS

Checked: 2026-10-12 13:06 (+08).
Scope: standalone estimator in a local container. No integrated controller or robot engagement.

Monitor 66 exits **0**.
The status file reports `exit=0 stage=done checker_rc=0 node=node-gone`.
The numerical checker reports **PASS** with the original gates and tolerances.
The test container no longer exists.

| Quantity | Result |
| --- | --- |
| Output messages | 5227 |
| Publication rate | 50.00 Hz |
| Publication interval, median / p99 | 20.00 / 20.31 ms |
| IMU samples / skipped / invalid | 51477 / 0 / 0 |
| UWB samples / late / stale | 112 / 10 / 0 |
| Updates / rejected / escapes | 101 / 7 / 2 |
| Final readiness | true |
| Frame offset / uncertainty | +40.678 deg / 2.380 deg |
| Bias | [0.00718, 0.00175] |
| Position RMS difference from offline filter | 0.0154 m |
| Velocity RMS difference from offline filter | 0.0068 m/s |
| Maximum position difference, fast-motion 20–34 s | 0.8572 m |
| Maximum position difference outside motion | 0.1346 m |
| Maximum velocity difference outside motion | 0.0490 m/s |

The non-login shell removes the proven image logout failure.
Earlier failed command records remain unchanged.
This result compares the runtime node with the offline filter, not independent ground truth.
It does not establish hardware accuracy, integrated controller cadence, or fast-motion repeatability.
No additional replay is necessary for this gate.

Sources: `check.log`, `node.log`, `replay.log`, and `container_rc` in this directory.
