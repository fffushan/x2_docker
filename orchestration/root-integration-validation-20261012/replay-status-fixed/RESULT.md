# Estimator replay: status-source diagnosis

Checked: 2026-10-12 12:56 (+08).
Scope: local standalone estimator and shell diagnosis. No robot operation.

## Execution result

Monitor 65 reports exit **1**.
The evaluated status file reports `exit=1 stage=done checker_rc=0 node=node-gone`.
The checker passes and exits **0**.
The container exits **1** after the final phase.
No test container remains.

## Recorded checker results

| Quantity | Result |
| --- | --- |
| Output messages | 5228 |
| Publication rate | 50.00 Hz |
| Publication interval, median / p99 | 20.00 / 20.23 ms |
| IMU samples / invalid / skipped | 51477 / 0 / 0 |
| UWB samples / late / stale | 112 / 10 / 0 |
| Updates / rejected / escapes | 101 / 7 / 2 |
| Final readiness | true |
| Frame offset / uncertainty | +40.656 deg / 2.380 deg |
| Bias | [0.00717, 0.00175] |
| Position RMS difference from offline filter | 0.0137 m |
| Velocity RMS difference from offline filter | 0.0067 m/s |
| Position maximum, fast-motion 20–34 s | 0.7004 m |
| Position maximum outside motion | 0.1656 m |
| Velocity maximum outside motion | 0.0582 m/s |

The comparison uses the same offline filter, not independent ground truth.
The result does not establish physical accuracy or fast-motion repeatability.

## Root cause of command exit 1

A minimal reproducer in `x2-humble:latest` uses `bash -lc` with `set -e` and explicit `exit 0`.
The shell still exits **1**.
A trace identifies `/home/dev/.bash_logout`, which invokes `/usr/bin/clear_console -q` at `SHLVL=1`.
That command fails without a console.
With `set -e`, the logout failure changes the final exit before the EXIT trap.
The same non-login shell with `bash -c` exits **0**.
This proves a shell-harness failure, not an estimator failure.

## Fix and small-test evidence

`run_node_test.sh` now uses `bash -c` and still explicitly sources the ROS environment.
The image and shell startup files remain unchanged.
The mocked harness adds a non-login assertion and passes **19/19** checks.
It preserves checker failure **1** and replay failure **3**.
The script passes `bash -n` and its diff passes `git diff --check`.
No numerical gate, tolerance, or filter changes.
The original monitor exit **1** and original logs remain unchanged.
A final full replay after this shell fix is pending.
