# Ctrl+C repair — real-robot validation, 2026-10-12 (+08)

## Result

- `.132`: one real-robot observe-only Ctrl+C run **PASS**.
- `.234`: repaired controller and launcher installed; run **blocked before launch** by an existing vendor command publisher.
- No command-mode launch, mode change, motion, unit-test addition, or unit-test run occurs.
- The sensor-stale receive failure is not addressed or validated here.

## Build and installed identity

Private workspace: `/tmp/x2-ctrlc-fix-verify-lhfHpDkV/workspace/`.
Monitor `80` uses the aarch64 builder with `BUILD_TESTING=OFF`, no network, and read-only source mounts.
Build ends at `18:55:51 (+08)`, exit `0`; two packages finish in approximately four minutes.
The copied `main.cc`, `hardware_runtime.cc`, `hardware_runtime.h`, and launcher match local source bytes.
Shared `x2-humble` and the existing generated cross workspace are unchanged.

Only these two release files are replaced on each robot:

| File | SHA-256 |
|---|---|
| `install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller` | `5b13771c98321731093f9263220c4d266692ac53d4360c714ca0d9244a8c2b65` |
| `bin/launch.sh` | `8432b62a74f4f9ab0b5049a2fa06b41b9e5a5847b282f5d5bda037da554c51d1` |

Release path on both robots:
`/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/`.

Rollback copies:
- `.132`: `.binary-history/ctrlc-fix-20261012T185633+0800/{controller,launch.sh}`.
- `.234`: `.binary-history/ctrlc-fix-20261012T185737+0800/{controller,launch.sh}`.

No package archive or policy asset is changed. The installed release differs from its original archive.

## Robot `.132` evidence

Monitor `81` returns exit `0`.
The controller uses default standing configuration, not a D5 selection.
The harness keeps an interactive terminal shell alive and starts the deployed launcher in its foreground group.
Controller PID: `151166`. Launcher PID: `151149`. Their foreground process-group ID is `151149`.

| Observation | Result |
|---|---|
| Ctrl+C input | Terminal byte `0x03` at `18:56:46.401049 (+08)` |
| Both processes gone | Observed after **0.3258 s**, at `18:56:46.727 (+08)` |
| Launcher status | **130**, expected operator interrupt |
| Original terminal settings | **Exact match** in shell-side `stty -g` records before and after launch |
| Terminal restore/forced-cleanup errors | None in transcript |
| Harness emergency TERM/KILL | **Not used** for controller or launcher |
| Runtime command publisher assertion | `zero command publishers constructed (assertion passed)` |
| Evidence finalization | `evidence written to logs/hardware_runs` |
| Manifest and events | Both written; valid JSON/JSONL |
| Manifest | `observe_only=true`, `stop_reason=normal_end`, no sample produced |
| Final command publishers | No positive publisher count; zero counts or topic absent |
| Final process check | No controller, planner worker, or estimator at `18:59:27 (+08)` |

The manifest's `normal_end` means no safety latch was recorded. It does not mean the operator did not press Ctrl+C.

The shell prompt uses readline and can itself temporarily disable terminal echo/canonical input.
Therefore the authoritative restore comparison uses shell-side `stty -g` records before readline re-enters its prompt.
Both records are identical:

```text
500:5:bf:8a3b:3:1c:7f:15:4:0:1:0:11:13:1a:0:12:f:17:16:0:0:0:0:0:0:0:0:0:0:0:0:0:0:0:0
```

Robot artifact directory:
`/home/agi/xyfff/x2_policy_deploy/diagnostics/ctrlc-fixed-20261012T185642+0800/`.
Local retained evidence: [ctrlc-repair-validation-20261012/172.21.204.132/](../ctrlc-repair-validation-20261012/172.21.204.132/).

## Robot `.234` blocker

Monitor `82` returns exit `4` at the publisher preflight. The observe-only harness never starts.
The controller and launcher file installation has already passed checksum verification.

Read-only check at `18:59:05 (+08)` identifies:

```text
Topic: /aima/hal/joint/arm/command
Publisher count: 1
Node: mc_ros2_node2896
Endpoint: PUBLISHER
GID: 01.0f.6d.a9.50.0b.5d.a0.00.00.00.00.00.00.13.03.00.00.00.00.00.00.00.00
```

No user controller, planner worker, estimator, or recorder is active.
The vendor publisher is not stopped. No mode query/migration is attempted for this blocker.
The publisher is existing robot activity, not an output from the repaired controller.

The local credential FIFO writer times out because the refused harness never reads that FIFO.
This is a driver sequencing issue, not a controller timeout. No robot process starts as a result.

Evidence: [234-blocker.txt](../ctrlc-repair-validation-20261012/234-blocker.txt).

## Scope and limits

This validates the repaired Ctrl+C/terminal/launcher path once on the real `.132` computer with live robot ROS inputs.
It does not validate command-mode shutdown, repeated Ctrl+C, D5 worker cleanup, or physical behavior.
The `.234` runtime check remains blocked and is not described as passed.
Changes remain uncommitted.

## Next action

Resolve the `.234` active-vendor-publisher precondition with the operator.
Do not stop that publisher or migrate mode without authority.
Then run the same observe-only terminal test there.
