# Receive diagnostics moved off the console

Date: 2026-10-12 (+08).
Operator instruction: the 1 Hz receive-diagnostics line makes the interactive console
unusable. Do not print it. Write it to the log.

## Change

`x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc`, `EmitReceiveDiagnostics`:

```cpp
// before
RCLCPP_INFO(this->get_logger(), "receive diagnostics: %s", line.c_str());

// after
evidence_.Event("receive_diagnostics", line);
```

| Path | Before | After |
| --- | --- | --- |
| Periodic 1 Hz record | console, `RCLCPP_INFO` | evidence file only |
| Latch record (once per process) | evidence file + console `RCLCPP_WARN` | unchanged |

Both records use the same event kind `receive_diagnostics`, so `events_<run>.jsonl` holds
them in order.

Unchanged: the capture instant, both clocks, the 1 Hz bound, all fields, the sentinel and
saturation rules, the latch capture point, and every watchdog decision. The line is still
formatted in the control loop and still appends to the evidence buffer there.

Documentation updated:

- `include/x2_rl_deploy_controller/hardware_runtime.h`
- `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md`

## Software gate

Private x86 container, `--network none`, 11 targets, 10 CTest suites.

```text
PRIVATE_CONFIGURE_START 17:04:21 (+08)
PRIVATE_TEST_START      17:05:36 (+08)
CONSOLE_REMOVAL=PASS periodic plus latch both write evidence; one console warning (latch) remains
PARENT_JSON_ROUNDTRIP=PASS records=4 detail_chars=1604 TEST_CLEANUP=PASS
100% tests passed, 0 tests failed out of 10
Total Test time (real) = 1.14 sec
DOCKER_ATTACH_RC=0 CONTAINER_EXIT_RC=0
```

`CONSOLE_REMOVAL` is a static assertion on the source: exactly two
`evidence_.Event("receive_diagnostics", line)` calls, exactly one console write on that
text, and it is a `RCLCPP_WARN`. No `RCLCPP_INFO` or `RCLCPP_ERROR` remains on that text.

## aarch64 build

`./cross-aarch64/build.sh`, full clean build, `17:05:55`–`17:09:58 (+08)`, exit 0.

| Binary | Before | After |
| --- | --- | --- |
| `x2_rl_deploy_controller` | `a5a3f3a9…` | `09a8e7fc…` |
| `x2_diffusion_planner_worker` | `edb7a932…` | `edb7a932…` (unchanged) |
| `x2_record_run` | `70c2b5fb…` | `70c2b5fb…` (unchanged) |

Only the controller changed, which matches the single edited translation unit.
Build ID `e0a73404…`, `ELF 64-bit LSB pie executable, ARM aarch64`.

## Deployment

Only the controller executable was replaced. No package, no archive, no install tree
change, no launch.

| Host | Time (+08) | Active sha256 | Previous binary kept at |
| --- | --- | --- | --- |
| `172.21.204.132` | `17:10:45`–`17:10:48` | `09a8e7fc…` | `.binary-history/x2_rl_deploy_controller.20261012T171049+0800` |
| `172.21.204.234` | `17:10:50`–`17:10:54` | `09a8e7fc…` | `.binary-history/x2_rl_deploy_controller.20261012T171055+0800` |

Release: `x2-policy-d5-hardware-observe-20261012-1543`.
The preflight refused nothing: no `x2_rl_deploy_controller`, `x2_diffusion_planner_worker`,
or `ros2 bag record` process was active on either host.

## Offline verification

`17:10:59`–`17:11:04 (+08)`, on both hosts:

```text
binary_sha256=09a8e7fce1d35d7c71f7fa6dd935b290258afc065e62ad4667df9901c8322833
default_check_rc=0   config check: PASS   command readiness: allowed
LEFT_RUNNING=no
```

On `.132` the root-state config check with a diffusion policy also passes:

```text
X2_LAUNCH_CONFIG=config/hardware/x2_standing_root_state.yaml
launch.sh --check-config --tracking-policy vgk8-baseline   rc=0   config check: PASS
```

On `.234` that check reports `rc=1` because the VGK8 bundles are not installed there:

```text
error: selected policy does not exist or cannot be resolved: .../config/rl_model/vgk8-baseline.onnx
available: tennis-d5-cpu, x2_qianghuo_dr, x2_velocity_recovery-n25
```

That is the expected result. The VGK8 assets were installed on `.132` only.

## Limits

- Verified: the change compiles, the tests pass, the binary loads on both hosts offline.
- Not verified in this session: an actual `--hardware` run. The console behavior and the
  1 Hz `receive_diagnostics` records in `events_<run>.jsonl` need one live run to confirm.
- Evidence events are buffered in memory and written at finalization. A hard kill loses the
  buffered 1 Hz records. This is the same behavior as every other evidence event.
- Estimated evidence growth: about 5 MB per hour at 1 Hz.

## Local evidence

- `/tmp/x2-diag-log-only-20261012-gate/` (`build-tests.log`, `result.txt`,
  `source-sha256.txt`, `aarch64-build.log`, `deploy-132.log`, `deploy-234.log`,
  `verify-hosts.log`, `deploy-binary.sh`, `verify-hosts.sh`)
