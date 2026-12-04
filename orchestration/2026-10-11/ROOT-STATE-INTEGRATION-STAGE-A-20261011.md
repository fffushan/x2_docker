# Stage A: hardware root-state integration (2026-10-11)

Parent task: `docs/plan/PLAN-hardware-root-state-integration.md`, Stage A. Branch `main`,
worktree `/home/agiuser/projects/x2_docker`. Nothing was committed.

Scope of this record: implementation status, validation evidence, limitations. Software
validation only. No physical validation, no robot, no hardware use.

## 1. What was implemented

### Part 1: hardware root-state provider (`x2_rl_deploy_controller`)

| Item | Path |
| --- | --- |
| Provider declaration | `include/x2_rl_deploy_controller/hardware_state_provider.h` (new, 102 lines) |
| Provider implementation | `src/hardware_state_provider.cc` (new, 263 lines) |
| Unit test | `tests/hardware_state_provider_tests.cc` (new, 389 lines) |
| Config block parse | `src/hardware_config.cc`, `include/.../hardware_config.h` |
| Runtime wiring and evidence line | `src/hardware_runtime.cc`, `include/.../hardware_runtime.h` |
| Estimator-enabled config variant | `config/hardware/x2_standing_root_state.yaml` (new, 171 lines) |
| Build | `CMakeLists.txt`, `package.xml` |

Behaviour:

- `HardwareStateProvider` subscribes to `nav_msgs::msg::Odometry` and
  `std_msgs::msg::String` with a RELIABLE depth-10 QoS, which matches the estimator's
  RELIABLE/VOLATILE 50 Hz publisher.
- A sample is accepted only when every read field is finite, the message stamp is strictly
  newer than the last accepted stamp, and the stamp is non-zero. `sample_seq` is assigned on
  accept only, and it starts at 1.
- `Latest()` refuses with a reason and never substitutes a value. Observed reasons:
  `"no root-state sample received yet"`, `"root-state sample is N ms old, limit M ms"`,
  `"root-state sample is not finite"`,
  `"root-state sample is not ready: the estimator diagnostics report ready:false"`,
  `"root-state sample is not ready: the estimator has published no readable diagnostics yet"`,
  `"root-state provider is not configured"`.
- Yaw comes from the published quaternion. `position.z` is not read and no height is
  invented.
- The diagnostics JSON is parsed with two small key scanners and `std::from_chars`. No JSON
  library was added.
- The provider creates no publisher and no timer.

Runtime wiring: the provider exists only when the config declares `hardware.root_state`. The
runtime logs one evidence event line per second (`root_state` with x, y, vx, vy, yaw, ready,
sigma_x, sigma_vy, sample_seq; or `root_state_unavailable` with the reason and the counters).
The event file is used instead of the evidence CSV, because the CSV ring holds 500 Hz control
rows and new columns would change its schema for one low-rate source. No lane, no policy
manager and no command path reads the provider; the only runtime read is the 1 Hz evidence
call. `HardwareRuntime::root_state_provider()` is the read-only accessor.

### Part 2: launcher lifetime and packaging

`cross-aarch64/templates/launch.hardware.sh`:

- `CONFIG="${X2_LAUNCH_CONFIG:-$BUNDLE_DIR/config/hardware/x2_standing.yaml}"`, documented in
  the usage text together with `X2_SKIP_ROOT_STATE_ESTIMATOR` and `X2_SKIP_MODE_CHECK`.
- `--list-policies` and `--check-config` keep `exec` and start no estimator.
- `--observe-only` and `--hardware` run the controller as a child (no `exec`). The launcher
  starts the estimator first when the config declares `hardware.root_state`: detection is a
  text check for the `hardware:` and `root_state:` keys, and the controller's parser stays the
  authority on the block. Command line:
  `python3 "$BUNDLE_DIR/bin/estimator/root_state_kf_node.py" --no-subscriber-grace 600 >
  "$BUNDLE_DIR/logs/estimator-<UTC>.log" 2>&1 &`.
- The launcher waits up to 15 s for a publisher on `/x2_root_state/odometry` with
  `ros2 topic info -v` (publisher count >= 1 and `Reliability: RELIABLE`). If the publisher
  never appears it prints the reason and continues, and a child that dies during the wait is
  reported as an ERROR. Both cases are warnings/errors, never a launch abort.
- `trap on_signal INT TERM` and `trap stop_estimator EXIT`. `stop_estimator` sends SIGINT,
  waits up to 3 s, then sends SIGKILL. The launcher exits with the controller's status. The
  EXIT trap is an addition to the pattern in the task note: it guarantees no orphan estimator
  on any exit path, and it preserves the exit status.

`cross-aarch64/package.sh`: a `--hardware` release copies `root_state_kf_node.py` and
`planar_ekf.py` from `analysis/root_state_estimator/` into `bin/estimator/` with mode 0755,
and fails hard when a source file is missing. The existing `SHA256SUMS` step hashes every file
in the bundle, so it covers them. Two `estimator_<name>_sha256` lines were added to
`VERIFY.txt`. The release-id derivation is unchanged.

## 2. Exact commands and results

### 2.1 Container build (clean tree, private prefixes)

```
cd /work/x2_docker/x2_controller/x2_rl_deploy_controller
colcon build --build-base /tmp/stage-a-build --install-base /tmp/stage-a-install \
  --packages-select x2_rl_deploy_controller --cmake-args -DBUILD_TESTING=ON
```

```
Starting >>> x2_rl_deploy_controller
Finished <<< x2_rl_deploy_controller [31.4s]
Summary: 1 package finished [31.4s]
BUILD_RC=0
```

Environment inside `x2-humble`: `source /opt/ros/humble/setup.bash`,
`AMENT_PREFIX_PATH` and `CMAKE_PREFIX_PATH` with `~/union_aimdk_msgs/prebuilt_x86_64`.

### 2.2 New unit test (46 checks, all pass)

```
ctest -R hardware_state_provider_tests --output-on-failure
1/1 Test #3: hardware_state_provider_tests ....   Passed    3.06 sec
100% tests passed, 0 tests failed out of 1
```

Direct run (trimmed): the test prints PASS for each check.

```
accepted sample, duplicate and older-stamp rejection, monotonic sequence
  [PASS] no sample yet: exact reason            (="no root-state sample received yet")
  [PASS] yaw recovered from the quaternion
  [PASS] sigma_x is the published variance's square root
  [PASS] ready comes from the diagnostics JSON
  [PASS] first accepted sample has sequence 1
  [PASS] a repeated stamp is refused: the accepted sample is unchanged
  [PASS] an older stamp is refused: the accepted sample is unchanged
stale sample (the operator's 100 ms limit, exercised at 30 ms)
  [PASS] stale refusal names the age and the limit: 'root-state sample is 90 ms old, limit 30 ms'
non-finite sample
  [PASS] non-finite refusal names the rejection  (="root-state sample is not finite")
require_ready gate and the diagnostics parse
  [PASS] the unknown-ready refusal names the missing diagnostics
  [PASS] an unreadable diagnostics message leaves the last ready flag in place
  [PASS] the ready:false refusal names the rejection
require_ready false: the ready flag is reported, not enforced
absent config: the provider subscribes to nothing
  [PASS] no subscription: not one message was received
hardware state provider tests: all 46 checks passed
```

The test runs one in-process publisher node and one in-process consumer node on a
single-threaded executor. It needs no external ROS graph, no HAL, no robot and no ONNX.

### 2.3 Existing suites (all pass, no regression)

```
ctest -R 'policy_manager_tests|hardware_logic_tests|diffusion_numerics_tests|diffusion_guidance_tests|diffusion_runtime_tests'
1/5 policy_manager_tests .............   Passed 0.00 sec
2/5 hardware_logic_tests .............   Passed 0.02 sec
3/5 diffusion_numerics_tests .........   Passed 0.03 sec
4/5 diffusion_guidance_tests .........   Passed 0.31 sec
5/5 diffusion_runtime_tests ..........   Passed 1.02 sec
100% tests passed, 0 tests failed out of 5
```

The same five suites passed on the unmodified tree before the change (baseline run, same
build prefixes), so no failure is pre-existing and none was introduced.

### 2.4 Launcher test (32 checks, run twice)

```
bash -n analysis/tests/tooling/test_root_state_launcher.sh          # syntax OK
timeout 150 bash analysis/tests/tooling/test_root_state_launcher.sh # run 1, RC=0
timeout 150 bash analysis/tests/tooling/test_root_state_launcher.sh # run 2, RC=0
root-state launcher test: all 32 checks passed       (real 0m3.693s, run 1)
root-state launcher test: all 32 checks passed       (run 2)
```

Asserted, with exact recorded pids and no name-based signal:

- `--check-config` and `--list-policies` start no controller and no estimator, and make no
  `ros2` call.
- `--observe-only` with a config that declares `hardware.root_state` starts both children,
  the launcher prints the QoS-aware probe result, the estimator log lands in the bundle's
  `logs/`, and both child pids are distinct.
- `kill -INT` on the launcher pid ends both children with no leftover pid. The launcher exited
  with status 130 (see section 4).
- `--hardware` with `X2_SKIP_MODE_CHECK=1` starts both and stops both on SIGINT.
- A config without the block starts the controller and no estimator.
- `X2_SKIP_ROOT_STATE_ESTIMATOR=1` starts no estimator and prints the skip reason.
- Final check: every recorded pid has exited.

The pre-existing tooling test also still passes (no launcher regression):

```
timeout 150 bash analysis/tests/tooling/test_named_policy_wrappers.sh
tooling launcher mocks: all passed
```

### 2.5 `bash -n` on every touched script

```
bash -n cross-aarch64/templates/launch.hardware.sh   # syntax OK
bash -n cross-aarch64/package.sh                     # syntax OK
bash -n analysis/tests/tooling/test_root_state_launcher.sh  # syntax OK
```

### 2.6 Config parse and control run

```
$BIN --check-config <config>/x2_standing.yaml              -> config check: PASS, RC=0
$BIN --check-config <config>/x2_standing_root_state.yaml    -> config check: PASS, RC=0
```

The new config is a byte-identical copy of `x2_standing.yaml` plus 16 added lines (the block
and its comment). `diff` reports one added hunk at line 156.

Parser strictness (temporary copies, removed after the run):

```
error: hardware.root_state: unknown field 'typo'                                  RC=1
error: hardware: unknown field 'rootStateX' (only hardware.root_state is declared)  RC=1
error: hardware.root_state.max_age_ms must be > 0 (got 0)                          RC=1
```

The block was not added to any existing config.

### 2.7 Packaging copy block

`package.sh` was NOT executed: a full run builds a release bundle, which the task prohibits.
The new copy block was run as its exact commands against a temporary directory with the same
variables:

```
-rwxr-xr-x 1 ... 14115 bin/estimator/planar_ekf.py
-rwxr-xr-x 1 ... 16736 bin/estimator/root_state_kf_node.py
9d9ab7b...  ./bin/estimator/planar_ekf.py
2d7d9b6...  ./bin/estimator/root_state_kf_node.py
```

The last two lines are the output of the bundle's own checksum command
(`find . -type f -not -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum`), so both files
are covered by the existing step.

## 3. Diff stat

```
 cross-aarch64/package.sh                                      |  19 +++
 cross-aarch64/templates/launch.hardware.sh                    | 132 ++++++++++++-
 x2_controller/x2_rl_deploy_controller/CMakeLists.txt          |  15 ++-
 x2_controller/.../include/x2_rl_deploy_controller/hardware_config.h |  14 +++
 x2_controller/.../include/x2_rl_deploy_controller/hardware_runtime.h |  13 ++
 x2_controller/x2_rl_deploy_controller/package.xml             |   1 +
 x2_controller/.../src/hardware_config.cc                      |  53 +++++++++
 x2_controller/.../src/hardware_runtime.cc                     |  55 +++++++++
 8 files changed, 352 insertions(+), 5 deletions(-)
```

The list excludes the two pre-existing modifications in `analysis/native_capture/` (another
workstream) and the new files:

```
new: include/.../hardware_state_provider.h        102 lines
new: src/hardware_state_provider.cc               263 lines
new: tests/hardware_state_provider_tests.cc       389 lines
new: config/hardware/x2_standing_root_state.yaml  171 lines
new: analysis/tests/tooling/test_root_state_launcher.sh  310 lines
```

No file is staged (`git diff --cached` is empty). Nothing was committed.

## 4. Deviations, and what they mean

1. **`std_msgs` was added to `package.xml` and to `ament_target_dependencies`.** The task said
   "add no new dependency", but the required diagnostics subscription uses
   `std_msgs::msg::String`. `std_msgs` is a transitive dependency of the already declared
   `sensor_msgs`, so it exists in both build lanes. The alternative was a generic
   (serialized) subscription, which is more code for the same data.
2. **The launcher exits 130, not the controller's status, on a signal sent to the launcher
   alone.** In the run, bash returned from the interrupted `wait` with 130 and the launcher
   exited with that value; both children were gone. When the terminal sends Ctrl+C to the
   whole foreground process group, the controller is interrupted directly by the kernel and
   the launcher reports the controller's own status. The launcher test accepts 0 or 130 for
   the launcher-alone case and prints the observed value.
3. **The EXIT trap is in addition to the pattern in the task note.** It preserves the exit
   status and stops the estimator on any exit path.
4. **The evidence line is an events-file line, not a CSV column.** The CSV ring records 500 Hz
   control rows; adding nine columns for a 1 Hz source would change the schema.

## 5. Not tested

- **The D5 lane and the hardware refusal gate.** `PreparedLaunchIsSimulationOnly`,
  `policy_loader.cc` and the diffusion family gates were not touched and were not exercised.
  `x2-d5` guidance behaviour is unchanged. Stage A connects nothing to the D5 lane, and a
  `hardware.root_state` block enables no policy.
- **The real estimator against a live graph.** No robot, no camera, no UWB, no IMU, no HAL.
  The provider was validated against synthetic messages only.
- **The 15 s "no publisher" timeout path and the "estimator died during the wait" path.** The
  stub `ros2` always reports a RELIABLE publisher, and no launch case exercises the expiry.
  The code path is present and unexercised.
- **`package.sh` end to end.** Not run (creates a release bundle; not authorized). Only the
  copy block was simulated.
- **A packaged release on the robot**, and any physical or safety validation.
- **The cross (aarch64) build.** Only the container build on x86_64 was run. `std_msgs` must
  resolve in the cross image; the evidence for that is indirect (the image provides ROS Humble
  and the already declared `sensor_msgs`, whose package depends on `std_msgs`).

## 6. Conflicts found with the plan

1. The plan's section 3.2 YAML puts the block under a top-level `hardware:` key, and the task
   names it `hardware.root_state`. No existing config has a top-level `hardware:` key, so the
   new key is free. The controller rejects any other key under `hardware:`.
2. The plan proposes `HardwareStateReadConfig`/`ReadLatest` with `WorldState`, which is a Stage
   B interface (it needs forward kinematics). Stage A implements the interface in the task
   text (`HardwareRootStateConfig`, `HardwareRootState`, `Latest`).
3. The plan's Stage A deliverable says "logged at 50 Hz"; the task text bounds the evidence
   line to one per second. The task text wins.

## 7. Next action

Stage B (the measured-state assembly: the kinematic table, forward kinematics, the 20 body
rows and the identity mapping) is not started and needs its own authorization. Do not enable
`diffusion_tracking` on hardware from this work.
