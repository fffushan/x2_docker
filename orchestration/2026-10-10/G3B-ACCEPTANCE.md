# G3b acceptance: the D5 runner behind the seam

Date: 2026-10-10 (+08).
Worktree: `/home/agiuser/projects/worktrees/x2_docker/runner-seam-20261009T160517+0800`.
No commit was made.

## Implementation

The gate adds `DiffusionRunner` as the D5 `PolicyRunner`.

- `include/x2_rl_deploy_controller/diffusion_runner.h:27-85` defines the coherent input source,
  the narrow D5 backend, and the preloaded-lane factory.
- `include/.../diffusion_runner.h:105-139` defines the runner lifecycle and diagnostics.
- `src/diffusion_runner.cc:301-338` makes `Warm()` asynchronous and makes readiness require a
  completed candidate with remaining plan horizon.
- `src/diffusion_runner.cc:381-427` makes `Produce()` return a completed candidate or no candidate.
  It does not wait for the service thread.
- `src/diffusion_runner.cc:409-450` makes acknowledgements and ownership changes mailbox events.
- `src/diffusion_runner.cc:520-695` serializes prepare, step, receipt and activation work on one
  runner service thread.
- `src/diffusion_lane_backend.cc:35-120` maps the runner backend to the existing preloaded D5 lane.
  It runs the discarded warmup, then admits one accepted-plan action.  It does not call `Preload()`.
- `src/diffusion_controller_lane.cc:741-827` adds a READY preview path.  The lane remains READY
  until the manager commit calls `Activate()`.
- `src/diffusion_runtime.cc:2715-2850` adds READY preview, healthy standby reset, generation update,
  output-path rejection, plan-horizon and worker-status methods.
- `src/diffusion_controller_lane.cc:830-879` retains preloaded sessions during healthy standby and
  exposes exact worker status.
- `tests/diffusion_runner_tests.cc:345-522` adds the offline D5 runner suite.
- `tests/diffusion_runtime_tests.cc:1967-2013` adds runtime preview and fresh-standby checks.
- `CMakeLists.txt:34-38,136-148` adds production sources and the ROS-free runner test target.

The existing lane already preloads the encoder, decoder and planner worker before `Start()`
(`src/diffusion_controller_lane.cc:226-282`).  The existing `Start()` binds the preloaded worker
and owner runtime (`src/diffusion_controller_lane.cc:289-352`).  The new backend requires that
preload (`src/diffusion_lane_backend.cc:39-42`).

The existing lane already performs three discarded decoder calls and one bounded planner warmup.
The runtime keeps this behavior at `src/diffusion_runtime.cc:2618-2654` and discards the plan at
`src/diffusion_runtime.cc:2694-2711`.  The runner performs this work only inside its service thread.

The existing D5 zero-fill path stores eight absent rows at
`src/diffusion_runtime.cc:2501-2512`.  The new lane backend refuses non-zero-fill preparation at
`src/diffusion_lane_backend.cc:64-66`.  It therefore does not create synthetic state or a reference
command.  The existing lane also refuses a reference command in zero-fill mode at
`src/diffusion_controller_lane.cc:441-444`.

The existing VAE runner shape is the pattern used here.  It documents non-blocking candidate return
at `include/.../vae_runner.h:31-33`, polls without waiting at `src/vae_runner.cc:126-146` and
`src/vae_runner.cc:184-207`, and advances reference state only after acknowledgement at
`src/vae_runner.cc:210-221`.  The new D5 runner applies the same service-thread and receipt order.

The D5 numerical constants remain unchanged.  The frozen dimensions and cadence are defined at
`include/.../diffusion_types.h:27-52`: 135 state values, 32 latent values, 167 tokens, 99
conditioning values, 31 actions, a 41-row window, 20 updates, 50 Hz and an eight-row history.

The runtime remains outside this gate.  Section 7 of the primary plan records no manager member,
runner registration, observation feed, `Tick()` call or manager publishing path.  It recommends a
separate G2b integration gate.  This change does not edit `hardware_runtime.cc` or
`hardware_runtime.h`.

## Tests and evidence

The new suite uses a deterministic backend double.  The real D5 closure and planner worker remain
covered by the existing D5 integration suite.  The new suite passes these cases:

- `Warm()` returns before a 150 ms prepare delay.
- Prepare runs on a thread different from the caller.
- `IsReady()` rejects an expired 33-row plan.
- A slow 250 ms backend step does not delay `Produce()`.
- A slow 300 ms successor does not delay the current owner.  The owner accepts six fresh ticks
  while the successor prepares.
- The three decoder calls and one planner call are retained as warmup-discard evidence.
- History stays at eight absent rows before acknowledgement.
- A rejected candidate moves no history.
- A successful acknowledgement moves one row and removes one absent row.
- Activation occurs only after `BeginOwnership()`.
- Standby restores eight absent rows on reentry.
- A prepare fault produces no candidate and does not activate the backend.
- Cleanup requires `closed == true` and `worker_alive == false`.

The runtime suite also proves READY preview, explicit activation, standby reset and repeated
zero-fill entry.

### Falsifiable revert evidence

Every listed revert was run against the final test source.  Each reverted behavior produced failures.
The raw outputs and summaries are in `orchestration/g3b-evidence/`.

| Revert | Result | Evidence |
|---|---:|---|
| Add a 150 ms wait to `Warm()` | 1 failure | `revert-warm-final-summary.txt` |
| Add a 150 ms wait to `Produce()` | 1 failure | `revert-produce-final-summary.txt` |
| Remove horizon and candidate checks from `IsReady()` | 5 failures | `revert-ready-final-summary.txt` |
| Move history before the receipt | 4 failures | `revert-receipt-final-summary.txt` |
| Change the three warmup calls to zero | 2 failures | `revert-warmup-final-summary.txt` |
| Do not latch `Fault()` | 3 failures | `revert-fault-final-summary.txt` |
| Report cleanup success without closed/reaped state | 5 failures | `revert-cleanup-final-summary.txt` |
| Keep history in `Standby()` | 3 failures | `revert-reentry-final-summary.txt` |
| Skip backend activation on ownership commit | 1 failure | `revert-activation-final-summary.txt` |
| Refuse READY preview | 3 failures | `revert-preview-final-summary.txt` |
| Preserve history in runtime standby | 3 failures | `revert-standby-final-summary.txt` |

An additional attempted revert waited on a condition variable until the test timeout.  It produced
zero failure lines and is not counted as evidence.  Its raw output is
`orchestration/g3b-evidence/revert-produce-blocking.out`.  The passing direct delay revert is the
accepted falsifiable proof for the runner's non-blocking method.  The parent has separate measured
whole-entry blocking proofs for source runners and `VaeRunner` in `orchestration/2026-10-09/G1B-ACCEPTANCE.md:40-62`
and `orchestration/2026-10-10/G2-ACCEPTANCE.md:65-89`.

## Commands run

All commands ran in this worktree.  No simulator, controller, DDS process or PC2 command ran.

```text
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 x2_controller/x2_rl_deploy_controller/tests/diffusion_runner_tests.cc x2_controller/x2_rl_deploy_controller/src/diffusion_runner.cc x2_controller/x2_rl_deploy_controller/src/joint_command_pipeline.cc x2_controller/x2_rl_deploy_controller/src/policy_adapter.cc x2_controller/x2_rl_deploy_controller/src/anchor_contract.cc x2_controller/x2_rl_deploy_controller/src/x2_kinematics.cc x2_controller/x2_rl_deploy_controller/src/policy_manager.cc -pthread -o /tmp/g3b-final-diffusion-runner-tests
/tmp/g3b-final-diffusion-runner-tests
```

Result: `diffusion runner tests: PASS`.

```text
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 x2_controller/x2_rl_deploy_controller/tests/diffusion_planner_fixture.cc x2_controller/x2_rl_deploy_controller/src/diffusion_planner_worker.cc x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc -pthread -o /tmp/g3b-final-planner-fixture
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 x2_controller/x2_rl_deploy_controller/tests/diffusion_runtime_tests.cc x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc -pthread -o /tmp/g3b-final-runtime-tests
/tmp/g3b-final-runtime-tests /tmp/g3b-final-planner-fixture /tmp/x2d5-g3b-final.s
```

Result: `diffusion runtime tests: all passed`.

```text
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 x2_controller/x2_rl_deploy_controller/tests/runner_tests.cc x2_controller/x2_rl_deploy_controller/src/command_composition.cc x2_controller/x2_rl_deploy_controller/src/canonical_command_trace.cc x2_controller/x2_rl_deploy_controller/src/joint_command_pipeline.cc x2_controller/x2_rl_deploy_controller/src/policy_adapter.cc x2_controller/x2_rl_deploy_controller/src/velocity_adapter.cc x2_controller/x2_rl_deploy_controller/src/tracking_adapter.cc x2_controller/x2_rl_deploy_controller/src/vendor_tracking_adapter.cc x2_controller/x2_rl_deploy_controller/src/observation_plan.cc x2_controller/x2_rl_deploy_controller/src/vae_tracking_adapter.cc x2_controller/x2_rl_deploy_controller/src/anchor_contract.cc x2_controller/x2_rl_deploy_controller/src/x2_kinematics.cc x2_controller/x2_rl_deploy_controller/src/source_runners.cc x2_controller/x2_rl_deploy_controller/src/vae_runner.cc x2_controller/x2_rl_deploy_controller/src/policy_manager.cc -lyaml-cpp -pthread -o /tmp/g3b-final-source-runner-tests
/tmp/g3b-final-source-runner-tests orchestration/g1a-baseline/canonical-command-stream.csv
```

Result: runner suite passed.  The canonical stream was 27,087 bytes and passed byte comparison.

```text
/tmp/g3b-final-command-path-tests --trace /tmp/g3b-command-path.csv
cmp -s /tmp/g3b-command-path.csv orchestration/g1a-baseline/canonical-command-stream.csv
sha256sum /tmp/g3b-command-path.csv orchestration/g1a-baseline/canonical-command-stream.csv
```

Result: both hashes were
`6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`.

```text
/tmp/g3b-manager-tests
/tmp/g3b-safety-time-tests
/tmp/g3b-ort-provider-tests
ORT=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2
LD_LIBRARY_PATH="$ORT/lib" /tmp/g3b-ort-session-tests x2_controller/x2_rl_deploy_controller/config/rl_model/x2_velocity_standing.onnx
grep -c 'now_ms / 1000LL' x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc
git diff --check
git diff --cached --quiet
```

Results: manager passed; safety-time passed with 15 assertions and 0 failures; both ORT suites
passed; watchdog count was `4`; diff check passed; no staged files were present.

```text
cmake -S x2_controller/x2_rl_deploy_controller -B /tmp/g3b-cmake -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

Result: not configured.  The host has no `ament_cmake` package.  Evidence is
`orchestration/g3b-evidence/cmake-configure.out`.

```text
ORT=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2
c++ -std=c++17 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 -I shim/include -I "$ORT/include" -c x2_controller/x2_rl_deploy_controller/src/diffusion_controller_lane.cc -o /tmp/g3b-lane.o
c++ -std=c++17 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 -I shim/include -I "$ORT/include" -c x2_controller/x2_rl_deploy_controller/src/diffusion_lane_backend.cc -o /tmp/g3b-lane-backend.o
c++ -std=c++17 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I /usr/include/eigen3 -I shim/include -I "$ORT/include" -c x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc -o /tmp/g3b-runtime.o
```

Result: all three translation units compiled with zero warnings.


- No ROS or ament build was completed because `ament_cmake` is unavailable.
- The new backend was not run through a real D5 closure.  The existing parent-verified G3a and D5
  integration records cover the real closure and worker separately.
- No CUDA or TensorRT execution was run.
- No simulator, controller, DDS or robot run was authorized or attempted.
- No manager adoption was attempted.  G2b remains undecided.
- No physical command or stability claim is made.

## Questions paused

None.  The runtime adoption gap remains explicit.  This gate does not edit the runtime.

## Residual risk

The new runner test backend is deterministic.  The real D5 runner backend still needs one future
ament build and an offline real-closure runner rehearsal.  That rehearsal is separate from the
blocked live simulator and hardware work.
