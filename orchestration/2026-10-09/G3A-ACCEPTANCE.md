# G3a acceptance record: ORT engine factory and D5 startup preload

Date: 2026-10-09 (+08). Worktree: `/home/agiuser/projects/worktrees/x2_docker/g3a-engine-factory-20261009T235737+0800`.
Base: `cdb96ae`. No commit was made.

## Changed files

- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/ort_provider_config.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/ort_session_options.h`
- `x2_controller/x2_rl_deploy_controller/src/ort_session_options.cc`
- `x2_controller/x2_rl_deploy_controller/tests/ort_session_options_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/ort_provider_config_tests.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_config.h`
- `x2_controller/x2_rl_deploy_controller/src/hardware_config.cc`
- `x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion.yaml`
- `x2_controller/x2_rl_deploy_controller/src/policy_loader.cc`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_numerics.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_numerics.h`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_runtime.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_runtime.cc`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_planner_worker.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/diffusion_controller_lane.h`
- `x2_controller/x2_rl_deploy_controller/src/diffusion_controller_lane.cc`
- `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_runtime.h`
- `x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_integration_tests.cc`
- `x2_controller/x2_rl_deploy_controller/tests/diffusion_planner_fixture.cc`
- `x2_controller/x2_rl_deploy_controller/CMakeLists.txt`


### Shared ORT factory

- Added `ort_provider_config.h` and `ort_session_options.{h,cc}`.
- `CreateOrtSessionOptions()` is the only production location that calls ORT session-option
  setters or appends an execution provider (`src/ort_session_options.cc:61-118`).
- The factory preserves the old per-site CPU settings. The policy-loader sites use intra-op `1`,
  no explicit inter-op value, and `ORT_ENABLE_EXTENDED` (`src/policy_loader.cc:68-75, 212-220,
  356-363, 411-418`). The D5 numerical site uses intra-op `1`, inter-op `1`, and
  `ORT_ENABLE_EXTENDED` (`src/diffusion_numerics.cc:215-225`).
- The factory uses typed CUDA and TensorRT calls. TensorRT uses
  `AppendExecutionProvider_TensorRT_V2` (`src/ort_session_options.cc:82-108`). It sets
  `trt_fp16_enable=0`, `trt_int8_enable=0`, `trt_max_partition_iterations=1000`, and
  `trt_min_subgraph_size=1` (`src/ort_session_options.cc:91-103`). It does not pass
  `trt_tf32_enable`, because the measured ORT versions reject that key (`src/ort_session_options.cc:99-100`).
  The configuration requires TF32 and rejects a request to disable it (`src/ort_session_options.cc:46-55`).
- The factory does not add an engine-cache option. Production source has zero
  `trt_engine_cache` occurrences (`orchestration/g3a-evidence/structural-checks.out`).
- The factory reads input EP devices from the constructed session and requires every input to
  report the selected provider (`src/ort_session_options.cc:120-161`). This is independent of
  the option string.

### Provider configuration and scope

- Added `sim.diffusion.execution_provider` to `HardwareConfig::Sim::Diffusion`
  (`include/x2_rl_deploy_controller/hardware_config.h:182-204`). The accepted names are exactly
  `cpu`, `cuda`, and `tensorrt` (`include/x2_rl_deploy_controller/ort_provider_config.h:9-32`).
- The parser rejects unknown names, malformed shapes, unknown mapping fields, negative device IDs,
  TensorRT TF32 disable requests, and TensorRT FP16 requests
  (`src/hardware_config.cc:337-410`). The simulation config now declares `execution_provider: cpu`
  (`config/hardware/x2_sim_diffusion.yaml`).
- `backend.name == "cpu_ort"` remains unchanged in `src/diffusion_bundle.cc:846`. The provider is
  not read from the bundle descriptor.
- Only the D5 denoiser receives the selected provider. The worker receives the provider in explicit
  boot arguments (`src/diffusion_runtime.cc:1289-1306`), parses it after `exec`
  (`src/diffusion_planner_worker.cc:370-465`), and passes it to the denoiser factory. The VAE
  encoder and decoder use the default CPU numerical options (`src/diffusion_numerics.cc:824-825,
  891-892`), and every policy-loader session uses the CPU factory path (`src/policy_loader.cc:212-220,
  356-363, 411-418`).
- The string-form provider API is not used. There is one typed TensorRT append and zero string-form
  append calls (`orchestration/g3a-evidence/structural-checks.out`).

### Startup preload

- `DiffusionControllerLane::Configure()` now validates and stores the closure without creating
  sessions (`src/diffusion_controller_lane.cc:175-223`).
- `DiffusionControllerLane::Preload()` creates the bootstrap encoder, deployment decoder, and
  persistent planner worker before an engagement request (`src/diffusion_controller_lane.cc:226-282`).
  The worker creates its denoiser only after `exec`, as required by the existing worker contract
  (`src/diffusion_planner_worker.cc:447-475`).
- `HardwareRuntime::ConstructRuntime()` invokes `PreloadDiffusionLane()` before any controller
  thread starts (`src/hardware_runtime.cc:438-475` and `src/hardware_runtime.cc:903-931`).
- `Start()` now opens the live snapshot and initializes the D5 owner. It does not create a model
  session after preload (`src/diffusion_controller_lane.cc:289-352`). The test hook
  `preloaded_session_count()` provides an observable owner-process session count
  (`include/x2_rl_deploy_controller/diffusion_controller_lane.h:102-107`).
- Failed owner start releases a preloaded worker before returning (`src/diffusion_controller_lane.cc:304-347`).
  This prevents a stale or absent snapshot from leaking the startup worker.

## Tests and evidence

Evidence files are under `orchestration/g3a-evidence/`.

| Test | Result | Evidence |
|---|---|---|
| `ort_session_options_tests` | PASS. It reads `GetEpDeviceForInputs()`, confirms `CPUExecutionProvider`, compares factory and old CPU session output bytes, and checks unknown/unavailable providers. | `ort-session-options.out` |
| `ort_provider_config_tests` | PASS. It checks CPU and TensorRT config, unknown provider, malformed sequence, TF32 trap, and unknown map field. | `ort-provider-config.out` |
| `diffusion_numerics_tests` | PASS. `failures=0`; seven optional fixture cases were skipped because they were not supplied. | `diffusion-numerics.out` |
| `diffusion_runtime_tests` | PASS. Existing spawned-worker and cleanup protocol suite. | `diffusion-runtime.out` |
| `diffusion_preload_measurement` | PASS. It measured the real CPU encoder, decoder, and worker startup path. | `preload-measurement.out` |
| `diffusion_integration_tests` | PASS. `0 failures`; real closure, real CPU ORT, real worker, startup preload counter, bootstrap, warmup, activation, and cleanup. | `diffusion-integration.out` |
| Structural checks | PASS. Four G5 watchdog expressions, no staged files, no diff whitespace errors, one typed TensorRT append, zero string append, and zero cache options. | `structural-checks.out` |

The integration test's preload proof is a counter, not a source inspection. It asserts two owner
sessions after `Preload()`, then asserts the count is unchanged after `Start()`
(`tests/diffusion_integration_tests.cc:465-485`).

## Exact commands

The following commands were run from the assigned worktree or with absolute paths.

```text
ROOT=/home/agiuser/projects/worktrees/x2_docker/g3a-engine-factory-20261009T235737+0800
ORT=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2
BASE=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/evidence/real-assets
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I "$ROOT/x2_controller/x2_rl_deploy_controller/include" -I "$ORT/include" "$ROOT/x2_controller/x2_rl_deploy_controller/tests/ort_session_options_tests.cc" "$ROOT/x2_controller/x2_rl_deploy_controller/src/ort_session_options.cc" -L "$ORT/lib" -Wl,-rpath,"$ORT/lib" -lonnxruntime -o /tmp/g3a-build/ort_session_options_tests
LD_LIBRARY_PATH="$ORT/lib" /tmp/g3a-build/ort_session_options_tests "$ROOT/x2_controller/x2_rl_deploy_controller/config/rl_model/x2_velocity_standing.onnx"
```

Result: `ORT session-options factory tests: all passed`.

```text
ROOT=/home/agiuser/projects/worktrees/x2_docker/g3a-engine-factory-20261009T235737+0800
c++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -I "$ROOT/x2_controller/x2_rl_deploy_controller/include" "$ROOT/x2_controller/x2_rl_deploy_controller/tests/ort_provider_config_tests.cc" "$ROOT/x2_controller/x2_rl_deploy_controller/src/hardware_config.cc" -lyaml-cpp -o /tmp/g3a-build/ort_provider_config_tests
/tmp/g3a-build/ort_provider_config_tests
```

Result: `ORT provider config tests: all passed`.

```text
ORT=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2
BASE=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/evidence/real-assets
LD_LIBRARY_PATH="$ORT/lib" /tmp/g3a-build/diffusion_numerics_tests "$BASE/bundle/denoiser.onnx" "$BASE/bundle/decoder.onnx" "$BASE/bundle" "$BASE/bundle/stats.json"
/tmp/g3a-build/diffusion_runtime_tests /tmp/g3a-build/x2_diffusion_planner_fixture /tmp/g3a-runtime-g3a.s
LD_LIBRARY_PATH="$ORT/lib" /tmp/g3a-build/diffusion_preload_measurement "$BASE/bundle" /tmp/g3a-build/x2_diffusion_planner_worker
LD_LIBRARY_PATH="$ORT/lib" /tmp/g3a-build/diffusion_integration_tests_final "$BASE/bundle" /tmp/g3a-build/x2_diffusion_planner_worker "$BASE/oracle-v3/oracle_fixture.json"
```

Results: numerical tests passed; runtime tests passed; preload measurement passed; integration
passed with `0 failures`.

```text
grep -c 'now_ms / 1000LL' x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc
git diff --check
git diff --cached --quiet
```

Results: `4`, exit `0`, and exit `0`. No staged files exist.

The CMake configure command was also attempted:

```text
ROOT=/home/agiuser/projects/worktrees/x2_docker/g3a-engine-factory-20261009T235737+0800
cmake -S "$ROOT/x2_controller/x2_rl_deploy_controller" -B /tmp/g3a-cmake -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

Result: not configured. The host has no `ament_cmake` package. This is an environment limitation,
not a source test failure. The relevant standalone targets were compiled with the host ORT 1.23.2
headers and library.

## Revert proofs

The provider, configuration, and preload behaviors have falsifiable tests. The CPU path has a byte
identity test. The exploratory optimization revert below did not bite on this model, so that
semantic-only option check remains a coverage limitation.
The exact revert results are preserved in `orchestration/g3a-evidence/revert-*.out` and summarized in
`revert-summary.txt`.

| Revert | Test after revert | Result |
|---|---|---|
| Removed `RequireAvailableProvider()` and the typed TensorRT append branch from `src/ort_session_options.cc`. | `ort_session_options_tests` | Exit `1`; **2 failure lines**. The unavailable TensorRT request was accepted and its explicit-error assertions failed. |
| Removed the unknown-provider-name validation block from `src/hardware_config.cc`. | `ort_provider_config_tests` | Exit `1`; **2 failure lines**. Unknown-provider refusal and error-name assertions failed. |
| Removed `preloaded_ = true` from `DiffusionControllerLane::Preload()`. | `diffusion_integration_tests` | Exit `1`; **15 failure lines**. Startup preload state, owner start, bootstrap, warmup, activation, and action assertions failed. |

| Exploratory revert: changed the shared factory graph level to `ORT_DISABLE_ALL`. | `ort_session_options_tests` | Exit `0`; **0 failure lines**. The standing model produced identical bytes. The source was restored. This is a test-coverage limitation for this semantic-only option change, not a provider or preload revert proof. |

Each reverted source file was restored with `cmp` before the final passing run. The exploratory source
was also restored before the final passing run.

## Not verified

- The actual TensorRT execution path on the Orin was **not verified**. PC2 is offline, and this
  path needs the GPU. The typed TensorRT call and measured option traps are implemented from the
  provider-probe evidence, but no TensorRT session was created in this round.
- CUDA execution was not verified.
- No PC2 command, live robot, DDS run, controller launch, physical test, or simulator engagement
  was run.
- No engine cache was tested or added. The no-cache source check passed.
- The ROS/ament CMake build was not run because `ament_cmake` is unavailable on this host.

## Accepted preload consequences

The startup worker holds its memory while idle. Exact worker cleanup is an end-of-process property
for the normal run. A later explicit prepare can create a fresh lane after a fault or reset. These
are the accepted consequences in decision 24 of the primary plan
(`/home/agiuser/projects/x2_docker/docs/plan/PLAN-runner-ownership-refactor.md`, decision 24).

## Questions paused

None. The provider scope stays limited to the D5 denoiser. No CPU session was widened to CUDA or
TensorRT. No engine-cache strategy was introduced. No PC2 workaround was attempted.
