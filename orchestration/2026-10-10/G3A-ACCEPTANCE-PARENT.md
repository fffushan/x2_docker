# G3a acceptance: the ORT engine factory, the config-selected D5 provider, and startup preload

Gate G3a of the controller runner/ownership refactor. Parent-verified 2026-10-10 (+08).
Implementation, validation evidence and limitations are stated separately.

## What was delivered

| File | Role |
|---|---|
| `include/.../ort_provider_config.h` | `OrtExecutionProviderConfig`, defaulting to `cpu`, with the name-to-EP mapping |
| `include/.../ort_session_options.h` + `src/ort_session_options.cc` | the single factory that builds session options and the only place that appends a provider |
| `src/diffusion_planner_worker.cc` | the D5 denoiser session now takes the configured provider |
| `src/diffusion_numerics.cc` | provider threaded through, defaulting to CPU |
| `src/hardware_config.{h,cc}` | parses `sim.diffusion.execution_provider` |
| `config/hardware/x2_sim_diffusion.yaml` | the new field, set to `cpu` |
| `src/hardware_runtime.{h,cc}` | startup preload; `Preload` split from `Start` |
| `src/diffusion_controller_lane.{h,cc}` | `preloaded()` state and the preload path |
| `tests/ort_session_options_tests.cc`, `tests/ort_provider_config_tests.cc` | new offline suites |
| `orchestration/g3a-evidence/` | the writer's raw outputs |

**Decision 29 is enforced structurally, not by convention.** The provider field is named
`denoiser_execution_provider`; `policy_loader.cc:74` and `diffusion_numerics.cc:216` both default to
`cpu`; the only call site that supplies a non-CPU value is the D5 lane reading its own config field.
`AppendExecutionProvider` appears in exactly one file.

**Decision 28 holds:** no engine cache option exists anywhere in production source.

**Decision 27 holds:** the provider is a controller-config value, and `diffusion_bundle.cc:846` still
requires `backend.name == "cpu_ort"`, so the bundle descriptor and the installed release are unchanged.

## Parent verification, reproduced independently

| Check | Result |
|---|---|
| `ort_session_options_tests` built and run by the parent | all passed, exit 0 |
| `ort_provider_config_tests` built and run by the parent | all passed, exit 0 |
| **Offline D5 integration**, real closure + real worker + deterministic planner | **all passed, 0 failures, exit 0** |
| Preload path exercised end-to-end with real assets | encoder 18.2 ms, decoder 6.8 ms, planner start 222 ms, first valid plan 264 ms, parent RSS ~242.9 MiB — matching `29db210` and the writer |
| Worker reaped after the measurement | no leftover process |
| CMakeLists change | additive only: one source added per ORT target, two new test targets, nothing removed |
| G5 watchdog sites | 4, unchanged |
| Startup ordering | `PreloadDiffusionLane` at `hardware_runtime.cc:471` inside `ConstructRuntime` (`:306`), threads created at `:599-601` |

### The fail-closed contract — the parent's own probe

The parent wrote and ran its own probe against the real production `ort_session_options.cc` and the
host's CPU-only ONNX Runtime 1.23.2 (`available providers: CPUExecutionProvider`). **9 of 9 refusals
observed**, exit 0:

```
cpu                          ok=1
cuda (unavailable here)      ok=0  configured ONNX Runtime execution provider 'cuda' is not available in this build
tensorrt (unavailable here)  ok=0  configured ONNX Runtime execution provider 'tensorrt' is not available in this build
unknown name                 ok=0  execution provider must be one of 'cpu', 'cuda' or 'tensorrt'
wrong-case name              ok=0  execution provider must be one of 'cpu', 'cuda' or 'tensorrt'
tensorrt tf32 disabled       ok=0  TensorRT TF32 cannot be disabled through ONNX Runtime options in this release
tensorrt fp16 enabled        ok=0  TensorRT FP16 is disabled for the validated D5 configuration
negative device id           ok=0  execution provider device_id must be >= 0
zero intra-op threads        ok=0  ORT intra-op thread count must be > 0
zero inter-op threads        ok=0  ORT inter-op thread count must be > 0 when specified
```

No silent CPU fallback exists for an unavailable provider. That is the property the plan named as the
one to test hardest, and it is verified by the parent rather than accepted on report.

The parent also read the enforcement at construction: `diffusion_numerics.cc:786` calls
`VerifyOrtSessionProvider(session, provider, error)`, which reads the **constructed session's**
`GetEpDeviceForInputs()` rather than the option string, and the D5 denoiser model is **rejected** if
the session's provider does not match the configuration.

### TensorRT options, exactly as measured

The typed `AppendExecutionProvider_TensorRT_V2` call is used; the string form is absent. `trt_fp16_enable`
and `trt_int8_enable` are set to 0; `trt_max_partition_iterations=1000` and `trt_min_subgraph_size=1`
are set explicitly; and `trt_tf32_enable` is deliberately **not** passed, with a comment recording that
ONNX Runtime 1.23.0 and 1.24.0 reject that key and that TF32 comes from TensorRT's fp32 builder default
once fp16 is off. Both measured constraints are additionally refused at configuration time.

## The parent's own revert

Disabling the two TensorRT constraint guards changed the refusal **reason** for the `tf32 disabled` and
`fp16 enabled` cases from the specific constraint message to the provider-availability message, while
the accept/reject verdict stayed the same. So the guards are load-bearing, but on a CPU-only host the
availability check masks their consequence. **The consequence of removing them — a silent FP16 run —
can only be observed on a host where TensorRT is actually available.** That is recorded as a limitation,
not as a verified property.

## What this record does NOT cover

- **TensorRT and CUDA execution were not verified.** PC2 is offline. No GPU path ran anywhere, so the
  1.81 ms-per-pass TF32 figure remains a measurement from the earlier probe, not a property of this code.
- **No ROS or ament build.** `ament_cmake` is unavailable on this host, so the CMake change is
  validated as a text change and by direct compilation of the affected sources, not by a configure.
  One pre-existing warning is visible when `policy_catalog.cc` is compiled with `-Wunused-parameter`;
  that file was not touched by this gate.
- No live controller, simulator, DDS run, simulator engagement or robot.
- The manager is still not integrated into `HardwareRuntime`; the ten direct `active_policy_`
  assignment sites are untouched, and gate G2b remains undecided.
- **Parent harness note, recorded because it nearly produced a false alarm.** The parent's first two
  integration runs failed 15 ways, entirely from its own misconfiguration: the test resolves the
  deterministic planner fixture as `argv[2]`'s sibling directory
  (`diffusion_integration_tests.cc:916`), and the fixture worker refuses a bundle whose denoiser lacks
  the `FXD1` marker. Passing the real worker with the fixture beside it passes 0 failures. No defect in
  this gate was involved.
