# G1b acceptance: the four source runners, behind the seam, with injected engines

Gate G1b of the controller runner/ownership refactor. Parent-verified 2026-10-09/10 (+08). This
record states implementation, validation evidence, and limitations separately.

## What was delivered

Branch `fxy/runner-seam-20261009T160517+0800`. Five new files and one additive CMake target:

| File | Role |
|---|---|
| `include/x2_rl_deploy_controller/policy_engine.h` | ROS-free, ORT-free action-engine boundary (`PolicyEngine`, `EngineInput`, `EngineOutput`) |
| `include/x2_rl_deploy_controller/ort_policy_engine.h` + `src/ort_policy_engine.cc` | the ONNX Runtime implementation of that boundary |
| `include/x2_rl_deploy_controller/source_runners.h` + `src/source_runners.cc` | `SourceRunnerBase` and the four runners: `StandingRunner`, `TrackingRunner`, `VendorRunner`, `JointDefaultRunner` |
| `tests/runner_tests.cc` + CMake `x2_runner_tests` | the offline proof target |

The CMakeLists change is additive: it adds the two production sources to the controller target, adds
`source_runners.cc` and `policy_manager.cc` to `x2_command_path_tests` so the frozen baseline keeps
its meaning, and adds the `x2_runner_tests` target. Nothing else in that file changes.

## Parent verification, run independently

| Check | Result |
|---|---|
| Build `-Wall -Wextra -Wpedantic`, 12 sources + test | exit 0, **0 warnings** |
| Runner suite | exit 0; see the four sub-results below |
| **Canonical stream byte-identity** | **`6766acf674c59ad0…` — identical to the frozen G1a baseline, confirmed by the parent's own run and its own `cmp`** |
| `policy_manager_tests` | exit 0 |
| `command_path_tests` | exit 0 |
| `ort_policy_engine.cc` against ORT 1.23.2 headers | exit 0, **0 warnings** |
| G5 watchdog sites untouched | `grep -c 'now_ms / 1000LL'` = **4** |
| `hardware_runtime.cc` | unmodified |
| Runner files ORT-free | 0 ORT references in `source_runners.{h,cc}` |
| G1a baseline unchanged | `6766acf674c59ad0…` |

Sub-results from the suite:

```
hold cadence: PASS control_steps=25 manager_ticks=2
tracking acknowledgement: PASS reference_step=1.0
blocking warm: PASS warm_ms=0 owner_fresh=12 successor_runs=1
runner tests: PASS
byte identity: PASS (27087 bytes)
```

## The parent's own revert proof of the decisive property

The writer first proposed accepting a `Produce` that waits on its own service thread, reported as an
unimplemented runtime limit. That was rejected. This is the parent's independent proof that the
delivered design does not have that defect, and that the test bites.

The delivered mechanism is: `RunEngine` **posts** the observation to the service thread and returns
the latest completed candidate **for the current generation**, or no candidate. A completion from an
older generation is consumed but used only as evidence, so it can never satisfy a newer tick.

Revert applied by the parent: block until the posted inference completes (`unique_lock` plus a wait
loop in `RunEngine`, backup `/tmp/source_runners.cc.orig`, sha256 `7fd958c92562da78…`).

Result: **12 failures, exit 1**, including

```
FAIL runner_tests.cc:674: !manager.Tick(++tick).ownership_transferred
FAIL runner_tests.cc:677: produce_elapsed < 100
FAIL runner_tests.cc:685: tick_elapsed < 100
FAIL runner_tests.cc:686: manager.owner() == "owner"      (five times)
```

A blocking `Produce` does not merely run slowly. It **loses ownership**. That is the `a`+7 failure
class, reproduced on demand, and it is why the ruling stands on measurement rather than argument.
The file was then restored byte-identically (`cmp` identical, hash matches), rebuilt clean, and the
suite returned to PASS with byte identity intact.

## The writer's five revert proofs, preserved

Recovered from `/tmp` into `orchestration/g1b-evidence/` (the run was killed mid-verification and its
written handoff never arrived).

| Revert | Failures | Property it proves |
|---|---|---|
| `revert-begin` | 2 (`runner == baseline`, `direct == runner`) | the byte-identity claim depends on the composition path |
| `revert-hold` | 6, incl. `0.5055… != 0.2444…` | the 500 Hz `JOINT_DEFAULT` hold cadence |
| `revert-ref` | 1 (`reference_after_produce == 1.0`) | `Produce` must not advance the tracking reference |
| `revert-sync` | 3 (`prepare_thread != this_thread`, `warm_ms < 100`, `prepare_finished`) | `Prepare` runs on the successor's own thread and `Warm()` does not block |
| `revert-blocking` | 6 (`produce_elapsed < 100`, `tick_elapsed < 100`, `manager.owner() == "owner"`) | non-blocking `Produce` |

## What this record does NOT cover

- **The live smoke test of decision 23 has not run.** PC2 is offline and no live engagement was
  authorised. Gate G1's pass criterion therefore remains **partly unmet**, and G1 is not closed on
  offline evidence alone.
- No ROS or ament build of this branch. The CMake change is additive and boundaried, the two new
  sources compile offline, and `ort_policy_engine.cc` was compiled against real ORT headers, but no
  container configure has been run.
- No GPU or TensorRT execution. No simulator. No robot.
- The writer's own handoff is absent: run `aa3d1eb0` hit its 2-hour deadline during its final
  verification pass. Everything above was reproduced or recovered by the parent.

## Withdrawal carried out in the same pass

The portable D5 plan-latency measurement tool was withdrawn by operator instruction: its source, its
CMake target, and the now-dead `X2_D5_PLAN_LATENCY_ENABLE_CUDA` option were removed. The
`x2_diffusion_preload_measurement` target is a different tool, committed in `29db210`, and was kept.
The reason and the consequence are recorded in the plan's section 9.
