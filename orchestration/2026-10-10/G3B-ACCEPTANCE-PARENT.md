# G3b acceptance: the D5 runner behind the seam

Gate G3b, the second half of gate G3. Parent-verified 2026-10-10 (+08). Implementation, validation
evidence and limitations are stated separately.

## What was delivered

| File | Role |
|---|---|
| `include/.../diffusion_runner.h` + `src/diffusion_runner.cc` | `DiffusionRunner`, the sixth runner. `PolicyRunner` with `Warm`, `IsReady`, `Produce` |
| `src/diffusion_lane_backend.cc` | `DiffusionControllerLaneBackend`, the production backend that retains the preloaded lane; `MakeDiffusionRunnerBackend` |
| `src/diffusion_controller_lane.{h,cc}`, `src/diffusion_runtime.{h,cc}` | lane extensions: READY preview, standby reset, receipt rejection, generation updates, cleanup status |
| `tests/diffusion_runner_tests.cc` + CMake `x2_diffusion_runner_tests` | the runner proof |
| `tests/diffusion_runtime_tests.cc` | extended lifecycle cases |
| `orchestration/g3b-evidence/` | the writer's raw outputs |

The runner is ORT-free and ROS-free (0 references to `onnxruntime`, `Ort::`, `rclcpp`, `aimdk`), and
its test target links neither ORT nor yaml-cpp, so the runner is exercised against a scripted backend
while the production backend lives in `diffusion_lane_backend.cc`.

The header documents the required shape, and the code matches it: `Warm()` starts preparation on the
runner's service thread and returns immediately; `Produce()` posts a request and returns the latest
completed candidate or no candidate; a standby clears the episode so a later `Warm()` starts with
eight fresh absent rows, which is decision 31.

## Parent verification, reproduced independently

| Check | Result |
|---|---|
| **`hardware_runtime.{h,cc}` byte-unchanged** | **yes** — the brief's hard constraint held |
| Nine suites built `-Wall -Wextra -Wpedantic` | all exit 0, **0 warnings each** |
| `diffusion_runner_tests` | PASS (879 ms) |
| `diffusion_runtime_tests` | all passed, exit 0, once invoked as registered |
| `policy_manager_tests`, `command_path_tests`, `vae_runtime_tests`, `safety_time_tests`, both ORT suites | all pass |
| `runner_tests` + canonical stream | PASS; **byte-identical to the frozen baseline**, my own run and `cmp` |
| G5 watchdog sites | 4, unchanged |
| Run time | the delivered runner suite completes in **879 ms**, so nothing hangs |

### One harness correction the parent had to make, recorded because it nearly read as a defect

The parent's first run of `diffusion_runtime_tests` reported **1 failure**: `the fixture executable
path argument is required`. The registered test takes `$<TARGET_FILE:x2_diffusion_planner_fixture>` as
its argument. Rebuilt the fixture from the current tree and re-ran with it: **all passed, exit 0**. No
defect was involved.

## The writer's reverts, and the one it refused to count

Eleven reverts produced counted failures: `activation` 1, `cleanup` 5, `fault` 3, `preview` 3,
`produce` 1, `ready` 5, `receipt` 4, `reentry` 3, `standby` 3, `warm` 1, `warmup` 2.

**`revert-produce-blocking` exited `124` with 0 failure lines, and the writer explicitly refused to
count it as evidence.** That is the right call, and the parent's own attempt behaved consistently. It
matters, so it is recorded as a limitation rather than buried:

**The D5 runner's non-blocking property is guarded by a test that hangs rather than by a clean
failure.** For the sibling runners the same property produced counted failures (12 in G1b, 14 in G2).
Here, making `Produce` wait deadlocks the run, so the falsification manifests as a timeout. A hung
test is weak evidence and a poor CI citizen: a future reader cannot distinguish it from an
infrastructure stall. The delivered code does not hang — its suite completes in 879 ms — but the
guard should be replaced by a bounded wait that fails, not hangs.

**Parent reproduction attempt, and its honest outcome.** The parent tried to reproduce this revert
itself and mis-anchored the source edit three times; the joined anchor string never matched this
file's real bytes. **It did not reproduce the revert, and says so rather than implying otherwise.**
What the parent does rely on: `DiffusionRunner::Produce` posts a request and returns
`NoCandidate()` with no wait, read directly at `diffusion_runner.cc:381`; the writer's attempt hung;
and the identical property produced counted failures for both sibling runners.

## What this record does NOT cover

- **The runner was not exercised against the real D5 closure.** There is no test that constructs
  `DiffusionRunner` with `MakeDiffusionRunnerBackend`; the production backend is compiled into the
  controller target but never driven by a test. So the seam between the runner and the real lane is
  compiled and unexercised. This is the largest remaining gap in G3.
- No simulator, controller, DDS run, robot, GPU or TensorRT execution. No PC2.
- Runtime adoption remains outside this gate, and **G2b is still undecided** (plan section 7).
- Consequently **G3 is not closed**: G3b's own criterion includes a bounded sim rehearsal through the
  new chain, and that has not run.
