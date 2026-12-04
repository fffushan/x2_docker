# Container verification: the whole integrated branch builds under ROS Humble / ament

Parent-run 2026-10-10 (+08). This closes the gap recorded in the G1b, G2 and G3a records: until now
the branch had **never been configured or built in a real ROS/ament environment**, because
`ament_cmake` is absent on the host. Only the container has it.

## What was run

In the `x2-humble` container, on the **integrated** gate branch (`af5823f` = G0 + G1a + G1b-0 + G1b +
G2 + G3a), with private build and install prefixes so nothing shared was disturbed:

```
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:/usr/local:$CMAKE_PREFIX_PATH
cd /work/worktrees/x2_docker/runner-seam-20261009T160517+0800/x2_controller
colcon build --build-base /tmp/int-build --install-base /tmp/int-install \
  --packages-select x2_rl_deploy_controller --cmake-args -DBUILD_TESTING=ON
```

## Result: the build passes

```
Starting >>> x2_rl_deploy_controller
Finished <<< x2_rl_deploy_controller [27.4s]
Summary: 1 package finished [27.5s]
COLCON_RC=0
```

Every declared target was produced, including the new ones from each gate: `x2_runner_tests` (G1b),
`x2_policy_manager_tests` (G0), `x2_ort_provider_config_tests` and `x2_ort_session_options_tests`
(G3a), alongside `x2_diffusion_integration_tests`, `x2_diffusion_planner_worker` and
`x2_diffusion_preload_measurement`. So the CMake changes across G1b, G2 and G3a configure and build
against the real ROS Humble, AimDK and ONNX Runtime dependencies.

## `ctest`: 15 of 21 pass, and none of the failures is a regression

`ctest` reported 71% passing. Six failures. To avoid reporting a pre-existing failure as a regression,
the same build and `ctest` were run on the branch's base commit `3e5c9d6` in a throwaway worktree.

| Test | Base `3e5c9d6` | Integrated `af5823f` | Verdict |
|---|---|---|---|
| `loader_contract_tests` | FAIL | FAIL | **pre-existing** |
| `flake8`, `lint_cmake`, `pep257`, `uncrustify` | FAIL | FAIL | **pre-existing** (style linters) |
| `diffusion_preload_measurement` | not present | FAIL | **environment only**, see below |

No failure appears on the integrated branch that does not already appear on the base, except one that
is new only because the test target is new.

### Why `diffusion_preload_measurement` fails under `ctest`, and why it is not a defect

The registered command passes the CMake cache default bundle directory, which is a **host** path:

```
.../x2_diffusion_preload_measurement \
  "/home/agiuser/projects/x2_docker/x2_controller/x2_rl_deploy_controller/config/rl_model/tennis-d5-cpu" \
  "/tmp/int-build/x2_rl_deploy_controller/x2_diffusion_planner_worker"
```

`/home/agiuser/projects` does not exist inside the container; the container sees that tree at `/work`.
The tool reported `measurement blocked: bundle directory is not available: <that path>` — that is, it
**failed explicitly instead of substituting a synthetic asset**, which is the invariant it is supposed
to hold. The bundle does exist at `/work/x2_docker/.../tennis-d5-cpu`, and the same binary run with a
valid bundle path passes: the parent ran it with real assets and got encoder 18.2 ms, decoder 6.8 ms,
planner start 222 ms, first valid plan 264 ms, parent RSS ~242.9 MiB, matching the `29db210` baseline.

So the fix, if wanted, is a build-system one: make the cache default a path that is valid in whichever
environment the build runs. It is not a defect in the gate.

## Also visible, and pre-existing

`policy_catalog.cc:423` emits an `unused parameter 'key'` warning under `-Wunused-parameter`. It is
present in the base commit's container build too, so no gate introduced it.

## What this does not cover

- No execution of the controller, no simulator, no DDS, no robot.
- The linters are not fixed here, and `loader_contract_tests` is not diagnosed here; both predate this
  refactor.
- No GPU or TensorRT path.

## Re-run after G3b (2026-10-10, +08)

The same build and `ctest` were repeated on the tree that now includes G3b (`e19b1b8`), with a fresh
private prefix:

```
COLCON_RC=0
Finished <<< x2_rl_deploy_controller [28.1s]
```

The two targets G3b added, `x2_diffusion_runner_tests` and `x2_diffusion_runtime_tests`, are built and
**both pass** in the real ROS environment. Here `diffusion_runtime_tests` receives its registered
fixture argument, which is exactly what the host build lacked.

The failing set is **identical to the run before G3b** — `loader_contract_tests`,
`diffusion_preload_measurement`, and the four style linters — so **G3b introduces no new failure**, and
the earlier base-commit comparison still explains all six: five are pre-existing, one is the host path
in a CMake cache default.

## Re-run after G3c (2026-10-10, +08)

Same build and `ctest` on the tree including G3c (`d27fad8`):

```
COLCON_RC=0
Finished <<< x2_rl_deploy_controller [28.1s]
```

**`diffusion_runner_tests` passed 20 of 20 runs through `ctest`.** That matters because the suite was
10% flaky before this round; the fix is confirmed in the registered, real-environment invocation and
not only in the parent's hand-built one.

The failing set is again **identical** — `loader_contract_tests`, `diffusion_preload_measurement` and
the four style linters — so G3c introduces no new failure either.

## Lint delta attributable to this refactor (2026-10-10, +08)

The container `ctest` leaves the style linters red, and they were red on the base commit too, so the
raw failure is not informative. The parent compared the two build trees' linter result files to find
out whether **this refactor added** lint debt.

| Linter | Base `3e5c9d6` | Branch `d27fad8` | Delta |
|---|---|---|---|
| `flake8` | 565 | 565 | none |
| `pep257` | 41 | 41 | none |
| `cppcheck` | 0 | 0 | none |
| `uncrustify` | tool invocation fails on both | same | none (a tool failure, not violations) |
| **`lint_cmake`** | **11** | **19** | **+8** |

The `lint_cmake` delta is real and attributable to the CMake targets each gate added. Inspecting the
violations on both sides shows they are **the same two kinds on both sides** — `Lines should be <= 140
characters long` and `Weird indentation; use 2 spaces` — and the base commit already had eleven of
them. The additions follow the surrounding file's established convention (two-space command indent,
four-space continuation lines), which is what the linter disagrees with.

**Not fixed, deliberately.** Making `lint_cmake` green for the added lines would mean either
diverging from the style of every neighbouring block in the same file, or re-indenting the whole
`CMakeLists.txt` — a large change unrelated to this refactor, in a file the refactor only appends to,
whose linter was already failing. Recorded so the debt is attributed rather than discovered later.

`uncrustify` deserves its own note: it reports zero style violations but the tool invocation itself
fails on both trees, so its `ctest` red is a tooling problem that predates this work and is not a
statement about the source.
