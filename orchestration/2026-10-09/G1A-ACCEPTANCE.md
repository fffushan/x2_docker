# G1a acceptance record

Status: **complete on this branch.** Not merged; the merge happens once, when the whole refactor is
done (master-plan decision 20).

G1a makes the command path observable and drivable offline. It does **not** wrap any command source as
a runner; that is G1b.

## Deliverables

| File | Role |
| --- | --- |
| `include/.../command_composition.h`, `src/command_composition.cc` | ROS-free composition, extracted from `PublishGroupCommands` |
| `include/.../canonical_command_trace.h`, `src/canonical_command_trace.cc` | deterministic CSV sink, opt-in |
| `tests/command_path_tests.cc` + CTest `command_path_tests` | composition tests, trace tests, four-scenario scripted harness |
| `src/hardware_runtime.cc`, `include/.../hardware_runtime.h` | use the composer; keep the stamp, message build and publish in the runtime |
| `CMakeLists.txt` | additive: two sources added to the controller, new test target registered |

The runtime sink is off unless `X2_CANONICAL_COMMAND_TRACE_PATH` is set.

## Parent verification

**1. The extraction is equivalent.** The composer is a verbatim transcription of the old inline loop:
same `owned` test, same never-commanded-yet skip, same zero velocity and effort, same conditional
stiffness and damping fallbacks. The only semantic risk was replacing the runtime member `group_order_`
with a fixed table; `group_order_` is assigned once in `BuildJointTables()` and never reassigned, so the
two are identical. This was then proven by execution, not by reading: a differential harness that
transcribes the old loop (`orchestration/g1a-verification/old_inline_vs_extracted.cc`) agrees with the
extracted composer over 3000 generated cases — `0 mismatches`.

**2. Both test sets are falsifiable** (`orchestration/g1a-verification/revert-checks.txt`):

| Reverted rule | Scripted harness | Differential test |
| --- | --- | --- |
| delivered source | PASS, 0 failures | 0 / 3000 |
| dispatch group order | 7 failures | 3000 / 3000 |
| velocity and effort non-zero | 2 failures | 2966 / 3000 |
| omitted-joint fallback removed | 2 failures | 1734 / 3000 |
| trace precision 17 to 6 | 1 failure | 0 / 3000 |

Both files were then restored byte-identically, and the restored harness passes.

**3. The canonical stream is deterministic.** Three independent captures were byte-identical at
`6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`, and the trace returns to that
exact hash after every revert experiment is undone.

**4. The worktree really compiles.** With the primary's cached build directory bypassed:

- `Finished <<< x2_rl_deploy_controller [24.8s]`, `Summary: 1 package finished`, no errors;
- binary at `~/ws-g1a/install/.../x2_rl_deploy_controller`, built `2026-10-09 20:58:58`;
- contains `ComposeCommandGroups` (1 symbol), `CanonicalCommandTrace` (12 symbols) and the
  `X2_CANONICAL_COMMAND_TRACE_PATH` string, so the G1a code is genuinely in the binary;
- 11 warnings across three sites: `hardware_runtime.cc:495` (format), `policy_catalog.cc:423`
  (unused parameter, 8 occurrences), `hardware_logic_tests.cc:2755` (range-loop). All three are
  pre-existing. The `hardware_runtime.cc` one is the same statement as line 494 in base `3e5c9d6`,
  renumbered by G1a's single added include. **No warning names a G1a file.**

**5. Baseline frozen for G1b.** `orchestration/g1a-baseline/canonical-command-stream.csv`,
`sha256 6766acf6…`, 404 lines: 13 composed commands of 31 joints (arm 14, leg 12, waist 3, head 2),
covering standing, PPO/tracking, the 29-joint vendor contract, and `JOINT_DEFAULT` transition through
hold, all from fixed inputs.

**6. Stop-lines held.** The seam files are untouched. The four seconds-passing safety sites are still
`now_ms / 1000LL` and the eight correct sites still pass `NowUs() / 1000LL`. The tracking reference still
advances at inference consumption, before publication. The new units contain no `rclcpp`, `aimdk`,
`onnxruntime` or `Ort::`.

## Recorded deviation

The specification for the sink asked for tick, generation and runner fields. The delivered format is
`group,joint,position,velocity,effort,stiffness,damping`. The runner field is meaningless before any
wrapping exists. The missing tick costs diagnosability: byte-identity still proves the whole stream is
unchanged, but locating where a mismatch begins is harder.

**The columns are frozen.** G1b must produce the same format. Adding a column in G1b would invalidate
this baseline instead of testing against it.

## Limits

- The offline comparison covers the runner wrapping and the manager. It does **not** cover
  `ControlLoop`'s own `active_policy_` and generation dispatch, which lives inside the ROS runtime.
- The runtime sink writes on every publish, so at 500 Hz it is file I/O inside the control loop. It is
  opt-in and off by default. **Run the live smoke test with it off** so it cannot confound the result.
- No simulator, controller, DDS process or hardware was used for G1a.

## Build trap found during acceptance

`./build_controller.sh sim` run from a worktree reports success while compiling nothing: the container's
colcon build directory is pinned to `CMAKE_HOME_DIRECTORY=/work/x2_docker/...` (the primary checkout), so
`x2_rl_deploy_controller` "finishes" in 0.09s. The installed binary had zero G1a symbols. Worktree
builds must use an isolated prefix, for example:

```text
./x2-dev.sh run 'set -e; mkdir -p ~/ws-g1a; cd ~/ws-g1a; source /opt/ros/humble/setup.bash; \
  source ~/ws/install/setup.bash; colcon build --build-base /home/dev/ws-g1a/build \
  --install-base /home/dev/ws-g1a/install --paths /work/worktrees/<...>/x2_rl_deploy_controller'
```

Check by symbol, never by exit status.
