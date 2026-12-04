# G0 acceptance record — policy runner and ownership seam

Status: accepted on this branch. Not merged to the primary repository.

Merge rule: merge `fxy/runner-seam-20261009T160517+0800` into
`fxy/test/diffusion-controller` after the whole runner/ownership refactoring is complete
(G0 to G5). Do not merge at G0.

## Artifact set

Branch `fxy/runner-seam-20261009T160517+0800`, base `3e5c9d6`.

| File | SHA-256 |
| --- | --- |
| `docs/plan/PLAN-runner-ownership-seam.md` | `a3b7c25a54855a5cc26973a4e25180740a5a96b4acc33e61a17cfc742cbc57e4` |
| `include/.../policy_runner.h` | `ca7d9d8e35c8b386f53982521b8e39a931715332b17ee45b8cd7f9ee3f8f5211` |
| `include/.../policy_observation_adapter.h` | `21988b771129c5099521cc419e89367ca84f4e949129ad01f360926ab4fb4aa1` |
| `include/.../policy_manager.h` | `a71f43416effde9d703f4e59b4e1817c092ff9a3a06f35389596d1bb4e6b83a9` |
| `src/policy_manager.cc` | `63853041818f0f8a951cfbc550560404e287605a935d760b1114c00a15ce00d8` |
| `tests/policy_manager_tests.cc` | `3f1c9065e6fce23069e68cd2a5f701a83a3eb12e436170b6307d88c214c32983` |
| `CMakeLists.txt` | `9b5bac8407a8d489df2db0d911a777301a4133d9d17bb6fe09e50b8f29387930` |

`include/.../` means `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/`.

The file `CMakeLists.txt` has an additive change only. It registers the test target.

`src/policy_manager.cc` is the author's output. It is unmodified by the parent.
`tests/policy_manager_tests.cc` carries one parent change. It extends the cadence admission
test. The reason is item 6c below.

## Review record

Three review rounds examined this seam. Review round 1 found 12 defects. Review round 2 found
8 defects. The strict round 3 examined six items only and returned nine verdicts.

| Item | Verdict |
| --- | --- |
| 1. A runner that faults during the commit must not become the owner. | fixed |
| 2. A stale same-epoch candidate must not be accepted after `Reengage()`. | fixed |
| 3. A faulted warming runner must be stopped, its slot cleared, re-warm blocked. | fixed |
| 4. One runner's `Reengage()` must not erase another runner's observation. | fixed |
| 5. A callback exception must abort the tick and preserve the latch. | fixed |
| 6a. `READY` returns to `kWarming` when a later readiness check is false. | fixed |
| 6b. Owner-output, successor-output and commit counters are separate. | fixed |
| 6c. The cadence admission rule is documented and tested. | not fixed, then closed |

Item 6c was a test-coverage gap, not a functional defect. The predicate was already correct:
`Finite(hz) && hz > 0.0 && minimum_ready_window_ticks > 0`. The test exercised `hz = 0.0`
only. The parent added three arms: NaN rate, infinite rate, and zero readiness window. The
parent then reverted the predicate to `hz > 0.0` and observed 4 test failures. The parent
restored the predicate and observed a pass.

## Parent verification

The parent reproduced defects 1 to 5 with its own harness. The same harness found those
defects in the previous revision. All five now fail closed.

| Check | Result |
| --- | --- |
| Items 1 to 5 | verified by parent reproducers |
| Items 6a, 6b | verified by source reading, parent and reviewer |
| Item 6c | verified by the extended test, with a revert proof |
| Compile | clean under `-Wall -Wextra`, zero warnings |
| Test suite | all tests pass, exit status 0 |

Evidence: `logs/diagnostics/runner-seam-review-20261009/` in the primary checkout, files
`revision2-verification-reproducers.cc`, `revision2-verification.txt` and
`revision2-strict-review.txt`.

## Limits of this verification

- The seam is not integrated. No software builds it yet. The check above compiles three
  translation units directly. The CMake target is not built. No ROS and no ONNX Runtime code
  is linked.
- Review round 3 examined the six listed items only. The remaining source in
  `policy_manager.cc` is not re-examined after revision 2. Revision 2 changed the commit
  path, the fault path, the observation store, the counters and the `READY` handling.
- The action watchdog unit defect is not fixed here. It is gate G5 by decision.
- No live controller, no simulator and no hardware was used. Live stability is not tested.
- G1 integration is the first check that exercises the real standing, PPO and D5 paths.

## Known gaps for later gates

The reviewer recorded these. They belong to G1 and G2.

- The vector width and scalar conversion rule for `velocity` and `effort` is not defined.
- The blend duration and blend state are not explicit.
- `BeginOwnership` receives `HandoverContext{}`. Measured positions are absent at first
  engagement.
- `Reengage()` has no runner reset and no epoch-setter callback.
- The manager latch is clearable by `Reengage()`. `SafetySupervisor` has no clear path.
