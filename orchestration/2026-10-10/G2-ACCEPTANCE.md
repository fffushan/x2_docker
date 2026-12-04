# G2 acceptance: the VAE runner and the manager-owned harness release

Gate G2 of the controller runner/ownership refactor, **reduced scope**. Parent-verified 2026-10-10
(+08). Implementation, validation evidence and limitations are stated separately.

## Scope, and why it is smaller than the gate row

The G2 row originally read: VAE runner, move the harness release to the manager, route `a`+6 through
the manager, use `Reengage`. The writer stopped and asked a scoping question rather than inventing an
architecture, and it was right to. **No gate row makes the runtime adopt the manager.** G2's routing
sentence silently assumed a live manager inside `hardware_runtime.cc`; there is no manager member, no
runner registration, no observation feed, no `Tick()` call and no publishing from
`ReadPublishable()`.

Both obvious answers were declined. A ROS-free router seam with static delegation would let this gate
claim "routed through the manager" while ownership still transfers by direct assignment, which is the
superficial-compliance failure named as risk 7. Full `HardwareRuntime` integration inside G2 was
declined as a side effect of a routing sentence, because it is the largest and most safety-relevant
change in the refactor.

So the `a`+6 routing is **not** in this gate. It is now the single open question in section 7 of the
plan, with a recommended dedicated gate G2b. `hardware_runtime.cc` and `hardware_runtime.h` are
**byte-unchanged**, and the four G5 watchdog sites remain, so the gap stays visible.

## What was delivered

| File | Role |
|---|---|
| `include/.../vae_runner.h` + `src/vae_runner.cc` | `VaeRunner`, the fifth source runner, wrapping the `VAE_TRACKING` lane |
| `include/.../sim_harness_release_listener.h` + `src/sim_harness_release_listener.cc` | the manager-owned release listener |
| `include/.../policy_manager.h` + `src/policy_manager.cc` | `OwnershipChangeEvent` and the ownership-change listener hook |
| `include/.../policy_engine.h`, `source_runners.{h,cc}` | shared engine/runner plumbing the new runner reuses |
| `tests/runner_tests.cc`, `tests/policy_manager_tests.cc` | the offline proofs |

`VaeRunner` follows the G1b pattern exactly: injected engine, its own service thread, non-blocking
`Produce`, history that is not carried across a standby, and a reference clock that advances only
after a manager acceptance receipt.

The listener **calls the real `SimHarnessReleaseDue`** rather than reimplementing its branches. That is
better than the brief asked for: the two branches cannot drift from the production predicate. It also
performs **no file I/O** — the write is an injected callback — so the runtime call site can move later
without reworking the listener. Its one-shot guard is exchanged before the write and is not retried
after a failure, which matches `SimReleaseHarness`.

## Parent verification, reproduced independently

| Check | Result |
|---|---|
| Five suites built `-Wall -Wextra -Wpedantic` | all exit 0, **0 warnings each** |
| `policy_manager_tests` | all passed |
| `command_path_tests` | PASS |
| `runner_tests` | PASS, including VAE identity and non-blocking `Produce` |
| `vae_runtime_tests` | all passed |
| `safety_time_tests` | 15 assertions, 0 failures |
| **Canonical stream vs the frozen G1a baseline** | **`6766acf674c59ad0…`, identical, by the parent's own run and its own `cmp`** |
| `hardware_runtime.{h,cc}` | byte-unchanged |
| G5 watchdog sites | 4, unchanged |
| VAE runner files ORT-free | 0 references to `onnxruntime`, `Ort::`, `rclcpp`, `aimdk` |
| Listener file I/O | none |
| Removed lines outside tests | refactoring only: a shared helper and a signature change; no behaviour removed |

## The parent's own revert proofs

**A. The non-reference release branch, disabled.** `NotifyOwnershipEvaluation` returns immediately.
Result: **2 failures, exit 1**:

```
FAIL policy_manager_tests.cc:877: ownership_events == reference_family ? 1 : 2
FAIL policy_manager_tests.cc:912: release_without_candidate == 1
```

The second one is the case-494 semantic the plan originally got wrong: a non-reference lane must
release the harness **with no accepted command at all**. The test pins exactly that. Restored
byte-identically.

**B. `VaeRunner::Produce` made blocking.** A 300 ms sleep at the entry to `Produce`. Result:
**14 failures, exit 1**, including

```
FAIL runner_tests.cc:815: tick_elapsed < 100
FAIL runner_tests.cc:814: owner_tick.owner == "owner"
FAIL runner_tests.cc:813: owner_tick.command_accepted
```

So a blocking `VaeRunner::Produce` loses ownership, the same consequence measured for the source
runners in G1b. Restored byte-identically, rebuilt clean, suite back to PASS with byte identity intact.

**Discrepancy recorded, because it is evidence provenance.** The writer reported this same revert as
**1 failure** and stated that the test "still observed the current owner". The parent's revert gives
**14 failures with ownership lost**. The difference is that the parent's revert blocks the whole
`Produce` entry point, while the writer's blocked a narrower interior path. The parent's stronger
revert is the evidence relied on here. The writer's narrower one was not wrong to try; it simply
proved less.

## What this record does NOT cover

- **The `a`+6 routes were not changed.** Both handovers still assign `active_policy_` directly at
  `:3458` and `:4565`, and their control-loop callers are unchanged. The ten direct assignment sites
  across seven functions (plan risk 9) are untouched.
- **The manager is not integrated into `HardwareRuntime`.** No live lane is manager-owned.
- **The gate's sim rehearsal has not run.** No PC2 action, no controller launch, no ROS build, no DDS
  run, no simulator, no robot. The release listener is therefore **not** exercised against a real
  harness, and the runtime's own release call site is untouched.
- No GPU or TensorRT execution.
- Because the routing is absent and the rehearsal has not run, **G2 is not closed.** It delivers two
  verified offline components and an explicit, recorded gap.
