# Safety-core repair — release latch mutex before stderr output

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker` (primary checkout, baseline `140d787`).
Stage: safety core, one narrow accepted review repair (P2 from `review.md`).
Owned files: `safety_supervisor.{h,cc}` and `safety_time_tests.cc` only.

Software evidence only. This change does not establish the historical stall cause.

## 1. Defect repaired

The accepted repair item: "Release the latch metadata mutex before stderr output. Preserve
complete publication and first reason wins."

Before: `Latch` held `latch_mutex_` across `fprintf(stderr, ...)`. A `reason()`/`detail()`
reader on any thread waited behind stderr output. The reviewer raised this as P2.

After: `Latch` builds the complete winning message in a **local** buffer while locked, writes
`reason_` and `detail_`, publishes `latched_ = true` (release), then leaves the `latch_mutex_`
scope. The single `fprintf` runs after the mutex is released.

## 2. Exact behavior and invariants

```cpp
void SafetySupervisor::Latch(const std::string &reason, const std::string &detail)
{
  char message[512];
  {
    std::lock_guard<std::mutex> lock(latch_mutex_);
    if (latched_.load(std::memory_order_relaxed)) return;  // first reason wins
    reason_ = reason;
    detail_ = detail;
    latched_.store(true, std::memory_order_release);
    FormatLatch(reason, detail, message, sizeof(message));
  }
  std::fprintf(stderr, "[safety] %s\n", message);
}
```

- First reason wins: unchanged. A later caller returns inside the lock and never prints.
- Coherent publication: unchanged. `reason_`/`detail_` are written before the release store
  of `latched_`. A reader that observes `latched() == true` (acquire) sees the complete pair.
- Print only for the winner: the losers return inside the lock, so only one caller reaches the
  `fprintf`.
- No source-lock I/O: the buffer is local. `sources_mutex_` and `latch_mutex_` are both free
  during the write. No nested lock.
- Getter contract: unchanged. `reason()`/`detail()` keep the `const std::string&` return type
  and the `latch_mutex_` lock.
- No threshold, group class, first-sample arming, stop-priority, policy, estimator, D5, executor
  or QoS change. No logger redesign. No diagnostic, runtime or CMake file changed.

## 3. Changed files

- `x2_controller/x2_rl_deploy_controller/src/safety_supervisor.cc` — the `Latch` change only.
- `safety_supervisor.h` — not edited in this stage.
- `tests/safety_time_tests.cc` — not edited in this stage; its concurrent latch test is kept.

Working tree note: `CMakeLists.txt`, `hardware_runtime.{h,cc}`, `receive_diagnostics.{h,cc}` and
their tests are modified by other stages. This stage did not touch them.

## 4. Validation evidence

Commands run from `x2_controller/x2_rl_deploy_controller`. Build warnings were clean for the
changed file (`-Wall -Wextra -Wpedantic`).

| Command | Result |
| --- | --- |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -Iinclude tests/safety_time_tests.cc src/safety_supervisor.cc && ./repair_safety_time` | exit 0; `assertions=873 failures=0` |
| Same suite, `hardware_logic_tests` target sources | exit 0; `hardware logic tests: all passed` |
| `g++ -std=c++17 -O1 -g -fsanitize=thread ... && setarch x86_64 -R ./repair_tsan` | exit 0; 0 ThreadSanitizer warnings; `assertions=873 failures=0` |
| Ad-hoc blocked-output harness, fixed source `./latch_block` | exit 0; `reader_elapsed_ms=0 reason=r:7 detail=d:7 published_while_writer_blocked=1` |
| Same harness on a scratch reverted `Latch` (lock held across fprintf) | exit 1; `reader_elapsed_ms=1000` |
| Ad-hoc winner-only harness `./latchprint` (8 concurrent latches) | `LATCH_LINES=1`, `reason=r:0 detail=d:0` |
| Negative control: scratch source with publication before the string writes | 3/3 runs fail the concurrent latch test |

Interpretation:

- The fixed harness fills the stderr pipe so the winner blocks inside `fprintf`. A `reason()`
  reader returns in 0 ms with the complete pair while the writer is still blocked. The reverted
  `Latch` blocks the same reader for 1000 ms. This proves the mutex is released before output.
- The winner-only harness confirms exactly one `LATCH:` line for eight concurrent latches.
- The concurrent latch test in `safety_time_tests.cc` is unchanged and still detects the
  publication-before-write defect.

## 5. Limitations

- TSan needs `setarch x86_64 -R` on this host. Without it, TSan aborts with
  `unexpected memory mapping`. This is an environment limit, not a code failure.
- The blocked-output harness is ad-hoc (not added to the repo test file). Redirecting the
  process `stderr` in a unit test is a global side effect, so it was kept out of the committed
  suite. The mutex-release property is also source-provable: `fprintf` is outside the
  `lock_guard` scope.
- No live ROS-graph run. No ROS/ORT on this host, so the full controller binary was not
  compiled here. The safety change is independent of ROS.
- Software validation only. No robot test and no physical-reliability claim.

## 6. Next step

Runtime/evidence integration continues with the other accepted repairs (receipt-age clamp,
event JSON truncation, entry age, same-iteration latch capture, stale-set name comparison,
triage wording). This safety-core item is complete and needs no further work.
