# Review — accepted repair verification (round 2)

## Scope and method

- **Read-only.** No edits, no commit, no controller run, no robot, no child agents. This review only inspects the current working tree of `/home/agiuser/projects/x2_docker` (branch `main`, baseline `140d787`) and the artifacts named by the task.
- Target: 7 tracked modified files (`CMakeLists.txt`, `hardware_runtime.h`, `safety_supervisor.h`, `evidence_log.cc`, `hardware_runtime.cc`, `safety_supervisor.cc`, `tests/safety_time_tests.cc`; +720/−69) plus 6 untracked files (`receive_diagnostics.{h,cc}`, `receive_diagnostics_tests.cc`, `evidence_event_tests.cc`, `runtime_wiring_tests.cc`, `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md`, the plan).
- Read in full: `receive_diagnostics.{h,cc}`, `evidence_log.{h,cc}`, `json_util.cc`, the `Latch` change, the runtime capture/emit/control-loop and stale-set code, all four test files, `CMakeLists.txt`, `config/hardware/x2_standing.yaml`, the operator doc, the plan's "Accepted review repairs", and the three repair handoffs.
- **Parent-reported, not repeated by me:** monitor 71 (previous candidate) exit 0 + 9 CTest suites; parent TSan runs clean; the handoffs' local suite results; the helper stage's re-run of the parent repro. **I ran no commands.**

## Acceptance checklist (the parent's ten verification items)

| # | Item | Result | Evidence |
| --- | --- | --- | --- |
| 1 | No unavailable-age sentinel collision | **PASS** | `DerivedAgeUs` (`receive_diagnostics.cc:19-22`) reserves `-1` for "no clock / no event" and saturates at 0; used for both derived ages (`receive_diagnostics.cc:113-114`). `completion_count > 0` can no longer yield `-1`. Tests: repro shape `receive_diagnostics_tests.cc:346-355` (`receipt_age_us == 0`, `last_completion_mono_us` kept), boundary `:375-380`, unavailable cases `:386-405`, straddle `:428-431`, concurrent contract `:457-459`. Handoff: repro now prints `completed=1 receipt_age_us=0`. |
| 2 | Real times preserved, future header refused | **PASS** | `now_mono_us`, `last_entry_mono_us`, `last_completion_mono_us` are copied unmodified (`receive_diagnostics.cc:93-94`) and printed as `now_us`/`entry_at`/`done_at` (`hardware_runtime.cc:3266-3273`). `kFuture` still yields `source_stamp_age_us == -1` (`receive_diagnostics.cc:120-126`); helper's negative control fails 2 assertions if the future test is removed. |
| 3 | JSONL long escaped event round-trip | **PASS** | `EvidenceLog::Event` now builds a `std::string` with the same field order/`%.3f` stamp/`JsonQuote` (`evidence_log.cc:212-232`). `evidence_event_tests.cc` pushes a 7-topic detail plus `"` `\` newline tab `0x01`, requires `>512`/`>715`, `Finalize`s, reads `events_*.jsonl` back, parses with a strict decoder (`:57-115`), requires exact round-trip, `\u0001`, closing `}`, no raw newline, and `torso_imu`/`chest_imu`/`joy` in order (`:307-355`). No other test pinned the old 512 cap. |
| 4 | Entry age/time and source delta exposed | **PASS** | `entry_us`, `entry_at`, `done_at`, `sdelta_us` added to the serialization (`hardware_runtime.cc:3266-3281`); wired test pins every token (`runtime_wiring_tests.cc:337-341`); doc §3 table + "Read the maxima correctly" + entry-vs-commit note. |
| 5 | Same-iteration cheap latch capture, emission after damping | **PASS for the sensor latch** | Capture right after `CheckSensors` and before the tilt `sensor_mutex_` read (`hardware_runtime.cc:3355-3364` vs `:3379`); capture body is copy+two clock reads (`:3252-3260`) and the wiring test asserts it contains no `Event(`, `RCLCPP`, `std::to_string`, `EmitReceiveDiagnostics` (`runtime_wiring_tests.cc:321-330`); emission only after `PublishDamping()` (`:3341-3343`, `:3426-3430`). See P2-1 for the non-sensor latch causes. |
| 6 | One-shot, all-mode reporting | **PASS** | `receive_diag_latch_logged_` one-shot in both capture paths (`:3333-3336`, `:3361-3364`); the 1 Hz line is emitted before `CheckLoopGap` and before every `continue` (`:3324-3328`), so command, observe-only and latched modes report; exactly one latch record per process. |
| 7 | Name-only stale-set transitions | **PASS** | `stale_names` built from `entry.first` and compared to `last_stale_noncritical_groups_` (`hardware_runtime.cc:3398-3411`); member is now `std::vector<std::string>` (`hardware_runtime.h:883`); the retired pair comparison is absent (wiring test pins its absence, `runtime_wiring_tests.cc:356-360`); ages stay in the `sensor_stale_report` detail; `sensor_stale_clear` added (`:3410`). |
| 8 | Latch readers not blocked behind stderr | **PASS** | `Latch` formats into a local buffer while locked and calls `fprintf` after the `lock_guard` scope (`safety_supervisor.cc:15-33`); first-reason-wins and publication order unchanged; only the winner prints. Source-provable; handoff adds a blocked-pipe harness (reader 0 ms vs 1000 ms on the reverted copy). |
| 9 | 100 ms/classes/default configs unchanged | **PASS** | No config file in the diff; `safety_supervisor.h` defaults unchanged (`:37, :40-43, :57-58`); the header diff is documentation + `sources_mutex_`/`latch_mutex_` + `RegisterSensor(s)` only. |
| 10 | No high-rate output / new architecture | **PASS with notes** | 1 Hz line + one latch record only; the unbounded stale-set event path is removed; no new thread, queue, logger or source file added. Notes: P2-3 (1 Hz line before damping in a latch iteration) and P2-4 (per-cycle `stale_detail` build). |

## Findings

**P2-1 — Only the sensor latch is captured at the latch instant; the other latch causes are captured one iteration later, and the operator doc describes only the out-of-loop case.**
`CheckLoopGap` returns `false` whenever latched (`safety_supervisor.cc:198-205`), so once latched every iteration leaves through the loop-gap branch at `hardware_runtime.cc:3340-3345`, before the latch block at `:3418`. Interleavings (500 Hz → 2 ms):
- loop-gap latch at `:3340`: `latch_snapshot_pending` is false, so the emit at `:3343` is skipped; the next iteration's fallback (`:3333-3336`) captures and emits.
- `joy_timeout` (`:3365`), `tilt_exceeded` (CheckTilt at `:3391`), `action_stale` (RL branch, after the latch block): capture happens at `:3335` of the next iteration.
- Out-of-loop latch (keyboard/inference): same fallback, ≤1 period late.
No record is lost (verified for every path), but the *snapshot instant* is 2 ms late for these causes, whereas the operator doc §4 states "A sensor latch is captured in the same control iteration… immediately after the sensor check" and covers only "a latch raised outside the control loop" for the late case. The accepted repair item names the sensor latch, so this does not violate the item; it is a disclosure/precision gap. Minimal fix (either): one sentence in §4 listing the causes that fall back (joy, tilt, action, loop-gap, out-of-loop), or a cheap capture in the latch block and the loop-gap branch when `!receive_diag_latch_logged_` (capture before `PublishDamping()`, emit after, preserving the accepted ordering).

**P2-2 — `sdelta_us`, newly exposed, has an undocumented negative case and a 1 µs sentinel collision.**
`source_stamp_delta_us = source_stamp_us - prev_source_stamp_us` has no sign guard (`receive_diagnostics.cc:75-77`). A publisher clock that steps backwards produces a negative delta; a step back of exactly 1 µs produces `-1`, which the operator doc defines only as "there is not yet a second usable header stamp" (`SENSOR-WATCHDOG-DIAGNOSTICS.md` §3). Tests cover the forward path and the first-pair `-1` (`receive_diagnostics_tests.cc:107, 132, 258`) but no backward step. Minimal fix: one clause in §3 ("a negative `sdelta_us` other than −1 means the publisher clock moved backwards") and optionally one test. No code change strictly required; the field is informative.

**P2-3 — The 1 Hz line still formats and writes before the damping dispatch of the same iteration when the 1 Hz timer coincides with a latch iteration.**
The 1 Hz emit is the first statement of the iteration (`hardware_runtime.cc:3324-3328`); the latch is only known later (`:3356`), so a timer-firing latch iteration formats ~1.6 kB and calls `RCLCPP_INFO` before `PublishDamping()` at `:3341`/`:3428`. Rate-limited to 1 Hz, µs-scale, and the latch *record* path is correctly deferred; the repair handoff §9.1 already discloses this and asks for a decision. Note that the pre-existing `evidence_.Event("latch", …)` at `:3421` also precedes damping (baseline behaviour, ~200 bytes, once). Minimal fix: accept the current resolution (recommended: it satisfies both "no delay" for the latch record and "all-mode 1 Hz reporting"), or move the 1 Hz emission to the tail plus every `continue` path (larger change, more paths to keep in sync). Not a blocker.

**P2-4 — `stale_detail` is built every control cycle though it is used only on a transition.**
`hardware_runtime.cc:3398-3406` allocates a `std::vector<std::string>` and a concatenated `std::string` (with `std::to_string` per group) at 500 Hz, unconditionally; the transition test that consumes it is at `:3407-3413`. No high-rate *output* results (the event is written only on a transition), but the per-cycle formatting work is unnecessary. Minimal fix: build the detail inside the transition branch. Marginal — the pre-existing `StaleNonCriticalGroups` already allocates a vector per cycle.

**P2-5 — `x2_evidence_event_tests` leaves one directory per run and has no cleanup.**
`evidence_event_tests.cc:227-229` creates `base + "/x2_evidence_event_tests_<pid>"` (default `/tmp`, `:224`); the file contains no `unlink`/`rmdir` (grep: no matches), and `add_test` passes no path (`CMakeLists.txt:171`). The plan's acceptance lists "exact owned cleanup". Impact is /tmp only, no repository or build-tree pollution. Minimal fix: remove the created files/directory at exit, or pass a build-local path from `add_test`.

No P0 and no P1 remain open in source. The two round-1 P1s are fixed and independently evidenced.

## Disposition of the initial review findings

| Initial finding (round 1) | Disposition | Evidence |
| --- | --- | --- |
| **P1** `Capture` can emit the `-1` "no committed sample" sentinel while a commit exists | **FIXED** | `DerivedAgeUs` + saturation (`receive_diagnostics.cc:19-22, 113-114`); header contract (`receive_diagnostics.h:56-63`); tests incl. the exact parent repro (`receive_diagnostics_tests.cc:346-355`) and the concurrent sentinel contract (`:457-459`); helper re-run of the parent repro prints `receipt_age_us=0`. |
| **P1** Latch evidence event truncated to 511 bytes → invalid JSONL | **FIXED** | `evidence_log.cc:212-232` string builder; new `x2_evidence_event_tests` (`CMakeLists.txt:167-171`) round-trips a >715-char escaped detail and all seven topics. Parent should confirm this new target is in the revised CTest run (it was hand-built before). |
| **P2** Saved line lacked entry age and `source_stamp_delta_us` | **FIXED** | `entry_us`, `entry_at`, `done_at`, `sdelta_us` (`hardware_runtime.cc:3266-3281`); doc §3; wiring test token list (`runtime_wiring_tests.cc:337-341`). |
| **P2** Latch snapshot taken one iteration later | **FIXED for the required sensor path / OPEN (P2-1) for joy, tilt, action, loop-gap and out-of-loop causes** | Capture at `:3361-3364`; fallback at `:3333-3336`; no loss on any path (traced); operator doc §4 describes only the out-of-loop case. |
| **P2** Non-critical stale-set flood (500 Hz events) | **FIXED** | Name-only guard (`hardware_runtime.cc:3398-3412`), member type (`hardware_runtime.h:883`), `sensor_stale_clear`; evidence test counts 1 report + 1 clear over a rising-age window (`evidence_event_tests.cc:242-305`); wiring test pins the absence of the age comparison. |
| **P2** `recv_us` vs watchdog age not distinguished in triage | **FIXED** | Operator doc §3 "The watchdog timestamp is not the receipt age" (entry vs commit, `recv_us <= watchdog age`). |
| **P2** stderr written while holding `latch_mutex_` | **FIXED** | `safety_supervisor.cc:15-33`; first-reason-wins and publication order preserved; readers no longer wait on I/O. |
| **P2** Deterministic group order changes which group a simultaneous multi-group staleness names | **OPEN (unchanged, report-only; not in the accepted list)** | `safety_supervisor.cc:40-56, 104-119`; registration order `hardware_runtime.cc:574-577`. Document the deterministic order if latch reasons are compared run to run. |
| Note: 1 Hz emission inside the watchdog loop / unmeasured cost | **OPEN (P2-3)** — disclosed by the repair handoff §9.1, parent decision | `hardware_runtime.cc:3324-3328`. |
| Note: no live ROS-graph evidence; no TSan for `hardware_runtime.cc` | **OPEN (limitation, unchanged)** | See validation status. |

## Validation status

- **Parent-reported (not repeated by me):** monitor 71 full controller/worker compile exit 0 and 9 CTest suites pass for the *previous* candidate; both parent TSan runs exit 0 with zero warnings; the private container removed.
- **Claimed by the repair handoffs (not repeated by me):** `receive_diagnostics_tests` 175 assertions 0 failures (5/5 runs, TSan clean); `evidence_event_tests` all checks passed plus a Python `json.loads` re-validation (4 records, 1604-char detail); `runtime_wiring_tests` all checks passed; `safety_time_tests` 873/0; `hardware_logic_tests` all passed; negative controls fail as designed (reverted `Event` 12 checks; no-saturation 5; age-compared stale guard 2; future-stamp removal 2; capture moved after `CheckJoy` 1).
- **Source-verified by me:** every acceptance item above; the wiring test's assertions match the actual source text (capture/emit counts 3/3, `at_latch` true/false 2/1, `CheckSensors`→capture adjacency, both emits after `PublishDamping`, field tokens, name-only guard, absence of the old comparison); all four test files use counting `CHECK` macros with no `assert(` and no NDEBUG sensitivity; thresholds and configs untouched.
- **Missing / still required (parent-owned):**
  - **The revised full compile has not run.** The current revision changes a header-only struct (`TopicDiagnostics` gains `entry_age_us`), so *all* users of `receive_diagnostics.h` must be recompiled and the new CMake target `x2_evidence_event_tests` has never been built by CMake. This is the gate for type correctness of `hardware_runtime.{h,cc}`.
  - No live ROS-graph evidence: the 1 Hz line and the latch record have still never been produced by a running node → label **not exercised at runtime**.
  - No TSan for `hardware_runtime.cc` (unchanged limitation; this revision adds only control-loop locals plus the already-existing flag/member, and the member type change is control-loop-only).
  - Suggested confirmations for the parent's run: all four ROS-free suites via CTest (`receive_diagnostics_tests`, `evidence_event_tests`, `runtime_wiring_tests`, `safety_time_tests`, plus `hardware_logic_tests`), and rebuilding the parent's `capture-time-repro.cc` against the fixed helper (expect `receipt_age_us=0`).

## Residual risks and limits

- Software review only. This repair does not establish the historical stall cause and makes no claim about physical reliability.
- The wiring test is text-coupled by design and cannot prove types or runtime behaviour; its `StripLineComments` helper treats `//` inside a string literal as a comment (no such line exists in `ControlLoop` today).
- The evidence test re-implements the names-only stale guard to count events, so a runtime guard regression is caught by the wiring test, not by the evidence test alone (handoff §9.4).
- A saturated 0 and a true 0 are indistinguishable without comparing `now_us` with `done_at`/`entry_at`; the doc states this and the snapshot keeps the real times.
- `max` columns are process-lifetime and unpaired; the doc now states the attribution limit.
- The latch record for non-sensor causes is one control period late (P2-1); the fallback instant is printed and `emit_lag_us` quantifies capture-to-emission delay, not latch-to-capture delay.
- Software evidence has never been produced on a live graph; the first real run remains the first observation of the new line.

## Verdict

**OK with notes.** No P0 and no P1 remain in source; both required P1 repairs (receipt-age sentinel collision, event JSON truncation) are fixed with source, test and repro evidence, and all seven accepted repair items are addressed. The remaining items are five P2 notes (non-sensor latch capture timing and its doc gap; `sdelta_us` negative-case/sentinel documentation; the 1 Hz line's position relative to damping; the per-cycle stale-detail build; the evidence test's temp directory), plus the two unchanged round-1 notes. This verdict is conditional on the **parent's revised full compile and CTest run**, which is the only outstanding correctness gate because a header-only struct changed.