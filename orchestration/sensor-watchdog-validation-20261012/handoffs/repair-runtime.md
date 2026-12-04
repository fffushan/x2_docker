# Runtime / evidence repair — accepted review repairs

Date: 2026-10-12 (+08).
Repository: `/home/agiuser/projects/x2_docker`, primary checkout, baseline `140d787`.
Plan: `docs/plan/PLAN-sensor-watchdog-repair-20261012.md`, section "Accepted review repairs".
Review input: `sensor-watchdog/review.md`.  Consumed handoffs: `repair-helper.md`,
`repair-core.md`.

Status: code complete for the integration-owned repairs. Focused local suites pass.
**Full controller compile: not run here, parent-owned** (monitor 71 already built the previous
candidate; it was not rerun). No commit, push, release, install, robot, remote host, executor,
QoS, gain, filter, policy or child-delegation action. Nothing is staged.
Software evidence only. These repairs do not establish the historical stall cause.

## 1. Changed files (this stage)

| File | Change |
| --- | --- |
| `x2_controller/x2_rl_deploy_controller/src/evidence_log.cc` | `Event` (line 212) builds the JSONL record with `std::string` instead of a fixed `char line[512]` buffer. Same field order, same `%.3f` timestamp precision, same `JsonQuote` escaping. |
| `x2_controller/x2_rl_deploy_controller/src/hardware_runtime.cc` | Split the diagnostic emitter: `CaptureReceiveDiagnostics` (line 3252) and `EmitReceiveDiagnostics` (line 3263). New fields. Same-iteration latch capture (lines 3355-3362). Deferred latch record after damping (lines 3343, 3430). Name-only stale guard plus recovery event (lines 3396-3415). |
| `x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/hardware_runtime.h` | Two helper declarations replace `LogReceiveDiagnostics`; `last_stale_noncritical_groups_` is now `std::vector<std::string>`. |
| `x2_controller/x2_rl_deploy_controller/tests/evidence_event_tests.cc` | New. `Event -> Finalize` JSON regression and the stale-set event contract. |
| `x2_controller/x2_rl_deploy_controller/tests/runtime_wiring_tests.cc` | Text wiring checks updated to the new capture/emission ordering, the serialization field list, the stale guard and the new CMake target. |
| `x2_controller/x2_rl_deploy_controller/CMakeLists.txt` | New `x2_evidence_event_tests` target plus its `add_test`. |
| `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md` | New fields, sentinel and saturation rules, lifetime maxima, watchdog-entry versus commit age, corrected triage, stale-set events. |

Not changed by this stage: `receive_diagnostics.{h,cc}`, `receive_diagnostics_tests.cc`,
`safety_supervisor.{h,cc}`, `safety_time_tests.cc` (owned by the helper and core stages), every
config file and the policy path.

## 2. Repair 1 (P1): event JSON truncation

`EvidenceLog::Event` formatted into `char line[512]`. The seven-topic diagnostic detail is about
1600 characters, so `events_<run>.jsonl` received a cut record whose tail topics
(`torso_imu`, `chest_imu`, `joy`) were gone and which was no longer valid JSON.

Now the record is assembled as a `std::string` (`{"t": <stamp>, "event": <quoted>, "detail":
<quoted>}`), so the detail length is unbounded. `JsonQuote` and the `%.3f` timestamp are
unchanged. No logger, queue, or framework was introduced.

Regression test: `tests/evidence_event_tests.cc`.
- Builds the real seven-topic latch detail (ten fields per topic) and appends an escaped tail:
  `"` quote, `\` backslash, newline, tab and control byte `0x01`.
- Requires `detail.size() > 512` and `> 715` before the `Event` call.
- Runs `Event` twice and `Finalize`, then reads `events_<run>.jsonl` back.
- Parses each line with a strict JSON string decoder (rejects a raw control byte, an unknown
  escape, an unterminated string, a surrogate) and requires an exact round-trip of `event` and
  `detail`.
- Requires the record to be longer than 512 characters, to end in `}`, to contain `\u0001` and
  no raw `0x01`, and to hold all seven topics in order.
- Requires the timestamp to keep exactly three decimals.

## 3. Repair 2: exposure of entry age/time, completion time, clocks and stamp delta

The line now starts with three line-level fields: `now_us` (sampled clock), `src_us` (header
clock) and `emit_lag_us` (sampling to emission delay). Each topic record now carries
`entry_us`, `entry_at`, `done_at`, `recv_us`, `gap_us=last/max`, `lock_us=last/max`,
`dur_us=last/max`, `sdelta_us`, `stamp` and `age_us`, in addition to `cb`, `done` and
`in_flight`.

`CaptureReceiveDiagnostics` samples both clocks at the capture instant. The monotonic value is
never taken from another point of the loop, and no sensor message stamp is used as a clock.

Operator doc changes: the field table, the `-1` versus saturated-`0` rule (compare `now_us` with
`done_at`/`entry_at`), the process-lifetime and unpaired `max` columns, and the statement that
the watchdog age is measured at callback ENTRY while `recv_us` is measured from the COMMIT
(`recv_us <= watchdog age`).

## 4. Repair 3: triage claims corrected

`docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md` section 5 now states that a growing `gap_us`
alone cannot separate a slow publisher from a delayed delivery/executor path (compare
`sdelta_us` and the other topics), that a growing `age_us` can come from a late publisher, a
publisher backlog or a publisher/controller clock difference, and that `stamp=future` is a clock
difference.

## 5. Repair 4: same-iteration latch capture

- `CaptureReceiveDiagnostics` is cheap: it copies the fixed array and samples both clocks. It
  formats nothing, writes nothing and allocates no log line. The wiring test asserts the absence
  of `Event(`, `RCLCPP`, `std::to_string` and `EmitReceiveDiagnostics` inside its body.
- A sensor latch raised by `CheckSensors` is captured immediately after that call and before the
  tilt read takes `sensor_mutex_` (lines 3355-3362). One capture at the latch instant.
- Emission is deferred: the record is written only after `InvalidateVaeRequests()`,
  `InvalidateDiffusionCommands()` and `PublishDamping()` (line 3430), and after the damping
  publish in the loop-gap branch (line 3343). No diagnostic formatting or write happens before
  the first damping dispatch of the latch.
- The top-of-loop fallback is kept for a latch raised by another thread. It samples at the top
  of the loop and emits at the same deferred point; `now_us` names the sampled instant and
  `emit_lag_us` names the delay. One-shot flag preserved, so exactly one latch record per
  process.
- All-mode 1 Hz evidence is unchanged in position: before `CheckLoopGap` and before every
  `continue` in the loop.
- No thread, queue or logger was added. The record is written from the existing control loop.

## 6. Repair 5: non-critical stale-set event flood

`last_stale_noncritical_groups_` is now `std::vector<std::string>`. The loop builds
`stale_names` from `entry.first` and compares names only, so a steady stale set writes one event
instead of one event per control cycle. The measured ages still appear in the
`sensor_stale_report` detail at each transition. A transition back to an empty set writes one
`sensor_stale_clear` event, so recovery is visible.

## 7. Validation — what ran (all local, ROS-free)

Working directory: `x2_controller/x2_rl_deploy_controller`.

| Command | Result |
| --- | --- |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -Iinclude tests/evidence_event_tests.cc src/evidence_log.cc src/json_util.cc src/safety_supervisor.cc src/receive_diagnostics.cc` then run | build exit 0; `evidence_event_tests: all checks passed`; exit 0 |
| Same events file re-validated with the real Python JSON parser (`json.loads` per line) | 4 records parsed; `receive_diagnostics` detail 1604 characters; topics in order `arm, head, leg, waist, torso_imu, chest_imu, joy`; escaped tail round-trips; exit 0 |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O1 -Iinclude tests/runtime_wiring_tests.cc src/receive_diagnostics.cc` then run with the source dir | build exit 0; `runtime_wiring_tests: all checks passed`; exit 0 |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -pthread -Iinclude tests/receive_diagnostics_tests.cc src/receive_diagnostics.cc` then run | build exit 0; `assertions=175 failures=0` |
| `g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -DNDEBUG -Iinclude tests/safety_time_tests.cc src/safety_supervisor.cc` then run | build exit 0; `assertions=873 failures=0` |
| `hardware_logic_tests` target sources, `-O1 -DNDEBUG`, `xargs -P 8`, linked `-lyaml-cpp` | build exit 0; `hardware logic tests: all passed`; exit 0 |

Negative controls (scratch copies under `/tmp`, removed from the repository):

| Control | Result |
| --- | --- |
| Reverted `Event` (fixed `char line[512]` buffer), evidence regression | 12 checks fail, including `torso_imu`, `chest_imu`, `joy`, the `\u0001` escape and `line.back() == '}'` |
| Baseline `140d787` runtime/header/CMake, wiring test | 90 checks fail |
| Sensor-latch capture moved after `CheckJoy`, wiring test | 1 check fails (the capture must follow `CheckSensors` directly) |
| Age comparison restored for the stale set, wiring test | 2 checks fail |
| Header member restored to `(group, age)` pairs, wiring test | 1 check fails |

The only compiler warning in a file this stage changed is a pre-existing
`-Wformat-truncation` note on `NowStamp()` (`src/evidence_log.cc:24`), which is the run-id
timestamp and not part of this change.

## 8. Not run, and why

- Full controller compile: needs rclcpp, aimdk_msgs and onnxruntime. The parent owns this gate
  and monitor 71 already built the previous candidate, so no shared build was rerun here.
- Any live ROS-graph run: no ROS on this host. The 1 Hz line and the latch record have still
  never been produced by a running node. Labelled **not exercised at runtime**.
- TSan on `hardware_runtime.cc`: cannot be compiled here. This stage adds no new shared mutable
  state; the two members it touches (`last_receive_diag_us_`, `receive_diag_latch_logged_`) and
  the two new locals are control-loop only.

## 9. Residual risks and contract notes

1. **Interpretation of "no diagnostic formatting before the first damping dispatch".** The
   latch record obeys it exactly. The 1 Hz line still runs at the top of the loop, before
   `CheckSensors`; it therefore can precede the damping dispatch of the iteration in which a
   latch is raised, because the latch is not known yet at that point. It is rate-limited to
   1 Hz and never blocks the latch path. The instruction also requires "all-mode 1 Hz evidence",
   which the deferred-only design could not provide. If the parent wants the strict reading, the
   1 Hz line must be deferred to every exit path, which is a larger change and needs a decision.
2. **Fallback capture instant.** A latch raised by another thread is captured at the top of the
   next control cycle (up to one period after the latch), not at the latch itself. The captured
   instant is printed and `emit_lag_us` states the delay.
3. **Ring-buffer estimate.** `emit_lag_us` uses the receive clock only; it does not relate
   `now_us` to the event's wall-clock `t` field. An operator can combine the two, but no single
   field does it.
4. **The evidence test repeats the names-only guard** to count events. That duplication is
   deliberate and narrow; the production guard is pinned by the source contract checks in
   `runtime_wiring_tests.cc`. A guard regression is therefore caught by the wiring test, not by
   the evidence test alone.
5. **The wiring test is text-coupled by design** and cannot prove types or runtime behaviour.
   The parent's incremental full compile is the type gate.
6. **Not established:** the historical stall cause, physical reliability, and any live runtime
   behaviour of the new line.

## 10. Handoff

- This handoff: `sensor-watchdog/repair-runtime.md`.
- Operator notes: `docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md`.
- New test: `tests/evidence_event_tests.cc` (target `x2_evidence_event_tests`).
- Updated test: `tests/runtime_wiring_tests.cc` (target `x2_runtime_wiring_tests`).
- Rebuild commands: section 7. Local binaries: `/tmp/x2_evidence_event_tests`,
  `/tmp/x2_runtime_wiring_tests`, `/tmp/x2_receive_diagnostics_tests`,
  `/tmp/x2_safety_time_tests`, `/tmp/x2_hardware_logic_tests`.

Recommended next step: parent-owned private incremental full compile (it will compile the two
new test targets), then the independent review stage against `140d787`.
