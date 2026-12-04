# X2 sensor-watchdog repair: software acceptance

Date: 2026-10-12 15:22 (+08).
Baseline: `140d787` on `main`.
This record closes the local repair in [the plan](../../docs/plan/PLAN-sensor-watchdog-repair-20261012.md).
The changes remain uncommitted.

## Implementation

- Synchronize sensor, action, and joy freshness across runtime threads.
- Register six sensor groups before subscriptions and runtime threads start.
- Preserve unarmed state until a real sample arrives.
- Publish the first latch reason and detail before the latch flag.
- Release the latch mutex before stderr output.
- Add fixed-size receive diagnostics for four joint groups, two IMUs, and joy.
- Separate callback entry, completed update, receipt age, header age, gap, duration, and sensor-lock wait.
- Preserve real timestamps. Saturate derived monotonic ages at zero if a concurrent update follows the sampled clock.
- Reserve receipt-age `-1` for unavailable data.
- Capture sensor-latch diagnostics immediately after the sensor check, before the subsequent sensor lock.
- Emit that latch record after damping dispatch.
- Preserve complete escaped event JSON without the old 512-byte truncation.
- Compare stale group names only. Emit one report per set transition and one clear event on recovery.
- Format stale detail only when the set changes.

The 100 ms critical limit and sensor classes stay unchanged.
Default hardware configs and frozen diffusion core sources match baseline bytes.
No estimator filter, gain, policy contract, executor topology, or QoS change occurs.

## Software validation

| Check | Result | Evidence |
| --- | --- | --- |
| Initial private x86 build, monitor 71 | PASS, exit 0 | `sensor-watchdog-validation-20261012/initial/` |
| Initial focused suites | 9/9 PASS | Initial gate record |
| Revised private x86 controller and worker build, monitor 72 | PASS, exit 0 | Final `build-tests.log`, `result.txt` |
| Revised CMake Release suites | 10/10 PASS, 0.89 s | Final `build-tests.log` |
| Safety concurrency and boundary suite | 873 assertions, zero failures | CTest and parent sanitizer logs |
| Receive diagnostics suite | 175 assertions, zero failures | CTest and parent sanitizer logs |
| JSON event regression | PASS | `evidence_event_tests`, real `Event` and `Finalize` |
| Independent Python JSON parser | Four records; 1604-character detail; all seven topics and escaped tail intact | `PARENT_JSON_ROUNDTRIP=PASS` |
| Parent ThreadSanitizer, revised safety and receive suites | Both exit 0; zero warnings | `sanitizers/` |
| Exact age reproducer | `completed=1 receipt_age_us=0 snapshot_now=1001 completion_time=1002` | `sanitizers/capture-time-repro.txt` |
| Tested source identity | 172/172 files match final working source | `source-sha256.txt` |
| Private build/test cleanup | PASS | Container removal receipt; Python test-directory check |
| Final diff whitespace | PASS | Parent `git diff --check` |

ThreadSanitizer requires `setarch x86_64 -R` in this environment.
The revised ten suites include both new diagnostic targets and the JSON event target.
Other suites cover hardware logic, policy manager, body kinematics, world state, VAE runtime, and diffusion runner.
Build logs retain warnings from unchanged code. The changed diagnostic and synchronization code compiles.

Private controller SHA-256: `ba7d6aed3e15157f65ba19b265ba30d1e2eef14eb96d8a0aaca025c86a213ee1`.
Private worker SHA-256: `46a17fd5f9578c20f125bdca73133da05843d892bdd1912a11714df9054ccb9c`.
These files are test outputs. They are not installed binaries or a release.

## Review disposition

All children use `ds-oc/deepseek-flash:high`.
The fresh initial reviewer identifies two required evidence repairs. Both are fixed.
The retained reviewer finds no P0 or P1 in the revised source.
The parent confirms final compilation and the actual CTest registrations.

| Remaining review note | Parent disposition |
| --- | --- |
| Non-sensor latch capture follows on the next iteration | Accepted limitation; operator notes list joy, tilt, action, loop-gap, and external-thread cases |
| Signed source delta can equal the initial `-1` sentinel after a one-microsecond backstep | Accepted diagnostic ambiguity; operator notes state it explicitly |
| Periodic 1 Hz output precedes later watchdog checks | Accepted limitation; cost is not measured; no latency guarantee |
| Stale detail formats at 500 Hz | FIXED by parent; detail now builds only on a set transition |
| Event test leaves temporary files | FIXED by parent; unique owned directory cleanup and parser-friendly output |
| Fixed registration changes simultaneous stale-source report order | Accepted equivalent safety behavior; operator notes give the deterministic order |

The parent small fixes follow the retained review. The revised build and focused tests cover their source.
The parent does not claim an atomic diagnostic copy of the safety decision.
A callback can commit between the sensor check and the diagnostic capture.
The snapshot prints its own time and its capture-to-emission delay.

## Operational status and limitations

- Software repair accepted. Historical stall cause remains unknown.
- The new lines and latch records are not exercised by a running ROS node.
- Runtime callback cost, diagnostic output cost, and robot command cadence are not measured.
- ThreadSanitizer covers the two components, not the complete ROS runtime.
- Source-wiring tests inspect code text. They do not prove live execution behavior.
- Process-lifetime diagnostic maxima have no paired event time.
- No aarch64 rebuild, release generation, installation, deployment, push, or robot test occurs.
- Shared x2-humble build and install trees remain untouched.

## Next action

The operator can authorize an isolated diagnostic robot build, installation, and bounded observe-only test.
That test must create zero command publishers and change no robot mode.
The operator needs no motion test to qualify the receive path first.
A commit also needs explicit authorization.

## Evidence and instructions

- [Final evidence directory](../sensor-watchdog-validation-20261012/).
- [Operator diagnostics guide](../../docs/operator/SENSOR-WATCHDOG-DIAGNOSTICS.md).
- Initial workflow: `7a9a85ff-f38f-49f9-a303-b94a1e4039da`.
- Repair workflow: `518fea70-ea2a-4e81-95d0-b1276504543f`.
- Mission: `06605c73-936f-4eb4-b2f7-ef1e540ca806`.
