# Parent software gate: watchdog candidate 1

Date: 2026-10-12 (+08).
Baseline: `140d787`.
Status: software gates pass; review and repair disposition remain pending.

## Validation

- Monitor 71: exit 0.
- Docker attach and container exit: both 0.
- Full x86 controller and planner-worker compilation: pass, CMake Release.
- Nine focused CTest suites: 9/9 pass, total 0.90 s.
- Safety concurrency suite: 873 assertions, zero failures.
- Receive diagnostics suite: 142 assertions, zero failures.
- Parent ThreadSanitizer repeats: both suites exit 0, zero warnings, with `setarch x86_64 -R`.
- Source snapshot: all 171 files match the current primary checkout after the build.
- Private container: removed. No shared build/install mutation.
- Build interval: 14:52:02–14:53:01 (+08).

Controller SHA-256: `0a751db9e8931af8e9a7d6ae4484215954093c2f982f3387ceb144bfb416bbce`.
Worker SHA-256: `46a17fd5f9578c20f125bdca73133da05843d892bdd1912a11714df9054ccb9c`.
These are private test binaries, not installed binaries or a release.

## Open findings

1. `ReceiveDiagnostics::Capture` can read a committed update later than its supplied clock.
   Parent reproducer: completion at mono 1002, snapshot clock 1001, receipt age -1 despite one completed sample.
   The control loop samples its clock before concurrent callbacks can commit. This ordering is reachable.
   The operator notes define -1 as unavailable/no completed sample. The current result is ambiguous.
2. Latch diagnostics run at the next control iteration, not at the sensor-latch decision.
   A receive recovery before that iteration can overwrite the failing snapshot.
3. The runtime output omits callback-entry time/age and header-stamp delta although the helper stores them.
4. The existing noncritical stale-set comparison includes growing age and emits repeated events at control-loop rate.
   The repair plan explicitly includes this bounded-output concern. Minimal name-set comparison remains pending.

The fresh DeepSeek reviewer receives these questions and the parent repro.
The parent has not accepted the candidate.

## Limits

No controller launch, ROS runtime flow test, aarch64 build, commit, release, installation, or robot test.
Historical stall cause and physical reliability remain unknown.
