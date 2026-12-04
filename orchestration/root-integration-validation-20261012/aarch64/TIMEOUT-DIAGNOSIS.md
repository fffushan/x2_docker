# Aarch64 build: timeout diagnosis

Checked: 2026-10-12 13:13 (+08).
Monitor 68 stops on a 180 s inactivity timeout. No command exit code is available.
The exact owned container and wrapper processes no longer exist.
The previous installed controller remains dated 2026-10-11; do not treat it as the new build.

The package logs contain compiler progress that the monitor cannot see.
The planner worker reaches 98% and produces a new binary.
Most controller objects have current timestamps; `hardware_runtime.cc.o` remains from the previous build.
The compiler log reports warnings but no compiler error before termination.
The command log shows `cmake --build ... -- -j24 -l24` despite the wrapper's environment setting of 8.
The colcon output capture and long emulated compile explain the inactive console, not a proven compiler hang.

The next command isolates the remaining controller target.
It uses direct `cmake --build`, visible compiler output, and explicit `--parallel 8`.
Its 300 s inactivity bound reflects the measured heavy-file compilation cost.
Its total command bound remains 600 s.
The source hashes match the initial snapshot.
No source, optimization flag, numerical tolerance, or runtime behavior changes.
The command does not install, generate a release, or deploy.
Monitor 69 owns this diagnostic continuation.
