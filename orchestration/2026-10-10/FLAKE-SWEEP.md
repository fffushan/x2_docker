# Flake sweep across every offline suite

Parent-run 2026-10-10 (+08), after the G3c fix. Reasoning: `SlowSuccessor` had a 10% false-failure
rate that nobody had noticed, so the other suites were swept for the same problem. A flaky suite on an
ownership property is worse than a missing one, because a future reader cannot tell it from a real
defect.

Every suite was rebuilt from the committed tree and run repeatedly, sequentially, on an otherwise
quiet host.

| Suite | Runs | Result |
|---|---|---|
| `policy_manager_tests` | 40 | 40 pass |
| `command_path_tests` | 40 | 40 pass |
| `safety_time_tests` | 40 | 40 pass |
| `vae_runtime_tests` | 30 | 30 pass |
| `ort_session_options_tests` | 40 | 40 pass |
| `diffusion_runtime_tests` | 25 | 25 pass |
| `diffusion_runner_tests` | 40 | **40 pass** (36 of 40 before the G3c fix) |
| `runner_tests` (G1b) | 25 | 25 pass |

**280 runs, 0 failures. No intermittency found outside the test G3c fixed.**

One correction to the record, because the sweep's own first pass was misleading: the
`ort_session_options_tests` row initially showed 0 of 40, which was the parent's build error (the ONNX
Runtime link flags were omitted and stderr had been suppressed), not a defect. Rebuilt correctly, it
passed 40 of 40.

Not swept: `diffusion_integration_tests`, which takes minutes per run and needs the real closure, the
worker binary and the oracle fixture. It was run 4 times during this session and passed every time,
plus once per container `ctest`; that is not enough runs to claim it is non-flaky, and no such claim
is made.
