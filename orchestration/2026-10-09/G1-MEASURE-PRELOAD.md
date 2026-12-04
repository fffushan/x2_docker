# G1 preload measurement

Date: 2026-10-09 (+08). Source: `e200765`. Host: x86-64 Linux, CPU ORT 1.23.2.

Scope: the installed bundle at `/home/agiuser/projects/x2_docker/x2_controller/x2_rl_deploy_controller/config/rl_model/tennis-d5-cpu/`.
The three weight files are 103,455,638 bytes (98.7 MiB). Each repetition used a fresh child
measurement process, the real bundle loader, the real CPU ORT wrappers, and the real spawned
planner worker. Inputs were fixed all-zero encoder, decoder, and planner tensors. Three
repetitions ran. `VmRSS` is in KiB. Entries are min / median / max.

## Startup timing and RSS

| stage | time (ms) | parent VmRSS before | parent VmRSS after | parent delta |
|---|---:|---:|---:|---:|
| bundle read + validate | 341.423 / 347.839 / 365.665 | 3664 / 3664 / 3664 | 118416 / 118420 / 118420 | 114752 / 114756 / 114756 |
| encoder ORT session create | 17.873 / 17.910 / 18.440 | 118416 / 118420 / 118420 | 155276 / 155280 / 155280 | 36860 / 36860 / 36860 |
| decoder ORT session create | 6.686 / 6.911 / 6.955 | 155276 / 155280 / 155280 | 163532 / 163536 / 163536 | 8256 / 8256 / 8256 |
| encoder first ORT call | 0.392 / 0.402 / 0.403 | 163532 / 163536 / 163536 | 163660 / 163664 / 163664 | 128 / 128 / 128 |
| decoder first ORT call | 0.260 / 0.265 / 0.269 | 163660 / 163664 / 163664 | 163660 / 163664 / 163664 | 0 / 0 / 0 |
| planner `Start` (worker ready) | 215.839 / 217.076 / 219.384 | 163660 / 163664 / 163664 | 242548 / 242552 / 242552 | 78888 / 78888 / 78888 |
| first valid plan | 254.347 / 254.499 / 254.939 | 242548 / 242552 / 242552 | 242572 / 242576 / 242576 | 24 / 24 / 24 |

The median parent RSS was 163536 KiB after both sessions existed and 242576 KiB after one
plan. The delta is 79040 KiB (77.2 MiB). Median child RSS was 211368 KiB after `Start` and
213052 KiB after the plan. Child delta was 1684 KiB. The child RSS came from
`/proc/<worker-pid>/status`.

First-call cost is separate from session creation. This run measured a 0.402 ms encoder first
call and a 0.265 ms decoder first call at the median. The earlier 158.9 ms decoder observation
was not reproduced. The cause of that difference is unknown.

## Contention probe

A sibling thread ran 100 `sleep_until` periods at 50 Hz. A second thread created both sessions
and made each first call. Jitter is absolute period error from 20 ms.

| repetition | p50 (ms) | p95 (ms) | max (ms) |
|---:|---:|---:|---:|
| 1 | 0.046 | 0.208 | 0.246 |
| 2 | 0.097 | 0.252 | 0.296 |
| 3 | 0.035 | 0.174 | 0.300 |
| min / median / max | 0.035 / 0.046 / 0.097 | 0.174 / 0.208 / 0.252 | 0.246 / 0.296 / 0.300 |

This is a **host proxy**. It is not controller evidence and is not PC2 evidence. Robot,
controller, ROS, DDS, simulator, and physical timing were not measured. Cold-cache, CPU
isolation, and other host configurations were not measured.

## Commands and limits

Host build used the available host ORT bundle, with no container:
`g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I shim/include -I /home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/include tests/diffusion_preload_measurement.cc src/diffusion_bundle.cc src/diffusion_numerics.cc src/diffusion_runtime.cc src/vae_tracking_adapter.cc src/policy_adapter.cc src/anchor_contract.cc src/x2_kinematics.cc -L /home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/lib -Wl,-rpath,/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008+0800/deps/onnxruntime-linux-x64-1.23.2/lib -lonnxruntime -lyaml-cpp -lpthread -o /tmp/x2-g1-measure-build/x2_diffusion_preload_measurement`

The worker build command was:
`g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -I x2_controller/x2_rl_deploy_controller/include -I shim/include -I /home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/include src/diffusion_planner_main.cc src/diffusion_planner_worker.cc src/diffusion_runtime.cc src/diffusion_numerics.cc -L /home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/lib -Wl,-rpath,/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/lib -lonnxruntime -lyaml-cpp -lpthread -o /tmp/x2-g1-measure-build/x2_diffusion_planner_worker`.

The worker was built from `diffusion_planner_main.cc`, `diffusion_planner_worker.cc`,
`diffusion_runtime.cc`, and `diffusion_numerics.cc` with the same ORT include and library
paths. Exact run: `LD_LIBRARY_PATH=/home/agiuser/projects/worktrees/x2_docker/d5-sim-20261008T212748+0800/deps/onnxruntime-linux-x64-1.23.2/lib /tmp/x2-g1-measure-build/x2_diffusion_preload_measurement /home/agiuser/projects/x2_docker/x2_controller/x2_rl_deploy_controller/config/rl_model/tennis-d5-cpu /tmp/x2-g1-measure-build/x2_diffusion_planner_worker`.

The CTest target is `diffusion_preload_measurement`. The ROS/CTest build was not run on this
host. In the container, build with `-DBUILD_TESTING=ON` and
`-DX2_D5_PRELOAD_BUNDLE_DIR=<installed-bundle-dir>`, then run
`ctest -R '^diffusion_preload_measurement$' --output-on-failure`.

Decision 24's 20 MB assumption is contradicted by the installed weights and the measured
resident cost. The measurement does not contradict decision 25; it does not test runner
injection or runner scheduling.
