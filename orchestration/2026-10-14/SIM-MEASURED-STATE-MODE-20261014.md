# Simulated plant with the measured state: the `sim.measured_state: estimator` mode

Date 2026-10-14 12:40 (+08). Introduces one explicit configuration mode so a simulation launch can
drive the D5 lane from the **measured** root state — the estimator's `/x2_root_state` subscription
and the HAL sensors — instead of the simulator's ground-truth packet.

Status: implemented and validated by configuration checks and unit tests. **The engagement itself
has not been run.** No hardware was touched.

## 1. Why it needed a change, and how small it is

`hardware_runtime.cc:1186` already selects the measured-state provider from one fact:

```cpp
const bool hardware_source = cfg_.root_state.configured;
const bool simulation_source = cfg_.sim.configured && cfg_.sim.diffusion.configured &&
                               !cfg_.sim.diffusion.snapshot_path.empty();
```

So a simulation config that declares `hardware.root_state` + `hardware.diffusion` and **no**
`sim.diffusion` block already selects the measured path. The runtime needed no change at all.

One gate refused it: `DiffusionLaunchModeRefusal(1, HARDWARE)` — "a hardware declaration can never
run as a simulation launch". That premise is obsolete now that a simulated sensor suite exists, so
the mode is an explicit opt-in rather than a relaxed guard.

## 2. The rules

| configuration | measured state | accepted |
|---|---|---|
| `sim.diffusion.snapshot` (default) | the simulator packet | yes, unchanged |
| `sim.measured_state: estimator` + `hardware.root_state` + `hardware.diffusion` | the estimator | yes |
| `measured_state: estimator` without `hardware.root_state` | — | refused |
| `measured_state: estimator` without `hardware.diffusion` | — | refused |
| `measured_state: estimator` **with** a `sim.diffusion` snapshot | two sources | refused |
| `measured_state: snapshot` + `hardware.root_state`, simulation launch | — | refused, as before |
| any value other than `snapshot`/`estimator` | — | refused |

The mode is never inferred and the two sources are never silently resolved.

## 3. Files

- `include/.../hardware_config.h` — `Sim::measured_state_estimator`, documented.
- `src/hardware_config.cc` — parses `sim.measured_state`, then cross-checks the three requirements
  after both blocks are read, so each message names the missing key.
- `include/.../runtime_policy_logic.h`, `src/runtime_policy_logic.cc` —
  `DiffusionLaunchModeRefusal(launch_mode, source, simulation_measured_state = false)`; the default
  keeps every existing behaviour and assertion valid.
- `src/main.cc` — passes `config.sim.measured_state_estimator` at both call sites.
- `tests/hardware_logic_tests.cc`, `tests/diffusion_integration_tests.cc` — four new cases each:
  the opt-in is required, it is accepted, it does not change the hardware side, and it never lets a
  snapshot authorise a hardware launch.
- `config/hardware/x2_sim_estimator_state.yaml` — the run configuration. Derived from
  `x2_sim_diffusion_gpu_phase.yaml` (a plant known to work in this container) with the lane keys
  moved from `sim.diffusion` to `hardware.diffusion`, keeping only the keys the hardware block
  accepts; `hardware.root_state` and `hardware.diffusion` taken from
  `x2_standing_root_state_phase.yaml`; `execution_provider: cuda` as the sim arm uses.
- `start_harness.sh` — the robot variant is now overridable
  (`X2_HARNESS_ROBOT`, default `x2_suspended_chest_imu`), because the estimator's lever-attitude IMU
  is only real in the chest-IMU variant.

## 4. Validation

- `./build_controller.sh sim --test` — clean build; `hardware logic tests: all passed` with the new
  cases.
- `./start_controller.sh --config x2_sim_estimator_state.yaml --tracking-policy vgk8-baseline
  --check-config` (inside the container) — `config check: PASS`, `launch mode simulation: eligible`.
- Five negative controls, each with its intended message: missing `hardware.root_state`; missing
  `hardware.diffusion`; a bad value (`groundtruth`); and a **valid** snapshot block combined with the
  opt-in ("the simulator packet would be a second measured-state source").
- The pre-existing behaviour is intact: the same refusals for a hardware arm in simulation mode and
  for a snapshot-only arm in hardware mode.

## 5. How to run it

The estimator needs an input, and in simulation the UWB does not exist, so a fake one is published
from ground truth. Four processes, in this order:

```bash
# 1. the simulator, on the host.  It now defaults to the chest-IMU variant, so the estimator gets a
#    real lever-attitude IMU.
cd ~/projects/x2_docker
./start_harness.sh                                    # wait for mode=hold ready=1 in the hook state

# 2. NO LONGER NEEDED (2026-10-14): start_harness.sh starts both of these itself, and the driver
#    reuses them instead of publishing a second stream.  Kept here because you may want a
#    different frame offset or noise level, which the harness takes from its environment.
ROS='source /opt/ros/humble/setup.bash; source $HOME/ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
docker exec -d x2-humble bash -lc "$ROS; python3 /work/x2_docker/analysis/root_state_estimator/sim_fake_uwb.py \
    --frame-yaw-deg 30 --log-csv /tmp/fake_uwb.csv > /tmp/fake_uwb.log 2>&1"
docker exec -d x2-humble bash -lc "$ROS; python3 /work/x2_docker/analysis/root_state_estimator/root_state_kf_node.py \
    --no-subscriber-grace 300 --sigma-pos 0.05 --sigma-acc 0.2 > /tmp/estimator.log 2>&1"

# confirm both are alive before engaging
docker exec x2-humble bash -lc 'tail -1 /tmp/fake_uwb.log; tail -c 300 /tmp/estimator.log'

# 3. the controller, in the container, with a real terminal for its console
docker exec -it x2-humble bash -lc "$ROS; cd /work/x2_docker && ./start_controller.sh \
    --config x2_sim_estimator_state.yaml --tracking-policy vgk8-baseline"
# keys: 2 (JOINT_DEFAULT) -> a 3 (standing) -> a 8 (D5 guided) -> r 9 (member vgk006) -> Enter
#       0 stops
```

### How to know the robot is really running on the estimator

1. `--check-config` on this config prints `launch mode simulation: eligible` and nothing about a
   snapshot.
2. In the controller's evidence, the manifest records `diffusion_state_source=hardware_root_state`
   and `diffusion_snapshot=none`. That is the decisive line: the lane cannot read the packet.
3. The controller's own `root_state` event lines carry `ready=1` and the estimator's position, and
   they stop appearing if the estimator is killed — which is the fail-closed behaviour to expect.
4. Kill the estimator mid-engagement: the D5 handover must refuse or drop out. If the robot keeps
   tracking, something else is supplying state.

## 6. Limits

- The engagement has not been run. Only the configuration checks, the unit tests and the negative
  controls are evidence so far.
- `tests/x2_diffusion_integration_tests` needs a bundle directory, a worker executable and an oracle
  fixture; it was not run. Its four new assertions are duplicated in the logic tests, which did run.
- The mode is one-way on purpose: it never lets a `sim.diffusion` snapshot authorise a hardware
  launch, and it changes nothing about a hardware arm.
- The simulated UWB injects noise of the measured level, so any conclusion about tracking quality is
  conditional on that model.
- `start_harness.sh` now starts the fake UWB and the estimator (skip with `--no-sensors` or
  `X2_HARNESS_SENSORS=0`), writes their pid files to `log/`, and reuses a live instance rather
  than starting a second one.  Validated 2026-10-14 14:09 (+08): harness up with the chest-IMU
  variant, both sensors running, `published 3` and the correct offset sign in the fake UWB log,
  then `run_estimator_in_sim.sh --no-sim-start --keep-sim` reused them and scored a bag:
  velocity error median 0.0079 / p95 0.021 m/s, and psi again wrong by -53.2 deg with the
  0.176 m position bias its 0.179 m lever arm predicts.  The sensors are inert for a
  packet-based configuration, so the controller's config still decides which path runs. See `ESTIMATOR-IN-SIM-20261014.md`.
