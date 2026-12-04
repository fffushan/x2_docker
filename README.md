# X2 Docker — simulation and deployment for AgiBot X2

Runs the AgiBot X2 AimDK prebuilt MuJoCo simulator and the `x2_rl_deploy_controller` policy
node inside an Ubuntu 22.04 + ROS 2 Humble container. The controller binary is **the same**
for simulation and the real robot — a clean sim run is evidence about the deployed controller.

Design records, operator notes and reports are indexed in [`docs/README.md`](docs/README.md).
Current cross-repository status is in [`../research/NOW.md`](../research/NOW.md).

## Quick start

```bash
cd ~/projects/x2_docker

# 1. Enter the container (builds image first if needed)
./x2-dev.sh

# 2. Inside the container, build once
./build_controller.sh sim

# 3. Host: start the simulator (GUI window)
./start_harness.sh

# 4. In the container terminal: launch the controller (config NAME + policy name; the
#    configuration file carries the launch mode, so there is no --simulation flag)
./start_controller.sh --config x2_sim_harness.yaml --tracking-policy x2_qianghuo_dr

# 5. At the keyboard: 2 → JOINT_DEFAULT, then a+4 → tracking, or a+6 → tracking with recovery
```

| command | what it does |
|---|---|
| `x2-dev.sh` | build image if needed, start container, log in |
| `start_harness.sh` (host only) | launch MuJoCo with harness (x2_suspended) |
| `start_controller.sh` (container) | launch controller — see below |
| `release_harness.sh` (host only) | manual harness release (optional — controller does it automatically) |
| [`tools/replay_run.py --viewer viser`](docs/operator/REPLAY-VIEWER.md) (laptop) | step through a recorded run in 3D and compare joint targets, commands, and measured positions |
| `build_controller.sh sim` | build inside container |
| `build_controller.sh robot` | cross-build aarch64 release bundle for PC2 |
| `deploy_controller.sh` | copy release bundle to the robot |

For detailed setup, image design, and the simulation model see [SETUP.md](SETUP.md).
For the hardware controller design and state machine see [HARDWARE_CONTROLLER_DESIGN.md](HARDWARE_CONTROLLER_DESIGN.md).
For the real-robot deployment checklist see [REAL_ROBOT_DEPLOYMENT.md](REAL_ROBOT_DEPLOYMENT.md).

---

## 1. Start or enter the container

```bash
cd ~/projects/x2_docker
./x2-dev.sh               # build → start → login
./x2-dev.sh run 'ros2 topic list'    # single command inside
./x2-dev.sh status        # image/container state
./x2-dev.sh rebuild       # rebuild image from scratch
./x2-dev.sh stop | start | rm | logs | root
```

The persistent container is named `x2-humble`. The host's `~/projects` is mounted at `/work`,
so this repo is `/work/x2_docker` inside. `--net=host` and `--ipc=host` give ROS 2 DDS and
AimRT shared memory access; GPU rendering is enabled when the NVIDIA container runtime is
present.

## 2. One-time build

The AimDK ships two partial `aimdk_msgs` sources that must be unioned, or neither the
simulator nor the controller fully works:

```bash
SDK=/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs
FULL=/work/x2_references/aimdk-aarch64-artifacts/src/aimdk_msgs
rm -rf ~/union_aimdk_msgs && cp -a "$FULL" ~/union_aimdk_msgs
cp -a "$SDK/interface/robot/hds" ~/union_aimdk_msgs/interface/robot/

mkdir -p ~/ws && cd ~/ws
colcon build --paths ~/union_aimdk_msgs /work/x2_docker/x2_controller/x2_rl_deploy_controller
```

`./build_controller.sh sim` does this in one step (including unit tests with `--test`).
The workspace persists across container sessions but must be rebuilt if the container is
recreated.

## 3. Workflow

### Step 1 — host: launch the simulator with the harness on

```bash
cd ~/projects/x2_docker
./start_harness.sh
```

Launches the GUI simulator with the `x2_suspended` variant (two shoulder bands holding the
robot up). The simulator stays running until closed.

#### Tennis runs: the ball publisher

`./start_harness.sh --tennis` also starts the **ball publisher**, the stand-in perception process
the tennis policy reads. It publishes `/x2/tennis/ball_camera` from the simulator's own ball, on
the training run's acquisition schedule: 15 Hz nominal interval, latency drawn 40-140 ms per
sample, a 10 % stall of 100-200 ms per acquisition, and uniform +/-10/10/15 mm noise. It runs no
physics of its own, so the ball the policy sees is the ball in the scene.

Every parameter is a key in `tools/tennis_shadow/publisher.json`: rate, latency, stall, noise,
seed, topic. Edit the file and relaunch. The launcher **stops the previous publisher first**, so
an edit always takes effect and a node left over from an earlier session is replaced.

```bash
$EDITOR tools/tennis_shadow/publisher.json    # e.g. latency_ms, stall_prob, noise_mm, rate_hz
./start_harness.sh --tennis                   # replaces the old publisher, prints the model

# did it publish?  the launcher waits for a nonzero publish count and echoes the model line;
# the full record is in the node's own log:
docker exec x2-humble bash -lc 'tail -3 /work/x2_docker/log/tennis_shadow.log'
docker exec x2-humble bash -lc 'source /opt/ros/humble/setup.bash && \
  ros2 topic hz /x2/tennis/ball_camera'
```

A run uses one ball source. `stereo` — this publisher — is what `x2_tennis.yaml` declares; its
simulation twin `x2_tennis_mocap.yaml` declares `mocap` instead, and then the publisher is not used.
The values shipped in the file are the ball-stream condition of the training run `p4-bed30`
(`params/env.yaml`, the `ball_hist_pelvis` term), so change them to state a different test, not to
tune a run. Full reference: [`tools/tennis_shadow/README.md`](tools/tennis_shadow/README.md).

A research-only motion-capture replay is opt-in and does not change the shipped defaults:

```bash
BALL_PUBLISHER_CONFIG=/work/x2_docker/tools/tennis_shadow/publisher_mocap_replay.json \
  ./start_harness.sh --tennis
./start_controller.sh --config x2_tennis_mocap.yaml
```

It replays the measured `tools/tennis_shadow/replay_data/fixture.npz` timing and scatter over the
simulator's own world ball and pelvis packets, publishing schema_version 1 JSON on
`/x2/sim/mocap/frames`.  It has no true recorded trajectory, no absolute latency, and no
closed-loop or hardware validation; see the publisher README's replay section for the limits.

Both simulation tennis configs ship `history: spaced`.  The spaced-versus-latest A/B is the
block-level key `hardware.ball_observation.history` in `x2_tennis_mocap.yaml`; its exact commands
are in [`docs/operator/RUN-TENNIS-MOCAP-HISTORY-AB.md`](docs/operator/RUN-TENNIS-MOCAP-HISTORY-AB.md).

### Step 2 — container: launch the controller

```bash
cd /work/x2_docker
./start_controller.sh --list-configs                            # what each configuration enables
./start_controller.sh --config x2_sim_harness.yaml              # standing only
./start_controller.sh --config x2_sim_harness.yaml --tracking-policy x2_qianghuo_dr
./start_controller.sh --config x2_sim_harness.yaml --tracking-policy flow36-baseline  # flow bundle
./start_controller.sh --config x2_sim_harness.yaml --list-policies           # read-only
./start_controller.sh --config x2_sim_harness.yaml --check-config            # validate, no launch
```

One configuration file drives a run.  The files live in the fixed directory
`x2_controller/x2_rl_deploy_controller/config/hardware/`, so `--config` takes a file **name**
(a path still works), and the file carries every parameter of the run: the launch mode
(`launch_mode:`), the state source, the policy gains, the limits, the D5 lane keys and the
evidence directory.  There is no `--simulation` and no `--hardware` flag, and no implicit config
default: `--list-configs` prints each file with the features it enables.

The anchor frame is selected **automatically** from the policy's ONNX metadata (`anchor_body_name`).
No `--anchor` flag, filename heuristic, or config override is needed. Unsupported anchors are
rejected before launch. See `--check-config` output for the resolved contract.

A normal launch runs a full ONNX/config preflight first. The script kills any existing
controller **after** successful preflight, then execs `ros2 run x2_rl_deploy_controller ... --hardware`.
Ctrl+C stops it. The same binary and procedure run on the real robot.

Single keypresses (no Enter needed) once running:

```text
2        JOINT_DEFAULT: 3.00 s min-jerk to the policy default pose, policy-scaled gains

a then 3  standing policy: same gate, 0.5 s blend
a then 4  tracking policy: probe + yaw-align, 0.5 s blend   (--tracking-policy NAME)
a then 6  tracking WITH automatic recovery: shadow standing + handover at motion end

a+3 or a+4  mid-RL policy switch (near-stillness gate)

0 or 1   latched damping (stop)          s  status          h  help
```

`a then 5` loads the SDK vendor baseline (29-joint, simulation-only, no policy switch
support). The arm window is 2 s: `a` arms, then `3`/`4`/`6` must follow without any other
key (including Enter).

**a+6 (handover to standing)** — the shadow standing policy runs alongside the motion policy and
takes over command at the end of the clip. The **PPO tracking lane** auto-detects its endpoint by
probing the ONNX model at launch (no per-model config, no hash pinning) and optionally hands over
early via `early_frame` in the sim config. The **`vae_tracking` lane** uses the bundle's KNOWN
clip length instead, so nothing is probed: it hands over `recovery.early_s` (0.16 s by default)
before the last frame, with `recovery.blend_s` blending physical targets and gains. That block is
deliberately **outside** `sim:` — the identical block is read by simulator and robot configs, so
the handover has one code path and no environment-specific branch — and it requires the shadow to
have produced a result for the engagement, otherwise the handover is refused and the lane keeps
its final-reference hold.

### VAE tracking bundles (`vae_tracking` family)

A second tracking family is selected through the same `--tracking-policy NAME` interface: a
`NAME` that resolves to a v2 (single-teacher) or v3 (teacher-cohort) bundle descriptor
(`<store>/<NAME>.yaml` plus the closure files it names) loads as a `vae_tracking` policy instead
of a single PPO graph. The store carries v3 cohort bundles such as `vgk36-baseline` and
`multimotion144-fn-seed1-400k`.

- **encoder** `reference[1,68]` -> `latent[1,32]` runs on every policy step (posterior mean, no
  sampling); **decoder** `latent[1,32]` + `conditioning[1,99]` -> `actions[1,31]`.
- The saved **gravity** decoder schema only; unsupported schemas are refused at load. The learned
  normalizers are applied exactly once, inside the two ONNX graphs (`contract.json` records their
  frozen statistics for provenance and the loader validates that record without applying any
  normalization), and the controller adds no normalization, no target slew limit and no policy
  joint clamp.
- 50 Hz inference in the existing worker thread; the 500 Hz command/safety path is unchanged.
- `a+4` / `a+6` open an operator **reference-motion menu** (this replaced the old stateless
  rotation): the controller prints each bundle member as `r<id>: <teacher_id> (<s> s)` and the
  operator types `r<id>` + Enter to engage that member. `rid` is a per-bundle ordinal over the
  digit alphabet `{3..9}` (`r3…r9`, `r33…r39`, `r43`, `r44`), not a stable cross-bundle id; the
  `teacher_id` is fixed by the bundle. The menu opens only when the lane is idle (standing, or a
  finished `a+4` endpoint hold); an actively playing clip is refused. Empty Enter cancels, an
  unknown id reprints the menu, there is no timeout, and `0`/`1` still latch damping at all times.
  `a+3` stays standing; mid-RL switching keeps the near-stillness gate. `a+6` engages on the same
  terms and additionally arms the handover to the standing policy (`recovery.enabled: true` arms it
  on every engagement). Every safety refusal still takes precedence, so a+6 can never reach a state
  a+4 could not. The handover frame comes from the bundle's known clip length, never a probe, so
  simulation and robot derive the same frame from the same bundle. If the shadow has produced no
  result for the engagement, the handover is refused and the lane keeps its final-reference hold
  instead of seeding the standing policy with an unrelated action history.
- The clip plays once and then **holds the authored final reference frame while inference
  continues** (one `vae_endpoint` evidence event; no wrap to frame 0, no frozen action).

```bash
./start_controller.sh --config x2_sim_harness.yaml --check-config --tracking-policy vgk36-baseline
./start_controller.sh --config x2_sim_harness.yaml --list-policies       # lists vae_tracking
./start_controller.sh --config x2_sim_harness.yaml --tracking-policy vgk36-baseline  # sim rehearsal
```

`start_controller.sh` has no observe-only mode (it runs the harnessed hardware lane); for a
publisher-free VAE diagnostic run use the binary or the release launcher directly:

```bash
ros2 run x2_rl_deploy_controller x2_rl_deploy_controller --observe-only \
  <config> --tracking-policy vgk36-baseline
```

Observe-only exercises the real bundle (encoder, decoder, hypothetical previous-action history)
while constructing **no command publishers, no harness release, no RL state**; activation keys
are refused. It is an inference check, not evidence of closed-loop stability.

### Diffusion bundles (`diffusion_tracking` family, simulation only)

A third family is selected through the same `--tracking-policy NAME` interface: `NAME` that
resolves to a D5 bundle directory `<store>/<NAME>/descriptor.json` (plus the exact asset closure
that descriptor declares) loads as a `diffusion_tracking` policy. This family is
**simulation-only**: it is hard-refused without an explicit `sim.diffusion` state-provider
block, so a robot/default configuration cannot load it, and there is no `--hardware` escape
hatch. A commanding simulation run uses the explicit `--simulation <config.yaml>` mode (the
wrapper's `--simulation` flag); `--simulation` refuses any config without a `sim:` block, and
`--hardware` refuses this family before ROS init. A name that collides with a `.onnx` or a VAE
`.yaml` of the same name is refused.

- `descriptor.json` declares the frozen task identity, dimensions (state 135, latent 32, token
  167, conditioning 99, action 31, window 41 = 8 past + current + 32 future), the 31-joint action
  contract, the source statistics, the 1001-value alpha schedule and the seven hashed assets
  (denoiser, bootstrap encoder, deployment decoder, statistics, motion, VAE contract, unchanged
  source VAE descriptor). Every declared SHA-256 is checked against the bytes actually loaded.
- Measured world state comes **only** from the vendor-simulator shim's coherent read-only packet
  (`X2_DIFFUSION_SNAPSHOT`, the same path as `sim.diffusion.snapshot`). Nothing is estimated, no
  legacy harness file is read, and the 20 body names are declared explicitly in the config and
  verified against the packet.
- Unguided preparation (`a` then `7`): the live simulation configuration uses `zero_fill` history.
  Standing or JOINT_DEFAULT remains the predecessor until the first accepted diffusion action.
  The legacy `reference_pairs` option collects eight committed VAE pairs; it is not used by guided startup.
- Ownership is split exactly as declared: the keyboard handler only queues `a+7`/`a+8` (so `0`/`1`
  keep stop priority) and, for `a+8`, only hands the selected reference table to the lane, the 500 Hz
  loop only commits the action and posts one receipt token into the lane's mailbox, and the 50 Hz
  owner thread drains that mailbox, records the history pair and only then advances the reference
  clock and the previous action. A produced-but-uncommitted command records nothing and moves nothing.
- Keyframe guidance (`a` then `8`): the operator picks one verified guidance reference of the
  selected bundle (the descriptor's optional `guidance_references` list; each entry is a
  `x2-d5-guidance-reference-v1` world-state table). Opening the menu requires the standing policy
  to be the current owner. Select the generated `r<id>` token and press Enter, as in the VAE menu.
  Display names such as `vgk001` are labels; `0`/`1` remain stop keys.
  Opening installs nothing; empty Enter cancels and an unknown token keeps the menu open.
  The selected reference is copied into the lane and queues
  guided preparation: the standing policy keeps command ownership (and keeps publishing) until
  the manager accepts the first guided action, and the reference clock starts at that accepted
  action. Every guided plan fixes the reference states at `f+16` (window row 24) and, while it is
  in range, at `f+30` (row 38): clean 135-state slices with zero state ids, whose 32 latents stay
  denoising variables. The reference is aligned once in horizontal position and yaw; height is preserved.
  When `f+16` leaves the reference the controller asks the standing policy for the
  command path exactly once, with no velocity gate, and builds no new diffusion plan; the last
  accepted guided plan remains the only fallback until standing owns the command path. The
  unconditional `a+7` path is unchanged and drops any selected reference before it prepares.
- Discarded warmup, then the manager commits the handover: once the preparation reaches its
  planner stage (after the frozen eight-pair prefix for `a+7`, at once for the zero-fill guided
  preparation) three discarded owner decodes plus one bounded planner request on a cloned RNG run
  on the preparation thread, ending in READY. Warmup and READY publish no diffusion output and no
  reference command is continued past the frozen prefix. The manager commits READY -> ACTIVE when
  it accepts the first prepared action; there is no separate operator activation key. After the
  commit every 50 Hz step decodes the current row with fresh measured conditioning.
- The persistent planner worker is a separate child process that creates its denoiser session
  after `exec`. It is preloaded at controller launch, including a discarded GPU call for kernel compilation.
  Healthy standing handover retains the preloaded worker. Release, fault, and shutdown close and reap it.
  Evidence records `diffusion_cleanup_confirmed`.
- Guided bundles can list any member of the same frozen VAE cohort. Full-state references come from
  the original motion NPZ files; the VAE `q`/`dq` table does not contain the required world-state channels.
  See [reference export tooling](x2_controller/x2_rl_deploy_controller/tools/diffusion_d5/README.md).
  Existing bundles without `guidance_references` keep `a+7`; `a+8` reports that references are absent.
- **The CPU backend cannot meet the live window; the CUDA backend can.** One real planner round
  trip is about 0.28-0.37 s and the discarded warmup about 0.26-0.30 s on this host's CPU ONNX
  Runtime 1.23.2, so the CPU path would need a separately approved owner for the gap between the
  eighth committed pair and the first ACTIVE action. On the local GPU the same round trip is about
  15 ms, and the denoiser compiles its CUDA kernels once at controller launch, before any policy is
  engaged (`sim.diffusion.planner_ready_timeout_ms` bounds that startup). Live activation is
  **demonstrated** on that path: ownership transfers to the diffusion owner and the recorded trials
  show 34-53 s of owner windows (`orchestration/2026-10-11/G6-LIVE-MEASUREMENT-20261011.md`). Frozen startup,
  history and watchdog semantics are otherwise unchanged.

## Sensor watchdog classification

A sensor group's classification decides whether its silence stops the robot:

| Class | Groups | Behaviour |
| --- | --- | --- |
| checked, balance-critical | `leg`, `waist`, `torso_imu` (the PELVIS-mount IMU) | latches damping after `safety.sensor_timeout_ms` (100 ms) |
| non-critical (upper body) | `arm`, `chest_imu` | reported at `safety.non_critical_sensor_timeout_ms` (500 ms), never latches |
| unmonitored | `head` | no latch and no report; still marked, so its age stays visible in evidence |

The configuration refuses to list `leg`, `waist` or `torso_imu` in either excluded list. The head
is still subscribed: `head_yaw_joint` and `head_pitch_joint` are part of the 31-joint action
contract and the observation, so it is only its *watchdog* role that is removed.

```bash
# offline preflight (publisher-free, no simulator needed).  Naming the diffusion config is
# enough: it declares launch_mode: simulation and the policy store and snapshot path come
# from it.
./start_controller.sh --config x2_sim_diffusion_gpu_phase.yaml --check-config --tracking-policy <name>
./start_controller.sh --config x2_sim_diffusion_gpu_phase.yaml --list-policies   # lists diffusion_tracking
# simulation run (the shim must publish the snapshot path named in the config).  Use the
# GPU config: the CPU variant cannot sustain the lane (a plan needs 20 passes and its window
# is 32 rows), so most ticks would have no fresh action and the 100 ms supervisor would
# latch action_stale after a+7.  For a hardware comparison set `denoise_delay_ms: 60` in the
# config's sim.diffusion block: the run states its own latency and its own debug switch, so no
# environment variable is needed.
./start_controller.sh --config x2_sim_diffusion_gpu_phase.yaml --tracking-policy <name>
# closed-loop phase-selection arm (measured 2026-10-13 as NOT a fix; see the config header):
./start_controller.sh --config x2_sim_diffusion_gpu_phase.yaml --tracking-policy <name>
```

The release path packages a bundle with one flag and refuses an incomplete, mixed, duplicated or
escaping closure before any Docker work:

```bash
./build_controller.sh robot --include-policy vgk36-baseline   # cross build + gates + package
cross-aarch64/package.sh --hardware --include-policy vgk36-baseline --policy-store <store>
```

See [REAL_ROBOT_DEPLOYMENT.md](REAL_ROBOT_DEPLOYMENT.md) §18 for the exact export, packaging and
preflight commands, which validations have actually run, and which remain operator gates.
Packaging and preflight are offline; running a VAE bundle on the robot is a separate, explicitly
granted operator decision, and this document grants nothing.

### Step 3 — harness release

The controller releases the harness automatically: the first accepted RL inference writes
`release` to the shim control file. The bands never carry the robot while a policy walks it.

```yaml
sim:
  release_harness: true   # false → keep manual
  settle_s: 1.0           # pin motion reference for 1 s after release
  ctrl_file: "/tmp/x2_hook_ctrl"
```

For a release without RL, or with `release_harness: false`, run from the host:

```bash
cd ~/projects/x2_docker
./release_harness.sh
```

Check the harness state from any shell:

```bash
docker exec x2-humble cat /tmp/x2_hook_state
```

`stiffness=0.0,0.0 damping=0.0,0.0` means the bands are off. Release stays in effect for
the rest of the trial.

#### The tennis ball is a separate release

A tennis overlay carries a `ball_hold` world weld on the ball. It is **not** part of the band
release: the shim keeps a second latch, so `a+t` lets the robot go while the ball keeps hanging
where it was placed. Choose who drops it in the same `sim:` block:

```yaml
sim:
  ball_release:
    mode: key      # on_engage | key | never
    key: r         # used by mode: key
```

- `on_engage` (default) writes `release` and `ball_release` together — the coupling every launch
  had before the split.
- `key` writes only the band release, and the console byte (default `r`) drops the ball. That is
  the pilot condition: hold at a fixed height, wait, then release. Unguarded on purpose — the
  ball can be dropped before or after the band.
- `never` leaves the weld closed for the whole launch.

One shot per simulation in every mode, like the band. The shim's GUI Reset closes the weld again
for the next trial. `./release_harness.sh` writes both commands, so a scripted trial that wants
the old behaviour needs no change.

The state file reports the two latches separately — `mode=` is the band, and `ball=` trails the
line:

```text
... rezeros=0 ball=hold
```

### Step 4 — reset and relaunch for the next trial

To run another policy trial without restarting the simulator:

1. **Stop the controller** with Ctrl+C. The simulator keeps running; the harness stays released.
2. **Click the Reset button** in the vendor simulator GUI. This restores the original
   model-defined tendon coefficients and starts a new held trial. A stale `release` left in
   the control file from the previous trial is automatically suppressed.
3. **Relaunch the controller** — `./start_controller.sh --config x2_sim_harness.yaml \
   --tracking-policy NAME` (same or different policy). Auto-release works again.

The controller still has a process-lifetime release latch (it writes `release` once per
launch). The shim's reset-to-hang is what makes repeated trials possible without restarting
the simulator.

> After rebuilding the shim (`./shim/build.sh`), restart the simulator once
> (`./sim.sh stop && ./start_harness.sh`) to load the new `libbandhook.so`.

## 4. Build and deploy (controller only)

**Target slew limiting is removed** from the shared simulation/hardware controller.
Policy targets are no longer capped at 8 rad/s (limbs) or 4 rad/s (head); legacy
`slew_rates` YAML blocks are ignored with a warning. Existing engagement blends,
`JOINT_DEFAULT` minimum-jerk transitions, gains and fault handling remain. Rebuild the
controller before testing; editing source/config does not change an installed binary.

```bash
# Sim lane (x86-64, inside the container)
./build_controller.sh sim
./build_controller.sh sim --test    # also build and run unit tests

# Robot lane (aarch64 cross-build via QEMU)
./build_controller.sh robot
./build_controller.sh robot --release-id my-change-7a9b09c --jobs 16

# Deploy to PC2
./deploy_controller.sh                          # default host 172.21.204.236
./deploy_controller.sh --smoke                  # also run --check-config on the robot
```

`build_controller.sh robot` runs release gates and writes `dist-aarch64/x2-policy-<id>{,.tar.gz}`.
`deploy_controller.sh` scp's the bundle to the robot's release root, extracts it, verifies
SHA256SUMS, and does **not** activate it — activation stays operator-driven.

## 5. Evidence and logging

A controller run writes into `x2_controller/x2_rl_deploy_controller/logs/hardware_runs/`:

| file | contents |
|---|---|
| `manifest_<run>.json` | config, model hash, run metadata, sim settings |
| `events_<run>.jsonl` | state transitions, faults, mode changes |
| `samples_<run>.csv` | control-loop samples (ring buffer, ~50 s window on fault) |

Analyze the newest run:

```bash
python3 analysis/tools/analyze_hardware_run.py x2_controller/x2_rl_deploy_controller/logs/hardware_runs
```

### Diagnostic trace (opt-in)

Add to a copied config YAML:

```yaml
diagnostic_trace:
  enabled: true
  directory: /tmp/x2_inference_traces
  queue_capacity: 256
```

Produces `inference_trace_<run>.jsonl` with exact ONNX inputs/outputs per inference cycle.
Off by default.

## 6. Harness model

The `x2_suspended` variant adds two one-sided spatial tendons from a fixed hook to lateral
sites on `torso_link`:

| parameter | value |
|---|---|
| stiffness | 2000 N/m |
| damping | 200 N·s/m |
| spring deadband | 0.30 m |
| hook height | 1.41 m |

Before release, the XML tendons hold the robot at its vendor stand pose with the soles just
touching the floor. After release (via `libbandhook.so` shim), stiffness and damping are zero.
The visual hook and bands remain visible. Click the simulator's Reset button to restore the
held state for the next trial.

## 7. Topic reference

| topic | direction | type | rate |
|---|---|---|---|
| `/aima/hal/joint/{leg,waist,arm,head}/state` | sim → controller | `JointStateArray` | 1000 Hz |
| `/aima/hal/imu/{torso,chest}/state` | sim → controller | `Imu` | 500 Hz |
| `/aima/hal/odom/state` | sim → controller | `Odometry` | 500 Hz |
| `/aima/hal/joint/{leg,waist,arm,head}/command` | controller → sim | `JointCommandArray` | 500 Hz |

The `/aima/hal/imu/torso/state` topic reports the **pelvis** orientation and pelvis-frame gyro,
despite its name, and `/aima/hal/imu/chest/state` reports the **upper torso** (the `torso_link`
mount). Both carry `frame_id: base_link`, so neither the topic name nor the header identifies the
body. Each mjlab tracking policy selects **two** things at load time from ONNX metadata:

- its **anchor frame** — `anchor_body_name` (`pelvis` or `torso_link`); and
- the **physical IMU** behind its `base_ang_vel` observation — the per-term sensor provenance the
exporter writes (`observation_terms_sensor_site` / `_body`), which must be site `imu_0` on
`pelvis` or site `imu_1` on `torso_link`. An export that declares none is legacy and means the
pelvis IMU.

Those two facts determine how the measured anchor is derived:

| anchor | IMU from metadata | measured anchor source | gyro source |
|---|---|---|---|
| `pelvis` | `pelvis` | `pelvis_imu` | `/imu/torso/state` |
| `torso_link` | `pelvis` | `pelvis_imu_plus_waist_fk` | `/imu/torso/state` |
| `torso_link` | `torso_link` | `torso_imu` | `/imu/chest/state` |

The last row is the **torso-IMU mode**: the torso orientation is measured directly instead of being
reconstructed from the pelvis IMU and the waist joints, and the torso gyro feeds `base_ang_vel`.
There is no launch flag and no per-policy YAML override — metadata is the only authority. A torso
IMU with a pelvis anchor, and a torso-IMU policy that also declares `projected_gravity` (a
pelvis/root-frame measurement), are rejected at load time rather than approximated.

See [SETUP.md](SETUP.md) §5c for the observation layout and anchor selection details.

> The torso-IMU mode is newer than the FK reconstruction and is **not yet validated on hardware**.
> For the *anchor*, FK reproduces the training target analytically (<1e-14° validated against the
> MJCF) and only depends on waist joint measurement, while the chest IMU disagrees with FK by a
> 2.4° median (`mjlab/logs/diagnostics/x2_real_imu_20260917/REPORT.md`). Torso-IMU anchoring is a
> robustness/consistency choice — no waist-encoder dependence, and the sensor the policy was
> trained to read — not a demonstrated accuracy win.

## 8. `sim.sh` — simulator management helpers

```bash
./sim.sh status    # check if simulator is running
./sim.sh stop      # stop the simulator
./sim.sh log       # tail simulator logs
```

These inspect or signal the simulator process only — they never touch the controller.