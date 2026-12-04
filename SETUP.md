# How the X2 simulation environment is set up

This explains what `x2_docker/` contains, why it is a container, and how the vendor
simulator is wired together. For the day-to-day commands see [README.md](README.md).

## 1. Why a container at all

The host is Ubuntu 24.04; the AgiBot SDK's simulator is a prebuilt **x86-64** binary that
talks ROS 2 through a plugin compiled against **Humble** (Ubuntu 22.04):

- `lib/libaimrt_ros2_plugin.so` contains the literal string `/opt/ros/humble` and imports
  Humble-era sonames (`librclcpp.so`, `librcl.so`, `librmw.so`, `librcutils.so`,
  `libtracetools.so`, `liblibstatistics_collector.so`,
  `libstatistics_msgs__rosidl_typesupport_cpp.so`, `librosidl_typesupport_cpp.so`) with
  `rclcpp10…19` inline-namespace C++ ABI symbols.
- ROS 2 guarantees no cross-distro ABI or wire compatibility, and mixing Humble with
  Jazzy is documented to break (nodes invisible in one direction).
- The plugin cannot be rebuilt for another distro: the SDK ships no aimrt/aimrte headers
  or sources — only `aimdk_msgs` and `x2_rl_deploy_controller` are source.
- The robot itself is 22.04/Humble too (the bundled aarch64 msgs are `cpython-3.10`), so a
  Humble workstation matches what you will deploy to.

Hence: `ubuntu:22.04` + ROS 2 Humble in a container, while the host stays on 24.04.
Installing Jazzy natively is fine for other work, but the SDK components will not run in
it.

## 2. What the SDK actually contains

`~/projects/x2_references/aimdk-aarch64-artifacts` (SDK `aimdk v1.0.0-ga424add`):

| path | what |
|---|---|
| `extra/x2_rl_deploy/x2_rl_deploy_controller` | ROS 2 node **source**: `src/motion_control_node.cc` (the `RlDefault()` you adapt), `src/predictor/onnx/`, `config/motion_control.yaml`, `config/rl_model/kuailechongbai.onnx`, `include/.../robot_model.h` |
| `extra/x2_rl_deploy/x2_rl_deploy_mujoco` | prebuilt **x86-64** sim: `bin/aima-sim-app`, `bin/start_sim.sh`, 37 bundled libs (MuJoCo **3.3.7/3.3.8**, the aimrte 0.8.18 runtime, `libaimrt_{sm,net,ros2,nsm,monitor}_plugin`), model assets, `configuration/robot/lx2501_3_t2d5/{model_info,simulator,meshes}` |
| `extra/x2_rl_deploy/aimdk_msgs` | ROS 2 message/service definitions + `prebuilt_aarch64/` for the robot |
| `src/examples`, `src/py_examples`, `src/ruckig` | SDK examples, Ruckig trajectory library |
| `docs/cn/_build/html` | offline copy of the AimDK docs (`sh ./run_docs.sh 5789`) |

The sim's model assets are worth knowing: `model_info/x2.xml` is the vendor's own MJCF
(`model="x2t2.5"`), with `scene.xml` (floor), `model_info/default.yaml` (joint groups,
control type, sensor frames, nominal pose) and `simulator/default.yaml` (topics,
frequencies, backends, executors). 45 STL meshes ship alongside.

## 3. Image design (`Dockerfile`)

| element | why |
|---|---|
| `ubuntu:22.04` | the only base that can host a Humble userland matching the prebuilt plugin |
| TUNA mirrors (`UBUNTU_MIRROR`, `ROS_APT_MIRROR` build args) | `packages.ros.org` measured **0.02 MiB/s** from this host vs **2 MiB/s** for TUNA; `archive.ubuntu.com` 0.43 vs 2.22 MiB/s. The build needs no proxy because of this |
| Ubuntu mirror via **http** | the base image has no CA bundle, so an https mirror fails with `Certificate verification failed … No system certificates available` before `ca-certificates` can be installed (this was the original build failure). ROS stays on https; apt verifies everything by GPG anyway |
| `ros-humble-ros-base`, `ros-dev-tools`, `ros-humble-ros2cli`, `ros-humble-rclpy`, `sensor-msgs`, `joy`, `grid-map-msgs`, `grid-map-ros`, `rmw-cyclonedds-cpp` | the sim forces `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`; the docs list joy/grid-map as dependencies. Do **not** use `--no-install-recommends` here — it strips `ros2cli`/`rclpy` (they are Recommends of the metas) and you end up with no `ros2` command |
| `onnxruntime 1.23.2` + a hand-written `onnxruntimeConfig.cmake` | the docs' pinned version. The upstream tarball has no CMake package config, while the controller does `find_package(onnxruntime REQUIRED)` and links `onnxruntime::onnxruntime` |
| `libpcl-common1.12` | the only external library the prebuilt sim links that Ubuntu does not ship (verified with `ldd` over the binary and all 37 plugins) — without it: `libpcl_common.so.1.12: cannot open shared object file` |
| GL/X11 runtime libs (`libgl1`, `libegl1`, `libglfw3`, `libosmesa6`, `libx*`) | MuJoCo's viewer/GLFW inside the container |
| `libgflags-dev`, `libyaml-cpp-dev`, `libeigen3-dev`, `ncurses`, `curl`, `cmake`, build-essential | SDK prerequisites, needed to build `aimdk_msgs` and the controller |
| user `dev` with **your** UID/GID + passwordless sudo, `WORKDIR /work` | files created in the `/work` mount stay owned by you, and you can still `apt install` inside |
| `/etc/profile.d/ros2-humble.sh` + a `.bashrc` line | Ubuntu's `~/.bashrc` returns early for non-interactive shells, so `docker exec … bash -lc` (what `x2-dev.sh run` uses) would otherwise have no ROS environment |
| `ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `NVIDIA_DRIVER_CAPABILITIES=all` | match `start_sim.sh`; enable GPU rendering |

## 4. Container runtime design (`x2-dev.sh`)

`./x2-dev.sh login` creates a **persistent** container (not `--rm`) and execs a shell into
it, so the container's `~/ws` workspace survives between sessions.

| flag | reason |
|---|---|
| `--net=host` | ROS 2 DDS discovery between the sim, the controller and your tools, and X11 (together with the socket mount) |
| `--ipc=host` | the sim's AimRT **`sm`** plugin uses POSIX shared memory; Docker's default `/dev/shm` is 64 MB |
| `--gpus all`, `NVIDIA_DRIVER_CAPABILITIES=all`, `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia` | GPU rendering in the viewer; the last two matter on this hybrid-GPU laptop. Only added when the NVIDIA container runtime is present (`--no-gpu`/`--gpu` override) |
| `--device /dev/dri` | direct rendering devices |
| `-v ~/projects:/work` | the SDK and your projects are visible inside (`--mount DIR` to change) |
| `-e DISPLAY=:1 -v /tmp/.X11-unix:/tmp/.X11-unix` + `xhost +local:docker` | the MuJoCo window on your screen. Revoke later with `xhost -local:docker` |
| `--add-host x2-humble:127.0.0.1` | silences `sudo: unable to resolve host` |
| `--build-arg HTTP_PROXY/HTTPS_PROXY/…` when a proxy is configured, plus `--network=host` for builds whose proxy is loopback | the daemon and build containers do not inherit your shell's proxy variables (see README.md, "Slow downloads") |

## 5. The simulator's model

From `configuration/robot/lx2501_3_t2d5/model_info/` (the "lx2501_3_t2d5" variant the SDK
selects as robot 0):

- `x2.xml`: 31 joints / 32 bodies / 87 geoms / **31 `motor` actuators whose `ctrlrange` is
  the torque limit**; physics timestep 0.001; no keyframe.
- Collision set: mesh hulls per link, `col_{left,right}_hip_roll_link` (the hip-roll mesh
  scaled `1.0 0.9 1.0`), **12 foot spheres per ankle**, a cylinder on `head_pitch_link`,
  and *no* collider on `waist_yaw`, `head_yaw`, `wrist_yaw`.
- Joint defaults: `damping=0`, `armature=0.03`, `frictionloss=0.3`.
- Nominal pose (`model_info/default.yaml`): legs `[-0.24, 0, 0, 0.45, -0.21, 0]` per side,
  waist `[0,0,0]`, head `[0,0]`, arms `[0.196, 0, …]`.
- Sensors: 67 entries (IMU, joint position/velocity per joint) that back the published
  topics.

This is the vendor's own sim model, so it is the authoritative reference for any
sim-to-sim comparison — including the collision layout and torque table (its `ctrlrange`
derates the 120 Nm joints to 118 and sets wrist pitch/roll to 2.2, whereas the URDF says
120 and 4.8).

## 5b. The shoulder harness (our addition, not vendor content)

The vendor sim has no way to hold the robot up before a controller is running, and the robot
falls within ~2 s (pelvis `z` = 0.076 m at 6 s with no controller connected). Since the sim is a
prebuilt binary we cannot inject a force in its step loop the way `unitree_mujoco` does in C++
(`ElasticBand::Advance` → `xfrc_applied` on the base link), so the harness is expressed in XML:

- **two** `torso_link` sites, at (0, ±0.15, +0.20) in the torso frame, added to the variant's own
  copy of `x2.xml`;
- one passive **spatial tendon** per site, from a **mocap body** (the hook, drawn as an orange
  sphere) down to that site, with `stiffness=2000`, `damping=200`, `springlength="0 0.30"` — the
  two-value form makes it *one-sided*: no force while the band is shorter than 0.30 m, so a band
  can never push.

Two bands on the torso, not one on the pelvis: with a single attachment the waist and torso hang
limp around the band and the robot rolls over (the first version did exactly that). Spreading the
attachments laterally keeps the upper body square, and everything below the waist simply dangles.

Sizing (robot mass 41.966 kg → 411.7 N, so 205.9 N per band; `stretch = 205.9/2000 = 0.103 m`):

| hook z | settled pelvis | pose |
|---|---|---|
| 1.415 | 0.6747, constant over 20 s, roll 0.06 deg | soles just touching the floor, legs straight |
| **1.410** (default) | ~0.672 | vendor stand pose is 0.6706 |
| 1.375 | 0.6498 | knees bent about 24 mm |

At the default the band carries essentially the whole weight *while the soles rest on the floor*,
so the robot hangs in (almost) the vendor's own stand pose and a controller can take over without
fighting the band. All three heights were measured in the SDK's own simulator, headless through
Xvfb; the settled pelvis height is stable to 0.1 mm over 20 s in each case. The hook height is a
generation-time parameter (`--hook-z`) because this MuJoCo build does not respond to mouse drags
of a mocap body, so there is nothing to adjust at runtime.

It lives in a **separate robot configuration**, `configuration/robot/x2_suspended/`, with
its own `scene.xml` (copy of `x2.xml`, `default.yaml`, `simulator/default.yaml`, plus a
`meshes` symlink back to the vendor model). Nothing in `lx2501_3_t2d5` is modified, and the
variant is selectable from the sim's robot menu (or made sticky with
`bin/sim_robot_name_cache.txt`). It is generated by
`x2_docker/make_suspended_variant.sh`, so it can be regenerated after a fresh SDK download
with the same numbers.

### Nominal model alignment (integration remains a separate experiment)

The policy is trained against mjlab's model for this robot
(`~/projects/mjlab/src/mjlab/asset_zoo/robots/agibot_x2/{xmls/x2_ultra.xml,x2_constants.py}`), not
against the vendor simulator's. The variant aligns the nominal physical parameters below.
This is not a claim that the complete simulators, numerical integration, or actual hardware
are identical. For the first armature/friction A/B, retain the vendor's 1 ms timestep and
Euler integrator; changing those simultaneously would confound the result.

| | vendor model | training model | why it matters |
|---|---|---|---|
| pelvis inertial | absent, so MuJoCo derives it from the collision mesh: 5.0318 kg, 43.475 kg robot | the URDF's `<inertial>`: 3.52349 kg, 41.966 kg robot | 3.6 % of the total mass, all of it at the root |
| joint `armature` | 0.03 on all 31 joints | 0.0432602976 hips/knees; **0.01017752 waist yaw**; 0.01223745 waist pitch/roll; 0.004951238 ankles/shoulders/elbows/wrist yaw; 0.000809153 wrist pitch/roll; 0.000387372 head yaw; 0.000202256 head pitch | reflected inertia changes joint response; waist yaw is not a hip/knee motor-inertia assignment |
| joint `frictionloss` | 0.3 on all 31 joints | 0.30 legs/ankles; 0.15 waist; 0.12 shoulder pitch/roll; 0.08 shoulder yaw/elbow/wrist yaw; 0.04 wrist pitch/roll; 0.02 head yaw; 0.01 head pitch | the blanket value disproportionately resists the small joints; these are nominal training assumptions |
| contacts | `condim=3`, friction 1.0, priority 0 on everything; pelvis hull live | pelvis and head hulls off; 12 foot spheres per foot at `condim=3`, friction 0.6, priority 1; every other hull `condim=1`, i.e. touching but frictionless | the pelvis hull can touch nothing in training, and the head hull overlaps its neighbour in every frame of the reference |
| motor `ctrlrange` | 118 Nm legs and waist yaw, 2.2 Nm wrists | 120 Nm and 4.8 Nm, the joints' own `actuatorfrcrange` | the software PD clamps joint torque at the motor's `ctrlrange` |

`make_suspended_variant.sh` applies these to the variant's own `x2.xml` (the vendor robot stays
untouched) and refuses to finish if any edit matches an unexpected number of joints or geoms.
Check the result field by field:

```bash
cd ~/projects/mjlab
uv run python /home/agiuser/projects/x2_docker/analysis/tools/dump_model_facts.py --training > /tmp/train.txt
uv run python /home/agiuser/projects/x2_docker/analysis/tools/dump_model_facts.py \
    --xml <sim>/configuration/robot/x2_suspended/model_info/scene.xml  > /tmp/ours.txt

cd /home/agiuser/projects/x2_docker
# Inspect remaining physical-parameter differences; this is not a zero-diff guarantee.
python3 analysis/tools/dump_model_facts.py --compare /tmp/train.txt /tmp/ours.txt \
    --ignore-name 'band|hook|floor|world' --ignore-type sensor \
    --ignore-field counts.total_mass --ignore-field counts.nbody --ignore-field counts.ngeom \
    --ignore-field counts.nsensor --ignore-field counts.ntendon --ignore-field counts.nmocap \
    --ignore-field act.gain --ignore-field act.bias --ignore-field act.dyn \
    --ignore-field act.gainprm --ignore-field act.biasprm --ignore-field act.ctrlrange \
    --ignore-field act.ctrllimited --ignore-field act.forcerange

# and everything that is still different, for review (harness, sensors, actuator element type)
python3 analysis/tools/dump_model_facts.py --compare /tmp/train.txt /tmp/ours.txt --ignore-name 'band|hook|floor|world'
```

The robot-spec dump does not include task-level simulation-option overrides or domain
randomization. Consult the tracking task's `SimulationCfg` for integration settings. Small
inertial round-trip differences, extra harness bodies, sensors and actuator element types can
remain even when all 31 joint armatures and frictionloss values match exactly.

Training uses native position actuators with PD gains in the MuJoCo model, and its task
selects a 5 ms timestep with `integrator="implicitfast"`. The vendor simulator instead applies
software PD through torque motors. Keeping its 1 ms step avoids simultaneously changing that
feedback discretization. The controller's gains, gain multiplier, action scales, 50 Hz inference
and 500 Hz publication are not changed by the model generator. Matching XML integrator settings
alone would not make external software PD equivalent to a native position actuator, because the
integrator cannot infer the external controller's velocity-feedback derivative. Compare timestep
and integration choices separately after the armature/friction test.

**Per-trial runtime release and reset — `x2_docker/shim/`.** `libbandhook.so` is an
`LD_PRELOAD` wrapper built against the exact MuJoCo 3.3.7 headers. At startup it is a
bit-exact physics no-op: the XML tendons retain stiffness 2000 and damping 200 and hold
the robot exactly as authored. It polls `/tmp/x2_hook_ctrl` at ~20 Hz. The first complete
`release` command sets both harness tendons' stiffness and damping to zero, so the harness
has no physical effect. It does not move the hook or change the visuals. The release stays
in effect for the rest of the trial. The operator's GUI Reset button (an explicit
`mj_resetData` / `mj_resetDataKeyframe` call *outside* the physics step) restores the
original model-defined coefficients and starts a new held trial; a stale `release` left in
the control file from the previous trial is suppressed. Numerical auto-resets inside
`mj_step` (`mj_checkPos` / `mj_checkVel` / `mj_checkAcc` calling `mj_resetData` on NaN/Inf)
are distinguished by a thread-local in-physics guard and do NOT start a new trial.
Internal `mj_resetData` calls from `mj_loadXML` or `mj_makeData` (which use a different
`mjData`) are also ignored. Copies of released models propagate the source's originals via
the `mj_copyModel` wrapper so reset on a copy restores the correct values. After rebuilding
the shim, restart the simulator once to load the new `.so`.

## 5c. Porting our own policy into the controller

Our X2 tracking checkpoint has a different observation layout from the vendor example (164
values over 31 joints for the current No-State-Estimation policy, versus their 151 over 29),
so the controller in the SDK cannot run it unmodified. Rather than edit the vendor tree,
`x2_controller/x2_rl_deploy_controller` is a copy with these changes. The observation plan is
compiled from the policy's own ONNX metadata (`observation_names`, anchor and IMU provenance)
at load time — never hand-written. The State-Estimation variant of the same policy adds
`motion_anchor_pos_b` (3) and `base_lin_vel` (3) back, for 170.

**Observation layout** (from the ONNX metadata `observation_names`, assembled in
`rl_config.actor_obs_seq`; NSE terms marked — the SE policy also has the two dropped ones).
The anchor frame (pelvis or torso_link) is selected **automatically** from the ONNX metadata
(`anchor_body_name`, `body_names`), and so is the physical IMU behind `base_ang_vel` (per-term
sensor provenance: site `imu_0` on `pelvis`, or site `imu_1` on `torso_link`; an export with no
provenance is legacy and means the pelvis). Together they select the measured-anchor source:
`pelvis_imu` (pelvis anchor), `pelvis_imu_plus_waist_fk` (torso anchor + pelvis IMU), or
`torso_imu` (torso anchor read from `/aima/hal/imu/chest/state`, with the waist joints never
read). See README §7 for the selection table and the caveats.

| term | dim | source |
|---|---|---|
| `command_dof_pos` | 31 | ONNX `joint_pos` at `time_step` (reference from the embedded motion tables) |
| `command_dof_vel` | 31 | ONNX `joint_vel` |
| `motion_anchor_pos_b` (SE only) | 3 | reference anchor pose (ONNX `body_pos_w[anchor_index]`)
  in the robot's selected anchor frame |
| `motion_anchor_ori_b` | 6 | the two first *columns* of `R_anchor⁻¹ R_ref` (see below) |
| `base_lin_vel` (SE only) | 3 | odom position derivative, rotated into the pelvis frame, plus `ω × r_imu0` |
| `base_ang_vel` | 3 | pelvis gyro (`/aima/hal/imu/torso/state`) |
| `dof_pos` | 31 | `q − default_dof_pos` |
| `dof_vel` | 31 | `q̇` |
| `actions` | 31 | previous raw policy output |

Important: mjlab applies **no observation scaling** (every term scale is 1.0, and the actor's
observation normalizer is baked into the ONNX), so `obs_scales` are all 1.0. Copying the
vendor example's `ang_vel: 0.25` / `dof_vel: 0.05` would feed the normalizer inputs that are
4x-20x off.

**Code changes** (all in `x2_controller/x2_rl_deploy_controller`):

> Historical: these changes were made to the forked vendor simulator node
> (`motion_control_node.cc` + `predictor/`), which Stage S5 of the sim2sim
> unification deleted. They are kept as the record of how the layouts
> below were derived; the deployed controller (`HardwareRuntime` + adapters) implements the
> same contracts, and `analysis/tools/compare_obs_parity.py` verified the tracking observation
> term-for-term against that node before it was removed.

- `predictor/onnx/onnx_predictor.{h,cc}`: joint and body counts are read from the model's own
  output shapes instead of the hard-coded 151→29 / 131→25 branches, and the body tables are
  returned as full `body × k` matrices so the node can pick the anchor body (index 7 here,
  not 0).
- `motion_control_node.cc`, `RlDefault()`: observation terms are assembled from
  `actor_obs_seq`; the anchor terms, `base_lin_vel` and `base_ang_vel` are computed as above;
  per-joint `action_scale` (the config accepts a list as well as the vendor's scalar); targets
  are clamped to the joint limits from `robot_model.h`; the first 0.5 s of RL blends from the
  measured joint positions into the policy targets.
- `controlLoop()`: entering `RL_DEFAULT` captures the reference alignment, resets the motion
  phase, and does not start until odom plus the pelvis gyro are present.
- `main`: unchanged (`argc > 1` selects the config file, so our config is passed explicitly).

**Conventions discovered on the way** (each verified against the simulator or against mjlab):

- `/aima/hal/odom/state` (`nav_msgs/Odometry`) is the **pelvis** pose: replaying the recorded
  odom pose + HAL joint angles through the vendor MJCF reproduces the model's pelvis to
  0.00 mm.
- `/aima/hal/imu/torso/state` is the **pelvis** IMU (site `imu_0`) and its `angular_velocity`
  is already in the **body** frame (correlation 1.000 with the orientation derivative).
  `/aima/hal/imu/chest/state` is the **upper torso** IMU (site `imu_1`, rigidly attached to
  `torso_link`, site frame aligned with it): on real hardware its orientation follows the held
  upper body (a +99° waist rotation moves it by +0.015°, versus −100° for the pelvis topic) and
  matches `pelvis ⊗ Rz(wyaw)Ry(wpitch)Rx(wroll)` to a 2.40° median with no fitted offsets. In the
  **vendor simulator** this topic cannot carry the torso at all: the sim model declares IMU
  sensors only on site `imu_0`, so both published topics report the pelvis mount. The sim lane
  therefore **synthesizes** the chest signal from the pelvis IMU + waist encoders — shape/plumbing
  validation only, never an accuracy result. See `SIM_TORSO_IMU.md`. The controller selects the
  pelvis mount unless the export declares the torso one.
- The odom `twist` is **world** frame for the angular part, and both attenuated and lagging for
  the linear part (best-fit scale 0.47 against the position derivative), which is why
  `base_lin_vel` is differentiated from the position instead.
- The robot's torso pose is exact from the pelvis + waist joints: the X2 waist chain is
  pelvis → yaw(Z, 0.06706) → pitch(Y, 0.08801) → roll(X, 0) → `torso_link`, so the torso origin
  is always `(0, 0, 0.15507)` in the pelvis frame and only the orientation depends on the
  joints. Checked against mjlab: 0.001 mm and 0.000 deg. **Pelvis-anchor policies bypass this FK**
  and use the pelvis IMU orientation directly.
- `motion_anchor_ori_b` is `matrix_from_quat(ori)[..., :2].reshape(...)`, and the last axis of a
  (3,3) rotation matrix is the *column* index: the layout is `[m00, m01, m10, m11, m20, m21]`.
  Reading it as rows silently scrambles four of the six values (the G1 deployment stack uses
  the same ordering). The robot anchor orientation comes from the policy-selected anchor
  (pelvis IMU directly, or torso FK for torso-anchor policies).
- The motion is **not authored at the world origin**: frame 0 puts the torso at
  (0.58, 1.96, 0.80) with about -88° of yaw, and the clip translates up to ~2.7 m. Training's
  reset placed the robot at the reference pose; deploy therefore aligns the reference to the
  robot when RL starts (yaw rotation + anchor translation, `anchor.align_on_start`),
  deliberately keeping the motion's authored z (`align_z: false`).

**Also learned:** the stand pose cannot be held by joint PD alone for more than ~2 s (the
ankles are soft at the training gains), so `default_joints` in the generated config uses the
vendor's stiffer stand gains (hips 40/4, knees 80/8, ankles 40/4). Controller FSM transitions
are intentionally manual; none of the three workflow scripts publishes `/joy`.

## 6. The control path

1. The controller subscribes to `/aima/hal/joint/*/state` (1 kHz) and
   `/aima/hal/imu/{torso,chest}/state` (500 Hz).
2. Every `dt = 0.02 s` (50 Hz) it builds the observation, runs the ONNX policy, and maps
   actions to position targets:
   `target_pos = action * action_scale + default_dof_pos` (`action_scale: 0.25` scalar).
3. It publishes `JointCommandArray` on `/aima/hal/joint/{leg,waist,arm,head}/command`,
   each entry carrying `name, position, velocity, effort, stiffness, damping` — so **kp/kd
   are set by the controller at deploy time**, not baked into the model.
4. The sim applies those PD gains and drives its `motor` actuators within `ctrlrange`.

Because the sim emulates HAL/ethercat, the controller node is identical for the simulator
and the real robot; only the backend differs. That is the property that makes this
environment a deployment rehearsal rather than just a viewer.

(The SDK's original 29-DOF example policy — `obs[151]` layout, `kuailechongbai.onnx`, the
`motion_control_node.cc` example code — remains in the vendor tree under
`~/projects/x2_references/.../x2_rl_deploy_controller` and in the git history under the
`last-vendor-sim-controller` tag. It is not part of our build.)

## 7. Failure modes encountered, and their fixes

| symptom | cause | fix |
|---|---|---|
| build fails after 8 s, `E: Unable to locate package …`, `Certificate verification failed … No system certificates available` | ubuntu:22.04 has no CA bundle, so the https mirror could not be verified before `ca-certificates` existed | use **http** for the Ubuntu mirror in the base layer |
| `ros2: command not found`, `No module named rclpy` | `--no-install-recommends` dropped `ros2cli`/`rclpy` (Recommends of the ROS metas) | install the ROS layer with recommends, plus explicit `ros-humble-ros2cli`/`rclpy` |
| `ros2` missing only under `docker exec … bash -lc` | non-interactive shells do not source `~/.bashrc` | add `/etc/profile.d/ros2-humble.sh` |
| `libaimdk_msgs__rosidl_typesupport_cpp.so: cannot open shared object file` | the prebuilt copy is aarch64 | build `aimdk_msgs` in an x86-64 colcon workspace |
| `libpcl_common.so.1.12: cannot open shared object file` | PCL runtime not in the base image | install `libpcl-common1.12` |
| `Another instance of 'start_sim.sh' is already running` | the vendor script's `pgrep -f` guard matches launcher command lines | use the repository's `start_harness.sh`/`sim.sh`, which launches `aima-sim-app` directly |
| `./x2-dev.sh run '…'` → `No such file or directory` | `printf %q` escaping produced a string bash treated as a filename | pass the command as a single argument |
| `sudo: unable to resolve host x2-humble` | `--net=host` uses the host's `/etc/hosts` | `--add-host x2-humble:127.0.0.1` |

## 8. Verified state

```
image    x2-humble:latest, 2.92 GB, built from this Dockerfile
container dev@x2-humble, --net=host --ipc=host, /work = ~/projects
GPU      nvidia-smi inside the container: RTX 5080 Laptop (nvidia runtime present)
X11      MuJoCo window on DISPLAY=:1 (and headless via Xvfb :99)
build    colcon build --paths <aimdk_msgs> <x2_rl_deploy_controller> → 2 packages, 17.5 s
sim      aima-sim-app running, viewer window open
         without a band:  pelvis z = 0.076 m at t=6 s (collapsed)
         with the band:   pelvis z = 0.749 → 0.758 → 0.754 m over 34 s (hanging)
topics   /aima/hal/joint/{leg,waist,arm,head}/{state,command}, imu torso+chest, odom
rate     /aima/hal/joint/leg/state → 1000.07 Hz (std dev 0.07 ms)
command  /aima/hal/joint/leg/command → subscription count 1
band     equilibrium force 426.9 N ≈ body weight 426 N (checked in MuJoCo directly)
```

## 8b. Port verification

`analysis/tools/check_obs_vs_mjlab.py` builds the training environment, resets it, and reconstructs the
170-value actor vector exactly the way the controller does, then compares it block by block
with what mjlab computes for the same state:

```
  command                dim  62  max|diff| 0.000e+00
  motion_anchor_pos_b    dim   3  max|diff| 1.455e-11
  motion_anchor_ori_b    dim   6  max|diff| 1.788e-07
  base_lin_vel           dim   3  max|diff| 0.000e+00
  base_ang_vel           dim   3  max|diff| 0.000e+00
  joint_pos              dim  31  max|diff| 9.553e-03   <- mjlab's simulated encoder bias
  joint_vel              dim  31  max|diff| 0.000e+00
  actions                dim  31  max|diff| 0.000e+00
  anchor pose (deploy FK vs mjlab torso_link): 0.001 mm, 0.000 deg
```

The only residual is mjlab's simulated encoder bias (`joint_pos_rel` uses `joint_pos_biased`,
|bias| <= 0.0096 rad, inside the +/-0.01 rad randomization training applies); a real robot has
no such bias, so the deploy value is the correct one. `analysis/tools/npz_to_deploy_csv.py` exports the
reference in the G1 deploy CSV layout for stacks that need a file; the AimDK path does not
(the motion is embedded in the ONNX). It is also a cross-check: its frame-0 torso pose
(0.5844, 1.9556, 0.8004) matches the ONNX's embedded tables exactly.

**Simulator run** (measured before the §5b alignment edits): with the `qianghuo` checkpoint
the robot stays up (torso 0.72-0.82 m over 20 s) and follows the reference's translation, with
the anchor error growing to ~0.6 m during the clip's fastest move. That residual is a sim2sim
gap, not an observation bug: the vendor simulator's model differed from the training model at
the time (uniform `armature=0.03` versus per-joint reflected inertia, `frictionloss=0.3`,
different collision set, and the `ctrlrange` deratings listed in §5b — notably wrists at 2.2
N·m against the URDF's 4.8). §5b has since aligned those nominal parameters in the
`x2_suspended` variant; integration settings (1 ms Euler + software PD vs the training model's
5 ms `implicitfast` + native position actuators) deliberately remain vendor-default, so the
gap should be re-measured after the alignment rather than extrapolated from this run.

## 9. Known gaps and next steps

- **Elastic band**: `x2_suspended` is our own variant, not vendor content; the vendor's
  `lx2501_3_t2d5` stays intact. Regenerate with `make_suspended_variant.sh --force` after a
  fresh SDK download, and re-derive the anchor height if the model or mass changes.
- **Model fidelity**: the alignment table in §5b records which nominal parameters match the
  training model. The remaining sim2sim gap (§8b) is the next head-to-head measurement
  against mjlab's own simulator on the same motion.
- **Don't run this while training** 4096 envs on the same machine: the simulator holds a CPU
  core at 1 kHz and its window uses the GPU. Use `./sim.sh start --auto-stop N` for unattended
  runs, or start the sim only when you need it.
- **Engine version**: the simulator bundles MuJoCo 3.3.8 while this repo's environment has
  3.11.0; pin the same version if you want bit-faithful comparisons.
