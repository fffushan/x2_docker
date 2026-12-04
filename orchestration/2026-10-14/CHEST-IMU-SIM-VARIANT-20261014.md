# Torso (chest) IMU in the simulator: model patch, implemented and verified

Date 2026-10-14 11:42 (+08). This record implements option A of `SIM_TORSO_IMU.md`, which that
document deferred. Sections 2, 4 (option A), 5 and 8.1 of that document are affected; the rest
stands as the measurement history.

## 1. What was done

The vendor model (`configuration/robot/lx2501_3_t2d5/model_info/x2.xml`) defines every IMU sensor
on the pelvis site `imu_0`. The site `imu_1` **already exists** on `torso_link` at
`pos="-0.0248787 0.00198528 0.105938"`, frame-aligned with its parent, and the vendor's own
`model_info/default.yaml` already declares five `body-*-imu_1` sensor names for it. The simulator
app therefore asked the model for sensors that did not exist and fell back.

`make_chest_imu_variant.sh` copies a robot configuration and adds those five sensors on the
existing site, mirroring the pelvis group's specification exactly. The vendor directory is not
modified.

```xml
<framequat name="body-orientation-imu_1" objtype="site" objname="imu_1" noise="0"/>
<gyro name="body-angular-velocity-imu_1" site="imu_1" noise="0.001"/>
<framepos name="body-linear-pos-imu_1" objtype="site" objname="imu_1"/>
<velocimeter name="body-linear-vel-imu_1" site="imu_1"/>
<accelerometer name="body-linear-acceleration-imu_1" site="imu_1" noise="0.001"/>
```

The vendor's commented-out block is **not** used: it names its sensors `imu1-gyro`, `imu1-acc`,
`imu1-quat`, and the publisher asks for `body-*-imu_1` (`SIM_TORSO_IMU.md` §2.4).

**Trap, learned the hard way.** The variant must be derived from the robot the lane actually runs.
`x2_suspended` carries the harness hook. A first variant derived from the vendor default
`lx2501_3_t2d5` collapsed (hook state `pelvis_z=-1.000`, `stiffness=0.0,0.0`, `ready=0`) and never
became ready in 120 s. `SIM_TORSO_IMU.md` §2.6 warns about exactly this. The working variant is
`x2_suspended_chest_imu`.

## 2. Evidence

Run: simulator started with `./sim.sh start --robot x2_suspended_chest_imu`, hook state
`mode=hold ready=1 stiffness=2000.0,2000.0 damping=200.0,200.0 pelvis_z=0.674`, then 25 s recorded
with best-effort QoS. Bag `logs/sim_capture/20261014T034129Z_chest-imu`. Verifier
`verify_chest_imu_variant.py`; output in the work directory beside this record.

| check | `/aima/hal/imu/torso/state` (mount) | `/aima/hal/imu/chest/state` (chest) |
|---|---|---|
| `\|a\|` mean | 9.8106 m/s² | **9.8106 m/s²** (was 1.0000) |
| messages where `a == w` | 0 of 9460 | **0 of 9456** (was 9456 of 9456) |
| rate | 497.7 Hz | 497.6 Hz |
| mean(`a` − gravity rotated into the body frame) | ≤ 0.0011 m/s² | ≤ 0.0011 m/s² |

The chest sensor follows the waist joints. 19 007 samples at 1.00 ms:

| axis | chest − torso gyro sd | waist joint rate sd | correlation | ratio |
|---|---|---|---|---|
| x (waist roll) | 0.00052 rad/s | 0.00051 rad/s | +0.993 | +1.024 |
| y (waist pitch) | **0.07124 rad/s** | **0.07126 rad/s** | **+1.000** | **+1.000** |
| z (waist yaw) | 0.00009 rad/s | 0.00007 rad/s | +0.916 | +1.218 |

The pitch axis is decisive: the difference of the two gyros equals the waist pitch joint rate with
correlation and ratio 1.000, so the chest sensor carries the torso angular velocity **including the
waist terms**. `SIM_TORSO_IMU.md` §5.2 derived those terms by hand and showed they cannot be
obtained by rotating the pelvis gyro alone; MuJoCo now supplies them.

The pose form of the same check is **vacuous here** and is reported as such: the waist pose in the
harness is 0.01 / 0.16 / 0.04 deg, so it compares near-constants. The rate form carries the weight.

## 3. What this changes

1. The root-state estimator can be given `--lever-attitude-topic /aima/hal/imu/chest/state` in the
   simulator and receive a real torso attitude. The simulated sensor suite for the estimator test
   bed therefore needs only a UWB source, not a synthetic chest IMU.
2. The D5 controller's torso-IMU source path becomes exercisable in the simulator.
3. Option B of `SIM_TORSO_IMU.md` (a node that synthesizes the torso IMU from the pelvis IMU and the
   waist encoders) is no longer needed for the chest IMU.
4. Option A is no longer untested. It also answers `SIM_TORSO_IMU.md` §8.2: the app's lookup is
   YAML-driven and succeeds as soon as the model defines the declared names, which confirms the
   failed-lookup-plus-fallback hypothesis for the old behaviour.

## 4. Limits

- The sensor noise term (0.001) is the vendor's own, unchanged. This is not a claim that the
  simulated chest IMU reproduces the real one; on hardware the chest topic disagreed with FK by
  2.40 deg median (`SIM_TORSO_IMU.md` §9).
- Verified in the harness variant only, in hold mode, with the robot oscillating in its hook. The
  waist yaw and roll joints barely move there, which is why their ratios are noisier than pitch.
- No policy, controller or estimator was run in this verification, and no hardware was touched.
- `frame_id` is empty on both IMU topics. This is pre-existing vendor behaviour, recorded, not fixed.
- The lane's default robot was left as `x2_suspended`; the new variant is opt-in with `--robot
  x2_suspended_chest_imu`. Nothing about the lane changes unless it is asked for.
- The joint topics use vendor types (`aimdk_msgs/msg/JointStateArray`). The verifier registers the 18
  definitions from the prebuilt share directory.

## 5. Reproduce

```bash
cd ~/projects/x2_docker
X2_SOURCE_ROBOT=x2_suspended X2_VARIANT=x2_suspended_chest_imu ./make_chest_imu_variant.sh --force
./sim.sh stop
./sim.sh start --robot x2_suspended_chest_imu        # wait for ready=1 in /tmp/x2_hook_state
# record /aima/hal/imu/{torso,chest}/state and /aima/hal/joint/waist/state, then:
uv run --with rosbags --with numpy python3 verify_chest_imu_variant.py <bag dir>
```

Restore the lane's default robot when finished: the variant name lives in
`<sim bundle>/bin/sim_robot_name_cache.txt`.
