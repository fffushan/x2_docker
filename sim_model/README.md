# X2 tennis MuJoCo overlay

This directory adds the tennis racket and the tennis ball to the vendor X2
simulator (`x2_references/.../x2_rl_deploy_mujoco`) without changing the vendor
tree.

The simulator reads:

- `$SIM_ROBOT_PATH/model_info/scene.xml`
- `$SIM_ROBOT_PATH/model_info/default.yaml`

Point `SIM_ROBOT_PATH` at the overlay root and the same simulator loads the
tennis scene.

```
x2tennis/robot/x2tennis/
  meshes        -> vendor configuration/robot/lx2501_3_t2d5/meshes
  tennis_meshes -> mjlab src/mjlab/asset_zoo/robots/agibot_x2/tennis_meshes
  model_info/
    scene.xml    (vendor copy, unchanged)
    x2.xml       (vendor copy plus the tennis edits)
    default.yaml (vendor copy with the bat-carry reset pose)
  simulator/
    default.yaml (vendor copy, unchanged)
```

Both links are relative. They resolve on the host and in the `x2-humble`
container because `$HOME/projects` is mounted at `/work` in both places.

## Rebuild

The build reads the vendor `x2.xml` and injects the tennis bodies. The numbers
come from `mjlab/.../tennis_constants.py`, not from copies.

```bash
# Both overlays (base + suspended).  This is what the harness loads.
/home/agiuser/projects/mjlab/.venv/bin/python \
  /home/agiuser/projects/x2_docker/sim_model/build_overlay.py

# One of them, when iterating:
... build_overlay.py --variant suspended
... build_overlay.py --variant base
```

Editing a constant here has no effect until this runs: the simulator loads the generated
`model_info/x2.xml`, which has the ball pose baked in.  `verify_overlay.py` compares that bake with
the constants, so a stale build fails instead of silently running the previous numbers.

The script re-creates the links, copies the unchanged vendor files, writes the
two edited files, compiles the result, and asserts the tennis contract.

## Host checks

```bash
# MuJoCo 3.3.7, the version in the vendor simulator
cd /home/agiuser/projects/x2_docker/sim_model/x2tennis/robot/x2tennis
python3 -c 'import mujoco; m=mujoco.MjModel.from_xml_path("model_info/scene.xml"); print(m.nq, m.nv, m.nu, m.opt.timestep)'
# 45 43 31 0.001

# Full contract and a 2 s drop test
/home/agiuser/projects/mjlab/.venv/bin/python \
  /home/agiuser/projects/x2_docker/sim_model/verify_overlay.py
```

`verify_overlay.py` pins the unactuated robot at the reset pose, because the
vendor XML has torque motors and no position servo. It applies gravity to the
ball only, so the bed stays static. It is a contact test, not a controller test.

## Run the vendor simulator with the overlay

`bin/start_sim.sh` overwrites `SIM_ROBOT_PATH` from its cache. Start
`aima-sim-app` directly instead. Use a working directory outside the vendor
tree, because the vendor config writes `./log` there.

```bash
docker exec x2-humble bash -lc '
  source /opt/ros/humble/setup.bash
  source $HOME/ws/install/setup.bash
  export ROS_DOMAIN_ID=83
  export DISPLAY=:99
  SIM=/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco
  export LD_LIBRARY_PATH=$SIM/bin:$SIM/lib
  export SIM_ROBOT_PATH=/work/x2_docker/sim_model/x2tennis/robot/x2tennis
  export SIM_RESOURCE_MODEL_PATH=$SIM/resource/model
  mkdir -p /tmp/x2_overlay_run/cfg/tmp
  cd /tmp/x2_overlay_run
  exec $SIM/bin/aima-sim-app --cfg_file_path=$SIM_ROBOT_PATH/simulator/default.yaml
'
```

The simulator writes `simulator/default.yaml.dump` next to the overlay config.
`sim_model/.gitignore` ignores `*.dump`, so a run cannot dirty the tree; remove the
file manually if the directory must be clean.

The simulator may start running. Click **Pause** in the GUI as soon as the
scene appears to hold the initial state. The initial frame shows the robot in
the bat-carry pose and the ball at `BALL_SPAWN_INIT_POS`.

## Tennis edits

- The right wrist body loses the vendor hand mesh and its 0.303847 kg inertia.
  It gets the white connector mesh and the training robot's 0.08 kg inertia.
- `racket_clamp` and `tennis_racket` become fixed children of
  `right_wrist_roll_link`. The `string_bed` geom is the calibrated 32-gon
  contact plate. The `face_center` site is on the racket.
- How the ball is placed is `BALL_MOUNT`:
  - `harness` (current) -- held at the fixed world point `BALL_WORLD_POS` by a weld to the world,
    released by `bandhook.c` on the ball's own `ball_release` command, which the root README's
    `sim.ball_release` block decides.  The racket carries no load from the ball while it waits.
    The point is one point of a *settled* pose: `carry_probe.py` settles every joint against the
    carry target in the controller config with the export's own stiffness and damping, then puts
    the ball `BALL_HELD_GAP_M` above the bed along the bed normal.  The gap is currently **5 mm**,
    so the ball starts resting on the racket instead of being dropped onto it.  Re-run the probe
    after any carry-pose edit; the probe reproduces the 2026-10-27 live rehearsal's settled plate
    height to 2 mm at the training carry pose.
    `verify_overlay.py` prints the plate-frame offset at the *training* carry pose, which the
    rehearsal does not hold, so that line is a cross-check and not the baked gap.
  - `free` -- the same world point with **no constraint**, so the ball falls from the first step.
  - `plate` -- welded to `tennis_racket` at `FACE_SITE_POS + (radius + BALL_HELD_GAP_M) * normal`,
    so it rides the plate and `bandhook.c` releases it with the band.  A world point is only
    correct for the kinematic carry pose; this stack holds through a PD sag, so a racket-relative
    offset is the only one invariant to it.
  - `world` -- welded to the world at the training spawn `BALL_SPAWN_INIT_POS`.
- **The ball height is a launch option, not an edit.**  `build_overlay.py` derives the ball from a
  settled plate pose, the bed normal and `BALL_HELD_GAP_M`, and writes all of it into a comment above
  the ball body.  `ball_gap_launch.py --gap-mm N` re-bakes a private copy of the overlay for that gap
  (positive drops the ball onto the bed, 0 rests it, negative starts it inside), and
  `start_harness.sh --tennis --ball-gap-mm N` does that and points the simulator at the copy.
  Measured: the copy lands within 0.0003 mm of the requested gap, and the committed model is never
  edited by a launch.
- **KNOWN DEFECT: a bake does not reproduce the tracked model.**  The tracked
  `x2tennis_suspended/.../x2.xml` holds the ball at z `1.48669` m, while the current generator derives
  `1.19149` m.  `verify_overlay.py` fails on the tracked model for this reason (ACTUAL `1.48669`
  against DESIRED `1.19149`).  The tracked model has not been regenerated, because regenerating it
  changes the rehearsal ball height and that needs an operator decision.  Two consequences, then
  the gap's three recorded states:
  - do not treat a re-bake as a faithful regeneration of the committed model;
  - a bake with `MJLAB_TENNIS_BED_TILT` set changes two things at once (the racket mount and the ball
    spawn), so a tilted bake cannot be compared against the committed model.  Apply a tilt as a
    one-line edit of the racket body `pos`/`quat` in the tracked `x2.xml` instead, with the face
    centre held and the ball spawn untouched, and do not commit that edit.  `tc.racket_mount()`
    reproduces the edit at any time.
  - The gap is recorded in three states.  The `harness` paragraph above states **5 mm**,
    `BALL_HELD_GAP_M` is **0.0**, and the tracked model is neither: its ball centre sits 312 mm from
    the settled face centre along the settled bed normal (`-0.276 -0.053 0.960`, 16.33 deg), i.e. a
    **279 mm surface gap**, and 97 mm off the face centre laterally.  The lateral offset means the
    tracked point came from an older settled pose, so it cannot be restated as a `BALL_HELD_GAP_M`
    value without that pose.  The bake's own commit message calls it "0.40 m above the bed"
    (a3f4922); that figure is not reproducible from the settled pose, and it needs a pose label and
    a statement of centre distance against surface gap before anyone quotes it.  Resolution of this
    comparison is about 2 mm, because 1 mm of settled z is 1.04 mm along the normal.
  - One change should settle all of it: define `BALL_HELD_GAP_M` as the surface gap along the bed
    normal at the settled carry pose, which is what `carry_probe.py` computes; record the tracked
    model's current value as +0.279 m and call it a drop, not a held gap; delete the 5 mm sentence,
    which describes an intent the tracked model contradicts; and decide whether to regenerate the
    tracked model at 0.0.
- The `plate` mount also gives the ball the racket's quaternion, because the weld constrains
  rotation too; with an identity quat the first steps spin it and throw its centre by 0.3 m.
- With no weld the shim leaves its equality index at -1 and only the band release applies.
  `start_harness.sh` then starts the publisher with `--ignore-hook`, so its ball falls as well.
- The pelvis starts at `BAT_CARRY_BASE_HEIGHT` and `nominal_configuration` is
  `BAT_CARRY_POSE`, so the training spawn is above the string bed.
- The timestep stays at `0.001` s. The bed contact was fitted at that step.

## Reset behaviour

The simulator's `ModelManager::LoadModel` writes only the joints named in
`active_joint_name`. It looks each joint up with `mj_name2id` and writes
`qpos[jnt_qposadr]`. The ball's `ball_free` joint is not in that list, so its
seven qpos entries stay at the model's `qpos0` -- the ball body's `pos`, which is
`BALL_WORLD_POS` for the current `harness` mount and `BALL_SPAWN_INIT_POS` only
for the `world` mount. The simulator log confirms the pass:

```
========== Setting initial qpos from nominal_configuration ==========
========== Initial qpos setting complete ==========
```

A live initial frame shows the ball at the spawn, not at the world origin.

While the harness holds, the ball is welded to the world at `BALL_WORLD_POS`, so
the arm can move under it and the ball stays where it was placed. `bandhook.c`
clears the weld on the `ball_release` command, which is a separate latch from the
band release: `a+t` lets the robot go and leaves the ball hanging.

The `plate` mount is the racket-relative alternative. For that mount only,
`verify_overlay.py` moves three arm joints by up to 0.35 rad with the weld active
and requires the plate-frame offset to stay within 2 mm (measured: 0.3 mm peak,
0.000 mm at rest).
