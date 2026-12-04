# bandhook shim — harness release and reset-to-hang

`libbandhook.so` is an `LD_PRELOAD` shim around the vendor MuJoCo 3.3.7 library.
It gives the `x2_suspended` model a per-trial lifecycle: release the shoulder
harness for a policy run, then restore it with the simulator's own Reset button
for the next trial — without restarting the simulator.

## Physics contract

| state | behavior |
|---|---|
| `hold` (initial) | Pure vendor passthrough. The shim writes neither `mjModel` nor `mjData`; the XML tendon stiffness and damping remain unchanged. |
| `release` | Both harness tendons' stiffness and damping are set to zero. The release stays in effect for the rest of the trial. |
| `ball_release` | Clears the tennis ball's `ball_hold` world weld (`mjData.eq_active`). It is a **second, independent latch**: the band release does not touch the weld, and this command does not touch the band. A tennis overlay can therefore let the robot go and keep the ball hanging where it was placed until the operator drops it. A model without the weld ignores the command. |
| operator reset | The GUI Reset button (`mj_resetData` / `mj_resetDataKeyframe` on the *stepped* `mjData`) restores the original model-defined coefficients, closes the ball weld again and starts a new held trial. A stale release command left in the control file from the previous trial is suppressed. |

Release is a property of the simulator *trial*, not of one `mjModel` object. The vendor module
can reload or copy its model at runtime (`sim::mj::ModelManager::LoadModel`/`Reset`), so the
model passed to every `mj_step` is examined: if a model shows up with non-zero harness
tendons after the release, they are zeroed again before that same step runs, and the event is
logged. Release changes physics only. The hook and tendon graphics remain visible and are never
moved by the shim. A later `hold` command is ignored within a trial; use the simulator's Reset
button to start a new held trial.

### What counts as operator Reset

Only an explicit `mj_resetData` / `mj_resetDataKeyframe` call on the last stepped
model/data pair, *outside* the physics step, triggers a new trial. The shim uses a
thread-local in-physics guard (`g_in_physics`)
set before `real_step` / `real_forward` and cleared after; when this guard is set,
`mj_resetData` calls from inside `mj_step` (numerical auto-resets via `mj_checkPos` /
`mj_checkVel` / `mj_checkAcc` on NaN/Inf) are correctly ignored and do NOT restore
coefficients or start a new trial.  Internal `mj_resetData` calls from `mj_loadXML` or
`mj_makeData` use a freshly allocated `mjData` (different pointer) and are also ignored.
Model reloads (the GUI Reload button, `sim::mj::ModelManager::LoadModel`) do not start a
new trial; during an active trial the reloaded model's coefficients are zeroed again on
the next `mj_step`.  Copies of released models propagate the source's originals via the
`mj_copyModel` wrapper so reset on a copy restores the correct values.  `mj_deleteModel`
and `mj_deleteData` invalidate stale cache entries and active pointers.

## Files

- `bandhook.c` — shim source; real MuJoCo functions resolve through `dlsym(RTLD_NEXT)`.
- `include/mujoco/` — exact committed MuJoCo 3.3.7 headers. Do not use newer host headers.
- `build.sh` — host-side build and symbol/dependency verification.
- `selftest.c`, `selftest.sh` — headless regression test of the release contract.
- `libbandhook.so` — generated build artifact, ignored by Git.

## Build

From the host:

```bash
./shim/build.sh
```

The build atomically replaces the shared library; it does not truncate a running
simulator's loaded copy. The simulator launcher deliberately fails if the library is
absent; it never silently starts a harness that cannot be released.

## Self test

`./shim/selftest.sh` drives the vendor's own `libmujoco` and the real `x2_suspended` scene
through the shim. No GUI, display, simulator process or controller is involved, and it needs no
ROS. It uses a private temporary directory for control/state/debug files (via `X2_HOOK_CTRL` /
`X2_HOOK_STATE` / `X2_HOOK_DEBUG_FILE` env overrides) so it never touches a running simulator's
`/tmp/x2_hook_*` files. It asserts:

1. the harness carries load while holding
2. the release zeroes the tendons of the model actually being stepped within one 20 Hz poll
3. the band force then computes to exactly zero
4. the robot is no longer suspended
5. a model which appears (or is re-dirtied) after the release is zeroed again
6. `mj_resetData` restores the exact original model-defined coefficients (asymmetric left/right)
7. a stale pre-reset `release` command does NOT release the freshly reset trial
8. a fresh post-reset `release` command does release the new trial
9. an arbitrary `hold` command after release is ignored within a trial
10. repeated reset/release cycles work
11. NaN-triggered auto-reset within `mj_step` preserves release (does not restore coefficients)
12. explicit reset after auto-reset restores coefficients
13. copy of released model: reset restores propagated originals
14. twenty simultaneously live models: the cache grows beyond its initial capacity
15. deletion and reallocation: retired cache entries do not contaminate new models
16. scratch `mjData` allocation/reset preserves release
17. `mj_resetDataKeyframe` wrapper restores coefficients
18. copying over an existing model restores the source's unequal model-defined stiffness/damping

18. copying over an existing model restores the source's unequal model-defined stiffness/damping
19. the tennis ball weld is released by its own command and not by the band (run it against the
    overlay so the model carries `ball_hold`:
    `X2_SELFTEST_SCENE=/work/x2_docker/sim_model/x2tennis_suspended/robot/x2tennis_suspended/model_info/scene.xml ./shim/selftest.sh`).
    Skipped with a printed note on a scene that has no weld.

Use it after any shim or model change; it is the fastest way to tell a harness problem from a
policy problem.

## State and debugging

The shim writes `/tmp/x2_hook_state` at about 20 Hz. The first fields are stable; the rest
report what the physics actually sees, so a run can be audited without watching the GUI:

```text
time=... step=... mode=hold|release ready=0|1 stiffness=L,R damping=L,R pelvis_z=... \
model=<mjModel address> models=<n> len=L,R force=L,R pelvis=x,y,z rezeros=<n> ball=hold|release
```

- `ready=1` means both harness tendon ids and the pelvis body were resolved. A fresh
  `mode=hold ready=1` state is required before `start_harness.sh` returns.
- `mode` is the harness band; `ball` is the tennis ball weld, and it trails the line so that
  every reader which matches `mode=... ready=1` keeps working. A reader that mirrors the ball
  must follow the ball field, not `mode` (fall back to `mode` only for a shim that predates it).
- `stiffness`/`damping`/`len`/`force` describe the model being stepped right now; `force` is
  the spring+damper force the bands apply to the robot, and must read `0.00,0.00` after release.
- `models` counts the distinct models the shim has bound to (normally `1`); `rezeros` counts
  release re-asserts. A rising `models` means the simulator swapped models mid-run.

Set `X2_HOOK_DEBUG=1` before simulator launch to write command and id-resolution diagnostics
to `/tmp/x2_hook_debug.log`. Set `X2_HOOK_TRACE=/path/to.csv` to append a ~100 Hz time series
(time, step, mode, stiffness, length, force, pelvis xyz) for offline analysis.

## Control protocol

The shim polls `/tmp/x2_hook_ctrl` at about 20 Hz. Only complete newline-terminated lines
are processed; a trailing partial line is discarded. Host writers must write a temporary
file and atomically rename it over the control file.

Accepted commands:

```text
hold
release
```

`hold` is meaningful only before release and performs no physics writes. `release` is
idempotent within a trial. All other commands are ignored.

Two senders write `release\n`, both atomically (temporary file, then rename):

- `release_harness.sh` on the host — the manual sender, for a release without RL.
- the RL controller itself, inside the container — on the first RL command (once the reference is
  aligned), when `release_harness.enabled: true` in its primary config. This exists because the
  bands must not keep carrying the robot while a policy walks it. A second write is a no-op: the
  release is already latched in the current trial.

## Workflow: Ctrl+C → Reset → relaunch

The intended workflow for repeated policy trials without restarting the simulator:

1. **Start the simulator** — `./start_harness.sh` (host). The harness holds the robot.
2. **Launch the controller** — `./start_controller.sh --config x2_sim_harness.yaml \
   --tracking-policy NAME` (container).  The configuration file carries the launch mode.
   The controller writes `release` on the first RL command.
3. **Stop the controller** — Ctrl+C. The simulator keeps running; the harness stays released.
4. **Reset the simulator** — click the Reset button in the vendor simulator GUI.
   This restores the original model-defined coefficients and starts a new held trial.
   A stale `release` left in the control file from the previous trial is suppressed.
5. **Relaunch the controller** — `./start_controller.sh --config x2_sim_harness.yaml \
   --tracking-policy NAME` (or a different
   policy). Auto-release works again.

One-time note: after rebuilding the shim, the running simulator must be restarted once
(`./sim.sh stop && ./start_harness.sh`) to load the new `libbandhook.so`.

## Ball state channel (`X2_BALL_SNAPSHOT`)

The tennis ball's measurement publisher must not run a model of its own: one robot, one racket,
one ball.  When `X2_BALL_SNAPSHOT` names a file, the shim maps it and writes one 232-byte
`X2BallState` packet (`shim/include/x2_ball_state.h`) at *every* `mj_step`, with a seqlock so a
reader needs no lock: `sequence` is odd while the payload is copied.

The packet carries the ball centre and the `pelvis`, `head_pitch_link` and `tennis_racket` poses
in the simulator's world frame, the step counter, the simulation time and `CLOCK_REALTIME` at the
write.  `valid` reports which of those bodies the stepped model actually has, so a vendor robot
yields a packet with no ball and the publisher stays silent.

Cost: one 232-byte copy per step, no syscall and no allocation.  `sim.sh` exports
`X2_BALL_SNAPSHOT=/tmp/x2_ball_state.bin`; `tools/tennis_shadow/tennis_shadow_node.py` reads it
and adds the delay, noise and dropout of the real estimator.  Because both sides read the same
simulation, a hold latch can no longer be open in one copy and closed in the other - the failure
that let the published ball sit on the racket while the simulated ball was on the floor.
