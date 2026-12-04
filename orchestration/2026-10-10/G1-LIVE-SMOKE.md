# G1 live smoke test in the vendor simulator

Parent-run 2026-10-10 (+08), on operator authorisation ("run the sim"). This closes the live half of
gate G1 and produces the first live evidence for the whole refactor.

## Environment and method

The vendor simulator runs in the `x2-humble` container **on this laptop**, headless under Xvfb, with
the bandhook harness shim, robot `x2_suspended`. PC2 was not used and is not needed. The harness held
the robot at `pelvis_z = 0.675` with `force = 217.8 N` before each run.

The controller under test is **the gate branch build** (`/tmp/g3c-install/...` in the container, built
from the branch at `d27fad8`). The control is **the primary repo build**
(`/home/dev/ws/install/...`), which `build_controller.sh` produces from `fxy/test/diffusion-controller`
and which is therefore pre-refactor.

Keys were driven through a FIFO with a holder writer that never closes, per the established procedure;
closing it would have latched `terminal_lost` and invalidated the run. `x2_record_run` captured the
HAL command and state topics. Each run is bounded and self-cleaning; the driver script is
`logs/diagnostics/live-tools/run-inside.sh` (in the git-ignored `logs/` tree).

## Run 1 — branch, full engagement including tracking

```
[JOINT_DEFAULT] requested        -> trajectory complete (3.00 s)
[RL] standing policy engaged     -> 0.5 s blend
[sim] harness released           -> wrote 'release' to /tmp/x2_hook_ctrl
[RL] policy switch standing -> tracking: 0.10 s blend
[safety] LATCH: tilt_exceeded (pelvis tilt 84.7 deg, limit 60.0)
mode=LATCHED_DAMPING latched=tilt_exceeded
```

The whole path ran. The robot then fell, and the controller's own tilt watchdog latched correctly.
A fall on its own proves nothing about this refactor, so it was controlled.

## Run 2 — control, pre-refactor controller, identical procedure

```
[JOINT_DEFAULT] requested        -> trajectory complete (3.00 s)
[RL] standing policy engaged     -> 0.5 s blend
[sim] harness released           -> wrote 'release' to /tmp/x2_hook_ctrl
[RL] policy switch standing -> tracking: 0.10 s blend
[safety] LATCH: tilt_exceeded (pelvis tilt 86.0 deg, limit 60.0)
```

**The two controller logs are identical apart from timestamps**, except the final pair of lines where
run-to-run variation appears in the fall itself: tilt 85.5 versus 86.0 degrees, and 500 versus 516 ms
sustained. The phase offsets match exactly — hold, then +11 s to standing, harness released in the same
second as standing, then +11 s to the tracking switch, then the latch. Minimum `pelvis_z` after release
was **0.062 in both runs**.

**Conclusion: the fall is a property of that policy and this harness configuration, not of the
refactor.** `vendor-nodr-001` is a PPO tracking policy and the harness config carries placeholder
tracking gains; this run does not diagnose the fall further, and does not need to.

## Run 3 — branch, standing only, no tracking engagement

```
[JOINT_DEFAULT] requested   1
standing policy engaged     1
harness released            1
standing -> tracking        0     (skipped by design)
[safety] LATCH              0
tilt_exceeded               0
```

The controller ran **unlatched**. After the release the harness force was **0.00 N** on every sample
while `pelvis_z` held between **0.649 and 0.673** over 833 samples, so the robot genuinely supported
itself with the harness off.

`x2_record_run` captured **31 commanded joints** — arm 14, head 2, leg 12, waist 3 — each with
position, velocity, effort, stiffness and damping, over about 55 seconds. That is the full robot-model
joint set, composed and published every cycle.

## What gate G1's criterion therefore has

G1's row requires "one live headless engagement runs unlatched and publishes the full joint set,
recorded with `x2_record_run` for integration only, never for identity".

- **Unlatched: met**, by run 3, for the `JOINT_DEFAULT` hold and the standing lane.
- **Full joint set published: met**, 31 joints across all four groups, recorded.
- **Recorded with `x2_record_run`: met.** No identity claim is made from a live run, as decision 22
  requires; the canonical-trace identity claim remains the offline scripted comparison.
- **The PPO tracking lane** was engaged live in runs 1 and 2 and behaved **identically to the
  pre-refactor controller**, which is equivalence evidence rather than an unlatched run, because that
  policy falls in this configuration with either controller.

## What this does NOT establish

- **It is not gate G2b's rehearsal.** The manager is still not integrated into `HardwareRuntime`, so no
  ownership transfer went through the manager in any of these runs. G2b's criterion remains unmet.
- The D5 lane was **not** exercised: this configuration does not declare `sim.diffusion`, so `a`+7 and
  `a`+8 are ignored here, and the G3a startup preload does not activate.
- No claim is made about the cause of the fall beyond the control comparison above.
- No hardware, no PC2, no GPU path.

## Cleanup

Simulator stopped. Verified afterwards, inside the container, that no `aima-sim-app`, no
`x2_rl_deploy_controller`, no `x2_record_run` and no holder process remained, and that the FIFO was
removed. Raw evidence: `logs/diagnostics/live-branch/`, `live-control-primary/`,
`live-standing-only/` (git-ignored), each with the controller log, the 20 Hz shim watch and the
recorded CSVs.
