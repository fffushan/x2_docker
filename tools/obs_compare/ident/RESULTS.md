# Joint armature identification: simulation validation

Goal: decide whether the X2 arm joint armature can be measured, and with what accuracy, before
spending robot time. Two models give different values and we do not know which matches the robot.

| model | armature | frictionloss |
|---|---|---|
| vendor overlay MJCF | 0.0300 | 0.300 |
| mjlab | 0.00495 (elbow) / 0.00081 (wrist roll) | 0.080 / 0.040 |

## What failed, and why

1. **Position-step ring at the deployed gains.** Overdamped: wrist roll zeta 1.21 (overlay) and 3.2
   (mjlab), overlay elbow overshoot 2.2 mrad against a 6 mrad friction deadband. No ring, nothing to
   fit. Reducing `kd` for excitation produced rings, but then:
2. **Closed-form ring fit.** `I = kp/(omega^2 + sigma^2)` returned overlay elbow 0.135 (truth 0.0818)
   and mjlab elbow 0.151 (truth 0.0567) — the order of the two models was inverted. Cause: Coulomb
   friction kills the ring in about one half cycle, so the response is not a decaying exponential and
   the residual is flat in `omega_d`. With `frictionloss` forced to 0 the same fit returned 0.0557,
   i.e. the friction, not the data, was the bias.
3. **Output-error fit against a replayed model.** Recovers the truth by construction because the model
   generates the data, so it validates the optimizer and not the procedure. On hardware its accuracy
   is bounded by model error (item 2 measured that at 60-170 %). Kept only as a cross-check.
4. **Base held rigidly.** Base mass inflation does not resist gravity (base free-falls 0.79 m in
   0.4 s). An `MjSpec` weld without `relpose` pins the pelvis to the world origin (12.5 mm base
   error, elbow travelling 0.116 rad for a 0.05 rad step). The runners therefore lock the base
   kinematically after every step.

## What works: torque pulse

With `kp = kd = 0` the joint responds to pure torque, so nothing depends on its ability to track a
small position command. Two torque levels `T`, `2T`, each in both directions:

    D  = slope(+T)  - slope(-T)  = (2T - 2f)/I
    D2 = slope(+2T) - slope(-2T) = (4T - 2f)/I
    I = 2T/(D2 - D),   f = T - I*D/2

The kinematic part is **measured, not assumed**: the identical protocol is re-run with that joint's
`dof_armature` set to 0, and the difference is the armature. Every systematic effect (base lock, held
neighbours, gravity, discretisation) is common to both runs and cancels.

`torque_pulse.py --side overlay|mjlab`, 5 reps x 3 poses, 100 ms pulse, `tau = max(5*friction, 60*A)`.

| side | joint | I_meas | I_kin | armature | truth | err % | pose spread % |
|---|---|---|---|---|---|---|---|
| overlay | elbow | 0.06112 | 0.03188 | 0.02968 | 0.03000 | -1.1 | 5.1 |
| overlay | wrist roll | 0.03316 | 0.00275 | 0.03041 | 0.03000 | +1.4 | 0.0 |
| mjlab | elbow | 0.03675 | 0.03229 | 0.00445 | 0.00495 | -10.0 | 116.8 |
| mjlab | wrist roll | 0.00397 | 0.00327 | 0.00070 | 0.00081 | -13.3 | 0.0 |

Armature: PASS on both models. The precision depends on the ratio armature/total inertia — 43 % of
the loaded joint on the overlay gives 1 %, 9 % on the mjlab wrist gives 13 % — which is the regime
that matters: the two candidate answers differ by 6x.

Friction: FAIL. `tau_f` reads +37.6 / +6.9 / +35.1 / -102 % against the truth. The formula amplifies
small inertia errors, and on the mjlab wrist the pulse torque (0.2 N.m) is barely above its own
friction (0.04). Friction must come from a breakaway ramp (raise tau slowly until the joint moves),
not from this pulse.

## Consequence for the robot

Use the torque pulse for armature, and a slow torque ramp for friction. No optimizer, no
model-in-the-loop fit, and the analysis is arithmetic on a recorded CSV.
