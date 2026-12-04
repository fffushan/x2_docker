# G2b handover — runner ownership refactor, verification state

Author: parent verification session. Date: 2026-10-10 (+08). Scope: simulation only.

**Status: G2b is NOT closed. Verification found a live regression, and a design
correction is pending.**

## 1. Goal

Adapt the D5 controller into the shared C++ X2 controller for simulation, and refactor
the control plane into communication / tagged input adaptors / policy runners / a 50 Hz
ownership manager. Gate **G2b** adopts the manager as the ownership authority for all six
lanes and all ten direct ownership sites.

## 2. Where the code is

| Item | Path |
|---|---|
| Writer tree (G2b, uncommitted) | `worktrees/x2_docker/runner-seam-20261009T160517+0800` |
| Writer branch / tip | `fxy/runner-seam-20261009T160517+0800` / `1b82e6a` |
| Writer tree changes | 17 modified files, uncommitted |
| Instrumented scratch tree | `worktrees/x2_docker/g2b-diag-20261010T144103+0800` |
| Instrumented branch | `diag/g2b-instrumented` (= G2b patch + `[DIAG]` block) |
| Instrumented build (container) | `/tmp/diag-install` |
| DIAG output (container) | `/tmp/x2_g2b_diag.log` |
| Primary repo | `/home/agiuser/projects/x2_docker`, `fxy/test/diffusion-controller` @ `1a13ed7` |
| Primary repo change | `start_controller.sh` modified, uncommitted |

The DIAG block is diagnostic only and must not enter an acceptance record.

## 3. Validation evidence — what passed

- Offline: build clean; 8 test suites pass; canonical command stream byte-identical
  (`6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9`); no new ctest
  failures; direct ownership assignments = 0; G5 watchdog sites = 4.
- Live, vendor tracking lane, instrumented: observation width 164 and correct; three
  ownership intervals committed ("successor candidate passed the full output path");
  reference advanced; `action_age` = 19 ms. The fall in that lane is `tilt_exceeded` with
  fresh actions, and the pre-refactor baseline falls the same way. Conclusion: that fall is
  the policy and motion, not the refactor.
- Live, `a`+`6` in the vendor lane: recovery handover to standing at the motion end
  succeeded; no fall.

## 4. Validation evidence — what failed

### 4.1 VAE lane runs at 25 Hz, not 50 Hz (blocking defect)

Operator run: diffusion config, `policy tennis-d5-cpu`, keys `2` / `a`+`3` / `a`+`6`.

```text
 2.02s  owner=joint_default gen=2
 4.84s  owner=standing gen=3   xfer=1  [interval] joint_default -> standing
10.38s  owner=vae      gen=4   xfer=1  [interval] standing -> vae
10.40s  acc = 1,0,1,0,1,0,...   98 new actions in 196 ticks = 25.0/s
14.30s  owner=<empty> latch=1 pub_joints=none refusal=tilt_exceeded
        [DIAG fault] runner=vae cleanup=1 reason=tilt_exceeded
```

- Observation: correct and forwarded every tick (`obs_width=79` = `17 + 2 x 31`).
- Action: produced on every second tick only.
- Publication: a 31-joint command existed on every tick; `age_ms` = 0,19,0,19; never stale.
- Handovers: all committed. `succ_rej=0`, `own_rej=0`, `commit_fail=0`.
- Fall: 3.9 s after the handover. Fault reason is the tilt latch, not a lane fault.

### 4.2 Root cause of 25 Hz

`VaeRunner::Produce` consumes a completion with `submit_next = false` and returns early.
The replacement request is therefore built on the **next** tick, and its result arrives on
the tick after that. One candidate per two ticks.

The early return is forced by the acknowledgement coupling: the next request needs the
advanced reference, and the reference only advances in `VaeRunner::Acknowledge`
(`motion_->AcceptStep()`), which the manager calls **after** `Produce` in the same tick.

The rejection counters are zero, so the odd ticks are `kNoCandidate`, not rejected
candidates. That confirms the trace.

### 4.3 Standing settle transient (open, unexplained)

Standing steady phase: max difference 0.1530 rad against a noise floor of 0.0118 rad.
Mean 0.02323 against a floor of 0.00058. Unchanged since the first measurement.

### 4.4 Key-to-lane behaviour differs from the pre-refactor build

With the diffusion config, `a`+`6` engages the VAE lane in the refactored build. The
pre-refactor build has no `a`+`6` entry in that config and logs
`tracking policy not configured (no tracking_policy block in the config)`.
Same key presses, different outcome. Labelled **unknown** — it may be a new capability or a
defect.

## 5. Reference numbers

| Run | Build | Lane | inferences/s |
|---|---|---|---|
| Operator, old controller, 14:57 | pre-refactor | standing only | 47.7 |
| Earlier mixed lanes, 14:04 | pre-refactor | standing + tracking | 50.0 |
| Earlier standing only, 14:05 | refactored | standing only | 41.4 |
| Operator, 14:56 | refactored | VAE (DIAG `acc`) | 25.0 |

The old controller's run never entered the VAE lane, so the old VAE rate is **not measured**.

## 6. Pending design correction (operator instruction)

The manager tick must not rate the runner's inference. A runner must run in its own
fixed-frequency loop, take the latest valid observation (used or not), infer, and hand the
output to the manager. The manager validates.

Preserve: generation-checked observations; no history reuse after standby;
manager-only publication with one atomic snapshot; no invented joint values; fail-closed
refusal; watchdog as the single timing authority; exact cleanup.

Open semantic decision: may a reference-family runner advance its reference for a step the
manager did not accept? Recommendation: advance only on `ack(true)`, but start the next
inference immediately after the acknowledgement, not one manager tick later.

Implication: `PolicyRunner::Produce(observation, tick)` is a pull interface. The new model
needs push/slot semantics. This changes the G0 seam and needs an explicit gate decision.

## 7. Side defects found

1. Evidence recorder broken in the refactored build: `obs` block all zeros, `act` block
   width 2, `inference_ms` hardcoded to `0.0` in `TickManager`. An earlier conclusion drawn
   from this recorder ("tracking observation is 102 wide") was **wrong** and is retracted.
2. G5 watchdog inoperative (`now_ms / 1000LL`, 4 sites). Demonstrated: a 17.6 s stale action
   did not latch before the tilt limit.
3. Launcher `--build` self-match: `pgrep -f` matched the launcher's own command line when a
   passed path contained the package name. Fixed to match the executable. Tested both ways.

## 8. Not done, not authorized

No commit, stage or push. No hardware, no state estimation, no deployment, no robot
operation. G4 is paused. G2b is not merged. `research/NOW.md` must not be committed.

## 9. Next actions

1. Decide the scope of the 50 Hz fix: new gate (G6) with its own brief and acceptance
   record, on which tree.
2. Implement the fixed-frequency runner loop and the slot protocol; keep the invariants in
   section 6.
3. Verify: DIAG `acc` must be `1` on every tick (~50/s); a revert of the slot change must
   reproduce 25 Hz; observation-drop and rejected-candidate counters must be visible.
4. Re-run the operator sequence and check whether the fall persists.
5. Repair the evidence recorder before any further observation-path gate.
6. Explain or fix the standing settle transient (4.3).
7. Land G5 after G3.
