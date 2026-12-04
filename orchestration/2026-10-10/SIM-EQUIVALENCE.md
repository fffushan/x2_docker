# Simulation behaviour-equivalence test for the refactored controller

Set up 2026-10-10 (+08) at the operator's request: "test the refactored controller in simulation, and
see if it behaves like before". G4 is paused while this runs.

The point of this document is that "behaves like before" is **measured**, not judged from a log.

## Method

1. **Deterministic schedule.** Keys are driven at absolute offsets from the controller start, not by
   waiting on log markers, so two runs receive byte-identical key timing. The offset journal is written
   per run; the observed jitter is 3 to 4 ms.
   `+14 '2'` hold | `+28 'a'`, `+29 '3'` standing | `+48 'a'`, `+49 '4'` tracking | `+75 's'` status |
   `+80` stop.
2. **Fresh simulator per run**, so both runs start from the same held state
   (`mode=hold ready=1`, `pelvis_z = 0.675`, harness force ~217 N).
3. **One controller change at a time**, in the same simulator, in the same container, on the same
   laptop. No PC2.
4. **Alignment before comparison.** During the fall the joints move fast, so tens of milliseconds of
   offset produce differences larger than the motion itself. The tool finds the offset that minimises
   the mean per-joint difference over a chosen window before reporting any residual. Comparing raw
   samples would measure the alignment error, not the controller.
5. **Phases compared separately** (recorder-relative seconds): hold + standing 2 to 27 s; standing
   steady 29 to 46 s; tracking 49 to 56 s; fall 56 to 65 s.
6. **Noise floor first.** The pre-refactor controller was run twice. Only a difference larger than that
   floor means anything.

Artifacts: `logs/diagnostics/live-tools/{equivalence.sh,compare.py}` and the run directories
`eq-base-A`, `eq-base-B`, `eq-branch-preg2b` (all under the git-ignored `logs/`).

## Noise floor: the same pre-refactor controller, run twice

| Phase | max per-joint difference | mean |
|---|---|---|
| hold + standing (2-27 s) | 0.0334 rad | 0.00008 rad |
| standing steady (29-46 s) | 0.0118 rad | 0.00058 rad |
| tracking (49-56 s) | 1.5081 rad | 0.271 rad |
| fall (56-65 s) | 1.0569 rad | 0.0197 rad |

**Stable phases reproduce to hundredths of a radian. The fall does not, and cannot**: a falling biped
is chaotic, so two runs diverge. The fall is therefore comparable only by macroscopic signatures
(fall time, minimum `pelvis_z`, latch reason), never per-sample.

Best alignment offset between the two baseline runs: **+0 ms**.

## Method validation: branch build (pre-G2b) against the baseline

The branch through G3c differs from the pre-refactor controller by, among other things, G3a's startup
preload. That difference should be irrelevant to this behaviour, so this run tests whether the method is
tight enough to detect a real change while tolerating an irrelevant one.

| Phase | max per-joint difference | mean |
|---|---|---|
| hold + standing (2-27 s) | **0.0014 rad** | 0.00002 rad |
| standing steady (29-46 s) | **0.0070 rad** | 0.00016 rad |

Both are **inside the noise floor**, and the first is twenty times tighter than the floor. The branch
build is behaviourally indistinguishable from the pre-refactor controller in the stable phases, and the
macroscopic signatures match: same 43 log lines, `[safety] LATCH` once in both, minimum `pelvis_z`
0.063 in both, first drop below 0.4 m within 0.1 s of the same time.

**This is also the first quantitative statement that G3a's startup preload changes no behaviour.**

## The criterion for the post-G2b comparison

When G2b lands, the identical schedule runs against the refactored controller and is compared with the
same tool. The refactored controller fails this test if either holds:

- **stable phases exceed the noise floor**: max per-joint difference above **0.034 rad**, or mean above
  **0.001 rad**, in the hold + standing or standing-steady windows;
- **the macroscopic signatures diverge**: a different number of `[safety]` latches, a different latch
  reason, a minimum `pelvis_z` differing by more than 0.01 m, or a fall time differing by more than
  0.2 s.

A pass means the refactor changed nothing observable in simulation. A fail is a finding to diagnose, not
a number to explain away.

## What this does not cover

- The fall phase is not compared per-sample, and no claim is made there beyond the signatures above.
- The D5 lane is not exercised: this configuration declares no `sim.diffusion` block, so `a`+7 and
  `a`+8 are ignored.
- One policy (`vendor-nodr-001`) and one configuration (`x2_sim_harness.yaml`). Behaviour equivalence
  across other policies is not claimed.
- Simulation only. No hardware, no PC2, no GPU path.
- The comparison is against **live behaviour**, which is weaker than the canonical-stream identity test
  used offline: the offline test remains the strict one, and this one covers the wiring.
