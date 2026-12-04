# Controller runner/ownership refactor — plan review

Date: 2026-10-10 (+08).  
Reviewer: parent session.  
Scope: design evaluation against G2b evidence and the stated master plan.

**Summary: the plan structure is sound, but G2b verification found a design defect that invalidates the G0 seam's pull interface for reference-family runners. The operator has directed a fundamental correction. That correction is not scoped to any gate, and G2b is blocked on a live 25 Hz regression.**

---

## 1. Plan strengths

The master plan demonstrates disciplined incremental design:

1. **Phased gates with explicit acceptance criteria.** Each gate delivers one bounded capability and states what evidence closes it.
2. **Offline verification before live integration.** G0 through G3 build and verify components offline before G2b touches the runtime.
3. **Independent review with fresh context.** Three review rounds on G0 found 12, 8 and 1 defects respectively; all were fixed and re-verified with parent reproducers.
4. **Revert proofs as the test standard** (decision 19). Every fix must ship with a test that fails when the fix is removed. This caught multiple test-shaped tests that passed without their fix.
5. **Frozen baselines.** The canonical command stream at `orchestration/g1a-baseline/` (sha256 `6766acf6…`) is the byte-identity gate for offline behaviour preservation.
6. **Explicit risk register** (section 11). Nine risks are named, including "two timing authorities" and "test-shaped tests", both of which materialized.
7. **Decisions recorded with dates and rationale** (section 6). 33 decisions are timestamped and justified, including the ones that revised earlier agreements.

The separation of concerns is clear: communication, input adaptors, policy runners, and a manager. The seam types (`ObservationTag`, `CommandTag`, `JointCommand`, `HandoverContext`, `PolicyRunner`) are well-defined and time-free, preserving the watchdog as the single timing authority.

---

## 2. Design defect discovered during G2b verification

**G2b handover document section 4.1 records a live regression: the VAE lane runs at 25 Hz, not 50 Hz.**

### 2.1 Root cause (from the handover)

`VaeRunner::Produce` consumes a completion with `submit_next = false` and returns early. The replacement request is therefore built on the **next** tick, and its result arrives on the tick after that. One candidate per two ticks.

The early return is forced by the acknowledgement coupling: the next request needs the advanced reference, and the reference only advances in `VaeRunner::Acknowledge` (`motion_->AcceptStep()`), which the manager calls **after** `Produce` in the same tick.

The rejection counters are zero, so the odd ticks produce `kNoCandidate`, not rejected candidates. The trace confirms this.

### 2.2 Contradiction with G1 plan section 2.5

G1 plan, section 2.5 (the millisecond binding):

> "The owner must therefore produce a fresh command on every tick it owns, so that a benign multi-second hold keeps the watchdog fed. If a source cannot do that, its runner must still produce per tick."

The 50 Hz VAE runner cannot produce per tick under the current seam because:
- `Produce(observation, tick)` is a pull interface
- The reference advances in `Acknowledge(tag, true)`
- The manager calls `Produce` before `Acknowledge` in the same tick
- A completed candidate cannot be replaced until its reference has advanced
- Therefore: one candidate every two ticks

This is not an implementation bug — it is a structural conflict between the pull interface and asynchronous reference advancement.

### 2.3 Operator instruction (handover section 6)

> "The manager tick must not rate the runner's inference. A runner must run in its own fixed-frequency loop, take the latest valid observation (used or not), infer, and hand the output to the manager. The manager validates."

**Implication stated in the handover:**

> "`PolicyRunner::Produce(observation, tick)` is a pull interface. The new model needs push/slot semantics. This changes the G0 seam and needs an explicit gate decision."

### 2.4 Impact on the refactor

- The G0 seam was accepted through three review rounds and frozen. Its `Produce` signature is `virtual ProduceResult Produce(const Observation&, Tick) = 0;`.
- `VaeRunner` and `DiffusionRunner` are both built on that interface.
- Changing to push/slot requires:
  - A new runner lifecycle where the runner posts candidates into a slot without being polled
  - The manager reads the latest candidate from the slot
  - Reference advancement must be separated from candidate acknowledgement, or moved into the runner's own loop
- **No gate currently owns this change.** G2b's scope is "the runtime adopts the manager" for the six runners that exist. It does not include revising the seam.

---

## 3. Integration path is now fragile

### 3.1 G2b is blocked

G2b handover, section 1 status line:

> "Status: G2b is NOT closed. Verification found a live regression, and a design correction is pending."

G2b handover, section 4.1:

> "The VAE lane runs at 25 Hz, not 50 Hz (blocking defect)."

### 3.2 G2b is the integration gate for all subsequent work

- G2b: "The runtime adopts the manager for **all six lanes whose runners now exist**" (G2b brief, scope).
- G3b brief: "Wrap the `DIFFUSION_TRACKING` lane as a runner ... behind the seam" — but section "Scope: one runner, as an offline component" says "**This gate delivers an offline component, not a live lane**" because "no gate makes the runtime adopt the manager" (section 7 of the master plan at the time G3b was written).
- G2b was added to the gate table on 2026-10-10 to close that gap.

If G2b does not land, the D5 runner in G3 stays offline and the refactor cannot reach the robot.

### 3.3 Deferred rehearsals are accumulating

From master plan section 10 (state of play):

> "Still deferred: **G2b's rehearsal** (its criterion, and the manager is not yet wired), **G3's bounded rehearsal through the new chain**, and **G5's simulator check** (which lands after G3)."

G2's pass criterion includes "sim rehearsal of `a`+6 and `a`+4"; that rehearsal was deferred because PC2 was offline. The criterion is not met.

G3's pass criterion is "one bounded sim rehearsal through the new chain". That rehearsal is also deferred.

G2b's pass criterion requires "the frozen canonical stream **plus one live rehearsal** of `standing` to `a`+4 to `a`+6". The manager is not yet wired, so the rehearsal cannot run.

Three gates have open live-validation clauses. This is verification debt.

---

## 4. Scope drift and unresolved ownership routing

### 4.1 Risk 9: ten direct assignment sites remain

Master plan section 11, risk 9:

> "**Ownership is still assigned directly in seven functions.** Measured 2026-10-09/10 (+08), by reading every assignment site. `active_policy_` is assigned in `RequestStandingPolicy` (`:3194`), `RequestTrackingPolicy` (`:3344`), `ExecuteVaeRecoveryHandover` (`:3458`), `RequestVendorTrackingPolicy` (`:3526`), `RequestVaePolicy` (`:3794`), `ServiceDiffusionStartupRequest` (`:3998`), `SwitchActivePolicy` (`:4162` and `:4187`), `EnsureVaeObserveOnlySession` (`:4290`) and `ExecuteRecoveryHandover` (`:4565`)."

A direct-assignment search against the base commit finds ten ownership assignments, matching risk 9. The current refactored runtime retains five `active_policy_.store(...)` calls in a manager ownership-change mirror. These map manager owner names back to legacy runtime state; they are not the former direct ownership-transfer sites.

### 4.2 G2 scope reduction

G2 brief, original scope item 3:

> "**Route `a`+6 through the manager.** There are **two** handovers, and both are in scope."

G2 acceptance record:

> "**Scope reduced 2026-10-09/10 (+08) after the writer stopped:** the `a`+6 routing is removed from this gate. Routing it presupposes a live manager inside `hardware_runtime.cc`, and no gate row provides one. G2 delivers the `VaeRunner` and the manager-owned release listener as offline components, and `hardware_runtime.cc` stays untouched so the gap remains explicit."

### 4.3 G2b scope expansion

G2b brief:

> "The runtime adopts the manager for **all six lanes whose runners now exist** ... **All ten direct `active_policy_` assignment sites become manager ownership requests**."

The brief lists the ten sites, then says:

> "**Do not adopt partially.** A hybrid where the manager owns five lanes and the D5 lane still assigns `active_policy_` directly would leave two ownership mechanisms in one process, which is exactly the two-authorities failure the plan names as risk 5."

### 4.4 Remaining acceptance requirement

The base has ten direct ownership assignments, as the brief and risk 9 state. The refactored runtime retains five `active_policy_` stores that mirror manager owner names for legacy runtime logic. The G2b acceptance record must prove that:

1. each former direct transfer uses a manager ownership request;
2. each transfer records exactly one manager ownership interval; and
3. the five mirror stores cannot create, replace, or clear manager ownership.

This is narrower than the original concern, but it remains necessary before G2b can be verified.

---

## 5. Side defects found during G2b verification

G2b handover section 7 lists three side defects:

1. **Evidence recorder broken in the refactored build:** `obs` block all zeros, `act` block width 2, `inference_ms` hardcoded to `0.0` in `TickManager`. An earlier conclusion ("tracking observation is 102 wide") was **wrong** and is retracted.
2. **G5 watchdog inoperative** (`now_ms / 1000LL`, 4 sites). Demonstrated: a 17.6 s stale action did not latch before the tilt limit.
3. **Launcher `--build` self-match:** `pgrep -f` matched the launcher's own command line when a passed path contained the package name. Fixed.

Item 2 is the known G5 defect (master plan section 1.4), but G2b verification is the first time it was **demonstrated** with a measured stale-action interval. This confirms that the watchdog provides no protection in the RL path before G5 lands.

---

## 6. Boundaries and invariants that are preserved

The plan's frozen invariants (section 3) are well-chosen and appear to be enforced across gates:

- The 500 Hz publisher writes the full robot model joint set every cycle in group order
- `safety_supervisor` thresholds and its irreversible latch are unchanged (except for the G5 unit defect)
- The publisher never invents a command and has no time test
- Ownership, command and generation are one atomic unit
- Exact cleanup is required (`closed && !worker_alive`)
- No bundle format change
- Runner RNG isolation
- Per-joint gain blending from predecessor's last published gains

G1a's canonical baseline is byte-identical across G1b, G2, G3a, G3b and G3c for the scripted scenarios. This is strong offline evidence that the command path is preserved.

---

## 7. Questions for resolution

### 7.1 What is the scope of the push/slot fix?

The operator has directed a fundamental change: "the manager tick must not rate the runner's inference." This requires:
- A new gate (G6?) with its own brief and acceptance record
- A revised seam signature
- Changes to `VaeRunner` and `DiffusionRunner` to decouple reference advancement from acknowledgement
- New tests that prove 50 Hz operation under the fixed design, and that reverting the fix reproduces 25 Hz

**Which tree does this land on?** The G2b worktree is dirty and blocked. Does the fix land on top of G2b, or does G2b get rolled back?

### 7.2 How is the legacy runtime state kept non-authoritative?

The base has ten direct ownership assignments, as the brief states. The refactored runtime retains five `active_policy_` stores that mirror the manager owner for legacy runtime logic. The acceptance record must demonstrate that these stores cannot create, replace, or clear manager ownership, and that every transfer records exactly one manager ownership interval.

### 7.3 When do the deferred rehearsals run?

G2, G2b and G3 all have live-validation clauses that are deferred. The vendor simulator runs on this laptop inside the container, so PC2 is not required. What blocks these rehearsals now?

---

## 8. Recommendations

### 8.1 Immediate

1. **Stop G2b implementation work until the seam fix is scoped.** The 25 Hz regression is a blocking defect that invalidates the current `Produce` signature for reference-family runners. Continuing to wire the manager with a broken interface will compound the rework cost.
2. **Decide the scope of the push/slot fix:** new gate (G6?) or expand G2b.
3. **Document the legacy-state mirror:** prove that its five `active_policy_` stores cannot transfer ownership, and retain this distinction in G2b tests.

### 8.2 Before G2b closes

1. **Implement and verify the push/slot seam** with a revert proof that the fix produces 50 Hz and the revert reproduces 25 Hz.
2. **Run the deferred rehearsals:** G2's `a`+6 sim rehearsal, G2b's `standing → a+4 → a+6` live rehearsal, and G3's bounded rehearsal through the new chain.
3. **Repair the evidence recorder** before any further observation-path gate.
4. **Explain or fix the standing settle transient** (G2b handover section 4.3: max difference 0.1530 rad against a noise floor of 0.0118 rad).

### 8.3 Design principle to preserve

The plan's core insight — **one timing authority, the action watchdog** — is sound and must survive the seam revision. The push/slot model must not reintroduce a manager-side time bound that competes with the watchdog. Section 2.5's rule ("if a source cannot produce per tick, its runner must still produce per tick") should be restated as "a runner must post candidates at its declared cadence, and the manager reads the latest candidate per tick."

---

## 9. Overall assessment

**Plan quality:** high. The phased gate structure, offline-first verification, independent review, revert proofs, frozen baselines and explicit risk register are all sound practices.

**Execution state:** blocked. G2b verification found a design defect in the G0 seam that invalidates the pull interface for reference-family runners. The operator has directed a fundamental correction (push/slot semantics), but no gate currently owns that work. The integration path is fragile because G2b is the prerequisite for all subsequent gates, and three gates have deferred live-validation clauses.

**Risk posture:** the 25 Hz regression is a safety issue (the watchdog expects fresh commands at 50 Hz), and the G5 watchdog unit defect (demonstrated with a 17.6 s stale action) means the RL path has less protection than the logs suggest. The evidence recorder is broken in the refactored build, which degrades observability for any further live runs.

**Next step:** decide the scope of the push/slot fix and halt further integration work until that fix lands and is verified at 50 Hz with a revert proof.
