# Dedicated flow runner — acceptance

Date: 2026-10-17 (+08). Branch `fxy/flow/dedicated-runner-20261017`, base `a20834c`.
Container `x2-flow-d5-20261016` (CPU) for build and suites; `x2-flow-d5-sim` (CPU, vendor MuJoCo)
for the engagement. Plan: `docs/plan/PLAN-flow-dedicated-runner.md`.

Status: **accepted in software.** The flow family now has its own runner, its own backend and its
own family host behind the `PolicyRunner` seam. One CPU engagement proves the binding at runtime.
No GPU, no aarch64, no robot.

## Commits

| Commit | Contents |
|---|---|
| `5aea36e` | The plan |
| `9506e60` | F1 family identity: `PolicyFamilyId::FLOW_TRACKING`, owner `flow`, label `flow_tracking`, one converter |
| `bcc3333` | F2 extract `PlanRunner` / `PlanRunnerBackend` / `PlanRunnerOptions`; `DiffusionRunner` is now thin |
| `1b28b96` | F3 `FlowRunner`, `FlowPlanBackend`, `policy_family_flow_tracking.cc`, one fake-backend suite |
| `2ba6397` | F4 `flow` prepared slots, `AdoptFlowPolicy`, runner chosen by `spec.family`, help text |
| `fc34cd8` | Review fixes F5-1, F5-2, F5-5 |

Net effect on the life cycle: `src/plan_runner.cc` +740, `src/diffusion_runner.cc` −734. The 906-line
`tests/diffusion_runner_tests.cc` is **unchanged**, which is the control that the extraction moved
code instead of changing it.

## Build and suites

- Cold colcon build: 1 package finished, 0 failed, 20.1 s.
- `ctest`: **5 of 6 passed.** `diffusion_runner`, `flow_runner`, `policy_manager`,
  `policy_family_host`, `runner`, and `structure_check_selftest` pass. `structure_check` fails, see
  below.
- `--check-config` PASS and `command readiness: allowed` for both `flow36-baseline` and
  `vgk36-baseline`; `--list-policies` reports both `valid`.

### The structure gate, measured at both ends

| Tree | Result |
|---|---|
| base `a20834c` (read-only check of the primary checkout) | **FAIL**, 8 failures, 24 allowlisted |
| branch | **FAIL**, 10 failures, 22 allowlisted |

The two new stale entries are `HardwareRuntime::ConfigurePolicyManager` (291 lines against a
recorded 280) and `LoadedPolicyJson` (208 against 207). Both are consequences of F4's wiring.
`AdoptDiffusionPolicy` (183→194) and `InferenceLoop` (242→246) also grew, but both were already
failing at base. The gate's own rule forbids raising a recorded size, so no recorded size was
changed and the gate stays red, as it was before this branch. This is **not** a regression
introduced by the branch: it adds two entries to a gate that was already red with eight.

## Runtime proof

One bounded engagement, `flow36-baseline`, `x2_suspended` harness, released at
`1792572199.917` (host epoch). From the controller log:

```
owner=flow
adapter: flow_tracking
runner[prepared=0 prep_running=1 warm_requested=0 action_pending=0 candidate_pending=0
       owning=0 tick=510 ready_until=0 gen=3 faulted=0
       prepare[stage=warmup polls=0 samples=1 lifecycle=bootstrapping]
a then 7   D5 unguided plan (diffusion or flow): zero-fill start (no reference roll-out);
           holds until the first plan
```

This is the whole point of the change, and all of it is visible at runtime:

1. The manager's owner for a flow bundle is **`flow`**, not `diffusion`.
2. The adapter reports **`flow_tracking`**.
3. The one-second `[d5]` diagnostic reports the **flow** runner's preparation state. Before
   `fc34cd8` it printed `runner[absent]` (review finding F5-1).
4. One interface: `a`+`7` is the unguided plan for either family, chosen by the bundle. No key was
   added.

The engagement then latched `tilt_exceeded` (pelvis tilt 87.5 deg sustained 501 ms) about 12 s after
the release. That is the known CPU-provider behaviour recorded in
`orchestration/FLOW-D5-SIM-ENGAGEMENT-20261016.md`: the plan latency exceeds the window, so this
run says nothing about the policy. It is evidence of the family binding, not of stability.

## Review dispositions

| Finding | Disposition |
|---|---|
| F5-1 `[d5]` printed `runner[absent]` for flow | **Fixed** in `fc34cd8`; verified by the engagement above |
| F5-2 mid-RL `a+4` refusal matched diffusion only | **Fixed** in `fc34cd8`; the flow case refuses and names the key. The pinned diffusion text is unchanged |
| F5-3 two new stale entries in a red gate | **Documented above**; sizes not raised. The gate was red before this branch |
| F5-4 no test proves a flow bundle adopts the flow runner | **Closed by runtime evidence** above instead of new test scaffolding, per the "critical paths only" instruction |
| F5-5 two stale comments | **Fixed** in `fc34cd8` |
| F5-6 evidence manifest keys stay `diffusion_*` for a flow run | **No action.** The values are correct and `selected_policy_family` reports `flow_tracking`. Renaming keys would break consumers for no gain |

## Limits

- CPU provider only. No GPU, no TensorRT, no aarch64, no robot.
- One engagement, one arm, no repetition and no statistics.
- The flow plan latency question from the previous record is still open. This change does not
  address it and does not measure it.
- The `structure_check` gate is red, as it was at base.

## Environment note for the next sim run

A host `Xvfb :99` holds the abstract socket while its path socket is gone, so a container cannot
start its own display on `:99`. Use `X2_HEADLESS_DISPLAY=:98`. The CPU rehearsal config is derived,
not stored:

```bash
sed 's/^      name: cuda$/      name: cpu/' \
  x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion_gpu.yaml
```

A controller started by `start_controller.sh` can outlive the engagement script's kill, because
`ros2 run` adds a child. Stop it by exact pid, and check for `x2_diffusion_planner_worker` too.
