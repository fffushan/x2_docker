# X2 `.234` D5 readiness refusal — 2026-10-12 (+08)

## Finding

The operator's baseline guidance request reaches preparation but is refused because estimator diagnostics report `ready:false`.
This is not a missing model or the earlier sensor receive stall.

Read-only SSH inspection at `19:52:31 (+08)` starts no ROS process and changes no robot file or mode.
No controller or estimator process appears in that scan. The finished run provides the evidence below.

## Observed timeline

| Exact machine timestamp | UTC+8 | Evidence |
|---|---|---|
| `1791805793.510203323` | `19:49:53.510 (+08)` | Estimator logs first convergence after 30.1 s, frame offset `+71.11 deg` |
| `1791805794.631`–`1791805798.635` | `19:49:54.631`–`19:49:58.635 (+08)` | Controller logs five sampled `ready=1` root states |
| `1791805799.637` | `19:49:59.637 (+08)` | Controller again reports diagnostics `ready:false` |
| `1791805807.399` | `19:50:07.399 (+08)` | Guidance request refused by root-state readiness gate |

After the readiness loss, root-state receive counters continue increasing at approximately 50/s.
The records report zero stale/delayed/future/nonfinite rejections and zero expired-diagnostics rejections.
They therefore support an estimator-readiness issue rather than stopped odometry reception in this run.

Final estimator summary:

```text
published 4328 messages at 50 Hz; imu 43601 (skipped dt 0, invalid 0),
uwb 86 (late 0, stale 0), updates 85 (rejected 2, escapes 1);
psi +103.09 deg +- 5.65 deg
```

The standard-deviation threshold for readiness is **3 degrees**. The final **5.65 degrees** exceeds it.

## Source mechanism and limits

`root_state_kf_node.py:is_ready()` evaluates current covariance: initialized and `sqrt(P[6,6]) < radians(3)`.
It is not a one-time warm-up flag.
The console message "frame offset converged" is only printed on the first threshold crossing.
It does not report later readiness loss. This message is misleading if treated as permanent readiness.

`planar_ekf.py:update_position()` rejects large measurement residuals after covariance convergence.
After three consecutive rejected updates, it multiplies the entire covariance by **25** to permit recovery.
This increases standard deviations by **5**, and can make readiness false again.
The finished run has **one escape**, so this recovery mechanism is a strong candidate for the observed readiness loss.
Existing logs do not timestamp the escape or record per-update covariance.
They do not prove its exact ordering relative to the readiness transition or the cause of the rejected residuals.
The reported frame-offset change does not itself establish a sensor/frame fault.

## Next action

Add estimator diagnostic retention and ready-transition logs with `psi_sigma_deg`, update residual, rejection streak, and covariance-inflation events.
Use read-only data or a separately authorized bounded recording to identify why the residual gate is reached.
Do not disable `require_ready` or loosen the 3-degree threshold merely to start a physical policy trial.
The VAE does not require this root-state estimator and remains a separate path for the original receive-stall investigation.

Raw evidence: [d5-readiness-refusal-234-20261012/](../d5-readiness-refusal-234-20261012/).
Remote originals:
- `<release>/logs/estimator-20261012T114921Z.log`
- `<release>/logs/hardware_runs/events_20261012T114933Z.jsonl`

No source repair, build, deployment, controller activation, or mode migration occurs during this inspection.
