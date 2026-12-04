# analysis/ — hardware capture & analysis

Everything that observes, records, or analyzes the X2 — rather than commanding it —
lives here. Nothing in this directory is part of the controller binary or the
simulation harness; it is operator tooling around them.

| subdir | what it is |
|---|---|
| `native_capture/` | Read-only capture and analysis of the robot's **native** (vendor) motion controller, used to derive the hardware profiles (`config/hardware/x2_native_profile.yaml`). See its [README](native_capture/README.md). |
| `tools/` | Operator utilities: HAL recorders, observation-parity checks against mjlab, hardware-run go/no-go analysis, offline policy replay, npz→deploy-CSV conversion, `trial.sh` (one headless policy trial), `switch_stress.sh` (policy-switch race reproducer), `x2_record_run.sh` (PC2-side joint recorder), `flow_viz` (draw one entry of one D5 record as poses). |
| `tests/` | Offline regression tests for the tools (no ROS, no Docker, no robot). |
| — | *Packaging tests live in [`cross-aarch64/tests/`](../cross-aarch64/tests/), not here.* |

## flow_viz — draw one entry of one D5 record

`tools/flow_viz` renders a **window** from one **entry** of one **record** as robot poses, so a
recorded run can be inspected instead of inferred. Terms are fixed in
[`docs/glossary.md`](../docs/glossary.md): a row is one 167-value token (135 state + 32 latent), a
window is 41 rows of one denoised trajectory, a tick is one controller cycle (50 Hz), a record is the
window binary of one controller process, and an entry is one cycle's block inside it.

It finds the newest record, the entry you ask for, the bundle that produced it (the run manifest's
`selected_policy_name`), an interpreter with MuJoCo, and an output directory, then calls the
visualiser:

```bash
analysis/tools/flow_viz                     # newest record, first entry with a window
analysis/tools/flow_viz --list-records      # which records exist; writes nothing
analysis/tools/flow_viz --list-entries      # which entries the record holds
analysis/tools/flow_viz --entry 3 --sheet --gif
analysis/tools/flow_viz --clean-log         # delete the controller's logs, then exit
analysis/tools/flow_viz --clean-res         # delete this tool's figures, then exit
```

`--clean-log` empties `x2_controller/x2_rl_deploy_controller/logs/hardware_runs/` (records, JSON
traces, CSVs, debug logs); `--clean-res` empties `logs/flow_viz/`. Both delete everything in the
folder, print what they removed, and never render in the same run. Add `--dry-run` to see the count
and the size first.

Images go to the gitignored `logs/flow_viz/<record stem>/<entry_auto|entry_NN|tick_NN>/`, one
subdirectory per selected entry so two runs never mix. A successful run then opens its most
informative figure in the desktop viewer (the contact sheet, else the executed row's card, else the
animation); `--no-show` prevents that, and `--dry-run` never opens anything. Every visualiser flag is
forwarded unchanged. What each printed field means, and what the poses cannot prove, is in
[`docs/operator/STATE-WINDOW-VISUALIZER.md`](../docs/operator/STATE-WINDOW-VISUALIZER.md).

## Running the tests

```bash
bash analysis/tests/tooling/test_named_policy_wrappers.sh
python3 analysis/tests/tooling/test_analyze_hardware_run.py

# packaging tests (cross-aarch64 release pipeline)
bash cross-aarch64/tests/test_package_checker_mock.sh
python3 cross-aarch64/tests/test_package_policy_assets.py
```

## Notes

- `native_capture/x2_mode_switch.py` is the one tool here that *does* change robot
  state (motion mode) — deliberately, and only operator-run. Read its header first.
- `tools/trial.sh` locates the repo root via `../..` from its own path; it drives
  `sim.sh` / `start_controller.sh` at the repo root.
- Analysis outputs (bags, dumps, trial evidence) are written to `~/x2_capture/`,
  `/tmp/x2_trials/`, or the repo's gitignored `logs/` — never committed.
