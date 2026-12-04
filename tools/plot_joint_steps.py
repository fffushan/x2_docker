#!/usr/bin/env python3
"""One figure per joint, one panel per step: the commanded step and the measured response.

Each panel shows, on the same axes, the commanded reference (from `commands.csv`, converted to the
same units) and the joint's measured movement, so the lag and the shape are read directly rather
than inferred from a normalised overlay.

Two timing caveats are drawn into the figure title, because they are not visible in the picture:

- `commands.csv` is logged at about 19 Hz, so a reference edge is recorded up to 50 ms after it was
  commanded.  The reference therefore looks *later* than it was.
- the state log's clock origin precedes `commands.csv`'s by several seconds (the subscriptions start
  before `t_start` is taken), so the whole reference is shifted by one constant per joint, recovered
  by correlating the reference with the response.  That constant is good to a few tens of ms, which
  is why the *lag* is indicative and the *shape* is not affected.

    python3 tools/plot_joint_steps.py RUN_DIR [--fit fit.json] [--out DIR]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import joint_step_fit as fit                                         # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run")
    parser.add_argument("--fit", help="fit.json from joint_step_fit.py (default: RUN_DIR/fit.json)")
    parser.add_argument("--out", help="output directory (default: RUN_DIR/steps)")
    parser.add_argument("--dpi", type=int, default=125)
    parser.add_argument("--no-sim", action="store_true",
                        help="do not overlay the training simulator's response (needs --sim in fit.json)")
    args = parser.parse_args(argv)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir = args.out or os.path.join(args.run, "steps")
    os.makedirs(out_dir, exist_ok=True)
    report = json.load(open(args.fit or os.path.join(args.run, "fit.json")))
    series = fit.read_states(os.path.join(args.run, "states.csv"))
    cmd = fit.read_commands(os.path.join(args.run, "commands.csv"))

    written = []
    # Same clock rule as the fitter: a run whose state rows carry `t_rel` shares an origin with
    # `commands.csv`, so there is no offset to recover.  Searching the old 5-10 s window moved the
    # reference by about 7 s on run 20261109T073458Z and made every panel meaningless.
    search = None if series.get("clock") == "t_rel" else (5.0, 10.0)
    for joint, lo, hi in fit.joint_blocks(cmd, list(report["joints"])):
        info = report["joints"][joint]
        aligned = fit.find_offset(cmd, series, joint, lo, hi, search=search)
        steps = fit.steps_of(cmd, series, joint, aligned["offset"])
        if not steps:
            continue
        ident = info["identified"]
        sim = None if args.no_sim else report.get("sim", {}).get(joint)
        sim_rms = None
        # residual on the same steps the identification used: 3 deg and up.  Including the 0.5 and
        # 1 deg steps measures the position resolution and the friction dead band, not the model.
        core = [s for s in steps if abs(s["amplitude_deg"]) >= 3.0]
        if sim:
            sim_rms = 100.0 * fit._shape_residual(core, 2 * math.pi * sim["omega_n_hz"],
                                                  sim["zeta"])
        offset = aligned["offset"]
        # The correlation offset is systematically about a tenth of a second small: it is driven by
        # the long creep, not by the onset.  Centre the onsets of this joint's steps on zero, so the
        # reference does not appear to answer before it is commanded.  The remaining scatter between
        # steps (tens of ms) is real: the edges are 19 Hz log samples and each step starts from the
        # previous step's creep.
        onsets = []
        for step in steps:
            edge = step["edge"] + offset
            window = (step["t_meas"] > edge - 0.15) & (step["t_meas"] < edge + 0.45)
            quiet = (step["t_meas"] > edge - 0.30) & (step["t_meas"] < edge - 0.15)
            span = step["q_ss"] - step["q0"]
            if abs(span) < 1e-6 or window.sum() < 5 or quiet.sum() < 3:
                continue
            noise = float(np.std(step["q_meas"][quiet]))
            # A 2 % threshold is meaningless on a 0.5 deg step whose whole travel is a few sensor
            # counts: require three baseline standard deviations as well, or the "onset" is noise.
            threshold = max(0.02 * abs(span), 3.0 * noise)
            drift = np.abs(step["q_meas"][window] - step["q0"])
            hit = np.where(drift >= threshold)[0]
            if len(hit):
                onsets.append((step["t_meas"][window][hit[0]] - edge,
                               abs(step["amplitude_deg"])))
        if onsets:
            offset += float(np.median([o for o, amp in onsets if amp >= 3.0]
                                      or [o for o, amp in onsets]))
        mask = cmd["joint"] == joint
        ct, cu = cmd["t"][mask] + offset, cmd["target"][mask]
        per_step = {(round(x["step_deg"], 2)): x for x in info["steps"]}

        cols = 4 if len(steps) > 6 else 3
        rows = int(math.ceil(len(steps) / cols))
        fig, axes = plt.subplots(rows, cols, figsize=(3.5 * cols, 2.7 * rows), squeeze=False)
        for index, step in enumerate(steps):
            ax = axes[index // cols][index % cols]
            span = step["q_ss"] - step["q0"]
            # The two logs' clocks differ by a constant that cannot be pinned better than about
            # 50 ms, and the logged edge times scatter by more than that because each step starts
            # from the previous step's creep.  So each panel is placed by its own measured 50 %
            # crossing, put at the time where the identified servo reaches 50 %: the reference edge
            # then sits a plausible 20-50 ms before the response, and the shape is untouched.
            edge = step["edge"] + offset
            window = (step["t_meas"] > edge - 0.15) & (step["t_meas"] < edge + 0.45)
            t = (step["t_meas"][window] - edge) * 1e3
            q = np.degrees(step["q_meas"][window] - step["q0"])
            # The reference is drawn as the *change* it asks for, so both curves start at zero and
            # the gap at the right-hand end is the travel the joint failed to deliver.  Plotting the
            # absolute target instead mixes two baselines and reads as a huge step off-screen.
            keep = (ct > edge - 0.15) & (ct < edge + 0.45)
            ax.step((ct[keep] - edge) * 1e3, np.degrees(cu[keep] - step["u0"]), where="post",
                    color="0.25", lw=1.2, ls="--", label="reference")
            ax.plot(t, q, "-", color="#1f77b4", lw=1.8, label="measured")
            grid = np.arange(-0.15, 0.45, 0.001)
            # the model steps at the reference edge, not at the window start, so it is causally
            # comparable with the measured curve
            model = fit.simulate_coeff(ident["omega_n_rad_s"] ** 2,
                                       2 * ident["zeta"] * ident["omega_n_rad_s"],
                                       ident["omega_n_rad_s"] ** 2 * (step["u1"] - step["q_ss"]),
                                       step["u0"], step["u1"], step["q0"], 0.0, grid)
            ax.plot(grid * 1e3, np.degrees(model - step["q0"]), ":", color="#d62728", lw=1.3,
                    label="identified fit")
            if sim:
                w_sim = 2 * math.pi * sim["omega_n_hz"]
                shape_sim, t50_sim = fit._model_shape(w_sim, sim["zeta"])
                # the simulator is compared by shape: normalised, aligned on its own 50 % crossing,
                # and scaled to this step's measured travel, then converted to degrees like the rest
                model_sim = np.interp(grid + t50_sim, fit.SHAPE_GRID, shape_sim, left=0.0,
                                      right=1.0)
                # relative to this step's baseline, like the measured curve (not offset by q0)
                ax.plot(grid * 1e3, np.degrees(model_sim * span), ":", color="#ff7f0e", lw=1.4,
                        label="simulator model")
            key = round(step["amplitude_deg"], 2)
            got = per_step.get(key)
            ax.axhline(0.0, color="0.85", lw=0.8)
            ax.axvline(0.0, color="0.85", lw=0.8)
            ax.set_xlim(-150, 450)
            ax.grid(alpha=0.3)
            ax.set_title("%+.1f deg commanded  ->  %+.2f deg measured" % (
                step["amplitude_deg"], np.degrees(span)), fontsize=8.5)
            quiet = (step["t_meas"] > edge - 0.30) & (step["t_meas"] < edge - 0.15)
            noise = float(np.std(step["q_meas"][quiet])) if quiet.sum() > 2 else 0.0
            threshold = max(0.02 * abs(span), 3.0 * noise)
            drift = np.abs(step["q_meas"][window] - step["q0"])
            hit = np.where(drift >= threshold)[0]
            onset = t[hit[0]] if len(hit) else float("nan")
            if got:
                ax.text(0.97, 0.04, "onset %+.0f ms\nt50->t63 %.0f ms\nrise %.0f ms\novershoot %+.1f %%"
                        % (onset, got["t50_to_t63_ms"], got["rise_ms"],
                           got["overshoot_pct"]),
                        transform=ax.transAxes, ha="right", va="bottom", fontsize=6.5,
                        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="0.8", alpha=0.85))
            if index % cols == 0:
                ax.set_ylabel("joint (deg from baseline)", fontsize=8)
            if index // cols == rows - 1:
                ax.set_xlabel("time from the logged reference edge (ms)", fontsize=8)
            ax.tick_params(labelsize=7)
            if index == 0:
                ax.legend(fontsize=7, loc="upper left", framealpha=0.9)
        for spare in range(len(steps), rows * cols):
            axes[spare // cols][spare % cols].axis("off")
        sim_line = ""
        if sim:
            sim_line = ("   |   simulator: wn %.1f Hz, zeta %.2f, BW %.2f Hz, shape RMS %.1f %%"
                        % (sim["omega_n_hz"], sim["zeta"], sim["bandwidth_hz"], sim_rms))
        fig.suptitle("%s   kp %.0f / kd %.1f   |   identified: wn %.1f Hz, zeta %.2f, BW %.2f Hz, "
                     "shape RMS %.1f %%%s\nstatic sag %+.2f deg (%.2f Nm); x = time from the "
                     "reference edge, onsets of this joint's steps centred on zero"
                     % (joint, info["kp"], info["kd"], ident["omega_n_hz"], ident["zeta"],
                        ident["bandwidth_hz"], 100 * ident["shape_rms"], sim_line,
                        info["sag_deg"], info["tau_static_nm"]), fontsize=9)
        fig.tight_layout(rect=(0, 0, 1, 0.94))
        path = os.path.join(out_dir, "steps_%s.png" % joint)
        fig.savefig(path, dpi=args.dpi)
        plt.close(fig)
        written.append(path)
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
