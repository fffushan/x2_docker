"""Step 1 time audit: three clocks, sample identity, and refusal semantics.

This is a **time audit only** by default.  It reports what each timestamp measures,
which reads are raw and which are grouped, and how far the two clocks diverge.  It
does **not** compare events, because a physical comparison needs an origin and a
capture time that this lane does not record.

The event section is behind ``--with-events`` and is marked unrepaired.  It is kept
so the earlier numbers stay reproducible, not because it is trusted.

Usage::

  .venv/bin/python tools/closed_loop_replay/compare_contact.py \
      --run-dir ~/data/robot234_runs/20261111T115236Z \
      --replay closed_loop_replay_simball \
      --out-dir ~/data/robot234_runs/20261111T115236Z/step1_time_audit_v2
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import timeline as tl  # noqa: E402
from lane import load_lane  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def git_revision() -> str:
    try:
        return subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=REPO, capture_output=True, text=True, check=True
        ).stdout.strip()
    except Exception:  # pragma: no cover
        return "unknown"


def write_csv(path: Path, rows: list[dict], fieldnames: list[str] | None = None) -> Path:
    if not rows:
        path.write_text("")
        return path
    keys = fieldnames or list(rows[0])
    with path.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    return path


def write_reads_csv(ball, path: Path) -> Path:
    rows = []
    for read in ball.reads():
        rows.append(
            {
                "source_row": read["row"],
                "source_slot": read["slot"],
                "t_row_s": f"{read['t_row']:.6f}",
                "age_s": f"{read['age']:.6f}",
                "t_row_minus_age_s": f"{read['t_row_minus_age']:.6f}",
                "x_m": f"{read['pos_pelvis'][0]:.6f}",
                "y_m": f"{read['pos_pelvis'][1]:.6f}",
                "z_m": f"{read['pos_pelvis'][2]:.6f}",
                "valid": int(read["valid"]),
                "same_coordinate_as_previous_row": int(read["same_coordinate_as_previous_row"]),
                "reject_reason": read["reject"] or "",
                "identity_endpoint": "not a physical capture time",
            }
        )
    return write_csv(path, rows)


def write_groups_csv(groups: list[dict], path: Path) -> Path:
    rows = []
    for i, group in enumerate(groups):
        rows.append(
            {
                "group": i,
                "t_row_minus_age_s": f"{group['t_row_minus_age']:.6f}",
                "spread_s": f"{group['t_row_minus_age_spread_s']:.6f}",
                "age_median_s": f"{group['age_median_s']:.6f}",
                "x_m": f"{group['pos_pelvis'][0]:.6f}",
                "y_m": f"{group['pos_pelvis'][1]:.6f}",
                "z_m": f"{group['pos_pelvis'][2]:.6f}",
                "n_reads": group["n_reads"],
                "source_rows": " ".join(str(r) for r in group["rows"]),
                "source_slots": " ".join(str(s) for s in group["slots"]),
                "identity": group["identity"],
            }
        )
    return write_csv(path, rows)


def plot_audit(lane, ball, clk, npz, pairs_sim, out_path: Path, hw=None, sim=None) -> None:
    """Signal and clock audit.  No world geometry unless a Side is supplied."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = float(lane.t_mono[0])
    panels = 4 if hw is not None else 3
    fig, axes = plt.subplots(panels, 1, figsize=(11, 3 * panels + 1))

    ax = axes[0]
    idx = np.arange(clk.n_states)
    ax.plot(idx, (lane.t_mono[: clk.n_states] - t0) * 1e3, "-", lw=1.2, label="hardware row label")
    ax.plot(idx, idx * clk.sim_step_s * 1e3, "--", lw=1.2, label="simulation elapsed")
    ax.set_ylabel("elapsed [ms]")
    ax.legend(fontsize=7)
    ax.set_title(
        f"label drift at the last state {clk.final_label_drift_s * 1e3:+.1f} ms "
        f"(hardware {clk.hardware_span_s:.4f} s, simulation {clk.sim_span_s:.4f} s)",
        fontsize=9,
    )

    ax = axes[1]
    for slot in range(ball.age.shape[1]):
        ax.plot(lane.t_mono - t0, ball.age[:, slot] * 1e3, ".", ms=2, label=f"slot {slot} age")
    ax.set_ylabel("ball age [ms]")
    ax.legend(fontsize=7, ncol=3)
    ax.set_title("age is measured at the observation build; capture time stays unknown", fontsize=9)

    ax = axes[2]
    names = [str(n) for n in npz["joint_names"]]
    look = {n: i for i, n in enumerate(names)}
    state = pairs_sim["state_index"]
    keep = pairs_sim["valid"]
    for joint in ("right_shoulder_pitch_joint", "right_wrist_yaw_joint"):
        if joint not in look:
            continue
        i = look[joint]
        ax.plot(lane.t_mono - t0, lane.joint_pos[:, i], "-", lw=1.2, label=f"hardware {joint}")
        ax.plot(
            pairs_sim["t_sim_state"][keep],
            np.asarray(npz["sim_joint_pos"], float)[state[keep], i],
            "--",
            lw=1.0,
            label=f"simulation {joint}",
        )
    ax.set_ylabel("joint angle [rad]")
    ax.set_xlabel("elapsed [s] - different clocks, aligned for display only")
    ax.legend(fontsize=7, ncol=2)

    if hw is not None and sim is not None:
        ax = axes[3]
        ax.plot(hw.t_ball - t0, hw.ball_world[:, 2], ".", ms=2, label="ball z (ASSUMED capture time)")
        ax.plot(hw.t_face - t0, hw.face_world[:, 2], "-", lw=1, alpha=0.7, label="bed z (FK)")
        ax.plot(sim.t_ball, sim.ball_world[:, 2], "-", lw=1, label="sim ball z (sim clock)")
        ax.set_ylabel("world z [m]")
        ax.legend(fontsize=7, ncol=2)
        ax.set_title("VISUALISATION ONLY: uses t_row - age as capture time", fontsize=9)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--replay", type=Path, default=Path("closed_loop_replay_simball"))
    parser.add_argument("--out-dir", type=Path, default=None)
    parser.add_argument("--sim-step", type=float, default=None)
    parser.add_argument("--plots", action="store_true")
    parser.add_argument(
        "--visualize-assumed-capture",
        action="store_true",
        help="build world geometry using t_row - age as capture time (visualisation only)",
    )
    args = parser.parse_args(argv)

    run_dir = args.run_dir.expanduser().resolve()
    replay_dir = args.replay if args.replay.is_absolute() else run_dir / args.replay
    out_dir = (args.out_dir or run_dir / "step1_time_audit_v3").expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    lane = load_lane(run_dir)
    npz_path = replay_dir / "trajectories.npz"
    npz = np.load(npz_path)

    problems: list[str] = []
    if not np.allclose(np.asarray(npz["t_mono"], float), lane.t_mono):
        problems.append("the replay's t_mono differs from the lane's")
    if not np.allclose(np.asarray(npz["real_joint_pos"], float), lane.joint_pos):
        problems.append("the replay's recorded joints differ from the lane's")
    if problems:
        print("REFUSING to compare: " + "; ".join(problems))
        return 2

    clk = tl.build_clocks(lane.t_mono, len(lane.t_mono), args.sim_step)
    ball = tl.hardware_ball_samples(lane.t_mono, lane.ball_term)
    pairs_sim = tl.sim_pairs(lane.t_mono, npz["sim_base_pos"], npz["sim_ball_pos"], clk.sim_step_s)

    reads = ball.reads()
    invalid = [r for r in reads if not r["valid"]]
    valid_reads = [r for r in reads if r["valid"]]
    lo, hi = float(lane.t_mono[0]), float(lane.t_mono[-1])
    out_of_range = [r for r in valid_reads if not (lo <= r["t_row_minus_age"] <= hi)]
    reasons: dict[str, int] = {}
    for read in invalid:
        reasons[read["reject"] or "invalid"] = reasons.get(read["reject"] or "invalid", 0) + 1

    audit_path = write_csv(out_dir / "time_audit.csv", tl.signal_table(lane))
    reads_path = write_reads_csv(ball, out_dir / "samples_reads.csv")

    action_age = np.asarray(lane.action_age_us, float) * 1e-6
    summary = {
        "run_dir": str(run_dir),
        "replay": str(replay_dir),
        "clocks": {
            "hardware_row_s": {"span": clk.hardware_span_s, "rows": clk.n_rows},
            "simulation_s": {
                "span": clk.sim_span_s,
                "states": clk.n_states,
                "step": clk.sim_step_s,
                "step_source": clk.sim_step_source,
            },
            "label_drift_final_s": clk.final_label_drift_s,
            "label_drift_at_state": {
                str(i): float(clk.drift_at_state(i))
                for i in (0, 62, 63, 117, 174, clk.n_states - 1)
            },
            "cross_clock_comparison": "refused: no shared origin and no capture-time evidence",
        },
        "ball_reads": {
            "outside_lane_meaning": (
                "arithmetic t_row - age values that fall outside the row interval; "
                "NOT proven captures before the lane start"
            ),
            "raw_slot_reads": len(reads),
            "valid_reads": len(valid_reads),
            "invalid_reads": len(invalid),
            "invalid_by_reason": reasons,
            "valid_but_outside_lane": len(out_of_range),
            "outside_lane_is_not_pre_lane_capture": True,
            "identity": "unresolved: no source sequence or capture stamp is recorded",
            "merged_groups": 0,
            "oldest_raw_slot_age_s": float(np.max(ball.age[ball.valid])) if ball.valid.any() else None,
            "note": "duplicates at one coordinate are kept as separate reads, not merged",
        },
        "timing_diagnostics": {
            "action_age_median_s": float(np.median(action_age)),
            "action_age_max_s": float(np.max(action_age)),
            "interpretation": (
                "action age measures the accepted result at the row; it is not the "
                "observation-build delay and it is not subtracted anywhere"
            ),
        },
        "geometry": "omitted (time audit only)",
        "unknowns": [
            "joint and attitude acquisition time relative to the row timestamp",
            "ball capture time: t_row - age is not it",
            "sample identity: no sequence number or capture stamp is recorded",
            "simulator clock: not saved; reconstructed from the configured step",
            "controller-to-simulator origin relation",
            "mocap capture instant: receipt minus a configured offset, not measured",
        ],
        "minimum_future_fields": [
            "per-slot ball capture_stamp_us and sequence number (exist in the provider, not written)",
            "the observation-build timestamp",
            "the SensorBoard copy timestamp",
            "env.sim.data.time per replay frame",
            "StepRecord.ball_contact per replay frame",
        ],
    }

    hw = sim = None
    if args.visualize_assumed_capture:
        chain = tl.load_chain()
        hw = tl.hardware_side(chain, lane.t_mono, lane.joint_pos, lane.quat_wxyz, ball, npz["joint_names"])
        sim = tl.sim_side(chain, npz, pairs_sim)
        summary["geometry"] = (
            "VISUALISATION ONLY: world geometry uses t_row - age as capture time and is "
            "not a measurement; no ambiguous identity is resolved"
        )

    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")

    if args.plots:
        try:
            plot_audit(lane, ball, clk, npz, pairs_sim, out_dir / "timeline_audit.png", hw, sim)
        except Exception as exc:
            print(f"plot FAILED: {exc}")
            return 4

    provenance = {
        "git_revision": git_revision(),
        "argv": sys.argv,
        "sim_step_used_s": clk.sim_step_s,
        "sim_step_source": clk.sim_step_source,
        "inputs": {
            "samples_csv": {
                "path": str(next(run_dir.glob("samples_*.csv"))),
                "sha256": sha256(next(run_dir.glob("samples_*.csv"))),
            },
            "trajectories_npz": {"path": str(npz_path), "sha256": sha256(npz_path)},
            "manifest": {
                "path": str(next(run_dir.glob("manifest_*.json"))),
                "sha256": sha256(next(run_dir.glob("manifest_*.json"))),
            },
            "chain_json": {"path": str(tl.CHAIN_PATH), "sha256": sha256(tl.CHAIN_PATH)},
        },
        "code": {
            name: {"path": str(path), "sha256": sha256(path)}
            for name, path in {
                "timeline.py": HERE / "timeline.py",
                "contact_events.py": HERE / "contact_events.py",
                "compare_contact.py": HERE / "compare_contact.py",
                "lane.py": HERE / "lane.py",
                "tests/test_timeline_contact.py": HERE / "tests" / "test_timeline_contact.py",
                "racket_orientation.py": tl._RACKET_MODULE,
            }.items()
        },
        "outputs": {},
    }
    outputs = {
        "time_audit_csv": audit_path,
        "samples_reads_csv": reads_path,
        "summary_json": out_dir / "summary.json",
    }
    if args.plots:
        outputs["plot_png"] = out_dir / "timeline_audit.png"
    provenance["outputs"] = {k: {"path": str(v), "sha256": sha256(v)} for k, v in outputs.items()}
    (out_dir / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")

    b = summary["ball_reads"]
    print(f"raw slot reads      {b['raw_slot_reads']}")
    print(f"valid / invalid     {b['valid_reads']} / {b['invalid_reads']}  {b['invalid_by_reason']}")
    print(f"outside the lane    {b['valid_but_outside_lane']}")
    print(f"merged groups       {b['merged_groups']} (identity unresolved)")
    print(f"oldest raw age      {b['oldest_raw_slot_age_s'] * 1e3:.3f} ms")
    print(f"hardware span       {clk.hardware_span_s:.6f} s")
    print(f"simulation span     {clk.sim_span_s:.6f} s  (step {clk.sim_step_s:.6f} s)")
    print(f"label drift (final) {clk.final_label_drift_s * 1e3:+.3f} ms")
    print(f"wrote {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
