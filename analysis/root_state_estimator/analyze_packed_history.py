#!/usr/bin/env python3
"""Compare the D5 history tokens the hardware estimator can supply with the ones
the trained model actually saw.

The D5 state history has nine rows: the current row plus eight rows 0.02 s apart,
so 0.16 s of history.  The packer stores, for every history row, the position and
velocity difference from the current row, rotated into the current row's yaw
frame (`src/diffusion_numerics.cc`).  A rotation does not change a magnitude, so
the meaningful scalar question is how large those differences are.

* the training side comes from the eight guidance references of a frozen bundle,
  which are real teacher states at 50 Hz: root position, root velocity and the 20
  tracked bodies, in world coordinates;
* the hardware side comes from the offline planar filter on the recorded capture,
  which is the same filter the runtime node runs.

Reported per history offset: the p50, p95 and max of |dpos| and |dvel|, and the
inflation factor of the hardware side against the training side.  A factor near
or below one means the estimator's short-horizon differences stay inside the
range the model was trained on.

    python3 analyze_packed_history.py \
      --references ../../config/rl_model/vgk8-baseline/references \
      --streams ../../../../orchestration/level1-root-state-estimator-20261011/streams.npz \
      --out ../../../../orchestration/level2-root-state-packaging-20261011
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
import sys  # noqa: E402

sys.path.insert(0, str(HERE))

HISTORY_ROWS = 8          # kStateHistoryRows - 1: the current row is zero by construction
CONTROL_HZ = 50.0


def packed_magnitudes(p: np.ndarray, v: np.ndarray, *, stride_s: float = 0.02) -> dict:
    """|dpos| and |dvel| per history offset, as the packer would store them.

    `p` and `v` are sampled on a uniform `1/stride_s` grid.  Returns arrays of
    shape (n_samples, HISTORY_ROWS) for the eight past rows, nearest past row
    first (offset 1 = 0.02 s back).
    """
    n = p.shape[0]
    if n <= HISTORY_ROWS:
        raise ValueError("not enough samples")
    dpos = np.zeros((n - HISTORY_ROWS, HISTORY_ROWS))
    dvel = np.zeros((n - HISTORY_ROWS, HISTORY_ROWS))
    for offset in range(1, HISTORY_ROWS + 1):
        cur = slice(HISTORY_ROWS, n)
        past = slice(HISTORY_ROWS - offset, n - offset)
        dpos[:, offset - 1] = np.linalg.norm(p[cur] - p[past], axis=1)
        dvel[:, offset - 1] = np.linalg.norm(v[cur] - v[past], axis=1)
    return {"dpos": dpos, "dvel": dvel}


def stats_by_offset(packed: dict) -> dict:
    out = {}
    for key, arr in packed.items():
        out[key] = [
            {
                "offset_s": round((i + 1) * 0.02, 3),
                "p50": float(np.median(arr[:, i])),
                "p95": float(np.quantile(arr[:, i], 0.95)),
                "max": float(arr[:, i].max()),
                "samples": int(arr.shape[0]),
            }
            for i in range(arr.shape[1])
        ]
    return out


def training_reference(paths: list[Path]) -> dict:
    """Pool the eight guidance references into one training-side distribution."""
    pooled = {"dpos": [], "dvel": []}
    per_member = {}
    for path in paths:
        ref = json.loads(path.read_text())
        frames = ref["frames"]
        p = np.array([f["root_position"] for f in frames], dtype=float)
        v = np.array([f["root_linear_velocity"] for f in frames], dtype=float)
        if len(frames) <= HISTORY_ROWS:
            continue
        packed = packed_magnitudes(p, v)
        per_member[ref["member_id"]] = {
            "frames": len(frames),
            "duration_s": round((len(frames) - 1) / CONTROL_HZ, 2),
            **stats_by_offset(packed),
        }
        pooled["dpos"].append(packed["dpos"])
        pooled["dvel"].append(packed["dvel"])
    pooled = {k: np.vstack(v) for k, v in pooled.items()}
    return {"pooled": stats_by_offset(pooled), "members": per_member,
            "samples": int(pooled["dpos"].shape[0])}


def estimator_side(streams_path: Path, *, sigma_acc: float, lever_arm: tuple[float, float, float],
                   rest_end_s: float, motion_end_s: float) -> dict:
    """Run the offline filter and compute the same quantities per phase."""
    import validate_level1 as v1

    streams = dict(np.load(streams_path))
    res, _params = v1.run_case(streams, sigma_acc=sigma_acc, lever_arm=lever_arm)
    t, x = res.t, res.x

    # Resample the filter's own time base onto the 50 Hz control grid.
    n = int((t[-1] - t[0]) * CONTROL_HZ)
    grid = t[0] + np.arange(n) / CONTROL_HZ
    p = np.column_stack([np.interp(grid, t, x[:, 0]), np.interp(grid, t, x[:, 1])])
    v = np.column_stack([np.interp(grid, t, x[:, 2]), np.interp(grid, t, x[:, 3])])
    packed = packed_magnitudes(p, v)

    # The packed quantity is defined over the rows ending at the current grid sample.
    end_times = grid[HISTORY_ROWS:]
    phases = {
        "rest_start": end_times < rest_end_s,
        "motion": (end_times >= rest_end_s) & (end_times < motion_end_s),
        "rest_end": end_times >= motion_end_s,
        "all": np.ones_like(end_times, dtype=bool),
    }
    out = {}
    for name, mask in phases.items():
        if not mask.any():
            continue
        out[name] = {
            "samples": int(mask.sum()),
            "window_s": [float(end_times[mask].min()), float(end_times[mask].max())],
            **stats_by_offset({k: arr[mask] for k, arr in packed.items()}),
        }
    out["filter"] = {
        "accepted_updates": int(res.accepted.size),
        "gate_rejections": int(res.nis_rejected.size),
        "escapes": int(res.escapes),
        "psi_rad": float(x[-1, 6]),
        "psi_sigma_rad": float(np.sqrt(res.p_diag[-1, 6])),
        "sigma_acc": sigma_acc,
        "lever_arm": list(lever_arm),
    }
    return out


def compare(training: dict, estimator: dict) -> dict:
    """Inflation of the hardware side against the training side, per offset."""
    out = {}
    for phase, body in estimator.items():
        if phase == "filter":
            continue
        rows = {}
        for key in ("dpos", "dvel"):
            rows[key] = [
                {
                    "offset_s": hw["offset_s"],
                    "training_p95": tr["p95"],
                    "hardware_p95": hw["p95"],
                    "inflation_p95": (hw["p95"] / tr["p95"]) if tr["p95"] > 0 else None,
                    "training_max": tr["max"],
                    "hardware_max": hw["max"],
                    "inflation_max": (hw["max"] / tr["max"]) if tr["max"] > 0 else None,
                }
                for hw, tr in zip(body[key], training["pooled"][key])
            ]
        out[phase] = rows
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--references", required=True, help="a bundle's references/ directory")
    ap.add_argument("--streams", required=True, help="streams.npz from the level 1 run")
    ap.add_argument("--out", required=True)
    ap.add_argument("--sigma-acc", type=float, default=0.2)
    ap.add_argument("--lever-arm", type=float, nargs=3, default=(-0.16, 0.08, 0.45))
    ap.add_argument("--rest-end", type=float, default=13.0)
    ap.add_argument("--motion-end", type=float, default=45.0)
    args = ap.parse_args()

    refs = sorted(Path(args.references).glob("vgk*.json"))
    if not refs:
        raise SystemExit(f"no reference files under {args.references}")
    training = training_reference(refs)
    estimator = estimator_side(Path(args.streams), sigma_acc=args.sigma_acc,
                              lever_arm=tuple(args.lever_arm),
                              rest_end_s=args.rest_end, motion_end_s=args.motion_end)
    report = {
        "history_rows": HISTORY_ROWS,
        "history_span_s": HISTORY_ROWS / CONTROL_HZ,
        "training": training,
        "hardware": estimator,
        "inflation": compare(training, estimator),
        "limitations": [
            "The rotation into the current row's yaw frame does not change a magnitude, so "
            "this compares magnitudes only; a yaw error would rotate the stored vector "
            "without changing its length and is measured separately.",
            "The training side is a teacher rollout of the reference motions, not the "
            "reference motion itself.",
            "The hardware side is the offline filter on one capture, which contains short "
            "motion segments; it is not a full tennis motion.",
        ],
    }
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "packed-history-report.json").write_text(json.dumps(report, indent=2) + "\n")

    print(f"training references: {len(refs)} members, {training['samples']} windows")
    for phase, rows in report["inflation"].items():
        print(f"\n== {phase} (n={estimator[phase]['samples']}) ==")
        print(f"{'offset':>7} {'|dpos| train p95':>17} {'hw p95':>9} {'x':>6} "
              f"{'|dvel| train p95':>17} {'hw p95':>9} {'x':>6}")
        for pos, vel in zip(rows["dpos"], rows["dvel"]):
            print(f"{pos['offset_s']:>7.2f} {pos['training_p95']:>17.4f} {pos['hardware_p95']:>9.4f} "
                  f"{pos['inflation_p95']:>6.2f} {vel['training_p95']:>17.4f} "
                  f"{vel['hardware_p95']:>9.4f} {vel['inflation_p95']:>6.2f}")
    print(f"\nwrote {out / 'packed-history-report.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
