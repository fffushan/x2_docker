#!/usr/bin/env python3
"""Measure the G6 live evidence from recorded controller runs.

Reads manifest_*.json, events_*.jsonl and samples_*.csv from the controller's evidence
directory and prints one JSON summary per run.  The numbers here are the first live
measurements of the G6 synchronous manager: the accepted-command cadence, the manager tick
wall time, the sampled action age, the body tilt and the latch that ended the run.

Two different rates must not be confused, and an earlier version of this file did:

* **accepted-command rate** - `inference_seq` increments only inside the manager's
  `command_accepted` branch, so the span of that counter over the window is the number of
  accepted commands.  This is the control cadence.
* **evidence row rate** - a row is written when `NowUs() - last_evidence_us_ >= 20000` is
  evaluated once per 500 Hz control-loop iteration.  The 2.000 ms iteration period quantises
  the row interval to 20 ms (tenth iteration) or 22 ms (eleventh), giving a mean of about
  21.1 ms and a 47.4 Hz row rate.  This is the recording cadence, not the control cadence.

Because the sampler is slower than the command refresh, the recorded `action_age_us` is a
sampled value whose phase drifts: it climbs to about one refresh interval and resets.  Only
its maximum is informative; its median is about half the sampling interval.

Usage:
  python3 analyze.py <run-id> [<run-id> ...]
  python3 analyze.py --auto            # the three vgk8 trials of 2026-10-11

Reads only.  Never writes into the evidence directory.
"""

from __future__ import annotations

import csv
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

EVIDENCE = Path(__file__).resolve().parents[2] / "x2_controller/x2_rl_deploy_controller/logs/hardware_runs"
AUTO_RUNS = ["20261011T032533Z", "20261011T033017Z", "20261011T033145Z"]


def tilt_deg(qw: float, qx: float, qy: float, qz: float) -> float:
    """Angle between the body z axis and world z, from the body quaternion (w, x, y, z)."""
    body_z_world_z = 1.0 - 2.0 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, body_z_world_z))))


def latch_of(events: Path) -> dict | None:
    """The controller latch that ended the run, with its detail and time."""
    for line in events.read_text().splitlines():
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            continue
        if e.get("event") == "latch":
            return {"t_mono": e.get("t_mono") or e.get("t"), "detail": e.get("detail", "")}
    return None


def event_times(events: Path) -> dict[str, float]:
    """Times of the mode/release/startup events that frame the engagement."""
    out: dict[str, float] = {}
    for line in events.read_text().splitlines():
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            continue
        t = e.get("t_mono") or e.get("t")
        if e.get("event") in {"harness_release", "joint_default_complete", "diffusion_startup_preloaded"}:
            out.setdefault(e["event"], t)
        if e.get("event") == "mode" and e.get("detail") == "RL_ACTIVE":
            out.setdefault("rl_active", t)
    return out


def summarise(run: str) -> dict:
    manifest = json.loads((EVIDENCE / f"manifest_{run}.json").read_text())
    policy = manifest.get("diffusion_policy_name", "")
    rows = [
        r
        for r in csv.DictReader((EVIDENCE / f"samples_{run}.csv").open())
        if r["active_policy_identity"] == policy
    ]
    if not rows:
        return {"run": run, "policy": policy, "error": "no rows for the diffusion policy"}

    # Rows are evidence *samples* taken at about 47.4 Hz, not one row per accepted command.
    t = [float(r["t_mono"]) for r in rows]
    gaps = [(b - a) * 1000.0 for a, b in zip(t, t[1:])]
    tilts = [
        tilt_deg(float(r["quat_w"]), float(r["quat_x"]), float(r["quat_y"]), float(r["quat_z"]))
        for r in rows
    ]
    inference = [float(r["inference_ms"]) for r in rows]
    ages = [float(r["action_age_us"]) / 1000.0 for r in rows if float(r["action_age_us"]) >= 0]
    seq = [int(r["inference_seq"]) for r in rows]
    # The counter increments only on an accepted command, so its span over the window is the
    # accepted-command count.  It is NOT a tick-attempt count and NOT the row count.
    tick_rate_hz = (seq[-1] - seq[0]) / (t[-1] - t[0]) if t[-1] > t[0] else 0.0
    events = event_times(EVIDENCE / f"events_{run}.jsonl")
    latch = latch_of(EVIDENCE / f"events_{run}.jsonl")

    first_over: dict[str, float | None] = {}
    for threshold in (20.0, 30.0, 60.0):
        hits = [i for i, v in enumerate(tilts) if v > threshold]
        first_over[f"first_tilt_above_{int(threshold)}deg_s"] = (
            round(t[hits[0]] - t[0], 3) if hits else None
        )

    rl = events.get("rl_active")
    return {
        "run": run,
        "policy": policy,
        "config": manifest.get("config_path"),
        "stop_reason": manifest.get("stop_reason"),
        "latch": latch,
        "release": {
            "harness_release_t_mono": events.get("harness_release"),
            "seconds_after_rl_active": (
                round(events["harness_release"] - rl, 4) if rl and events.get("harness_release") else None
            ),
        },
        "diffusion": {
            "accepted_commands": int(seq[-1] - seq[0]),
            "accepted_command_rate_hz": round(tick_rate_hz, 2),
            "accepted_command_interval_ms": round(1000.0 * (t[-1] - t[0]) / (seq[-1] - seq[0]), 4),
            "ownership_seconds": round(t[-1] - t[0], 3),
            "ownership_start_t_mono": t[0],
            "evidence_rows": len(rows),
            "evidence_row_rate_hz": round(1000.0 / statistics.mean(gaps), 2),
            "evidence_row_interval_ms": {
                "mean": round(statistics.mean(gaps), 3),
                "median": round(statistics.median(gaps), 3),
                "p99": round(sorted(gaps)[int(0.99 * len(gaps)) - 1], 3),
                "max": round(max(gaps), 3),
                "mode_20ms": sum(1 for g in gaps if abs(g - 20.0) < 0.05),
                "mode_22ms": sum(1 for g in gaps if abs(g - 22.0) < 0.05),
            },
            "manager_tick_ms": {
                "median": round(statistics.median(inference), 3),
                "p99": round(sorted(inference)[int(0.99 * len(inference)) - 1], 3),
                "max": round(max(inference), 3),
            },
            "sampled_action_age_ms": {
                "median": round(statistics.median(ages), 3),
                "p99": round(sorted(ages)[int(0.99 * len(ages)) - 1], 3),
                "max": round(max(ages), 3),
            },
        },
        "attitude_deg": {
            "start": round(tilts[0], 2),
            "median": round(statistics.median(tilts), 2),
            "max": round(max(tilts), 2),
            "end": round(tilts[-1], 2),
            **first_over,
        },
        "recorded_columns": {
            "action_source_present": any(
                abs(float(rows[len(rows) // 2][f"act{i}"])) > 0.0 for i in range(31)
            ),
            "gains_present": any(
                abs(float(rows[len(rows) // 2][f"kp{i}"])) > 0.0 for i in range(31)
            ),
            "observation_live_channels": sum(
                1
                for j in range(102)
                if max(float(r[f"obs{j}"]) for r in rows) - min(float(r[f"obs{j}"]) for r in rows)
                > 1e-9
            ),
        },
        "generation_counts": dict(Counter(r["engagement_generation"] for r in rows)),
    }


def main(argv: list[str]) -> int:
    runs = AUTO_RUNS if (not argv or argv[0] == "--auto") else argv
    out = [summarise(r) for r in runs]
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
