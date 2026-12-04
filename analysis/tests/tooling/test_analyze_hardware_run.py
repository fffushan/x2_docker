#!/usr/bin/env python3
"""Offline regression tests for policy contract lookup in the hardware-run analyzer."""
import csv
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
ANALYZER = ROOT / "analysis" / "tools" / "analyze_hardware_run.py"


def load_analyzer():
    spec = importlib.util.spec_from_file_location("analyze_hardware_run", ANALYZER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_v2_fixture(directory):
    fields = [
        "t_wall", "t_mono", "state", "sensor_age_us", "action_age_us", "inference_ms",
        "inference_seq", "active_policy_identity", "engagement_generation",
        "true_observation_width", "quat_w", "quat_x", "quat_y", "quat_z",
        "ang_vel_x", "ang_vel_y", "ang_vel_z", "time_step",
    ]
    fields += [prefix + str(i) for prefix in ("pos", "vel", "eff", "tgt", "obs", "act")
               for i in range(31 if prefix != "obs" else 164)]
    rows = []
    for seq in (1, 2):
        row = {name: "0" for name in fields}
        row.update({
            "t_wall": "2026-01-01T00:00:00Z", "t_mono": str(seq), "state": "OBSERVE_ONLY",
            "sensor_age_us": "1000", "action_age_us": "1000", "inference_ms": "1.0",
            "inference_seq": str(seq), "active_policy_identity": "gravity-anchor",
            "engagement_generation": "1", "true_observation_width": "161", "quat_w": "1",
            "time_step": "0.02",
        })
        # Nonzero padding proves the analyzer reads only the true active width.
        for i in range(161):
            row["obs" + str(i)] = "0.5"
        for i in range(161, 164):
            row["obs" + str(i)] = "999"
        rows.append(row)
    samples = directory / "samples_fixture.csv"
    with samples.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    manifest = directory / "manifest_fixture.json"
    manifest.write_text(json.dumps({"policy_contracts": [{
        "name": "gravity-anchor", "family": "tracking", "mode": "named", "obs_width": 161,
        "terms": [
            {"name": "command", "offset": 0, "width": 3, "scale": 1.0},
            {"name": "joint_pos", "offset": 3, "width": 31, "scale": 1.0},
        ],
    }]}), encoding="utf-8")
    return samples


def test_declared_layout_compatibility(analyzer):
    explicit = {"terms": [{"name": "explicit", "offset": 0, "width": 1, "scale": 1}]}
    identity_contract = {"identity": "legacy-lane", "name": "ignored-name", "terms": []}
    legacy_tracking = {"name": "legacy-local-tracking", "family": "tracking", "mode": "legacy", "terms": []}
    legacy_vendor = {"name": "legacy-vendor-tracking", "family": "vendor_tracking", "mode": "legacy", "terms": []}
    layouts = analyzer.declared_layouts({
        "observation_layouts": {"tracking": explicit, "discarded": "not-a-contract"},
        "policy_contracts": [
            identity_contract, legacy_tracking, legacy_vendor,
            {"name": 17}, {"identity": ["bad"]}, None, "bad-entry",
            {"name": "bad-family", "mode": "legacy", "family": [], "terms": []},
        ],
    })
    assert layouts["tracking"] is explicit  # explicit declarations win over aliases
    assert layouts["legacy-lane"] is identity_contract  # legacy identity-keyed input remains valid
    assert "ignored-name" not in layouts  # an explicit identity wins over a second name field
    assert layouts["legacy-local-tracking"] is legacy_tracking
    assert layouts["legacy-vendor-tracking"] is legacy_vendor
    assert layouts["vendor_tracking"] is legacy_vendor  # actual legacy sample lane name
    assert "discarded" not in layouts
    assert layouts["bad-family"]["terms"] == []  # malformed family cannot create a lane alias
    assert analyzer.declared_layouts({"policy_contracts": {"bad": "shape"}}) == {}
    assert analyzer.declared_layouts(None) == {}


def test_actual_emitted_named_contract(analyzer):
    with tempfile.TemporaryDirectory(prefix="x2-analyzer-contract-") as tmp:
        samples = write_v2_fixture(Path(tmp))
        result = subprocess.run(
            [sys.executable, str(ANALYZER), str(samples)],
            text=True, capture_output=True, check=False,
        )
        assert result.returncode == 0, result.stderr + "\n" + result.stdout
        assert "`gravity-anchor`, 161, 2; 2 declared terms" in result.stdout
        assert "no declared term layouts" not in result.stdout
        assert "max |value| 0.500" in result.stdout


def main():
    analyzer = load_analyzer()
    test_declared_layout_compatibility(analyzer)
    test_actual_emitted_named_contract(analyzer)
    print("analyzer contract fixtures: all passed")


if __name__ == "__main__":
    main()
