#!/usr/bin/env python3
"""Independent structural check of ``fixture.npz``; reads no raw recording and no audit code.

    python3 -B tools/tennis_shadow/replay_data/check_fixture.py

It verifies the schema, dtypes, counts, time causality, delivery order and the recorded inversion,
the residual support rule, and every array checksum stored in the metadata.  Exit status 0 means
the file is self-consistent with the published profile.
"""
from __future__ import annotations

import sys

sys.dont_write_bytecode = True

import argparse
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from fixture_format import SCHEMA, load, validate  # noqa: E402

PROFILE = {
    "delivered_frames": 1862,
    "flight_windows": 34,
    "supported_residual_frames": 1362,
    "policy_reads": 654,
    "donor_arcs_available": 131,
    "donor_arcs_used": 23,
    "interpolated_samples_total": 285,
    "direct_samples_total": 1077,
    "source_id_first": 8568141,
    "source_id_last": 8570426,
    "missing_unique_source_ids": 424,
    "ball_invalid": 7,
    "robot_invalid": 0,
    "inversion_row": 1183,
    "inversion_frame_before": 8569501,
    "inversion_frame_after": 8569500,
}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("fixture", nargs="?", type=Path, default=HERE / "fixture.npz")
    args = parser.parse_args()

    arrays, metadata = load(args.fixture)
    errors = validate(arrays, metadata)

    if metadata.get("schema") != SCHEMA:
        errors.append(f"schema {metadata.get('schema')!r} != {SCHEMA!r}")
    counts = metadata.get("counts", {})
    for key, expected in PROFILE.items():
        if key in ("inversion_row", "inversion_frame_before", "inversion_frame_after",
                   "interpolated_samples_total", "direct_samples_total"):
            continue
        actual = counts.get(key)
        if actual != expected:
            errors.append(f"counts.{key} {actual} != {expected}")

    frame_id = arrays["frame_id"]
    row = PROFILE["inversion_row"]
    inverted = np.flatnonzero(np.diff(frame_id) <= 0) + 1
    if inverted.tolist() != [row]:
        errors.append(f"frame-id inversion rows {inverted.tolist()} != [{row}]")
    elif (int(frame_id[row - 1]) != PROFILE["inversion_frame_before"]
          or int(frame_id[row]) != PROFILE["inversion_frame_after"]):
        errors.append("the inversion does not carry the published frame ids")
    published = metadata.get("order", {}).get("inversions", [])
    if len(published) != 1:
        errors.append(f"order.inversions has {len(published)} entries, expected 1")
    else:
        item = published[0]
        if (int(item.get("index", -1)) != row
                or int(item.get("frame_id_before", -1)) != PROFILE["inversion_frame_before"]
                or int(item.get("frame_id_after", -1)) != PROFILE["inversion_frame_after"]):
            errors.append("order.inversions does not match the published inversion")

    window_id = arrays["window_id"]
    windows = metadata.get("residual", {}).get("windows", [])
    if len(windows) != PROFILE["flight_windows"]:
        errors.append(f"residual.windows has {len(windows)} entries, "
                      f"expected {PROFILE['flight_windows']}")
    for window in windows:
        rows = np.flatnonzero(window_id == int(window["window_id"]))
        if len(rows) != int(window["n_samples"]):
            errors.append(f"window {window['window_id']}: {len(rows)} rows, "
                          f"metadata says {window['n_samples']}")
        elif int(rows[0]) != int(window["row_first"]) or int(rows[-1]) != int(window["row_last"]):
            errors.append(f"window {window['window_id']}: row range does not match metadata")
    if sum(int(window["n_samples"]) for window in windows) != int(
            arrays["residual_supported"].sum()):
        errors.append("window sample total does not match residual_supported")
    if sum(int(window["n_policy_reads"]) for window in windows) != counts.get("policy_reads"):
        errors.append("window read total does not match counts.policy_reads")

    residual_meta = metadata.get("residual", {})
    for key, expected in (("interpolated_samples_total", PROFILE["interpolated_samples_total"]),
                          ("direct_samples_total", PROFILE["direct_samples_total"])):
        if residual_meta.get(key) != expected:
            errors.append(f"residual.{key} {residual_meta.get(key)} != {expected}")
    supported = arrays["residual_supported"]
    residual = arrays["residual_xyz_m"][supported]
    radial_mm = 1e3 * float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
    axis_mm = 1e3 * np.sqrt(np.mean(residual ** 2, axis=0))
    if abs(radial_mm - float(residual_meta.get("radial_rms_mm", -1.0))) > 1e-9:
        errors.append("residual.radial_rms_mm does not match the supported arrays")
    if not np.allclose(axis_mm, residual_meta.get("axis_rms_mm", []), rtol=0.0, atol=1e-9):
        errors.append("residual.axis_rms_mm does not match the supported arrays")

    capture = arrays["capture_s"]
    receipt = arrays["receipt_s"]
    due = arrays["due_s"]
    lag = arrays["lag_s"]
    if errors:
        print(f"FAIL {args.fixture}")
        for error in errors:
            print(f"  {error}")
        return 1

    print(f"OK {args.fixture}")
    print(f"  schema {metadata['schema']}")
    print(f"  {len(capture)} delivered rows, {len(windows)} free-flight windows, "
          f"{int(arrays['residual_supported'].sum())} supported residuals, "
          f"{counts['policy_reads']} policy reads")
    print(f"  capture 0 .. {capture[-1]:.6f} s; receipt {receipt[0]:.6f} .. {receipt[-1]:.6f} s; "
          f"lag {1e3 * lag.min():.3f} .. {1e3 * lag.max():.3f} ms")
    print(f"  inversion row {row}: {frame_id[row - 1]} -> {frame_id[row]}, "
          f"receipt step {1e3 * (receipt[row] - receipt[row - 1]):+.3f} ms, "
          f"due step {1e3 * (due[row] - due[row - 1]):+.3f} ms")
    print("  array checksums match metadata; no ball/robot positions present")
    return 0


if __name__ == "__main__":
    sys.exit(main())
