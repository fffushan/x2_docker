#!/usr/bin/env python3
"""Build the compact mocap replay-scatter fixture for the tennis shadow publisher.

Build-only.  The generated NPZ has no dependency on the raw recording or on the audit scripts; a
runtime consumer needs only numpy and ``fixture.npz``.  The builder reads the five ``mc_jug_*``
takes through the audit experiment's own loader and free-flight segmentation, so the timing trace
and the selected windows are the experiment's, not a reimplementation.

Run (defaults are the workstation paths used for this profile):

    python3 -B tools/tennis_shadow/replay_data/build_fixture.py

The raw data and the audit scripts are an explicit build-only dependency.  Their hashes are
asserted, so a silent change to either stops the build instead of producing a different fixture
under the same name.
"""
from __future__ import annotations

import sys

sys.dont_write_bytecode = True

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from fixture_format import (  # noqa: E402
    ARRAY_DTYPES, ARRAY_KEYS, METADATA_KEY, SCHEMA, array_sha256, load, validate,
)

AUDIT_ROOT = Path.home() / "data/robot234_runs/mocap_stream_audit_20261119"
TARGET_TAKE = 2
DONOR_TAKES = (1, 3, 4, 5)
SEED = 0
EXPECTED_COUNTS = {
    "delivered_frames": 1862,
    "flight_windows": 34,
    "supported_residual_frames": 1362,
    "policy_reads": 654,
    "donor_arcs_available": 131,
}

# Numerical content depends on these files only.  The notes are recorded but not asserted.
EXPECTED_SHA256 = {
    "raw/mc_jug_1/mocap.csv": "d779ed98342d3231a74415f50d7b6860b2f3e6a5f07093f92e3f655fed86b7fe",
    "raw/mc_jug_2/mocap.csv": "7be5f206a015de2102b326d976a30f399b285ee3dcb0d54e613a826d2e4b58ea",
    "raw/mc_jug_3/mocap.csv": "c455093e0b867944933e9298306cb0c0f04b8d987d08fd99782c56b3ae1c9016",
    "raw/mc_jug_4/mocap.csv": "5bca60a4d9c3bf305efb31147ee048dd8c7ffd2085131105db17004bda89eee8",
    "raw/mc_jug_5/mocap.csv": "257fa305d200931cb23988c5e68706e6af8d3b442d0475aea2f050c0e68d1bf5",
    "reproduction/residual_order/compare_order.py":
        "77b01b2b6688f38fc9749efad168d711e75e1e385f2d026528a120c35da02b55",
    "reproduction/validation/stream_store.py":
        "3dadc53637aca6260e31a3ff3eba3824339239dc02123b9f66966a53354753f7",
}
RECORDED_NOTES = {
    "RECORDING-SUMMARY.md":
        "719e4817cf7eeb2014ab9e74a08b1f4b0b7bebf018397c44f8a6b8d49960da3a",
    "reproduction/residual_order/RESULT.md":
        "48cac4360fbe766477a6e0c5b0b9ac28910965d6a5bd36357a0ab9d40bde1c75",
}


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def checked_sha256(path, expected):
    actual = file_sha256(path)
    if actual != expected:
        raise SystemExit(f"{path}: sha256 {actual} does not match the fixture's expected {expected}")
    return actual


def repo_head():
    try:
        result = subprocess.run(
            ["git", "-C", str(HERE.parents[2]), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True,
        )
        return result.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def jsonable(value):
    if isinstance(value, dict):
        return {str(key): jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(item) for item in value]
    if isinstance(value, np.ndarray):
        return jsonable(value.tolist())
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    if isinstance(value, (np.bool_,)):
        return bool(value)
    return value


def load_experiment(audit_root):
    residual_dir = (audit_root / "reproduction/residual_order").resolve()
    validation_dir = (audit_root / "reproduction/validation").resolve()
    script = residual_dir / "compare_order.py"
    if not script.is_file():
        raise SystemExit(f"missing audit experiment {script}")
    sys.path.insert(0, str(residual_dir))
    sys.path.insert(0, str(validation_dir))
    import compare_order  # noqa: E402
    import stream_store  # noqa: E402

    if compare_order.HERE != residual_dir:
        raise SystemExit(f"compare_order.HERE {compare_order.HERE} != {residual_dir}")
    if Path(stream_store.__file__).resolve().parent != validation_dir:
        raise SystemExit(f"stream_store loaded from {stream_store.__file__}, not {validation_dir}")
    return compare_order, stream_store


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--audit-root", type=Path, default=AUDIT_ROOT,
                        help=f"audit run directory (default: {AUDIT_ROOT})")
    parser.add_argument("--out", type=Path, default=HERE / "fixture.npz",
                        help="NPZ output path (default: fixture.npz beside this script)")
    args = parser.parse_args()
    audit_root = args.audit_root.expanduser().resolve()

    hashes = {}
    for relative, expected in EXPECTED_SHA256.items():
        hashes[relative] = checked_sha256(audit_root / relative, expected)
    for relative, expected in RECORDED_NOTES.items():
        path = audit_root / relative
        actual = file_sha256(path)
        if actual != expected:
            print(f"note: {relative} sha256 {actual} differs from the recorded {expected}")
        hashes[relative] = actual

    compare_order, stream_store = load_experiment(audit_root)

    target_frames, target_arcs = compare_order.take(TARGET_TAKE)
    donor_pool = []
    for take in DONOR_TAKES:
        _, arcs = compare_order.take(take)
        for arc_index, arc in enumerate(arcs):
            donor_pool.append({
                "slots": compare_order.grid(arc),
                "residual": arc["res"],
                "take": take,
                "arc": arc_index,
                "fit_rms3_m": float(arc["rms3"]),
            })
    slots = compare_order.history_indices(target_frames, target_arcs)

    if len(slots) != len(target_arcs):
        raise SystemExit(f"history slots {len(slots)} != target arcs {len(target_arcs)}")
    if len(target_frames) != EXPECTED_COUNTS["delivered_frames"]:
        raise SystemExit(f"target rows {len(target_frames)} != {EXPECTED_COUNTS['delivered_frames']}")
    if len(target_arcs) != EXPECTED_COUNTS["flight_windows"]:
        raise SystemExit(f"target arcs {len(target_arcs)} != {EXPECTED_COUNTS['flight_windows']}")
    if len(donor_pool) != EXPECTED_COUNTS["donor_arcs_available"]:
        raise SystemExit(f"donor arcs {len(donor_pool)} != "
                         f"{EXPECTED_COUNTS['donor_arcs_available']}")
    n_samples = sum(len(arc["t"]) for arc in target_arcs)
    n_reads = sum(len(history) for history in slots)
    if n_samples != EXPECTED_COUNTS["supported_residual_frames"]:
        raise SystemExit(f"arc samples {n_samples} != "
                         f"{EXPECTED_COUNTS['supported_residual_frames']}")
    if n_reads != EXPECTED_COUNTS["policy_reads"]:
        raise SystemExit(f"policy reads {n_reads} != {EXPECTED_COUNTS['policy_reads']}")

    n = len(target_frames)
    row_by_motive_ns = {}
    for row, frame in enumerate(target_frames):
        key = int(round(frame.motive_s * 1e9))
        if key in row_by_motive_ns:
            raise SystemExit(f"duplicate motive_s at rows {row_by_motive_ns[key]} and {row}")
        row_by_motive_ns[key] = row

    residual_xyz = np.zeros((n, 3), dtype=np.float64)
    supported = np.zeros(n, dtype=bool)
    window_id = np.full(n, -1, dtype=np.int16)
    windows = []

    # The draw sequence must match compare_order.main exactly, including the unused permutation
    # that advances the generator for the next window.  Without it later donors and offsets differ.
    rng = np.random.default_rng(SEED)
    for window, (arc, history) in enumerate(zip(target_arcs, slots)):
        k = compare_order.grid(arc)
        candidates = [index for index, donor in enumerate(donor_pool)
                      if donor["slots"][-1] >= k[-1]]
        donor_index = int(rng.choice(candidates))
        donor = donor_pool[donor_index]
        donor_slots = donor["slots"]
        donor_residual = donor["residual"]
        q = k + rng.integers(donor_slots[-1] - k[-1] + 1)
        block = np.column_stack([np.interp(q, donor_slots, axis) for axis in donor_residual.T])
        rng.permutation(len(block))  # compare_order.main draws this for the shuffled arm

        rows = []
        for index, motive_s in enumerate(arc["t"]):
            row = row_by_motive_ns[int(round(float(motive_s) * 1e9))]
            if supported[row]:
                raise SystemExit(f"window {window} overlaps row {row}")
            residual_xyz[row] = block[index]
            supported[row] = True
            window_id[row] = window
            rows.append(row)
        if rows != sorted(rows):
            raise SystemExit(f"window {window} rows are not in delivery order")
        windows.append({
            "window_id": window,
            "row_first": int(rows[0]),
            "row_last": int(rows[-1]),
            "n_samples": len(rows),
            "n_policy_reads": len(history),
            "target_slot_first": int(k[0]),
            "target_slot_last": int(k[-1]),
            "target_duration_s": float(arc["t"][-1] - arc["t"][0]),
            "donor_take": int(donor["take"]),
            "donor_arc": int(donor["arc"]),
            "donor_slot_first": int(q[0]),
            "donor_slot_last": int(q[-1]),
            "donor_samples_available": len(donor_slots),
            "donor_fit_rms3_mm": 1e3 * donor["fit_rms3_m"],
            "interpolated_samples": int(np.sum(~np.isin(q, donor_slots))),
        })

    clock = stream_store.clock_convention(target_frames)
    capture_ns = np.asarray(clock["capture_ns"], dtype=np.int64)
    receipt_ns = np.asarray([frame.t_recv_ns for frame in target_frames], dtype=np.int64)
    origin_ns = int(capture_ns.min())
    if origin_ns != int(capture_ns[0]):
        raise SystemExit("the minimum capture time is not the first delivered row")
    capture_s = (capture_ns - origin_ns) / 1e9
    receipt_s = (receipt_ns - origin_ns) / 1e9
    lag_s = (receipt_ns - capture_ns) / 1e9
    due_s = np.maximum.accumulate(receipt_s)

    frame_id = np.asarray([frame.frame_id for frame in target_frames], dtype=np.int64)
    frame_id_rel = (frame_id - frame_id[0]).astype(np.int32)
    ball_valid = np.asarray([frame.ball_valid for frame in target_frames], dtype=bool)
    robot_valid = np.asarray([frame.robot_valid for frame in target_frames], dtype=bool)

    if not np.all(lag_s >= 0):
        raise SystemExit("negative relative lag")
    if not np.all(capture_s >= 0):
        raise SystemExit("negative capture time after the origin shift")
    if abs(float(capture_s[0])) > 1e-12:
        raise SystemExit("capture_s[0] is not zero")
    if not np.all(due_s >= capture_s):
        raise SystemExit("a frame is due before its capture")
    if np.any(residual_xyz[~supported] != 0):
        raise SystemExit("an uncovered residual is non-zero")
    if np.any(supported & ~(ball_valid & robot_valid)):
        raise SystemExit("a supported residual is on an invalid frame")

    id_steps = np.diff(frame_id)
    capture_steps = np.diff(capture_s)
    receipt_steps = np.diff(receipt_s)
    inversion_rows = np.flatnonzero(id_steps <= 0)
    if inversion_rows.tolist() != [1182]:
        raise SystemExit(f"unexpected frame-id inversions at transitions {inversion_rows.tolist()}")
    if np.flatnonzero(capture_steps < -1e-12).tolist() != [1182]:
        raise SystemExit("capture-time inversion does not coincide with the frame-id inversion")
    if np.flatnonzero(receipt_steps < -1e-12).tolist() != [1182]:
        raise SystemExit("receipt-time inversion does not coincide with the frame-id inversion")
    inversion_row = 1183
    if int(frame_id[inversion_row - 1]) != 8569501 or int(frame_id[inversion_row]) != 8569500:
        raise SystemExit("the recorded inversion is not 8569501 -> 8569500")

    source_ids = set(int(value) for value in frame_id)
    source_id_first = int(frame_id[0])
    source_id_last = int(frame_id[-1])
    source_id_range = source_id_last - source_id_first + 1
    target_meta = json.loads((audit_root / "raw/mc_jug_2/meta.json").read_text())

    residual_supported = residual_xyz[supported]
    axis_rms_mm = 1e3 * np.sqrt(np.mean(residual_supported ** 2, axis=0))
    radial_rms_mm = 1e3 * np.sqrt(np.mean(np.sum(residual_supported ** 2, axis=1)))
    max_abs_mm = 1e3 * float(np.max(np.abs(residual_supported)))

    counts = {
        "delivered_frames": n,
        "unique_source_ids": len(source_ids),
        "source_id_first": source_id_first,
        "source_id_last": source_id_last,
        "source_id_range": source_id_range,
        "missing_unique_source_ids": source_id_range - len(source_ids),
        "meta_ids_skipped": int(target_meta["mocap"]["ids_skipped"]),
        "meta_id_gap_pairs": int(target_meta["mocap"]["id_gap_pairs"]),
        "meta_ids_skipped_note": (
            "426 delivered id gaps; the unique missing-id count is 424 because the one "
            "out-of-order pair appears in two gaps."
        ),
        "ball_invalid": int(np.sum(~ball_valid)),
        "robot_invalid": int(np.sum(~robot_valid)),
        "both_valid": int(np.sum(ball_valid & robot_valid)),
        "nonmonotonic_frame_id_steps": int(np.sum(id_steps <= 0)),
        "nonmonotonic_capture_steps": int(np.sum(capture_steps < -1e-12)),
        "nonmonotonic_receipt_steps": int(np.sum(receipt_steps < -1e-12)),
        "flight_windows": len(target_arcs),
        "supported_residual_frames": int(supported.sum()),
        "unsupported_residual_frames": int(n - supported.sum()),
        "policy_reads": n_reads,
        "donor_arcs_available": len(donor_pool),
        "donor_arcs_used": len({(window["donor_take"], window["donor_arc"]) for window in windows}),
    }

    metadata = {
        "schema": SCHEMA,
        "profile": "mc_jug_2 timing + mc_jug_1,3,4,5 ordered free-flight residuals, seed 0",
        "units": {
            "time": "seconds",
            "residual_xyz_m": "metres, motion-capture world frame",
            "frame_id": "integer Motive source frame id",
            "window_id": "index into residual.windows, -1 = no residual support",
        },
        "time_origin": {
            "definition": (
                "t=0 is min_i(capture_ns_i), where capture_ns_i = round(motive_s_i*1e9) + "
                "offset_ns and offset_ns = min_i(t_recv_ns_i - round(motive_s_i*1e9)).  "
                "capture_s and receipt_s/due_s all use this one origin; the clocks are not "
                "zeroed separately."
            ),
            "origin_motive_s": float(target_frames[0].motive_s),
            "origin_robot_clock_ns": origin_ns,
            "first_receipt_s": float(receipt_s[0]),
            "capture_span_s": float(capture_s[-1] - capture_s[0]),
            "receipt_span_s": float(receipt_s[-1] - receipt_s[0]),
            "last_receipt_s": float(receipt_s[-1]),
            "replay_end_s": float(due_s[-1]),
            "lag_min_s": float(lag_s.min()),
            "lag_p50_s": float(np.median(lag_s)),
            "lag_p95_s": float(np.percentile(lag_s, 95)),
            "lag_max_s": float(lag_s.max()),
            "clock_note": (
                "motive_s (Motive uptime) and t_recv_ns (robot CLOCK_MONOTONIC_RAW) share no "
                "origin.  Only the relative lag is identified; the offset is chosen so the "
                "fastest observed delivery has zero lag."
            ),
        },
        "order": {
            "delivery": (
                "Array order is the recorder's callback/file order for mc_jug_2, unchanged.  "
                "Do not sort by receipt_s or frame_id; frame ids normally increase but are "
                "not monotone at the recorded inversion."
            ),
            "inversions": [{
                "index": inversion_row,
                "previous_index": inversion_row - 1,
                "frame_id_before": int(frame_id[inversion_row - 1]),
                "frame_id_after": int(frame_id[inversion_row]),
                "frame_id_step": int(frame_id[inversion_row] - frame_id[inversion_row - 1]),
                "capture_step_s": float(capture_s[inversion_row] - capture_s[inversion_row - 1]),
                "receipt_step_s": float(receipt_s[inversion_row] - receipt_s[inversion_row - 1]),
                "scheduled_extra_lag_s": float(due_s[inversion_row] - receipt_s[inversion_row]),
                "note": (
                    "The later callback carries the older frame.  A controller store that "
                    "requires a strictly newer frame_id or receipt stamp will reject it.  "
                    "due_s holds the previous receipt at this row, so a monotone scheduler "
                    "still emits the events in the recorded order."
                ),
            }],
        },
        "residual": {
            "method": (
                "For each mc_jug_2 free-flight window, take one contiguous residual section "
                "from an accepted free-flight arc of mc_jug_1,3,4,5.  Donor choice is by "
                "duration eligibility only; physical source-time spacing is preserved; no "
                "stretching, amplitude scaling or speed matching.  Linear interpolation is "
                "used only where a target slot q falls inside the donor arc but has no donor "
                "measurement at that slot."
            ),
            "seed": SEED,
            "donor_takes": list(DONOR_TAKES),
            "frame": "motion-capture world frame",
            "units": "metres",
            "sign": "residual = measured_position - ballistic_fit; add it to the base position",
            "slots": (
                "Window slot indices are 120 Hz source-frame offsets, not sample counts.  A gap "
                "is a source frame that was not delivered, so donor_slot_last can exceed "
                "donor_samples_available and target_slot_last can exceed n_samples."
            ),
            "interpolated_samples_total": sum(
                window["interpolated_samples"] for window in windows),
            "direct_samples_total": sum(
                window["n_samples"] - window["interpolated_samples"] for window in windows),
            "support_rule": (
                "residual_supported is true exactly for the 1362 samples in the 34 mc_jug_2 "
                "free-flight windows.  Every other delivered row, including contact and invalid "
                "rows, has residual_xyz_m=[0,0,0] and residual_supported=false.  "
                "Zero is a defined no-contribution placeholder, not a measured zero error."
            ),
            "radial_rms_mm": float(radial_rms_mm),
            "axis_rms_mm": [float(value) for value in axis_rms_mm],
            "max_abs_mm": float(max_abs_mm),
            "windows": windows,
        },
        "counts": counts,
        "source": {
            "target": {
                "take": "mc_jug_2",
                "role": "timing, frame ids, valid flags, free-flight window selection",
                "file": "raw/mc_jug_2/mocap.csv",
                "sha256": hashes["raw/mc_jug_2/mocap.csv"],
                "meta_file": "raw/mc_jug_2/meta.json",
                "meta_sha256": file_sha256(audit_root / "raw/mc_jug_2/meta.json"),
                "meta": {
                    "frames": int(target_meta["mocap"]["frames"]),
                    "bad": int(target_meta["mocap"]["bad"]),
                    "frame_id_first": int(target_meta["mocap"]["frame_id_first"]),
                    "frame_id_last": int(target_meta["mocap"]["frame_id_last"]),
                    "id_gap_pairs": int(target_meta["mocap"]["id_gap_pairs"]),
                    "ids_skipped": int(target_meta["mocap"]["ids_skipped"]),
                    "duration_s": float(target_meta["duration_s"]),
                },
            },
            "donors": [{
                "take": f"mc_jug_{take}",
                "role": "residual donor; no positions packaged",
                "file": f"raw/mc_jug_{take}/mocap.csv",
                "sha256": hashes[f"raw/mc_jug_{take}/mocap.csv"],
            } for take in DONOR_TAKES],
            "recording_summary": {
                "file": "RECORDING-SUMMARY.md",
                "sha256": hashes["RECORDING-SUMMARY.md"],
            },
        },
        "experiment": {
            "directory": "reproduction/residual_order",
            "script": "compare_order.py",
            "script_sha256": hashes["reproduction/residual_order/compare_order.py"],
            "result": "RESULT.md",
            "result_sha256": hashes["reproduction/residual_order/RESULT.md"],
            "stream_store": "reproduction/validation/stream_store.py",
            "stream_store_sha256": hashes["reproduction/validation/stream_store.py"],
            "window_rule": (
                "history_indices: policy reads with three samples whose slots all lie in one "
                "accepted mc_jug_2 arc, excluding tail reads after the last receipt."
            ),
            "donor_rule": (
                "one contiguous section of an accepted free-flight arc from mc_jug_1,3,4,5; "
                "donor eligible only if its source-duration covers the target window."
            ),
            "rng_consumption": (
                "Per window: rng.choice(candidates), rng.integers(offset), then "
                "rng.permutation(len(block)).  The permutation is unused by the ordered arm "
                "but is drawn because compare_order.main draws it for the shuffled arm."
            ),
        },
        "packaging": {
            "contains_ball_positions": False,
            "contains_robot_positions": False,
            "contains_donor_arc_arrays": False,
            "runtime_file_dependencies": ["fixture.npz"],
            "raw_recording_path_required_at_runtime": False,
            "source_paths_are_provenance_only": True,
            "build_only_dependencies": [
                "numpy",
                "raw/mc_jug_{1,2,3,4,5}/mocap.csv",
                "reproduction/residual_order/compare_order.py",
                "reproduction/validation/stream_store.py",
            ],
        },
        "repo_head_at_build": repo_head(),
        "limitations": [
            "This first profile replays scatter by trace time, not by the consumer's live contact "
            "phase.  A residual block is attached to a fixed mc_jug_2 free-flight window and "
            "applied at that row's capture_s, whether or not the playback ball is in contact.",
            "Residual support is only the 34 selected free-flight windows.  Contact and invalid rows "
            "receive zero; absent source ids are not rows.  Zero outside support is a placeholder, "
            "not a claim that the tracker was exact there.",
            "The residual is the per-arc ballistic-fit scatter from other takes.  It carries no "
            "absolute bias and no capture-to-receipt latency; the per-arc fit removes a constant "
            "and a linear component.",
            "mc_jug_2 supplied timing, frame ids and window selection only.  It is not a second "
            "blind holdout; it was inspected in the prior experiment.",
            "No absolute capture-to-receipt latency is identified.  All times are relative to "
            "the causal origin in time_origin.",
            "No mocap-world to simulator or robot transform is packaged.  The consumer must "
            "express its base trajectory in the same motion-capture world frame as the residual.",
            "The fixture is a research prototype.  It is not wired into the publisher, the "
            "controller or the harness defaults.",
        ],
    }

    arrays = {
        "capture_s": capture_s,
        "receipt_s": receipt_s,
        "due_s": due_s,
        "lag_s": lag_s,
        "frame_id": frame_id,
        "frame_id_rel": frame_id_rel,
        "ball_valid": ball_valid,
        "robot_valid": robot_valid,
        "residual_xyz_m": residual_xyz,
        "residual_supported": supported,
        "window_id": window_id,
    }
    arrays = {key: np.ascontiguousarray(value, dtype=ARRAY_DTYPES[key])
              for key, value in arrays.items()}
    metadata["array_sha256"] = {key: array_sha256(arrays[key]) for key in ARRAY_KEYS}

    errors = validate(arrays, metadata)
    if errors:
        raise SystemExit("fixture does not validate before write:\n  " + "\n  ".join(errors))

    args.out.parent.mkdir(parents=True, exist_ok=True)
    metadata_text = json.dumps(jsonable(metadata), indent=2, sort_keys=True)
    np.savez_compressed(args.out, **arrays, **{METADATA_KEY: np.asarray(metadata_text)})

    reloaded, reloaded_metadata = load(args.out)
    errors = validate(reloaded, reloaded_metadata)
    if errors:
        raise SystemExit("written fixture does not re-read cleanly:\n  " + "\n  ".join(errors))

    file_hash = file_sha256(args.out)
    (args.out.parent / "SHA256SUMS").write_text(f"{file_hash}  {args.out.name}\n")

    print(json.dumps({
        "out": str(args.out),
        "bytes": args.out.stat().st_size,
        "sha256": file_hash,
        "counts": counts,
        "radial_rms_mm": float(radial_rms_mm),
        "lag_ms": {"min": float(lag_s.min() * 1e3),
                   "p50": float(np.median(lag_s) * 1e3),
                   "p95": float(np.percentile(lag_s, 95) * 1e3),
                   "max": float(lag_s.max() * 1e3)},
        "array_sha256": metadata["array_sha256"],
    }, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
