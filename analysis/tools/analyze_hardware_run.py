#!/usr/bin/env python3
"""analyze_hardware_run.py — turn a controller evidence run into a go/no-go table.

Reads the files hardware_runtime writes (see evidence_log.h):
  samples_<run>.csv   one row per recorded cycle, joint/observation actions flattened
  manifest_<run>.json run facts (config, policy, native profile provenance, stop reason)
  events_<run>.jsonl  structured events (startup, mode changes, latches)

The runtime records one sample per inference, so a 2500-entry ring is roughly 50 s of
observe-only time; this tool reports what that window contains. It is read-only and needs
no ROS: run it wherever the evidence directory was copied to.

Usage:
  analyze_hardware_run.py <run-dir-or-csv> [--out report.md] [--interval-ms 20]
                          [--sensor-timeout-ms 200] [--expect-joints 31]
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys


def find_inputs(target):
    """Accept a run directory, a samples CSV, or bare file names."""
    if os.path.isdir(target):
        files = sorted(os.listdir(target))
        samples = next((f for f in files if f.startswith("samples_") and f.endswith(".csv")), None)
        if not samples:
            sys.exit("error: no samples_*.csv in %s" % target)
        manifest = next((f for f in files if f.startswith("manifest_") and f.endswith(".json")), None)
        events = next((f for f in files if f.startswith("events_") and f.endswith(".jsonl")), None)
        return (
            os.path.join(target, samples),
            os.path.join(target, manifest) if manifest else None,
            os.path.join(target, events) if events else None,
        )
    if not os.path.isfile(target):
        sys.exit("error: %s is neither a directory nor a file" % target)
    base = os.path.dirname(os.path.abspath(target))
    run = os.path.basename(target)[len("samples_"):-len(".csv")]
    manifest = os.path.join(base, "manifest_%s.json" % run)
    events = os.path.join(base, "events_%s.jsonl" % run)
    return target, manifest if os.path.isfile(manifest) else None, events if os.path.isfile(events) else None


def load_rows(path):
    with open(path, newline="") as fh:
        reader = csv.DictReader(fh)
        rows = [row for row in reader]
        return reader.fieldnames or [], rows


def columns(header, prefix):
    """Column indices for a flattened block, in file order (pos0..posN, obs0..obsN)."""
    return [name for name in header if name.startswith(prefix) and name[len(prefix):].isdigit()]


def series(rows, names):
    out = []
    for name in names:
        col = []
        for row in rows:
            try:
                col.append(float(row[name]))
            except (TypeError, ValueError):
                col.append(float("nan"))
        out.append(col)
    return out


def finite_stats(values):
    good = [v for v in values if math.isfinite(v)]
    if not good:
        return None
    return {
        "n": len(good),
        "min": min(good),
        "max": max(good),
        "mean": statistics.fmean(good),
        "p50": statistics.median(good),
        "p95": percentile(good, 0.95),
        "p99": percentile(good, 0.99),
    }


def percentile(values, q):
    ordered = sorted(values)
    if not ordered:
        return float("nan")
    idx = min(len(ordered) - 1, max(0, int(round(q * (len(ordered) - 1)))))
    return ordered[idx]


def declared_layouts(manifest):
    """Return active-policy identity -> contract declarations from current and legacy manifests."""
    if not isinstance(manifest, dict):
        return {}
    explicit = manifest.get("observation_layouts", {})
    layouts = dict(explicit) if isinstance(explicit, dict) else {}
    contracts = manifest.get("policy_contracts", [])
    if not isinstance(contracts, list):
        contracts = []
    for contract in contracts:
        if not isinstance(contract, dict):
            continue
        # Current LoadedPolicyJson emits name; identity was used by an earlier manifest
        # shape. Prefer an explicitly supplied identity when both are present.
        identity = contract.get("identity")
        has_explicit_identity = isinstance(identity, str) and bool(identity)
        if not has_explicit_identity:
            identity = contract.get("name")
        if not isinstance(identity, str) or not identity:
            continue
        layouts.setdefault(identity, contract)

        # Legacy samples use the runtime lane names while legacy LoadedPolicyJson records
        # use their resolved policy names. This alias comes from family/mode, not width.
        family = contract.get("family")
        if contract.get("mode") == "legacy" and not has_explicit_identity and isinstance(family, str):
            lane = {"velocity": "standing", "tracking": "tracking",
                    "vendor_tracking": "vendor_tracking"}.get(family)
            if lane:
                layouts.setdefault(lane, contract)
    return {key: value for key, value in layouts.items() if isinstance(value, dict)}


def sample_contracts(rows, obs_column_count):
    """Read v2 identity/true-width columns; legacy records retain their stored width."""
    grouped = {}
    has_v2 = all("true_observation_width" in row and "active_policy_identity" in row for row in rows)
    for row in rows:
        identity = row.get("active_policy_identity", "") if has_v2 else "legacy"
        try:
            width = int(row["true_observation_width"]) if has_v2 else obs_column_count
        except (TypeError, ValueError):
            width = -1
        grouped[(identity or "unknown", width)] = grouped.get((identity or "unknown", width), 0) + 1
    return has_v2, grouped


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", help="run directory, samples_*.csv, or the CSV path")
    ap.add_argument("--out", default="", help="also write the report here")
    ap.add_argument("--interval-ms", type=float, default=20.0,
                    help="policy interval the inference must fit in (default 20 ms = 50 Hz)")
    ap.add_argument("--sensor-timeout-ms", type=float, default=200.0,
                    help="configured sensor watchdog (default 200 ms)")
    ap.add_argument("--expect-joints", type=int, default=31)
    args = ap.parse_args()

    samples, manifest_path, events_path = find_inputs(args.target)
    header, rows = load_rows(samples)
    if not rows:
        sys.exit("error: %s has no data rows" % samples)

    manifest = {}
    if manifest_path:
        try:
            manifest = json.load(open(manifest_path))
        except (OSError, ValueError) as exc:
            print("warning: cannot read %s: %s" % (manifest_path, exc), file=sys.stderr)

    events = []
    if events_path:
        with open(events_path) as fh:
            for line in fh:
                line = line.strip()
                if line:
                    events.append(line)

    pos_names = columns(header, "pos")
    vel_names = columns(header, "vel")
    eff_names = columns(header, "eff")
    tgt_names = columns(header, "tgt")
    obs_names = columns(header, "obs")
    # Raw policy action: act* when the run recorded it. Older/legacy CSVs (and any run
    # written before the width fix) can lack the act block entirely -- see the header note
    # below -- in which case the published command (pub*, the same action after the
    # pipeline) is the closest column that exists. Report which one was used instead of
    # printing a NaN that looks like a controller fault.
    act_names = columns(header, "act")
    act_source = "act"
    if not act_names:
        act_names = columns(header, "pub")
        act_source = "pub"
    n_joints = len(pos_names)

    notes = []       # ATTENTION lines
    failures = []    # hard failures

    # --- schema ------------------------------------------------------------------------
    # The evidence header must describe every field of every row. It is derived from this
    # file only (the writer now fixes the width from the whole ring), so a mismatch means
    # the CSV is truncated or was written by an older controller: extra unnamed fields are
    # silently dropped by DictReader and any 'act'/'pub' reading would be off by that much.
    unnamed = sum(1 for r in rows if r.get(None))

    # --- cadence -----------------------------------------------------------------------
    t_mono = [float(r["t_mono"]) for r in rows]
    dts = [(t_mono[i + 1] - t_mono[i]) * 1000.0 for i in range(len(t_mono) - 1)]
    span = t_mono[-1] - t_mono[0]
    dt_stats = finite_stats(dts) if dts else None
    implied_hz = (len(rows) - 1) / span if span > 0 else float("nan")
    stalls = [d for d in dts if d > 2.0 * args.interval_ms]

    # --- inference ---------------------------------------------------------------------
    inf = finite_stats([float(r["inference_ms"]) for r in rows])
    overruns = [v for v in (float(r["inference_ms"]) for r in rows) if v > args.interval_ms]

    # --- sensor freshness --------------------------------------------------------------
    # sensor_age_us is microseconds; the watchdog threshold is configured in milliseconds.
    watchdog_us = args.sensor_timeout_ms * 1000.0
    age_us = finite_stats([float(r["sensor_age_us"]) for r in rows])
    sensor_stalls = [v for v in (float(r["sensor_age_us"]) for r in rows) if v > watchdog_us]

    # --- observations ------------------------------------------------------------------
    # v2 stores a fixed padded CSV block but records identity and actual contract width for
    # every sample. Padding is storage only, so inspect no value beyond each sample's width.
    has_v2, contracts = sample_contracts(rows, len(obs_names))
    layouts = declared_layouts(manifest)
    invalid_widths = [(identity, width) for identity, width in contracts
                      if width < 0 or width > len(obs_names)]
    obs_flat = []
    for row in rows:
        try:
            width = int(row["true_observation_width"]) if has_v2 else len(obs_names)
        except (TypeError, ValueError):
            width = 0
        for name in obs_names[:max(0, min(width, len(obs_names)))]:
            try:
                obs_flat.append(float(row[name]))
            except (TypeError, ValueError):
                obs_flat.append(float("nan"))
    obs_nonfinite = sum(1 for v in obs_flat if not math.isfinite(v))
    obs_abs_max = max((abs(v) for v in obs_flat if math.isfinite(v)), default=float("nan"))
    # The old evidence format had no identity/layout declaration; retain only its known
    # standing 102 gravity interpretation. Never call a new 161/164/167 contract tracking
    # merely because its padded CSV width happens to equal an old layout.
    grav_norms = []
    if not has_v2 and len(obs_names) == 102:
        obs_cols = series(rows, obs_names)
        for i in range(len(rows)):
            gx, gy, gz = (obs_cols[3][i], obs_cols[4][i], obs_cols[5][i])
            if all(math.isfinite(v) for v in (gx, gy, gz)):
                grav_norms.append(math.sqrt(gx * gx + gy * gy + gz * gz))
    grav = finite_stats(grav_norms)

    # --- actions and targets -----------------------------------------------------------
    act_cols = series(rows, act_names)
    act_abs = max((abs(v) for col in act_cols for v in col if math.isfinite(v)), default=float("nan"))
    tgt_cols = series(rows, tgt_names)
    pos_cols = series(rows, pos_names)
    travel = []
    worst_joint = -1
    worst_travel = 0.0
    if tgt_cols and pos_cols and len(tgt_cols) == len(pos_cols):
        for j in range(len(tgt_cols)):
            deltas = [abs(t - p) for t, p in zip(tgt_cols[j], pos_cols[j])
                      if math.isfinite(t) and math.isfinite(p)]
            if deltas:
                m = max(deltas)
                travel.append(m)
                if m > worst_travel:
                    worst_travel, worst_joint = m, j

    # --- quaternion / gyro -------------------------------------------------------------
    quat_norms = []
    for r in rows:
        try:
            q = [float(r[k]) for k in ("quat_w", "quat_x", "quat_y", "quat_z")]
        except (KeyError, ValueError):
            break
        if all(math.isfinite(v) for v in q):
            quat_norms.append(math.sqrt(sum(v * v for v in q)))
    quat = finite_stats(quat_norms)
    gyro = finite_stats([float(r[k]) for r in rows for k in ("ang_vel_x", "ang_vel_y", "ang_vel_z")]) \
        if "ang_vel_x" in header else None

    # --- joint state -------------------------------------------------------------------
    vel_abs = max((abs(v) for col in series(rows, vel_names) for v in col if math.isfinite(v)), default=float("nan"))
    eff_abs = max((abs(v) for col in series(rows, eff_names) for v in col if math.isfinite(v)), default=float("nan"))

    # --- verdicts ----------------------------------------------------------------------
    if unnamed:
        notes.append("%d of %d rows carry unnamed trailing fields (header/row width mismatch: "
                     "the CSV cannot be read column-for-column; missing action columns present "
                     "in the data are ignored)" % (unnamed, len(rows)))
    if not act_names:
        notes.append("no action columns (act* or pub*) in this CSV: the action line below is empty")
    if n_joints != args.expect_joints:
        failures.append("recorded %d joints, expected %d" % (n_joints, args.expect_joints))
    if invalid_widths:
        failures.append("declared true observation width exceeds CSV storage: " +
                        ", ".join("%s=%s" % pair for pair in invalid_widths))
    if not has_v2 and len(obs_names) not in (102, 164):
        notes.append("legacy evidence observation width is %d; no layout declaration is available" % len(obs_names))
    if has_v2 and not layouts:
        notes.append("v2 per-sample policy identity/width is present, but this manifest has no declared term layouts")
    if obs_nonfinite:
        failures.append("%d non-finite observation values" % obs_nonfinite)
    if grav and not (0.999 <= grav["min"] and grav["max"] <= 1.001):
        failures.append("projected gravity norm %.4f..%.4f is not ~1 (IMU frame/convention)" % (grav["min"], grav["max"]))
    if quat and not (0.99 <= quat["min"] and quat["max"] <= 1.01):
        notes.append("quaternion norm %.4f..%.4f is not ~1" % (quat["min"], quat["max"]))
    if inf and inf["max"] > args.interval_ms:
        failures.append("inference max %.2f ms exceeds the %.1f ms policy interval" % (inf["max"], args.interval_ms))
    elif inf and inf["p95"] > 0.5 * args.interval_ms:
        notes.append("inference p95 %.2f ms uses more than half the %.1f ms interval"
                     % (inf["p95"], args.interval_ms))
    if sensor_stalls:
        failures.append("%d samples with a sensor age over %.0f ms (watchdog value)"
                        % (len(sensor_stalls), args.sensor_timeout_ms))
    elif age_us and age_us["p99"] > 0.25 * watchdog_us:
        notes.append("sensor age p99 %.0f ms is a quarter of the watchdog" % (age_us["p99"] / 1000.0))
    if stalls:
        notes.append("%d sample gaps over %.0f ms (inference cadence stalls)" % (len(stalls), 2 * args.interval_ms))

    # --- report ------------------------------------------------------------------------
    out = []
    add = out.append
    add("# Hardware evidence report")
    add("")
    add("- samples: `%s`" % samples)
    if manifest_path:
        add("- manifest: `%s`" % manifest_path)
    if events_path:
        add("- events: `%s`" % events_path)
    add("- window: %.1f s, %d samples, implied %.1f Hz (one sample per inference)"
        % (span, len(rows), implied_hz))
    if manifest:
        add("")
        add("## Run")
        for key in ("run_id", "stop_reason", "observe_only", "control_input", "firmware",
                    "aimdk_version", "policy_path", "profile_path", "native_profile_path",
                    "native_profile_capture", "native_profile_bag_sha256", "native_profile_firmware",
                    "damping_source", "joint_default_gain_source", "gain_multiplier",
                    "evidence_dir", "buffered_samples", "capacity_samples"):
            if manifest.get(key):
                add("- %s: `%s`" % (key, manifest[key]))
    add("")
    add("## Timing")
    add("")
    add("| measure | mean | p50 | p95 | p99 | max |")
    add("|---|---:|---:|---:|---:|---:|")
    if inf:
        add("| inference (ms) | %.2f | %.2f | %.2f | %.2f | %.2f |"
            % (inf["mean"], inf["p50"], inf["p95"], inf["p99"], inf["max"]))
    if age_us:
        add("| worst sensor age (ms) | %.2f | %.2f | %.2f | %.2f | %.2f |"
            % (age_us["mean"] / 1000, age_us["p50"] / 1000, age_us["p95"] / 1000,
               age_us["p99"] / 1000, age_us["max"] / 1000))
    if dt_stats:
        add("| sample gap (ms) | %.2f | %.2f | %.2f | %.2f | %.2f |"
            % (dt_stats["mean"], dt_stats["p50"], dt_stats["p95"], dt_stats["p99"], dt_stats["max"]))
    add("")
    add("## Values")
    add("")
    add("- joints recorded: %d (pos/vel/eff/tgt columns each)" % n_joints)
    add("- observation storage: %d padded columns, %d non-finite active values, max |value| %.3f"
        % (len(obs_names), obs_nonfinite, obs_abs_max))
    if has_v2:
        add("- active observation contracts (identity, true width, samples):")
        for (identity, width), count in sorted(contracts.items()):
            declared = layouts.get(identity, {})
            term_count = len(declared.get("terms", [])) if isinstance(declared.get("terms", []), list) else 0
            suffix = "; %d declared terms" % term_count if term_count else ""
            add("  - `%s`, %d, %d%s" % (identity, width, count, suffix))
    else:
        add("- observation contract: legacy record (no per-sample identity/true-width fields)")
    if grav:
        add("- projected gravity norm: %.4f .. %.4f (expect 1.0)" % (grav["min"], grav["max"]))
    if quat:
        add("- quaternion norm: %.4f .. %.4f" % (quat["min"], quat["max"]))
    if gyro:
        add("- angular velocity: %.3f .. %.3f rad/s" % (gyro["min"], gyro["max"]))
    add("- raw action (%s): max |a| %s" % (act_source if act_names else "none",
                                             "%.3f" % act_abs if math.isfinite(act_abs) else "not recorded"))
    if travel:
        add("- target vs measured: max %.3f rad on %s (median across joints %.3f rad)"
            % (worst_travel, pos_names[worst_joint] if 0 <= worst_joint < len(pos_names) else "?",
               statistics.median(travel)))
    add("- measured joint velocity: max %.3f rad/s" % vel_abs)
    add("- measured joint effort: max %.3f (0 throughout means this HAL build does not publish effort)"
        % eff_abs)
    add("- inference overruns (> %.1f ms): %d of %d samples" % (args.interval_ms, len(overruns), len(rows)))
    if events:
        add("")
        add("## Events")
        add("")
        for line in events[:20]:
            add("- `%s`" % line)
        if len(events) > 20:
            add("- ... %d more" % (len(events) - 20))

    add("")
    add("## Verdict")
    add("")
    for msg in failures:
        add("- **FAIL**: %s" % msg)
    for msg in notes:
        add("- ATTENTION: %s" % msg)
    if not failures:
        add("- no blocking findings in this window")
    add("- observe-only computes targets but publishes nothing; these columns show what would")
    add("  have been commanded, not what the robot did")

    text = "\n".join(out) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as fh:
            fh.write(text)
        print("report written to %s" % args.out, file=sys.stderr)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
