#!/usr/bin/env python3
"""compare_obs_parity.py — vendor sim controller vs merged controller, observation by observation.

Stage S3 of the sim2sim unification asks for one thing: proof that the merged controller
(HardwareRuntime, the deployed binary) computes the same tracking observation as the vendor
simulator controller (MotionControlNode) on the same inputs. This script is that check. It
needs no ROS and no robot: two CSV files and python3.

Inputs:
  --old     the vendor controller's debug_obs dump (cfg rl_config.debug_obs_path), one row per
            control call: 1 timestamp + N observation values + a fixed 21-column debug tail
            (analysis/tools/analyze_hardware_run.py documents the tail).
  --merged  the merged controller's evidence samples CSV (obs0..obs163, state, time_step) or
            the run directory holding it. Only RL rows (state 3 = RL_BLEND, 5 = RL_ACTIVE) are
            used.

Both files are produced by runs against the same frozen state (analysis/tools/hal_static_stream.py), so
the state terms are constants and the only thing that varies is the motion frame. That is what
makes the comparison exact.

Alignment: the two controllers number their motion clock differently and log it differently
  * the vendor logs every control call, including calls that skipped the 50 Hz predict (those
    rows repeat: no new action, no clock step), and it does not log its frame counter at all;
  * the merged evidence samples the control loop every 20 ms, so a frame can be missing from
    the file when two inferences land inside one sample window.
A row-index shift therefore does not align them: measured over 10 s, the vendor's row index
runs ~5.7% ahead of its own frame counter. The reliable alignment is by *reference content*:
the `command` block (62 wide) IS the motion table at the requested frame, so two rows with the
same command block were computed at the same motion frame with the same reference tables.
The script keys the vendor rows by their command block and matches each merged frame against it.
Everything else is then compared directly, and the rows that cannot be compared (merged records
with a frame gap, vendor rows that repeat their predecessor) are counted and excluded from the
`actions` statistics rather than silently mixed in.

Usage:
  compare_obs_parity.py --old logs/parity/obs_old_neutral.csv \\
                        --merged x2_controller/x2_rl_deploy_controller/logs/parity/merged_neutral
"""
import argparse
import csv
import glob
import math
import os
import sys

# The 164-wide tracking layout both controllers assemble (the merged adapter rejects any other
# term set by construction). The vendor dump's fixed debug tail is 21 columns wide.
BLOCKS = [
    ("command_ref_pos", 0, 31),
    ("command_ref_vel", 31, 31),
    ("motion_anchor_ori_b", 62, 6),
    ("base_ang_vel", 68, 3),
    ("joint_pos", 71, 31),
    ("joint_vel", 102, 31),
    ("actions", 133, 31),
]
REFERENCE_BLOCK = (0, 62)  # command_ref_pos + command_ref_vel: the motion tables at the frame
TRACKING_OBS = 164
DEBUG_TAIL = 21
EXACT = 1e-5     # float32 noise ceiling for terms computed from identical inputs
LOOSE = 1e-3     # the `actions` term, which the two files sample differently


def find_merged_csv(target):
    if os.path.isdir(target):
        files = sorted(glob.glob(os.path.join(target, "samples_*.csv")))
        if not files:
            sys.exit("error: no samples_*.csv in %s" % target)
        return files[-1]
    if not os.path.isfile(target):
        sys.exit("error: %s is neither a directory nor a file" % target)
    return target


def load_vendor(path):
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    if not rows:
        sys.exit("error: %s is empty" % path)
    n_obs = len(rows[0]) - 1 - DEBUG_TAIL
    if n_obs != TRACKING_OBS:
        print("note: %s has %d observation columns (expected %d for the tracking layout)"
              % (path, n_obs, TRACKING_OBS), file=sys.stderr)
    obs = []
    for row in rows[1:]:
        if len(row) < 1 + n_obs:
            continue
        try:
            obs.append([float(v) for v in row[1:1 + n_obs]])
        except ValueError:
            continue
    if not obs:
        sys.exit("error: %s has no usable observation rows" % path)
    return obs


def load_merged(path):
    with open(path, newline="") as fh:
        reader = csv.DictReader(fh)
        header = reader.fieldnames or []
        rows = list(reader)
    obs_names = [name for name in header if name.startswith("obs") and name[len("obs"):].isdigit()]
    if len(obs_names) < TRACKING_OBS:
        sys.exit("error: %s has %d obs columns, need %d" % (path, len(obs_names), TRACKING_OBS))
    obs_names = obs_names[:TRACKING_OBS]
    frames = []
    seen = set()
    for row in rows:
        try:
            if int(row["state"]) not in (3, 5):  # RL_BLEND / RL_ACTIVE only
                continue
            frame = int(float(row["time_step"]))
            values = [float(row[name]) for name in obs_names]
        except (KeyError, ValueError):
            continue
        if frame in seen:
            continue
        seen.add(frame)
        frames.append((frame, values))
    if not frames:
        sys.exit("error: %s has no RL rows" % path)
    return frames


def block(values, start, size):
    return values[start:start + size]


def stats(pairs, start, size):
    worst = 0.0
    worst_at = None
    total = 0.0
    count = 0
    for frame, vendor_row, vendor, merged in pairs:
        for i in range(start, start + size):
            d = abs(vendor[i] - merged[i])
            if not math.isfinite(d):
                continue
            total += d
            count += 1
            if d > worst:
                worst, worst_at = d, (frame, vendor_row, i, vendor[i], merged[i])
    return worst, (total / count if count else float("nan")), count, worst_at


def action_history_lag(pairs, vendor, start, size, tol=LOOSE):
    """Classify each matched pair by which vendor row carries the merged `actions` block.

    Both controllers feed the policy its own previous action, and both log the observation
    they fed, so at a reference-content-aligned pair the `actions` block should match the
    vendor row it is aligned with. When it instead matches the row one step earlier, the
    merged controller's action history is one step behind the vendor's at that frame; when it
    matches neither, the pair is genuinely divergent (or the content match was ambiguous).
    """
    same = prev = other = 0
    others = []
    for frame, row, v, m in pairs:
        d_same = max(abs(a - b) for a, b in zip(block(m, start, size), block(v, start, size)))
        d_prev = (max(abs(a - b) for a, b in zip(block(m, start, size), block(vendor[row - 1], start, size)))
                  if row > 0 else float("inf"))
        if d_same <= tol:
            same += 1
        elif d_prev <= tol and d_prev * 10.0 < d_same:
            prev += 1
            others.append((frame, row, "one step behind", d_same))
        else:
            other += 1
            others.append((frame, row, "neither", d_same))
    return same, prev, other, others


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--old", required=True, help="vendor controller debug_obs CSV")
    ap.add_argument("--merged", required=True, help="merged controller evidence dir or samples CSV")
    ap.add_argument("--out", default="", help="also write the report here")
    args = ap.parse_args()

    merged_path = find_merged_csv(args.merged)
    vendor = load_vendor(args.old)
    frames = load_merged(merged_path)

    ref_start, ref_size = REFERENCE_BLOCK
    # The vendor logs one row per control call, including calls that skipped the 50 Hz predict
    # (their rows repeat the previous row: no new reference, no new action). Those rows are not
    # policy steps, so they are dropped before matching: keeping them would let a merged step
    # align with a stale vendor row and manufacture an action-history difference.
    steps = [i for i in range(len(vendor)) if i == 0 or vendor[i] != vendor[i - 1]]
    index = {}
    for row in steps:
        index.setdefault(tuple(block(vendor[row], ref_start, ref_size)), row)

    pairs = []
    unmatched = []
    for frame, values in frames:
        row = index.get(tuple(block(values, ref_start, ref_size)))
        if row is None:
            unmatched.append(frame)
        else:
            pairs.append((frame, row, vendor[row], values))

    # Rows the two files cannot compare at all: the merged evidence skipped a frame (its own
    # record gap), so the merged `actions` term at the next frame was produced by an inference
    # the file does not contain.
    clean = []
    for k, pair in enumerate(pairs):
        prev_frame = pairs[k - 1][0] if k else None
        if prev_frame is not None and pair[0] == prev_frame + 1:
            clean.append(pair)

    out = []
    add = out.append
    add("# Observation parity report (%d-wide tracking layout)" % TRACKING_OBS)
    add("")
    add("- vendor dump: `%s` (%d rows)" % (args.old, len(vendor)))
    add("- merged evidence: `%s` (%d RL frames)" % (merged_path, len(frames)))
    add("- alignment: reference-content match on the %d-wide command block; %d pairs, %d merged"
        " frames with no vendor row" % (ref_size, len(pairs), len(unmatched)))
    if unmatched:
        shown = ", ".join(str(f) for f in unmatched[:8])
        add("  unmatched frames: %s%s" % (shown, " ..." if len(unmatched) > 8 else ""))
    add("- vendor policy steps (rows that carry new content): %d of %d" % (len(steps), len(vendor)))
    add("- %d pairs are directly comparable (consecutive merged frames); the rest are excluded"
        " from the `clean` statistics" % len(clean))
    add("")
    for label, dataset in (("all matched pairs", pairs), ("directly comparable pairs", clean)):
        add("### %s (%d)" % (label, len(dataset)))
        add("")
        add("| block | width | max abs diff | mean abs diff | values | worst (merged frame, vendor row, obs index, vendor, merged) |")
        add("|---|---:|---:|---:|---:|---|")
        for name, start, size in BLOCKS:
            worst, mean, count, at = stats(dataset, start, size)
            where = "-" if at is None else "f=%d r=%d obs[%d] %.6f vs %.6f" % at
            add("| %s | %d | %.3e | %.3e | %d | %s |" % (name, size, worst, mean, count, where))
        add("")

    add("## Verdict")
    add("")
    same, prev, other, others = action_history_lag(pairs, vendor, *BLOCKS[-1][1:])
    add("- `actions` (the previous-action term): %d of %d pairs match the aligned vendor row,"
        " %d match the row one step earlier, %d match neither" % (same, len(pairs), prev, other))
    if others:
        shown = "; ".join("f=%d/%s" % (frame, why) for frame, _, why, _ in others[:6])
        add("  outliers: %s%s" % (shown, " ..." if len(others) > 6 else ""))
    add("  A one-step-behind pair is a difference in the action history, not in the reference or"
        " state terms; it is bounded by one policy step and is reported rather than averaged"
        " away. The two files record the loop differently (the vendor logs every control call,"
        " including calls that skipped the 50 Hz predict; the merged evidence samples the loop"
        " every 20 ms), so a repeat run is the way to tell a functional difference from a"
        " recording-phase artifact.")
    findings = []
    for name, start, size in BLOCKS:
        worst, _, _, at = stats(pairs, start, size)
        limit = LOOSE if name == "actions" else EXACT
        if worst > limit:
            findings.append((name, worst, at, limit))
    if not findings:
        add("- every block agrees within %.0e (`.actions` within %.0e: the two files sample the"
            " 50 Hz loop differently, so that term is only compared on the comparable subset)"
            % (EXACT, LOOSE))
    else:
        for name, worst, at, limit in findings:
            add("- ATTENTION: %s differs by up to %.3e (limit %.0e)%s"
                % (name, worst, limit,
                   "" if at is None else " at merged frame %d / vendor row %d, obs[%d]: %.6f vs %.6f"
                   % (at[0], at[1], at[2], at[3], at[4])))
    add("- the state terms (joint_pos, joint_vel, base_ang_vel) only prove the input plumbing;"
        " the reference-driven blocks and `actions` are where a real function difference shows up")
    add("- a frozen-state run holds one (state, frame) point; it does not exercise terms that"
        " depend on rate of change (an odom-derived base_lin_vel, for example)")

    text = "\n".join(out) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w") as fh:
            fh.write(text)
        print("report written to %s" % args.out, file=sys.stderr)
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
