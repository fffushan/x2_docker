#!/usr/bin/env python3
"""Estimate how much later the motion capture shows a motion than the joint encoders do.

Both streams are stamped with the logger's own receipt clock (`t_recv_ns`, CLOCK_MONOTONIC_RAW), so
a lag measured here is a difference of the two delivery paths:

    lag = (mocap path delay) - (encoder path delay)

The encoder path is HAL compose -> DDS -> callback, bounded by a few milliseconds. The mocap path
is camera exposure -> Motive -> MQTT relay -> bridge -> DDS -> callback, which is the unknown. So a
lag near zero means the capture is no slower than the encoders; a large positive lag is real cost.
The two paths cannot be separated from this data alone, and this tool does not pretend to.

Method
------
The pelvis is rigidly related to the leg joint angles by the kinematic chain, so a linear model of
the pelvis position in the joint angles is a good local approximation at one pose:

    P(t) ~= Q(t - lag) @ A          P: (N, 3) pelvis position, Q: (N, J) joint angles

For every trial lag `A` is solved by least squares and the fit is scored by R^2 summed over the
three axes. The lag that maximises R^2 is the estimate; a parabola through the three samples around
the peak refines it below the 1 ms grid. R^2 is reported next to the lag, because a low R^2 means
the fit found nothing and the lag is not worth reading.

Uncertainty comes from repeating the whole fit on overlapping windows, so it reflects how much the
answer moves with the part of the record chosen, not a modelling assumption.

Usage
    mocap_latency.py <run directory> [--group leg] [--max-lag-ms 200] [--window-s 4]
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np


# --------------------------------------------------------------------------------------------
# loading
# --------------------------------------------------------------------------------------------
def repair_monotonic(times_ns):
    """The vendor header stamp steps backwards by up to 10 ms; a running maximum removes that
    without inventing samples.  Returns (repaired, number of repaired samples)."""
    times = np.asarray(times_ns, dtype=np.int64)
    repaired = np.maximum.accumulate(times)
    return repaired, int(np.sum(repaired != times))


def load_joint_group(path, group, clock="receipt", clock_offset_ns=0):
    """Return (times_ns, joint names, angles[N, J]) from a logger joints.csv, one row per message
    time.  Rows sharing a stamp belong to the same message and share the stamp.

    `clock="receipt"` uses the logger's own receipt stamp, which is only as good as the reader
    queue depth: a depth-400 queue at 500 Hz once added 796 ms of dequeue delay to every row.
    `clock="hdr"` uses the vendor header stamp instead, converted to the receipt clock with
    `clock_offset_ns = start_realtime_ns - start_mono_ns` from meta.json; it is immune to our queue
    but carries the vendor's own sample-to-stamp delay and its backwards steps.
    """
    values = {}
    for row in csv.DictReader(open(path, "r", encoding="utf-8")):
        if row["group"] != group:
            continue
        if clock == "hdr":
            key = int(row["hdr_stamp_ns"]) - int(clock_offset_ns)
        elif clock == "receipt":
            key = int(row["t_recv_ns"])
        else:
            raise SystemExit(f"unknown encoder clock {clock!r}")
        if key <= 0:
            continue
        values.setdefault(key, {})[row["joint"]] = float(row["pos"])
    if not values:
        raise SystemExit(f"no rows for group {group!r} in {path}")
    times = np.array(sorted(values), dtype=np.int64)
    if clock == "hdr":
        times, repaired = repair_monotonic(times)
        if repaired:
            print(f"  note: repaired {repaired} backwards header stamps")
    names = sorted({name for message in values.values() for name in message})
    angles = np.full((times.size, len(names)), np.nan)
    for i, key in enumerate(times):
        for j, name in enumerate(names):
            angles[i, j] = values[key].get(name, np.nan)
    return times, names, angles


def load_pose(path, body="robot"):
    """Return (times_ns, xyz[N, 3]) for one rigid body, dropping frames it was not tracked in."""
    times, xyz = [], []
    for row in csv.DictReader(open(path, "r", encoding="utf-8")):
        if row.get(f"{body}_valid") != "1":
            continue
        try:
            point = [float(row[f"{body}_{axis}"]) for axis in "xyz"]
        except (KeyError, ValueError):
            continue
        times.append(int(row["t_recv_ns"]))
        xyz.append(point)
    if not times:
        raise SystemExit(f"no usable {body} rows in {path}")
    order = np.argsort(times)
    return np.array(times, dtype=np.int64)[order], np.array(xyz)[order]


# --------------------------------------------------------------------------------------------
# pure numerics
# --------------------------------------------------------------------------------------------
def moving_average(values, samples):
    """Centred box filter with edge padding; `samples` <= 1 returns the input unchanged."""
    samples = int(samples)
    if samples <= 1:
        return np.asarray(values, dtype=float)
    if samples % 2 == 0:
        samples += 1
    pad = samples // 2
    kernel = np.ones(samples) / samples
    if values.ndim == 1:
        padded = np.pad(values.astype(float), pad, mode="edge")
        return np.convolve(padded, kernel, mode="valid")
    out = np.empty_like(values, dtype=float)
    for column in range(values.shape[1]):
        padded = np.pad(values[:, column].astype(float), pad, mode="edge")
        out[:, column] = np.convolve(padded, kernel, mode="valid")
    return out


def resample(times_ns, values, grid_ns):
    """Linear interpolation of a possibly unevenly sampled signal onto a uniform grid."""
    t = (np.asarray(times_ns, dtype=np.int64) - grid_ns[0]) / 1e9
    g = (np.asarray(grid_ns, dtype=np.int64) - grid_ns[0]) / 1e9
    if values.ndim == 1:
        return np.interp(g, t, values.astype(float))
    out = np.empty((g.size, values.shape[1]))
    for column in range(values.shape[1]):
        out[:, column] = np.interp(g, t, values[:, column].astype(float))
    return out


def r2_at_shift(pose, angles, shift):
    """R^2 of pose ~ angles shifted by `shift` samples, summed over the pose axes.

    A positive `shift` pairs pose[i] with angles[i - shift], i.e. it asks how well a pose that
    arrives `shift/fs` seconds AFTER the angles is explained by them.
    """
    shift = int(shift)
    if shift > 0:
        pose_use, angles_use = pose[shift:], angles[:-shift]
    elif shift < 0:
        pose_use, angles_use = pose[:shift], angles[-shift:]
    else:
        pose_use, angles_use = pose, angles
    design = angles_use - angles_use.mean(axis=0)
    target = pose_use - pose_use.mean(axis=0)
    total = float((target ** 2).sum())
    if total <= 0:
        return float("-inf")
    coefficients, *_ = np.linalg.lstsq(design, target, rcond=None)
    residual = float(((target - design @ coefficients) ** 2).sum())
    return 1.0 - residual / total


def speed(values, fs, half_window=5):
    """Magnitude of the smoothed time derivative: a scalar that rises when the body moves.

    The derivative is taken with central differences and then box-filtered over 2*half+1 samples,
    because differentiating amplifies quantisation.  This is the signal the primary lag estimate
    correlates: unlike a linear fit of pose against angles it cannot be over-parametrised, so its
    correlation peak has a real width.
    """
    values = np.asarray(values, dtype=float)
    derivative = np.gradient(values, axis=0) * fs
    derivative = moving_average(derivative, 2 * int(half_window) + 1)
    if values.ndim == 1:
        return np.abs(derivative)
    return np.sqrt((derivative ** 2).sum(axis=1))


def pearson(x, y):
    x = x - x.mean()
    y = y - y.mean()
    denominator = np.sqrt((x ** 2).sum() * (y ** 2).sum())
    return float((x * y).sum() / denominator) if denominator > 0 else 0.0


def xcorr_at_shift(encoder, pose, shift):
    """Correlation of the two scalar activities, pairing pose[i] with encoder[i - shift]."""
    shift = int(shift)
    if shift > 0:
        a, b = encoder[:-shift], pose[shift:]
    elif shift < 0:
        a, b = encoder[-shift:], pose[:shift]
    else:
        a, b = encoder, pose
    return pearson(a, b)


def xcorr_scan(encoder, pose, fs, max_lag_s, step_ms=1.0):
    step = max(1, int(round(step_ms * 1e-3 * fs)))
    shifts = np.arange(-int(max_lag_s * fs), int(max_lag_s * fs) + 1, step)
    lags = shifts / fs
    return lags, np.array([xcorr_at_shift(encoder, pose, int(s)) for s in shifts])


def peak_width(lags, scores, lag):
    """Full width at half maximum of the correlation peak, in ms: the estimator's own resolution."""
    scores = np.asarray(scores)
    if not np.isfinite(scores).all() or scores.size < 3:
        return float("nan")
    index = int(np.argmin(np.abs(lags - lag)))
    baseline = float(np.min(scores))
    half = baseline + 0.5 * (float(scores[index]) - baseline)
    left = index
    while left > 0 and scores[left] > half:
        left -= 1
    right = index
    while right < scores.size - 1 and scores[right] > half:
        right += 1
    return float((lags[right] - lags[left]) * 1e3)


def envelope_lag(pose_grid, angle_grid, fs, max_lag_s, step_ms=1.0):
    """Primary estimate: correlate the body speed seen by the encoders with the speed seen by the
    capture.  Returns (lag seconds, correlation at the peak, FWHM ms)."""
    encoder = speed(angle_grid, fs)
    pose = speed(pose_grid, fs)
    lags, scores = xcorr_scan(encoder, pose, fs, max_lag_s, step_ms)
    lag, score = peak_of(lags, scores)
    return lag, score, peak_width(lags, scores, lag)


def scan(pose, angles, fs, max_lag_s, step_ms=1.0):
    """R^2 against lag, in seconds. Positive lag means the mocap is LATER than the angles."""
    step = max(1, int(round(step_ms * 1e-3 * fs)))
    shifts = np.arange(-int(max_lag_s * fs), int(max_lag_s * fs) + 1, step)
    lags = shifts / fs
    scores = np.array([r2_at_shift(pose, angles, int(s)) for s in shifts])
    return lags, scores


def peak_of(lags, scores):
    """Best lag with a parabola through the peak and its neighbours, and the score there."""
    if not np.isfinite(scores).any():
        return float("nan"), float("nan")
    index = int(np.nanargmax(scores))
    best = float(scores[index])
    if 0 < index < scores.size - 1:
        left, centre, right = scores[index - 1], scores[index], scores[index + 1]
        denominator = left - 2 * centre + right
        if denominator != 0 and np.isfinite([left, centre, right]).all():
            offset = 0.5 * (left - right) / denominator
            spacing = lags[index] - lags[index - 1]
            return float(lags[index] + offset * spacing), best
    return float(lags[index]), best


def window_peaks(pose, angles, fs, max_lag_s, window_s, step_ms=1.0):
    """The same fit on overlapping windows: how much the answer moves with the part of record used."""
    length = int(round(window_s * fs))
    hop = max(1, length // 2)
    out = []
    for start in range(0, max(1, pose.shape[0] - length + 1), hop):
        stop = start + length
        if stop > pose.shape[0]:
            break
        lags, scores = scan(pose[start:stop], angles[start:stop], fs, max_lag_s, step_ms)
        lag, score = peak_of(lags, scores)
        if np.isfinite(lag):
            out.append((lag, score))
    return out


def prepare(pose_t, pose, angle_t, angles, fs, lowpass_hz=10.0, start_ns=None, stop_ns=None):
    """Resample both streams on one uniform grid and low-pass them, so a fit is meaningful."""
    start = max(pose_t[0], angle_t[0]) if start_ns is None else start_ns
    stop = min(pose_t[-1], angle_t[-1]) if stop_ns is None else stop_ns
    count = int((stop - start) * 1e-9 * fs)
    grid = (start + (np.arange(count) * 1e9 / fs)).astype(np.int64)
    pose_grid = resample(pose_t, pose, grid)
    angle_grid = resample(angle_t, angles, grid)
    samples = fs / lowpass_hz if lowpass_hz > 0 else 1
    return grid, moving_average(pose_grid, samples), moving_average(angle_grid, samples)


def per_axis_lags(pose, angles, fs, max_lag_s, step_ms=1.0):
    out = []
    for axis in range(pose.shape[1]):
        lags, scores = scan(pose[:, [axis]], angles, fs, max_lag_s, step_ms)
        out.append(peak_of(lags, scores))
    return out


# --------------------------------------------------------------------------------------------
# self test: the estimator must recover a lag that was injected on purpose
# --------------------------------------------------------------------------------------------
def synth_uneven(duration_s=45.0, joints=12, lag_s=0.012, seed=7, joint_rate=500.0,
                 pose_rate=180.0, pose_drop=0.35, noise=0.02, origin_ns=10**13):
    """A delayed pose sampled the way the robot sees it: uneven, incomplete, and interpolated.

    The joint motion is a smoothed random walk, NOT a sum of sinusoids.  A sum of sinusoids is a
    bad test: its time-reversed version lies in the same span, so a linear fit scores R^2 = 1 at the
    flipped lag too and the check cannot fail.  A random walk cannot be reversed that way.
    """
    rng = np.random.default_rng(seed)
    fine = 2000.0
    n = int(fine * duration_s)
    base = np.zeros((n, joints))
    for j in range(joints):
        walk = np.cumsum(rng.normal(size=n))
        walk -= moving_average(walk, int(fine * 0.5))          # keep it bounded
        base[:, j] = moving_average(walk, int(fine * 0.08))    # ~0.1-10 Hz content
    pose_fine = base @ rng.normal(size=(joints, 3))
    grid = np.arange(n) / fine

    joint_t = np.arange(0.0, duration_s, 1 / joint_rate) + rng.normal(scale=1e-3, size=int(duration_s * joint_rate))
    angles = np.stack([np.interp(joint_t, grid, base[:, j]) for j in range(joints)], axis=1)

    pose_t = np.arange(0.0, duration_s, 1 / pose_rate)
    keep = rng.random(pose_t.size) > pose_drop
    pose_t = pose_t[keep] + rng.normal(scale=2e-3, size=int(keep.sum()))
    pose = np.stack([np.interp(pose_t - lag_s, grid, pose_fine[:, k]) for k in range(3)], axis=1)
    pose = pose + rng.normal(scale=noise * pose.std(), size=pose.shape)

    return (joint_t * 1e9).astype(np.int64) + origin_ns, angles, \
        (pose_t * 1e9).astype(np.int64) + origin_ns, pose


def self_test(verbose=True, fs=500.0, max_lag_s=0.2):
    """Recover injected lags of both signs through the real prepare path, with both estimators."""
    ok = True
    for lag_s in (0.0, 0.012, 0.040, -0.025):
        joint_t, angles, pose_t, pose = synth_uneven(lag_s=lag_s)
        _, pose_grid, angle_grid = prepare(pose_t, pose, joint_t, angles, fs, 10.0)
        env_lag, env_score, env_width = envelope_lag(pose_grid, angle_grid, fs, max_lag_s)
        lags, scores = scan(pose_grid, angle_grid, fs, max_lag_s)
        reg_lag, reg_score = peak_of(lags, scores)
        env_error = (env_lag - lag_s) * 1e3
        reg_error = (reg_lag - lag_s) * 1e3
        good = abs(env_error) <= 2.0 and abs(reg_error) <= 2.0
        ok = ok and good
        if verbose:
            print(f"  injected {lag_s*1e3:+7.1f} ms | envelope {env_lag*1e3:+7.2f} ms "
                  f"(err {env_error:+5.2f}, r {env_score:.3f}, FWHM {env_width:5.1f} ms) | "
                  f"regression {reg_lag*1e3:+7.2f} ms (err {reg_error:+5.2f}, R2 {reg_score:.3f})"
                  f" {'ok' if good else 'FAIL'}")
    return ok


# --------------------------------------------------------------------------------------------
# the run
# --------------------------------------------------------------------------------------------
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", nargs="?", help="logger run directory")
    parser.add_argument("--group", default="leg")
    parser.add_argument("--encoder-clock", choices=("receipt", "hdr"), default="receipt",
                        help="receipt: the logger's callback stamp, limited by the reader depth. "
                             "hdr: the vendor header stamp, immune to our queue but carries the "
                             "vendor's sample-to-stamp delay")
    parser.add_argument("--body", default="robot")
    parser.add_argument("--fs", type=float, default=500.0, help="common grid rate (default 500 Hz)")
    parser.add_argument("--max-lag-ms", type=float, default=200.0)
    parser.add_argument("--window-s", type=float, default=4.0)
    parser.add_argument("--lowpass-hz", type=float, default=10.0)
    parser.add_argument("--self-test", action="store_true", help="recover injected lags and exit")
    args = parser.parse_args()

    if args.self_test or not args.run:
        print("self test: the estimator must recover a lag injected into synthetic data")
        return 0 if self_test() else 1

    meta = json.load(open(os.path.join(args.run, "meta.json"), encoding="utf-8"))
    offset = meta["start_realtime_ns"] - meta["start_mono_ns"]
    print(f"encoder clock {args.encoder_clock}"
          + (f" (header stamp, converted with offset {offset})" if args.encoder_clock == "hdr" else ""))
    joints_t, names, angles = load_joint_group(os.path.join(args.run, "joints.csv"), args.group,
                                               args.encoder_clock, offset)
    pose_t, pose = load_pose(os.path.join(args.run, "mocap.csv"), args.body)
    grid, pose_grid, angle_grid = prepare(pose_t, pose, joints_t, angles, args.fs,
                                          args.lowpass_hz)
    span = (grid[-1] - grid[0]) * 1e-9
    print(f"run {args.run}  group {args.group}  body {args.body}")
    print(f"  {len(names)} joints, grid {grid.size} samples at {args.fs:.0f} Hz over {span:.1f} s")
    print(f"  pelvis travel p-p {np.round(np.ptp(pose_grid, axis=0)*1e3, 1).tolist()} mm, "
          f"joint travel p-p {np.round(np.ptp(np.degrees(angle_grid), axis=0), 1).tolist()} deg")

    max_lag = args.max_lag_ms * 1e-3
    print("\nprimary estimate: body speed from the leg joints against body speed from the capture")
    env_lag, env_score, env_width = envelope_lag(pose_grid, angle_grid, args.fs, max_lag)
    print(f"  lag {env_lag*1e3:+.2f} ms   correlation {env_score:.3f}   "
          f"peak FWHM {env_width:.1f} ms   (correlation at zero lag "
          f"{xcorr_at_shift(speed(angle_grid, args.fs), speed(pose_grid, args.fs), 0):.3f})")
    if env_score < 0.5:
        print("  WARNING correlation is weak: the two channels do not share a clear motion, so do "
              "not read this lag as a measurement")

    lags, scores = scan(pose_grid, angle_grid, args.fs, max_lag)
    lag, score = peak_of(lags, scores)
    print(f"\nconsistency check: pelvis position ~ leg joint angles (linear fit)")
    print(f"  lag {lag*1e3:+.2f} ms   R2 {score:.4f}   (R2 at zero lag "
          f"{r2_at_shift(pose_grid, angle_grid, 0):.4f})")
    print("  R2 saturates when the regressors outnumber the pose axes, so a high R2 alone is not "
          "evidence; the lag agreeing with the primary estimate is.")
    for axis, (axis_lag, axis_score) in zip("xyz", per_axis_lags(pose_grid, angle_grid, args.fs,
                                                               max_lag)):
        print(f"  axis {axis}: lag {axis_lag*1e3:+7.2f} ms   R2 {axis_score:.4f}")

    windows = window_peaks(pose_grid, angle_grid, args.fs, max_lag, args.window_s)
    if windows:
        values = np.array([lag for lag, _ in windows])
        scores_w = np.array([score for _, score in windows])
        keep = scores_w > 0.3
        values = values[keep] if keep.any() else values
        print(f"\nwindows of {args.window_s:.1f} s: {values.size} usable, "
              f"lag median {np.median(values)*1e3:+.2f} ms, "
              f"IQR {np.percentile(values, 25)*1e3:+.2f} .. {np.percentile(values, 75)*1e3:+.2f} ms, "
              f"min {values.min()*1e3:+.2f}, max {values.max()*1e3:+.2f}")
    print("\nSign: a POSITIVE lag means the motion capture shows the motion LATER than the joint "
          "encoders do, i.e. the capture path is that much slower than the encoder path.")
    print(f"Encoder sampling {1e3/args.fs:.1f} ms grid; motion capture delivered every "
          f"~8.7 ms at 180 Hz source. Windows must be read together with R2, not alone.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
