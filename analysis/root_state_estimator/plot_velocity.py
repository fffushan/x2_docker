#!/usr/bin/env python3
"""Plot the estimated root velocity from the planar EKF against the raw UWB data.

Panels, sharing one time axis:

  1. speed, filter against the raw UWB finite difference
  2. velocity components vx, vy
  3. velocity uncertainty, +/- 2 sigma from the filter covariance
  4. innovation residual and its gate, which is where the velocity spikes come from

    python3 plot_velocity.py --streams streams.npz --out velocity.png
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from planar_ekf import PlanarEkfParams, run_filter

# Motion windows measured from the torso gyro in the recorded capture.
MOTION_WINDOWS = [(14.0, 31.5), (39.7, 52.3)]
STANDING_END = 13.0
D5_LATERAL_STD = 0.018   # m/s, the D5 root lateral velocity state standard deviation


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--streams", required=True)
    ap.add_argument("--out", required=True, help="output image path (.png)")
    ap.add_argument("--sigma-acc", type=float, default=0.2)
    ap.add_argument("--lever-arm", type=float, nargs=3, default=(-0.16, 0.08, 0.45),
                    metavar=("X", "Y", "Z"))
    ap.add_argument("--title", default="X2 root velocity from the planar EKF")
    args = ap.parse_args()

    raw = np.load(args.streams)
    s = {k: raw[k] for k in raw.files}
    params = PlanarEkfParams(sigma_acc=args.sigma_acc, lever_arm=tuple(args.lever_arm))
    res = run_filter(s["t_imu"], s["f_imu"], s["q_imu"], s["t_uwb"], s["stamp_uwb"],
                     s["p_uwb"], params)

    t = res.t
    vx, vy = res.x[:, 2], res.x[:, 3]
    speed = np.hypot(vx, vy)
    sx, sy = np.sqrt(res.p_diag[:, 2]), np.sqrt(res.p_diag[:, 3])

    # raw finite difference of the UWB pose, the staircase the filter replaces
    tu, pu = s["t_uwb"], s["p_uwb"]
    dt = np.diff(tu)
    ok = np.r_[False, dt > 0.2]
    tfd = tu[ok]
    vfd = np.diff(pu, axis=0)[ok[1:]] / dt[ok[1:], None]
    sfd = np.hypot(vfd[:, 0], vfd[:, 1])

    rest = t < STANDING_END
    rest_p95 = np.quantile(speed[rest], 0.95) if rest.any() else float("nan")

    # The controller packs position and velocity DIFFERENCES over 8 rows at 50 Hz,
    # that is 0.16 s, with the newest row subtracted.  That difference is the
    # quantity the model consumes, so plot it next to the absolute value.
    HORIZON = 0.16
    n_back = max(1, int(round(HORIZON / np.median(np.diff(t)))))
    dv_est = np.zeros_like(speed)
    # nb: np.diff(x, n) is the n-th ORDER difference, not a lag shift.
    dv_est[n_back:] = np.hypot(vx[n_back:] - vx[:-n_back], vy[n_back:] - vy[:-n_back])
    # The raw finite-difference series is sampled at 1 Hz, so its own sample-to-sample
    # change is a 1 s horizon.  Shown for scale only.
    vfd_jump = np.hypot(np.diff(vfd[:, 0]), np.diff(vfd[:, 1]))
    tfd_jump = tfd[1:]
    # typical size of the same difference in the training data, from the D5 state stats
    train_dv = float(np.hypot(0.303, 0.119))

    fig, axes = plt.subplots(5, 1, figsize=(13, 13.5), sharex=True,
                             gridspec_kw={"height_ratios": [3, 3, 2, 2, 3]})
    fig.suptitle(args.title, fontsize=14, y=0.997)

    def shade(ax):
        for lo, hi in MOTION_WINDOWS:
            ax.axvspan(lo, hi, color="tab:orange", alpha=0.10, zorder=0)

    # 1 ------------------------------------------------------------------ speed
    ax = axes[0]
    shade(ax)
    ax.step(tfd, sfd, where="post", color="0.65", lw=1.2,
            label="raw UWB finite difference (1 Hz staircase)")
    ax.plot(t, speed, color="tab:blue", lw=1.1, label="EKF estimate (50 Hz, root)")
    ax.axhline(0.0, color="0.2", lw=1.0, ls="-", label="truth while standing (0 m/s)")
    ax.axhline(rest_p95, color="tab:green", lw=1.0, ls="--",
               label=f"rest-phase estimate p95 = {rest_p95:.3f} m/s")
    ax.axhline(D5_LATERAL_STD, color="tab:red", lw=1.0, ls=":",
               label=f"D5 lateral state std = {D5_LATERAL_STD:.3f} m/s")
    ax.set_ylabel("speed [m/s]")
    ax.set_title("1. Speed: the estimate is smooth, but its rest floor is above the D5 state std",
                 fontsize=11, loc="left")
    ax.legend(loc="upper right", fontsize=8, ncol=2, framealpha=0.9)
    ax.grid(alpha=0.3)

    # 2 ------------------------------------------------------------- components
    ax = axes[1]
    shade(ax)
    ax.scatter(tfd, vfd[:, 0], s=12, color="0.7", label="raw UWB $v_x$")
    ax.scatter(tfd, vfd[:, 1], s=12, color="0.85", label="raw UWB $v_y$")
    ax.plot(t, vx, color="tab:blue", lw=1.0, label="EKF $v_x$")
    ax.plot(t, vy, color="tab:cyan", lw=1.0, label="EKF $v_y$")
    ax.set_ylabel("velocity [m/s]")
    ax.set_title("2. Components in the world_uwb frame", fontsize=11, loc="left")
    ax.legend(loc="upper left", fontsize=8, ncol=2, framealpha=0.9)
    ax.grid(alpha=0.3)

    # 3 ------------------------------------------------------------ uncertainty
    ax = axes[2]
    shade(ax)
    ax.plot(t, 2 * sx, color="tab:blue", lw=1.0, label="$2\\sigma$ of $v_x$")
    ax.plot(t, 2 * sy, color="tab:cyan", lw=1.0, label="$2\\sigma$ of $v_y$")
    ax.set_ylabel("uncertainty [m/s]")
    ax.set_yscale("log")
    ax.set_title("3. Reported uncertainty: the spike marks the frame-offset warm-up, "
                 "which needs motion to become observable", fontsize=11, loc="left")
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    ax.grid(alpha=0.3, which="both")

    # 4 ------------------------------------------------------------ innovations
    ax = axes[3]
    shade(ax)
    tacc = res.accepted[1:]
    ax.plot(tacc, res.nis, marker="o", ms=3, lw=0.8, color="tab:purple", label="NIS per update")
    ax.axhline(params.gate_nis, color="tab:red", lw=1.0, ls="--",
               label=f"gate = {params.gate_nis:.1f} (99.9 percent, 2 dof)")
    ax.axhline(2.0, color="0.3", lw=1.0, ls=":", label="expected value = 2")
    ax.annotate("0.57 m/s spike in one sample\n(26.5 s and 31.5 s)",
                xy=(26.54, params.gate_nis * 1.3), xytext=(38.0, params.gate_nis * 3.0),
                fontsize=8, color="tab:red",
                arrowprops=dict(arrowstyle="->", color="tab:red"))
    ax.set_yscale("log")
    ax.set_ylabel("NIS [-]")
    ax.set_xlabel("time [s]")
    ax.set_title("4. Innovation consistency: fine at rest, 10 to 300 times the gate during "
                 "fast motion", fontsize=11, loc="left")
    ax.legend(loc="upper left", fontsize=8, ncol=3, framealpha=0.9)
    ax.grid(alpha=0.3, which="both")
    for a in axes:
        a.axvline(23.4, color="0.4", lw=0.8, ls="-.")
        a.set_xlim(0, t[-1])

    axes[0].text(24.2, 0.97 * axes[0].get_ylim()[1], "frame offset converged (23.4 s)",
                 fontsize=8, color="0.35", va="top")
    axes[0].text(5.0, 0.62 * axes[0].get_ylim()[1], "standing: truth is 0 m/s",
                 fontsize=9, color="0.35")
    axes[1].text(33.0, 0.88 * axes[1].get_ylim()[1], "fast motion", fontsize=9, color="tab:orange")

    # 5 --------------------------------------------------- the consumed difference
    ax = axes[4]
    shade(ax)
    ax.plot(t, dv_est, color="tab:blue", lw=1.0,
            label=f"EKF, $|\\Delta v|$ over {HORIZON:.2f} s (what the model packs)")
    ax.step(tfd_jump, vfd_jump, where="post", color="0.65", lw=1.2,
            label="raw UWB finite difference, its own 1 s step (scale only)")
    ax.axhline(train_dv, color="tab:red", lw=1.0, ls=":",
               label=f"training-scale reference = {train_dv:.3f} m/s")
    ax.set_yscale("log")
    ax.set_ylabel("$|\\Delta v|$ [m/s]")
    ax.set_xlabel("time [s]")
    ax.set_title(f"5. The packed quantity: velocity difference over {HORIZON:.2f} s. "
                 "The 50 Hz output keeps its changes small and continuous.", fontsize=11, loc="left")
    ax.legend(loc="upper left", fontsize=8, ncol=1, framealpha=0.9)
    ax.grid(alpha=0.3, which="both")
    print(f"[plot] packed difference (0.16 s): EKF p50 {np.median(dv_est[n_back:]):.5f}, "
          f"p95 {np.quantile(dv_est[n_back:],0.95):.5f}, max {dv_est.max():.5f} m/s")
    print(f"[plot] raw UWB 1 s step: p50 {np.median(vfd_jump):.4f}, max {vfd_jump.max():.4f} m/s")

    fig.text(0.01, 0.005,
             "No hardware ground truth exists for root velocity in this capture. "
             "The only known truth is 0 m/s while the robot stands (0 to 13 s). "
             "Shaded bands are the motion windows measured from the torso gyro.",
             fontsize=8, color="0.35")
    fig.tight_layout(rect=[0, 0.02, 1, 0.98])
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    print(f"[plot] wrote {out}")
    print(f"[plot] rest-phase speed: mean {speed[rest].mean():.4f}, p95 {rest_p95:.4f}, "
          f"max {speed[rest].max():.4f} m/s; the raw UWB finite difference gives p95 "
          f"{np.quantile(sfd[tfd < STANDING_END], 0.95):.4f} m/s")
    print(f"[plot] peak estimate {speed.max():.3f} m/s at t={t[np.argmax(speed)]:.2f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
