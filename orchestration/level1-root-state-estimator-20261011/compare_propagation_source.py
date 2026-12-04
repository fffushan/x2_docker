"""Does the chest IMU propagate better than the pelvis IMU for the UWB anchor point?"""
import numpy as np, sys
sys.path.insert(0, '/home/agiuser/projects/x2_docker/analysis/root_state_estimator')
from planar_ekf import PlanarEkfParams, run_filter

raw = np.load('/home/agiuser/projects/tmp-uwb4/streams.npz')
s = {k: raw[k] for k in raw.files}
t = s['t_imu']
idx = np.searchsorted(s['t_chest'], t).clip(0, len(s['t_chest']) - 1)
f_chest, q_chest = s['f_chest'][idx], s['q_chest'][idx]
dt_chest = np.abs(s['t_chest'][idx] - t)
print(f"chest/torso sample matching: max |dt| {dt_chest.max()*1000:.2f} ms, p50 {np.median(dt_chest)*1000:.3f} ms")

def residuals(res, acc):
    tacc = acc[1:]
    out = {}
    for lo, hi in ((0,10),(10,20),(20,30),(30,50),(50,80),(80,103)):
        j = (tacc>=lo)&(tacc<hi)
        out[f"{lo}-{hi}"] = (res.residual_m[j].mean() if j.any() else float('nan'),
                             np.median(res.nis[j]) if j.any() else float('nan'))
    return out

for label, f, q, sigma in (("pelvis IMU, sigma_acc 0.05", s['f_imu'], s['q_imu'], 0.05),
                           ("chest  IMU, sigma_acc 0.05", f_chest, q_chest, 0.05),
                           ("chest  IMU, sigma_acc 0.20", f_chest, q_chest, 0.20),
                           ("pelvis IMU, sigma_acc 0.20", s['f_imu'], s['q_imu'], 0.20)):
    res = run_filter(t, f, q, s['t_uwb'], s['stamp_uwb'], s['p_uwb'],
                     PlanarEkfParams(sigma_acc=sigma, lever_arm=(0.0, 0.0, 0.0)))
    r = residuals(res, res.accepted)
    mean_resid = np.mean([v[0] for v in r.values()])
    print(f"{label}: overall resid mean {res.residual_m.mean():.4f} m, max {res.residual_m.max():.4f} m, "
          f"NIS mean {res.nis.mean():7.2f} median {np.median(res.nis):6.2f}, rejections {res.nis_rejected.size}, escapes {res.escapes}")
    print("    window resid mean / NIS median: " +
          "  ".join(f"{k}: {v[0]:.3f}/{v[1]:.1f}" for k, v in r.items()))
