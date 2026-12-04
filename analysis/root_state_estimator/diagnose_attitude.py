"""Is the recorded attitude lagging?  Compare it with a gyro-integrated attitude."""
import numpy as np, sys
sys.path.insert(0, '/home/agiuser/projects/x2_docker/analysis/root_state_estimator')
from planar_ekf import PlanarEkfParams, run_filter, quat_to_matrix_wxyz, G, horizontal_acceleration

raw = np.load('/home/agiuser/projects/tmp-uwb4/streams.npz'); s = {k: raw[k] for k in raw.files}
t, q, w, f = s['t_imu'], s['q_imu'], s['w_imu'], s['f_imu']

def qmul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])

def gyro_attitude(q0, w, dt):
    out = np.zeros_like(q)
    out[0] = q0 / np.linalg.norm(q0)
    for i in range(1, len(q)):
        d = w[i-1] * dt[i-1]
        ang = np.linalg.norm(d)
        if ang > 1e-12:
            dq = np.r_[np.cos(ang/2), np.sin(ang/2) * d/ang]
        else:
            dq = np.array([1.0, 0.0, 0.0, 0.0])
        out[i] = qmul(out[i-1], dq)
        out[i] /= np.linalg.norm(out[i])
    return out

dt = np.diff(t)
qg = gyro_attitude(q[0], w, dt)
# tilt of each attitude: gravity direction in the body frame
def up(qq): return np.array([quat_to_matrix_wxyz(x).T @ np.array([0.,0.,-1.]) for x in qq])
up_msg, up_gyr = up(q), up(qg)
ang = np.degrees(np.arccos(np.clip((up_msg*up_gyr).sum(axis=1), -1, 1)))
print("angle between the recorded attitude and the gyro-integrated attitude (gravity direction):")
for lo, hi in ((0,13),(13,22),(22,32),(32,40),(40,60),(60,103)):
    m = (t>=lo)&(t<hi)
    print(f"  {lo:3d}-{hi:3d} s: p50 {np.median(ang[m]):6.2f} p95 {np.quantile(ang[m],0.95):6.2f} max {ang[m].max():6.2f} deg")
print(f"  whole capture: p50 {np.median(ang):.2f} max {ang.max():.2f} deg")

# best lag: shift the recorded attitude in time and see whether the angle shrinks
print("\nlag search (positive = the recorded attitude is late by that many samples):")
for lag in (-50, -25, -10, 0, 10, 25, 50, 100):
    idx = np.clip(np.arange(len(q)) + lag, 0, len(q)-1)
    a = np.degrees(np.arccos(np.clip((up(q)[idx]*up_gyr).sum(axis=1), -1, 1)))
    m = (t>=22)&(t<32)
    print(f"  lag {lag*2:5d} ms: mean angle over 22-32 s {a[m].mean():6.2f} deg")

print("\nfilter with each attitude (sigma_acc 0.05, no lever arm):")
for label, qq in (("recorded attitude", q), ("gyro-integrated attitude", qg)):
    res = run_filter(t, f, qq, s['t_uwb'], s['stamp_uwb'], s['p_uwb'], PlanarEkfParams(sigma_acc=0.05))
    tacc = res.accepted[1:]
    row = []
    for lo, hi in ((0,10),(10,20),(20,30),(30,50),(50,103)):
        j = (tacc>=lo)&(tacc<hi)
        row.append(f"{lo}-{hi}: {res.residual_m[j].mean():.3f}/{np.median(res.nis[j]):.1f}")
    print(f"  {label:26s} overall resid {res.residual_m.mean():.4f} m max {res.residual_m.max():.4f} "
          f"NIS mean {res.nis.mean():7.2f}")
    print("      " + "  ".join(row))
