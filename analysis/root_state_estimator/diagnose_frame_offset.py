"""Filter-free check: which frame offset, if any, makes the IMU explain the UWB motion?

For every UWB interval the displacement predicted from the measured acceleration
(using the UWB's own start velocity) is compared with the UWB's own displacement.
The frame offset only rotates the horizontal acceleration, so a scan over it shows
whether a wrong offset or an inadequate model explains the residuals.
"""
import numpy as np, sys
sys.path.insert(0, '/home/agiuser/projects/x2_docker/analysis/root_state_estimator')
from planar_ekf import quat_to_matrix_wxyz, G, rot_z

raw = np.load('/home/agiuser/projects/tmp-uwb4/streams.npz'); s = {k: raw[k] for k in raw.files}
t, f, q = s['t_imu'], s['f_imu'], s['q_imu']
tuwb, puwb = s['t_uwb'], s['p_uwb']
keep = np.r_[True, np.diff(tuwb) > 0.2]
tuwb, puwb = tuwb[keep], puwb[keep]
R = np.array([quat_to_matrix_wxyz(x) for x in q])
aw = np.einsum('nij,nj->ni', R, f) + np.array([0, 0, -G])
ah = aw[:, :2]                                    # attitude world frame

rows = []
for i in range(1, len(tuwb) - 1):
    dt0 = tuwb[i] - tuwb[i - 1]
    dt1 = tuwb[i + 1] - tuwb[i]
    if dt0 < 0.2 or dt1 < 0.2:
        continue
    v_uwb = (puwb[i] - puwb[i - 1]) / dt0          # UWB's own start velocity, UWB frame
    dp_uwb = puwb[i + 1] - puwb[i]
    m = (t >= tuwb[i]) & (t <= tuwb[i + 1])
    if not m.any():
        continue
    a_mean = ah[m].mean(axis=0)                    # attitude world frame
    rows.append((tuwb[i + 1], dt1, v_uwb, dp_uwb, a_mean))
print(f"{len(rows)} intervals with a usable start velocity")

def residual(psi, row):
    _, dt, v_uwb, dp_uwb, a_mean = row
    v_att = rot_z(-psi) @ v_uwb
    dp_att = rot_z(-psi) @ dp_uwb
    return np.linalg.norm(v_att * dt + 0.5 * a_mean * dt * dt - dp_att)

print(f"\n{'psi deg':>9} {'all RMS':>9} {'slow RMS':>9} {'fast RMS':>9} {'fast p95':>9}")
best = None
for psi_deg in range(-180, 180, 5):
    psi = np.radians(psi_deg)
    err = np.array([residual(psi, r) for r in rows])
    fast = np.array([e for e, r in zip(err, rows) if 22 <= r[0] <= 33])
    slow = np.array([e for e, r in zip(err, rows) if r[0] < 22 or r[0] > 40])
    line = (f"{psi_deg:9d} {np.sqrt((err**2).mean()):9.4f} {np.sqrt((slow**2).mean()):9.4f} "
            f"{np.sqrt((fast**2).mean()):9.4f} {np.quantile(fast,0.95):9.4f}")
    if best is None or np.sqrt((err**2).mean()) < best[1]:
        best = (psi_deg, np.sqrt((err**2).mean()))
    if psi_deg % 20 == 0 or abs(psi_deg - 35) < 10 or abs(psi_deg - 105) < 10:
        print(line)
print(f"\nbest offset {best[0]} deg with RMS {best[1]:.4f} m")
err_none = np.array([residual(0.0, r) for r in rows])
print(f"no offset at all: RMS {np.sqrt((err_none**2).mean()):.4f} m")
