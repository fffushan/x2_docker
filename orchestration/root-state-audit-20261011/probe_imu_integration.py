import numpy as np
G = 9.80665
def quat_to_R(q):
    qx,qy,qz,qw = q/np.linalg.norm(q)
    return np.array([[1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
                     [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
                     [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)]])

d = np.genfromtxt('out/imu_torso.csv', delimiter=',', names=True)
t = d['t'] - d['t'][0]
q = np.column_stack([d['qx'],d['qy'],d['qz'],d['qw']])
w = np.column_stack([d['wx'],d['wy'],d['wz']])
a = np.column_stack([d['ax'],d['ay'],d['az']])
u = np.genfromtxt('out/uwb_pose.csv', delimiter=',', names=True)
ut = u['bag_t'] - u['bag_t'][0]
up = np.column_stack([u['px'], u['py']])
uyaw = np.degrees(np.unwrap(np.radians([np.degrees(np.arctan2(2*(x[3]*x[2]+x[0]*x[1]),1-2*(x[1]**2+x[2]**2))) for x in np.column_stack([u['qx'],u['qy'],u['qz'],u['qw']])])))
print(f"torso IMU {len(t)} samples at {(len(t)-1)/(t[-1]-t[0]):.2f} Hz; UWB {len(ut)} samples")

still = t < 13.0
print("\n=== 1. stationary segment, t < 13 s (6501 samples) ===")
for i, ax in enumerate("xyz"):
    print(f"  accel {ax}: mean {a[still,i].mean():+9.4f} std {a[still,i].std(ddof=1):8.4f} "
          f"min {a[still,i].min():+9.2f} max {a[still,i].max():+9.2f} m/s^2")
am = a[still].mean(axis=0)
print(f"  |mean accel| = {np.linalg.norm(am):.4f} m/s^2 vs g = {G:.4f}")
for i, ax in enumerate("xyz"):
    print(f"  gyro  {ax}: bias {w[still,i].mean():+10.6f} rad/s std {w[still,i].std(ddof=1):9.6f} rad/s")
bias_w = w[still].mean(axis=0)
print(f"  gyro bias norm {np.degrees(np.linalg.norm(bias_w)):.5f} deg/s")

qm = q[still].mean(axis=0); R = quat_to_R(qm)
rpy = (np.degrees(np.arctan2(R[2,1],R[2,2])), np.degrees(-np.arcsin(R[2,0])), np.degrees(np.arctan2(R[1,0],R[0,0])))
print(f"  mean attitude from the message quaternion: roll {rpy[0]:+.2f} pitch {rpy[1]:+.2f} yaw {rpy[2]:+.2f} deg")
g_body = R.T @ np.array([0,0,-G])
cosang = np.dot(g_body, am)/np.linalg.norm(g_body)/np.linalg.norm(am)
print(f"  gravity direction predicted by the attitude: {np.round(g_body,4)}")
print(f"  measured mean specific force               : {np.round(am,4)}")
print(f"  angle between them: {np.degrees(np.arccos(np.clip(cosang,-1,1))):.3f} deg")
print(f"  -> a residual of {np.linalg.norm(am-g_body):.4f} m/s^2 would remain after gravity removal")

print("\n=== 2. yaw from the gyro alone, against the UWB yaw ===")
yaw_gyro = np.concatenate([[0.0], np.cumsum(((w[:-1]+w[1:])/2 - bias_w)[:,2]*np.diff(t))])
from numpy import interp
yg_at_uwb = interp(ut, t, yaw_gyro)
off = yg_at_uwb[0] - uyaw[0]
err = yg_at_uwb - off - uyaw
print(f"  yaw error (gyro - UWB, offset removed): last {err[-1]:+.2f} deg, RMS {np.sqrt((err**2).mean()):.2f} deg, max |.| {np.abs(err).max():.2f} deg")
print(f"  UWB yaw total travel: {uyaw[-1]-uyaw[0]:+.1f} deg; gyro total: {yaw_gyro[-1]:+.1f} deg")
for lo, hi in ((0,13),(14,31.5),(39.5,52.3)):
    m = (ut>=lo)&(ut<=hi)
    if m.sum()>1:
        print(f"  window {lo:5.1f}-{hi:5.1f} s: UWB yaw changed {uyaw[m][-1]-uyaw[m][0]:+8.2f} deg, "
              f"gyro changed {yg_at_uwb[m][-1]-yg_at_uwb[m][0]:+8.2f} deg")

print("\n=== 3. position from double-integrating the IMU acceleration ===")
Rall = np.array([quat_to_R(x) for x in q])
aw = np.einsum('nij,nj->ni', Rall, a) + np.array([0,0,-G])
bias_a = aw[still].mean(axis=0)
print(f"  estimated accel bias (from the stationary segment, an oracle): {np.round(bias_a,5)} m/s^2, |.| {np.linalg.norm(bias_a):.5f}")
awc = aw - bias_a
def integrate(lo, hi):
    m = (t>=lo)&(t<=hi)
    tt, aa = t[m], awc[m]
    v = np.concatenate([np.zeros((1,3)), np.cumsum((aa[:-1]+aa[1:])/2*np.diff(tt)[:,None], axis=0)])
    p = np.concatenate([np.zeros((1,3)), np.cumsum((v[:-1]+v[1:])/2*np.diff(tt)[:,None], axis=0)])
    return tt, v, p
for lo, hi in ((0,13.0),(14.0,31.5),(39.5,52.3)):
    tt, v, p = integrate(lo, hi)
    m = (ut>=lo)&(ut<=hi)
    dx_imu = p[-1,:2]; dx_uwb = up[m][-1]-up[m][0]
    print(f"  window {lo:5.1f}-{hi:5.1f} s ({hi-lo:5.1f} s)")
    print(f"    IMU double integration, horizontal displacement: {np.round(dx_imu,3)} m  |d|={np.linalg.norm(dx_imu):.3f} m")
    print(f"    UWB horizontal displacement                    : {np.round(dx_uwb,3)} m  |d|={np.linalg.norm(dx_uwb):.3f} m")
    print(f"    end velocity from the IMU: {np.round(v[-1],3)} m/s |v|={np.linalg.norm(v[-1]):.3f}")
    print(f"    peak |a - bias| in the window: {np.abs(awc[(t>=lo)&(t<=hi)]).max():.1f} m/s^2; "
          f"peak |a| raw: {np.abs(a[(t>=lo)&(t<=hi)]).max():.1f} m/s^2")

print("\n=== 4. bias sensitivity (pure integration, no correction) ===")
for b in (0.005, 0.01, 0.02, 0.05, 0.1):
    print(f"  bias {b:5.3f} m/s^2 -> velocity error {b*1:6.3f} m/s after 1 s, {b*5:6.3f} after 5 s; "
          f"position error {0.5*b*1:7.4f} m after 1 s, {0.5*b*25:6.3f} m after 5 s, {0.5*b*100:7.2f} m after 10 s")
print("\n  D5 root linear velocity state std for comparison: 0.303, 0.018, 0.119 m/s")
