import numpy as np, math
d = np.genfromtxt('out/uwb_pose.csv', delimiter=',', names=True)
bt = d['bag_t']; t = bt - bt[0]
px, py = d['px'], d['py']
q = np.column_stack([d['qx'], d['qy'], d['qz'], d['qw']])
yaw = np.degrees(np.unwrap(np.radians([math.degrees(math.atan2(2*(x[3]*x[2]+x[0]*x[1]), 1-2*(x[1]**2+x[2]**2))) for x in q])))
imu = np.genfromtxt('out/imu.csv', delimiter=',', names=True)
it = imu['t'] - bt[0]; wz = np.rad2deg(imu['wz']); wx = np.rad2deg(imu['wx']); wy = np.rad2deg(imu['wy'])
live = t > 0.5
print(f"{'t':>7} {'px':>7} {'py':>7} {'yaw':>8} {'dyaw/s':>8} | {'gyro wz mean':>12} {'wz min':>8} {'wz max':>8} | {'|w_norm| max':>12}")
for i in np.where(live)[0][:40]:
    if i == 0: continue
    dt = t[i]-t[i-1]
    if dt < 0.3: continue
    m = (it >= t[i-1]) & (it <= t[i])
    if not m.any(): continue
    norm = np.sqrt(wx**2+wy**2+wz**2)[m]
    print(f"{t[i]:7.2f} {px[i]:7.3f} {py[i]:7.3f} {yaw[i]:8.1f} {(yaw[i]-yaw[i-1])/dt:8.1f} | "
          f"{wz[m].mean():12.1f} {wz[m].min():8.1f} {wz[m].max():8.1f} | {norm.max():12.1f}")
