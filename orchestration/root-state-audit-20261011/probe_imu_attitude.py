import numpy as np
d = np.genfromtxt('out/imu_torso.csv', delimiter=',', names=True)
t = d['t'] - d['t'][0]
q = np.column_stack([d['qx'],d['qy'],d['qz'],d['qw']])
w = np.column_stack([d['wx'],d['wy'],d['wz']])
print("=== message quaternion resolution ===")
for i,ax in enumerate("xyzw"):
    u = np.unique(q[:,i]); dd = np.diff(u)
    print(f"  q{ax}: {u.size} distinct values, smallest nonzero step {dd[dd>1e-12].min() if (dd>1e-12).any() else float('nan'):.3e}")
wq = np.zeros((len(t),3))
for i in range(1,len(t)):
    qn = q[i-1]/np.linalg.norm(q[i-1]); qdn = (q[i]-q[i-1])/(t[i]-t[i-1])
    wq[i] = 2*(qdn[3]*qn[0]-qdn[0]*qn[3]+qdn[1]*qn[2]-qdn[2]*qn[1]), \
            2*(qdn[3]*qn[1]-qdn[1]*qn[3]+qdn[2]*qn[0]-qdn[0]*qn[2]), \
            2*(qdn[3]*qn[2]-qdn[2]*qn[3]+qdn[0]*qn[1]-qdn[1]*qn[0])
def lowpass(x, fc):
    from math import pi
    Q = 0.7071; w0 = 2*pi*fc; Ts = np.median(np.diff(t)); al = w0*Ts
    b0 = al*al/(1+al/Q+al*al); b1 = 2*b0; b2 = b0
    a1 = 2*(al*al-1)/(1+al/Q+al*al); a2 = (1-al/Q+al*al)/(1+al/Q+al*al)
    y = np.zeros(len(x)); x1=x2=y1=y2=0.0
    for i,v in enumerate(x):
        y0 = b0*v + b1*x1 + b2*x2 - a1*y1 - a2*y2
        x2,x1 = x1,v; y2,y1 = y1,y0; y[i]=y0
    return y
wql = np.column_stack([lowpass(wq[:,i],10.0) for i in range(3)])
wl  = np.column_stack([lowpass(w[:,i],10.0) for i in range(3)])
print("\n=== low-passed (10 Hz) comparison ===")
for i,ax in enumerate("xyz"):
    print(f"  {ax}: corr {np.corrcoef(wql[:,i], wl[:,i])[0,1]:+.3f} RMS diff {np.sqrt(((wql[:,i]-wl[:,i])**2).mean()):.4f} rad/s")
print(f"  gyro |w| max {np.linalg.norm(wl,axis=1).max():.2f}, quat-implied |w| max {np.linalg.norm(wql,axis=1).max():.2f} rad/s")
print("\n=== accelerometer low-pass (impact content) ===")
a = np.column_stack([d['ax'],d['ay'],d['az']]); an = np.linalg.norm(a,axis=1)
print(f"  raw |a|: p50 {np.median(an):.2f} p99 {np.quantile(an,0.99):.2f} max {an.max():.2f} m/s^2")
for fc in (5.,10.,20.,50.):
    y = lowpass(an,fc); still = t<13.0
    print(f"  LP {fc:5.1f} Hz: max {y.max():7.2f} m/s^2  std-at-rest {y[still].std():.4f}")
print("\n=== quaternion yaw (low-passed) vs gyro-integrated yaw ===")
yq = np.degrees(np.unwrap(np.radians([np.degrees(np.arctan2(2*(x[3]*x[2]+x[0]*x[1]),1-2*(x[1]**2+x[2]**2))) for x in q])))
yqb = lowpass(yq - yq[0], 0.5)
bw = w[t<13.0].mean(axis=0)
yg = np.concatenate([[0.0], np.cumsum(np.degrees((w[:-1]+w[1:])/2-bw)[:,2]*np.diff(t))])
print(f"  over the capture: quaternion yaw net {yqb[-1]:+.2f} deg, gyro net {yg[-1]:+.2f} deg")
for lo,hi in ((0,13),(14,31.5),(39.5,52.3)):
    m = (t>=lo)&(t<=hi)
    print(f"  window {lo:5.1f}-{hi:5.1f} s: quaternion yaw change {yqb[m][-1]-yqb[m][0]:+8.2f} deg, gyro {yg[m][-1]-yg[m][0]:+8.2f} deg")
