import numpy as np, math
d = np.genfromtxt('out/uwb_pose.csv', delimiter=',', names=True)
bt = d['bag_t']; ht_abs = d['hdr_t']
t = bt - bt[0]
q = np.column_stack([d['qx'], d['qy'], d['qz'], d['qw']])
p = np.column_stack([d['px'], d['py']]); pz = d['pz']
yaw_deg = np.array([math.degrees(math.atan2(2*(x[3]*x[2]+x[0]*x[1]), 1-2*(x[1]**2+x[2]**2))) for x in q])
unwrap_deg = np.degrees(np.unwrap(np.radians(yaw_deg)))

print("=== timing and clock (absolute epochs) ===")
print(f"  bag_time - header_stamp, absolute: n={bt.size}")
lat = bt - ht_abs
print(f"    min={lat.min():+.6f} p05={np.quantile(lat,0.05):+.6f} p50={np.median(lat):+.6f} "
      f"p95={np.quantile(lat,0.95):+.6f} max={lat.max():+.6f} s")
print(f"    (a positive value means the header stamp is older than the recorder clock)")
burst = t < 0.5
print(f"  startup burst: {burst.sum()} messages arrive within {t[burst].max()*1000:.1f} ms of the first, "
      f"with header stamps spanning {ht_abs[burst].max()-ht_abs[burst].min():.3f} s")
print(f"  after the burst: {(~burst).sum()} messages")
live = ~burst
lat_live = lat[live]
print(f"    live latency: p05={np.quantile(lat_live,0.05):+.6f} p50={np.median(lat_live):+.6f} "
      f"p95={np.quantile(lat_live,0.95):+.6f} max={lat_live.max():+.6f} s")

tl = t[live]; pl = p[live]; yl = unwrap_deg[live]; dtl = np.diff(tl)
print(f"\n=== live stream only (n={tl.size}) ===")
print(f"  rate: {(tl.size-1)/(tl[-1]-tl[0]):.4f} Hz   dt: p05={np.quantile(dtl,0.05):.4f} "
      f"p50={np.median(dtl):.4f} p95={np.quantile(dtl,0.95):.4f} max={dtl.max():.4f} s")
print(f"  gaps > 1.5 s: {int((dtl>1.5).sum())}")
dp = np.linalg.norm(np.diff(pl, axis=0), axis=1); v = dp/dtl
print(f"  2D path length {dp.sum():.3f} m; speed: p50={np.median(v):.4f} p95={np.quantile(v,0.95):.4f} max={v.max():.4f} m/s")

print("\n=== sample-level structure: is the jitter noise or quantisation? ===")
still = tl < 13.0
ps = pl[still]; ts = tl[still]
print(f"  stationary: {still.sum()} samples, {ts[-1]-ts[0]:.2f} s")
for i, ax in enumerate("xy"):
    c = ps[:, i]
    print(f"    p{ax}: std={c.std(ddof=1)*1000:.1f} mm  min={c.min():.3f} max={c.max():.3f} "
          f"distinct={np.unique(c).size}")
    steps = np.abs(np.diff(c))*1000
    print(f"      |step|: p50={np.median(steps):.1f} p95={np.quantile(steps,0.95):.1f} max={steps.max():.1f} mm  "
          f"(a quantised source would repeat one value)")
    vals, cnt = np.unique(np.round(np.diff(c), 6), return_counts=True)
    print(f"      distinct step sizes: {vals.size}  most common: {vals[np.argsort(-cnt)][:5]}")
vs = np.hypot(*np.diff(ps, axis=0).T)/np.diff(ts)
print(f"  stationary 1 Hz finite-difference speed: p50={np.median(vs):.4f} p95={np.quantile(vs,0.95):.4f} "
      f"max={vs.max():.4f} m/s  (this is the velocity noise floor of the raw topic)")

print("\n=== motion windows: does the pose follow the robot? ===")
w = np.linalg.norm(np.loadtxt('out/imu.csv', delimiter=',', skiprows=1, usecols=(1,2,3)), axis=1)
iwt = np.loadtxt('out/imu.csv', delimiter=',', skiprows=1, usecols=(0,)); iwt = iwt - bt[0]
hot = w > 0.2
idx = np.where(hot)[0]
splits = np.split(idx, np.where(np.diff(idx) > 2500)[0]+1)
for s in splits:
    a, b = iwt[s[0]], iwt[s[-1]]
    sel = (tl >= a-1) & (tl <= b+1)
    if sel.sum() < 3: continue
    seg_p = pl[sel]; seg_t = tl[sel]
    seg_v = np.linalg.norm(np.diff(seg_p, axis=0), axis=1)/np.diff(seg_t)
    seg_y = yl[sel]
    print(f"  IMU window {a:6.2f}..{b:6.2f} s ({b-a:5.2f} s), peak |w|={w[s].max():4.2f} rad/s")
    print(f"    pose: {sel.sum()} samples, 2D path {np.linalg.norm(np.diff(seg_p,axis=0),axis=1).sum():5.2f} m, "
          f"speed p50={np.median(seg_v):.3f} max={seg_v.max():.3f} m/s, yaw {seg_y.min():.1f}..{seg_y.max():.1f} deg")

print("\n=== pose yaw rate vs torso gyro wz (live samples only) ===")
wz = np.loadtxt('out/imu.csv', delimiter=',', skiprows=1, usecols=(3,))
def mean_between(a, b):
    m = (iwt >= a) & (iwt <= b)
    return wz[m].mean() if m.any() else np.nan
rows = []
for i in range(len(dtl)):
    if dtl[i] < 0.5: continue
    rows.append((tl[i], dtl[i], (yl[i+1]-yl[i])/dtl[i], mean_between(tl[i], tl[i+1])))
rows = np.array(rows); ok = ~np.isnan(rows[:,3])
print(f"  {ok.sum()} intervals; correlation = {np.corrcoef(rows[ok,2], np.rad2deg(rows[ok,3]))[0,1]:.3f}")
print(f"  pose yaw rate (deg/s): p50={np.median(rows[:,2]):+.3f} max|.|={np.abs(rows[:,2]).max():.1f}")
print(f"  torso gyro wz (deg/s): p50={np.median(rows[:,3]):+.3f} max|.|={np.abs(rows[:,3]).max():.1f}")

print("\n=== what the diffusion state needs and what the topic provides ===")
print("  state channels 0-2 : root position  -> topic has x, y only; z is yaw in degrees")
print("  state channels 3-8 : root rot6d      -> topic has yaw only; roll=pitch=0 exactly")
print("  state channels 9-14: root vel        -> twist is all zero; not provided")
