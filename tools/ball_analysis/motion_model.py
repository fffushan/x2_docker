"""What part of the ball error is driven by robot motion, and by which motion?

Works in the camera frame: a DIRECTION error and a DEPTH error, because the two have
different physics (pixel centroid vs disparity) and only the direction is nearly
independent of the pelvis-translation assumption.

Reference: the ball did not move, so the truth is a fixed world point W.  Every sample is
compared with the camera-to-W geometry at its own instant.
"""
import csv, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
import mujoco

rows = list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall = np.array([float(r["t_wall"]) for r in rows]); width = np.array([int(r["true_observation_width"] or 0) for r in rows])
J = np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])
QW = np.array([[float(r[f"quat_{c}"]) for c in ("w","x","y","z")] for r in rows])
GY = np.array([[float(r[f"ang_vel_{c}"]) for c in ("x","y","z")] for r in rows])
m = mujoco.MjModel.from_xml_path(str(rr.DEFAULT_MODEL)); d = mujoco.MjData(m)
qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j] for j in range(m.njnt)}
head = m.body("head_pitch_link").id; face = m.site("face_center").id
feets = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii = np.array([m.geom_size[g][0] for g in feets])
TM = np.array([0.067995, 0.029784, 0.05]); RMC = rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    return (d.geom_xpos[feets].copy(), d.xmat[head].reshape(3,3).copy(), d.xpos[head].copy(),
            d.site_xpos[face].copy())
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])

def series(lo, hi):
    S = [(ts, p) for ts, p in raw if lo <= ts <= hi]
    out = []
    for ts, p in S:
        q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
        k = int(np.argmin(np.abs(wall - ts))); R = rr.quat_to_matrix(*QW[k])
        feet, Rh, th, plate = fk(q); fw = feet @ R.T
        pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
        cam_R = Rh @ RMC; cam_t = pel + R @ (th + Rh @ TM)
        out.append(dict(ts=ts, p=p, cam_R=cam_R, cam_t=cam_t, R=R, plate=pel + R @ plate,
                        gyro=GY[k]))
    return out

def analyse(label, lo, hi):
    s = series(lo, hi)
    T = np.array([x["ts"] for x in s]); T -= T[0]
    cam = np.array([x["cam_t"] for x in s])
    on = np.array([x["cam_R"] @ x["p"] for x in s])            # camera -> ball
    D = np.linalg.norm(on, axis=1)
    u = on / D[:, None]
    W = np.mean(np.array([x["cam_t"] for x in s]) + on, axis=0)  # static ball, mean position
    Dp = np.linalg.norm(W - cam, axis=1); up = (W - cam) / Dp[:, None]
    eD = D - Dp                                              # depth error
    ang = np.degrees(np.arccos(np.clip(np.sum(u*up, axis=1), -1, 1)))   # direction error, deg
    dt = np.median(np.diff(T))
    v_cam = np.gradient(cam, axis=0) / dt
    rate_Dp = np.gradient(Dp) / dt                            # d(stand-off)/dt, m/s
    rate_u = np.linalg.norm(np.gradient(u, axis=0), axis=1) / dt   # image-plane angular rate
    plate = np.array([x["plate"] for x in s])
    v_plate = np.linalg.norm(np.gradient(plate, axis=0), axis=1) / dt
    gyro = np.array([x["gyro"] for x in s])
    w_body = np.linalg.norm(gyro, axis=1)
    dv = dict(D=D, eD=eD, ang=ang, v_axis=np.abs(rate_Dp), v_cam=np.linalg.norm(v_cam, axis=1),
              w_body=w_body, img_rate=np.degrees(rate_u), v_plate=v_plate, rate_Dp=rate_Dp)
    print(f"\n=== {label}: {len(s)} samples, {T[-1]:.1f} s ===")
    print("  depth error  p50 %+5.1f mm  std %5.1f  range %+6.1f..%+6.1f" % (
        1000*np.median(eD), 1000*eD.std(), 1000*eD.min(), 1000*eD.max()))
    print("  direction error p50 %4.2f deg  std %4.2f" % (np.median(ang), ang.std()))
    print("  driver            corr(eD)   corr(ang)   p50      max")
    for k in ("v_axis","v_cam","w_body","img_rate","v_plate"):
        v = dv[k]
        print("  %-16s %+7.2f    %+7.2f   %6.3f  %6.3f" % (k, np.corrcoef(eD, v)[0,1],
                                                          np.corrcoef(ang, v)[0,1],
                                                          np.median(v), v.max()))
    # delay model: eD = -delta * dD/dt  (a reported depth that lags its own instant)
    slope = np.polyfit(rate_Dp, eD, 1)[0]
    r = np.corrcoef(rate_Dp, eD)[0,1]
    print("  delay model eD = -delta*dD/dt : delta = %+5.1f ms (corr %+0.2f), residual std %.1f mm -> %.1f mm"
          % (1000*slope, r, 1000*eD.std(), 1000*(eD - slope*rate_Dp).std()))
    return dict(T=T, **dv)

A = analyse("a+3 last 5 s (robot still)", wall[np.nonzero(width==102)[0][-1]]-5, wall[np.nonzero(width==102)[0][-1]])
B = analyse("a+t (robot swinging)", wall[np.nonzero(width==112)[0][0]], wall[np.nonzero(width==112)[0][-1]])

print("\n=== one-parameter motion model, fitted on a+t ===")
x = B["v_axis"]; y = B["eD"]
base = A["eD"].std()
k = np.polyfit(x, np.abs(y), 1)[0]
r2 = 1 - np.var(np.abs(y) - (np.polyfit(x, np.abs(y), 0)[0] + k*x))/np.var(np.abs(y))
print("  |depth error| vs |d(stand-off)/dt|: slope %.1f mm per m/s, corr %+0.2f, base floor %.1f mm"
      % (1000*k, np.corrcoef(x, np.abs(y))[0,1], 1000*base))
print("  quiet samples of a+t (|v_axis| < 0.05 m/s): depth error std %.1f mm (n=%d)"
      % (1000*y[x<0.05].std(), int((x<0.05).sum())))
print("  busy samples  (|v_axis| > 0.15 m/s)       : depth error std %.1f mm (n=%d)"
      % (1000*y[x>0.15].std(), int((x>0.15).sum())))

print("\n=== fit for a simulation term: lateral error against camera speed ===")
for name, S in (("a+3 still", A), ("a+t swing", B), ("both", None)):
    if S is None:
        e = np.r_[A["ang"], B["ang"]]; v = np.r_[A["v_cam"], B["v_cam"]]
        Dm = 0.53
    else:
        e, v = S["ang"], S["v_cam"]; Dm = 0.507 if name.startswith("a+3") else 0.564
    b, a0 = np.polyfit(v, e, 1)
    print("  %-10s n=%3d  sigma_lat = %.2f deg + %.2f deg per m/s   (>%.0f deg/s at 0.4 m/s)"
          % (name, len(e), a0, b, b*0.4))
    print("             in mm at %.3f m: %.1f mm + %.1f mm per m/s"
          % (Dm, np.radians(a0)*1000*Dm, np.radians(b)*1000*Dm))
    # a 2-parameter fit of the standard deviation in two speed classes
    lo, hi = v < 0.02, v > 0.10
    if lo.sum() > 3 and hi.sum() > 3:
        print("             flat-speed classes: v<0.02 -> std %.2f deg (n=%d) ; v>0.10 -> std %.2f deg (n=%d)"
              % (e[lo].std(), lo.sum(), e[hi].std(), hi.sum()))
