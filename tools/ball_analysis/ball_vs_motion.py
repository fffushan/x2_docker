"""Is the ball error a linear function of the robot's own movement?

The ball was held still, so the residual of the reconstructed world position IS the error.
Regress it on the kinematic signals, report honest cross-validated R^2, then look at the
oscillation that the racket drives.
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
ten = np.nonzero(width == 112)[0]; lo, hi = wall[ten[0]], wall[ten[-1]]
S = [(ts, p) for ts, p in raw if lo <= ts <= hi]

names = ["head_yaw","head_pitch","waist_yaw","waist_pitch","waist_roll",
         "cam_x","cam_y","cam_z","plate_x","plate_y","plate_z","stand_off"]
F = []; W = []; T = []
JA = rr.JOINTS.index
for ts, p in S:
    q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
    k = int(np.argmin(np.abs(wall - ts))); R = rr.quat_to_matrix(*QW[k])
    feet, Rh, th, plate = fk(q); fw = feet @ R.T
    pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
    cam_R = Rh @ RMC; cam_t = pel + R @ (th + Rh @ TM)
    W.append(pel + R @ (th + Rh @ (TM + RMC @ p)))
    F.append([q[JA("head_yaw_joint")], q[JA("head_pitch_joint")], q[JA("waist_yaw_joint")],
              q[JA("waist_pitch_joint")], q[JA("waist_roll_joint")],
              cam_t[0], cam_t[1], cam_t[2], plate[0], plate[1], plate[2], np.linalg.norm(p)])
    T.append(ts)
W = np.array(W); F = np.array(F); T = np.array(T)
E = W - W.mean(0)                      # the error, since the ball did not move

print("=== simple correlation with the ball error (141 samples, ball held still) ===")
print("  feature        corr_x  corr_y  corr_z")
for i, n in enumerate(names):
    c = [np.corrcoef(F[:, i], E[:, k])[0, 1] for k in range(3)]
    print("  %-13s %+6.2f  %+6.2f  %+6.2f" % (n, *c))

def loo_r2(X, y):
    """Leave-one-out R^2 of a linear fit: honest about 141 samples and few features."""
    n = len(y); pred = np.zeros(n)
    A = np.c_[np.ones(n), X]
    for i in range(n):
        k = np.arange(n) != i
        beta, *_ = np.linalg.lstsq(A[k], y[k], rcond=None)
        pred[i] = A[i] @ beta
    ss = np.sum((y - y.mean())**2)
    return 1 - np.sum((y - pred)**2) / ss

print("\n=== linear model, leave-one-out R^2 (0 = no predictive value) ===")
print("  features                        Rx2    Ry2    Rz2")
for label, cols in (("head yaw + pitch", [0, 1]),
                    ("waist yaw + pitch + roll", [2, 3, 4]),
                    ("head + waist (5)", [0, 1, 2, 3, 4]),
                    ("camera position (3)", [5, 6, 7]),
                    ("plate position (3)", [8, 9, 10]),
                    ("head + waist + camera (8)", [0, 1, 2, 3, 4, 5, 6, 7])):
    r2 = [loo_r2(F[:, cols], E[:, k]) for k in range(3)]
    print("  %-31s %+5.2f  %+5.2f  %+5.2f" % (label, *r2))

# phase of the ball error against the racket's fore-aft swing
print("\n=== oscillation at the swing rate ===")
for sig, label in ((E[:, 0], "ball error x"), (E[:, 1], "ball error y"), (E[:, 2], "ball error z")):
    freq = np.linspace(0.5, 2.5, 400)
    amp = [abs(np.sum(sig * np.exp(-2j*np.pi*f*(T-T[0])))) for f in freq]
    f0 = freq[int(np.argmax(amp))]
    ph = np.angle(np.sum(sig * np.exp(-2j*np.pi*f0*(T-T[0]))))
    print("  %-12s peak at %.2f Hz, amplitude %4.1f mm, phase %+6.1f deg"
          % (label, f0, 2000*np.max(amp)/len(sig), np.degrees(ph)))
ref = F[:, 8] - F[:, 8].mean()
amp = [abs(np.sum(ref * np.exp(-2j*np.pi*f*(T-T[0])))) for f in np.linspace(0.5, 2.5, 400)]
f0 = np.linspace(0.5, 2.5, 400)[int(np.argmax(amp))]
ph_ref = np.angle(np.sum(ref * np.exp(-2j*np.pi*f0*(T-T[0]))))
print("  plate x      peak at %.2f Hz, amplitude %4.1f mm, phase %+6.1f deg"
      % (f0, 2000*max(amp)/len(ref), np.degrees(ph_ref)))
for k, ax in enumerate("xyz"):
    ph = np.angle(np.sum(E[:, k] * np.exp(-2j*np.pi*f0*(T-T[0]))))
    print("  phase lag of ball error %s behind the racket: %+6.1f deg" % (ax, np.degrees(ph_ref - ph)))
