"""Is the apparent ball motion the estimator, or the camera->pelvis transform?

The ball was held still in the world during both lanes.  A correct transform must return the same
world point for every sample.  Fit the six camera-in-head parameters (mount xyz + rpy) and a time
offset, and see whether the residual collapses to the estimator's own noise floor.
"""
import csv, importlib.util
import numpy as np
from scipy.optimize import least_squares
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
import mujoco

rows = list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall = np.array([float(r["t_wall"]) for r in rows])
width = np.array([int(r["true_observation_width"] or 0) for r in rows])
J = np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])
QW = np.array([[float(r[f"quat_{c}"]) for c in ("w","x","y","z")] for r in rows])
m = mujoco.MjModel.from_xml_path(str(rr.DEFAULT_MODEL)); d = mujoco.MjData(m)
qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j] for j in range(m.njnt)}
head = m.body("head_pitch_link").id
feets = [g for g in range(m.ngeom)
         if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii = np.array([m.geom_size[g][0] for g in feets])

def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    return (d.geom_xpos[feets].copy(), d.xmat[head].reshape(3,3).copy(), d.xpos[head].copy())

raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
stand = np.nonzero(width == 102)[0]; ten = np.nonzero(width == 112)[0]
W = {"a+3 last 5 s": (wall[stand[-1]]-5, wall[stand[-1]]), "a+t": (wall[ten[0]], wall[ten[-1]])}

def build(lo, hi, tau=0.0):
    s = [(ts, p) for ts, p in raw if lo <= ts <= hi]
    out = []
    for ts, p in s:
        tq = ts + tau
        q = np.array([np.interp(tq, wall, J[:, j]) for j in range(31)])
        k = int(np.argmin(np.abs(wall - tq)))
        rot = rr.quat_to_matrix(*QW[k])
        feet, Rh, th = fk(q)
        fw = feet @ rot.T
        pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
        out.append((np.array([ts]), pel, rot, Rh, th, p))
    return out

def world(samples, tm, rmc):
    Rmc = rr.rpy_to_matrix(*rmc)
    return np.array([pel + rot @ (th + Rh @ (tm + Rmc @ p)) for _, pel, rot, Rh, th, p in samples])

def cost(x, samples):
    return (world(samples, x[:3], x[3:6]) - world(samples, x[:3], x[3:6]).mean(0)).ravel()

CUR = np.array([0.067995, 0.029784, 0.05, -1.5708, 0.0, -1.574])  # tennis_frame.h kCameraMount*
for name, (lo, hi) in W.items():
    S = build(lo, hi)
    if len(S) < 8: print(name, "too few samples"); continue
    base = world(S, CUR[:3], CUR[3:])
    r0 = base - base.mean(0)
    best = least_squares(cost, CUR, args=(S,), xtol=1e-12, ftol=1e-12, max_nfev=400)
    fit = world(S, best.x[:3], best.x[3:]); r1 = fit - fit.mean(0)
    print(f"\n=== {name}: {len(S)} samples ===")
    print("  measured constant (tennis_frame.h): ", np.round(CUR, 4))
    print("  before: p-p mm %.1f / %.1f / %.1f   std %.1f / %.1f / %.1f" % (
        *[1000*(base[:,k].max()-base[:,k].min()) for k in range(3)], *[1000*base[:,k].std() for k in range(3)]))
    print("  after : p-p mm %.1f / %.1f / %.1f   std %.1f / %.1f / %.1f" % (
        *[1000*(fit[:,k].max()-fit[:,k].min()) for k in range(3)], *[1000*fit[:,k].std() for k in range(3)]))
    print("  fitted xyz (m)   :", np.round(best.x[:3], 4), " delta mm:", np.round(1000*(best.x[:3]-CUR[:3]), 1))
    print("  fitted rpy (rad) :", np.round(best.x[3:], 4), " delta deg:", np.round(np.degrees(best.x[3:]-CUR[3:]), 1))
