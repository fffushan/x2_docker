"""Which part of the chain is wrong?  Fit a correction to one link at a time and watch the world
residual for a ball that was held still."""
import csv, importlib.util
import numpy as np
from scipy.optimize import least_squares
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
import mujoco

rows = list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall = np.array([float(r["t_wall"]) for r in rows]); width = np.array([int(r["true_observation_width"] or 0) for r in rows])
J = np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])
QW = np.array([[float(r[f"quat_{c}"]) for c in ("w","x","y","z")] for r in rows])
m = mujoco.MjModel.from_xml_path(str(rr.DEFAULT_MODEL)); d = mujoco.MjData(m)
qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j] for j in range(m.njnt)}
head = m.body("head_pitch_link").id
feets = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii = np.array([m.geom_size[g][0] for g in feets])
JA = rr.JOINTS.index
def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    return d.geom_xpos[feets].copy(), d.xmat[head].reshape(3,3).copy(), d.xpos[head].copy()
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
ten = np.nonzero(width == 112)[0]; lo, hi = wall[ten[0]], wall[ten[-1]]
S = [(ts, p) for ts, p in raw if lo <= ts <= hi]
TM = np.array([0.067995, 0.029784, 0.05]); RMC = rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
data = []
for ts, p in S:
    q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
    k = int(np.argmin(np.abs(wall - ts))); qw = QW[k]
    R = rr.quat_to_matrix(*qw); feet, Rh, th = fk(q)
    fw = feet @ R.T; pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
    data.append(dict(ts=ts, pel=pel, R=R, Rh=Rh, th=th, p=p, q=q))

def resid(world):
    return (world - world.mean(0)).ravel()
def show(name, world):
    r = world - world.mean(0)
    print("  %-34s p-p mm %6.1f %6.1f %6.1f   std %5.1f %5.1f %5.1f" % (
        name, *[1000*(world[:,k].max()-world[:,k].min()) for k in range(3)],
        *[1000*r[:,k].std() for k in range(3)]))

def base(dd):
    return np.array([dd["pel"] + dd["R"] @ (dd["th"] + dd["Rh"] @ (TM + RMC @ dd["p"])) for dd in data])
print("=== a+t window, %d samples, ball held still ===" % len(data))
show("as built (tennis_frame constants)", base(data))
# joints that move in this window
swing = {n: np.degrees(data[0]["q"][i]) for i, n in enumerate(rr.JOINTS)}
print("  waist yaw/pitch range deg: %.1f / %.1f ; head yaw/pitch range deg: %.1f / %.1f" % (
    np.degrees(np.ptp([dd["q"][JA("waist_yaw_joint")] for dd in data])),
    np.degrees(np.ptp([dd["q"][JA("waist_pitch_joint")] for dd in data])),
    np.degrees(np.ptp([dd["q"][JA("head_yaw_joint")] for dd in data])),
    np.degrees(np.ptp([dd["q"][JA("head_pitch_joint")] for dd in data]))))

# TEST A: the logged quat is the CHEST, not the pelvis: pelvis attitude = quat * waist^-1
def chest_variant(dd):
    q = dd["q"].copy()
    for name in ("waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"):
        q[JA(name)] = 0.0
    feet, Rh, th = fk(q)                      # head with the waist zeroed
    feet0 = dd["R"] @ feet.T
    q2 = dd["q"].copy()
    feet_full, Rh_full, th_full = fk(q2)
    # pelvis attitude implied by treating the quat as the chest: R_pelvis = R_chest * Rw(waist)^T
    Rw = dd["Rh"] @ np.linalg.inv(Rh)          # waist rotation carried inside the head chain
    Rp = dd["R"] @ Rw.T
    fw = feet_full @ Rp.T; pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
    return pel + Rp @ (th_full + Rh_full @ (TM + RMC @ dd["p"]))
show("quat treated as chest (waist removed)", np.array([chest_variant(dd) for dd in data]))

# TEST B: one extra rotation, driven by a chosen joint, absorbed by the camera mount
for jname in ("waist_yaw_joint", "waist_pitch_joint", "head_yaw_joint", "head_pitch_joint"):
    def model(x, jname=jname):
        out = []
        for dd in data:
            ang = dd["q"][JA(jname)]
            Rextra = rr.rpy_to_matrix(x[0]*ang, x[1]*ang, x[2]*ang)
            out.append(dd["pel"] + dd["R"] @ (dd["th"] + dd["Rh"] @ Rextra @ (TM + RMC @ dd["p"])))
        return np.array(out)
    best = least_squares(lambda x: resid(model(x)), [0.0, 0.0, 0.0], xtol=1e-13, ftol=1e-13, max_nfev=300)
    show(f"extra rotation ~ {jname[:-6]} [{np.round(best.x,3)}]", model(best.x))
