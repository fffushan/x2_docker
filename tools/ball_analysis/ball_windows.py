import csv, importlib.util
from pathlib import Path
import numpy as np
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
mount_t = np.array([0.067995, 0.029784, 0.05]); mount_r = rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
feets = [g for g in range(m.ngeom)
         if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii = np.array([m.geom_size[g][0] for g in feets])
def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    h = d.xmat[head].reshape(3,3).copy()
    return d.geom_xpos[feets].copy(), h @ mount_r, d.xpos[head] + h @ mount_t
def to_world(ts, p):
    q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
    k = int(np.argmin(np.abs(wall - ts)))
    rot = rr.quat_to_matrix(*QW[k]); feet, cam_r, cam_t = fk(q)
    fw = feet @ rot.T; pelvis = np.empty(3)
    pelvis[:2] = -fw.mean(0)[:2]; pelvis[2] = -float((fw[:,2]-radii).min())
    return pelvis + rot @ (cam_t + cam_r @ p)

raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
stand = np.nonzero(width == 102)[0]; ten = np.nonzero(width == 112)[0]
eng_s = wall[stand[-1]]; eng_t = wall[ten[0]]; stop = wall[ten[-1]]
print("a+3 lane ends %.2f, a+t starts %.2f, stop %.2f (run-relative %.1f / %.1f / %.1f)" % (
    eng_s, eng_t, stop, eng_s-wall[0], eng_t-wall[0], stop-wall[0]))

def report(label, lo, hi):
    s = [(ts,p) for ts,p in raw if lo <= ts <= hi]
    if len(s) < 3: print(f"{label}: {len(s)} samples - too few"); return
    W = np.array([to_world(ts,p) for ts,p in s]); t = np.array([ts for ts,_ in s])
    st = np.linalg.norm(np.diff(W,axis=0),axis=1)
    print(f"{label}: {len(s)} samples in {t[-1]-t[0]:.1f} s ({(len(s)-1)/max(t[-1]-t[0],1e-9):.1f} Hz)")
    print("   range p-p mm : %.1f / %.1f / %.1f     std mm: %.1f / %.1f / %.1f" % (
        *[1000*(W[:,k].max()-W[:,k].min()) for k in range(3)], *[1000*W[:,k].std() for k in range(3)]))
    print("   residual about the mean (p-p) mm: %.1f / %.1f / %.1f" % tuple(
        1000*(np.abs(W[:,k]-W[:,k].mean()).max()*2) for k in range(3)))
    if len(st): print("   step mm: p50 %.1f p90 %.1f max %.1f" % (1000*np.median(st), 1000*np.percentile(st,90), 1000*st.max()))

report("a+3 last 5 s ", eng_s-5, eng_s)
report("a+3 last 9 s ", eng_s-9, eng_s)
report("a+t first 5 s", eng_t, eng_t+5)
report("a+t last 5 s ", stop-5, stop)
report("a+t all      ", eng_t, stop)
