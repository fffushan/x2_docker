import csv, importlib.util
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
def head_pose(q):
    d.qpos[:] = m.qpos0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    h = d.xmat[head].reshape(3,3).copy()
    return h @ rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
stand = np.nonzero(width == 102)[0]; ten = np.nonzero(width == 112)[0]
eng_s, eng_t, stop = wall[stand[-1]], wall[ten[0]], wall[ten[-1]]

def stats(label, lo, hi):
    s = [(ts,p) for ts,p in raw if lo <= ts <= hi]
    if len(s) < 3: print(label, "too few"); return
    P = np.array([p for _,p in s]); t = np.array([ts for ts,_ in s])
    # head attitude sweep over the window, and the stand-off distance
    rots = [head_pose(np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])) for ts,_ in s]
    rel = [np.degrees(np.arccos(np.clip((np.trace(r0 @ r.T)-1)/2, -1, 1))) for r in rots for r0 in rots[:1]]
    dist = np.linalg.norm(P, axis=1)
    print(f"{label}: {len(s)} samples")
    print("   camera-frame std mm      : %.1f / %.1f / %.1f   (z = depth)" % tuple(1000*P[:,k].std() for k in range(3)))
    print("   camera-frame range mm    : %.1f / %.1f / %.1f" % tuple(1000*(P[:,k].max()-P[:,k].min()) for k in range(3)))
    print("   stand-off distance m     : p50 %.3f  range %.3f-%.3f" % (np.median(dist), dist.min(), dist.max()))
    print("   head rotation from first sample: max %.1f deg" % max(rel))
stats("a+3 last 5 s", eng_s-5, eng_s)
stats("a+t all     ", eng_t, stop)
