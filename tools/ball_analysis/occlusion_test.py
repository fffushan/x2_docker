"""Is the swinging arm in the ball's line of sight?  Then a depth spike is a partial occlusion,
not a transform error."""
import csv, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
import mujoco
rows = list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall = np.array([float(r["t_wall"]) for r in rows]); width = np.array([int(r["true_observation_width"] or 0) for r in rows])
J = np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])
QW = np.array([[float(r[f"quat_{c}"]) for c in ("w","x","y","z")] for r in rows])
m = mujoco.MjModel.from_xml_path(str(rr.DEFAULT_MODEL)); d = mujoco.MjData(m)
qadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j] for j in range(m.njnt)}
head = m.body("head_pitch_link").id; face = m.site("face_center").id
wrist = m.body("right_wrist_roll_link").id
elbowb = m.body("right_elbow_link").id; shoulder = m.body("right_shoulder_pitch_link").id
TM = np.array([0.067995, 0.029784, 0.05]); RMC = rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    Rh = d.xmat[head].reshape(3,3).copy(); th = d.xpos[head].copy()
    cam_R = Rh @ RMC; cam_t = th + Rh @ TM
    plate = d.site_xpos[face].copy()
    arm = [d.xpos[elbowb].copy(), d.xpos[wrist].copy(), d.site_xpos[face].copy()]
    return cam_R, cam_t, plate, arm
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
ten = np.nonzero(width == 112)[0]; lo, hi = wall[ten[0]], wall[ten[-1]]
S = [(ts, p) for ts, p in raw if lo <= ts <= hi]
dep, sep, dmin = [], [], []
for ts, p in S:
    q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
    cam_R, cam_t, plate, arm = fk(q)
    v_ball = cam_R @ p                          # camera -> ball, pelvis axes; |v_ball| = stand-off
    for a in arm:                               # camera -> arm point, same axes
        v = a - cam_t
        sep.append(np.degrees(np.arccos(np.clip(np.dot(v_ball, v) /
                   (np.linalg.norm(v_ball)*np.linalg.norm(v)), -1, 1))))
    v = arm[2] - cam_t
    sep_plate = np.degrees(np.arccos(np.clip(np.dot(v_ball, v) /
                (np.linalg.norm(v_ball)*np.linalg.norm(v)), -1, 1)))
    dep.append(np.linalg.norm(p)); dmin.append(sep_plate)
dep = np.array(dep); sep_plate = np.array(dmin); sep = np.array(sep)
print("a+t, %d samples" % len(dep))
print("  ball stand-off m: min %.3f  max %.3f  std %.3f" % (dep.min(), dep.max(), dep.std()))
print("  angular separation ball<->plate centre as seen by the camera, deg:")
print("    min %.1f  p10 %.1f  median %.1f" % (sep_plate.min(), np.percentile(sep_plate,10), np.median(sep_plate)))
print("  samples with the plate within 10 deg of the ball: %d of %d" % ((sep_plate<10).sum(), len(dep)))
res = dep - np.polyval(np.polyfit(np.arange(len(dep)), dep, 1), np.arange(len(dep)))
print("  corr(depth residual, angular separation to plate) = %+.2f" % np.corrcoef(res, sep_plate)[0,1])
for thr in (10, 15, 20):
    k = sep_plate < thr
    if k.sum() > 3 and (~k).sum() > 3:
        print("    depth std when plate <%d deg away: %5.1f mm   otherwise: %5.1f mm" % (
            thr, 1000*dep[k].std(), 1000*dep[~k].std()))
