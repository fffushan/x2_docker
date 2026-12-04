"""Does the camera really translate by as much as the measured stand-off swings?"""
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
head = m.body("head_pitch_link").id
feets = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii = np.array([m.geom_size[g][0] for g in feets])
TM = np.array([0.067995, 0.029784, 0.05]); RMC = rr.rpy_to_matrix(-1.5708, 0.0, -1.574)
def fk(q):
    d.qpos[:] = m.qpos0; d.qpos[2] = 0.0
    for name, v in zip(rr.JOINTS, q, strict=True): d.qpos[qadr[name]] = v
    mujoco.mj_forward(m, d)
    Rh = d.xmat[head].reshape(3,3).copy(); th = d.xpos[head].copy()
    return d.geom_xpos[feets].copy(), Rh, th
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
ten = np.nonzero(width == 112)[0]; lo, hi = wall[ten[0]], wall[ten[-1]]
S = [(ts, p) for ts, p in raw if lo <= ts <= hi]
cam, ball, depth = [], [], []
for ts, p in S:
    q = np.array([np.interp(ts, wall, J[:, j]) for j in range(31)])
    k = int(np.argmin(np.abs(wall - ts))); R = rr.quat_to_matrix(*QW[k])
    feet, Rh, th = fk(q); fw = feet @ R.T
    pel = np.empty(3); pel[:2] = -fw.mean(0)[:2]; pel[2] = -float((fw[:,2]-radii).min())
    cam_R = Rh @ RMC
    cam_t = pel + R @ (th + Rh @ TM)
    b = pel + R @ (th + Rh @ (TM + RMC @ p))
    cam.append(cam_t); ball.append(b); depth.append(np.linalg.norm(p))
cam=np.array(cam); ball=np.array(ball); depth=np.array(depth)
W = ball.mean(0); c0 = cam.mean(0)
view = (W - c0)/np.linalg.norm(W - c0)
print("a+t, %d samples, ball held still" % len(depth))
print("  camera path: p-p mm %.1f / %.1f / %.1f  (world xyz)" % tuple(1000*np.ptp(cam,axis=0)))
proj = (cam - c0) @ view
print("  camera translation along the view axis: p-p %.1f mm  std %.1f mm" % (1000*np.ptp(proj), 1000*proj.std()))
print("  measured stand-off (camera-frame |p|): p-p %.1f mm  std %.1f mm" % (1000*np.ptp(depth), 1000*depth.std()))
print("  stand-off change predicted by that camera motion: %.1f mm (camera moving towards the ball shortens it)"
      % (1000*np.ptp(proj)))
print("  reconstructed ball world p-p: %.1f / %.1f / %.1f mm" % tuple(1000*np.ptp(ball,axis=0)))
print("  correlation(stand-off, camera view-axis translation) = %+.2f" % np.corrcoef(depth, proj)[0,1])
