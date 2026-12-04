import csv, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
import mujoco
rows=list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall=np.array([float(r["t_wall"]) for r in rows]); width=np.array([int(r["true_observation_width"] or 0) for r in rows])
J=np.array([[float(r[f"pos{j}"]) for j in range(31)] for r in rows])
QW=np.array([[float(r[f"quat_{c}"]) for c in ("w","x","y","z")] for r in rows])
m=mujoco.MjModel.from_xml_path(str(rr.DEFAULT_MODEL)); d=mujoco.MjData(m)
qadr={mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_JOINT,j): m.jnt_qposadr[j] for j in range(m.njnt)}
head=m.body("head_pitch_link").id; face=m.site("face_center").id
feets=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.endswith("ankle_roll_link")
       and m.geom_type[g]==mujoco.mjtGeom.mjGEOM_SPHERE and (m.geom_contype[g] or m.geom_conaffinity[g])]
radii=np.array([m.geom_size[g][0] for g in feets])
TM=np.array([0.067995,0.029784,0.05]); RMC=rr.rpy_to_matrix(-1.5708,0.0,-1.574)
JA=rr.JOINTS.index
def fk(q):
    d.qpos[:]=m.qpos0; d.qpos[2]=0.0
    for name,v in zip(rr.JOINTS,q,strict=True): d.qpos[qadr[name]]=v
    mujoco.mj_forward(m,d)
    return d.geom_xpos[feets].copy(), d.xmat[head].reshape(3,3).copy(), d.xpos[head].copy(), d.site_xpos[face].copy()
raw=sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
            for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a:a[0])
ten=np.nonzero(width==112)[0]; lo,hi=wall[ten[0]],wall[ten[-1]]
S=[(ts,p) for ts,p in raw if lo<=ts<=hi]
Wc=[]; T=[]; wy=[]; px=[]; hy=[]
for ts,p in S:
    q=np.array([np.interp(ts,wall,J[:,j]) for j in range(31)])
    k=int(np.argmin(np.abs(wall-ts))); R=rr.quat_to_matrix(*QW[k])
    feet,Rh,th,plate=fk(q); fw=feet@R.T
    pel=np.empty(3); pel[:2]=-fw.mean(0)[:2]; pel[2]=-float((fw[:,2]-radii).min())
    Wc.append(pel+R@(th+Rh@(TM+RMC@p))); T.append(ts)
    wy.append(q[JA("waist_yaw_joint")]); px.append(pel[0]+ (R@plate)[0]); hy.append(q[JA("head_yaw_joint")])
Wc=np.array(Wc); T=np.array(T); E=Wc-Wc.mean(0); wy=np.array(wy); px=np.array(px); hy=np.array(hy)
print("=== variance split of the ball error (ball held still, 17.5 s) ===")
for k,ax in enumerate("xyz"):
    f=np.fft.rfftfreq(len(E),d=np.median(np.diff(T))); P=np.abs(np.fft.rfft(E[:,k]-E[:,k].mean()))**2
    tot=P[1:].sum()
    bands=((0.0,0.5),(0.5,0.9),(0.9,1.4),(1.4,4.0),(4.0,30.0))
    s=" | ".join("%.1f-%.1f Hz %4.1f%%" % (a,b,100*P[(f>=a)&(f<b)].sum()/tot) for a,b in bands)
    print("  error %s: total std %.1f mm | %s" % (ax, 1000*E[:,k].std(), s))
print("\n=== does a lag improve the linear relation? ===")
for label, sig in (("waist yaw", wy), ("head yaw", hy), ("racket x", px)):
    best=(0,0)
    for lag in np.arange(-0.20,0.201,0.010):
        s=np.interp(T-lag, T, sig)          # compare error at t with the signal at t-lag
        c=np.corrcoef(E[:,0], s)[0,1]
        if abs(c)>abs(best[1]): best=(lag,c)
    print("  corr(error_x, %-10s): best %+0.2f at lag %+4.0f ms ; at lag 0: %+0.2f"
          % (label, best[1], 1000*best[0], np.corrcoef(E[:,0], sig)[0,1]))
