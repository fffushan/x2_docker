import csv, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("rr", "tools/replay_run.py")
rr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rr)
rows = list(csv.DictReader(open("/home/agiuser/data/robot234_runs/samples_20261108T075430Z.csv")))
wall = np.array([float(r["t_wall"]) for r in rows])
width = np.array([int(r["true_observation_width"] or 0) for r in rows])
ten = np.nonzero(width == 112)[0]; stand = np.nonzero(width == 102)[0]
eng_t, stop = wall[ten[0]], wall[ten[-1]]
raw = sorted(((int(r["stamp_ns"])*1e-9, np.array([float(r["x"]),float(r["y"]),float(r["z"])]))
              for r in csv.DictReader(open("/home/agiuser/data/robot234_runs/points_ess_new.csv"))), key=lambda a: a[0])
s = [(ts,p) for ts,p in raw if eng_t <= ts <= stop]
t = np.array([ts for ts,_ in s]) - eng_t
P = np.array([p for _,p in s]); dist = np.linalg.norm(P, axis=1)
print("a+t: stand-off distance over time, per 2.5 s bucket (median / min-max):")
for b in range(0, 18, 2):
    k = (t >= b) & (t < b + 2.5)
    if k.sum() >= 2:
        print(f"  t={b:4.1f}-{b+2.5:4.1f} s  n={k.sum():3d}  median {np.median(dist[k]):.3f} m  [{dist[k].min():.3f}, {dist[k].max():.3f}]")
d = np.diff(P[:,2]); print("depth step mm: p50 %.1f p90 %.1f max %.1f" % (1000*np.median(np.abs(d)), 1000*np.percentile(np.abs(d),90), 1000*np.abs(d).max()))
# oscillation? correlate depth with racket fore-aft motion is separate; check zero crossings of depth about its mean
z = P[:,2] - P[:,2].mean(); zc = np.sum(np.diff(np.sign(z)) != 0)
print("depth zero crossings: %d in %.1f s -> ~%.2f Hz" % (zc, t[-1]-t[0], zc/2/max(t[-1]-t[0],1e-9)))
