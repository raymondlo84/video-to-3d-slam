import json
import numpy as np

def load_ply_xyz(path, cap=400000):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        assert b'binary_little_endian' in f.readline()
        n = None; props = []
        dt_map = {b'float':('f4',4), b'float32':('f4',4), b'double':('f8',8),
                  b'uint':('u4',4), b'uchar':('u1',1), b'ubyte':('u1',1),
                  b'int':('i4',4), b'short':('i2',2), b'ushort':('u2',2)}
        while True:
            line = f.readline().strip()
            if line.startswith(b'element vertex'):
                n = int(line.split()[-1])
            elif line.startswith(b'property '):
                p = line.split()
                dt, sz = dt_map[p[1]]
                props.append((p[2].decode(), dt))
            elif line.startswith(b'end_header'):
                break
        rec = np.dtype([(a, b) for a, b in props])
        data = np.fromfile(f, dtype=rec, count=n)
    X = np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64)
    if len(X) > cap:
        X = X[np.random.default_rng(0).choice(len(X), cap, replace=False)]
    return X

X = load_ply_xyz("web/dense.ply")
tj = json.load(open("web/trajectory4.json"))
imgs = tj["images"]
n = len(imgs)

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

Cs, Ds = [], []
for im in imgs:
    R = quat_to_R(im["q"])
    Cs.append(-R.T @ np.array(im["t"]))
    Ds.append(R.T @ np.array([0.0, 0.0, 1.0]))
Cs = np.array(Cs); Ds = np.array(Ds)

def ls_intersect(idx):
    A = np.zeros((3,3)); b = np.zeros(3)
    for i in idx:
        d = Ds[i]; M = np.eye(3) - np.outer(d, d)
        A += M; b += M @ Cs[i]
    return np.linalg.solve(A, b)

full = ls_intersect(range(n))
print("full LSQ intersection:", np.round(full, 2))

# RANSAC consensus
rng = np.random.default_rng(1)
sols = []
for _ in range(300):
    idx = rng.choice(n, 25, replace=False)
    try:
        sols.append(ls_intersect(idx))
    except np.linalg.LinAlgError:
        pass
sols = np.array(sols)
med = np.median(sols, axis=0)
# consensus: solutions near the median
d = np.linalg.norm(sols - med, axis=1)
cons = sols[d < np.percentile(d, 30)]
cons_pt = cons.mean(axis=0)
print(f"RANSAC median: {np.round(med,2)}  consensus(n={len(cons)}): {np.round(cons_pt,2)}")

# density scan along keyframe-80 ray (t=20s, display clearly framed)
print("\ndensity along ray from keyframe 80 (t=20s):")
C80, d80 = Cs[80], Ds[80]
best = None
for s in np.arange(1, 13, 0.5):
    P = C80 + d80 * s
    r = np.linalg.norm(X - P, axis=1)
    cnt = (r < 2.0).sum()
    bar = "#" * min(cnt // 200, 60)
    print(f"  s={s:5.1f}  pts<2.0u: {cnt:6d}  {bar}")
    if best is None or cnt > best[1]:
        best = (s, cnt)
print(f"peak at s={best[0]} -> P={np.round(C80 + d80*best[0], 2)}")

# also keyframe 2 (t=0.5s, bear display framed)
print("\ndensity along ray from keyframe 2 (t=0.5s):")
C2, d2 = Cs[2], Ds[2]
best2 = None
for s in np.arange(1, 13, 0.5):
    P = C2 + d2 * s
    cnt = (np.linalg.norm(X - P, axis=1) < 2.0).sum()
    if best2 is None or cnt > best2[1]:
        best2 = (s, cnt)
print(f"peak at s={best2[0]} -> P={np.round(C2 + d2*best2[0], 2)}  pts: {best2[1]}")

# local density at candidates
for label, P in [("full LSQ", full), ("RANSAC consensus", cons_pt),
                 ("kf80 ray peak", C80 + d80*best[0]), ("kf2 ray peak", C2 + d2*best2[0]),
                 ("cloud median", np.median(X, axis=0))]:
    cnt = (np.linalg.norm(X - P, axis=1) < 2.5).sum()
    print(f"density@2.5u  {label:18s}: {cnt:6d}")