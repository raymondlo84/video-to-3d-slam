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

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

Cs = np.array([-quat_to_R(im["q"]).T @ np.array(im["t"]) for im in imgs])
Ds = np.array([quat_to_R(im["q"]).T @ np.array([0.,0.,1.]) for im in imgs])

A = np.zeros((3,3)); b = np.zeros(3)
for C, d in zip(Cs, Ds):
    M = np.eye(3) - np.outer(d, d)
    A += M; b += M @ C
conv = np.linalg.solve(A, b)
print("convergence point:", np.round(conv, 2))

def count_within(P, r):
    return int((np.linalg.norm(X - P, axis=1) < r).sum())
def nearest(P):
    d = np.linalg.norm(X - P, axis=1)
    i = int(d.argmin())
    return float(d[i]), X[i]

# 1) nearest cloud point to convergence
dmin, pmin = nearest(conv)
print(f"nearest cloud point to conv: {dmin:.2f} u at {np.round(pmin,2)}")

# 2) density rings around conv
for r in [1, 2, 3, 4, 6, 8]:
    print(f"  pts within {r}u of conv: {count_within(conv, r)}")

# 3) trajectory vs conv: min distance, first/last camera positions
dtraj = np.linalg.norm(Cs - conv, axis=1)
print(f"\ntrajectory: min dist to conv = {dtraj.min():.2f} (keyframe {dtraj.argmin()}), "
      f"start dist = {dtraj[0]:.2f}, end dist = {dtraj[-1]:.2f}")
print("first cam:", np.round(Cs[0],2), " last cam:", np.round(Cs[-1],2))

# 4) cloud bbox & where conv sits in it
lo, hi = np.percentile(X, [1, 99], axis=0)
print("\ncloud p1-p99 bbox lo:", np.round(lo,1), "hi:", np.round(hi,1))
print("conv inside bbox:", bool(np.all(conv >= lo) and np.all(conv <= hi)))

# 5) densest horizontal cells (2u grid) near conv height band
cell = 2.0
keys = np.floor((X - lo) / cell).astype(int)
hk = keys[:,0]*100000 + keys[:,1]*317 + keys[:,2]
uk, inv, cnts = np.unique(hk, return_inverse=True, return_counts=True)
top = np.argsort(cnts)[-12:][::-1]
print("\ndensest 2u cells (count, cell-center world):")
for t in top:
    c = uk[t]
    wx = (c // 100000) * cell + lo[0] + cell/2
    rem = c % 100000
    wy = (rem // 317) * cell + lo[1] + cell/2
    wz = (rem % 317) * cell + lo[2] + cell/2
    d = np.linalg.norm(np.array([wx,wy,wz]) - conv)
    print(f"  {cnts[t]:6d}  at [{wx:7.1f} {wy:7.1f} {wz:7.1f}]  dist_to_conv={d:6.1f}")