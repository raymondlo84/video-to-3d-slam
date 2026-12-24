#!/usr/bin/env python3
"""Adaptive radius outlier removal for binary PLY point clouds (numpy only).

Removes isolated specks/floaters: points with fewer than `min_neighbors`
neighbors within an adaptive radius r. The radius is self-calibrated so the
median neighbor count on a subsample is ~`target`, adapting to the cloud's own
point spacing (no magic constants per scene).

Neighbor counts use a voxel grid (cell = r) with a 27-cell neighborhood — a
superset of the exact radius ball, which is fine for speck detection and
keeps the whole filter O(N log N).

Usage: radius_filter.py in.ply out.ply [min_neighbors=5] [target=12]
"""
import sys
import numpy as np

inp, outp = sys.argv[1], sys.argv[2]
min_neighbors = int(sys.argv[3]) if len(sys.argv) > 3 else 5
target = int(sys.argv[4]) if len(sys.argv) > 4 else 12

def read_ply(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        assert b'binary_little_endian' in f.readline()
        n = None; props = []
        dt_map = {b'float': ('f4', 4), b'float32': ('f4', 4), b'double': ('f8', 8),
                  b'uint': ('u4', 4), b'uchar': ('u1', 1), b'ubyte': ('u1', 1),
                  b'int': ('i4', 4), b'short': ('i2', 2), b'ushort': ('u2', 2),
                  b'int8': ('i1', 1)}
        while True:
            line = f.readline().strip()
            if line.startswith(b'element vertex'):
                n = int(line.split()[-1])
            elif line.startswith(b'property '):
                p = line.split()
                dt, _ = dt_map[p[1]]
                props.append((p[2].decode(), dt))
            elif line.startswith(b'end_header'):
                break
        rec = np.dtype([(a, b) for a, b in props])
        data = np.fromfile(f, dtype=rec, count=n)
    X = np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64)
    if 'red' in data.dtype.names:
        C = np.stack([data['red'], data['green'], data['blue']], 1).astype(np.uint8)
    else:
        C = np.full((len(X), 3), 190, np.uint8)
    return X, C

def neighbor_counts(X, r):
    """Neighbor count per point (excluding self), grid-superset approximation."""
    kf = np.floor(X / r)
    mn = kf.min(0)
    K = (kf - mn).astype(np.int64) + 1          # +1 so -1 shifts stay >= 0
    dims = K.max(0) + 1
    D1, D2 = dims[1] + 2, dims[2] + 2
    packed = (K[:, 0] * D1 + K[:, 1]) * D2 + K[:, 2]
    order = np.argsort(packed, kind='stable')
    sp = packed[order]
    uniq, inv = np.unique(sp, return_inverse=True)
    cnt_uniq = np.bincount(inv)
    Ks = K[order]
    total = np.zeros(len(sp), dtype=np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                kp = Ks + np.array([dx, dy, dz], dtype=np.int64)
                pk = (kp[:, 0] * D1 + kp[:, 1]) * D2 + kp[:, 2]
                idx = np.searchsorted(uniq, pk)
                np.clip(idx, 0, len(uniq) - 1, out=idx)
                hit = uniq[idx] == pk
                total += np.where(hit, cnt_uniq[idx], 0)
    nb = total - 1                               # exclude self
    out = np.empty(len(nb), dtype=np.int64)
    out[order] = nb
    return out

def calibrate_r(X, target=target, samples=20000):
    rng = np.random.default_rng(0)
    S = X[rng.choice(len(X), min(samples, len(X)), replace=False)]
    diag = float(np.linalg.norm(X.max(0) - X.min(0)))
    cands = diag * np.geomspace(2e-4, 8e-3, 28)
    best_r, best_med = None, None
    for r in cands:
        med = float(np.median(neighbor_counts(S, r)))
        if best_med is None or abs(med - target) < abs(best_med - target):
            best_r, best_med = float(r), med
    return best_r, best_med

X, C = read_ply(inp)
print(f"loaded {len(X):,} points", flush=True)
r, med = calibrate_r(X)
print(f"calibrated radius r={r:.4f} (median nb count on subsample: {med})", flush=True)
nb = neighbor_counts(X, r)
keep = nb >= min_neighbors
print(f"ROR: kept {keep.sum():,} / {len(X):,} ({100.0*keep.mean():.1f}%), "
      f"removed {(~keep).sum():,}", flush=True)

with open(outp, 'wb') as f:
    f.write(b"ply\nformat binary_little_endian 1.0\n")
    f.write(f"element vertex {int(keep.sum())}\n".encode())
    f.write(b"property float x\nproperty float y\nproperty float z\n")
    f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write(b"end_header\n")
    buf = np.empty(int(keep.sum()), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                            ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    Xk, Ck = X[keep], C[keep]
    buf['x'], buf['y'], buf['z'] = Xk[:, 0], Xk[:, 1], Xk[:, 2]
    buf['red'], buf['green'], buf['blue'] = Ck[:, 0], Ck[:, 1], Ck[:, 2]
    buf.tofile(f)
print("wrote", outp)
