#!/usr/bin/env python3
"""Sanity check: trajectory camera centers (raw C) must sit inside the cloud bbox."""
import json
import numpy as np

def ply_bbox(path, sample=400_000):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        assert b'binary_little_endian' in f.readline()
        n = None; props = []
        dt_map = {b'float': ('f4', 4), b'double': ('f8', 8), b'uchar': ('u1', 1),
                  b'int': ('i4', 4), b'short': ('i2', 2), b'ushort': ('u2', 2)}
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
        rng = np.random.default_rng(0)
        idx = rng.choice(n, min(sample, n), replace=False) if n > sample else np.arange(n)
        idx.sort()
        f.seek(f.tell())  # sequential read is fine for our sizes
        data = np.fromfile(f, dtype=rec, count=n)
    return (np.stack([data['x'], data['y'], data['z']], 1).min(0),
            np.stack([data['x'], data['y'], data['z']], 1).max(0), n)

for traj_path, ply_path in [("web/trajectory_v2.json", "web/sparse_v2.ply"),
                            ("web/trajectory_v2.json", "web/dense_v2.ply")]:
    tj = json.load(open(traj_path))
    C = np.array([im["C"] for im in tj["images"]])
    lo, hi, n = ply_bbox(ply_path)
    inside = ((C >= lo - 1e-6).all(1) & (C <= hi + 1e-6).all(1)).mean()
    print(f"{traj_path} vs {ply_path} ({n:,} pts)")
    print(f"  cloud bbox lo={lo.round(2)} hi={hi.round(2)}")
    print(f"  traj  C   lo={C.min(0).round(2)} hi={C.max(0).round(2)}")
    print(f"  camera centers inside cloud bbox: {100*inside:.1f}%")