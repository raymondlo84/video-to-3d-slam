#!/usr/bin/env python3
"""Downsample a big PLY for the web viewer: voxel-grid filter + random cap.
Usage: python3 downsample_ply.py in.ply out.ply [max_points=3000000] [voxel=0.02]
Writes binary_little_endian PLY (x,y,z float + rgb uchar), COLMAP-style.
"""
import sys, struct
import numpy as np

inp, outp = sys.argv[1], sys.argv[2]
max_points = int(sys.argv[3]) if len(sys.argv) > 3 else 3_000_000
voxel = float(sys.argv[4]) if len(sys.argv) > 4 else 0.02

# --- parse header ---
with open(inp, 'rb') as f:
    assert f.readline().strip() == b'ply'
    assert b'binary_little_endian' in f.readline()
    n = None; props = []
    dt_map = {b'float':('f4',4), b'float32':('f4',4), b'double':('f8',8),
              b'uint':('u4',4), b'uchar':('u1',1), b'ubyte':('u1',1),
              b'int':('i4',4), b'short':('i2',2), b'ushort':('u2',2),
              b'uint8':('u1',1), b'int8':('i1',1)}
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
has_c = 'red' in data.dtype.names
if has_c:
    C = np.stack([data['red'], data['green'], data['blue']], 1).astype(np.uint8)
else:
    C = np.full((len(X), 3), 190, np.uint8)
print(f"loaded {len(X):,} points")

# voxel grid downsample
if voxel > 0:
    keys = np.floor(X / voxel).astype(np.int64)
    # hash rows
    h = ((keys[:,0]*73856093) ^ (keys[:,1]*19349663) ^ (keys[:,2]*83492791))
    _, uniq = np.unique(h, return_index=True)
    keep = np.sort(uniq)
    X, C = X[keep], C[keep]
    print(f"voxel {voxel}: {len(X):,} points")

if len(X) > max_points:
    idx = np.random.default_rng(0).choice(len(X), max_points, replace=False)
    X, C = X[np.sort(idx)], C[np.sort(idx)]
    print(f"capped: {len(X):,} points")

with open(outp, 'wb') as f:
    f.write(b"ply\nformat binary_little_endian 1.0\n")
    f.write(f"element vertex {len(X)}\n".encode())
    f.write(b"property float x\nproperty float y\nproperty float z\n")
    f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write(b"end_header\n")
    buf = np.empty(len(X), dtype=[('x','<f4'),('y','<f4'),('z','<f4'),
                                  ('red','u1'),('green','u1'),('blue','u1')])
    buf['x'], buf['y'], buf['z'] = X[:,0], X[:,1], X[:,2]
    buf['red'], buf['green'], buf['blue'] = C[:,0], C[:,1], C[:,2]
    buf.tofile(f)
print("wrote", outp)