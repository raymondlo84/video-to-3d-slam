#!/usr/bin/env python3
"""Export COLMAP sparse model points (points3D.txt) -> binary PLY (x,y,z,rgb).
Usage: sparse_ply_export.py <model_dir_txt> <out.ply>
"""
import sys
import numpy as np

model_dir, outp = sys.argv[1], sys.argv[2]
pts = []
with open(model_dir + "/points3D.txt") as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        p = line.split()
        # POINT3D_ID X Y Z R G B ERROR TRACK[]
        pts.append((float(p[1]), float(p[2]), float(p[3]),
                    int(p[4]), int(p[5]), int(p[6])))
X = np.array([[a, b, c] for a, b, c, *_ in pts], dtype=np.float64)
C = np.array([[d, e, g] for *_, d, e, g in pts], dtype=np.uint8)
print(f"exported {len(X):,} sparse points")

with open(outp, 'wb') as f:
    f.write(b"ply\nformat binary_little_endian 1.0\n")
    f.write(f"element vertex {len(X)}\n".encode())
    f.write(b"property float x\nproperty float y\nproperty float z\n")
    f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write(b"end_header\n")
    buf = np.empty(len(X), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                  ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    buf['x'], buf['y'], buf['z'] = X[:, 0], X[:, 1], X[:, 2]
    buf['red'], buf['green'], buf['blue'] = C[:, 0], C[:, 1], C[:, 2]
    buf.tofile(f)
print("wrote", outp)