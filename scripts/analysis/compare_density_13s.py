#!/usr/bin/env python3
"""Quantify density improvement in the 13-14s region: project old vs new cloud
from the same camera pose and count in-frame points."""
import json
import numpy as np

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def load_ply_xyz(path, cap=3_200_000):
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
        data = np.fromfile(f, dtype=rec, count=n)
    return np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64), n

tj = json.load(open("web/trajectory_v2.json"))
imgs = tj["images"]
fx = tj["focal_px"] * (1280/1920)   # render at 1280 wide
cx, cy = 640.0, 360.0

# pose at t=13.5s -> index 108 (8fps); also t=14.0 -> 112
for label, idx in [("t=13.5s", 108), ("t=14.0s", 112)]:
    im = imgs[idx]
    R = quat_to_R(im["q"])
    C = -R.T @ np.array(im["t"])
    # view dir = R^T [0,0,1]; build camera basis (x right, y down, z fwd) same as renderer
    print(f"--- {label} (keyframe {idx}) ---")
    for name, path in [("OLD (880k)", "web/dense.ply"), ("NEW (3M)", "web/dense_v2.ply")]:
        X, n = load_ply_xyz(path)
        Xc = (X - C) @ R          # world->camera
        z = Xc[:, 2]
        keep = z > 0.1
        idx_keep = np.where(keep)[0]
        u = fx * Xc[keep, 0] / z[keep] + cx
        v = fx * Xc[keep, 1] / z[keep] + cy
        inframe = (u >= 0) & (u < 1280) & (v >= 0) & (v < 720)
        vis = np.zeros(len(X), bool)
        vis[idx_keep[inframe]] = True
        print(f"  {name}: {vis.sum():,} visible in frame ({100*vis.sum()/n:.1f}% of cloud)")