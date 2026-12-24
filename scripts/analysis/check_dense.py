#!/usr/bin/env python3
"""Render still frames from inside the trajectory using the dense cloud — quality check."""
import json, sys
import numpy as np

ply_path, traj_path = sys.argv[1], sys.argv[2]
out_prefix = sys.argv[3] if len(sys.argv) > 3 else "/tmp/dense_check"
W, H = 960, 540

# load ply
with open(ply_path, 'rb') as f:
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
C = np.stack([data['red'], data['green'], data['blue']], 1).astype(np.uint8)
print(f"{len(X):,} points")
mn, mx = X.min(0), X.max(0)
print("bbox min:", np.round(mn,2), "max:", np.round(mx,2), "size:", np.round(mx-mn,2))
p5, p95 = np.percentile(X, [5, 95], axis=0)
print("p5-p95 size:", np.round(p95-p5, 2))

traj = json.load(open(traj_path))
imgs = traj['images']
fx = traj['focal_px'] * (W/1920.0); fy = fx
K1 = traj.get('k1', 0.0)
cx = (traj.get('cx') or 960.0) * (W/1920.0); cy = (traj.get('cy') or 540.0) * (W/1920.0)

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

for idx in [15, 40, 65, 90]:
    im = imgs[idx]
    R = quat_to_R(im['q']); t = np.array(im['t'])
    Xc = X @ R.T + t
    z = Xc[:, 2]
    ok = z > 1e-6
    r2 = (Xc[:,0]**2 + Xc[:,1]**2) / (z*z)
    rad = 1.0 + K1*r2
    u = (fx * Xc[:,0] * rad / z + cx).astype(np.int64)
    v = (fy * Xc[:,1] * rad / z + cy).astype(np.int64)
    ok &= (u>=1)&(u<W-1)&(v>=1)&(v<H-1)
    idxs = np.nonzero(ok)[0]
    frame = np.zeros((H, W, 3), np.uint8)
    if len(idxs):
        uu, vv, zz = u[idxs], v[idxs], z[idxs]
        pix = vv*W + uu
        zbuf = np.full(H*W, np.inf)
        for dx, dy in ((0,0),(1,0),(0,1),(1,1)):
            np.minimum.at(zbuf, pix + dy*W + dx, zz)
        for dx, dy in ((0,0),(1,0),(0,1),(1,1)):
            p2 = pix + dy*W + dx
            keep = zz <= zbuf[p2] + 1e-9
            frame.reshape(-1,3)[p2[keep]] = C[idxs[keep]]
    from PIL import Image
    Image.fromarray(frame).save(f"{out_prefix}_{idx:03d}.jpg", quality=90)
    print(f"frame {idx} ({im['name']}): {len(idxs):,} visible points -> {out_prefix}_{idx:03d}.jpg")