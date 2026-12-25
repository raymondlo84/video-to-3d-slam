#!/usr/bin/env python3
"""Loop-closure check: distance between first and last camera centers,
plus overall trajectory bbox, from COLMAP TXT images.txt."""
import struct, math, sys

path = sys.argv[1] if len(sys.argv) > 1 else '/tmp/sparse0_txt/images.txt'
poses = {}
for line in open(path):
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    parts = line.split()
    if len(parts) >= 10 and parts[1] not in ('POINTS2D',):
        # image line: IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME
        try:
            img_id = int(parts[0])
            qw, qx, qy, qz, tx, ty, tz = map(float, parts[1:8])
            name = parts[9]
            poses[name] = (img_id, (qw, qx, qy, qz), (tx, ty, tz))
        except ValueError:
            continue

def cam_center(q, t):
    qw, qx, qy, qz = q
    # R from quaternion
    r = [[1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw), 2*(qx*qz+qy*qw)],
         [2*(qx*qy+qz*qw), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
         [2*(qx*qz-qy*qw), 2*(qy*qz+qx*qw), 1-2*(qx*qx+qy*qy)]]
    # C = -R^T t
    cx = -(r[0][0]*t[0] + r[1][0]*t[1] + r[2][0]*t[2])
    cy = -(r[0][1]*t[0] + r[1][1]*t[1] + r[2][1]*t[2])
    cz = -(r[0][2]*t[0] + r[1][2]*t[1] + r[2][2]*t[2])
    return (cx, cy, cz)

items = sorted(poses.items(), key=lambda kv: kv[1][0])
c0 = cam_center(items[0][1][1], items[0][1][2])
cN = cam_center(items[-1][1][1], items[-1][1][2])
gap = math.dist(c0, cN)

# trajectory bbox + total path length
centers = [cam_center(*v[1:2] and v[1]) if False else cam_center(v[1], v[2]) for _, v in items]
xs = [c[0] for c in centers]; ys = [c[1] for c in centers]; zs = [c[2] for c in centers]
path_len = sum(math.dist(centers[i], centers[i+1]) for i in range(len(centers)-1))
print(f'frames: {len(items)}  first={items[0][0]}  last={items[-1][0]}')
print(f'first cam center: ({c0[0]:.2f}, {c0[1]:.2f}, {c0[2]:.2f})')
print(f'last  cam center: ({cN[0]:.2f}, {cN[1]:.2f}, {cN[2]:.2f})')
print(f'LOOP GAP (first<->last): {gap:.3f} world units')
print(f'total path length: {path_len:.1f}')
print(f'bbox x:[{min(xs):.1f},{max(xs):.1f}] y:[{min(ys):.1f},{max(ys):.1f}] z:[{min(zs):.1f},{max(zs):.1f}]')
print(f'gap as % of path: {100*gap/path_len:.2f}%')