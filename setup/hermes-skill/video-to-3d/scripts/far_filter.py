#!/usr/bin/env python3
"""Distance-from-trajectory outlier filter for binary PLY point clouds.

For each point, computes the minimum distance to any camera center (raw world
coords from trajectory JSON — same frame as the cloud). Points farther than
`max_dist` from the walk path are reconstruction ghosts (crowd/sky/mismatch)
and get dropped.

Usage: far_filter.py in.ply out.ply max_dist traj.json [--stats-only]

Pick max_dist from the --stats-only percentile output (e.g. P99.5); verified
on a walk-loop scene: cut at 13.0 removed a 24u ghost tail (23k pts) while
keeping wall/ceiling geometry.
"""
import sys, json
import numpy as np

inp, outp = sys.argv[1], sys.argv[2]
max_dist = float(sys.argv[3])
traj_path = sys.argv[4]
stats_only = '--stats-only' in sys.argv

def read_ply(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        assert b'binary_little_endian' in f.readline()
        n = None; props = []
        dt_map = {b'float': '<f4', b'float32': '<f4', b'double': '<f8',
                  b'uint': '<u4', b'uchar': 'u1', b'ubyte': 'u1',
                  b'int': '<i4', b'short': '<i2', b'ushort': '<u2', b'int8': 'i1'}
        while True:
            line = f.readline().strip()
            if line.startswith(b'element vertex'):
                n = int(line.split()[-1])
            elif line.startswith(b'property '):
                p = line.split()
                props.append((p[2].decode(), dt_map[p[1]]))
            elif line.startswith(b'end_header'):
                break
        rec = np.dtype([(a, b) for a, b in props])
        data = np.fromfile(f, dtype=rec, count=n)
    return data, rec

data, rec = read_ply(inp)
X = np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64)
N = len(X)
print(f'loaded {N:,} points from {inp}', flush=True)

tj = json.load(open(traj_path))
C = np.array([im['C'] for im in tj['images']])  # raw world coords
print(f'{len(C)} camera centers', flush=True)

# min distance from each point to any camera center (per-camera loop: low memory)
dmin = np.full(N, np.inf)
for i, c in enumerate(C):
    d = np.sqrt(((X - c) ** 2).sum(1))
    np.minimum(dmin, d, out=dmin)
    if i % 100 == 0:
        print(f'  cam {i}/{len(C)}', flush=True)

qs = [50, 90, 95, 99, 99.5, 99.9, 100]
pct = np.percentile(dmin, qs)
print('distance-to-nearest-camera percentiles:')
for q, v in zip(qs, pct):
    print(f'  P{q}: {v:.2f}')
hist, edges = np.histogram(dmin, bins=16)
print('histogram (dist: count):')
for h, e in zip(hist, edges):
    print(f'  {e:7.2f}: {h:,}')

if stats_only:
    sys.exit(0)

keep = dmin <= max_dist
print(f'cutoff {max_dist}: keeping {keep.sum():,} / {N:,} ({100*keep.mean():.1f}%), removed {(~keep).sum():,}')
out = data[keep]

# write: copy input header, patch vertex count, dump filtered points
with open(inp, 'rb') as fi:
    header = b''
    while True:
        line = fi.readline()
        header += line
        if line.startswith(b'end_header'):
            break
header = header.replace(b'element vertex %d' % N, b'element vertex %d' % len(out))
with open(outp, 'wb') as f:
    f.write(header)
    out.tofile(f)
print(f'wrote {outp} ({len(out):,} points)')
