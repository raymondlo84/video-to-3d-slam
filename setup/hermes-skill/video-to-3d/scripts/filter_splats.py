#!/usr/bin/env python3
"""Filter splats to the scene core near the camera path — remove the far-flung
dense-reconstruction outliers (tail to +/-300u vs a ~10u camera path) that haze
the WebGL viewer's alpha compositing into a radial smear.

Usage: filter_splats.py in.ply out.ply [margin]
Camera-path bbox is read from deliver/cameras.js; keep splats within
bbox +/- margin world-units on every axis. Row layout is preserved exactly
(structured-dtype round-trip), header vertex count rewritten.
"""
import json, re, sys
import numpy as np

SRC, DST = sys.argv[1], sys.argv[2]
MARGIN = float(sys.argv[3]) if len(sys.argv) > 3 else 15.0

csrc = open('deliver/cameras.js').read()
cams = json.loads(re.search(r'window\.SCENE_CAMERAS = (\[.*?\]);', csrc, re.S).group(1))
pos = np.array([c['position'] for c in cams], dtype=np.float64)
lo = pos.min(axis=0) - MARGIN
hi = pos.max(axis=0) + MARGIN
print(f'camera-path bbox +/- {MARGIN}: lo={lo.round(2)} hi={hi.round(2)}')

TMAP = {'float': '<f4', 'double': '<f8', 'int': '<i4', 'uint': '<u4',
        'short': '<i2', 'ushort': '<u2', 'uchar': 'u1', 'int8': 'i1', 'uint8': 'u1'}
with open(SRC, 'rb') as f:
    magic = f.readline()
    fmt_line = f.readline()
    props, nvert, header_lines = [], 0, [magic, fmt_line]
    while True:
        line = f.readline()
        if not line:
            raise SystemExit('EOF in header')
        s = line.decode('ascii', 'replace').strip()
        header_lines.append(line)
        if s.startswith('element vertex'):
            nvert = int(s.split()[-1])
        elif s.startswith('property'):
            p = s.split()
            props.append((p[1], p[2]))
        elif s == 'end_header':
            hdr_end = f.tell()
            break
    dt = np.dtype([(n, TMAP[t]) for t, n in props])
    data = np.fromfile(SRC, dtype=dt, count=nvert, offset=hdr_end)
    assert data.size == nvert, f'short read {data.size}/{nvert}'

keep = ((data['x'] >= lo[0]) & (data['x'] <= hi[0]) &
        (data['y'] >= lo[1]) & (data['y'] <= hi[1]) &
        (data['z'] >= lo[2]) & (data['z'] <= hi[2]))
nk = int(keep.sum())
print(f'kept {nk}/{nvert} splats ({100.0*nk/nvert:.1f}%)')

out_header = []
for hl in header_lines:
    s = hl.decode('ascii', 'replace').strip()
    out_header.append(f'element vertex {nk}\n'.encode() if s.startswith('element vertex') else hl)
with open(DST, 'wb') as g:
    for hl in out_header:
        g.write(hl if hl.endswith(b'\n') else hl + b'\n')
    g.write(data[keep].tobytes())
import os
print(f'wrote {DST} ({os.path.getsize(DST)/1e6:.1f} MB)')