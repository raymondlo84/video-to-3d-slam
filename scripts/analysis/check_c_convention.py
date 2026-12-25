#!/usr/bin/env python3
"""Which C convention does trajectory.json use, and which sits inside the cloud?
Compares: C_true = -R^T t  vs  C_extract = -R t  vs trajectory.json's C field."""
import json
import numpy as np

def qvec_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])

# parse images.txt
qs, ts, names = [], [], []
for line in open('sparse/0_txt/images.txt'):
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    p = line.split()
    if len(p) >= 10:
        try:
            int(p[0])
            qs.append([float(x) for x in p[1:5]])
            ts.append([float(x) for x in p[5:8]])
            names.append(p[9])
        except ValueError:
            continue

C_true, C_extr = [], []
for q, t in zip(qs, ts):
    R = qvec_to_R(q)
    t = np.array(t)
    C_true.append(-R.T @ t)   # correct COLMAP camera center
    C_extr.append(-(R @ t))   # extract_traj.py formula
C_true = np.array(C_true); C_extr = np.array(C_extr)

tj = json.load(open('web/trajectory.json'))
by_name = {im['name']: im['C'] for im in tj['images']}
C_json = np.array([by_name[n] for n in names])

print('json C == C_true (-R^T t)? ', np.allclose(C_json, C_true))
print('json C == C_extract (-R t)? ', np.allclose(C_json, C_extr))
print('max |json - true|:', np.abs(C_json - C_true).max().round(4))
print('max |json - extr|:', np.abs(C_json - C_extr).max().round(4))

# cloud bbox from sparse points3D (raw coords)
lo = np.full(3, 1e18); hi = np.full(3, -1e18)
for line in open('sparse/0_txt/points3D.txt'):
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    p = line.split()
    x, y, z = float(p[1]), float(p[2]), float(p[3])
    lo = np.minimum(lo, (x, y, z)); hi = np.maximum(hi, (x, y, z))
print('cloud bbox lo:', lo.round(2), 'hi:', hi.round(2))

def inside_frac(C):
    return ((C >= lo).all(1) & (C <= hi).all(1)).mean()
print(f'centers inside cloud bbox:  true={inside_frac(C_true):.1%}  extract={inside_frac(C_extr):.1%}  json={inside_frac(C_json):.1%}')
print('true C  first/last:', C_true[0].round(3), C_true[-1].round(3))
print('extr C  first/last:', C_extr[0].round(3), C_extr[-1].round(3))