#!/usr/bin/env python3
"""Parse COLMAP text model (cameras.txt, images.txt) -> trajectory JSON for the web viewer."""
import json, sys, math

model_dir = sys.argv[1] if len(sys.argv) > 1 else "sparse/0"
out_path = sys.argv[2] if len(sys.argv) > 2 else "trajectory.json"

def read_cameras(path):
    cams = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split()
            # CAMERA_ID MODEL WIDTH HEIGHT PARAMS[]
            cams[int(p[0])] = {"model": p[1], "w": int(p[2]), "h": int(p[3]),
                               "params": [float(x) for x in p[4:]]}
    return cams

def qvec_to_R(q):
    w, x, y, z = q
    return [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ]

def matmul(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def transpose(m):
    return [[m[j][i] for j in range(len(m))] for i in range(len(m[0]))]

cams = read_cameras(f"{model_dir}/cameras.txt")
images = []
with open(f"{model_dir}/images.txt") as f:
    lines = [l.strip() for l in f if l.strip() and not l.startswith("#")]

# images.txt: pairs of lines: header, then points2d line
for i in range(0, len(lines), 2):
    p = lines[i].split()
    img_id = int(p[0])
    q = [float(x) for x in p[1:5]]
    t = [float(x) for x in p[5:8]]
    cam_id = int(p[8])
    name = p[9]
    R = qvec_to_R(q)
    # camera center C = -R^T t  (COLMAP world->cam is x_cam = R x + t)
    C = [-sum(R[k][i]*t[k] for k in range(3)) for i in range(3)]
    # camera axes in world coords: COLMAP/OpenCV convention y-axis points DOWN
    Rt = transpose(R)
    fwd = [Rt[i][2] for i in range(3)]
    up = [-Rt[i][1] for i in range(3)]  # true scene up = -camera y axis
    images.append({"name": name, "C": C, "fwd": fwd, "up": up, "cam": cam_id,
                   "q": q, "t": t})

# order by name
images.sort(key=lambda im: im["name"])

# focal length in pixels for frustum sizing; SIMPLE_RADIAL params = [fx, cx, cy, k1]
focal = None
k1 = 0.0
cx0 = cy0 = None
for c in cams.values():
    if c["model"] in ("SIMPLE_RADIAL", "PINHOLE", "SIMPLE_PINHOLE"):
        focal = c["params"][0]
        if c["model"] == "SIMPLE_RADIAL":
            cx0, cy0, k1 = c["params"][1], c["params"][2], c["params"][3]
        elif c["model"] == "PINHOLE":
            cx0, cy0 = c["params"][2], c["params"][3]
        break

# trajectory bbox stats — informational only. C is written RAW (same coordinate
# system as the point cloud); the viewer applies its own normalization to cloud
# and trajectory identically. (C used to be pre-normalized here, which the
# viewer then transformed AGAIN -> misaligned trajectory.)
xs = [im["C"][0] for im in images]; ys = [im["C"][1] for im in images]; zs = [im["C"][2] for im in images]
center = [(min(xs)+max(xs))/2, (min(ys)+max(ys))/2, (min(zs)+max(zs))/2]
extent = max(max(xs)-min(xs), max(ys)-min(ys), max(zs)-min(zs)) or 1.0
scale = 10.0 / extent

traj = []
for im in images:
    traj.append({"name": im["name"], "C": im["C"], "fwd": im["fwd"], "up": im["up"],
                 "q": im["q"], "t": im["t"]})

json.dump({"images": traj, "scale": scale, "center": center, "focal_px": focal,
           "k1": k1, "cx": cx0, "cy": cy0,
           "n_images": len(traj)}, open(out_path, "w"))
print(f"wrote {out_path}: {len(traj)} images, scale={scale:.4f}, focal={focal}, k1={k1}")