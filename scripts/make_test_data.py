#!/usr/bin/env python3
"""Generate a tiny synthetic PLY + trajectory.json to smoke-test viewer.html."""
import json, struct, math
import numpy as np

rng = np.random.default_rng(42)
N = 5000
# a "room": box-ish shell of points
X = rng.uniform(-5, 5, (N, 3))
# keep points near box surfaces
mask = (np.abs(np.abs(X[:,0])-5) < 1.5) | (np.abs(np.abs(X[:,2])-5) < 1.5) | (X[:,1] > 3.5)
X = X[mask][:N]
cols = rng.integers(60, 220, (len(X), 3)).astype(np.uint8)

with open("web/test.ply", "wb") as f:
    f.write(b"ply\nformat binary_little_endian 1.0\n")
    f.write(f"element vertex {len(X)}\n".encode())
    f.write(b"property float x\nproperty float y\nproperty float z\n")
    f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write(b"end_header\n")
    for (x,y,z),(r,g,b) in zip(X, cols):
        f.write(struct.pack("<fff", x,y,z))
        f.write(bytes([int(r),int(g),int(b)]))

# circular trajectory, 40 images
imgs = []
for i in range(40):
    a = i/40*2*math.pi
    C = [4*math.cos(a), 0.5*math.sin(a*2), 4*math.sin(a)]
    fwd = [-math.cos(a), 0, -math.sin(a)]  # look at center
    up = [0,1,0]
    # quat for identity-ish rotation (viewer uses fwd/up for frustums, q/t for nothing yet)
    imgs.append({"name": f"{i:05d}.jpg", "C": C, "fwd": fwd, "up": up,
                 "q": [1,0,0,0], "t": [0,0,0]})
json.dump({"images": imgs, "scale": 1.0, "center": [0,0,0], "focal_px": 1280.0,
           "n_images": 40}, open("web/trajectory_test.json", "w"))
print(f"test.ply: {len(X)} pts, trajectory_test.json: {len(imgs)} imgs")