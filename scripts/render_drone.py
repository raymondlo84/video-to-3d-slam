#!/usr/bin/env python3
"""Cinematic drone-style orbit shot rendered from a COLMAP dense point cloud.

Camera: starts high & wide above the scene, orbits ~300 deg while descending
and tightening radius, ends near eye level inside the room looking slightly up.

Usage:
  python3 render_drone.py <points.ply> <traj.json> <out.mp4|-> [W] [FPS] [DUR] [stills]
  With 'stills' as last arg, writes /tmp/drone_still_{0,1,2,3}.jpg instead of video.
"""
import json, sys, os, subprocess
import numpy as np

ply_path, traj_path, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
W = int(sys.argv[4]) if len(sys.argv) > 4 else 1280
FPS = int(sys.argv[5]) if len(sys.argv) > 5 else 24
DUR = float(sys.argv[6]) if len(sys.argv) > 6 else 26.0
STILLS = len(sys.argv) > 7 and sys.argv[7] == "stills"
H = int(W * 9 / 16)

# ---------- PLY ----------
def load_ply(path, max_points=None):
    with open(path, 'rb') as f:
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
    if max_points and n > max_points:
        idx = np.random.default_rng(0).choice(n, max_points, replace=False)
        data = data[idx]
    return data

pts = load_ply(ply_path, max_points=3_000_000)
X = np.stack([pts['x'], pts['y'], pts['z']], 1).astype(np.float64)
names = pts.dtype.names
C = (np.stack([pts['red'], pts['green'], pts['blue']], 1).astype(np.uint8)
     if 'red' in names else np.full((len(X), 3), 190, np.uint8))
print(f"{len(X):,} points", flush=True)

# ---------- scene basis from trajectory ----------
traj = json.load(open(traj_path))
imgs = traj['images']
g = np.mean([im['up'] for im in imgs], axis=0)   # true scene up (fixed extractor)
g /= np.linalg.norm(g)
ref = np.array([1.0, 0, 0]) if abs(g[0]) < 0.9 else np.array([0, 1.0, 0])
e1 = np.cross(g, ref); e1 /= np.linalg.norm(e1)
e2 = np.cross(g, e1);  e2 /= np.linalg.norm(e2)

center = np.median(X, axis=0)

# horizontal radius around the median (sanity scale for the display check)
_proj = (X - center) @ np.stack([e1, e2], 1)
h_med = np.percentile(np.hypot(_proj[:, 0], _proj[:, 1]), 97)

# --- display position: least-squares intersection of all camera rays ---
# (the walk faced the display the whole time, so the rays converge on it)
def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

A = np.zeros((3, 3)); b = np.zeros(3)
for im in imgs:
    R = quat_to_R(im["q"])
    Cen = -R.T @ np.array(im["t"])        # raw world camera center
    d = R.T @ np.array([0.0, 0.0, 1.0])   # world forward
    M = np.eye(3) - np.outer(d, d)
    A += M; b += M @ Cen
try:
    disp = np.linalg.solve(A, b)
    lo, hi = np.percentile(X, [1, 99], axis=0)
    marg = 0.05 * (hi - lo)
    inside = bool(np.all(disp >= lo - marg) and np.all(disp <= hi + marg))
    if not inside or not np.all(np.isfinite(disp)):
        print("ray-focus outside cloud bbox, falling back to median")
        disp = center
    else:
        print(f"ray-focus (display zone): {np.round(disp,2)}  "
              f"(offset from median: {np.linalg.norm(disp-center):.2f})")
except np.linalg.LinAlgError:
    disp = center
center = disp
proj_h = (X - center) @ np.stack([e1, e2], 1)      # horizontal coords
r_h = np.hypot(proj_h[:, 0], proj_h[:, 1])
h_ext = np.percentile(r_h, 97)                      # horizontal radius
v_ext = np.percentile((X - center) @ g, 98) - np.percentile((X - center) @ g, 2)
print(f"center={np.round(center,2)} h_ext={h_ext:.2f} v_ext={v_ext:.2f}", flush=True)

# ---------- shot parameters ----------
THETA0 = np.deg2rad(float(os.environ.get("THETA0_DEG", "20.0")))
THETA_SWEEP = np.deg2rad(300.0)
R0, R1 = 0.18 * h_ext, 0.92 * h_ext          # start at center (display), pull back wide
HV0, HV1 = 0.00 * v_ext, 0.22 * v_ext        # display height -> gentle rise
TZ0, TZ1 = 0.02 * v_ext, 0.10 * v_ext        # gaze stays on center, drifts up

def ss(t):  # smoothstep
    return t * t * (3 - 2 * t)

def pose(t):
    """t in [0,1] -> (pos, target) in world coords."""
    e = ss(t)
    th = THETA0 + THETA_SWEEP * e
    R = R0 + (R1 - R0) * e
    hv = HV0 + (HV1 - HV0) * e
    pos = center + g * hv + R * (np.cos(th) * e1 + np.sin(th) * e2)
    tz = TZ0 + (TZ1 - TZ0) * t
    target = center + g * tz
    return pos, target

# 3x3 splat kernel (was a 2x2 block): every point covers 9 px -> far fewer
# single-pixel holes between dots during camera motion.
K3 = [(dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]

# ---------- intrinsics ----------
fx = traj['focal_px'] * (W / 1920.0); fy = fx
K1 = traj.get('k1', 0.0)
cx = (traj.get('cx') or 960.0) * (W / 1920.0)
cy = (traj.get('cy') or 540.0) * (W / 1920.0)

def render_frame(pos, target):
    f = target - pos
    f /= np.linalg.norm(f)
    x_c = np.cross(f, g)
    nx = np.linalg.norm(x_c)
    if nx < 1e-6:
        x_c = e1.copy()
    else:
        x_c /= nx
    y_c = np.cross(f, x_c)          # points down (OpenCV convention)
    R = np.stack([x_c, y_c, f], 0)  # world -> camera rows
    t = -R @ pos
    Xc = X @ R.T + t
    z = Xc[:, 2]
    ok = z > 1e-6
    r2 = (Xc[:, 0]**2 + Xc[:, 1]**2) / (z * z)
    rad = 1.0 + K1 * r2
    u = (fx * Xc[:, 0] * rad / z + cx).astype(np.int64)
    v = (fy * Xc[:, 1] * rad / z + cy).astype(np.int64)
    ok &= (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1)
    # Fold-back cull (same as render_flythrough.py): rad = 1+K1*r2 goes negative
    # far off-axis, flipping extrapolated points across the center into the frame
    # (starburst/X artifact on wide-FOV scenes). Keep only points whose
    # UNDISTORTED projection lies within frame + 15% margin; no-op when K1 = 0.
    MX, MY = 0.075 * W, 0.075 * H
    zs = np.where(ok, z, 1.0)
    u_und = fx * Xc[:, 0] / zs + cx
    v_und = fy * Xc[:, 1] / zs + cy
    ok &= (u_und >= -MX) & (u_und < W + MX) & (v_und >= -MY) & (v_und < H + MY)
    idx = np.nonzero(ok)[0]
    frame = np.zeros((H, W, 3), np.uint8)
    if len(idx):
        uu, vv, zz = u[idx], v[idx], z[idx]
        pix = vv * W + uu
        zbuf = np.full(H * W, np.inf)
        for dx, dy in K3:
            np.minimum.at(zbuf, pix + dy * W + dx, zz)
        for dx, dy in K3:
            p2 = pix + dy * W + dx
            keep = zz <= zbuf[p2] + 1e-9
            frame.reshape(-1, 3)[p2[keep]] = C[idx[keep]]
    return frame, len(idx)

def save_jpg(arr, path):
    # minimal PPM->JPG via ffmpeg
    with open(path.replace('.jpg', '.ppm'), 'wb') as f:
        f.write(f"P6\n{W} {H}\n255\n".encode())
        f.write(arr.tobytes())
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', path.replace('.jpg', '.ppm'),
                    '-q:v', '3', path], check=True)

if STILLS:
    for i, t in enumerate([0.0, 0.35, 0.7, 1.0]):
        pos, target = pose(t)
        fr, n = render_frame(pos, target)
        save_jpg(fr, f"/tmp/drone_still_{i}.jpg")
        print(f"still {i} (t={t}): {n:,} visible pts", flush=True)
    sys.exit(0)

# ---------- video ----------
N = int(DUR * FPS)
ffm = subprocess.Popen(
    ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
     '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
     '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', out_path],
    stdin=subprocess.PIPE)
print(f"rendering {N} frames @ {W}x{H} {FPS}fps, {DUR}s", flush=True)
# Temporal supersampling: S jittered sub-poses per output frame, averaged ->
# motion blur. Kills speckle strobing during fast orbit and fills coverage
# gaps with neighboring-pose samples (what a real camera shutter does).
S = int(os.environ.get("TEMPORAL_S", "3"))
for i in range(N):
    acc = np.zeros((H, W, 3), np.float32)
    nvis = 0
    for s in range(S):
        t = min((i + (s + 0.5) / S) / (N - 1), 1.0)
        pos, target = pose(t)
        fr, nvis = render_frame(pos, target)
        acc += fr
    fr = (acc / S).astype(np.uint8)
    ffm.stdin.write(fr.tobytes())
    if i % 48 == 0:
        print(f"  frame {i}/{N} ({nvis:,} pts)", flush=True)
ffm.stdin.close()
ffm.wait()
print("done ->", out_path, flush=True)