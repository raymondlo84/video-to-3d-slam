#!/usr/bin/env python3
"""Render a flythrough video from a COLMAP reconstruction (dense or sparse PLY + trajectory).

Usage: python3 render_flythrough.py <model_dir> <points.ply> <traj.json> <out.mp4> [width] [fps]
Traj json must contain per-image q (quat w,x,y,z), t (vec3), and focal_px at 1920 width.
"""
import json, sys, subprocess, math, os
import numpy as np

model_dir, ply_path, traj_path, out_path = sys.argv[1:5]
W = int(sys.argv[5]) if len(sys.argv) > 5 else 1280
FPS = int(sys.argv[6]) if len(sys.argv) > 6 else 24
SRC_FPS = float(sys.argv[7]) if len(sys.argv) > 7 else 4.0  # extraction fps of the trajectory

# ---------- PLY parser (binary little endian, COLMAP style) ----------
def load_ply(path, max_points=None):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        fmt = f.readline().strip()
        assert b'binary_little_endian' in fmt, fmt
        n_verts = None
        props = []  # (name, dtype_str, size)
        dt_map = {b'float': ('f4', 4), b'float32': ('f4', 4), b'double': ('f8', 8),
                  b'uint': ('u4', 4), b'uchar': ('u1', 1), b'ubyte': ('u1', 1),
                  b'int': ('i4', 4), b'short': ('i2', 2), b'ushort': ('u2', 2)}
        while True:
            line = f.readline().strip()
            if line.startswith(b'element vertex'):
                n_verts = int(line.split()[-1])
            elif line.startswith(b'property '):
                p = line.split()
                if p[1] == b'list':
                    raise NotImplementedError('list properties')
                dt, sz = dt_map[p[1]]
                props.append((p[2].decode(), dt, sz))
            elif line.startswith(b'end_header'):
                break
        names = [p[0] for p in props]
        rec = np.dtype([(p[0], p[1]) for p in props])
        data = np.fromfile(f, dtype=rec, count=n_verts)
    if max_points and n_verts > max_points:
        idx = np.random.default_rng(0).choice(n_verts, max_points, replace=False)
        data = data[idx]
    return data, names

pts, names = load_ply(ply_path, max_points=3_000_000)
X = np.stack([pts['x'], pts['y'], pts['z']], 1).astype(np.float64)
if 'red' in names:
    C = np.stack([pts['red'], pts['green'], pts['blue']], 1).astype(np.uint8)
else:
    C = np.full((len(X), 3), 180, np.uint8)
print(f'loaded {len(X):,} points', flush=True)

traj = json.load(open(traj_path))
imgs = traj['images']
focal1920 = traj['focal_px']
K1 = traj.get('k1', 0.0)
CX1920 = traj.get('cx') or 960.0
CY1920 = traj.get('cy') or 540.0
scale = W / 1920.0
fx = fy = focal1920 * scale
cx, cy = CX1920 * scale, CY1920 * scale
H = int(W * 9 / 16)

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def pose_at(sf):
    """Interpolated pose (q, t) at fractional source index sf."""
    i0 = int(np.floor(sf))
    i1 = min(i0 + 1, n - 1)
    f = sf - i0
    q0 = np.array(imgs[i0]["q"]); q1 = np.array(imgs[i1]["q"])
    if np.dot(q0, q1) < 0:
        q1 = -q1  # quaternion double cover: align hemispheres or lerp whips 180°
    q = q0 * (1 - f) + q1 * f
    q /= (np.linalg.norm(q) + 1e-12)
    t0 = np.array(imgs[i0]["t"]); t1 = np.array(imgs[i1]["t"])
    t = t0 * (1 - f) + t1 * f
    return q, t

n = len(imgs)
# render every k-th source frame to hit target fps of source timeline
src_fps = SRC_FPS  # frames were extracted at this fps (4.0 for old traj, 8.0 for v2)
step = src_fps / FPS  # source frames per output frame
total_out = int(n / step)
# Temporal supersampling: S jittered sub-poses per output frame, averaged ->
# motion blur. Kills the speckle strobing that makes gaps glaring when the
# camera pans fast, and fills coverage gaps with neighboring-pose samples.
S = int(os.environ.get("TEMPORAL_S", "3"))
# 3x3 splat kernel (was a 2x2 block): every point covers 9 px -> far fewer
# single-pixel holes between dots.
K3 = [(dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]

def render_sub(sf):
    """One sub-frame at source index sf; 3x3 splat, nearest-depth z-buffer."""
    q, t = pose_at(sf)
    R = quat_to_R(q)
    Xc = X @ R.T + t
    z = Xc[:, 2]
    ok = z > 1e-6
    # project with SIMPLE_RADIAL distortion
    r2 = (Xc[:, 0]**2 + Xc[:, 1]**2) / (z * z)
    rad = 1.0 + K1 * r2
    u = (fx * Xc[:, 0] * rad / z + cx).astype(np.int64)
    v = (fy * Xc[:, 1] * rad / z + cy).astype(np.int64)
    ok &= (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1)
    # Fold-back cull: SIMPLE_RADIAL is only fitted inside the imaged region.
    # Far off-axis (past the lens FOV) rad = 1+K1*r2 collapses toward 0 and goes
    # negative, flipping the projection across the image center and painting
    # points INTO the frame — the starburst/X artifact (measured on the ultra-wide
    # Dec-24 scene: up to 8.7% of visible points folded in at t=90s). Keep only
    # points whose UNDISTORTED projection lies within frame + 15% margin: barrel
    # pulls genuinely-imaged edge points in by <=9%, so nothing real is lost;
    # every extrapolated (folded) point is excluded.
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
    return frame

print(f'rendering {total_out} frames @ {W}x{H} {FPS}fps, S={S} sub-frames, 3x3 splats', flush=True)

TEST = os.environ.get("TEST_FRAMES")
if TEST:
    for oi in [int(x) for x in TEST.split(",")]:
        acc = np.zeros((H, W, 3), np.float32)
        for s in range(S):
            acc += render_sub(min((oi + (s + 0.5) / S) * step, n - 1.001))
        fr = (acc / S).astype(np.uint8)
        ppm = f"/tmp/test_wf_{oi}.ppm"
        with open(ppm, 'wb') as f:
            f.write(f"P6\n{W} {H}\n255\n".encode())
            f.write(fr.tobytes())
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', ppm, '-q:v', '3',
                        f"/tmp/test_wf_{oi}.jpg"], check=True)
        print(f"saved /tmp/test_wf_{oi}.jpg", flush=True)
    sys.exit(0)

ffm = subprocess.Popen(
    ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
     '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
     '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', out_path],
    stdin=subprocess.PIPE)

for oi in range(total_out):
    acc = np.zeros((H, W, 3), np.float32)
    for s in range(S):
        acc += render_sub(min((oi + (s + 0.5) / S) * step, n - 1.001))
    frame = (acc / S).astype(np.uint8)
    ffm.stdin.write(frame.tobytes())
    if oi % 48 == 0:
        print(f'  frame {oi}/{total_out}', flush=True)

ffm.stdin.close()
ffm.wait()
print('done ->', out_path, flush=True)