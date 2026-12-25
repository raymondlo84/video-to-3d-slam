#!/usr/bin/env python3
"""GPU (cupy) port of render_flythrough.py — same semantics, GPU splat + z-buffer.

Run with the cupy venv:
    ~/slam3d/gpu-env/bin/python render_flythrough_gpu.py <model_dir> <points.ply> <traj.json> <out.mp4> [width] [fps] [src_fps]

Env: TEMPORAL_S (default 3), TEST_FRAMES=csv (writes /tmp/test_gpu_wf_<i>.ppm/.jpg),
     BENCH=N (render N frames, discard, print ms/frame).

Documented deltas vs the numpy renderer (QA'd for parity):
- z-buffer = atomicMin over packed (float32 depth bits << 32 | point index);
  numpy uses float64 minimum.at with a 1e-9 tolerance rewrite. Winners can only
  differ at sub-f32-epsilon depth ties (visually identical colors).
- Projection math, culling, truncating int casts, temporal averaging, and the
  PLY subsample (seed 0, 3M cap) are identical.
"""
import json, sys, subprocess, os, time
import numpy as np
import cupy as cp

model_dir, ply_path, traj_path, out_path = sys.argv[1:5]
W = int(sys.argv[5]) if len(sys.argv) > 5 else 1280
FPS = int(sys.argv[6]) if len(sys.argv) > 6 else 24
SRC_FPS = float(sys.argv[7]) if len(sys.argv) > 7 else 4.0  # extraction fps of the trajectory

# ---------- PLY parser (identical to numpy renderer, incl. subsample seed) ----------
def load_ply(path, max_points=None):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        fmt = f.readline().strip()
        assert b'binary_little_endian' in fmt, fmt
        n_verts = None
        props = []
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
X_np = np.stack([pts['x'], pts['y'], pts['z']], 1).astype(np.float64)
if 'red' in names:
    C_np = np.stack([pts['red'], pts['green'], pts['blue']], 1).astype(np.uint8)
else:
    C_np = np.full((len(X_np), 3), 180, np.uint8)
N = len(X_np)
X = cp.asarray(X_np)
C = cp.asarray(C_np.reshape(-1))  # flat (3N,) uint8 for the kernel
print(f'loaded {N:,} points', flush=True)

traj = json.load(open(traj_path))
imgs = traj['images']
n = len(imgs)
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
    """Interpolated pose (q, t) at fractional source index sf (CPU, tiny)."""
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

step = SRC_FPS / FPS  # source frames per output frame
total_out = int(n / step)
S = int(os.environ.get("TEMPORAL_S", "3"))

SPLAT_SRC = r'''
extern "C" __global__ void splat3x3_min(const int* u, const int* v, const float* zf,
                                        const int* cidx, long long cnt, long long W,
                                        unsigned long long* zbuf)
{
    long long i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= cnt) return;
    int uu = u[i], vv = v[i];
    unsigned long long packed =
        ((unsigned long long)__float_as_uint(zf[i]) << 32) | (unsigned int)cidx[i];
    #pragma unroll
    for (int dy = -1; dy <= 1; ++dy)
        #pragma unroll
        for (int dx = -1; dx <= 1; ++dx)
            atomicMin(&zbuf[(vv + dy) * (int)W + (uu + dx)], packed);
}
'''

UNPACK_SRC = r'''
extern "C" __global__ void unpack_colors(const unsigned long long* zbuf,
                                         const unsigned char* C,
                                         long long npix, unsigned char* frame)
{
    long long p = blockIdx.x * blockDim.x + threadIdx.x;
    if (p >= npix) return;
    unsigned long long k = zbuf[p];
    if (k == 0xFFFFFFFFFFFFFFFFULL) return;
    int ci = (int)(k & 0xFFFFFFFFULL);
    frame[p*3+0] = C[ci*3+0];
    frame[p*3+1] = C[ci*3+1];
    frame[p*3+2] = C[ci*3+2];
}
'''

SPLAT = cp.RawKernel(SPLAT_SRC, 'splat3x3_min')
UNPACK = cp.RawKernel(UNPACK_SRC, 'unpack_colors')

NP = H * W
zbuf = cp.full(NP, 0xFFFFFFFFFFFFFFFF, cp.uint64)
frame_buf = cp.zeros((NP, 3), np.uint8)

def render_sub(sf):
    """One sub-frame at source index sf; 3x3 splat, nearest-depth z-buffer."""
    q, t = pose_at(sf)
    R = cp.asarray(quat_to_R(q))
    tv = cp.asarray(t)
    Xc = X @ R.T + tv
    z = Xc[:, 2]
    # project with SIMPLE_RADIAL distortion (identical math to numpy version)
    r2 = (Xc[:, 0]**2 + Xc[:, 1]**2) / (z * z)
    rad = 1.0 + K1 * r2
    u = (fx * Xc[:, 0] * rad / z + cx).astype(cp.int64)
    v = (fy * Xc[:, 1] * rad / z + cy).astype(cp.int64)
    ok = (z > 1e-6) & (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1)
    # Fold-back cull (see render_flythrough.py): rad = 1+K1*r2 goes negative far
    # off-axis, flipping extrapolated points across the center into the frame
    # (starburst/X artifact, up to 8.7% of points on the ultra-wide scene).
    # Keep only points whose UNDISTORTED projection lies within frame + 15%
    # margin — genuinely-imaged edge points survive (barrel pulls them in <=9%),
    # every folded point is excluded.
    MX, MY = 0.075 * W, 0.075 * H
    zs = cp.where(ok, z, 1.0)
    u_und = fx * Xc[:, 0] / zs + cx
    v_und = fy * Xc[:, 1] / zs + cy
    ok &= (u_und >= -MX) & (u_und < W + MX) & (v_und >= -MY) & (v_und < H + MY)
    idx = cp.nonzero(ok)[0]
    zbuf.fill(0xFFFFFFFFFFFFFFFF)
    frame_buf.fill(0)
    cnt = int(idx.size)
    if cnt:
        uu = u[idx].astype(cp.int32)
        vv = v[idx].astype(cp.int32)
        zf = z[idx].astype(cp.float32)
        ci = idx.astype(cp.int32)
        SPLAT(((cnt + 255) // 256,), (256,), (uu, vv, zf, ci, cnt, W, zbuf))
        UNPACK(((NP + 255) // 256,), (256,), (zbuf, C, NP, frame_buf))
    return frame_buf.reshape(H, W, 3)

def render_frame(oi):
    acc = cp.zeros((H, W, 3), cp.float32)
    for s in range(S):
        acc += render_sub(min((oi + (s + 0.5) / S) * step, n - 1.001)).astype(cp.float32)
    return (acc / S).astype(np.uint8)

TEST = os.environ.get("TEST_FRAMES")
BENCH = os.environ.get("BENCH")
if TEST:
    for oi in [int(x) for x in TEST.split(",")]:
        t0 = time.time()
        fr = cp.asnumpy(render_frame(oi))
        print(f"  frame {oi}: {(time.time()-t0)*1000:.0f} ms", flush=True)
        ppm = f"/tmp/test_gpu_wf_{oi}.ppm"
        with open(ppm, 'wb') as f:
            f.write(f"P6\n{W} {H}\n255\n".encode())
            f.write(fr.tobytes())
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', ppm, '-q:v', '3',
                        f"/tmp/test_gpu_wf_{oi}.jpg"], check=True)
        print(f"saved /tmp/test_gpu_wf_{oi}.jpg", flush=True)
    sys.exit(0)

if BENCH:
    cp.asnumpy(render_frame(0))  # warmup: kernel compile + first-touch
    t0 = time.time()
    for oi in range(int(BENCH)):
        cp.asnumpy(render_frame(oi))
    dt = (time.time() - t0) / int(BENCH)
    print(f"BENCH: {dt*1000:.0f} ms/frame ({1/dt:.1f} fps) @ {W}x{H} S={S}", flush=True)
    sys.exit(0)

ffm = subprocess.Popen(
    ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
     '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
     '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', out_path],
    stdin=subprocess.PIPE)

for oi in range(total_out):
    ffm.stdin.write(cp.asnumpy(render_frame(oi)).tobytes())
    if oi % 48 == 0:
        print(f'  frame {oi}/{total_out}', flush=True)

ffm.stdin.close()
ffm.wait()
print('done ->', out_path, flush=True)