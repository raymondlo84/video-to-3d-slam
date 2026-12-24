import json
import numpy as np

tj = json.load(open("web/trajectory4.json"))
imgs = tj["images"]
n = len(imgs)

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

print("=== raw keyframe trajectory (COLMAP poses) ===")
dots, dtrans, dang = [], [], []
for i in range(n-1):
    q0 = np.array(imgs[i]["q"]); q1 = np.array(imgs[i+1]["q"])
    dots.append(abs(float(np.dot(q0, q1))))
    c0 = np.array(imgs[i]["C"]); c1 = np.array(imgs[i+1]["C"])
    dtrans.append(np.linalg.norm(c1-c0))
    f0 = np.array(imgs[i]["fwd"]); f1 = np.array(imgs[i+1]["fwd"])
    cosang = np.clip(np.dot(f0, f1), -1, 1)
    dang.append(np.degrees(np.arccos(cosang)))

dots = np.array(dots); dtrans = np.array(dtrans); dang = np.array(dang)
print(f"quat |dot| between consecutive: min={dots.min():.3f}  #below 0.7 (sign-flip risk): {(dots<0.7).sum()}")
bad = np.nonzero(dots < 0.7)[0]
if len(bad): print("  at pairs:", [(int(i), round(float(dots[i]),3)) for i in bad[:12]])
print(f"translation step: mean={dtrans.mean():.4f} max={dtrans.max():.4f} (ratio {dtrans.max()/max(dtrans.mean(),1e-9):.1f}x)")
spikes = np.nonzero(dtrans > 3*dtrans.mean())[0]
print(f"  trans spikes >3x mean at pairs: {[(int(i), round(float(dtrans[i]),3)) for i in spikes[:12]]}")
print(f"rotation step: mean={dang.mean():.2f}deg max={dang.max():.2f}deg")
rspikes = np.nonzero(dang > 3*np.median(dang))[0]
print(f"  rot spikes >3x median at pairs: {[(int(i), round(float(dang[i]),1)) for i in rspikes[:12]]}")

print()
print("=== interpolated render path (what the video shows) ===")
def pose_at(sf):
    i0 = int(np.floor(sf)); i1 = min(i0+1, n-1); f = sf - i0
    q0 = np.array(imgs[i0]["q"]); q1 = np.array(imgs[i1]["q"])
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = q0*(1-f) + q1*f
    q /= (np.linalg.norm(q) + 1e-12)
    t0 = np.array(imgs[i0]["t"]); t1 = np.array(imgs[i1]["t"])
    return q, t0*(1-f) + t1*f

src_fps, FPS = 4.0, 24.0
step = src_fps/FPS
N = int(n/step)
prev = None
worst = []
for oi in range(N):
    sf = min(oi*step, n-1.001)
    q, t = pose_at(sf)
    R = quat_to_R(q)
    C = -R.T @ t
    if prev is not None:
        d = np.linalg.norm(C - prev)
        worst.append((d, oi, oi/FPS))
    prev = C
worst.sort(reverse=True)
ds = np.array([w[0] for w in worst])
print(f"per-output-frame camera step: mean={ds.mean():.5f} max={ds.max():.5f}")
print("top 10 biggest steps (step, frame, t_sec):")
for d, oi, ts in worst[:10]:
    print(f"  {d:.5f}  frame {oi}  t={ts:.2f}s")
med = np.median(ds)
print(f"steps > 4x median: {sum(1 for d in ds if d > 4*med)} of {len(ds)}")