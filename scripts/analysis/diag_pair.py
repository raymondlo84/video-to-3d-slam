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

def rawC(i):
    q = np.array(imgs[i]["q"]); t = np.array(imgs[i]["t"])
    return -quat_to_R(q).T @ t, np.linalg.norm(t)

print("idx  name        |t|      rawC                  qnorm")
for i in range(50, 59):
    C, tn = rawC(i)
    qn = np.linalg.norm(imgs[i]["q"])
    print(f"{i:3d}  {imgs[i]['name']}  {tn:8.3f}  [{C[0]:7.3f} {C[1]:7.3f} {C[2]:7.3f}]  {qn:.4f}")

# interpolated path across pair (52,53) and (53,54)
for (i0, i1) in [(52, 53), (53, 54)]:
    q0 = np.array(imgs[i0]["q"]); q1 = np.array(imgs[i1]["q"])
    t0 = np.array(imgs[i0]["t"]); t1 = np.array(imgs[i1]["t"])
    print(f"\npair ({i0},{i1}): dot={abs(np.dot(q0,q1)):.5f}  |C1-C0|={np.linalg.norm(rawC(i1)[0]-rawC(i0)[0]):.3f}")
    for f in [0.0, 0.25, 0.5, 0.75, 1.0]:
        q = q0*(1-f) + q1*f
        q /= np.linalg.norm(q)
        t = t0*(1-f) + t1*f
        C = -quat_to_R(q).T @ t
        print(f"  f={f:.2f}  C=[{C[0]:8.3f} {C[1]:8.3f} {C[2]:8.3f}]  |C|={np.linalg.norm(C):7.3f}")