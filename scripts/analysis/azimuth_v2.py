import json
import numpy as np

tj = json.load(open("web/trajectory_v2.json"))
imgs = tj["images"]
print(f"trajectory: {len(imgs)} images")

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

Cs, Ds = [], []
for im in imgs:
    R = quat_to_R(im["q"])
    Cs.append(-R.T @ np.array(im["t"]))
    Ds.append(R.T @ np.array([0., 0., 1.]))
Cs = np.array(Cs); Ds = np.array(Ds)
A = np.zeros((3,3)); b = np.zeros(3)
for C, d in zip(Cs, Ds):
    M = np.eye(3) - np.outer(d, d)
    A += M; b += M @ C
focus = np.linalg.solve(A, b)
print("ray-focus:", np.round(focus, 2))

g = np.mean([im["up"] for im in imgs], axis=0)
g /= np.linalg.norm(g)
ref = np.array([1.0, 0, 0]) if abs(g[0]) < 0.9 else np.array([0, 1.0, 0])
e1 = np.cross(g, ref); e1 /= np.linalg.norm(e1)
e2 = np.cross(g, e1);  e2 /= np.linalg.norm(e2)

# display anchor: t=20s -> index 160 at 8fps; density jump at s~11.5 along that sight-line
K = 160
Ck, dk = Cs[K], Ds[K]
disp = Ck + 11.5 * dk
print("display anchor:", np.round(disp, 2))
print("focus->display distance:", round(float(np.linalg.norm(disp - focus)), 2))

v = disp - focus
vh = v - np.dot(v, g) * g
th_d = np.arctan2(np.dot(vh, e2), np.dot(vh, e1))
print(f"display azimuth: {np.degrees(th_d):.1f} deg")
print(f"THETA0: {np.degrees(th_d + np.pi):.1f} deg")