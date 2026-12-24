import json, sys
import numpy as np

# usage: azimuth.py [trajectory.json] [display_anchor_keyframe]
#   display_anchor_keyframe = the keyframe where the subject was centered in frame
#   (index scales with extraction fps: t=20s -> 80 at 4fps, 160 at 8fps)
TRAJ = sys.argv[1] if len(sys.argv) > 1 else "web/trajectory.json"
KF = int(sys.argv[2]) if len(sys.argv) > 2 else 80

tj = json.load(open(TRAJ))
imgs = tj["images"]

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

# ray-focus (same LSQ as render_drone.py)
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

# basis exactly as render_drone.py builds it
g = np.mean([im["up"] for im in imgs], axis=0)
g /= np.linalg.norm(g)
ref = np.array([1.0, 0, 0]) if abs(g[0]) < 0.9 else np.array([0, 1.0, 0])
e1 = np.cross(g, ref); e1 /= np.linalg.norm(e1)
e2 = np.cross(g, e1);  e2 /= np.linalg.norm(e2)

# display anchor: keyframe KF (subject centered in frame) sight-line at s=11.5
# (density scan shows the jump 70->1128 pts at that distance)
C80, d80 = Cs[KF], Ds[KF]
disp = C80 + 11.5 * d80
print("focus:", np.round(focus, 2))
print("display anchor:", np.round(disp, 2))
print("focus->display distance:", round(float(np.linalg.norm(disp - focus)), 2))

# azimuth of display direction in the (e1,e2) horizontal basis
v = disp - focus
# remove vertical (g) component to get horizontal direction
vh = v - np.dot(v, g) * g
th_d = np.arctan2(np.dot(vh, e2), np.dot(vh, e1))
print(f"display azimuth: {np.degrees(th_d):.1f} deg")
print(f"THETA0 (opposite side, looking toward display): {np.degrees(th_d + np.pi):.1f} deg")
# also print what the current default (20 deg) sees
th_now = np.deg2rad(20.0)
view_now = -(np.cos(th_now)*e1 + np.sin(th_now)*e2)  # horizontal view dir at t=0
ang = np.degrees(np.arccos(np.clip(np.dot(view_now, vh/np.linalg.norm(vh)), -1, 1)))
print(f"angle between current view dir and display dir: {ang:.1f} deg")