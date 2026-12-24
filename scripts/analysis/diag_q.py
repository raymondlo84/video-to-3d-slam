import json
import numpy as np

tj = json.load(open("web/trajectory4.json"))
imgs = tj["images"]

def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

q53 = np.array(imgs[53]["q"]); q54 = np.array(imgs[54]["q"])
t53 = np.array(imgs[53]["t"]); t54 = np.array(imgs[54]["t"])
print("q53:", q53)
print("q54:", q54)
print("t53:", t53)
print("t54:", t54)
print("dot(q53,q54):", np.dot(q53, q54))

q5 = q53*0.5 + q54*0.5
q5 /= np.linalg.norm(q5)
print("q(0.5):", q5)
print("dot(q53, q(0.5)):", np.dot(q53, q5), " -> angle deg:", 2*np.degrees(np.arccos(min(1, abs(np.dot(q53,q5))))))

R53 = quat_to_R(q53); R54 = quat_to_R(q54); R5 = quat_to_R(q5)
print("R53:\n", np.round(R53, 4))
print("R5:\n", np.round(R5, 4))
print("trace diff R53 vs R5:", np.trace(R53.T @ R5))

# fine sweep of f across the pair
print("\nf-sweep C(f):")
for f in np.linspace(0, 1, 11):
    q = q53*(1-f) + q54*f
    q /= np.linalg.norm(q)
    t = t53*(1-f) + t54*f
    C = -quat_to_R(q).T @ t
    print(f"  f={f:.2f}  C=[{C[0]:8.3f} {C[1]:8.3f} {C[2]:8.3f}]")

# also check: is q(0.5) maybe closer to -q53 (double cover)?
print("\n-q53:", -q53)
print("dot(q54, -q53):", np.dot(q54, -q53))