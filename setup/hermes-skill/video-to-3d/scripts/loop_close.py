#!/usr/bin/env python3
"""Close the camera-path loop by smoothly redistributing the closure drift.

COLMAP's incremental mapper never enforces loop closure, so the 208-frame walk
drifted ~2.9u open (first vs last camera center). This applies a gradual
world-frame correction

    K_i = slerp/lerp(I, K_end, i/(N-1)),   K_end = T_0 * T_{N-1}^{-1}
    T'_i = K_i * T_i

so that T'_0 = T_0 (start pinned) and T'_{N-1} = T_0 (loop closed), while the
consecutive relative poses T_i^{-1} T_{i+1} stay ~unchanged (K_i ~ K_{i+1}),
i.e. the smooth odometry of the path is preserved. Geometric closure, not a
re-BA against the images.

Usage: loop_close.py in.json out.json
"""
import json, sys
import numpy as np


def qvec_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
                     [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)]])


def R_to_qvec(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2.0
        w, x = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        y, z = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
        y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
        y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
        y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z])
    q = q / np.linalg.norm(q)
    if q[0] < 0:
        q = -q
    return q.tolist()


def slerp(q0, q1, s):
    q0 = np.array(q0, dtype=float)
    q1 = np.array(q1, dtype=float)
    dot = float(np.dot(q0, q1))
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        return (q0 + s * (q1 - q0)) / np.linalg.norm(q0 + s * (q1 - q0))
    th = np.arccos(dot)
    s0 = np.cos(th * s) - dot * np.sin(th * s) / np.sin(th)
    s1 = np.sin(th * s) / np.sin(th)
    return s0 * q0 + s1 * q1


def centers_and_steps(imgs):
    cs = []
    for im in imgs:
        R = qvec_to_R(im['q'])
        cs.append(-R.T @ np.array(im['t']))
    cs = np.array(cs)
    steps = np.linalg.norm(np.diff(cs, axis=0), axis=1)
    return cs, steps


def main():
    src, dst = sys.argv[1], sys.argv[2]
    d = json.load(open(src))
    imgs = d['images']
    N = len(imgs)

    cs0, st0 = centers_and_steps(imgs)
    gap0 = np.linalg.norm(cs0[0] - cs0[-1])
    print(f"BEFORE: loop gap = {gap0:.3f} u | max step = {st0.max():.3f} u | "
          f"med step = {np.median(st0):.3f} u")

    # T_i = (R_i, t_i) world->camera. K_end = T_0 * T_{N-1}^{-1}
    R0 = qvec_to_R(imgs[0]['q']);   t0 = np.array(imgs[0]['t'])
    RN = qvec_to_R(imgs[-1]['q']);  tN = np.array(imgs[-1]['t'])
    Rk_end = R0 @ RN.T
    tk_end = R0 @ (-RN.T @ tN) + t0
    qk_end = R_to_qvec(Rk_end)
    rot_deg = np.degrees(2 * np.arccos(min(1.0, abs(qk_end[0]))))
    print(f"closure correction K_end: rot = {rot_deg:.2f} deg, "
          f"trans = {np.linalg.norm(tk_end):.3f} u")

    q_id = [1.0, 0.0, 0.0, 0.0]
    for i, im in enumerate(imgs):
        s = i / (N - 1)
        qk = slerp(q_id, qk_end, s)
        tk = s * tk_end
        Rk = qvec_to_R(qk)
        Rp = Rk @ qvec_to_R(im['q'])
        tp = Rk @ np.array(im['t']) + tk
        im['q'] = R_to_qvec(Rp)
        im['t'] = tp.tolist()

    cs1, st1 = centers_and_steps(imgs)
    gap1 = np.linalg.norm(cs1[0] - cs1[-1])
    print(f"AFTER:  loop gap = {gap1:.6f} u | max step = {st1.max():.3f} u | "
          f"med step = {np.median(st1):.3f} u")
    print(f"start pinned: {np.allclose(cs1[0], cs0[0], atol=1e-6)} | "
          f"end==start: {np.allclose(cs1[-1], cs1[0], atol=1e-5)}")

    json.dump(d, open(dst, 'w'))
    print(f"wrote {dst}")


if __name__ == '__main__':
    main()