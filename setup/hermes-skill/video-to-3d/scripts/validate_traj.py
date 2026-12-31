#!/usr/bin/env python3
"""Trajectory validation gate for video->3D pipelines: loop closure, jump scan,
C-formula, quaternion continuity.

Usage: validate_traj.py traj.json [ref_traj.json] [--open]
Exit 0 = PASS (no hard failures), 1 = FAIL.
Checks:
  1. C = -R^T t to machine precision (a transposed-R implementation passes every
     other sanity check but puts the trajectory ~2*|t| off)
  2. poses sorted by name (temporal order -- the mapper registers out of order)
  3. per-step distance jumps: max/median ratio > 5 = misregistration signature
  4. quaternion double-cover continuity (min consecutive q-dot >= 0)
  5. loop gap |C0 - Clast| as % of path length for closed-loop walks
     (FAIL > 3%, WARN > 1.5%). Pass --open for open-path footage (not a
     closed-loop walk): the gap is then reported as INFO, never FAIL.
Also warns loudly when the pose count is very low (< 10): step/loop statistics
are meaningless and the registration itself is the failure.
"""
import json, sys
import numpy as np

def q2R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])

def analyze(path, label, is_open=False):
    t = json.load(open(path))
    imgs = t['images']
    n = len(imgs)
    C = np.array([im['C'] for im in imgs], dtype=np.float64)
    q = np.array([im['q'] for im in imgs], dtype=np.float64)   # w,x,y,z
    tt = np.array([im['t'] for im in imgs], dtype=np.float64)
    names = [im['name'] for im in imgs]
    print(f"\n=== {label}: {path} ({n} poses) ===")
    fails = []

    if n < 10:
        print(f"[WARN] only {n} poses — step/jump/loop statistics are meaningless; "
              "the registration itself is the failure (weak scene? re-assess footage)")

    # 1. C formula
    dev = max(np.abs(C[i] + q2R(q[i]).T @ tt[i]).max() for i in range(n))
    ok = dev < 1e-9
    print(f"[{'PASS' if ok else 'FAIL'}] C = -R^T t deviation: {dev:.3e} (tol 1e-9)")
    if not ok: fails.append("C-formula")

    # 2. temporal ordering
    ordered = all(names[i] <= names[i+1] for i in range(n-1))
    print(f"[{'PASS' if ordered else 'FAIL'}] poses sorted by name (temporal order)")
    if not ordered: fails.append("ordering")

    # 3. distance jumps
    d = np.linalg.norm(np.diff(C, axis=0), axis=1)
    med = float(np.median(d))
    ratio = float(d.max() / med) if med > 0 else float('inf')
    ji = int(np.argmax(d))
    print(f"step distance: med={med:.4f} p95={np.percentile(d,95):.4f} max={d.max():.4f} u (max/med={ratio:.1f}x)")
    print(f"  largest jump: pose {ji}->{ji+1} ({names[ji]} -> {names[ji+1]}), {d[ji]:.4f} u")
    top = np.argsort(d)[::-1][:5]
    print("  top-5 jumps: " + ", ".join(f"{i}->{i+1}:{d[i]:.3f}u" for i in top))
    if ratio > 5.0:
        print(f"[FAIL] jump ratio {ratio:.1f}x > 5x median (misregistration signature)")
        fails.append("jump")
    else:
        print(f"[PASS] jump ratio {ratio:.1f}x <= 5x median")

    # 4. quaternion continuity
    dots = np.array([float(np.dot(q[i], q[i+1])) for i in range(n-1)])
    min_dot = float(dots.min())
    ang = np.degrees(2*np.arccos(np.minimum(np.abs(dots), 1.0)))
    ai = int(np.argmax(ang))
    print(f"step angle deg: med={np.median(ang):.2f} max={ang.max():.2f} (pose {ai}->{ai+1})")
    print(f"min consecutive q-dot: {min_dot:.4f} (double-cover flip => < 0)")
    if min_dot < 0:
        print("[FAIL] quaternion double-cover flip detected (sign correction missing)")
        fails.append("quaternion")
    else:
        print("[PASS] quaternion continuity (no double-cover flips)")

    # 5. loop closure
    gap = float(np.linalg.norm(C[0] - C[-1]))
    path_len = float(d.sum())
    pct = gap / path_len * 100 if path_len > 0 else 0.0
    print(f"loop gap |C0-Clast| = {gap:.4f} u = {pct:.2f}% of path ({path_len:.2f} u)")
    if n >= 32:
        best = (1e9, -1, -1)
        for i in range(0, n-30):
            dd = np.linalg.norm(C[i+30:] - C[i], axis=1)
            j = int(np.argmin(dd)) + i + 30
            if dd.min() < best[0]: best = (float(dd.min()), i, j)
        print(f"closest far-apart (|i-j|>30): {best[0]:.4f} u between poses {best[1]} and {best[2]} ({names[best[1]]}, {names[best[2]]})")
    else:
        print("closest far-apart scan: skipped (< 32 poses)")
    if is_open:
        print(f"[INFO] --open: open-path footage, loop gap is informational (not a failure)")
    elif pct > 3.0:
        print(f"[FAIL] loop gap {pct:.2f}% > 3% (closed-loop walk not closing)")
        fails.append("loop-gap")
    elif pct > 1.5:
        print(f"[WARN] loop gap {pct:.2f}% > 1.5% target (closed-loop walk; keep watching)")
    else:
        print(f"[PASS] loop gap {pct:.2f}% <= 1.5%")

    result = 'PASS' if not fails else 'FAIL: ' + ', '.join(fails)
    print(f"\n{label} RESULT: {result}")
    return not fails

if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    is_open = '--open' in sys.argv
    if not args:
        print(__doc__)
        sys.exit(2)
    ok = analyze(args[0], 'NEW', is_open)
    if len(args) > 1:
        analyze(args[1], 'REF', is_open)
    sys.exit(0 if ok else 1)
