#!/usr/bin/env python3
"""Compare speckle-gap metrics: old vs new render of the SAME pose.
Speckle black = black pixels adjacent (within 2px) to colored content —
i.e., holes inside covered surfaces, excluding large unobserved voids."""
import numpy as np
import subprocess, sys

def load(path):
    raw = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", path, "-frames:v", "1",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
        capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(720, 1280, 3)

def metrics(f):
    lum = f.astype(np.float32).mean(2)
    col = lum >= 30
    black = lum < 8
    # dilate colored mask by 2 px (3x3 twice)
    d = col.copy()
    for _ in range(2):
        d2 = d.copy()
        d2[1:, :] |= d[:-1, :]; d2[:-1, :] |= d[1:, :]
        d2[:, 1:] |= d[:, :-1]; d2[:, :-1] |= d[:, 1:]
        d = d2
    speckle = (black & d).sum()
    void = (black & ~d).sum()
    return speckle, void, black.sum()

pairs = [("/tmp/fast_walkthrough_15.9.jpg", "/tmp/test_wf_381.jpg")]
for old, new in pairs:
    try:
        fo, fn = load(old), load(new)
    except Exception as e:
        print(f"{old} vs {new}: load failed ({e})"); continue
    so, vo, bo = metrics(fo)
    sn, vn, bn = metrics(fn)
    print(f"{old.split('/')[-1]} -> {new.split('/')[-1]}")
    print(f"  speckle black (holes in content): {so:,} -> {sn:,}  ({100*(so-sn)/max(so,1):.0f}% reduction)")
    print(f"  void black (unobserved regions):  {vo:,} -> {vn:,}")
    print(f"  total black:                      {bo:,} -> {bn:,}")