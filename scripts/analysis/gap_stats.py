#!/usr/bin/env python3
"""Quantify rendering gaps: % black pixels in current video frames."""
import numpy as np
import subprocess, sys

def frame_at(video, t):
    raw = subprocess.run(
        ["ffmpeg", "-v", "error", "-ss", str(t), "-i", video,
         "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
        capture_output=True).stdout
    a = np.frombuffer(raw, np.uint8)
    return a.reshape(720, 1280, 3) if a.size == 720*1280*3 else None

for video, times in [("walkthrough_v2_dense.mp4", [5.0, 13.5, 14.0, 20.0]),
                     ("drone_v2_centerout.mp4", [2.0, 13.0, 20.0])]:
    print(f"--- {video} ---")
    for t in times:
        f = frame_at(video, t)
        if f is None:
            print(f"  t={t}: extract failed"); continue
        lum = f.astype(np.float32).mean(2)
        black = (lum < 8).mean()          # near-pure-black pixels
        dark = (lum < 30).mean()
        print(f"  t={t:5.1f}s: black(<8)={100*black:5.1f}%  dark(<30)={100*dark:5.1f}%")