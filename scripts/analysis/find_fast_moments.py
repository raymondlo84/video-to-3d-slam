#!/usr/bin/env python3
"""Find fastest-motion moments in the trajectory + extract video frames there."""
import json
import numpy as np
import subprocess

tj = json.load(open("web/trajectory_v2.json"))
imgs = tj["images"]
q = np.array([im["q"] for im in imgs])

# angular velocity between consecutive keyframes (deg per 0.125s at 8fps)
dots = np.abs(np.sum(q[:-1] * q[1:], axis=1))
ang = 2 * np.degrees(np.arccos(np.clip(dots, 0, 1)))
# translation speed too
t = np.array([im["t"] for im in imgs])
dt_speed = np.linalg.norm(np.diff(t, axis=0), axis=1)

order = np.argsort(-ang)
print("fastest rotation moments (kf -> time, deg/0.125s):")
for i in order[:6]:
    print(f"  kf {i+1} (t={(i+1)/8:.2f}s): {ang[i]:.1f} deg, |dt|={dt_speed[i]:.3f}")
print("fastest translation moments:")
for i in np.argsort(-dt_speed)[:3]:
    print(f"  kf {i+1} (t={(i+1)/8:.2f}s): |dt|={dt_speed[i]:.3f}")

# median for reference
print(f"median angular step: {np.median(ang):.2f} deg, median |dt|: {np.median(dt_speed):.4f}")

# extract frames at the 3 fastest rotation moments from both videos
fast_times = sorted({(i+1)/8 for i in order[:3]})
print("extracting at:", [f"{x:.2f}s" for x in fast_times])
for video in ["walkthrough_v2_dense.mp4", "drone_v2_centerout.mp4"]:
    for x in fast_times:
        out = f"/tmp/fast_{video.split('_')[0]}_{x:.1f}.jpg"
        subprocess.run(["ffmpeg", "-v", "error", "-ss", f"{x:.2f}", "-i", video,
                        "-frames:v", "1", "-y", out], check=True)
        print(" ", out)