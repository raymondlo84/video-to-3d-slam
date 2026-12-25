# video-to-3d-slam

**Handheld video → dense 3D reconstruction via monocular SLAM, entirely on one DGX Spark (GB10). No cloud, no LiDAR, no depth sensor — one RGB camera, open-source tools, and a numpy z-buffer renderer.**

![opening frame of the drone shot: the holiday display centered at scene center](results/videos/hero_drone.jpg)

## Results

Input: `IMG_4773.mov` — 26 s, 4K24 handheld iPhone clip of a crowded, Christmas-decorated hotel atrium (teddy-bear display, chandeliers, light-trees). A genuinely hard monocular SLAM case: ~50% of the frame is moving crowd, repetitive fairy-light texture, blown-out windows, motion blur.

| Stage | Result |
|---|---|
| Sparse SLAM/SfM | **208/208 frames registered** (8 fps extraction), 76,185 points, 846,557 observations, mean track length **11.1**, **1.24 px** reprojection error (focal length + k1 pinned from device metadata) |
| Dense MVS | **3,157,045 fused points** (high-quality PatchMatch, strict fusion), 3,152,194 after adaptive radius-outlier filtering — **3.6× denser** than the first-pass cloud |
| Walkthrough video | original camera path replayed from the reconstruction — [walkthrough.mp4](http://100.86.175.109:8770/img4773/walkthrough.mp4) (1280×720, 24 fps; results server) |
| Drone video | center-out reveal: starts at the scene's visual center facing the display, pulls back 5u→27u through a 300° orbit — [drone_centerout.mp4](http://100.86.175.109:8770/img4773/drone_centerout.mp4) (results server) |
| Interactive viewer | three.js point cloud + trajectory + camera frustums + fly-along-path — [`viewer/index.html`](viewer/index.html) |

Density check at the previously-sparsest region (t≈13.5 s, camera facing the hollow
atrium center): **244,906 → 744,853 visible points per frame (3.0×)** — measured by
projecting both clouds from the identical pose.

Preview clips (smaller, for quick viewing): [walkthrough_preview.mp4](http://100.86.175.109:8770/img4773/walkthrough_preview.mp4), [drone_preview.mp4](http://100.86.175.109:8770/img4773/drone_preview.mp4).

### Large binaries live on the results server — not in git

Videos and dense point clouds are too big for the repo (GitHub rejects >100 MB files
and bloats clones even below that). They live on the GB10 Spark, served with HTTP
range support (seekable streaming) by a systemd user service:

| What | Where |
|---|---|
| This scene (IMG_4773) | `http://100.86.175.109:8770/img4773/` — walkthrough, drone, previews, dense.ply (3.15M pts), sparse.ply, trajectory.json |
| Dec 24 scene (IMG_4809) | `http://100.86.175.109:8770/img4809/` — flythrough_v1, preview, dense_v2/v3.ply, sparse.ply, trajectory_v2.json |
| The server | `~/slam3d/results/` via `range_server.py` — `systemctl --user status slam3d-results` (port 8770, tailscale/LAN) |

The repo keeps only small artifacts: hero stills, sparse clouds, trajectory JSONs,
code, and docs. `.gitignore` blocks `*.mp4` / `*.mov` / dense clouds.

## The story in four acts

1. **Naive COLMAP failed.** Default settings registered only 3–11 of 104 frames, despite healthy match statistics (median 911 inliers/pair). The reconstruction kept collapsing.
2. **The camera metadata was the key.** Parsing the video's QuickTime `ilst` atoms revealed the recording lens: *iPhone 18 Pro Max back triple camera, 6.93 mm f/1.48, 25 mm-equivalent* → true focal length **fx = 1333 px** at 1920 px width. COLMAP's default guess (2304 px) and even a corrected *initialization* (1280 px) still let bundle adjustment **drift to 915 px** — a nonexistent ~17 mm-equiv lens — squashing scene depth ~31%. Fix: initialize from metadata **and pin it** (`--Mapper.ba_refine_focal_length 0`). Result: 104/104 frames, 1.21 px error, longest tracks of all attempts.
3. **The viewer had a quaternion bug.** COLMAP emitted one sign-flipped quaternion pair (q and −q are the same rotation). Linear interpolation across the flip passes through zero → a 177° camera whip for 2 frames (the visible "jump" at t≈13.4 s). Fix: hemisphere sign-correction before lerp. Verified: 0/623 frames over 4× median step (was 128×).
4. **Density pass.** The first cloud (4 fps frames, fast PatchMatch settings) was sparse
   exactly where it hurt — the view across the hollow atrium center at t≈13–14 s. Rerun with
   **8 fps frames (208 views), high-quality PatchMatch (window 4 / 12 samples / 5 iters),
   strict fusion (reproj 2.0, min 6 views)** → 3.6× the points, 3.0× the density in the weak
   region, mean track length 6.8 → 11.1. An **adaptive radius-outlier filter** (self-calibrating
   neighbor radius, no magic constants) removes the remaining specks.
5. **"Center" isn't the cloud median.** The camera operator stood in one spot and panned for 26 s; the point cloud is a hollow shell, so its median (and even the ray-focus, where all camera sight-lines converge) sits in empty air. The drone shot's opening azimuth is computed so the camera looks *through* the center at the display (least-squares ray intersection + azimuth solve), giving a centered, balanced reveal.

Full engineering details, including every pitfall hit: [`docs/PIPELINE_NOTES.md`](docs/PIPELINE_NOTES.md).

## End-to-end flow (summary)

Every command, in order, with verification checkpoints: [`docs/REPLICATE.md`](docs/REPLICATE.md). The short version:

1. Install COLMAP **3.11** via micromamba (conda-forge, no root) — *not* 4.x, see notes
2. Extract frames: `ffmpeg -vf "fps=8,scale=1920:-2"` → ~208 frames for a 26 s clip
3. **Get true intrinsics from the video's metadata** (`scripts/get_camera_metadata.py`) → focal-length factor
4. `feature_extractor` (with the factor) → `exhaustive_matcher` (GPU) → `mapper` **with focal length pinned** → verify 100% registration
5. Dense: `image_undistorter` → `mkdir stereo/depth_maps` (COLMAP won't!) → `patch_match_stereo` (**high quality**: window 4 / 12 samples / 5 iters, GPU) → `stereo_fusion` (**strict**: reproj 2.0, min 6 views) → `radius_filter.py` (adaptive outlier removal)
6. Export: downsample PLY for the web + `extract_traj.py` → trajectory JSON (raw q/t for rendering, intrinsics included)
7. Render: `render_flythrough.py` (original path; pass the extraction fps as the last arg!) and `render_drone.py` (procedural orbit, azimuth solved from the ray-focus)
8. Serve `viewer/` over HTTP (systemd user service) → orbit/fly on desktop or phone via Tailscale/LAN

## Replicate on another DGX Spark — including the Qwen4 agent path

[`docs/REPLICATE.md`](docs/REPLICATE.md) covers both routes on a fresh Spark (GB10, aarch64, CUDA 13):

- **Part A — pure CLI:** every pipeline command end-to-end, ~35 min compute for a 26 s clip, with measured timings.
- **Part B — agent-assisted with Qwen4:** serve **Qwen4-35B-A3B** on :8001 through any OpenAI-compatible runtime, point a Hermes agent at it as a custom provider, install the `video-to-3d` skill (`setup/hermes-skill/video-to-3d/`), then hand the agent the video — it reproduces the whole pipeline itself.

## Repo layout

```
results/videos/          hero stills (videos live on the results server — see Results)
results/pointclouds/     sparse.ply (76k pts), trajectory.json (208 poses) — dense.ply on the server
VERSIONS.md              version lineage per artifact family + naming policy
viewer/                  three.js point-cloud viewer (vendored, no CDN) + index.html
scripts/                 the SLAM toolkit — see scripts/README.md
scripts/pipeline/        reference run-scripts from the actual session
scripts/analysis/        diagnostic tools (metadata, DB stats, display finder, jump analyzer…)
docs/REPLICATE.md        full end-to-end replication guide (CLI + Qwen4 agent)
docs/PIPELINE_NOTES.md   engineering story & pitfall catalogue
setup/hermes-skill/      the video-to-3d agent skill
```

## Honest caveats

- **Monocular = unknown absolute scale.** All distances are in arbitrary units; shape/proportions are correct.
- **The crowd is dynamic** → violates the static-world assumption → moving people appear as ghost streaks radiating from the focus of expansion. Static architecture reconstructs cleanly. (Masking dynamic objects before reconstruction is the proper fix; not attempted here.)
- **Point-cloud aesthetic**, not photorealistic: no mesh, no 3DGS. A Gaussian-splatting pass would need a torch/CUDA stack (different install path).
- **The input video is NOT included**: it contains identifiable people and embedded GPS location metadata. Everything here is derived geometry/renders of the static scene.

## Toolkit

Everything is plain Python (numpy only) + COLMAP + ffmpeg. No torch, no GPU SDK beyond what COLMAP brings. Built and measured on a DGX Spark (GB10, 128 GB unified memory, CUDA 13.0, Ubuntu 24.04).