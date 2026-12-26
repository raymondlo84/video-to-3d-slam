# video-to-3d-slam

**Handheld video → dense 3D reconstruction via monocular SLAM, entirely on one DGX Spark (GB10).** One RGB camera — no LiDAR, no depth sensor, no cloud — through open-source COLMAP, a z-buffer renderer (numpy, or ~20× faster on GPU via cupy), and a three.js viewer.

**What a single walkthrough clip yields:** a metrically-correct dense point cloud of the static scene, its recovered camera path, a rendered flythrough, and an interactive browser viewer to orbit and fly through. This repo runs the full pipeline on **two very different handheld captures** — a ~360° walk through a decorated hotel atrium (`IMG_4773`) and a closed loop around a holiday train display (`IMG_4809`) — each with its own calibration story.

## ▶ Live demo — explore the reconstruction in your browser

**[Open the interactive 3D viewer →](https://raymondlo84.github.io/video-to-3d-slam/viewer/)** — orbit, zoom, and fly the original camera path through a 2.23-million-point dense reconstruction. No install; runs entirely in the browser (three.js, vendored, no CDN).

| **Input** — handheld clip | **Output** — dense v8 reconstruction |
|:---:|:---:|
| ![Input handheld clip](results/videos/img4809/input_v8.gif) | [![Dense v8 reconstruction flythrough](results/videos/img4809/reconstruction_v8.gif)](https://raymondlo84.github.io/video-to-3d-slam/viewer/) |

*Left: a 1.8 s window from the input clip, chosen so no identifiable face appears (this is a crowded public display). Right: the same window rendered from the dense v8 reconstruction — click for the live viewer.*

*Scene `IMG_4809` — the toy-train closed loop, documented as Scene 2 below; the header animation is a flythrough of its v8 reconstruction.*

> **Why this reconstruction is trustworthy — the calibration story.** A first pass pinned the ultra-wide focal length read from the phone's metadata (746.67 px). It registered 396/396 frames at 1.21 px reprojection — stats that look perfect — yet the train's wheels, known circles on a straight axle, rendered bent and the trajectory tore. Handing the focal length back to bundle adjustment refined it to **833 px, k1 ≈ 0**; the wheels snapped round and the path smoothed. Lesson (now in the [`video-to-3d` skill](setup/hermes-skill/video-to-3d/SKILL.md)): *metadata gives the init; rigid scene geometry gives the verdict* — reprojection error alone cannot catch a self-consistent but wrong calibration. Lineage: [`VERSIONS.md`](VERSIONS.md).

---

## Results — two clips, two capture styles

This repo reconstructs **two** separately-shot handheld clips end-to-end. Different
subjects — and, measured from the recovered camera paths, different shapes:

### Scene 1 — `IMG_4773`, hotel-atrium display: a ~360° walkthrough

![opening frame of the drone shot: the holiday display centered at scene center](results/videos/img4773/hero_drone.jpg)

A crowded, Christmas-decorated hotel atrium (teddy-bear display, chandeliers,
light-trees) — a genuinely hard monocular case: ~50% of the frame is moving crowd,
repetitive fairy-light texture, blown-out windows, motion blur. The operator **walks
through the atrium while panning nearly all the way around**: the recovered path spans
an 8.5 × 7.9-unit area and accumulates 313° of yaw, but is an *open* walk — it ends
11% of its own length away from where it began (no loop closure).

| Stage | Result |
|---|---|
| Sparse SLAM/SfM | **208/208 frames registered** (8 fps), 76,185 points, 846,557 observations, mean track length **11.1**, **1.24 px** reprojection (focal + k1 pinned from device metadata, fx = 1333) |
| Dense MVS | **3,157,045 fused points** (high-quality PatchMatch, strict fusion), 3,152,194 after adaptive radius-outlier filtering — **3.6× denser** than the first pass |
| Walkthrough video | original camera path replayed from the reconstruction (1280×720, 24 fps) |
| Drone video | center-out reveal: pulls back 5u→27u through a 300° orbit facing the display |
| Interactive viewer | three.js point cloud + trajectory + camera frustums + fly-along-path |

Density check at the previously-sparseest region (t≈13.5 s, facing the hollow atrium
center): **244,906 → 744,853 visible points/frame (3.0×)** — both clouds projected from
the identical pose.

### Scene 2 — `IMG_4809`, toy-train display: a closed loop

A holiday-display toy train (red cab, gold trim, white spoked wheels) in a crowded
public atrium — 132 s, 4K24, 396 frames extracted @ 3 fps. The operator **walks a full
circuit around the display and returns to the start**: the recovered path runs ~31 units
with a start–end gap of only **3.8%** — a near-closed loop, the loop closure that makes
it a strong SLAM case — sweeping 357° of yaw. This is the scene powering the live demo
at the top of the page; its v8 reconstruction (corrected calibration) is the repo's
committed demo cloud.

| Stage | Result (v8 — corrected calibration) |
|---|---|
| Sparse SLAM/SfM | **396/396 frames registered**; focal refined **746.67 → 833.0 px**, k1 → ≈0 by bundle adjustment (story above) |
| Dense MVS | **6,520,608 fused points**; radius + connected-component filters removed just 0.46% (no ghost starbursts); web-capped to **2,228,625** for the viewer |
| Trajectory | 396 poses @ 3 fps, focal 833.0 px |
| Flythrough | 132 s reconstruction flythrough (3168 frames, 1280×720) — rendered on the host, not in git |
| Live viewer | [`dense_v8.ply`](results/pointclouds/img4809/dense_v8.ply) + [`trajectory_v8.json`](results/pointclouds/img4809/trajectory_v8.json) power the GitHub-Pages demo |

### Large binaries are mostly not in this repo

Rendered videos are too big to ship through git — they live on the reconstruction
host and are available on request. The repo carries the small artifacts that
document the result: hero stills, before/after comparison frames, sparse clouds,
camera trajectories (JSON), all code, and the full replication guide.

**One exception:** the v8 demo cloud (`results/pointclouds/img4809/dense_v8.ply`,
32 MB) *is* committed, so the interactive viewer runs directly off GitHub Pages —
an explicit decision to make the live demo self-contained. It is the repo's first
committed dense cloud; the binary-free policy otherwise stands.

Source footage (`*.mov`) never enters git — it contains identifiable people and
embedded GPS metadata.

## The `IMG_4773` atrium story — five acts

1. **Naive COLMAP failed.** Default settings registered only 3–11 of 104 frames, despite healthy match statistics (median 911 inliers/pair). The reconstruction kept collapsing.
2. **The camera metadata was the key.** Parsing the video's QuickTime `ilst` atoms revealed the recording lens: *iPhone 18 Pro Max back triple camera, 6.93 mm f/1.48, 25 mm-equivalent* → true focal length **fx = 1333 px** at 1920 px width. COLMAP's default guess (2304 px) and even a corrected *initialization* (1280 px) still let bundle adjustment **drift to 915 px** — a nonexistent ~17 mm-equiv lens — squashing scene depth ~31%. Fix: initialize from metadata **and pin it** (`--Mapper.ba_refine_focal_length 0`). Result: 104/104 frames, 1.21 px error, longest tracks of all attempts.
3. **The viewer had a quaternion bug.** COLMAP emitted one sign-flipped quaternion pair (q and −q are the same rotation). Linear interpolation across the flip passes through zero → a 177° camera whip for 2 frames (the visible "jump" at t≈13.4 s). Fix: hemisphere sign-correction before lerp. Verified: 0/623 frames over 4× median step (was 128×).
4. **Density pass.** The first cloud (4 fps frames, fast PatchMatch settings) was sparse
   exactly where it hurt — the view across the hollow atrium center at t≈13–14 s. Rerun with
   **8 fps frames (208 views), high-quality PatchMatch (window 4 / 12 samples / 5 iters),
   strict fusion (reproj 2.0, min 6 views)** → 3.6× the points, 3.0× the density in the weak
   region, mean track length 6.8 → 11.1. An **adaptive radius-outlier filter** (self-calibrating
   neighbor radius, no magic constants) removes the remaining specks.
5. **"Center" isn't the cloud median.** The operator walked *through* the atrium (the recovered path covers ~29 units, not a single spot), but the reconstruction is still a hollow shell of surfaces — so its median, and the ray-focus where all sight-lines converge, land in the empty middle of the room rather than on the display. The drone shot's opening azimuth is computed so the camera looks *through* the center at the display (least-squares ray intersection + azimuth solve), giving a centered, balanced reveal.

Full engineering details, including every pitfall hit: [`docs/PIPELINE_NOTES.md`](docs/PIPELINE_NOTES.md).

## End-to-end flow (summary)

Every command, in order, with verification checkpoints: [`docs/REPLICATE.md`](docs/REPLICATE.md). The short version:

1. Install COLMAP **3.11** via micromamba (conda-forge, no root) — *not* 4.x, see notes
2. Extract frames: `ffmpeg -vf "fps=8,scale=1920:-2"` → ~208 frames for a 26 s clip
3. **Get true intrinsics from the video's metadata** (`scripts/get_camera_metadata.py`) → focal-length factor
4. `feature_extractor` (with the factor) → `exhaustive_matcher` (GPU) → `mapper` **with focal length pinned** → verify 100% registration
5. Dense: `image_undistorter` → `mkdir stereo/depth_maps` (COLMAP won't!) → `patch_match_stereo` (**high quality**: window 4 / 12 samples / 5 iters, GPU) → `stereo_fusion` (**strict**: reproj 2.0, min 6 views) → `radius_filter.py` (adaptive outlier removal)
6. Export: downsample PLY for the web + `extract_traj.py` → trajectory JSON (raw q/t for rendering, intrinsics included)
7. Render: `render_flythrough.py` (original path; pass the extraction fps as the last arg!) — or its GPU port `render_flythrough_gpu.py` (cupy: identical output, ~20× faster) — and `render_drone.py` (procedural orbit, azimuth solved from the ray-focus)
8. Serve `viewer/` over HTTP (systemd user service) → orbit/fly on desktop or phone over the LAN

## Replicate on another DGX Spark — including the Qwen4 agent path

[`docs/REPLICATE.md`](docs/REPLICATE.md) covers both routes on a fresh Spark (GB10, aarch64, CUDA 13):

- **Part A — pure CLI:** every pipeline command end-to-end, ~35 min compute for a 26 s clip, with measured timings.
- **Part B — agent-assisted with Qwen4:** serve **Qwen4-35B-A3B** on :8001 through any OpenAI-compatible runtime, point a Hermes agent at it as a custom provider, install the `video-to-3d` skill (`setup/hermes-skill/video-to-3d/`), then hand the agent the video — it reproduces the whole pipeline itself.

## Repo layout

```
results/videos/img4773/      hero stills (drone opening frame, walkthrough frame)
results/videos/img4809/      input_v8.gif + reconstruction_v8.gif — README header teaser pair
results/comparison/          before/after frames — density check + gap fix
results/pointclouds/img4773/ sparse.ply (76k pts), trajectory.json (208 poses)
results/pointclouds/img4809/ sparse.ply (82k pts), trajectory_v2.json (396 poses); **dense_v8.ply (2.23M, corrected calibration) + trajectory_v8.json — powers the live viewer**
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
- **The full source footage is NOT included**: it contains identifiable people and embedded GPS metadata. The one exception is `input_v8.gif` — a 1.8 s teaser window chosen so no identifiable face appears, with all metadata stripped. Every other visual here (including the reconstruction flythrough GIF) is derived geometry rendered from the static scene.

## Toolkit

Everything is plain Python (numpy only) + COLMAP + ffmpeg. No torch, no GPU SDK beyond what COLMAP brings — with one optional exception: `scripts/render_flythrough_gpu.py` renders ~20× faster on the GPU using `cupy` (a single pip package in an isolated venv; aarch64 + CUDA 13 wheels exist for GB10/sm_121, where torch's aarch64 CUDA wheels are cu126-only and predate Blackwell). Built and measured on a DGX Spark (GB10, 128 GB unified memory, CUDA 13.0, Ubuntu 24.04).