# Replicating this reconstruction on another DGX Spark

Complete end-to-end flow: fresh Spark → input video → SLAM trajectory → dense point cloud → rendered videos → interactive viewer. Nothing is skipped; every step has its command and its verification checkpoint.

**Target hardware/software (what this was built and timed on):** NVIDIA DGX Spark (GB10, aarch64, 128 GB unified memory), Ubuntu 24.04, CUDA 13.0 (`/usr/local/cuda`), ffmpeg, python3 + numpy. Works on any Linux box with an NVIDIA GPU; timings will differ.

**Total compute for a 26 s clip (~208 frames @ 1920 px):** ≈ 2 h for the high-quality
dense pass (≈ 35 min for a fast preview pass at 4 fps / fast PatchMatch settings).

---

## Part A — Pure CLI pipeline (no agent needed)

### Step 0 — prerequisites

```bash
# check what you have
ffmpeg -version | head -1
python3 -c "import numpy; print(numpy.__version__)"   # numpy only — no torch needed
nvcc --version | tail -1                               # CUDA toolkit (for COLMAP GPU)
```

If numpy is missing: `pip install numpy` (or your distro's package).

Optional — the GPU walkthrough renderer (~20× faster; parity-verified, used in Step 7a-alt).
One package in an isolated venv; no system packages touched:

```bash
python3 -m venv ~/gpu-env
~/gpu-env/bin/pip install cupy-cuda13x
~/gpu-env/bin/python -c "import cupy; p = cupy.cuda.runtime.getDeviceProperties(0); print(p['name'], p['major'], p['minor'])"
```

On GB10/aarch64 use **cupy-cuda13x**: aarch64 wheels exist (cp312–cp315), the wheel
bundles the CUDA 13 runtime, and NVRTC JIT covers sm_121 (Blackwell). Do not reach for
torch here — the PyTorch index's only aarch64 CUDA wheels are cu126 (pre-Blackwell,
max sm_90) and won't run on GB10.

### Step 1 — install COLMAP 3.11 (no root required)

**Use COLMAP 3.11, NOT 4.x.** The conda-forge 4.2.1 build's incremental mapper collapses on
crowded scenes (registers ~10 frames via "structure-less fallback", then the final global BA
wrecks the model — it exits 0 while saving ~6 points). 3.11 is the battle-tested mapper.

```bash
# micromamba: single static binary, user-local conda
curl -Ls https://micro.mamba.pm/api/micromamba/linux-aarch64/latest -o /tmp/mm.tar.bz2
# (on x86_64: .../linux-64/latest)
tar -xjf /tmp/mm.tar.bz2 -C /tmp bin/micromamba
export MAMBA_ROOT_PREFIX=$HOME/.mamba
/tmp/bin/micromamba create -y -p $HOME/colmap-env -c conda-forge "colmap=3.11"

C=$HOME/colmap-env/bin/colmap
$C -h | head -2    # verify — must print "COLMAP 3.11"
```

Verify GPU SIFT works later in Step 4a; if CUDA errors appear, fall back to
`--SiftExtraction.use_gpu 0` (slower, still fine for ~100 frames).

> Do **not** try the LightGlue matcher in conda builds — it aborts on a missing
> `libonnxruntime_providers_shared.so`. Plain SIFT brute force is what this pipeline uses.

### Step 2 — extract frames from the input video

```bash
mkdir -p work/frames && cd work
ffmpeg -v error -i /path/to/input.mov -vf "fps=8,scale=1920:-2" -q:v 2 frames/%05d.jpg
ls frames | wc -l    # ~8 frames per second of video; 26 s → ~208
```

Notes:
- **8 fps** is the density sweet spot: twice the views of 4 fps means far more
  triangulation hits on distant/low-texture surfaces (the densest gains show up
  exactly where a hollow room's far walls are seen through open space). For longer
  videos, lower fps or use `sequential_matcher` instead of exhaustive (Step 4b).
- **1920 px width** keeps GPU SIFT fast and memory small. Keep the aspect ratio exact
  (`scale=1920:-2`) — intrinsics are derived from this width.

### Step 3 — get the TRUE camera intrinsics from the video metadata (critical step)

COLMAP's default focal-length guess (`1.2 × max_dim`) is often ~2× wrong on phone video, and
a wrong focal length silently wrecks reconstruction (E-matrix/PnP reject everything; mapper
registers < 10 frames despite healthy match inliers).

For iPhone/QuickTime videos, the recording lens is stored in the file's `ilst` metadata atoms:

```bash
python3 ../scripts/get_camera_metadata.py /path/to/input.mov
```

It walks the QuickTime atoms and prints, e.g.:

```
lens_model:  iPhone 18 Pro Max back triple camera 6.93mm f/1.48
35mm_equiv:  25          <-- the number you need
f-number:    F1.48       <-- cross-check that decoding worked
```

Convert 35 mm-equivalent focal length to COLMAP's `default_focal_length_factor`:

```
fx_px = (width_px / 2) * f_eq_mm / 18        # horizontal-FOV convention, 36 mm full-frame width
factor = fx_px / width_px = f_eq_mm / 36
```

Example: 25 mm-equiv at 1920 px width → fx = 960·25/18 = **1333.3 px** → factor = 25/36 = **0.6944**.

Sanity-check the FOV: `hFOV = 2·atan(18/f_eq)` → 25 mm gives 71.5°. If your frames look
wide-angle, the factor should land ~0.65–0.75; a telephoto look → ~1.0+.

For non-Apple videos: try `exiftool` / `ffprobe -show_entries stream_tags`, or any EXIF
`FocalLengthIn35mmFilm`. No metadata at all? Estimate the factor from the footage and expect
to pin intrinsics later anyway (Step 4d).

### Step 4 — sparse reconstruction (the SLAM/SfM part)

```bash
C=$HOME/colmap-env/bin/colmap
FACTOR=0.6944          # from Step 3 (f_eq/36)

# 4a. GPU SIFT features (single shared camera model)
$C feature_extractor --image_path frames --database_path db.db \
    --ImageReader.single_camera 1 \
    --ImageReader.default_focal_length_factor $FACTOR \
    --SiftExtraction.use_gpu 1 --SiftExtraction.max_image_size 1920
# verify: last lines show "Features: ~10000 (SIFT)" per image, no GPU errors

# 4b. exhaustive GPU matching (best for <= ~200 frames; more robust than
#     sequential on crowd/repetitive-texture scenes)
$C exhaustive_matcher --database_path db.db --SiftMatching.use_gpu 1
# verify: "Elapsed time" ~1-2 min for 104 frames (5356 pairs)

# 4c. COLMAP 3.x mapper REFUSES to run unless the output dir exists
mkdir -p sparse/0

# 4d. incremental mapping — focal length PINNED to the metadata truth.
#     (Crowd/pan-heavy scenes make free BA drift 25-30% off; k1 stays free
#      via ba_refine_extra_params default 1.)
$C mapper --database_path db.db --image_path frames --output_path sparse \
    --Mapper.multiple_models 0 \
    --Mapper.init_num_trials 500 \
    --Mapper.min_num_matches 10 \
    --Mapper.ba_refine_focal_length 0
```

**Verification checkpoint (do not skip):**

```bash
$C model_analyzer --path sparse/0 | grep -E "Images:|Registered|Points:|reprojection"
python3 ../scripts/analysis/read_cams.py sparse/0/cameras.bin   # if binary parse fails, see below
```

Expect: `Registered images: 104` (100%), points ≥ 50k, mean reprojection error ~1–1.5 px.
Expect cameras.txt to show `SIMPLE_RADIAL 1920 1080 1333.3333 960 540 <k1>` — the focal
length must still equal your Step-3 value (pinned); k1 will be whatever the lens needs
(small, e.g. −0.05…+0.05 for corrected phone video).

If registration is poor (< 90%): re-check the focal factor (Step 3), then try
`--Mapper.ba_refine_extra_params 0` too (pin k1=0), or mask dynamic objects (see notes).

### Step 5 — dense reconstruction (GPU PatchMatch + fusion)

```bash
# 5a. undistort (writes the workspace + stereo/patch-match.cfg)
$C image_undistorter --image_path frames --input_path sparse/0 \
    --output_path dense/undist

# 5b. CRITICAL: COLMAP 3.x does NOT create these directories. If missing, every
#     depth-map write fails (logged as "Check failed ... is_open()") yet the
#     process still exits 0, and fusion emits a ~229-byte empty PLY.
mkdir -p dense/undist/stereo/depth_maps dense/undist/stereo/consistency_graphs

# 5c. GPU PatchMatch — HIGH-quality settings for the final cloud (window 4,
#     12 samples, 5 iterations ≈ 3.3× the work of fast settings; use defaults
#     5/15/5 if you have the time). The fast 3/8/4 settings leave depth holes
#     on low-texture surfaces (far walls, blown-out windows).
$C patch_match_stereo --workspace_path dense/undist \
    --PatchMatchStereo.max_image_size 1920 --PatchMatchStereo.gpu_index 0 \
    --PatchMatchStereo.window_radius 4 --PatchMatchStereo.num_samples 12 \
    --PatchMatchStereo.num_iterations 5
# verify: watch "Sweep"/"Iteration" lines; depth_maps/ fills up

# 5d. fuse depth maps into one colored cloud — STRICT settings to drop
#     crowd-ghost points (depth-inconsistent across views → high reprojection error)
$C stereo_fusion --workspace_path dense/undist --output_path dense/fused.ply \
    --StereoFusion.min_num_pixels 6 --StereoFusion.max_reproj_error 2.0
```

**Verification checkpoint:**

```bash
ls -la dense/fused.ply        # must be tens of MB, NOT ~229 bytes
grep -E "Number of fused points" <your log>   # expect 10^6 for an 8fps run
```

If fused.ply is tiny: the depth_maps directory was missing in 5b, or fusion filtered
everything (raise `--StereoFusion.max_reproj_error`).

### Step 5b — radius outlier removal (recommended)

Even with strict fusion, isolated specks and floaters survive (motion-blur mismatch,
reflective surfaces). `scripts/radius_filter.py` removes them adaptively — it
self-calibrates the neighbor radius so the median neighbor count on a subsample is
~`target`, then drops points with fewer than `min_neighbors` neighbors in that
radius. No per-scene magic constants:

```bash
python3 ../scripts/radius_filter.py dense/fused.ply dense/fused_clean.ply 5 12
# verify: prints "ROR: kept X / Y (Z%), removed N" — expect 97-99.9% kept
```

### Step 5c — far-ghost filter (crowded / glassy scenes)

Loose fusion and glass/mirror surfaces produce ghosts projected at bogus deep
depths — points far outside the room shell that radius filters miss (they are
not isolated). Since every real point was observed from a camera on the walk
path, filter by distance to the nearest camera center:

```bash
# stats first: percentiles + histogram of distance-to-nearest-camera
python3 ../scripts/far_filter.py dense/fused_clean.ply /tmp/x.ply 999 web/trajectory.json --stats-only
# pick ~P99.5 from the output (e.g. 13.0 on a walk-loop scene: real walls/ceiling
# sit inside the cutoff, the ghost tail stretched to 24u)
python3 ../scripts/far_filter.py dense/fused_clean.ply dense/fused_far.ply 13.0 web/trajectory.json
# then a stricter ROR pass for isolated specks (min_neighbors 10 vs 5)
python3 ../scripts/radius_filter.py dense/fused_far.ply dense/fused_clean2.ply 10 12
# QA: render the SAME frame before/after (TEST_FRAMES) — stray specks down,
# real geometry intact, remaining voids = genuinely unobserved regions
```

### Step 6 — export assets for viewer & renderers

```bash
# 6a. downsample/cap the cloud for the web viewer (voxel filter + random cap)
#     — feed it the ROR-filtered cloud from Step 5b
python3 ../scripts/downsample_ply.py dense/fused_clean.ply web/dense.ply 3000000 0.015
# (voxel 0.015 keeps fine detail; use 0.02-0.03 for huge clouds)

# 6b. text model + trajectory JSON (raw q/t + raw world-coordinate camera centers
#     C — the viewer applies ONE shared normalize transform to cloud and
#     trajectory so they stay aligned — plus refined intrinsics incl. k1/cx/cy)
mkdir -p sparse/0_txt
$C model_converter --input_path sparse/0 --output_path sparse/0_txt --output_type TXT
python3 ../scripts/extract_traj.py sparse/0_txt web/trajectory.json
# verify: prints "wrote ...: 208 images ... focal=1333.33 k1=..."
# verify C formula + loop closure (a transposed-R bug slips past bbox checks):
python3 ../scripts/analysis/check_c_convention.py    # json C must equal -R^T·t exactly
python3 ../scripts/analysis/loop_check.py sparse/0_txt/images.txt  # closed-loop video: gap a few % of path length
```

### Step 7 — render the videos

Both renderers are pure numpy (z-buffer splatting, SIMPLE_RADIAL distortion applied,
quaternion hemisphere-safe interpolation) piped as rawvideo into ffmpeg.

```bash
# 7a. walkthrough — replays the ORIGINAL camera path (smoothed via pose interpolation).
#     The last arg is the EXTRACTION fps of your frames (8 for the Step-2 setting) —
#     it sets the playback timeline; wrong value = wrong video duration.
python3 ../scripts/render_flythrough.py sparse/0_txt web/dense.ply web/trajectory.json \
    walkthrough.mp4 1280 24 8
# ~5-10 min for 624 frames @ 720p with a 3M-point cloud. Verify: ffprobe duration
# ≈ input video duration (26 s); extract a frame at time t and compare composition
# against the original frame at t.

# 7a-alt. GPU renderer — identical CLI and output semantics, ~20x faster on raster
#         (61 ms/frame vs ~1200 ms @ 720p, S=3, 3M pts): 624 frames rasterize in ~40 s;
#         the x264 pipe dominates wall time end-to-end (~15 min for the 3168-frame video).
#         Parity-verified vs the numpy renderer: mean abs diff 0.0000, <=0.001%
#         of pixels off by >2 (z-buffer depth-tie breaks only). Needs the Step-0 venv.
~/gpu-env/bin/python ../scripts/render_flythrough_gpu.py sparse/0_txt web/dense.ply \
    web/trajectory.json walkthrough.mp4 1280 24 8

# 7b. drone center-out reveal — procedural orbit starting at the scene's visual center
# First find where the sight-lines converge and where the subject sits:
python3 ../scripts/analysis/find_display.py     # ray-focus + density scan (prints candidates)
python3 ../scripts/analysis/azimuth.py web/trajectory.json 160   # 8fps: t=20s anchor -> kf 160
# prints THETA0 to face the subject from center (scales with your frame count)
# then render (THETA0_DEG from azimuth.py; stills first to check composition!):
THETA0_DEG=324 python3 ../scripts/render_drone.py web/dense.ply web/trajectory.json - 640 24 26 stills
# inspect /tmp/drone_still_0.jpg ... then full render:
THETA0_DEG=324 python3 ../scripts/render_drone.py web/dense.ply web/trajectory.json \
    drone.mp4 1280 24 26
```

Why THETA0 matters: the orbit center (ray-focus) is usually hollow — the camera operator
stands in the open middle. Starting azimuth must face the *subject* across the center, or
the opening frame is a void. `azimuth.py` computes it from the display anchor.

**Wide-FOV QA (k1 ≠ 0):** all renderers cull points whose *undistorted* projection
falls outside frame + 15% margin — without it, barrel distortion folds far-off-axis
points across the image center (radial starburst/X artifact, up to 8.7% of points on
the Dec-24 scene; root cause + census in PIPELINE_NOTES §13). For wide-angle scenes,
run the fold-in census and stacked-frame QA at the peak timestamp before delivering.

### Step 8 — viewer + phone access

```bash
# serve over HTTP (file:// blocks fetch of PLY/JSON)
cd web && python3 -m http.server 8765 --bind 0.0.0.0
# open: http://<host>:8765/index.html?ply=dense.ply&traj=trajectory.json
```

Make it persistent (linger is usually enabled on Spark; no sudo needed):

```bash
mkdir -p ~/.config/systemd/user
cat > ~/.config/systemd/user/slam3d-viewer.service <<'EOF'
[Unit]
Description=SLAM 3D viewer
After=network.target
[Service]
ExecStart=/usr/bin/python3 -m http.server 8765 --bind 0.0.0.0 --directory /path/to/web
Restart=on-failure
[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload && systemctl --user enable --now slam3d-viewer.service
```

Reach it from your phone: LAN IP (`ip -4 addr`) on the same Wi-Fi, or the Tailscale IP
(`tailscale ip -4`) from anywhere. Verify with `curl -s -o /dev/null -w "%{http_code}\n"`
for the page, the PLY, and the trajectory JSON.

---

## Part B — agent-assisted replication with the Qwen4 model

This is how the original run was done: a Hermes agent on the Spark, driven by a locally
served **Qwen4-35B-A3B**, following the `video-to-3d` skill. On another Spark:

### B1 — serve the model locally (OpenAI-compatible)

Serve **Qwen4-35B-A3B** (e.g. an 8-bit quant) through any OpenAI-compatible serving
runtime of your choice, so that `http://localhost:8001/v1` exposes the model.

The reconstruction pipeline itself (Part A) needs **no LLM at all** — this step only
enables the agent-assisted route. Verify:
`curl -s http://localhost:8001/v1/models` lists the model.

### B2 — point a Hermes agent at it

In the Hermes profile `config.yaml` (pattern used on this machine; model id = whatever
your server exposes):

```yaml
custom_providers:
  - name: local-qwen4
    base_url: http://localhost:8001/v1
    model: Qwen4-35B-A3B
    models:
      Qwen4-35B-A3B: {}
    models_discovered: true
```

Select that model for the session you'll use.

### B3 — install the video-to-3d skill

```bash
# profile-level skills dir (adjust profile name):
mkdir -p ~/.hermes/profiles/<profile>/skills/creative
cp -r /path/to/repo/setup/hermes-skill/video-to-3d ~/.hermes/profiles/<profile>/skills/creative/
```

The skill encodes the whole procedure — pipeline steps, the metadata-intrinsics trick, the
pinned-focal-length rule, the mkdir-depth_maps gotcha, the quaternion sign fix, the
verification checkpoints, and the pitfall catalogue. The agent loads it automatically when a
video-to-3D task appears.

### B4 — hand it the video

Prompt used for the original run (works as-is):

```
Use this video to recreate this in 3D. google best way and hint, use slam
@file:<path-to-video>.mov
```

The agent will: assess the scene from preview frames → install COLMAP 3.11 → extract frames →
mine the metadata for intrinsics → run the sparse/dense pipeline with verification
checkpoints → export the cloud + trajectory → render walkthrough/drone videos → serve the
viewer. Expect it to hit and fix the documented pitfalls (they're all in the skill).

---

## Pitfall checklist (every one of these cost real time on the original run)

1. **COLMAP 4.x conda mapper collapses** on crowd scenes — exits 0, saves ~6 points. Use 3.11.
2. **Default focal guess is ~2× off** on phone video → reconstruction registers <10 frames. Extract metadata intrinsics (Step 3).
3. **Free BA still drifts** (1280→915 px observed, a nonexistent lens) with crowd/pan-heavy scenes → **pin** `--Mapper.ba_refine_focal_length 0`. **But pinning assumes the metadata focal is right:** on img4809 the pinned metadata value (746.67 px) bent the train's wheels despite 396/396 frames @ 1.21 px. Validate calibration against a known rigid object (wheels, sign, door frame); if the geometry is wrong, unpin and let BA refine — img4809 v8 BA pulled 746.67 → 833.015 (k1 → ~0) and the wheels snapped round. See `VERSIONS.md` + the skill's calibration rule.
4. **`patch_match_stereo` never creates `stereo/depth_maps/`** → all writes fail, exit code still 0, fusion emits a 229-byte empty PLY. `mkdir -p` first (Step 5b).
5. **Never move/delete the `stereo/` dir itself** — `patch-match.cfg` lives there (written by `image_undistorter`); missing cfg aborts PatchMatch instantly.
6. **COLMAP 3.x `mapper` needs the output dir to pre-exist** (`mkdir -p sparse/0`).
7. **COLMAP 4.x renamed option namespaces** (`--SiftExtraction.*` → `--FeatureExtraction.*` etc.) — check `--help` per major version.
8. **Quaternion double cover**: sign-flipped q pairs make naive lerp pass through zero → 177° camera whips. Sign-correct before interpolating (renderers here do).
9. **Renderers must apply k1 radial distortion** when projecting, or frame edges misalign vs. the source video.
10. **three.js r160**: needs an import map for the bare `three` specifier; `Matrix4.makeRotationAxis` (old name gone); module load failures are silent → wire `window.onerror` into the loading overlay.
11. **`file://` blocks `fetch()`** of PLY/JSON — always serve over HTTP; cache-bust query params when iterating.
12. **Monocular scale is arbitrary**; normalize for display, keep raw q/t for rendering.
13. **Dynamic crowds = ghost streaks** radiating from the focus of expansion. Mitigation: mention it, filter outliers, or mask dynamic objects before reconstruction.
14. **Verify geometry by rendering**: render the frame at time t from the reconstruction and compare composition against the original frame at t. Self-consistent reprojection error does NOT prove correct intrinsics — both drifted and pinned models fit 2D data; physics + metadata is the tiebreaker.

## Measured timings (GB10, 208 frames @ 1920×1080, 26 s clip, high-quality dense pass)

Measured with a concurrent GPU workload (inference server sharing the GPU); a dedicated
GPU will be faster. The fast-settings preview pass (4 fps, PatchMatch 3/8/4) cuts the
dense stages to ~15 min total at ~1/3.6 the density.

| Stage | Time |
|---|---|
| Frame extraction (ffmpeg, 8 fps) | ~10 s |
| GPU SIFT feature extraction | ~20 s |
| Exhaustive matching (21,528 pairs, GPU) | ~6 min |
| Mapper → 208/208 registered | ~28 min |
| PatchMatch dense (high quality 4/12/5, GPU) | ~83 min |
| Stereo fusion (strict) | ~2 min |
| Radius outlier filter | ~1 min |
| Walkthrough render (624 fr, 720p, 3M pts, CPU) | ~10 min |
| Drone render (624 fr, 720p, CPU) | ~8 min |
| Viewer load (3M pts, browser) | instant |