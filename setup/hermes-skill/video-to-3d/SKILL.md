---
name: video-to-3d
description: "Use when turning video/photos into 3D: COLMAP SLAM pipeline."
category: creative
---

# Video → 3D Scene Reconstruction

Recreate a real-world scene from handheld video or a photo set: camera trajectory (SLAM/SfM), point cloud, flythrough MP4, interactive web viewer. Toolchain: COLMAP (local GPU), no cloud services. Full commands in `references/colmap-video-pipeline.md`.

## Pipeline
1. **Assess the scene before committing.** Pull ~6 preview frames (`ffmpeg -ss <t> -i vid.mov -frames:v 1 -vf scale=960:-2 -y p.jpg`) and vision_analyze them: indoor/outdoor, texture richness, motion blur, crowds/dynamic objects. Crowds + blown-out windows + repetitive lights (fairy lights) make a noisy reconstruction, but static architecture still comes out — set expectations accordingly.
2. **Get COLMAP.** If absent and there is no sudo: micromamba static binary + conda-forge `colmap` (CUDA builds exist for linux-aarch64; recipe in the reference). Never apt-install as root-less workaround — conda-forge is the clean path.
3. **Frames:** `ffmpeg -vf "fps=4,scale=1920:-2" -q:v 2 frames/%05d.jpg`. ~4 fps gives ample overlap for short clips; downscaling to ≤1920 px keeps GPU SIFT fast.
4. **Sparse:** `feature_extractor` → `exhaustive_matcher` → `mapper`. Use exhaustive matching for ≤ ~200 frames (GPU brute force is fast and more robust); `sequential_matcher` only for long video, and its loop detection needs a vocabulary tree the user probably doesn't have.
5. **Dense** (much more visually impressive than sparse): `image_undistorter` → `patch_match_stereo` (GPU) → `stereo_fusion` → fused.ply.
6. **Deliverables:** (a) interactive three.js viewer — PLY point cloud + trajectory line + camera frustums + fly-along-trajectory button — served over local HTTP (`python3 -m http.server`), because `file://` blocks `fetch()` of the PLY/JSON; vendor three.js modules locally instead of CDN. (b) Flythrough MP4 rendered from the reconstructed poses with a numpy z-buffer rasterizer piped as rawvideo to ffmpeg — avoids open3d/pyrender, which are painful on aarch64. Starter scripts: `templates/extract_traj.py`, `templates/render_flythrough.py` (working copies may also exist at ~/slam3d/ on this host).

## Always-on rules
- **Get real intrinsics from phone-video metadata before SfM.** Parse the QuickTime `ilst` atom (Python: find `b'ilst'`, walk `[size][type][data_size]['data'][...]` items; items map 1:1 to the `keys` list order). Payloads are often ASCII strings: lens_model, `focal_length.35mm_equivalent` (e.g. "25"), f-number ("F1.48" cross-check). Then fx = (W/2)·f_eq/18 for horizontal FOV (25mm equiv → fx=1333px @1920w, hFOV 71.5°) and `--ImageReader.default_focal_length_factor = fx/W` (0.694 for 25mm). COLMAP's default guess (1.2×max_dim) can be ~2× off and silently wrecks reconstruction.
- **BA can drift focal length far from truth** on crowd/blur/pan-heavy scenes (observed: init 1280 → converged 915px, a nonexistent ~17mm-equiv lens, squashing depth ~31% — user spotted the distorted cloud). Fix: `--Mapper.ba_refine_focal_length 0` pins f (k1 stays free via ba_refine_extra_params). Patch the DB camera params (little-endian doubles on this platform) with a sqlite script, or re-extract with the right factor. Sanity-check converged f against the metadata equivalent — a >10% mismatch means drift.
- Prefer conda-forge `colmap=3.11` over 4.x for mapping: the 4.2.1 conda build's incremental pipeline collapses after ~10 registered frames ("structure-less fallback", final global BA wrecks the model — saved with ~6 points, 0.0px error, EXIT 0). 3.11 + corrected intrinsics + exhaustive matching registered 104/104 frames (0.95px reproj).
- Exhaustive matching beat sequential on this crowd scene even with good intrinsics (sequential+good-K: 5 images; exhaustive+good-K: 104).
- COLMAP 3.x `patch_match_stereo` does NOT create `stereo/depth_maps/` — if missing, every depth write fails (logged as `Check failed ... is_open()`, but exit code 0; fusion then emits a 229-byte empty PLY). `mkdir -p stereo/depth_maps stereo/consistency_graphs` first. Never move/delete the `stereo/` dir itself — `patch-match.cfg` lives there (written by image_undistorter); a missing cfg aborts patch_match immediately.
- LightGlue matcher in conda colmap builds crashes (missing libonnxruntime_providers_shared.so) — use SIFT brute force.
- COLMAP 4.x renamed generic option namespaces: `--SiftExtraction.use_gpu` → `--FeatureExtraction.use_gpu`, matching options under `--FeatureMatching.*`. Algorithm-specific options (`SiftExtraction.*`, `SiftMatching.*`) kept their names. Check `--help` before assuming 3.x syntax.
- COLMAP 4.x `mapper` errors with "`output_path` is not a directory" unless the output dir already exists — `mkdir -p sparse/0` first.
- Monocular reconstruction is up to unknown scale: normalize poses/points for display, but keep raw quaternion/translation for rendering.
- Dynamic crowds become ghost points in dense fusion — mention this or apply outlier filtering before presenting the cloud as "the scene".
- Renderers must apply the camera's radial distortion (k1) when projecting points, or frame edges misalign vs. the source video. Verify geometry by rendering the frame at time t and comparing composition against the original frame at t.
- Viewer (three.js r160): needs an import map for the bare `three` specifier (OrbitControls/PLYLoader import it); `Matrix4.makeRotationAxis` (old name `makeRotationFromAxisAngle` is gone); module-load failures are silent — add `window.onerror`/`unhandledrejection` handlers that write into the loading overlay. Serve over `python3 -m http.server` (file:// blocks fetch); cache-bust query params when iterating.
- Smoke-test bundled templates on first use; they are starting points, not end-to-end verified.
