# COLMAP video→3D — command recipes

Verified recipes for the full pipeline (GB10/Ubuntu aarch64, COLMAP 3.11 conda-forge).
Adapt paths; everything else is generic. Working script copies live at ~/slam3d/ on
this host (extract_traj.py, render_flythrough.py, render_drone.py, downsample_ply.py).

## 1. Install COLMAP (no sudo)

```bash
curl -Ls https://micro.mamba.pm/api/micromamba/linux-aarch64/latest -o /tmp/mm.tar.bz2
tar -xjf /tmp/mm.tar.bz2 -C /tmp bin/micromamba
export MAMBA_ROOT_PREFIX=$HOME/.mamba
/tmp/bin/micromamba create -y -p $HOME/colmap-env -c conda-forge "colmap=3.11"
C=$HOME/colmap-env/bin/colmap; $C -h | head -1   # must say 3.11
```

Never 4.x for mapping (incremental mapper collapses on crowd scenes). Never the
LightGlue matcher in conda builds (missing onnxruntime shared lib) — SIFT brute force.

## 2. Frames

```bash
ffmpeg -v error -i input.mov -vf "fps=4,scale=1920:-2" -q:v 2 frames/%05d.jpg
```

~4 fps gives ample overlap for short clips. Use `fps=8` when you need density:
2× views roughly doubles triangulation hits on distant/sparse regions.

## 3. True intrinsics from phone-video metadata

Parse the QuickTime `meta/ilst` atoms (walk `[size][type][data_size][data]` items;
items map 1:1 to the `keys` list order; payloads are often ASCII):

- `com.apple.quicktime.camera.focal_length.35mm_equivalent` → e.g. "25"
- `com.apple.quicktime.camera.lens_irisfnumber` → cross-check decoding ("F1.48")

Then: `fx_px = (W/2)·f_eq/18`, `factor = f_eq/36` (25 mm → 0.6944, fx=1333.3 @1920w).
Sanity: hFOV = 2·atan(18/f_eq); phone main cameras land at factor ~0.65–0.75.

## 4. Sparse (SLAM/SfM)

```bash
$C feature_extractor --image_path frames --database_path db.db \
  --ImageReader.single_camera 1 --ImageReader.camera_model SIMPLE_RADIAL \
  --ImageReader.default_focal_length_factor $FACTOR \
  --SiftExtraction.use_gpu 1 --SiftExtraction.max_image_size 1920
$C exhaustive_matcher --database_path db.db --SiftMatching.use_gpu 1
mkdir -p sparse/0
$C mapper --database_path db.db --image_path frames --output_path sparse \
  --Mapper.multiple_models 0 --Mapper.init_num_trials 500 --Mapper.min_num_matches 10 \
  --Mapper.ba_refine_focal_length 0
```

Verify with `model_analyzer`: expect ~100% registration, mean reproj 1–1.5 px, and
cameras.txt focal == metadata fx (pinned). If registration < 90%: re-check the factor;
if still poor, also pin k1 (`--Mapper.ba_refine_extra_params 0`).

**When NOT to pin:** pinning assumes the metadata focal length is correct for the scene. If the reconstruction is geometrically wrong despite good stats — a known rigid object (the img4809 toy train's wheels are circles on a straight axle) renders bent/elliptical, or the trajectory tears — the metadata value is wrong and pinning locks the error in. Reprojection error / registration % cannot catch a self-consistent wrong calibration; rigid geometry can. Fix: re-extract with the metadata factor as init but leave `--Mapper.ba_refine_focal_length` at its refine default (k1 init 0) and let BA correct it. Verified on img4809 (Dec 2026): BA pulled focal 746.67 → 833.015, k1 → ~0 (2.7e-05); wheels round + trajectory smooth — whereas the pinned 746.67 / k1 −0.0324 model had registered 396/396 @ 1.21 px yet bent the wheels.

## 5. Dense

```bash
$C image_undistorter --image_path frames --input_path sparse/0 --output_path dense/undist
mkdir -p dense/undist/stereo/depth_maps dense/undist/stereo/consistency_graphs
$C patch_match_stereo --workspace_path dense/undist \
  --PatchMatchStereo.max_image_size 1920 --PatchMatchStereo.gpu_index 0 \
  --PatchMatchStereo.window_radius 4 --PatchMatchStereo.num_samples 12 \
  --PatchMatchStereo.num_iterations 5
$C stereo_fusion --workspace_path dense/undist --output_path dense/fused.ply \
  --StereoFusion.min_num_pixels 6 --StereoFusion.max_reproj_error 2.0
```

- The `mkdir` is mandatory: COLMAP 3.x never creates `stereo/depth_maps/`; missing dir
  → every depth write fails (logged, but exit 0) → fusion emits a ~229-byte empty PLY.
- Quality vs speed per image (window_radius/num_samples/num_iterations):
  fast 3/8/4 ≈ 12 min per 100 frames @1920 on GB10 (measured, uncontended);
  balanced 4/12/5 ≈ 2–3× that; high 5/15/5 (COLMAP defaults) ≈ 4×. 8 fps doubles
  the frame count. Budget accordingly and check GPU co-tenancy first.
- Fusion strictness controls ghost points: crowd ghosts are depth-inconsistent across
  views, so tighter `max_reproj_error` (2.0) + higher `min_num_pixels` (6) drops them;
  looser (3.0/5) keeps more detail but more ghosts.
- Verify fused.ply is tens of MB, not ~229 bytes.

## 6. Outlier post-filter

`scripts/radius_filter.py` (shipped with this skill): adaptive radius outlier removal —
calibrates the neighbor radius so the median count on a subsample ≈ target, drops
points with < min_neighbors. Usage:

```bash
python3 radius_filter.py dense/fused.ply dense/fused_clean.ply 5 12
```

Verified on an 880k-point fused cloud: removed isolated specks/floaters, kept >99%
of real geometry; the radius auto-adapts to point spacing, so no per-scene constants.

## 7. Export

```bash
python3 downsample_ply.py dense/fused_clean.ply web/dense.ply 3000000 0.015  # voxel+cap
mkdir -p sparse/0_txt && $C model_converter --input_path sparse/0 \
  --output_path sparse/0_txt --output_type TXT
python3 extract_traj.py sparse/0_txt web/trajectory.json
```

## 8. Render

Walkthrough (original path) — last positional arg is the frame-extraction fps (sets the playback timeline):

```bash
python3 render_flythrough.py sparse/0_txt web/dense.ply web/trajectory.json out.mp4 1280 24 8
# TEMPORAL_S=3 (default): averages S jittered sub-poses per output frame → motion blur
#   (kills speckle strobing during fast pans; pairs with a 3×3 splat kernel)
# TEST_FRAMES=381,500: renders only those frames to /tmp JPGs for single-frame QA
```

Drone orbit:

```bash
THETA0_DEG=<az> python3 render_drone.py web/dense.ply web/trajectory.json out.mp4 1280 24 26
# add `stills` as the last arg to render 4 check frames (t=0/0.35/0.7/1.0) first — always
```

- Renderers must apply k1 radial distortion when projecting, and sign-correct
  quaternion pairs (`if dot(q0,q1)<0: q1=-q1`) before lerping.
- Fast-motion QA: locate the fastest rotation moments (max angular step between
  keyframes; `find_fast_moments.py`), render single frames there before/after, and
  classify black pixels — speckle (holes inside covered surfaces; fixed by 3×3 kernel
  + temporal averaging) vs void (unobserved floor/ceiling; data limit, not renderable).
  `gap_stats.py` gives per-timestamp black%.
- Orbit center: least-squares ray-focus of all camera sight-lines (where the operator
  stood), NOT the cloud median (median is dragged by dense end walls). The focus is
  often hollow, so solve the opening azimuth to face the subject across the center:
  anchor the subject along a known sight-line via a density scan, take its azimuth in
  the shot's horizontal basis, `THETA0 = azimuth + 180°`.
- Chat-size preview: `ffmpeg -i out.mp4 -vf scale=960:540 -c:v libx264 -crf 30
  -preset slow -pix_fmt yuv420p -movflags +faststart prev.mp4` (~10 MB per 26 s).

## 9. Viewer

Serve `web/` over HTTP (`python3 -m http.server 8765 --bind 0.0.0.0`, or a systemd
user service for persistence); `file://` blocks fetch of PLY/JSON. URL params:
`?ply=dense.ply&traj=trajectory.json`. Points: ShaderMaterial (round + soft +
transparent), never PointsMaterial (squares).

## 10. Verification checklist

1. Registration: ~100% frames, 1–1.5 px reproj, focal == metadata value.
2. Geometry: render the frame at time t from the reconstruction and compare
   composition against the original frame at t. Necessary but NOT sufficient —
   drifted and pinned models can both pass; metadata + physics is the tiebreaker.
3. Smoothness: interpolated-path step-size scan (a keyframe scan using abs(dot)
   hides quaternion sign flips).
4. Composition: stills before committing to any video render.
5. Duration: output ≈ source video duration (exactly 2× = hardcoded src_fps bug).
6. Fast-motion frames: speckle-vs-void classification at the fastest pan moments.
7. Calibration ground truth: a known rigid object in the scene (wheel, sign, door frame) must look geometrically correct — circles round, axles level/parallel. Good reprojection stats do NOT guarantee correct intrinsics; if rigid geometry is wrong, unpin the focal length and let BA refine (§4).

## Measured timings (GB10, 26 s clip, 104 frames @1920, uncontended)

| Stage | Time |
|---|---|
| Frame extraction | ~5 s |
| GPU SIFT features | 16 s |
| Exhaustive matching (5,356 pairs) | 66 s |
| Mapper → 104/104 registered | ~4.5 min |
| PatchMatch fast 3/8/4 | ~12 min |
| Stereo fusion | ~40 s |
| Walkthrough render (624 fr, 720p) | ~5 min |
| Drone render | ~5 min |

At 8 fps / 208 frames, matching + mapper + PatchMatch multiply ~2–4×.
Rendering cost: temporal supersampling S sub-poses × 3×3 kernel ≈ (9S/4)× the splat
work of single-pass 2×2 blocks — budget several× longer per video than the table above.
