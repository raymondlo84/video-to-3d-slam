# COLMAP video→3D — command recipes

Verified recipes for the full pipeline (GB10/Ubuntu aarch64, COLMAP 3.11 conda-forge).
Adapt paths; everything else is generic. Working script copies live at ~/slam3d/ on
this host (extract_traj.py, render_flythrough.py, render_flythrough_gpu.py, render_drone.py, downsample_ply.py, cc_filter.py).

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
check cameras.txt focal against the metadata fx. If registration < 90%: re-check the factor;
if still poor, also pin k1 (`--Mapper.ba_refine_extra_params 0`).

**Pinned-focal tears vs. BA drift — decide with the trajectory gate, not metadata.**
`ba_refine_focal_length 0` protects against drift (observed init 1280 → 915px, a
nonexistent lens, squashing depth ~31%), but a *wrong* pinned focal has the opposite
failure: BA absorbs the residual by tearing the trajectory at weakly-constrained rigid
regions — a >5×-median step that looks exactly like matcher aliasing (observed: pinned
746.7px ultra-wide estimate → 2.6u tear = 34.5× median step at a train float). Probe:
a rigid known-shape object (wheels = true circles on a fixed axle, straight trim) that
renders warped/elliptical/doubled is a calibration signal — aliasing bends soft texture,
it does not misshape rigid geometry. Fix without re-extracting (mapper on a DB copy):

```bash
cp db.db db8.db && mkdir -p sparse8
$C mapper --database_path db8.db --image_path frames --output_path sparse8 \
  --Mapper.multiple_models 0 --Mapper.init_num_trials 500 --Mapper.min_num_matches 10 \
  --Mapper.ba_refine_focal_length 1 --Mapper.ba_refine_principal_point 1
```

Gate with `scripts/validate_traj.py`: refined focal >10% off metadata is a *correction*
when jump ratio ≤5× and the loop closes (observed: 746.7 → 833px, k1 → ~0, max step
34.5× → 1.5× median, loop 11↔358 still 0.034u). A refined model that ALSO fails the
gate is drift — restore the pinned value. Dense must be re-run from the new poses
either way (depth maps are pose-bound).

**Feature budget & registration order (loop-closure quality).** `max_num_features 4096` is a
GPU-matcher OOM workaround under co-tenancy, not a quality target: it yields mean track length
~6 observations — under-constraint that drifted a 34u closed-loop walk by 1.05u (3.07% of path)
and misregistered one frame by 2.6u (34× the median step) in repetitive-texture regions. When
the GPU is held by another consumer, run extraction+matching on CPU (verified feasible at ~400
frames: ~18 min at 4096 features) and extract with `--SiftExtraction.max_num_features 8192`
(COLMAP default) for longer tracks and tighter loop constraints. After mapping, inspect the
mapper log tail (`Registering image #N` lines): registration order is connectivity-based, not
capture order — early-named frames appearing last are weakly-connected aliasing candidates.
Gate the trajectory with `scripts/validate_traj.py` before dense.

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

Optional second stage for clustered ghosts: `~/slam3d/cc_filter.py in.ply out.ply
[vox=0.1] [min_pts=100]` — voxelize, label 26-connected components, drop components
smaller than min_pts.

**Expectation rule:** on a validated clean (non-torn) trajectory the fused cloud is
already nearly ghost-free — measured on a 6.5M-point cloud: ROR removed 0.4%, CC
0.05%. Starburst ghost halos come from trajectory tearing/aliasing upstream; if
filtering removes a large fraction, fix the trajectory, don't filter harder.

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
3. Smoothness + trajectory health: interpolated-path step-size scan (a keyframe scan using
   abs(dot) hides quaternion sign flips); shipped `scripts/validate_traj.py` automates the
   full gate — C=−Rᵀt to machine precision, name order, max/median step ratio ≤5 (jump /
   misregistration signature), consecutive q-dot ≥0, loop gap % — run it BEFORE dense/render,
   not after. **Interpreting its FAILs**: loop-gap % is endpoint-to-endpoint distance ÷ path
   length, so it can FAIL on a *better* trajectory when path length changed between runs —
   the real closure signal is the closest far-apart pair (|i−j|>30) plus the jump ratio.
   q-dot < 0 is benign when the renderer hemisphere-aligns (q and −q are the same rotation);
   it only matters for raw lerp. Accept/reject on jump ratio + closest far-apart pair.
4. Composition: stills before committing to any video render.
5. Duration: output ≈ source video duration (exactly 2× = hardcoded src_fps bug).
6. Fast-motion frames: speckle-vs-void classification at the fastest pan moments.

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
