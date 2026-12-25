# The SLAM toolkit (`scripts/`)

Plain Python (numpy only) + COLMAP + ffmpeg. No torch, no CUDA SDK beyond COLMAP's own —
except the optional GPU renderer, which adds one package (`cupy`) in an isolated venv.
This is the complete toolset built for the video→3D pipeline; `docs/REPLICATE.md` shows how
the pieces chain together.

## Pipeline tools

| Script | Role |
|---|---|
| `get_camera_metadata.py` | Parses QuickTime `meta/ilst` atoms straight from a `.mov` (no exiftool): prints `lens_model`, `focal_length.35mm_equivalent`, f-number. The input to the focal-length factor. Works by walking atom headers + payload strings; cross-check via the f-number item. |
| `pin_camera_params.py` | Patches the camera row in a COLMAP sqlite DB (endianness-aware: reads params both ways, verifies against the expected initial fx before writing). Used to re-seed intrinsics without re-extracting features/matches. |
| `extract_traj.py` | COLMAP TXT model (`cameras.txt` + `images.txt`) → `trajectory.json`: per-image raw quaternion/translation (for renderers), camera centers in raw world coordinates (the viewer applies one shared normalize transform to cloud + trajectory — pre-normalizing C here caused a double-transform misalignment), plus refined `focal_px`, `k1`, `cx`, `cy`. Handles the OpenCV y-down convention (`up = −Rᵀe₂`). Camera centers MUST be `C = -Rᵀt` (COLMAP world→cam is `x_cam = R·X + t`); a transposed `-(R·t)` implementation looks plausible but sits up to 12u off — verify with `analysis/check_c_convention.py`. |
| `render_flythrough.py` | Walkthrough renderer: projects the point cloud from interpolated SLAM poses with SIMPLE_RADIAL distortion, vectorized z-buffer splatting (**3×3 kernel**), pipes rawvideo → ffmpeg (H.264). Quaternion hemisphere sign-correction before lerp (see PIPELINE_NOTES §5). **Temporal supersampling**: `TEMPORAL_S` env (default 3) renders S jittered sub-poses per output frame and averages them → motion blur that kills speckle strobing during fast pans. `TEST_FRAMES=381,500` env renders only those frames to /tmp JPGs for QA. Args: `<model_dir> <points.ply> <traj.json> <out.mp4> [W] [FPS] [SRC_FPS]` — SRC_FPS (default 4.0) is the frame-extraction rate and sets the playback timeline; pass 8 for 8fps trajectories. |
| `render_flythrough_gpu.py` | GPU (cupy) port of the walkthrough renderer — identical semantics (projection, SIMPLE_RADIAL distortion, 3×3 splat, `TEMPORAL_S` sub-frames, x264 pipe) with splat + z-buffer on GPU via `atomicMin` over packed uint64 keys (high 32 bits: float32 depth, order-preserving as unsigned; low 32 bits: point index). ~20× faster: 61 ms/frame vs ~1200 ms (720p, S=3, 3M pts). Parity-verified vs the numpy renderer on k1=0 and k1=−0.0324 scenes: mean abs Δ = 0.0000, ≤0.001% of pixels off by >2 (z-buffer depth-tie breaks only). Setup: `python3 -m venv gpu-env && gpu-env/bin/pip install cupy-cuda13x` — aarch64 wheels exist and run on GB10/sm_121; do NOT use torch (its only aarch64 CUDA wheels are cu126 = pre-Blackwell). Same CLI + `TEST_FRAMES` / `BENCH=N` QA envs. |
| `radius_filter.py` | Adaptive radius outlier removal: self-calibrates the neighbor radius (median nb-count ≈ target on a subsample), drops points with < min_neighbors neighbors. Kills isolated specks/floaters without per-scene constants. Args: `<in.ply> <out.ply> [min_neighbors=5] [target=12]`. |
| `far_filter.py` | Distance-from-trajectory ghost filter: min distance from each point to ANY camera center (raw world coords from the trajectory JSON — same frame as the cloud), drop beyond `max_dist`. Kills crowd/sky ghosts projected at bogus deep depths that radius filters miss (they are not isolated). Run `--stats-only` first → percentiles + histogram → pick ~P99.5. Verified on a walk-loop scene: cut at 13.0 removed a 24u ghost tail (23k pts) with zero visible geometry loss; chain with a stricter ROR (min_neighbors 10) for another ~1.6% specks. Args: `<in.ply> <out.ply> <max_dist> <traj.json> [--stats-only]`. |
| `render_drone.py` | Procedural drone shots (no recorded path): orbit/pull-back parameterized by radius, height, sweep, target drift, all smoothstep-eased. Center = least-squares ray-focus of all camera sight-lines (bbox-guarded, median fallback). **3×3 splat kernel + `TEMPORAL_S` temporal supersampling** (same as render_flythrough). `THETA0_DEG` env var sets the opening azimuth; `azimuth.py` computes the value that faces the subject. `stills` mode renders 4 check frames before committing to video. Args: `<points.ply> <traj.json> <out.mp4|-> [W] [FPS] [DUR] [stills]`. |
| `downsample_ply.py` | PLY voxel-grid filter + random cap for web-sized clouds; strips COLMAP's normals; writes binary-little-endian PLY (x,y,z float + rgb uchar). Args: `<in.ply> <out.ply> [max_points=3M] [voxel=0.02]` (voxel 0 = cap only). |
| `make_test_data.py` | Generates a synthetic PLY + circular trajectory to smoke-test the viewer without real data. |

## Reference run-scripts (`pipeline/`)

The actual shell wrappers from the session, kept as working examples (3.x syntax, fast dense
settings, the v2 render chain):

- `run_colmap3.sh` — 3.x sparse pipeline (extract → sequential match → mapper)
- `run_colmap_fix.sh` — sparse pipeline with the metadata focal factor
- `run_dense3.sh` / `run_dense_fast.sh` — undistort → PatchMatch (fast) → fusion
- `run_dense_v2.sh` — **the final dense recipe**: 8fps frames → high-quality PatchMatch
  (4/12/5) → strict fusion (reproj 2.0, minpix 6) → ROR filter → web export + trajectory
- `run_v2.sh` — wait-for-fusion → downsample → render chain

## Diagnostics (`analysis/`)

The tools that cracked the case — useful when your reconstruction misbehaves:

| Script | What it answers |
|---|---|
| `dbstats.py` | Match-pair counts + inlier distribution per pair from a COLMAP DB (healthy matching with a failing mapper ⇒ suspect intrinsics) |
| `read_cams.py` | Dumps camera params from `cameras.bin` (verify pinned fx / refined k1) |
| `diag_jump.py` | Keyframe smoothness (quat dots, translation/rotation steps) + interpolated render-path step scan — localizes camera whips/teleports |
| `diag_pair.py` / `diag_q.py` / `count_flips.py` | Deep-dive on one keyframe pair: raw q/t, interpolated C sweep, sign-flip census — how the quaternion double-cover bug was proven |
| `find_display.py` | Ray-focus (LSQ + RANSAC consensus) + density scan along a chosen sight-line — locates the subject |
| `diag_conv.py` | Density rings around a candidate point, trajectory distance to it, densest 2u grid cells — tells you what a point actually is (hollow center? wall?) |
| `azimuth.py` | Solves the starting azimuth (in the shot's e1/e2 basis) that faces the subject from the orbit center |
| `compare_gauge.py` | Gauge-invariant shape comparison across two reconstructions (vertical/horizontal spread via each model's own up-vector) |
| `check_dense.py` | Bounding box + interior still-frame renders from a dense cloud — quality check before shipping video |
| `check_traj_align.py` | Sanity check: trajectory camera centers (raw C) must fall inside the cloud bbox — prints bbox extents + inside-% per traj/cloud pair |
| `gap_stats.py` | Rendering QA: % black/dark pixels per timestamp in a rendered video — flags gap-heavy moments |
| `speckle_compare.py` | Rendering QA: compares two frames of the same pose — separates *speckle* black (holes inside covered surfaces, fixable by splat kernel/motion blur) from *void* black (unobserved regions, data limitation) |
| `find_fast_moments.py` | Finds the fastest rotation/translation moments in a trajectory (deg per keyframe step) and extracts video frames there — where speckle strobing is worst |

## Viewer (`../viewer/`)

`index.html` — three.js r160 (vendored in `vendor/`, no CDN): PLY point cloud, trajectory
line, camera frustums every 4th pose, orbit controls, ▶ fly-along-trajectory (20 s eased
pass), auto-spin. Query params: `?ply=...&traj=...`. Must be served over HTTP (`file://`
blocks fetch). Orientation: rotates the mean camera-up to +Y; point size adapts to cloud
size (>1M pts → smaller).