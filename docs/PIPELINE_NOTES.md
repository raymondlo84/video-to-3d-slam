# Pipeline notes — the engineering story

Companion to `REPLICATE.md` (commands) and the `video-to-3d` skill (agent procedure).
This document explains *why* the pipeline looks the way it does, with the failures that
shaped it. Everything here was hit and fixed on the original run (26 s iPhone clip of a
crowded Christmas atrium, DGX Spark GB10).

## 1. Why the naive pipeline failed

Standard COLMAP recipe (default intrinsics, sequential or exhaustive matching, free-BA mapper)
registered only **3–11 of 104 frames** — despite match statistics that looked healthy:
601 sequential pairs with a *median of 911 geometric-verification inliers per pair*. High
inlier counts with total mapper failure is the signature of **wrong intrinsics**: the 8-point
E-matrix verification can pass with a wrong K over limited motion, but PnP registration and
triangulation then collapse.

COLMAP's default focal guess is `1.2 × max(W,H)` = 2304 px at 1920 width. The iPhone main
camera is 25 mm-equivalent → true fx = 1333 px (71.5° hFOV). The guess was **73% too long**.

## 2. Mining intrinsics from the video container

Phone video containers carry the recording lens in metadata that standard tools often don't
surface. For QuickTime/Apple: the `meta → ilst` atom list pairs a `keys` list with value items
(ASCII/UTF-16 strings or binary). `scripts/get_camera_metadata.py` walks the atoms directly
(no exiftool dependency):

- `com.apple.quicktime.camera.lens_model` → `"iPhone 18 Pro Max back triple camera 6.93mm f/1.48"`
- `com.apple.quicktime.camera.focal_length.35mm_equivalent` → `"25"`
- `com.apple.quicktime.camera.lens_irisfnumber` → `"F1.48"` (cross-check that decoding works)

Cross-validation: 6.93 mm actual × crop(36/25≈1.44 → sensor ≈ 10 mm wide) is consistent with
a 1/1.28"-class main sensor. The device's own number is authoritative — trust it over any
BA-refined value when they disagree.

Conversion: `fx_px = (W/2)·f_eq/18` (horizontal-FOV convention), `--ImageReader.default_focal_length_factor = f_eq/36`.

## 3. Why focal length must be PINNED, not just initialized

Even initialized at 1333 px, free bundle adjustment on this scene drifted to **915 px**
(≈ a nonexistent 17 mm-equiv lens; between main=25 and ultrawide=13). Mechanisms:

- **Crowd outliers**: ~50% of features are on moving people; E-verification keeps some, but
  inconsistent 2D-3D correspondences bias the joint fit.
- **Rotation-heavy motion**: the operator mostly panned in place (trajectory span ~2.5 u in a
  60-u room) — focal length is weakly observable under low parallax and slides along a
  flat loss valley.
- **f/k1 coupling**: SIMPLE_RADIAL trades focal length against distortion; the free-BA solution
  (915, k1=−0.078) and a pinned solution (1333, k1=0) both fit the 2D data at ~1 px.

**Reprojection error cannot arbitrate this** — both models are self-consistent. The tiebreaker
is physics + device metadata. Fix: `--Mapper.ba_refine_focal_length 0` (k1 stays free). Result:
104/104 frames, 1.21 px error, and the *longest average track length of all attempts* (6.8 vs
6.4/5.7) — the most consistent geometry.

A second free-BA run (init 1280, k1 free) converged to k1=**+0.84** — fisheye-level pincushion,
~10× any plausible residual for ISP-corrected phone video. Another tell that the crowd was
steering the calibration; pinning both f and k1 (`--Mapper.ba_refine_extra_params 0`) is the
nuclear option when drift persists.

**Exception — when the metadata itself is wrong (img4809 "v8", Dec 2026).** Pinning assumes the
metadata focal length is correct. On the img4809 toy-train scene the pinned ultra-wide metadata
value (746.67 px, k1 −0.0324) registered 396/396 frames at 1.21 px — yet the train's wheels
(known circles on a straight axle) rendered bent and the trajectory tore. Reprojection stats and
registration % cannot catch a self-consistent but wrong calibration; rigid scene geometry can.
Fix: leave the focal length free for BA (init from metadata, k1 = 0) — it refined 746.67 → 833.015
with k1 → ~0, and the wheels snapped round. Rule: *metadata gives the init, rigid geometry gives
the verdict*; validate against a known rigid object before trusting a pinned calibration. (See
`VERSIONS.md` "img4809 v8 generation" and the `video-to-3d` skill.)

## 4. Dense reconstruction on a hard scene

- PatchMatch with fast settings (`window_radius 3, num_samples 8, num_iterations 4`) produced
  ~880k fused points in ~12 min on GB10 — ample for point-cloud rendering at 4× the speed cost
  of defaults.
- **The display itself is a hole**: the crowd's focus-of-expansion zone (where the camera
  operator stood, ~12 u from the display) has *zero* fused points within 8 u — moving people
  destroy stereo consistency exactly where the subject is. The dense cloud reconstructs the
  static shell (walls, decorations, trees, the kiosk structure ~12 u out) cleanly; crowd
  motion appears as ghost streaks radiating from the focus.
- The fused PLY from COLMAP carries normals too (~27 B/point); `downsample_ply.py` strips them
  for the web (~15 B/point).

## 5. The quaternion jump bug (renderer, not reconstruction)

The first walkthrough video had a 2-frame teleport at t≈13.4 s. Diagnosis:

- Raw keyframe trajectory: perfectly smooth (all consecutive quaternion |dot| > 0.999 — **if
  you check the absolute value**; the actual dot at the bad pair was **−0.999**).
- Interpolated path: 9.28-unit steps vs 0.07 median — a 128× spike.
- Cause: COLMAP emitted frame 55's quaternion as the **negative** of frame 54's
  (q and −q are the same rotation — double cover). Lerping q→−q passes through the zero
  quaternion at f=0.5; renormalizing amplifies rounding noise into a random orientation
  (measured: 177.6° whip at the midpoint).
- Fix (in `render_flythrough.py`): `if dot(q0,q1) < 0: q1 = -q1` before lerping. Verified:
  0/623 frames over 4× median step.
- Diagnostic lesson: the first check used `abs(dot)` and *masked the very bug being hunted*.
  The interpolated-path step-size scan (not the keyframe scan) is what localized it.

## 6. Finding "the center" for the drone shot

Requirements: start the orbit at the scene's visual center. Candidates and why each failed or worked:

- **Cloud median**: dragged 14.3 u off by the two dense end walls (the room is a hollow shell;
  its median also lands in empty air — zero points within 2.5 u). Opening frame: content
  off-center. ✗
- **Ray-focus (least-squares intersection of all 104 camera sight-lines)**: statistically real
  (RANSAC consensus 90/300 subsets) — and it is exactly where the operator stood (trajectory
  min distance 1.35 u). But it's the hollow middle: zero points within 8 u. Orbiting *and
  looking at* it gives a void opening. ✓ as orbit center, ✗ as gaze target at t=0.
- **Resolution**: keep the orbit centered on the ray-focus, but choose the starting azimuth so
  the camera looks *through* the center **at the display**. The display anchor comes from the
  density scan along the sight-line of the frame where the subject was centered (t=20 s here:
  density jumps 70→1128 pts at s≈11.5 u). `analysis/azimuth.py` converts anchor→azimuth in the
  shot's (e1,e2) basis; `THETA0 = azimuth + 180°`. Verified via stills before full render:
  kiosk dead-center, trees flanking, balanced.

## 7. Verification methodology that worked

1. **Frame-overlay check**: render the reconstruction at time t, compare composition against
   the original frame at t (tree left / chandeliers top / garland mid-right matched).
   Necessary but *not sufficient* — drifted and pinned models both passed it.
2. **Track length & error comparison across calibration hypotheses**: the pinned model won on
   track length despite marginally higher reprojection error.
3. **Gauge-invariant shape checks**: vertical/horizontal spread using each model's own
   trajectory up-vector (raw axis ratios aren't comparable across gauges; absolute scale is
   arbitrary in monocular SLAM).
4. **Interpolated-path step-size scan** for renderer smoothness (caught the quaternion bug).
5. **Stills-before-video** for every camera-path change (caught the off-center drone opening).

## 8. What we would do differently / next steps

- **Mask dynamic objects before reconstruction** (video segmentation) — removes crowd ghosts,
  stabilizes calibration without pinning, recovers the display zone. The proper fix; skipped
  here because no segmentation model was installed on the box.
- **3DGS pass** on the corrected poses for photorealistic rendering (needs torch/CUDA stack).
- **Per-frame intrinsics check** for multi-lens videos (lens switches mid-clip would break the
  single-camera model silently).
- For long video: sequential matching + vocabulary-tree loop closure instead of exhaustive.

## 9. The density rerun (v2)

The first dense pass (4 fps frames, PatchMatch fast settings 3/8/4, fusion reproj 3.0 /
minpix 5) produced 879,818 points — but was markedly sparse in the view across the hollow
atrium center (t≈13–14 s): far walls 15–25 u away received few triangulation hits, and crowd
ghosts plus speckle cluttered the frame ("near-total black field, no continuous geometry").

Rerun recipe (`scripts/pipeline/run_dense_v2.sh`):

- **8 fps frames (208 views)** — twice the baseline samples → more triangulation rays on
  distant surfaces.
- **High-quality PatchMatch (window_radius 4, num_samples 12, num_iterations 5)** — ~3.3×
  the work of the fast settings; fills depth holes on low-texture surfaces.
- **Strict fusion (max_reproj_error 2.0, min_num_pixels 6)** — crowd-ghost points are
  depth-inconsistent across views, so they fail the tighter test and are dropped before the
  cloud is even built.
- **Adaptive radius outlier removal** (`scripts/radius_filter.py`) — self-calibrates the
  neighbor radius so the median neighbor count ≈ 12, drops points with < 5 neighbors:
  4,851 isolated specks removed, 99.8% of real geometry kept.
- Focal length + k1 pinned (same recipe as §3).

Results: **3,157,045 fused points (3.6×)**, 208/208 registered, mean track length 6.8 →
**11.1**, reprojection error 1.24 px. At the previously worst pose (t=13.5 s): 244,906 →
**744,853 visible points per frame (3.0×)** — measured by projecting both clouds from the
identical pose (`scripts/analysis/compare_density_13s.py`). Remaining artifacts: faint
speckle on shadowed walls and residual ghosting where crowds occluded surfaces — inherent
to unmasked dynamic scenes (§8).

Renderer pitfall found during the rerun: `render_flythrough.py` hardcoded `src_fps = 4.0`;
with an 8 fps trajectory the walkthrough played at **half speed (52 s instead of 26 s)**.
Fixed by making SRC_FPS an explicit CLI argument. Sanity-check output duration against the
source video duration — a 2× duration is the signature of this bug.

## 10. Trajectory alignment contract (viewer)

`extract_traj.py` writes camera centers `C` in **raw world coordinates** — the same frame
as the point cloud. The viewer (`viewer/index.html`) applies **one** shared transform —
rotate (mean camera-up → +Y), center on the cloud bbox, scale to ~14 units — to the cloud
and to every trajectory `C`/frustum position, so they can never drift apart.

Original bug: `extract_traj.py` pre-normalized `C` into the *trajectory's* bbox (~10 units)
and the viewer then applied its cloud-fit transform **again** — the trajectory was
double-scaled and double-shifted relative to the cloud, so frustums floated away from the
scene. Compounding it, the cloud was transformed by three sequential geometry operations
(rotate, translate, scale) while the trajectory got a separately composed matrix — those
don't compose identically. Fix: raw `C` in the JSON + a single composed matrix
`tM = S·T·R` applied to both. Verified with `scripts/analysis/check_traj_align.py`
(camera centers 100% inside the cloud bbox, trajectory extent ≈ the operator's few-meter
pan) and by visual overlay.

**Rule:** trajectory-JSON `C` stays raw; all normalization lives in the renderer/viewer.
(The video renderers never read `C` — they rebuild centers from raw q/t, so videos were
never affected by this bug.)

**Second trajectory bug (Dec 24 scene — same symptom, different root cause):**
`extract_traj.py` computed camera centers as `-(R·t)` — a transposed rotation — instead
of COLMAP's `C = -R^T·t` (world→cam is `x_cam = R·X + t`). Frustums sat up to 12.4u off
the true path. Crucially, the bbox sanity check above **cannot catch this**: both
conventions land inside the huge cloud bbox. What catches it: (a) numeric comparison of
the JSON `C` against `-R^T·t` (`scripts/analysis/check_c_convention.py` — must match to
machine precision), (b) loop-closure / path-shape cross-checked against the actual video
(`scripts/analysis/loop_check.py` — a closed-loop walk should gap by a few % of path
length; the wrong formula gave a visibly distorted path).

**Overlay visibility:** a 1px `THREE.Line` trajectory vanishes against dense clouds, and
opaque overlay materials get overdrawn by the transparent cloud pass. The viewer now draws
the trajectory as a `TubeGeometry` (CatmullRomCurve3 through normalized C) with
`transparent:true, depthTest:false, renderOrder:999` (frustums 998) — always on top — plus
a `line width` slider (user preference: hairline, default radius 0.001). A
`window.__diag` hook exposes traj point count / first / last / visibility for numeric
verification — don't trust full-frame screenshot vision checks for 1-8px overlays.

## 11. Far-ghost filter (distance from trajectory)

User request (Dec 24 scene): "remove more outliers, especially pixels very far." Crowd
ghosts and sky/glass mismatches project at bogus deep depths — points far outside the
room shell that radius filters can't remove (they are not isolated). The principled fix:
every real point was observed from a camera on the walk path, so drop points whose
minimum distance to ANY camera center exceeds a cutoff.

Workflow: `scripts/far_filter.py --stats-only` → percentiles + histogram of
distance-to-nearest-camera → pick ~P99.5 → filter → chain a stricter ROR pass
(min_neighbors 10) → QA by rendering the same frame before/after.

Verified on a 4.74M-pt cloud: the distribution packed within ~6u of the path with a
ghost tail stretching to 24u; cutting at 13.0 (P99.5) removed 23,046 far ghosts with
zero visible geometry loss (walls/ceiling sit inside 13u); the stricter ROR removed
another 74,101 specks. Same-timeline QA frame went "rough" → "decent". Web cloud
exported as `dense_v3.ply` (v2 kept per the no-overwrite rule).

## 12. GPU renderer (cupy) — same output, ~20× faster

The numpy walkthrough renderer runs ~1.2 s/frame at 720p with S=3 temporal supersampling
(3M points, 3×3 splat); the 132 s Dec-24 video needed ~63 min. The bottleneck is the
scatter/z-buffer (`np.minimum.at` across 9 splat offsets), not the projection.

`scripts/render_flythrough_gpu.py` ports it to GPU with **cupy** — same CLI, same output
semantics: projection math, SIMPLE_RADIAL distortion, truncating int casts, 3×3 splat,
S-sub-frame averaging and the x264 pipe are line-for-line equivalent, and the PLY
subsample keeps seed 0 / 3M cap so both renderers see identical points.

- **Z-buffer on GPU**: one CUDA kernel `atomicMin`s packed uint64 keys — high 32 bits:
  float32 depth (positive floats are order-preserving as bit-patterns), low 32 bits:
  point index — so the minimum key IS the nearest-depth splat (ties → lowest index); a
  second kernel unpacks colors. No sorting, no per-offset passes.
- **Parity gate** (run this before trusting any port): render the same frames both ways,
  compare PPMs. Verified on k1=0 (img4773) AND k1=−0.0324 (img4809) scenes: mean |Δ| =
  0.0000, ≤0.001% of pixels off by >2 (single-pixel deltas 2–33 at depth ties — numpy
  keeps the last writer within a 1e-9 tolerance rewrite, GPU keeps the lowest index;
  visually identical).
- **Speed**: 61 ms/frame raster (16.5 fps) vs ~1200 ms numpy → ~20× on the splat step.
  Measured end-to-end for the 132 s video: ~15 min wall — PLY load and the x264 encode
  pipe dominate once raster is this fast; the encoder, not the splat, is the new bottleneck.
- **Platform note (GB10/aarch64)**: use `cupy-cuda13x` — aarch64 cp312–cp315 wheels,
  bundled CUDA 13 runtime, NVRTC JIT covers sm_121 (Blackwell). torch is not an option:
  the PyTorch index's only aarch64 CUDA wheels are cu126 (max sm_90, pre-Blackwell).
  Install into an isolated venv (`python3 -m venv gpu-env`) — never system packages.
- The numpy renderer stays as the zero-dependency fallback and the parity reference.

## 13. Distortion fold-back — the radial starburst/X artifact (and why it happened)

**Symptom** (user-reported, Dec 2026, phone screenshot of flythrough v2): thin
straight stippled streaks converging at the image center, forming an X/starburst,
tinted with scene colors, painted *in front of* all geometry, unbroken across
objects. Present in img4809 flythrough v1/v2; absent from the img4773 renders and
from the three.js viewer.

**Root cause — SIMPLE_RADIAL extrapolation, not cloud noise.** The projection
`u = fx·Xc₀·rad/z + cx`, `rad = 1 + K1·r²` is only fitted inside the imaged
region. On the ultra-wide scene (img4809: k1=−0.0324, 14 mm equiv, half-FOV ≈52°),
points far off-axis (measured 46–80°) reach r² > −1/K1 ≈ 31, where rad → 0 and
then goes **negative**. A negative rad flips the projection across the principal
point: the point lands on the opposite side of the image — frequently back inside
the frame, near the center. These folded points are overwhelmingly near-camera
ghosts (z = 0.3–4 u), so they win the z-buffer and paint over the real scene.

**Evidence — fold-in census** (points whose *undistorted* projection is outside
the frame but whose *distorted* projection lands inside):

| t | folded pts | % of visible |
|---|---|---|
| 10 s | 56,537 | 2.36% |
| 30 s | 116,612 | 5.50% |
| 60 s | 121,344 | 6.09% |
| **90 s** | **139,605** | **8.68%** ← peak; matches the user-reported frame |
| 120 s | 58,162 | 2.56% |

img4773 (k1 = 0): 0.00% — structurally immune, which is why the earlier CC
ghost-filter work fixed that scene's noise but not this artifact. The viewer is
immune too (its shader applies no distortion) — "looks fine in the viewer" never
proves the renderer correct.

**Fix — undistorted-margin cull** (now in all three renderers: numpy, cupy GPU,
drone). After the existing distorted-bounds check, additionally require the
*undistorted* projection to lie within frame + 15% margin:

```python
MX, MY = 0.075 * W, 0.075 * H
zs = np.where(ok, z, 1.0)                      # guard div-by-zero; those fail `ok` anyway
u_und = fx * Xc[:, 0] / zs + cx
v_und = fy * Xc[:, 1] / zs + cy
ok &= (u_und >= -MX) & (u_und < W + MX) & (v_und >= -MY) & (v_und < H + MY)
```

Why 15% total margin is safe: barrel distortion pulls genuinely-imaged edge points
inward by ≤9% (corner case), so everything the lens actually imaged survives; the
fold zone starts at ~3× the frame radius, so the margin separates real content
from extrapolation garbage with a wide gap. No new holes or edge losses in QA.

**Verification**: flythrough_v3 (same cloud/poses as v2; 454 MiB vs 647 MiB —
smaller because the streak pixels are gone). Stacked old-vs-new comparisons at
t=20/60/90/120 s: starburst gone, geometry intact. numpy↔GPU parity re-verified
post-patch: mean |Δ| = 0.0000, 0.0001% of pixels off by >2 (depth ties only).

**Prevention checklist for future wide-FOV scenes (k1 ≠ 0):**
1. The undistorted-margin cull is the default in all renderers here — never port
   or rewrite projection code without carrying it over.
2. QA protocol: run the fold-in census (undistorted-outside ∧ distorted-inside)
   every ~30 s of the timeline; if the peak exceeds ~1–2%, stack-compare frames
   at the peak before delivering.
3. Symptom recognition: thin *straight* streaks converging at the center,
   stippled with scene colors, drawn in front of geometry = fold-back. Cloud
   filters (CC, radius, far-ghost) cannot fix it — the points are legitimate
   cloud members; the bug is in the projection, not the data.