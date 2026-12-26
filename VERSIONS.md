# Version lineage

**Policy: new renders/files get the next version number — old versions are never
overwritten.** Every artifact family below is versioned. The repo carries only
small artifacts (hero stills, sparse clouds, trajectory JSONs) — rendered videos
and dense point clouds are not distributed via git (available on request; see
README). Older versions of tracked artifacts remain recoverable from git history:
`git checkout <commit> -- <path>`.

## img4809 "v8" generation — corrected calibration (Dec 26, current)

The img4809 toy-train scene was reconstructed end-to-end a second time with a
**corrected calibration**. The earlier img4809 lineage (v1–v4 below) pinned the
ultra-wide metadata focal (746.67 px, k1 −0.0324); that model registered 396/396
frames at 1.21 px — perfect-looking stats — yet the train's wheels (known circles
on a straight axle) rendered bent and the trajectory tore. The v8 rerun left the
focal length free for bundle adjustment, which refined **746.67 → 833.015 px** with
**k1 → ~0** (2.7e-05). A rigid-geometry check confirms the fix: wheels round, axles
level, trajectory smooth. Lesson (now in the skill): metadata gives the init, rigid
geometry gives the verdict — reprojection stats cannot catch a self-consistent wrong
calibration.

All v8 artifacts share this generation name and supersede the img4809 v1–v4 cloud
and flythrough lineage (which used the pinned, incorrect calibration):

| Artifact | File | Notes |
|---|---|---|
| Sparse model | `dec24/sparse8/0` | 396 reg.; focal 833.015, k1≈0 (BA-refined from metadata init 746.67 / k1=0, NOT pinned) |
| Dense cloud | `dense8/fused_v8.ply` → repo `results/pointclouds/img4809/dense_v8.ply` | 6,520,608 fused; radius+CC filter removed only 0.46% (no starburst ghosts — the smooth trajectory prevents fairy-light aliasing at the source); web-capped to 2,228,625 |
| Trajectory | `web/trajectory_v8.json` → repo `results/pointclouds/img4809/trajectory_v8.json` | 396 poses, 3 fps, focal 833.015 |
| Flythrough | `flythrough_v8.mp4` (reconstruction host; not in git) | 3168 frames, 132.0 s |
| Input clip GIF | `results/videos/img4809/input_v8.gif` | 1.8 s teaser (source t=100–101.8 s), 480 px @ 12 fps; window chosen so no identifiable face appears — README header |
| Reconstruction GIF | `results/videos/img4809/reconstruction_v8.gif` | 1.8 s flythrough (source t=100–101.8 s), 480 px @ 12 fps; v8 cloud along the same window as the input GIF — README header (Output panel) |

The dense cloud + trajectory power the GitHub-Pages viewer (`viewer/index.html` now
defaults to them). This is the repo's first committed dense cloud — by explicit
decision: the binary-free policy is relaxed for this single 32 MB demo asset.

## Walkthrough video — current: v4 (render lives on the reconstruction host; not in git)

| Ver | Local file | What changed |
|---|---|---|
| v1 | `flythrough_dense.mp4` | First render: drifted calibration (f≈915 px vs true 1333), 4 fps frames (104), fast PatchMatch → 880k cloud |
| v2 | `flythrough_dense_v2.mp4` | Corrected calibration (f=1333.33 pinned from device metadata) + quaternion double-cover jump fix; 880k cloud |
| v3 | `walkthrough_v2_dense.mp4` | 3M cloud (8 fps / 208 views, high-quality PatchMatch, strict fusion, ROR filter) + gap fix (3×3 splat kernel + 3-subframe motion blur) |
| **v4** | `walkthrough_v2.mp4` | Ghost-speckle removal: CC connected-component filter on the v2 cloud (vox 0.1 u, drop components <100 pts) → `fused_clean_cc.ply` 3,056,876 (−3.02%); poses identical to v3 (render uses q/t) |

## Drone video — current: v4 (render lives on the reconstruction host; not in git)

| Ver | Local file | What changed |
|---|---|---|
| v1 | `flythrough_drone.mp4` | Room-edge orbit, drifted calibration |
| v2 | `flythrough_drone_v2.mp4` | Corrected calibration, still edge-start |
| v3 | `flythrough_drone_v3.mp4` | Center-out reveal (ray-focus targeting, THETA0=324°), 880k cloud |
| **v4** | `drone_v2_centerout.mp4` | 3M cloud + gap fix (3×3 splat + motion blur) |

⚠️ Note the confusing local names: `walkthrough_v2_dense.mp4` **is** walkthrough v3,
`drone_v2_centerout.mp4` **is** drone v4, and the results server renames again —
`walkthrough.mp4` = family v3, `walkthrough_v2.mp4` = family v4. Future files use
true version numbers.

## Flythrough video (img4809 — Dec 24 scene) — current: v8 generation (see note at top; v1–v3 below used the pinned, incorrect calibration)

| Ver | Local file | What changed |
|---|---|---|
| v1 | `flythrough_v1.mp4` | From the pre-clean loose cloud (4.74M pts) — star-like ghost speckle visible in voids; 663 MiB, 132 s |
| v2 | `flythrough_v2.mp4` | Ghost-filtered cloud (far-cut 13.0 u P99.5 + radius 10/12 → `fused_v3_clean.ply` 4,644,741, then CC filter → `fused_v3_cc.ply` 4,637,874, −0.15%); first render on the GPU (cupy) renderer (`8238c76`): 3168 frames, 132.000 s, 647 MiB. Isolated void specks −11% (t=90 s) / −21% (t=120 s) vs v1; geometry verified intact. **Known defect**: radial starburst/X artifact — ultra-wide distortion fold-back (see below) |
| **v3** | `flythrough_v3.mp4` | **Fold-back cull fix** in all renderers: with k1=−0.0324, `rad = 1+K1·r²` goes negative far off-axis (>~76°), flipping extrapolated points across the image center into frame (2.4–8.7% of visible points per frame, peak t=90 s; near-camera ghosts z=0.3–4 u won the z-buffer, painting streaks in front of the scene). Cull: keep only points whose **undistorted** projection lies within frame + 15% margin (barrel pulls genuinely-imaged edge points in ≤9%, so nothing real is lost). Same cloud/poses as v2; 3168 frames, 132.000 s, 454 MiB. QA at t=30/60/90/105/120 s: starburst gone, geometry intact, no new holes |

## Point clouds

### img4773

| Ver | File | Points | Recipe |
|---|---|---|---|
| v1 | `dense3/fused.ply` (repo `dense.ply` in initial commit → `40f53ad`) | 879,818 | 4 fps (104 views), PatchMatch fast 3/8/4, fusion reproj 3.0 / minpix 5 |
| v2 | `dense8/fused_clean.ply` → `web/dense_v2.ply` (repo `dense.ply` from `40f53ad`) | 3,152,194 (web-capped 3M) | 8 fps (208 views), PatchMatch high 4/12/5, strict fusion reproj 2.0 / minpix 6, adaptive ROR |
| **v3** | `dense8/fused_clean_cc.ply` | 3,056,876 | v2 cloud + CC ghost filter (vox 0.1 u, components <100 pts dropped: −3.02%) — render cloud for walkthrough v4 |

### img4809 (Dec 24 scene)

| Ver | File | Points | Recipe |
|---|---|---|---|
| v1 | `dense/fused.ply` | 1,988,767 | Strict fusion (reproj 2.0 / minpix 6) + ROR r≈0.096 (kept 98.5%) |
| v2 | `web/dense_v2.ply` | ~4.74M | Loose stereo_fusion re-run on existing depth maps (minpix 4, reproj 3.0) — no PatchMatch re-run |
| v3 | `dense/fused_v3_clean.ply` → `web/dense_v3.ply` | 4,644,741 (web-capped 2.5M) | Far-ghost cut 13.0 u (P99.5 distance-to-nearest-camera) + radius 10/12 |
| **v4** | `dense/fused_v3_cc.ply` | 4,637,874 | + CC ghost filter (components <100 pts: −0.15%) — render cloud for flythrough v2 |

## Sparse models + trajectories

| Ver | Model | Trajectory | Notes |
|---|---|---|---|
| v1 | `sparsefix4/0` — 104/104 reg., track 6.8, 1.21 px | `trajectory4.json` (104 poses, 4 fps) | f pinned 1333.33 |
| **v2** | `sparse8/0` — 208/208 reg., track 11.1, 1.24 px | `trajectory_v2.json` → repo `img4773/trajectory.json` (208 poses, 8 fps) | + raw world-coordinate `C` fix (`e0aca02`); repo export C-field corrected in `f06f597` (was transposed-R, up to 6.93 u off) |
| v1 (img4809) | `dec24/sparse/0` — 396/396 reg., 1.21 px, loop gap 3.07% | `web/trajectory_v2.json` → repo `img4809/trajectory_v2.json` (396 poses, 3 fps) | f=746.67, k1=−0.0324 from device metadata (2.22 mm f/2.2, 14 mm equiv); C verified to 8.9e-16 |

## Viewer

| Ver | Commit | What changed |
|---|---|---|
| v1 | initial | Square `PointsMaterial`; trajectory misaligned (double normalization) |
| v2 | `bf03df1` | Soft round transparent shader + size/opacity/softness GUI |
| v3 | `e0aca02` | Trajectory alignment fix: raw `C` + one shared cloud/trajectory transform |
| **v4** | `e7ed775` | Hairline `TubeGeometry` trajectory + line-width slider; overlays always on top (transparent, depthTest off, renderOrder 998/999); `window.__diag` hook; requires C-formula-verified trajectory (`C = -R^T·t`) |

## Key commits

- initial — first publication: walkthrough v2, drone v3, cloud v1
- `bf03df1` — viewer v2 (soft-round shader)
- `40f53ad` — dense v2 results (pre-gap-fix videos)
- `e0aca02` — trajectory alignment fix (viewer v3)
- `2edadfb` — renderer gap fix (3×3 splats + temporal supersampling)
- `2c41e11` — gap-fixed videos (current latest: walkthrough v3, drone v4)
- `e7ed775` — Dec 24 session: far-ghost distance filter (`far_filter.py`), trajectory C-formula fix (`-R^T·t`), viewer v4 (hairline tube + width slider), `icloud-album-fetch` skill, REPLICATE Step 5c + PIPELINE_NOTES §10/§11
- `a34f41d` — cleanup: results-server links removed from repo docs; repo stays binary-free
- `f06f597` — img4773 `trajectory.json` C-field fix (C = −Rᵀt; 208 poses, deviation → 0)
- `8238c76` — GPU flythrough renderer (`render_flythrough_gpu.py`, cupy — ~20× faster, parity-verified on k1=0 and k1=−0.0324 scenes) + docs (REPLICATE Step 0/7a-alt, PIPELINE_NOTES §12) + bundled skill sync
- `4d24e72` — distortion fold-back fix: undistorted-margin cull in all three renderers (starburst/X artifact on ultra-wide k1≠0 scenes); flythrough v3 lineage
- `312d213` — fold-back documentation: PIPELINE_NOTES §13 (root cause, fold-in census, prevention checklist), REPLICATE Step 7 QA note, bundled skill sync

## Naming going forward

New artifacts are published with explicit version suffixes (`walkthrough_v4.mp4`,
`drone_v5.mp4`, `dense_v3.ply`, …) and added alongside — never replacing — existing
files. This document is updated with each release.

**History rewrite (Dec 24):** large binaries (videos, dense point clouds) were purged
from the ENTIRE git history with `git filter-repo` — the repo now carries only code,
docs, and small artifacts (hero stills, sparse clouds, trajectory JSONs). All commit
SHAs from before the rewrite are void; use `git log` for current ones. The binaries
(videos, dense clouds) are not distributed via git — available on request; a full
pre-rewrite bundle is archived locally at
`~/slam3d/backups/repo-pre-rewrite-20261224.bundle`.

**Scene subdirs (Dec 25):** results reorganized into per-scene subdirectories
(`results/{videos,pointclouds}/img4773/`, `…/img4809/`). A Git-LFS migration of
the binaries was evaluated and parked — the repo intentionally stays binary-free.