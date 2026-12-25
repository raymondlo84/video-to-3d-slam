# Version lineage

**Policy: new renders/files get the next version number — old versions are never
overwritten.** Every artifact family below is versioned. The repo carries only
small artifacts (hero stills, sparse clouds, trajectory JSONs) — rendered videos
and dense point clouds are not distributed via git (available on request; see
README). Older versions of tracked artifacts remain recoverable from git history:
`git checkout <commit> -- <path>`.

## Walkthrough video — current: v3 (render lives on the reconstruction host; not in git)

| Ver | Local file | What changed |
|---|---|---|
| v1 | `flythrough_dense.mp4` | First render: drifted calibration (f≈915 px vs true 1333), 4 fps frames (104), fast PatchMatch → 880k cloud |
| v2 | `flythrough_dense_v2.mp4` | Corrected calibration (f=1333.33 pinned from device metadata) + quaternion double-cover jump fix; 880k cloud |
| **v3** | `walkthrough_v2_dense.mp4` | 3M cloud (8 fps / 208 views, high-quality PatchMatch, strict fusion, ROR filter) + gap fix (3×3 splat kernel + 3-subframe motion blur) |

## Drone video — current: v4 (render lives on the reconstruction host; not in git)

| Ver | Local file | What changed |
|---|---|---|
| v1 | `flythrough_drone.mp4` | Room-edge orbit, drifted calibration |
| v2 | `flythrough_drone_v2.mp4` | Corrected calibration, still edge-start |
| v3 | `flythrough_drone_v3.mp4` | Center-out reveal (ray-focus targeting, THETA0=324°), 880k cloud |
| **v4** | `drone_v2_centerout.mp4` | 3M cloud + gap fix (3×3 splat + motion blur) |

⚠️ Note the confusing local names: `walkthrough_v2_dense.mp4` **is** walkthrough v3,
and `drone_v2_centerout.mp4` **is** drone v4. Future files use true version numbers.

## Point clouds

| Ver | File | Points | Recipe |
|---|---|---|---|
| v1 | `dense3/fused.ply` (repo `dense.ply` in initial commit → `40f53ad`) | 879,818 | 4 fps (104 views), PatchMatch fast 3/8/4, fusion reproj 3.0 / minpix 5 |
| **v2** | `dense8/fused_clean.ply` → `web/dense_v2.ply` (repo `dense.ply` from `40f53ad`) | 3,152,194 (web-capped 3M) | 8 fps (208 views), PatchMatch high 4/12/5, strict fusion reproj 2.0 / minpix 6, adaptive ROR |

## Sparse models + trajectories

| Ver | Model | Trajectory | Notes |
|---|---|---|---|
| v1 | `sparsefix4/0` — 104/104 reg., track 6.8, 1.21 px | `trajectory4.json` (104 poses, 4 fps) | f pinned 1333.33 |
| **v2** | `sparse8/0` — 208/208 reg., track 11.1, 1.24 px | `trajectory_v2.json` → repo `img4773/trajectory.json` (208 poses, 8 fps) | + raw world-coordinate `C` fix (`e0aca02`) |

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