# Case study: gussian4k — holiday atrium, 4K handheld (Dec 2026)

A 26 s handheld 4 K walkthrough (`IMG_4773.MOV`, 3840×2160 HEVC, 24 fps, 625
frames, 97.9 MB) of a Bellagio-style holiday atrium: a dense **moving** crowd,
fairy lights, a nutcracker teddy bear (used as a rigid calibration probe), a
whip-pan motion-blur valley (~t14.5–17 s) and handheld shake. Full pipeline:
COLMAP sparse → dense PatchMatch → stereo fusion → Brush 4 K 3DGS (30 k iters,
2.87 M splats) → web export → three.js viewers.

This is the lesson bank from that job. Several results overturned intuition;
each entry states the evidence, not just the rule.

---

## 1. Metadata focal is truth — pin it AND pin k1

25 mm-equiv / f1.48 main camera → `fx = (W/2)·f_eq/18` = **1333.248 px @1920**
(factor 0.6944; 2666.496 @3840). Free-focal BA on this clip walked
1333.25 → 926 px (−30.5 %, ~17 mm-equiv) and squashed depth ~31 % — the classic
"drift to a nonexistent lens" on crowd/blur/pan-heavy footage.

**The k1 trap:** with focal pinned but k1 free, BA had nowhere to put the
systematic 2 D residuals (fairy-light aliasing + crowd + blur) and compensated
with an unphysical pincushion — **k1 = +0.83** (≈57 % radial displacement at the
frame corners; impossible for an iPhone lens). The fused cloud came out as a
**cylindrical wrap** ("looks like a 360 and the scene is not connected"): BA had
found a cylinder-bent 3 D structure to absorb the residual.

**Fix:** rectilinear model — `SIMPLE_RADIAL` with **k1 pinned to 0** alongside
the pinned focal. The wrapped v1 model was archived; the k1=0 re-map (fix3)
registered 208/208 with a clean trajectory. Rule: when you pin focal, pin k1 too
unless you have a rigid-object signal that says otherwise.

## 2. Crowd masking DESTABILIZED SfM — dropped on evidence

Intuition: mask the crowd (geometric bottom-35 % band, feathered) so its motion
can't corrupt matching. Tested in isolation (uniform 8 fps, rectilinear, pinned,
seed 3):

| model | crowd mask | registered | gate (jump ratio) |
|---|---|---|---|
| v3b | snap-select + mask | 188/195 | **FAIL** 63.7× |
| v3c | uniform + mask | 208/208 | **FAIL** 273× |
| fix2 | uniform, no mask | 202/208 | 5.9× (ok-ish) |
| fix3 | uniform, no mask | 208/208 | **PASS 1.9×** |

Both masked models tore the trajectory; both unmasked models were stable. The
real error sources were the **blur valley + the hard video tail**, not the crowd
— the crowd is present in good frames too, so masking never removed the actual
problem; it only removed matching features and destabilized registration.
**Verdict: drop the mask.** Crowd *ghosts* in the dense cloud are a separate,
later problem — handled by outlier filtering (§7), not by masking the input.

## 3. Frame selection: snap-sampling made duplicate pairs (degenerate)

"Pick the sharpest frame in a ±2-file window around each 8 fps slot" selected
197 frames — but 41 of them were **duplicate consecutive pairs** (21 %): the
snap windows overlapped, so the same physical instant appeared twice with a
~zero baseline. Zero-baseline pairs are degenerate for triangulation (they
corroborated each other's CHOLMOD solves → "matrix not positive definite" and a
chain that broke at frame 00103).

**Fix — blockwise selection:** partition the clip into disjoint consecutive
3-file blocks per 8 fps slot and take the sharpest frame *within each block*
(`select_blocks.py` logic). Result: 195 unique frames, **0 duplicates**. Rule:
selection windows must not overlap; verify the registered set has no duplicate
consecutive names before blaming the matcher.

## 4. The floor was never there — footage limit, not a bug

The fused cloud held only the upper band (decor, columns, medallions, railings);
the floor / lower third was empty. The camera was level, but the floor was
**occluded by the dense moving crowd in the source** — moving crowd gives no
consistent depth, so PatchMatch correctly produced none. Confirmed against the
raw frames. Do not chase it with looser fusion; it is a data limit. (Same limit
the bear-xmas job shipped with.)

## 5. Foggy splat convergence — the quality ceiling on this footage

The 4 K splat (30 k iters, 2.87 M splats, SH deg 3) rendered **coherent but
soft** in the cupy EWA renderer and **radially smeared** in the WebGL viewer.
Every pipeline suspect was eliminated with evidence:

- **FOV/intrinsics:** cameras.js carried fx=1333.248 with 3840×2160 dims (§6);
  fixed to 2666.496 and *confirmed loaded in-browser* — smear unchanged.
- **Export corruption:** `strip_frest.py` + `subsample_ply.py` verified
  byte-exact (field-match first/mid/last vertex).
- **Outliers:** 47 % of splats sat outside the camera-path bbox (§7); filtered —
  smear unchanged.
- **NaN / camera placement:** none; 208/208 cameras inside the splat bbox.

**Root cause: foggy convergence.** The optimizer fit the blurry/crowded footage
with *transparent* splats — median opacity **fell 0.43 → 0.17** across training
(54.6 % of splats < 0.2 opacity). Transparent splats + alpha compositing = haze.
This is the footage's ceiling (crowd + whip-pan blur + fairy-light aliasing +
shake), **not a bug**: it matches the delivered bear-xmas benchmark (same
atrium, also soft/ghosted). Two rules follow:
- **The WebGL (depth-sorted) viewer is the quality reference**; a cupy/blend
  render can disagree — reconcile against the viewer before trusting either.
- **Benchmark against a known-good job** (bear-xmas) before declaring failure;
  "soft on dynamic crowd footage" may be the expected result, not a regression.

## 6. cameras.js intrinsics MUST match the training resolution

`make_cameras.py` copies `trajectory.json`'s focal verbatim and stamps
`--width/--height`. The trajectory came from the **1920** model (focal 1333.248)
but the splat trained on the **4 K** model — so cameras.js paired a 1920 focal
with 4 K dims: `fx=1333.248 @ 3840×2160`. The viewer computes projection scale
`(2·fx)/width` → it rendered at a **~110° FOV instead of the trained 71.5°**,
stretching every splat radially from center (the smear signature).

The cupy renderer **hid** this (it scales focal by `W/1920` itself); the viewer
trusts cameras.js literally. **Fix:** the focal written to cameras.js must match
the target width — `fx = focal_px · width/1920` (2666.496 @3840). Whenever you
rescale a model for training (×2 → 4 K), regenerate scene cameras at the same
scale. Symptom to remember: *radial streaks from a center vanishing point that
don't change when you "fix" other things* → check the intrinsics/FOV pairing.

## 7. Outlier splats / points — filter before web export

Dense reconstruction scattered geometry far beyond where the cameras walked:
splat positions reached ±300 u against a ~10 u camera path (47 % of splats
outside the path-bbox ±15 u). `scripts/filter_splats.py` keeps splats within the
camera-path bbox ± margin (reads the path from `deliver/cameras.js`). This is
web-export hygiene (smaller, cleaner asset); note it did **not** fix the §5
smear (that was convergence, not outliers) — keep the two diagnoses separate.
Point-cloud analogue: `scripts/far_filter.py` (distance-to-nearest-camera cut).

## 8. Loop closure — COLMAP won't do it; redistribute the drift

The walk was a **closed loop**, but the incremental mapper never enforces loop
closure, so drift accumulated: last frame landed **2.912 u and 52°** from the
first, on an otherwise perfectly smooth path (max step 0.249 u, q·q′=1.0000 —
the trajectory gate passed because it checks *jumps*, and there were none).

**Fix — geometric drift redistribution** (`scripts/loop_close.py`): apply a
world-frame correction `K_i = slerp/lerp(I, K_end, i/(N-1))` with
`K_end = T_0 · T_{N-1}^{-1}`, so `T'_0 = T_0` (start pinned) and
`T'_{N-1} = T_0` (loop closed), while consecutive relative poses stay ~unchanged
(`K_i ≈ K_{i+1}`) — the smooth odometry survives. Result: gap **2.912 → 0.000000
u**, max step 0.249 → 0.256 u.

Caveats:
- This is **geometric** closure, not a re-BA against the images — it does not
  re-fit photometrics.
- It assumes the loop was walked **facing forward** (so the 52° is orientation
  *drift*). If the camera actually panned during the walk, a full-SE(3) closure
  over-twists — do a **position-only** closure (snap the translation, leave
  orientation).
- Closing the trajectory does **not** sharpen already-trained splats; they stay
  fit to the drifted poses until retrained on the corrected trajectory.

## 9. WebGL capture must sort-sync, spinner-poll, and never reuse a profile

Headless verification of the splat viewer has three traps, each hit once:
- **`--virtual-time-budget` races the streaming download** — the viewer's
  progress-bar `fetch()` is a stream; virtual time exhausts mid-download (screenshot
  caught it at 63 %). **Poll the real spinner** (`spinner.style.display=='none'`,
  up to 300 s) instead.
- **The depth sort is async in a Worker** — waiting for load is not enough; an
  unsorted render is radial garbage. Wrap `Worker` to count `depthIndex`
  arrivals (`window.__sorts`), set the view, and **wait for `__sorts` to
  increment** before capture (bear-xmas `capture_webgl.py` pattern).
- **Reusing `--user-data-dir` serves a stale cache** — a patched cameras.js/PLY
  is ignored. **Fresh profile per run** (`/tmp/..._<timestamp>`), and print the
  loaded intrinsics (`window.SCENE_CAMERAS[0].fx`) to confirm what the page
  actually got.

Renderer: Playwright Chromium (`~/.cache/ms-playwright/chromium-*`) on
`--use-angle=vulkan` = hardware WebGL. The managed harness browser is
**software** WebGL (≈1 fps smear on million-splat scenes) — fine for "does the
HUD say the right thing," not for judging pixels.

## 10. Hardware-accelerated Chrome for verification

`--headless=new --use-gl=angle --use-angle=vulkan --ignore-gpu-blocklist`
(`/snap/bin/chromium` or the Playwright build) on `DISPLAY=:1` renders crisp
(12 fps point cloud, 0.1 s load) where software-WebGL smears at 1 fps. Use it to
verify any delivered viewer before handing over a URL — and wait for the app's
ready hook, not HTTP 200.

## 11. Viewers shipped with this job

- `viewer/pointcloud.html` — PLY cloud (p1-p99 robust fit) **+ trajectory
  overlay**: loop-closed path (cyan TubeGeometry) vs drifted (orange) + gap
  line, sized to the cloud diag and drawn `depthTest:false` so a thin path is
  visible against a dense cloud. Trajectory auto-job-matched from the loaded
  cloud's path (`jobs/<job>/traj/…`).
- `viewer/trajectory.html` — standalone trajectory viewer (same overlay logic).
- Both vendor three.js locally and serve over `python3 -m http.server`
  (`file://` blocks `fetch`).