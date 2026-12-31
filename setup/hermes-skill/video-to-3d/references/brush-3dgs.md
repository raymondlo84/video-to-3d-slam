# Brush 3DGS on GB10 — build, train, export, deliver

Brush (https://github.com/ArthurBrussee/brush) is a Rust/wgpu-Vulkan 3D Gaussian
Splatting trainer. It is the only viable 3DGS route on GB10: PyTorch has no
Blackwell-capable aarch64 wheels (the aarch64 CUDA index stops at cu126 /
pre-Blackwell; the cu128/cu130 indexes carry only torch 2.0.1 aarch64), so any
torch-based trainer (original 3DGS, gsplat, nerfstudio) is out.

## Build
- No prebuilt aarch64-linux release binary exists. Build from a fresh clone:
  `cargo build --release -p brush-cli` (~6 min on 20 cores).
- `brush-cli` = headless trainer. `brush-app` = GUI viewer (needs a display).
- Requires Rust 1.88+ and a Vulkan ICD (nvidia_icd.json is present on GB10).

## Dataset assembly (from a COLMAP scene)
Layout the trainer expects:
```
scene/
  images/*.jpg                      # the extracted frames
  sparse/0/{cameras,images,points3D}.bin
  init.ply                          # OPTIONAL dense initializer (see below)
```
- SIMPLE_RADIAL cameras map natively (Brush converts to RadialTangential8).
- **init.ply**: a dense fused PLY in the SAME world frame as the sparse model
  (e.g. the COLMAP stereo_fusion output, outlier-filtered) named `init.ply`
  overrides the sparse points3D initializer and converges much better. Any
  stray `.ply` anywhere in the tree is also eligible as init — name it
  `init.ply` explicitly to avoid ambiguity.

## Train
```
brush-cli scene \
  --subsample-points 2 \
  --total-train-iters 30000 \
  --export-every 2500 \
  --export-path <outdir>/ \
  --export-name "scene_v1_{iter}.ply" \
  --seed 42
```
- Rate reference: ~15 min per 2500 iters on 396 frames @1920 while co-tenanted
  with a ~80GB inference server at 95% GPU util. ~4M splats → ~1GB export at
  SH degree 3.
- `--subsample-points 2` halves the init cloud for speed; drop to 1 for max quality.
- It is a long job: run in foreground or a notify-background job. Checkpoint
  exports land every `--export-every` iters, so an intermediate model can be
  pulled at any point.

## Export format
Standard 3DGS binary-LE PLY, 59 properties / 236 bytes per splat:
`x y z scale_0..2 opacity rot_0..3 f_dc_0..2 f_rest_0..44`.
Header carries `comment` lines (Exported from Brush, Vertical axis, SH degree,
SplatRenderMode) — web viewers ignore comments.

## Web delivery (antimatter15/splat viewer)
The viewer renders DC color only (f_dc), so higher-order SH is dead weight:
1. **Strip f_rest**: `scripts/strip_frest.py in.ply out.ply` → 14 props /
   56 B/splat (~4.2× smaller). VERIFY before shipping: read back the
   first/mid/last vertex and field-match x,y,z,scale,opacity,rot,f_dc against
   the original — this tool had two row-offset bugs caught only by that check.
2. **Subsample to the target size**: `scripts/subsample_ply.py in.ply out.ply N`
   keeps every Nth vertex, or `T:<count>` keeps an evenly spaced exact count
   (e.g. `T:1250000` → 70.0 MB). The user views links on a phone and accepts
   ~70MB / ~1.25M splats — do NOT arbitrarily shrink below a size they have
   said is fine. Keep HQ files alongside under distinct names (versioning rule).
3. **Byte-based download progress is mandatory above ~20MB.** The stock
   viewer's `#progress` bar is driven by splat count (`vertexCount`), which
   stays 0 for the entire PLY download — the page shows the loading cube with
   zero feedback and a large file looks hung (this read as "phone can't handle
   it" until the user said the real need was a progress bar). Patch
   `main.js` + `index.html`:
   - add `<div id="dl-label">` (absolute, **bottom-center** — `bottom:~26px`;
     top-center collides with the page header title);
   - **show it with an explicit `dlLabel.style.display = "block"` at every
     use site**: the element's CSS ships as `display:none`, and setting
     `style.display = ""` (empty) falls back to the stylesheet's `none` — the
     label then silently never appears while the bar still moves;
   - after `splatData` is allocated: capture `totalBytes`, define
     `showDownload(got)` setting bar width = got/totalBytes and label
     `Downloading scene… N% (X.X MB / Y.Y MB)`; call once with 0;
   - call `showDownload(bytesRead)` inside the reader loop after each chunk;
   - **the post-download phase needs real progress, not a static label**: the
     worker's `generateTexture()` + depth `runSort()` are a second multi-second
     stall. From inside both worker loops, `self.postMessage({proc: p})` every
     ~0x20000 splats (`0.6·i/N` in generateTexture, `0.6 + 0.4·i/N` in the
     sort's depth loop); the main-thread handler sets bar width = p and label
     `Processing splats… N%`. After the download loop, hand the buffer to the
     worker, then reset the bar to 0% and show the processing label — leaving
     it at 100% reads as "done" while the page is still working;
   - **the handoff must SELF-TRIGGER the sort — map the trigger chain before
     touching it.** The stock worker's `{buffer}` handler only *sets*
     `buffer`/`vertexCount`; `runSort()` (the stall the processing bar reports)
     runs only when a `{view}` message arrives from the rAF render loop. A
     one-shot post-download handoff that only sets state freezes the bar at
     "Processing splats… 0%" forever — call `throttledSort()` at the end of the
     `{buffer}` handler, and guard the sort's re-fire `setTimeout` with
     `&& buffer` (unguarded, every `{view}` during the buffer-less download
     re-triggers an immediate-return sort in a tight loop). A partial-buffer
     "streaming" handoff (posting partial `splatData.buffer` mid-download) can
     double-duty as the de-facto trigger; removing one without an explicit
     trigger swaps one freeze for another. Corollary: reproduce a stall on the
     CURRENT code before deleting a suspected mechanism, and re-test immediately
     after any deletion.
   - in the render loop: when `vertexCount > 0` hide bar + label;
   - in `main().catch`: hide bar + label so errors are readable.
   Verify under simulated slow network: CDP `Network.emulateNetworkConditions`
   with `downloadThroughput=2000000`, poll the label every ~3s — it must climb
   monotonically with correct MB counts, then flip to "processing", then the
   scene renders. A local-network download is too fast to observe this way.
   Prove visibility, not DOM presence: poll `getComputedStyle(label).display`
   and `label.getBoundingClientRect()` (top > 0.7·innerHeight confirms bottom
   placement) while the percentage climbs — a 0%-width bar is invisible by
   definition, so the text label is what proves the phase.
4. **Serve same-origin** from the results server (:8770). The viewer's default
   URL base is hardcoded to huggingface.co — patch it to `location.href` so a
   bare `index.html` loads a same-dir default (`scene_web_v3.ply`), or pass an
   absolute `?url=`.
5. **Version the web asset** (scene_web_v1, _v2…) and state the version on
   delivery; never overwrite the previous one.
6. **Scene cameras are generated, never hand-written** (`scripts/make_cameras.py`
   in the video-to-3dgs repo): reads the trajectory JSON and emits the viewer's
   `cameras` array + default view. The antimatter15 viewer's camera entries are
   **camera-to-world** — counterintuitive: `position` = camera center `C` in
   world coords (NOT COLMAP's `t`), and `rotation` = rows of `R_c2w`
   (`rotation[j] = [right_j, down_j, fwd_j]`), because `getViewMatrix` internally
   transposes to build the world→cam matrix. Feeding raw COLMAP q/t (w2c) renders
   a black screen with stray splats and NO error. Assert `C = −Rᵀt` and that the
   axes equal the rows of `qvec_to_R(q)`; cross-check against the viewer's own
   hardcoded demo cameras (their `down` axis ≈ +Y and `position` reads as a
   camera center — same convention). In `resize()`, rescale intrinsics with a **uniform focal preserving the
camera's vertical FOV** — `fv = camera.fy * innerHeight / camera.height`,
passed to both `u_focal` and `getProjectionMatrix(fv, fv, innerWidth,
innerHeight)`: x-scale == y-scale == fv at any viewport aspect, so portrait
fills the screen and crops horizontally instead of stretching. **Never
rescale fx and fy per-axis** (`fx·W/cam.w`, `fy·H/cam.h`) — that locks the
native FOV into the viewport and stretches portrait ~3.9× (390×844) while
looking fine on a 16:9 desktop. Verify isotropy from the projection math
(viewport-pixel scale = W/2·2fv/W = fv on both axes), not a screenshot.
7. **Downloads must be gzip-safe.** GitHub Pages / any CDN gzips binary assets:
   `content-length` is the COMPRESSED size but `response.body` streams
   DECOMPRESSED bytes (a 16 MB .splat arrived with content-length 15.3 MB). A
   download routine that pre-allocates from content-length and `set()`s chunks
   overflows mid-stream → `RangeError: out of bounds` → caught by `main().catch`
   → loading cube forever, despite HTTP 200 and a byte-identical file on disk.
   Fix: grow the buffer on demand (copy old data, `Math.max(needed, len*2,
   1<<20)`), trim to bytes-read after the loop, and use `max(totalBytes, got)`
   in the progress label so gzip never shows "16.0 / 15.3 MB". This bug is
   invisible to local http.server tests (no gzip) and curl probes (no
   `Accept-Encoding`) — only a real-browser load catches it.

## Demo GIFs from the harness browser
Deterministic capture rules:
- **ONE heavy load per browser session.** A second splat load in the same
  session contends with the daemon even after the first finishes (spinner
  never clears; `js()`/`Page.navigate` time out). Capture each frame set in a
  separate session; the daemon recovers once the previous page is done.
- **Pin the camera via the URL hash, not console hooks**: the viewer reads
  `location.hash` as a flat world→cam matrix at startup and disables the
  carousel — `index.html?url=X.splat#<encodeURIComponent(JSON.stringify(vm))>`.
  Compute `vm` in Python from the trajectory; it equals exactly what the
  viewer's `getViewMatrix` emits (verified identical), so the same viewpoint
  reproduces across runs with zero in-page instrumentation.
- **Poll state, don't use fixed waits**: loop on `spinner.style.display ==
  "none"` (splats loaded) every ~6 s up to ~50 s, then `Page.bringToFront`
  + ~2 s + screenshot, and copy the screenshot to a stable path IMMEDIATELY
  (the harness overwrites its own shot path on every call).
- **Training-progression GIF**: subsample every checkpoint to the SAME splat
  count (`T:200000`) so the comparison shows quality, not density; capture each
  from the pinned viewpoint (one session each); burn iteration labels with PIL
  (bottom-left, translucent box); repeat each frame ~12× at 10 fps for hold
  time; assemble with the standard ffmpeg palettegen/paletteuse recipe.
- **Vision verdicts on sparse/noisy renders are unreliable and self-contradictory**: the same 200 K
  view was called "coherent" in one run and "noise" in another; an identical-code
  portrait render was called "vertically stretched" in one run and "natural
  proportions" in another — the stretch claim was disproved by the projection
  math (uniform focal ⇒ x-scale == y-scale, so stretching is impossible). Trust
  state hooks (spinner/fps/vertexCount), DOM geometry, and math over any single
  vision verdict; use vision only for coarse scene content. Logical checks still
  apply — a later checkpoint of the same scene cannot be worse than an earlier one.

## Verification (do not skip)
- A BLUE CUBE = the viewer's loading spinner (vertexCount===0) = splats have
  not loaded yet. Client-side state, not a server fault — a fast HTTP 200 on
  the PLY proves nothing about the client. With the download-progress patch,
  the cube + moving bar = still downloading (normal for a large file); cube +
  static or missing bar = real stall. Diagnose before shrinking anything.
- The viewer's render loop drives the worker depth-sort via requestAnimationFrame.
  A hidden/background tab freezes rAF → the worker never receives a `view` msg
  after the buffer is set → stuck on the cube with NO error. The freeze also
  covers every rAF-loop UI update (spinner/bar hiding, fps readout), so even a
  COMPLETED load looks stuck when the tab is backgrounded — the label sits
  frozen at its last `{proc}`% and the spinner never clears (and with a
  self-triggering `{buffer}` handler the worker can even finish while the page
  looks dead). `Page.bringToFront` before judging liveness or capturing
  evidence. To verify worker completion regardless of the tab: stamp
  `document.title` inside worker.onmessage on depthIndex arrival (the `camid`
  element is cleared every frame; title persists).
- Headless chromium (`--headless=new --enable-unsafe-swiftshader --timeout=…`
  `--enable-logging=stderr`) does NOT complete the worker sort (the fetch +
  million-vertex processPlyBuffer + sort don't finish under virtual time). Verify
  in a REAL browser session, not headless.
- The managed harness browser renders WebGL in SOFTWARE (no GPU passthrough):
  a ~1.25M-splat scene can spike its GPU process to 400-600% CPU and wedge CDP
  for every session (all `Runtime.evaluate` calls time out). A real phone GPU
  is unaffected — this is a harness artifact, not evidence about the asset.
  Recovery: `ps --sort=-pcpu` to find the spinning chrome child, kill its ROOT
  browser process (children die with it; the daemon respawns a fresh browser on
  the next call), confirm CPU returns to baseline. Never leave a wedged harness
  browser running beside an inference server. Also: daemon IPC timeouts on
  `js()` right after opening a heavy splat tab are expected while the worker
  sorts — wait ~60-90s before declaring anything broken.
- **Polls can go stale under heavy software-WebGL load**: `js()` may keep
  returning the same pre-wedge state (e.g. "Processing… 91%") for a minute
  while the page has actually finished rendering. Don't diagnose "stuck" from
  polls alone — capture a final screenshot as ground truth. If a load is still
  in flight, re-attach to the EXISTING tab in the same session (browser_exec
  state persists across calls) and keep polling; reloading re-downloads the
  asset and restarts the sort from scratch.
- Offline fallback when live render verification is blocked: scan the PLY
  (vertex count, row bytes = 56 stripped, sampled bbox, opacity/scale/f_dc
  means and maxes — healthy ranges: opacity mean ~0.15-0.25, scale mean
  ~0.01, no NaN/degenerate rows) and lean on a previously render-verified
  version of the same pipeline. Label the verification level honestly at
  delivery ("render-verified" vs "data-verified, same pipeline as X").
- Smoke-test the whole chain on a tiny run first (e.g. `--max-frames 32
  --total-train-iters 300`) before committing to a multi-hour training: it
  validates Vulkan init, COLMAP load, init.ply seeding, and export in minutes.

## Offline true-3DGS flythrough renderer (moderngl + cupy, EGL)

`~/slam3d/render_flythrough_gl.py` renders flythroughs in the web viewer's
own splat conventions (true Gaussian compositing, not the 3×3 point-splat
fallback): cupy does EWA projection + depth sort, moderngl draws instanced
oriented quads into an EGL offscreen FBO, ffmpeg pipes rawvideo. Verified on
GB10: `moderngl.create_standalone_context(backend='egl')` gets the NVIDIA
driver (GL 3.3, MAX_TEXTURE_SIZE 32768, pixel-exact readback). Install
moderngl + PyOpenGL into the gpu-env venv, never system python.

### Viewer-matching conventions (antimatter15 main.js)
- Quad `position` spans [-2,2]², drawn TRIANGLE_FAN ×4 vertices with a
  per-instance sorted index buffer; fragment Gaussian `exp(-|p|²)·alpha`,
  discard at `|p|²>4`. Equivalent formulation: [-1,1]² quad, axes
  `R·sqrt(λ_i)·eigvec_i`, Gaussian `exp(-0.5·R²|q|²)` — same σ, cutoff R.
- Blend equivalence (proven): front-to-back `(ONE_MINUS_DST_ALPHA, ONE)` ≡
  back-to-front `(ONE, ONE_MINUS_SRC_ALPHA)` — "over" is associative, so
  sort order and blend flip together; rgb is identical either way.
- The viewer's 3×3 projection Jacobian differs from the standard 2×3 form
  by an off-diagonal sign flip only — eigenvalues (splat sizes) identical.
- `runSort` is a 16-bit counting sort on viewProj row-2 depth; depthIndex
  comes out ascending and is drawn front-to-back.

### moderngl pitfalls (verified)
- `ctx.blend_func = (...)` alone does NOTHING — also set `ctx.blend = True`;
  without GL_BLEND, splats overwrite instead of composite (black/faceted
  render, zero errors).
- Near-plane splats (z→0.05) project to ±100k px and sail through unbounded
  culling as screen-filling dark quads. Clamp axes to the viewport (the
  viewer clamps majorAxis at 1024) AND bound the cull margin by the clamped
  axis length.
- Discard fragments below ~1/255 alpha so faint quad outskirts cost no fill.

### Dark/sparse render — diagnostic ladder (in order; each step decisive)
1. **Ground truth from the real viewer FIRST.** Screenshot the deployed
   viewer, same model, same pose (URL-hash viewMatrix), before theorizing.
   The reference may share the "problem". The harness browser chokes on
   multi-million-splat loads — capture a ~500k .splat fallback instead
   (~50 s wait; `js()` timeouts right after opening the tab are expected).
2. **FORCE_BRIGHT A/B** (color=1, opacity=1): bright + wide coverage ⇒
   pipeline correct, remaining darkness is data (opacity/scale/density).
   Still dark ⇒ pipeline bug (blend enable, texture layout, instance indices).
3. **Per-splat stats**: u/v/La percentiles + cull breakdown (behind-camera /
   degenerate-λ2 / off-screen). If frame mean scales ~linearly with
   opacity·color, accumulation is non-saturating (splats don't overlap
   densely) — a data property, not a compositing bug.
4. **World-space cross-check — and prove the MODEL, not just the projection.**
   bbox + percentiles of the splat model vs the dense fused cloud (same frame
   ⇒ similar percentiles; outlier splats inflate the bbox but not the
   percentiles), then reproject BOTH datasets through one identical projection
   at the same pose and compare u/v distributions. **u/v parity is necessary,
   not sufficient**: two datasets can share u/v bins yet differ wildly in
   coverage/structure, so a broken model can still 'pass' this check. The
   decisive test is rendered output — run the SAME splat positions through an
   independent, simpler pipeline (the 3×3 point/z-buffer renderer
   `render_flythrough_gpu.py`, same trajectory/pose) and compare coverage +
   structure against the dense fused cloud through that same renderer. Splats
   sparse (~25% lit, border-hugging, empty center) while the dense cloud is
   coherent (~65–75%, recognizable scene) ⇒ the 3DGS training/export is broken,
   not the renderer — stop debugging renderer math. Localize the fault with
   MD5: byte-identical renders from the master and the stripped/web export ⇒
   the training is at fault, not the strip/subsample conversion.
5. **Physical sanity anchor**: one splat center alone reads
   opacity·color·255 (e.g. 0.17·0.5·255 ≈ 21); if 0% of pixels exceed any
   threshold while millions of splats project in-frame, suspect the pipeline
   — but confirm with step 2 before trusting the intuition.

### Why this scene family renders dim (measured, not a bug)
- Brush bakes `min_scale_factor` into exported scales (a ~0.32 px std-dev
  floor at default): few-pixel splats are expected. Measured on a greenhouse
  scene at 720p: median projected major axis ~3.4 px, ~11% of splats
  sub-pixel, opacity mean ~0.17, color mean ~0.52 → a faithful render reads
  mean ~2-4/255 with ~10% of pixels lit.
- Judge brightness against the viewer's own rendering of the same model,
  never against an assumption of what "should" look bright. **Dim-by-design
  (healthy model: full coverage, low mean) is NOT the same as a broken model
  (sparse coverage even at FORCE_BRIGHT)** — prove coverage is full via the
  independent-renderer check (step 4) before accepting "it's just dim." A
  corrupt/unconverged export (splat positions that never landed on the
  geometry) renders dark and sparse under ANY correct renderer, so if the
  reference (viewer screenshot) is bright while yours is dark, suspect the
  model data first, not your shader.
- Vision API caps images at 4096 tokens (16384 patches): downscale test
  frames to ≤1280×720 before vision_analyze — 4K frames are rejected.
