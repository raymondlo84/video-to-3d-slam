---
name: icloud-album-fetch
description: "Use when given an iCloud shared album link; fetch originals."
category: media
version: "1.0.0"
metadata:
  hermes:
    tags: [icloud, media, download, shared-album]
    related_skills: [video-to-3d]
---

## When to Use

Use when the user shares an iCloud shared album link (photos.icloud.com/shared/album/...) containing video or photos to process — especially before a video-to-3D/SfM task that needs full resolution.

# Fetch originals from an iCloud shared album

iCloud shared album links (photos.icloud.com/shared/album/<KEY>) need no login, but the browser "Download Zip" button delivers a **reduced-res H.264 transcode** (e.g. 720p ~3 Mbps) — not the original. For reconstruction/analysis always fetch the ORIGINAL (e.g. 4K HEVC MOV).

## Workflow (verified Dec 2026)

1. Open the album with browser_exec (`new_tab`). Note item count/duration in the header.
2. **"Item Is Being Uploaded" banner** → the item is not fully uploaded and zips will be reduced-res. Poll the page every ~60 s until the banner disappears (user's phone stays on Wi-Fi). Don't proceed with reduced-res for quality-sensitive work — the user prefers waiting.
3. Click "Download Album" → dialog → "Download Zip". This fires two fetches: `records/query` (GET) and `records/zip/prepare` (POST).
4. The daemon's download folder often does NOT capture the zip. Instead capture the prepare request: hook `window.fetch` and inspect the `Request` object (`input instanceof Request` → `input.method`, `input.headers`, `await input.clone().text()`), then click Download Zip again. The URL carries `sharing_url_key` + `publicAccessAuthToken`.
5. Replay the prepare POST in-page (same URL, same body, `credentials:'include'`, `content-type: text/plain;charset=UTF-8`). Body shape:
   `{"excludeRecords":[],"archiveName":"...","zoneID":{"zoneName":"SharedCollection-<UUID>","ownerRecordName":"_<hash>","zoneType":"REGULAR_CUSTOM_ZONE"},"pluginFields":{"originalsOnly":{"value":0,"type":"INT64"},"codecs":{"value":["H.264"],"type":"STRING_LIST"},"itemTypes":{"value":["public.jpeg","public.png","com.compuserve.gif","com.apple.quicktime-movie","public.mpeg-4"],"type":"STRING_LIST"}},"shareName":"cloudkit.zoneshare"}`
6. **Set `originalsOnly.value = 1`** (rename archiveName too) → response `{"downloadURL": "https://cvws-h2.icloud-content.com/..."}` — a signed URL; `curl -sL -o originals.zip "$URL"` (no cookies needed). The signed URL expires quickly (`e=` ms timestamp) — download promptly.
7. Zip contains the originals (IMG_xxxx.MOV). Verify with ffprobe (resolution/codec) before use.

## Pitfalls

- `zip/prepare` answers 404 to GET and 400 to a wrong-bodied POST — it must be a POST with the exact JSON shape above.
- Size sanity check: a ~57 MB zip for a 2-min 4K clip means you got the transcode; ~666 MB means originals.
- Don't trust `data.find(b'ilst')`-style shortcuts when parsing the downloaded media's metadata — walk the atom tree (see video-to-3d skill: decoy-ilst pitfall).