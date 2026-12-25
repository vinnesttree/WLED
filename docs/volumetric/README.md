# Volumetric (3D scanning + 3D effects)

Full documentation of the `volumetric` usermod. For a short overview see
[usermods/volumetric/readme.md](../../usermods/volumetric/readme.md). Paths below are relative to
`usermods/volumetric/` unless they start with `wled00/` or `docs/`.

Scan the 3D position of every LED on a tree (or any free-form LED object) by walking around it once
with a phone, then run 3D effects ("3D …" in the effect list) that use those positions.
Port of [TreeLights](https://github.com/vinnesttree/treelights)' walk-around scan and effects; no
server is needed:

* the **phone** does all camera processing in its browser, with the scan engine (TreeLights' walk
  processing and solver, ported to Rust and compiled to WebAssembly), which the ESP32 stores and
  serves: nothing is installed on the phone, and once WLED has the engine no internet is needed;
* the **ESP32** shows the scan pattern, stores the 3D map and **pre-renders** each 3D effect as a
  seamless loop, which it then plays back.

ESP32 only (classic, S2, S3, C3, …). The build stops with an error on ESP8266.

## Enable

In `platformio_override.ini` (see `platformio_override.sample.ini` in this folder):

```ini
[env:esp32dev_volumetric]
extends = env:esp32dev
custom_usermods = audioreactive_v1 volumetric
```

The phone page is generated from `web/` into `vol_assets.h` by `tools/embed_assets.py` at build time
(PlatformIO runs it through `library.json`; it can also be run by hand with
`python3 usermods/volumetric/tools/embed_assets.py`). Without it the firmware still builds and `/vol`
shows a minimal fallback page.

The page's engine download is pinned to the last commit of `assets/WLED_volumetric_engine.wasm.gz`
(`https://cdn.jsdelivr.net/gh/vinnesttree/WLED-Volumetric@<commit>/usermods/volumetric/assets/…`, and the same
commit on `raw.githubusercontent.com`), so **commit and push the engine before building the
firmware**. If the file differs from its last commit (or isn't in git), the script warns and the page
offers only the file.

## Scanning with the phone

1. In WLED's UI, open **Config → Usermods** and press **Open 3D scan** under *Volumetric* (or go to
   `http://<wled-ip>/vol`). Chrome on Android or Safari 16.4+.
2. **Install the engine** (first time only): the page asks for the scan engine; press **Download the
   engine**. The phone needs internet for this, once (mobile data, or a Wi-Fi with internet, while it
   still reaches WLED): the page downloads this firmware's engine from jsDelivr (or GitHub if that
   fails), checks its SHA-256 and sends it to WLED. Offline, **choose the file**
   `WLED_volumetric_engine.wasm.gz` (in `assets/`, next to the firmware) instead. WLED keeps it on
   LittleFS (~235 KB) and the page loads it from WLED from then on. A firmware update whose engine
   differs asks for the new one the same way.
3. **Open the secure scan page**: the live scan needs the phone's camera and motion sensors, which
   browsers allow only on HTTPS pages. The button asks WLED to start its HTTPS server and opens
   `https://<wled-ip>/vol`. WLED signs its certificate itself, so the browser warns once: choose
   **Advanced → Proceed** (see [HTTPS](#https)).
4. **Start walking**, then walk slowly once around the tree, about a minute, keeping the whole tree in
   the picture, as in TreeLights. The LEDs blink the scan pattern (every LED its own index, green,
   0.2 s slots, 7.2 s cycle). While you walk:
   * the **ring** shows the 12 sides of the tree: a side turns yellow when you've passed it and
     green once 15 LEDs were identified while the camera faced it; the white dot is where you are
     (from the phone's orientation sensor); the number in the middle counts the LEDs identified;
   * the status line shows whether the pattern is locked, the LEDs identified and the sides covered,
     and "Full circle done" when you've gone round and the sides are covered;
   * warnings: turning too fast, LEDs at the edge of the picture, hardly any LEDs in view, pattern
     not found;
   * during the first two pattern cycles the page adjusts the pattern's brightness once or twice if
     most LEDs saturate or they are very faint (WLED applies it from the next cycle).

   The live feedback runs the engine in a Web Worker on ~8 frames/s (TreeLights' `live_status`:
   the last 30 s decoded every 2.5 s). The phone records the camera at full rate meanwhile, and
   the direction of gravity from the orientation sensor (for the map's up direction, see
   [Which way is up](#which-way-is-up)).
5. **Stop** when you're back at the start. The page then processes the recording (blobs in up to four
   Web Workers, then the walk and the solver) and shows the result. **Save to WLED** stores the map
   (`/vol.map` on LittleFS).
6. Pick a "3D …" effect in WLED's normal UI.

### Which way is up

The map's up direction is a vote between estimates, as in TreeLights (`reconstruction/orient.py`),
each with a weight (TreeLights' weights, except `camera_up`):

| estimate | weight | from |
| --- | --- | --- |
| `turning_axis` | 3 | the mean axis of the rotations between the solved camera views (more than 15° apart): walking round the tree turns the phone about the vertical |
| `camera_up` | 3 | the mean of the cameras' picture "up" (people hold phones upright; TreeLights weights it 1) |
| `gravity` | 2 | the phone's orientation sensor: world up in each keyframe's camera, turned into the map by that camera's solved rotation, averaged (live walk only) |
| `camera_plane` | 1 | the normal of the plane the camera positions lie in, when they spread out in a plane (a walk at a steady height) |
| `point_cloud` | 0.5 | the LEDs' longest axis (a tree is taller than wide) |

Each estimate gathers the estimates within 15° of it; the group with the largest total weight wins
and the map's up is their weighted mean. The map's `quality.up_axis` lists the estimates used,
each one's angle from the result and those that disagree (then the warning "Up-direction
estimates disagree"). A recorded video has no sensor readings, so there `gravity` is missing.
If the up direction is still off, turn the map upright in the **Saved map** card (below).

**Saved map** (card at the bottom of the page): **View saved map** shows the map WLED stores (`GET /vol/map`,
decoded in the page) in the 3D viewer, with its counts by status and height. **Upload map.json** takes a
TreeLights `map.json` (it must have as many LEDs as this WLED), previews it and **Save to WLED** stores it
(the page encodes it to `VMAP` exactly as the engine does; `tools/test_vmap_js.cjs` checks it byte for byte
against `wled_volumetric.encode_map`). A map that stands on its head or leans can be straightened there
(**Flip upside down**, **Tilt** 5° about the screen's axes, about the LEDs' centroid) and saved again; a fresh
scan gets there with **Turn it upright…**. A saved map has no `map.json` on WLED, so turning it starts from the
stored, quantised positions, with the surface profile taken from each LED's stored surface radius.

**Or use a recorded video** (also on the plain-HTTP page, no camera access needed): start the
pattern, record the walk with the camera app (1080p, 30 fps), stop the pattern and choose the video.

While the pattern runs, the usermod switches the strip on at full brightness, disables gamma
correction and white-balance correction (the pattern must be linear) and lowers the frame rate so a
frame is sent right at every slot change. Everything is restored when the pattern stops; it stops by
itself after 10 minutes. It is refused while a realtime source (E1.31, DDP, …) is active.

The pattern level (default 48) is capped so that the all-on sync frame stays inside the configured
current limit (ABL); otherwise the limiter would dim the sync frames differently from the code frames.
The cap is reported as `level_max` by `GET /vol/state`.

## 3D effects: pre-rendered loops

The 3D effects are too heavy to compute live on an ESP32, so the usermod renders a loop of each one
when it is selected (or ~0.6 s after a slider, colour, palette, segment or map change) and plays it
back, interpolating between frames at WLED's frame rate:

* effects with a natural period (Candy Stripes, Vortex, Polka Dots, Garland, Map Status, Sweep Test)
  store exactly **one cycle** at 50 frames/s when it fits (else the configured rate, else 15): the end
  runs into the start, so there is no crossfade. A cycle is short, and frames this close together keep
  hard colour edges (e.g. the C9 palette) from blending into each other while WLED interpolates between
  stored frames during playback. On a board without PSRAM the cycle is kept in **internal RAM** when it
  fits there at the best frame rate it could get (with 64 KB left free for WLED; given back while the
  scan pattern runs), otherwise on LittleFS;
* other effects, or a cycle too long for the cache: loop length 20 s (or a whole number of periods),
  shortened to fit the cache (minimum 4 s; the frame rate drops to 15 if that gives a longer loop),
  and the last 1.5 s are crossfaded into the start, so the loop has no visible seam;
* rendering runs in ~10 ms slices per frame, so WLED stays responsive. A dim progress bar shows while
  the first loop renders; a changed effect keeps showing the previous loop until the new one is ready,
  unless LittleFS has no room for the new loop at full length beside it: then the old loop file is
  dropped first (also when nothing plays it any more, after a reboot or a map change), and if there is
  still no room, the loop files of segments that aren't playing;
* if a loop can't be made (no memory, or no room even for 4 s), the segment stays black with its first
  LED dim red, and `/vol/state` says why (`render.segments[].why`); it is tried again every 10 s;
* cache: PSRAM if available (and enabled), otherwise one file per segment, `/vc<segment>.bin`, on
  LittleFS. The file header holds the full cache key (effect, sliders, checkboxes, palette + its
  contents, colours, map id, segment layout, frame rate), so re-selecting the same effect with the
  same settings plays the stored loop at once, also after a reboot. The random palette is keyed by its
  id only (the loop keeps the palette it was rendered with).

**Peek**: with a map, WLED's Peek button shows the tree in 3D (the map's LEDs, slowly turning; drag
to turn it) while a 3D effect is selected, and the strip as usual otherwise. The usermod reports
`"vol": {"peek": "/vol/peek", "fx": [ids of the 3D effects]}` in `/json/info` for this.

Without a map the effects run on a synthetic cone (LEDs wound bottom to top in 12 turns) so they show
something; with a map, LEDs without a position stay black.

## HTTPS

The camera and the motion sensors need a secure page. The usermod starts an HTTPS server on port 443
when the page asks (`POST /vol/https`), and stops it after 30 minutes without a connection. It is a
TLS terminator (`tls/vol_tls.cpp`): it decrypts each connection and passes it to WLED's own web
server on the loopback interface, so every WLED route works over HTTPS, the scan page and its API
included.

* TLS 1.2, ECDHE-ECDSA with AES-128-GCM on P-256 (Chrome, Safari and Firefox all offer it), with
  [BearSSL](https://bearssl.org) (MIT; the subset in `tls/bearssl/`, see `tls/README.md`).
* The key and a self-signed certificate (for the device's name, its `.local` name and its IP
  address) are made on the device the first time, and kept on LittleFS (`/vol_tls.key`,
  `/vol_tls.crt`). Browsers warn about a self-signed certificate; after you proceed once, the phone
  remembers it for that address. Delete the two files to make a new one.
* Up to two connections at a time (more wait); each needs ~22 KB of heap while it is open. Nothing
  is allocated while HTTPS is off.
* Firmware cost: ~45 KB of flash.

## Settings (Config → Usermods → Volumetric)

| key | default | |
|---|---|---|
| `enabled` | true | show the 3D effects in WLED's effect list; a change needs a reboot (tick **Reboot after save?**) |
| `level` | 48 | default pattern level (6–255) |
| `cache_fps` | 25 | frames per second of the pre-rendered loops (15–50) |
| `max_cache_kb` | 768 | cache size per segment (KB), PSRAM or LittleFS |
| `use_psram` | true | cache in PSRAM when the board has it |
| `slice_ms` | 10 | render time per WLED frame (ms) |

With `enabled` off, the 3D effects are not registered at all, so WLED treats their ids as unused: a
preset that uses one gets another effect or Solid until `enabled` is on again. The scan page and the
saved map keep working.

## HTTP API

| Method, path | |
|---|---|
| `GET /vol` | phone page |
| `GET /vol/peek` | 3D Peek: the map's LEDs in 3D, coloured live from WLED's liveview WebSocket |
| `GET /vol/state` | `{"n", "scan": {"on", "level", "level_max", "t_ms"}, "map": {"present", "n", "id", "measured", "placed", "span_cm"}, "engine": {"present", "bytes"}, "https": {"on", "port", "error"}, "fx", "fw": "vol-4", "render": {"fs_free", "fs_total", "heap_free", "heap_block", "segments": [{"seg", "state" (rendering, ready, failed, waiting), "progress" (%), "loop_s", "fps", "cycle" (one whole cycle), "store" (ram, psram, file), "why" (why a render couldn't start)}]}}` |
| `POST /vol/https` | `{"on": true}` / `{"on": false}`: start or stop the HTTPS server (port 443) → state |
| `POST /vol/scan` | `{"on": true, "level": 48}` / `{"on": false}` → state (409 during realtime) |
| `POST /vol/map` | binary `VMAP` v1 map (`application/octet-stream`) → state; 400 if invalid |
| `GET /vol/map`, `DELETE /vol/map` | the stored map |
| `GET /vol/engine.wasm` | the scan engine (LittleFS `/vol_engine.wgz`, sent with `Content-Encoding: gzip`), 404 until installed |
| `POST /vol/engine` | install the engine: the gzipped file as the body (≤ 1 MB) → state; 400 if not gzip, 507 if LittleFS is full (the usermod then drops its cached loops, so a retry fits) |

Writing or deleting the map and installing the engine need the settings PIN if one is set. Map format: see
`phone/treelights/wled_volumetric.py` — a 32-byte header (`VMAP`, version, LED count, tree
height, radius, centre, CRC-32 id, placed count) and 12 bytes per LED (x, y, z, surface radius,
angle, status).

## Limits

* at most **2048 LEDs** (the scan code has 11 data bits); LED index = physical LED index over all
  outputs. A ledmap is honoured: the pattern is painted on the physical LEDs.
* 3D effects work on **1D segments** (a 2D segment shows black). Segment pixel *i* uses the map
  record of the physical LED it is shown on (reverse, offset, grouping and ledmap are taken into
  account; with mirroring, the first half is used).
* RAM: rendering needs about `segment length × 40` bytes of heap (plus the effect's own buffers),
  playback from LittleFS about `length × 6` bytes. 2048-LED segments on boards without PSRAM are tight.
* Settings saved while the pattern runs keep your own frame rate, gamma and white balance (the usermod
  puts them back into the saved config); the pattern itself runs with gamma off at 1 fps between slot changes.
* **LittleFS** (1 MB on 4 MB boards) holds the engine (~230 KB), the map and, without PSRAM, the
  cached loops; the loops are sized to the space that is left.
* **Flash wear**: without PSRAM every (re-)render writes the loop (up to `max_cache_kb`) to LittleFS.
  Renders are debounced, and identical settings are never rendered twice, but sweeping sliders on a
  3D effect for a long time wears the flash. Boards with PSRAM do not write the cache to flash.

## The scan engine (`phone/`)

`phone/native/` is the scan engine (Rust, `src/engine/`) on TreeLights' native kernels, and
`phone/treelights/` the TreeLights Python package it ports, kept as the reference its tests compare
against; see `phone/README.md` and `phone/native/WASM.md`. After changing the engine, rebuild it
and then the firmware (the page checks the installed engine by its SHA-256):

    python3 tools/build_engine.py      # needs rustup target wasm32-unknown-unknown
                                       # -> assets/WLED_volumetric_engine.wasm.gz

## Releases

The GitHub workflow **Volumetric Release** (`.github/workflows/volumetric-release.yml`) builds WLED's
ESP32 release targets with this usermod added and publishes them as a pre-release, with the scan engine
and `SHA256SUMS.txt`. Update the release text in `docs/volumetric/release-notes.md` on `main`, then run
the workflow from the repository's **Actions** tab with a new tag and a title.

## Tests

`test/host/run.sh` runs the host tests of the portable core (`vol_core.h`: pattern, map format,
loop maths, cache header, ABL cap) against reference data produced by TreeLights itself; see
`test/host/README.md`.

`phone/tests` (pytest) compares the scan engine with the TreeLights Python pipeline on simulated
walks and runs its WebAssembly build under Node; see `phone/README.md`.

`tools/test_live_browser.cjs` (Node, Playwright's Chromium; media from `tools/sim_walk.py`, which
runs TreeLights' walk simulator) tests the phone page against a mock WLED, with every request
outside the test blocked:

    python3 tools/sim_walk.py /tmp/walk                    # walk.mjpeg/webm, orientation, truth
    node tools/test_live_browser.cjs /tmp/walk             # the live walk
    node tools/test_live_browser.cjs /tmp/walk --video     # engine install + a recorded video
    node tools/test_engine_download.cjs                    # "Download the engine" (served by the test)

The live test opens the plain-HTTP page, takes the secure page through the real TLS terminator
(built for the PC with `tls/build_host.sh`), walks with Chromium's fake camera playing the simulated
walk and a stand-in orientation sensor replaying the simulator's, checks the ring (pattern locked,
LEDs identified, sides covered), stops, and scores the saved map against the true LED positions.
