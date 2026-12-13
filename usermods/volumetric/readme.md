# Volumetric (3D scanning + 3D effects)

Scan the 3D position of every LED on a tree (or any free-form LED object) by walking around it once
with a phone, then run 3D effects ("3D …" in the effect list) that use those positions.
Port of [TreeLights](https://github.com/vinnesttree/treelights)' walk-around scan and effects; no
server is needed:

* the **phone** does all camera processing in its browser, with the scan engine (TreeLights' walk
  processing and solver, ported to Rust and compiled to WebAssembly), which the ESP32 stores and
  serves: nothing is installed on the phone and no internet is needed;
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

## Scanning with the phone

1. In WLED's UI, open **Info** and press **3D scan → Open** (or go to `http://<wled-ip>/vol`; the
   usermod's settings page has the same button). Chrome on Android or Safari 16.4+; plain HTTP is
   fine.
   The first time, the page asks for the scan engine: press **Install engine** and choose
   `WLED_volumetric_engine.wasm.gz` (in `assets/`, next to the firmware). WLED keeps it on LittleFS
   (~230 KB); after that the page loads it from WLED. A firmware update whose engine differs asks
   for the new file the same way.
2. **Start pattern**: every LED blinks its own index (green, 0.2 s slots, 7.2 s cycle). While the
   pattern runs, the usermod switches the strip on at full brightness, disables gamma correction and
   white-balance correction (the pattern must be linear) and lowers the frame rate so a frame is sent
   right at every slot change. Everything is restored when the pattern stops; it stops by itself after
   10 minutes. It is refused while a realtime source (E1.31, DDP, …) is active.
3. **Record walk**: the phone's camera app opens; walk once around the tree (about 60 s).
4. The page plays the video back and finds the lights in every frame (in up to four Web Workers,
   each with its own engine), then solves the 3D positions and shows the result. **Save to WLED**
   stores the map (`/vol.map` on LittleFS).
5. Pick a "3D …" effect in WLED's normal UI.

The pattern level (default 48) is capped so that the all-on sync frame stays inside the configured
current limit (ABL); otherwise the limiter would dim the sync frames differently from the code frames.
The cap is reported as `level_max` by `GET /vol/state`.

## 3D effects: pre-rendered loops

The 3D effects are too heavy to compute live on an ESP32, so the usermod renders a loop of each one
when it is selected (or ~0.6 s after a slider, colour, palette, segment or map change) and plays it
back, interpolating between frames at WLED's frame rate:

* loop length 20 s (or a whole number of the effect's natural period), 25 frames/s (configurable),
  shortened to fit the cache (minimum 4 s; the frame rate drops to 15 if that gives a longer loop);
* the last 1.5 s are crossfaded into the start, so the loop has no visible seam;
* rendering runs in ~10 ms slices per frame, so WLED stays responsive. A dim progress bar shows while
  the first loop renders; a changed effect keeps showing the previous loop until the new one is ready;
* cache: PSRAM if available (and enabled), otherwise one file per segment, `/vc<segment>.bin`, on
  LittleFS. The file header holds the full cache key (effect, sliders, checkboxes, palette + its
  contents, colours, map id, segment layout, frame rate), so re-selecting the same effect with the
  same settings plays the stored loop at once, also after a reboot. The random palette is keyed by its
  id only (the loop keeps the palette it was rendered with).

Without a map the effects run on a synthetic cone (LEDs wound bottom to top in 12 turns) so they show
something; with a map, LEDs without a position stay black.

## Settings (Config → Usermods → Volumetric)

| key | default | |
|---|---|---|
| `level` | 48 | default pattern level (6–255) |
| `cache_fps` | 25 | frames per second of the pre-rendered loops (15–50) |
| `max_cache_kb` | 768 | cache size per segment (KB), PSRAM or LittleFS |
| `use_psram` | true | cache in PSRAM when the board has it |
| `slice_ms` | 10 | render time per WLED frame (ms) |

The Info page shows the map status ("3D map").

## HTTP API

| Method, path | |
|---|---|
| `GET /vol` | phone page |
| `GET /vol/state` | `{"n", "scan": {"on", "level", "level_max", "t_ms"}, "map": {"present", "n", "id", "measured", "placed", "span_cm"}, "engine": {"present", "bytes"}, "fx", "fw": "vol-2"}` |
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

## Tests

`test/host/run.sh` runs the host tests of the portable core (`vol_core.h`: pattern, map format,
loop maths, cache header, ABL cap) against reference data produced by TreeLights itself; see
`test/host/README.md`.

`phone/tests` (pytest) compares the scan engine with the TreeLights Python pipeline on simulated
walks and runs its WebAssembly build under Node; see `phone/README.md`.

`tools/test_e2e_browser.py` runs the phone page in Chromium (Playwright) against a mock WLED with
every request outside the mock blocked: it installs the engine through the page's button, scans a
simulated walk video and checks the saved map against the simulator's truth.
