# Volumetric (3D scanning + 3D effects)

Scan the 3D position of every LED on a tree (or any free-form LED object) by walking around it once
with a phone, then run 3D effects ("3D …" in the effect list) that use those positions.
Port of [TreeLights](https://github.com/vinnesttree/treelights)' walk-around scan and effects; no
server is needed:

* the **phone** does all camera processing in the browser (TreeLights' Python pipeline in Pyodide,
  its Rust kernels as WebAssembly);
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

1. Open `http://<wled-ip>/vol` on the phone (Chrome on Android; plain HTTP is fine).
2. **Start pattern**: every LED blinks its own index (green, 0.2 s slots, 7.2 s cycle). While the
   pattern runs, the usermod switches the strip on at full brightness, disables gamma correction and
   white-balance correction (the pattern must be linear) and lowers the frame rate so a frame is sent
   right at every slot change. Everything is restored when the pattern stops; it stops by itself after
   10 minutes. It is refused while a realtime source (E1.31, DDP, …) is active.
3. **Record walk**: the phone's camera app opens; walk once around the tree (about 60 s).
4. The page decodes the video, solves the 3D positions and shows the result. **Save to WLED** stores
   the map (`/vol.map` on LittleFS).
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
| `GET /vol/state` | `{"n", "scan": {"on", "level", "level_max", "t_ms"}, "map": {"present", "n", "id", "measured", "placed", "span_cm"}, "fx", "fw": "vol-1"}` |
| `POST /vol/scan` | `{"on": true, "level": 48}` / `{"on": false}` → state (409 during realtime) |
| `POST /vol/map` | binary `VMAP` v1 map (`application/octet-stream`) → state; 400 if invalid |
| `GET /vol/map`, `DELETE /vol/map` | the stored map |
| `GET /vol/py.zip`, `GET /vol/kernels.wasm` | optional local copies of the Python bundle / kernels (LittleFS `/vol_py.zip`, `/vol_kernels.wasm`), else 404 |

Writing or deleting the map needs the settings PIN if one is set. Map format: see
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
* **Flash wear**: without PSRAM every (re-)render writes the loop (up to `max_cache_kb`) to LittleFS.
  Renders are debounced, and identical settings are never rendered twice, but sweeping sliders on a
  3D effect for a long time wears the flash. Boards with PSRAM do not write the cache to flash.

## Phone-side code (`phone/`)

`phone/` holds everything the phone runs, so this usermod builds and tests without a TreeLights
checkout: the parts of the TreeLights Python package that the walk processing, the solver, the
effects' geometry and the simulator need, the map encoder (`treelights/wled_volumetric.py`), the
Pyodide module over the WebAssembly kernels (`treelights/pyodide/treelights_native.py`) and the Rust
kernels (`native/`). See `phone/README.md` for where it came from.

After changing it, rebuild the assets, commit them, push, and rebuild the firmware (the page loads
them from jsDelivr pinned to the commit of `assets/`):

    phone/native/build_wasm.sh                      # needs rustup target wasm32-unknown-unknown
    python3 tools/build_assets.py                   # -> assets/py_bundle.zip, treelights_native.wasm, manifest.json

## Tests

`test/host/run.sh` runs the host tests of the portable core (`vol_core.h`: pattern, map format,
loop maths, cache header, ABL cap) against reference data produced by TreeLights itself; see
`test/host/README.md`.
