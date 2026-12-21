# The scan engine as WebAssembly

The phone page (`usermods/volumetric/web/index.html`) runs the whole scan in this crate,
compiled for `wasm32-unknown-unknown`: blob detection on every video frame, then the walk
processing and the solver (`src/engine/`, ports of the Python modules named in each file's
header, on top of the native kernels `ba`, `hyp`, `fill`, `track`). No Pyodide, numpy, scipy
or OpenCV: the page needs only this module, which the ESP32 stores and serves, so scanning works
without internet.

## Build

```sh
rustup target add wasm32-unknown-unknown   # once
phone/native/build_wasm.sh                # -> phone/native/wasm/engine.wasm (~600 KB, ~230 KB gzipped)
python3 tools/build_engine.py --no-build  # -> assets/WLED_volumetric_engine.wasm.gz (what WLED stores)
```

That is `cargo build --release --target wasm32-unknown-unknown --no-default-features --features
wasm` with SIMD128 enabled, optimised for size (`opt-level=s`, fat LTO, one codegen unit,
symbols stripped, panic = abort). The per-pixel loops of the blob detector use SIMD128
explicitly, so they stay fast at that optimisation level (~95 ms for a 1080p frame in Node on
a desktop core). SIMD128 needs Chrome 91+ or Safari 16.4+.

Cargo features:

| feature | default | what |
|---|---|---|
| `python` | yes | the PyO3 module `treelights_native` (maturin), with the engine's test entry points (`engine_*`) |
| `parallel` | yes | rayon for the per-LED hypotheses; without it the same loop runs sequentially, with identical results |
| `wasm` | no | the engine's C ABI below (`src/wasm.rs`) |

## Interface

One scan per instance; the page runs one instance per Web Worker. The module imports one
function and exports its memory:

```js
const { instance } = await WebAssembly.instantiate(bytes, {
  env: { vs_progress(stage, frac, ptr, len) { /* stage 0 decode, 1 solve; detail: UTF-8 at ptr */ } },
});
```

| export | |
|---|---|
| `memory` | the linear memory (re-create views after any call: it may grow) |
| `vs_alloc(size) -> ptr` / `vs_free(ptr, size)` | memory for inputs (8-byte aligned) |
| `vs_start(n) -> 0 / -1` | start a scan of `n` LEDs (1..2048) |
| `vs_frame(t, ptr, w, h) -> k / -1` | find the blobs of a frame (green channel, `w*h` bytes at `ptr`) and keep them; `t` in seconds |
| `vs_blobs(ptr, w, h) -> k` | find a frame's blobs without keeping them: `k` rows of 6 f32 (x, y, flux, peak, sharpness, saturated) at output 0 |
| `vs_add_blobs(t, ptr, k, w, h) -> k / -1` | keep `k` rows from `vs_blobs` (of another instance) |
| `vs_up(t, x, y, z) -> 0 / -1` | a gravity reading from the phone's orientation sensor: world up in the camera's picture coordinates (x right, y down, z forward) at `t` on the frames' clock. Each keyframe's up is the mean of the readings within 0.15 s (else the nearest within 0.5 s); with any, the solver adds TreeLights' `gravity` up candidate |
| `vs_process(height_cm) -> 0 / -1` | build the map (`height_cm <= 0`: unknown); reports progress through `vs_progress` |
| `vs_out_ptr(i)` / `vs_out_len(i)` | outputs: 0 the map JSON (or `vs_blobs`' rows), 1 the summary JSON, 2 the VMAP bytes for WLED, 3 the error message after -1 |
| `vs_frames() -> n` | frames kept so far |
| `vs_live_start(n, w, h) -> 0` | start the live feedback of a walk (live frames of `w`x`h`) |
| `vs_live_frame(t, ptr, w, h, heading) -> k / -1` | a live frame: its blobs go into the live feedback with the camera's heading (degrees, NaN: unknown); `t` in seconds from the walk's start |
| `vs_live_status(elapsed) -> 0 / -1` | the live status JSON at output 1 (TreeLights' `walk_status`: `locked`, `identified`, `sectors` (12), `covered`, `warnings`, `blobs_per_frame`, `saturated_frac`, `median_peak`, `edge_frac`, `heading_deg`, plus `timing` and `window` for diagnosis) |

During a live walk a separate worker runs `vs_live_start`/`vs_live_frame`/`vs_live_status`
(`src/engine/live.rs`, TreeLights' `walk/session.py: live_status`). The page spreads the
recording's frames over its workers with `vs_blobs`, hands every frame's rows to the
first worker with `vs_add_blobs`, and calls `vs_process` there. Error messages are the ones the
Python pipeline gives (for example "No LEDs were identified in the walk. …").

A panic (a bug, not bad input) traps: the call throws a JavaScript RuntimeError.

## Tests

`phone/tests/test_engine.py` compares the engine with the Python pipeline on a simulated walk
(blobs, the walk stage's observations, the map's accuracy, the VMAP bytes against
`encode_map`), and runs this WebAssembly build under Node (`tests/wasm_engine.mjs`) against the
native build, and checks the live feedback against TreeLights' own `live_status` (status by status,
with a TreeLights checkout: `TREELIGHTS_SERVER`).
