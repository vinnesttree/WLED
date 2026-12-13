# phone/ — the scan engine and its Python reference

The `/vol` page processes the walk-around video on the phone. It runs the **scan engine**: this
folder's Rust crate (`native/`) compiled to WebAssembly, which the ESP32 stores and serves, so
nothing is installed on the phone and no internet is needed (see `native/WASM.md`).

- `native/src/engine/`: the engine. Blob detection per frame, then the walk processing
  (timing, tracking, decoding, keyframes) and the solver (cameras, hypotheses, chain, filling),
  and the map in the firmware's binary format (VMAP). Each file ports the TreeLights Python
  module named in its header; OpenCV's and scipy's parts are reimplemented (Nister's five-point
  solver with OpenCV's RANSAC, recoverPose, DLT triangulation, EPnP with RANSAC, LM refinement,
  Nelder-Mead).
- `native/src/engine/live.rs`: the feedback while walking (the ring of sides covered, the LEDs
  identified), TreeLights' `walk/session.py: live_status`.
- `native/src/{ba,hyp,fill,track}.rs`: TreeLights' native kernels, used by the engine as they
  are by the Python pipeline.
- `treelights/`: TreeLights' Python package, the reference the engine is tested against (and
  the walk simulator the tests use). It is not shipped to the phone.
- `tests/`: the Python pipeline's tests, the kernels against Python (`test_native_*.py`), and
  the engine against the Python pipeline (`test_engine.py`).

Copied from TreeLights `server/` at d3f39cf (TreeLights `main`), plus, not on TreeLights `main`:

- `native/src/engine/`, `native/src/wasm.rs`, `native/build_wasm.sh`, `native/WASM.md` and the
  `wasm` cargo feature. To build without Python, `native/Cargo.toml` gained the
  `python`/`parallel`/`wasm` features and `src/{ba,fill,hyp,track,lib}.rs` were split into
  plain-Rust kernels and PyO3 wrappers.
- `treelights/wled_volumetric.py`: the VMAP encoder/decoder and `PhoneScan`, the reference for
  the engine's top level.
- `treelights/walk/blobs.py`: `detect_blobs` also accepts a 2-D (green channel) frame.
- `tests/test_engine.py`, `tests/wasm_engine.mjs`, `tests/test_wled_volumetric.py`.

## Tests

```sh
cd usermods/volumetric/phone
pip install numpy scipy opencv-python-headless av pytest maturin
(cd native && maturin develop --release)   # the native module, with the engine's test entry points
native/build_wasm.sh                       # optional: the WebAssembly build (test_engine.py runs it under Node)
pytest tests
TREELIGHTS_SERVER=<TreeLights>/server pytest tests   # also the live feedback against TreeLights' live_status
```

Without the native module the native and engine tests skip and the Python fallbacks run.

## Rebuilding the engine

```sh
python3 tools/build_engine.py   # runs native/build_wasm.sh -> assets/WLED_volumetric_engine.wasm.gz
```

Then rebuild the firmware: the page checks the engine on the device by its SHA-256, which is
baked into the page at build time (`tools/embed_assets.py`).
