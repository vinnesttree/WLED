# phone/ — the TreeLights code the phone runs

This folder is a copy of TreeLights' `server/` subset that the `/vol` page runs on the phone in
Pyodide: the `treelights` Python package, the Rust kernels (`native/`) and their tests. It lives
here so the usermod builds and tests without a TreeLights checkout.

Copied from TreeLights `server/` at d3f39cf (TreeLights `main`) plus the changes made for this
usermod, which are not on TreeLights `main`:

- `native/src/wasm.rs`, `native/build_wasm.sh`, `native/WASM.md` and the `wasm` cargo feature:
  the kernels built for `wasm32-unknown-unknown` with a C ABI and no imports. To make that
  possible `native/Cargo.toml` gained the `python`/`parallel`/`wasm` features and
  `src/{ba,fill,hyp,track,lib}.rs` were split into plain-Rust kernels and PyO3 wrappers.
- `treelights/pyodide/treelights_native.py`: the shim that presents the wasm kernels to Python
  as the `treelights_native` module.
- `treelights/wled_volumetric.py`: the VMAP map encoder/decoder and `PhoneScan`, the walk
  processing the page runs.
- `treelights/walk/blobs.py`: `detect_blobs` also accepts a 2-D (green channel) frame.
- `tests/test_native_wasm.py`, `tests/test_wled_volumetric.py`.

`server/...` in comments inside `treelights/` refers to this folder (`phone/...`). Those files
were left as copied because they go into `assets/py_bundle.zip`, whose hash the page pins.

## Tests

```sh
cd usermods/volumetric/phone
pip install -r <TreeLights>/server/requirements.lock   # or numpy scipy opencv-python-headless pytest
(cd native && maturin develop --release)               # optional: the native kernels
pytest tests
```

Without the native module the native tests skip and the Python fallbacks run.
`test_native_wasm.py` also needs Node and a Pyodide distribution (see its docstring).

## Rebuilding the page's assets

```sh
phone/native/build_wasm.sh                   # -> phone/native/wasm/treelights_native.wasm
python tools/build_assets.py                 # -> assets/py_bundle.zip, treelights_native.wasm, manifest.json
```

Commit `assets/` first; the firmware pins the page's asset URLs to that commit when it is built
(see ../readme.md).
