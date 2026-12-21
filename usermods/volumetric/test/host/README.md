# Host tests (volumetric usermod core)

```sh
sh usermods/volumetric/test/host/run.sh
```

Needs `g++` (C++17) and a Python with TreeLights' dependencies (default `/home/user/.venv-tl/bin/python`,
override with `PYTHON=...`; the folder with the `treelights` package with `TREELIGHTS_SERVER=...`, default `usermods/volumetric/phone`).

`gen_ref.py` writes reference data from TreeLights itself into `build/ref/`:
`binary.code_table(n)` for n = 1, 600, 2048, `WalkPattern(n, level).frame_for_slot(k)` for all 36
slots and several levels, Python's `max(1, round(level*0.25))`, and a `VMAP` v1 map made by a
test-only encoder written from the spec.

`test_main.cpp` checks `vol_core.h` against it:

* code words and pattern frames equal TreeLights' bit for bit;
* the map validates, decodes to the expected values (quantisation ≤ 0.5/8192, angle ≤ 1/65536) and
  re-encodes to the same records; corrupted maps (magic, version, size, CRC, status, NaN/Inf, n > 2048)
  are rejected;
* synthetic spiral cone geometry;
* loop planning (whole periods, cache budget, 15 fps fallback, tail length);
* loop rendering with a stateful test effect: T strictly increasing from 0 with consistent dt, stored
  frames identical to the raw render outside the crossfade tail, tail = exact blend, played loop
  continuous at the wrap (also with interpolation), black mask;
* cache key/header round trip;
* ABL level cap against a simulation of WLED's current estimation and limiter arithmetic;
* if `fx/` exists: every registered effect is rendered through the loop renderer (smoke test with
  timings).

`standin/vol_fx_standin.h` is only used when `fx/vol_fx.h` is absent.
