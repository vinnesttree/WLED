# Host tests for the volumetric effects (`usermods/volumetric/fx`)

One command builds and runs everything:

```sh
cd usermods/volumetric/test/fx && make
```

Variables: `PY` (Python with the TreeLights dependencies, default `/home/user/.venv-tl/bin/python`),
`TREELIGHTS` (folder with the `treelights` package, default `usermods/volumetric/phone`), `CXX`, `OUT` (default `build/`).
`make clean` removes `build/`.

What it does:

1. `make_ref.py` (Python, TreeLights) builds a 600-LED map with the TreeLights simulator
   (`treelights.sim.tree.make_tree`, 0.8 cm position noise, all status kinds, about 4 % LEDs
   without a position, a surface profile) and a 2048-LED map for timing. For every ported effect
   it runs the original TreeLights effect with its default sliders and two other slider sets
   (different speed, intensity, c1, c2 and the "Depth fade" c3 of surface effects) for 10 s of
   effect frames (frame step 3/128 s), and writes `build/ref.bin`: the geometry (normalised
   x, y, z, surface radius, u, status, rmax, centre height), the effect's TreeLights default
   palette as a 256-entry uint8 LUT (the Python side is patched to sample this same LUT), the
   T/dt sequence and every 8th frame. Random effects get a test RNG with the same generator as the
   C++ code (`volfx::detail::Rng`: scalar draws `next()`, an array draw of size k one key and
   element j `at(key, j)`), so they are compared frame by frame too.
2. `fx_test` (C++17, `-Wdouble-promotion -fno-exceptions -fno-rtti`) renders the same sequences
   with the port and checks
   - every value against the reference: an effect passes if at most 0.1 % of values differ by
     more than 2/255 (random effects: or, failing that, mean brightness and lit-LED count within
     a band of the Python run);
   - the same effect on a sub-segment (first 100, 300 LEDs) equals the slice of the full render;
   - determinism (two instances with the same seed render identical frames);
   - `period()`: the frame at T + period equals the frame at T;
   - the metadata table (≤ 26 entries, names start with "3D "), `rate()`;
   - maps with no placed LED / a single LED: no NaN, values in 0..1;
   and prints the host render time per LED per frame on the 2048-LED map.

The frame step 3/128 s is deliberate: with k/25 s the Python clock's rounding noise decides
`ceil(dt / 0.01)` in Bouncing Balls, and with 1/32 s its spawn accumulator lands exactly on 1.0,
where float vs double decides the frame.
