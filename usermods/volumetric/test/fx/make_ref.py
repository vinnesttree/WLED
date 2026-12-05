"""Reference frames for the C++ port of the TreeLights 3D effects (usermods/volumetric/fx).

Builds a realistic map with the TreeLights simulator (600 LEDs, some without a position, all
status kinds), runs the original Python effects on it and writes `ref.bin` for `fx_test`:
geometry, per case the effect name, sliders, colours, seed, the palette as a 256-entry uint8 LUT
(the same LUT drives both sides), the T/dt sequence and reference frames.

Random effects use a test RNG with the same generator as the C++ code (volfx::detail::Rng), so
they can be compared frame by frame as well.

Run with a Python that has numpy/scipy/opencv:  python make_ref.py OUT_DIR  (TREELIGHTS = folder with the treelights package, default ../../phone)
"""

from __future__ import annotations

import os
import struct
import sys

import numpy as np

TL = os.environ.get("TREELIGHTS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "phone"))
sys.path.insert(0, TL)

from treelights.effects import LIBRARY, StatusColors, SweepTest, TreeGeometry  # noqa: E402
from treelights.effects.palettes import PaletteBank  # noqa: E402
from treelights.sim.tree import make_tree  # noqa: E402

M = 0xFFFFFFFF


def fmix32(h: int) -> int:
    h &= M
    h ^= h >> 16
    h = (h * 0x85EBCA6B) & M
    h ^= h >> 13
    h = (h * 0xC2B2AE35) & M
    h ^= h >> 16
    return h


class TestRng:
    """numpy Generator subset with the C++ generator: scalar draws use next(), an array draw of
    size k takes one key and element j is at(key, j)."""

    def __init__(self, seed: int):
        self.s = fmix32(seed ^ 0xA5A5A5A5) or 0x6D2B79F5

    def next(self) -> int:
        s = self.s
        s ^= (s << 13) & M
        s ^= s >> 17
        s ^= (s << 5) & M
        self.s = s
        return s

    @staticmethod
    def at(key: int, j: np.ndarray) -> np.ndarray:
        j = np.asarray(j, dtype=np.uint64)
        h = (key + (j + 1) * 0x9E3779B9) & M
        h ^= h >> 16
        h = (h * 0x85EBCA6B) & M
        h ^= h >> 13
        h = (h * 0xC2B2AE35) & M
        h ^= h >> 16
        return (h >> 8).astype(np.float64) / 16777216.0

    def random(self, size=None):
        if size is None:
            return (self.next() >> 8) / 16777216.0
        n = int(np.prod(size))
        return self.at(self.next(), np.arange(n)).reshape(size)

    def uniform(self, low=0.0, high=1.0, size=None):
        return low + (high - low) * self.random(size)

    def integers(self, low, high=None, size=None):
        assert size is None and high is None
        return self.next() % int(low)


STATUS_CODE = {"measured": 1, "single_view": 2, "estimated": 3, "manual": 4}


def make_map(n: int, seed: int, **kw) -> dict:
    tree = make_tree(n=n, seed=seed, **kw)
    rng = np.random.default_rng(seed + 100)
    pos = tree.positions + rng.normal(0, 0.8, tree.positions.shape)
    kinds = rng.choice(["measured", "single_view", "estimated", "manual", "unknown"], n,
                       p=[0.78, 0.08, 0.07, 0.03, 0.04])
    leds = [{"i": i, "p": None if kinds[i] == "unknown" else [float(v) for v in pos[i]], "status": str(kinds[i])}
            for i in range(n)]
    sh = np.linspace(tree.bottom - 5, tree.height, 24)
    return {"leds": leds, "surface": {"h": sh.tolist(), "r": tree.surface_radius(sh).tolist()}}


def geom_arrays(eff) -> tuple:
    tr = eff.tree
    st = np.array([STATUS_CODE.get(s, 0) if tr.has_pos[i] else 0 for i, s in enumerate(tr.status)], np.uint8)
    return (eff.P[:, 0], eff.P[:, 1], eff.P[:, 2], eff.rs, eff.u, st, float(eff.rmax), float(eff.center[1]))


def pack_geom(ga) -> bytes:
    x, y, z, rs, u, st, rmax, cy = ga
    b = struct.pack("<Iff", len(x), rmax, cy)
    for a in (x, y, z, rs, u):
        b += np.asarray(a, "<f4").tobytes()
    return b + st.tobytes()


# name in C++ -> (Python class, exact?)  Status and Sweep only run at speed 128 (Python's SweepTest
# uses wall time, the port uses effect time, equal at speed 128).
PORTED = [
    ("3D Plane Sweep", "plane"), ("3D Lighthouse", "lighthouse"), ("3D Ripples", "ripples"),
    ("3D Plasma", "plasma"), ("3D Noise", "clouds"), ("3D Fire", "fire"), ("3D Snowfall", "snow"),
    ("3D Fireworks", "fireworks"), ("3D Orbs", "orbs"), ("3D Helix", "helix"), ("3D Vortex", "vortex"),
    ("3D Rotating Cube", "cube"), ("3D Candy Stripes", "stripes"), ("3D Waves", "waves"),
    ("3D Polka Dots", "dots"), ("3D Garland", "garland"), ("3D Marble", "marble"),
    ("3D Two-Tone Spin", "twotone"), ("3D Bouncing Balls", "bouncy"), ("3D Explosions", "explosions"),
    ("3D Rainbow Explosion", "rainbow_explosion"), ("3D Pulsing Heart", "heart"),
    ("3D Map Status", StatusColors), ("3D Sweep Test", SweepTest),
]

COLORS = ((255, 160, 0), (12, 24, 48), (40, 0, 255))
# Frame step: exact in binary (so Bouncing Balls' ceil(dt / 0.01) is not decided by clock rounding
# noise as with k/25) and not a divisor of the spawn intervals (with 1/32 s, BouncingBalls' spawn
# accumulator reaches exactly 1.0 after 40 frames and float vs double decides the frame).
DT = 3 / 128
SECONDS = 10.0
EVERY = 8   # reference frame every EVERY frames


def variants(cls) -> list[dict]:
    base = {"colors": [list(c) for c in COLORS]}
    if cls in (StatusColors, SweepTest):
        return [base]
    used = [k for k in ("intensity", "c1", "c2", "c3") if k in cls.controls]
    v2 = dict(base, speed=190, **{k: val for k, val in zip(used, (200, 30, 230, 120))})
    v3 = dict(base, speed=90, **{k: val for k, val in zip(used, (15, 250, 140, 200))})
    return [base, v2, v3]


def run_case(cls, params: dict, mp: dict, seed: int):
    eff = cls(params)
    eff.setup(TreeGeometry.from_map(mp))
    eff.rng = TestRng(seed)
    pname = eff.params.palette if eff.params.palette != "default" else eff.default_palette
    lut8 = np.clip(np.round(PaletteBank().lut(pname, eff.params.colors) * 255), 0, 255).astype(np.uint8)
    lutf = lut8.astype(float) / 255.0
    eff.palettes.lut = lambda name, colors, t=0.0: lutf
    n = eff.tree.n
    nframes = int(SECONDS / DT)
    Ts, dts, refs = [], [], []
    out = np.zeros((n, 3))
    for k in range(nframes):
        out[:] = 0
        eff.frame(k * DT, out)
        Ts.append(eff.T)
        dts.append(eff.dt)
        if k % EVERY == 0:
            refs.append(np.clip(out, 0, 1).astype("<f4"))
    return eff, lut8, np.array(Ts), np.array(dts), refs


def main() -> None:
    outdir = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(outdir, exist_ok=True)
    mp = make_map(600, 3)
    mp_big = make_map(2048, 5, link=5.0, connector=10.0)
    effects = {**LIBRARY}
    blob = bytearray(b"VFXR" + struct.pack("<I", 1))
    probe = StatusColors()
    probe.setup(TreeGeometry.from_map(mp))
    blob += pack_geom(geom_arrays(probe))
    probe.setup(TreeGeometry.from_map(mp_big))
    blob += pack_geom(geom_arrays(probe))
    cases = []
    for name, key in PORTED:
        cls = effects[key] if isinstance(key, str) else key
        for vi, params in enumerate(variants(cls)):
            cases.append((name, cls, params, 1000 + 17 * len(cases)))
    blob += struct.pack("<I", len(cases))
    for name, cls, params, seed in cases:
        eff, lut8, Ts, dts, refs = run_case(cls, params, mp, seed)
        p = eff.params
        blob += name.encode().ljust(48, b"\0")
        blob += bytes([p.speed, p.intensity, p.c1, p.c2, p.c3])
        blob += bytes([v for c in p.colors for v in c])
        blob += struct.pack("<I", seed)
        blob += lut8.tobytes()
        blob += struct.pack("<II", len(Ts), EVERY)
        blob += Ts.astype("<f4").tobytes() + dts.astype("<f4").tobytes()
        for r in refs:
            blob += r.tobytes()
        print(f"{name:24s} sx={p.speed:3d} ix={p.intensity:3d} c1={p.c1:3d} c2={p.c2:3d} c3={p.c3:3d} "
              f"mean={np.mean(refs):.3f}", flush=True)
    path = os.path.join(outdir, "ref.bin")
    with open(path, "wb") as f:
        f.write(blob)
    print(f"wrote {path} ({len(blob) / 1e6:.1f} MB, {len(cases)} cases)")


if __name__ == "__main__":
    main()
