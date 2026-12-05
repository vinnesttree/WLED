"""Reference data for the host tests, from TreeLights itself (run with the TreeLights venv).

usage: python gen_ref.py OUTDIR   (TreeLights server dir on sys.path via TREELIGHTS_SERVER or default)
"""
import math
import os
import struct
import sys
import zlib

sys.path.insert(0, os.environ.get("TREELIGHTS_SERVER", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "phone")))
import numpy as np  # noqa: E402
from treelights.detection import binary  # noqa: E402
from treelights.walk.pattern import CYCLE_SLOTS, WalkPattern  # noqa: E402

out = sys.argv[1]
os.makedirs(out, exist_ok=True)

# code tables
for n in (1, 600, 2048):
    t = binary.code_table(n)
    with open(os.path.join(out, f"codes_{n}.txt"), "w") as f:
        for row in t:
            f.write("".join(str(int(b)) for b in row) + "\n")

# pattern frames: all slots, several levels
FRAME_CASES = [(600, lv) for lv in (6, 10, 18, 26, 48, 255)] + [(2048, 48), (7, 9)]
with open(os.path.join(out, "frames.txt"), "w") as f:
    for n, lv in FRAME_CASES:
        wp = WalkPattern(n, lv)
        for k in range(CYCLE_SLOTS):
            fr = wp.frame_for_slot(k)
            f.write(f"{n} {lv} {k} " + " ".join(str(int(v)) for v in fr.reshape(-1)) + "\n")


# VMAP v1 test encoder (spec "Binary map format"); test-only, the official one is TreeLights wled_volumetric.py
def encode_vmap(x, y, z, rs, status, span_cm):
    n = len(x)
    placed = status != 0
    q = lambda v: int(np.clip(round(float(v) * 8192), -32768, 32767))
    recs = bytearray()
    for i in range(n):
        if placed[i]:
            th = math.atan2(-z[i], x[i])
            u = int(round(th / (2 * math.pi) * 65536)) % 65536
            recs += struct.pack("<hhhhHBB", q(x[i]), q(y[i]), q(z[i]), q(rs[i]), u, int(status[i]), 0)
        else:
            recs += struct.pack("<hhhhHBB", 0, 0, 0, 0, 0, 0, 0)
    r = np.hypot(x[placed], z[placed])
    rmax = float(r.max()) if placed.any() else 0.0
    cy = float(y[placed].mean()) if placed.any() else 0.0
    hdr = struct.pack("<4sHHIfffIHH", b"VMAP", 1, 32, n, span_cm, rmax, cy, zlib.crc32(bytes(recs)), int(placed.sum()), 0)
    assert len(hdr) == 32
    return hdr + bytes(recs), rmax, cy


rng = np.random.default_rng(7)
n = 600
y = rng.uniform(0, 1, n)
ang = rng.uniform(-math.pi, math.pi, n)
rad = 0.35 * (1 - y) * rng.uniform(0.6, 1.0, n)
x, z = rad * np.cos(ang), rad * np.sin(ang)
rs = 0.35 * (1 - y)
status = rng.choice([1, 1, 1, 2, 3, 4, 0], n).astype(np.uint8)
blob, rmax, cy = encode_vmap(x, y, z, rs, status, 182.5)
with open(os.path.join(out, "map.bin"), "wb") as f:
    f.write(blob)
with open(os.path.join(out, "map_expected.txt"), "w") as f:
    f.write(f"{n} {zlib.crc32(blob[32:])} {rmax!r} {cy!r} 182.5 {int((status != 0).sum())} {int((status == 1).sum())}\n")
    for i in range(n):
        rec = blob[32 + 12 * i: 44 + 12 * i]
        xi, yi, zi, rsi, u, st, _ = struct.unpack("<hhhhHBB", rec)
        # expected decode, plus the unquantised values to check the quantisation error
        f.write(f"{xi / 8192!r} {yi / 8192!r} {zi / 8192!r} {rsi / 8192!r} {u / 65536!r} {st} "
                f"{float(x[i])!r} {float(y[i])!r} {float(z[i])!r} {float(rs[i])!r}\n")
print("reference data written to", out)

with open(os.path.join(out, "dims.txt"), "w") as f:
    f.write(" ".join(str(max(1, round(lv * 0.25))) for lv in range(256)) + "\n")
