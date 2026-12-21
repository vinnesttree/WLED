"""The phone's scan engine (native/src/engine, Rust) against the Python pipeline it ports.

The engine runs on the phone as WebAssembly (no Pyodide, no numpy/scipy/OpenCV); the Python
package stays the reference. On a simulated walk:
  - blob detection: the same blobs as walk/blobs.py, frame by frame;
  - the walk stage (timing, tracking, decoding, keyframes): the same observations as
    walk/process.py: analyze;
  - the whole scan: a map as good as PhoneScan.process's (both scored against the truth), and its
    VMAP exactly what wled_volumetric.encode_map makes of the engine's own map.json;
  - the WebAssembly build (native/wasm/engine.wasm, run under Node): the same blobs and the same
    map as the native build. Skipped when Node or the built engine isn't found;
  - the live feedback during a walk against TreeLights' own (walk/session.py), when a TreeLights
    checkout is given (TREELIGHTS_SERVER=<TreeLights>/server).
"""

from __future__ import annotations

import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

tn = pytest.importorskip("treelights_native")
if not hasattr(tn, "engine_process"):
    pytest.skip("treelights_native was built without the engine", allow_module_level=True)

from treelights.sim.scene import Faults  # noqa: E402
from treelights.sim.tree import make_tree  # noqa: E402
from treelights.sim.walksim import WalkConfig, decode_video_frames, simulate  # noqa: E402
from treelights.walk.blobs import detect_blobs  # noqa: E402
from treelights.walk.process import analyze  # noqa: E402
from treelights.walk.tracking import Frame  # noqa: E402
from treelights.wled_volumetric import PhoneScan, decode_map, encode_map  # noqa: E402

HERE = Path(__file__).resolve().parent
WASM = HERE.parent / "native" / "wasm" / "engine.wasm"
N = 70


@pytest.fixture(scope="module")
def walk(tmp_path_factory):
    """A simulated walk: per frame (t, Python blobs, engine blobs, green channel of a few frames)."""
    k = (N / 600) ** 0.5
    tree = make_tree(n=N, seed=4, height=180 * k, base_radius=65 * k, bottom=25 * k)
    cfg = WalkConfig.uneven(duration=36.0, seed=4, led_stale_prob=0.02)
    path = tmp_path_factory.mktemp("walk") / "walk.mp4"
    cap = simulate(tree, cfg, Faults(glint_prob=0.1), str(path))
    frames, greens = [], []
    for i, (t, img) in enumerate(decode_video_frames(str(path))):
        g = np.ascontiguousarray(img[..., 1])
        frames.append((t, detect_blobs(g), tn.engine_detect_blobs(g)))
        if i in (150, 600):
            greens.append(g)
    # the phone's gravity reading: world up in camera coordinates, on the video's clock
    rng = np.random.default_rng(5)
    ups = np.array([[t - cfg.rec_delay_s, *(R @ np.array([0.0, 1.0, 0.0]) + rng.normal(0, 0.01, 3))]
                    for t, R, _tt in cap.poses if t >= cfg.rec_delay_s])
    return {"tree": tree, "frames": frames, "greens": greens, "w": cap.width, "h": cap.height, "ups": ups}


def _packed(frames, which):
    t = np.array([f[0] for f in frames])
    b = [f[which] for f in frames]
    off = np.zeros(len(b) + 1, np.int64)
    off[1:] = np.cumsum([len(x) for x in b])
    return t, np.ascontiguousarray(np.concatenate(b), np.float32), off


def _score(vmap: bytes, truth: np.ndarray) -> tuple[int, float, float]:
    d = decode_map(vmap)
    ok = d["status"] == 1
    P, Y = np.c_[d["x"], d["y"], d["z"]][ok], truth[ok]
    ma, mb = P.mean(0), Y.mean(0)
    U, S, Vt = np.linalg.svd((P - ma).T @ (Y - mb))
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = (U @ D @ Vt).T
    s = (S * np.diag(D)).sum() / ((P - ma) ** 2).sum()
    e = np.linalg.norm(s * (P - ma) @ R.T + mb - Y, axis=1) / np.ptp(truth[:, 1])
    return int(ok.sum()), float(np.median(e)), float(e.max())


def test_blobs_match_python(walk):
    """Same blobs, same positions. Flux and sharpness may differ a little for a very few blobs:
    where two neighbouring pixels tie as the local maximum to the last float bit (a flat or
    clipped top), the blurs' summation order (OpenCV's vs the engine's) decides whether the peak
    is one pixel or two, which moves the rounded peak, and with it the 5x5 flux window, by a pixel."""
    n = odd = 0
    for _t, bp, be in walk["frames"]:
        assert len(bp) == len(be)
        if len(bp):
            a = bp[np.lexsort((bp[:, 1], bp[:, 0]))].astype(float)
            b = be[np.lexsort((be[:, 1], be[:, 0]))].astype(float)
            assert np.abs(a[:, :2] - b[:, :2]).max() < 0.01
            assert np.array_equal(a[:, 5], b[:, 5])  # saturated
            close = np.isclose(a[:, 2:5], b[:, 2:5], rtol=1e-4, atol=1e-3).all(axis=1)
            assert np.allclose(a[:, 2:5], b[:, 2:5], rtol=0.05)
            odd += int((~close).sum())
            n += len(a)
    assert n > 1000 and odd <= 0.001 * n


def test_walk_stage_matches_python(walk):
    frames = [Frame(t, bp) for t, bp, _be in walk["frames"]]
    wr = analyze(N, None, (frames, walk["w"], walk["h"]), None, None, None)
    t, b, off = _packed(walk["frames"], 1)  # the same (Python) blobs into both
    ej = json.loads(tn.engine_walk(N, t, b, off, walk["w"], walk["h"]))
    assert ej["decoded"] == len(wr.results[0].decoded_leds())
    assert list(ej["obs"]) == list(wr.obs)
    for s, po in wr.obs.items():
        eo = ej["obs"][s]
        assert ej["segments"][s]["frame"] == wr.segments[s]["frame"]
        assert [str(k) for k in po] == list(eo)
        for led, cands in po.items():
            for c, e in zip(cands, eo[str(led)], strict=True):
                assert c["kind"] == e["kind"]
                for k in ("x", "y", "score", "sigma_px"):
                    assert e[k] == pytest.approx(c[k], rel=1e-9, abs=1e-9)


def test_scan_as_good_as_python(walk):
    truth = walk["tree"].positions
    span = float(np.ptp(truth[:, 1]))
    ps = PhoneScan(N)
    ps.width, ps.height = walk["w"], walk["h"]
    ps.frames = [Frame(t, bp) for t, bp, _be in walk["frames"]]
    m = ps.process(span)
    py = _score(encode_map(m), truth)
    t, b, off = _packed(walk["frames"], 2)
    mj, sj, vmap = tn.engine_process(N, t, b, off, walk["w"], walk["h"], span)
    eng = _score(vmap, truth)
    assert eng[0] >= py[0] - 2, (eng, py)
    assert eng[1] <= max(1.5 * py[1], 0.002) and eng[2] <= max(1.5 * py[2], 0.01), (eng, py)
    em = json.loads(mj)
    assert encode_map(em) == vmap  # the engine's features and quantisation are encode_map's
    assert decode_map(vmap)["span_cm"] == pytest.approx(span, rel=0.01)
    s = json.loads(sj)
    assert s["n"] == N and s["counts"]["measured"] == eng[0] and s["placed"] == N - s["counts"]["unknown"]


def _up_at(ups: np.ndarray, t: float):
    """scan.rs: Scan::up_at."""
    v = ups[:, 1:] / np.linalg.norm(ups[:, 1:], axis=1)[:, None]
    near = np.abs(ups[:, 0] - t) <= 0.15
    if near.any():
        s = v[near].sum(0)
        return (s / np.linalg.norm(s)).tolist()
    k = int(np.argmin(np.abs(ups[:, 0] - t)))
    return v[k].tolist() if abs(ups[k, 0] - t) <= 0.5 else None


def _up_error_deg(m: dict, truth: np.ndarray) -> float:
    """Angle between the map's up and the true up (the map aligned to the truth by rotation)."""
    P = np.array([l["p"] if l["p"] else [np.nan] * 3 for l in m["leds"]], float)
    ok = np.array([l["status"] == "measured" and bool(l["p"]) for l in m["leds"]])
    A, B = P[ok] - P[ok].mean(0), truth[ok] - truth[ok].mean(0)
    U, _S, Vt = np.linalg.svd(A.T @ B)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = (U @ D @ Vt).T  # map -> truth
    return float(np.degrees(np.arccos(np.clip((R @ [0, 1, 0])[1], -1, 1))))


def test_gravity_matches_python(walk, monkeypatch):
    """With the phone's gravity readings, the engine adds the same "gravity" up candidate as
    TreeLights' solve does with its segments' up_cam, and the map comes out the same. The engine
    weights camera_up 3 (TreeLights: 1), so the reference is given the same weight."""
    from treelights.reconstruction import orient
    from treelights.reconstruction.solve import SolveInput, solve

    monkeypatch.setitem(orient.WEIGHTS, "camera_up", 3.0)

    frames = [Frame(t, bp) for t, bp, _be in walk["frames"]]
    wr = analyze(N, None, (frames, walk["w"], walk["h"]), None, None, None)
    for meta in wr.segments.values():
        meta["up_cam"] = _up_at(walk["ups"], frames[meta["frame"]].t)
    span = float(np.ptp(walk["tree"].positions[:, 1]))
    pm = solve(SolveInput(N, wr.obs, wr.segments, span, [], {}, None, wr.info.get("focal_prior"), "phone"))
    t, b, off = _packed(walk["frames"], 1)
    mj, _sj, _vmap = tn.engine_process(N, t, b, off, walk["w"], walk["h"], span, np.ascontiguousarray(walk["ups"]))
    em = json.loads(mj)
    pu, eu = pm["quality"]["up_axis"], em["quality"]["up_axis"]
    assert "gravity" in eu["angles_deg"] and "gravity" in eu["used"]
    assert eu["used"] == pu["used"]
    for k, a in pu["angles_deg"].items():
        assert eu["angles_deg"][k] == pytest.approx(a, abs=0.2)
    truth = walk["tree"].positions
    assert _up_error_deg(em, truth) < 2.0 and _up_error_deg(pm, truth) < 2.0
    P = np.array([l["p"] or [0, 0, 0] for l in pm["leds"]], float)
    E = np.array([l["p"] or [0, 0, 0] for l in em["leds"]], float)
    assert [l["status"] for l in pm["leds"]] == [l["status"] for l in em["leds"]]
    assert np.abs(P - E).max() < 0.01 * span


def test_too_short_and_no_leds():
    with pytest.raises(ValueError, match="too short"):
        tn.engine_process(10, np.arange(5.0), np.zeros((0, 6), np.float32), np.zeros(6, np.int64), 640, 480, 0.0)
    t = np.arange(60) / 30.0
    with pytest.raises(ValueError, match="No LEDs were identified"):
        tn.engine_process(10, t, np.zeros((0, 6), np.float32), np.zeros(61, np.int64), 640, 480, 0.0)


def _node():
    return shutil.which("node") or ("/opt/node22/bin/node" if Path("/opt/node22/bin/node").exists() else None)


@pytest.mark.skipif(not _node() or not WASM.exists(), reason="node or native/wasm/engine.wasm (build_wasm.sh) not found")
def test_wasm_build_matches_native(walk, tmp_path):
    node = _node()
    for i, g in enumerate(walk["greens"]):
        raw = tmp_path / f"f{i}.raw"
        g.tofile(raw)
        subprocess.run([node, str(HERE / "wasm_engine.mjs"), str(WASM), "blobs", str(raw), str(g.shape[1]), str(g.shape[0]),
                        str(tmp_path / f"b{i}.f32")], check=True, timeout=120)
        bw = np.fromfile(tmp_path / f"b{i}.f32", np.float32).reshape(-1, 6)
        bn = tn.engine_detect_blobs(g)
        assert len(bw) == len(bn) and np.allclose(bw, bn, rtol=1e-5, atol=1e-3)
    span = float(np.ptp(walk["tree"].positions[:, 1]))
    t, b, off = _packed(walk["frames"], 2)
    buf = bytearray(struct.pack("<IIIId", N, walk["w"], walk["h"], len(t), span))
    for k in range(len(t)):
        rows = b[off[k]:off[k + 1]]
        buf += struct.pack("<dI", t[k], len(rows)) + rows.tobytes()
    (tmp_path / "in.bin").write_bytes(bytes(buf))
    subprocess.run([node, str(HERE / "wasm_engine.mjs"), str(WASM), "process", str(tmp_path / "in.bin"), str(tmp_path / "out")],
                   check=True, timeout=600)
    assert not (tmp_path / "out.error").exists(), (tmp_path / "out.error").read_text()
    _mj, _sj, vmap = tn.engine_process(N, t, b, off, walk["w"], walk["h"], span)
    vw = (tmp_path / "out.vmap").read_bytes()
    dn, dw = decode_map(vmap), decode_map(vw)
    assert np.array_equal(dn["status"], dw["status"])
    for k in ("x", "y", "z", "rs"):
        assert np.abs(dn[k] - dw[k]).max() <= 4 / 8192  # libm differs between the targets in the last bits
    prog = json.loads((tmp_path / "out.progress.json").read_text())
    assert prog and prog[-1][0] == 1 and prog[-1][1] == 1.0


TREELIGHTS_SERVER = Path(os.environ.get("TREELIGHTS_SERVER", "/nonexistent"))


@pytest.mark.skipif(not (TREELIGHTS_SERVER / "treelights" / "walk" / "session.py").exists(),
                    reason="the live reference is TreeLights' walk/session.py: set TREELIGHTS_SERVER to a TreeLights server/ checkout")
def test_live_status_matches_treelights():
    """The live feedback (engine/live.rs) against TreeLights' live_status, on the simulator's live
    stream (8 frames/s with jitter, and its orientation log), status by status. Run in a separate
    process: TreeLights' package has the same name as this folder's."""
    code = r'''
import sys, json, numpy as np
sys.path.insert(0, sys.argv[1])
import treelights_native as tn
from treelights.sim.scene import Faults
from treelights.sim.tree import make_tree
from treelights.sim.walksim import WalkConfig, simulate, jpeg_rgb
from treelights.walk.blobs import detect_blobs
from treelights.walk.tracking import Frame
from treelights.walk.session import live_status, LiveCoverage
from treelights.walk import gyro
n = 90
k = (n / 600) ** 0.5
tree = make_tree(n=n, seed=6, height=180 * k, base_radius=65 * k, bottom=25 * k)
cap = simulate(tree, WalkConfig.uneven(duration=40.0, seed=6), Faults(), None)
live = [(pt, detect_blobs(jpeg_rgb(j))) for pt, j, _q in cap.live]
model = gyro.GyroModel(gyro.DEFAULT_M, False, 0.0, 0.0, 0.0, 0.0, False)
t = np.array([f[0] for f in live])
heading = np.array([model.heading_deg(q) for q in gyro.slerp_log(cap.log_t, cap.log_q, t)])
at, nxt = [], t[0] + 2.5
for i, tt in enumerate(t):
    if tt >= nxt:
        at.append((i, tt - t[0])); nxt += 2.5
B = [f[1] for f in live]
off = np.zeros(len(B) + 1, np.int64); off[1:] = np.cumsum([len(b) for b in B])
eng = [json.loads(s) for s in tn.engine_live(n, cap.width, cap.height, t, np.ascontiguousarray(np.concatenate(B), np.float32),
                                              off, heading, model.heading_deg(cap.log_q[0]), at)]
cov, diffs = LiveCoverage(), []
for (i, el), e in zip(at, eng):
    lt = cap.log_t[cap.log_t <= t[i]]
    p = live_status([Frame(f[0], f[1]) for f in live[:i + 1]], cap.width, cap.height, n, lt, cap.log_q[:len(lt)], el, cov)
    for key in ("locked", "identified", "sectors", "covered", "warnings"):
        if p.get(key) != e.get(key):
            diffs.append((round(el, 1), key, p.get(key), e.get(key)))
print(json.dumps({"updates": len(at), "diffs": diffs, "identified": eng[-1]["identified"], "covered": eng[-1]["covered"]}))
'''
    r = subprocess.run([sys.executable, "-c", code, str(TREELIGHTS_SERVER)], capture_output=True, text=True, timeout=1500)
    assert r.returncode == 0, r.stderr[-2000:]
    out = json.loads(r.stdout.strip().splitlines()[-1])
    assert out["updates"] >= 12 and not out["diffs"], out
    assert out["identified"] >= 0.7 * 90 and out["covered"] >= 10   # the same as TreeLights (above); a sanity floor
