#!/usr/bin/env python3
"""End-to-end test of the phone page in a real browser (Playwright's Chromium, driven from Node),
fully offline: every request that leaves the mock WLED is aborted and fails the test.

    /path/to/venv/bin/python usermods/volumetric/tools/test_e2e_browser.py

1. Simulates a walk around a small tree with TreeLights' simulator (phone/treelights/sim; an
   mp4), transcoded to WebM VP9 (Playwright's Chromium has no H.264).
2. Builds the page exactly as the firmware embeds it (tools/embed_assets.py -> vol_assets.h) and
   serves it from a mock WLED (Python stdlib) that behaves like the usermod: /vol (gzipped),
   /json/info, /vol/state, /vol/scan, /vol/map, and the scan engine: GET /vol/engine.wasm (404
   until installed, then gzipped with Content-Encoding: gzip) and POST /vol/engine.
3. Drives the page like a first-time user: the device has no engine, so the page shows the install
   card; the test installs assets/WLED_volumetric_engine.wasm.gz through its button (the mock
   answers the first upload with 507, as the usermod does when cached loops fill LittleFS, so the
   page's retry is exercised too). Then Start
   pattern, choose the video, wait for the map, Save to WLED. Checks the pattern calls, the
   install, and decodes the posted VMAP map: measured LEDs vs the simulator's truth after a
   similarity alignment.

Needs: node with `playwright` (require-able) and its Chromium, ffmpeg, and a Python with numpy,
scipy, opencv and av (for the simulator and the map decoder).
"""

from __future__ import annotations

import argparse
import gzip
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
UMDIR = HERE.parent
sys.path.insert(0, str(HERE))
import embed_assets  # noqa: E402


def simulate_walk(treelights: Path, work: Path, n: int, duration: float, seed: int, size: tuple[int, int] = (960, 540)) -> tuple[Path, np.ndarray]:
    """WebM VP9 of a simulated walk and the true LED positions (cached in `work`)."""
    sys.path.insert(0, str(treelights))
    tag = f"walk_n{n}_d{duration:g}_s{seed}" + ("" if size == (960, 540) else f"_{size[0]}x{size[1]}")
    webm, truth = work / f"{tag}.webm", work / f"{tag}.npy"
    if webm.exists() and truth.exists():
        return webm, np.load(truth)
    from treelights.sim.scene import Faults
    from treelights.sim.tree import make_tree
    from treelights.sim.walksim import WalkConfig, simulate

    k = (n / 600) ** 0.5
    tree = make_tree(n=n, seed=seed, height=180 * k, base_radius=65 * k, bottom=25 * k)
    cfg = WalkConfig(duration=duration, seed=seed, led_stale_prob=0.02)
    mp4 = work / f"{tag}.mp4"
    t = time.time()
    simulate(tree, cfg, Faults(foliage=0.0, glint_prob=0.1, noise_sigma=1.5), str(mp4), width=size[0], height=size[1])
    print(f"simulated {duration:g} s walk, {n} LEDs in {time.time() - t:.0f} s")
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(mp4), "-c:v", "libvpx-vp9", "-crf", "20", "-b:v", "0",
                    "-row-mt", "1", "-deadline", "good", "-cpu-used", "4", "-an", str(webm)], check=True)
    np.save(truth, tree.positions)
    return webm, tree.positions


def page_from_header(h: Path) -> bytes:
    text = h.read_text()
    body = text[text.index("VOL_PAGE_GZ[]"):]
    body = body[body.index("{") + 1:body.index("}")]
    return bytes(int(x, 16) for x in re.findall(r"0x[0-9a-f]{2}", body))


class MockWled:
    def __init__(self, n: int, page_gz: bytes, engine_gz: bytes | None = None, full_once: bool = True):
        self.n, self.page_gz, self.engine_gz = n, page_gz, engine_gz
        self.full_once = full_once  # the first install finds LittleFS full (cached loops), as on a busy device
        self.installs: list[int] = []
        self.install_attempts = 0
        self.scan_calls: list[dict] = []
        self.maps: list[bytes] = []
        self.requests: list[str] = []
        self.scan = {"on": False, "level": 48, "level_max": 200, "t_ms": 0}
        mock = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body: bytes, ct="application/json", extra=None):
                self.send_response(code)
                self.send_header("Content-Type", ct)
                self.send_header("Content-Length", str(len(body)))
                for k, v in (extra or {}).items():
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def _json(self, o):
                self._send(200, json.dumps(o).encode())

            def do_GET(self):
                mock.requests.append("GET " + self.path)
                p = self.path.split("?")[0]
                if p == "/vol":
                    self._send(200, mock.page_gz, "text/html", {"Content-Encoding": "gzip"})
                elif p == "/json/info":
                    self._json({"name": "Mock WLED", "ver": "0.16", "leds": {"count": mock.n}})
                elif p == "/vol/state":
                    self._json(mock.state())
                elif p == "/vol/engine.wasm":
                    if mock.engine_gz is None:
                        self._send(404, b"not found", "text/plain")
                    else:
                        self._send(200, mock.engine_gz, "application/wasm", {"Content-Encoding": "gzip", "Cache-Control": "no-cache"})
                else:
                    self._send(404, b"not found", "text/plain")

            def do_POST(self):
                mock.requests.append("POST " + self.path)
                body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
                if self.path == "/vol/scan":
                    o = json.loads(body)
                    mock.scan_calls.append(o)
                    mock.scan["on"] = bool(o.get("on"))
                    if "level" in o:
                        mock.scan["level"] = min(int(o["level"]), mock.scan["level_max"])
                    self._json(mock.state())
                elif self.path == "/vol/engine":
                    mock.install_attempts += 1
                    if body[:2] != b"\x1f\x8b" or len(body) < 18:
                        return self._send(400, b'{"error":"not gzip"}')
                    if mock.full_once and mock.install_attempts == 1:
                        return self._send(507, b'{"error":"space"}')
                    mock.engine_gz = body
                    mock.installs.append(len(body))
                    self._json(mock.state())
                elif self.path == "/vol/map":
                    if self.headers.get("Content-Type") != "application/octet-stream" or body[:4] != b"VMAP":
                        return self._send(400, b"bad map", "text/plain")
                    mock.maps.append(body)
                    self._json(mock.state())
                else:
                    self._send(404, b"not found", "text/plain")

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def state(self) -> dict:
        m = {"present": False}
        if self.maps:
            m = {"present": True, "n": self.n, "id": 1, "measured": 0, "span_cm": 0}
        e = {"present": self.engine_gz is not None, "bytes": len(self.engine_gz or b"")}
        return {"n": self.n, "scan": dict(self.scan), "map": m, "engine": e, "fw": "vol-2"}


def align_error(P: np.ndarray, Y: np.ndarray):
    ma, mb = P.mean(0), Y.mean(0)
    U, S, Vt = np.linalg.svd((P - ma).T @ (Y - mb))
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = (U @ D @ Vt).T
    s = (S * np.diag(D)).sum() / ((P - ma) ** 2).sum()
    return np.linalg.norm(s * (P - ma) @ R.T + mb - Y, axis=1)


def run(a) -> int:
    from treelights.wled_volumetric import decode_map  # noqa: F401 (import check before the long part)

    work = Path(a.work)
    work.mkdir(parents=True, exist_ok=True)
    video, truth = simulate_walk(Path(a.src), work, a.n, a.duration, a.seed, (a.width, a.height))
    info = embed_assets.build(UMDIR)
    page_gz = page_from_header(Path(info["header"]))
    assert gzip.decompress(page_gz).startswith(b"<!DOCTYPE html>")
    engine = UMDIR / embed_assets.ENGINE
    if not info.get("engine_sha"):
        print("no engine: build it with tools/build_engine.py")
        return 2
    mock = MockWled(a.n, page_gz)
    print(f"page {info['gz_bytes']} bytes gzipped, engine {engine.stat().st_size} bytes gzipped; mock WLED on port {mock.port}")
    args = {"url": f"http://127.0.0.1:{mock.port}/vol", "video": str(video), "engine": str(engine), "timeoutS": a.timeout,
            "headless": True, "verbose": a.verbose, "fast": a.fast, "screenshot": str(work / "result.png")}
    env = dict(os.environ)
    node_path = subprocess.run(["npm", "root", "-g"], capture_output=True, text=True).stdout.strip()
    env["NODE_PATH"] = os.pathsep.join(p for p in [env.get("NODE_PATH", ""), node_path, "/opt/node-tools/node_modules"] if p)
    t = time.time()
    p = subprocess.run(["node", str(HERE / "e2e_driver.cjs"), json.dumps(args)], capture_output=True, text=True, env=env,
                       timeout=a.timeout + 120)
    if a.verbose:
        sys.stderr.write(p.stderr[-5000:])
    try:
        r = json.loads(p.stdout.strip().splitlines()[-1])
    except (IndexError, ValueError):
        print(p.stdout[-3000:], p.stderr[-3000:])
        return 1
    print(f"browser run: {time.time() - t:.0f} s")
    for ln in r.get("logs", [])[-25:]:
        print("  " + ln)
    fails = []
    if r.get("error"):
        fails.append(f"page error: {r['error']}")
    ext = r.get("external", [])
    if ext:
        fails.append(f"external requests (the page must work offline): {ext[:5]}")
    print("install:", r.get("install"), "| card shown before:", r.get("cardBefore"), "after:", r.get("cardAfter"))
    if not r.get("cardBefore") or r.get("cardAfter"):
        fails.append("the install card wasn't shown for the missing engine, or stayed after installing")
    if mock.installs != [engine.stat().st_size] or mock.install_attempts != 2:
        fails.append(f"engine installs {mock.installs} in {mock.install_attempts} attempts (expected a retry after 507)")
    T = r.get("T") or {}
    print("engine:", r.get("engine"), "|", (r.get("pwarn") or "").strip())
    print("frames:", r.get("frames"))
    print("result:", r.get("result"), "| warnings:", (r.get("warnings") or "").strip() or "none")
    if T:
        print(f"timings: engine load {T.get('load_s', 0):.1f} s, frames+blobs {T.get('decode_s', 0):.1f} s, "
              f"identify+solve {T.get('solve_s', 0):.1f} s, total {(T.get('done', 0) - T.get('start', 0)) / 1000:.1f} s")
    if [c.get("on") for c in mock.scan_calls] != [True, False]:
        fails.append(f"pattern calls {mock.scan_calls}")
    if len(mock.maps) != 1:
        fails.append(f"{len(mock.maps)} maps saved")
    else:
        d = decode_map(mock.maps[0])
        ok = d["status"] == 1
        P = np.c_[d["x"], d["y"], d["z"]][ok]
        err = align_error(P, truth[ok])
        span = float(np.ptp(truth[:, 1]))
        med, mx = float(np.median(err)) / span, float(err.max()) / span
        print(f"map: n={d['n']} placed={d['placed']} measured={ok.sum()} ({ok.mean():.0%}); "
              f"error after similarity alignment: median {med:.4f}, max {mx:.4f} of the tree height")
        (work / "posted.vmap").write_bytes(mock.maps[0])
        if d["n"] != a.n:
            fails.append(f"map has {d['n']} LEDs")
        if ok.mean() < 0.85:
            fails.append(f"only {ok.mean():.0%} measured")
        if med > 0.01 or mx > 0.05:
            fails.append(f"position error median {med:.4f} max {mx:.4f}")
    mock.httpd.shutdown()
    if fails:
        print("requests to the mock:", ", ".join(mock.requests[-30:]))
        print("FAIL:\n  " + "\n  ".join(fails))
        return 1
    print("PASS")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(Path(__file__).resolve().parent.parent / "phone"),
                    help="folder with the treelights package (default: usermods/volumetric/phone)")
    ap.add_argument("--work", default=str(Path(os.environ.get("TMPDIR", "/tmp")) / "vol-e2e"))
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--duration", type=float, default=45.0)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--timeout", type=float, default=1500)
    ap.add_argument("--fast", action="store_true", help="tick “Faster, less accurate”")
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=540)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(a.src)))
    for tool in ("node", "ffmpeg"):
        if not shutil.which(tool):
            print(f"{tool} not found")
            return 2
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
