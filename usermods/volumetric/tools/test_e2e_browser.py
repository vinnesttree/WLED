#!/usr/bin/env python3
"""End-to-end test of the phone page in a real browser (Playwright's Chromium, driven from Node).

    /path/to/treelights-venv/bin/python usermods/volumetric/tools/test_e2e_browser.py --treelights /path/to/TreeLights

1. Simulates a walk around a small tree with TreeLights' simulator (an mp4), transcoded to WebM VP9
   (Playwright's Chromium has no H.264).
2. Builds the page exactly as the firmware embeds it (tools/embed_assets.py -> vol_assets.h) and
   serves it from a mock WLED (Python stdlib): /vol (gzipped), /json/info, /vol/state, /vol/scan,
   /vol/map, and the device copies /vol/py.zip and /vol/kernels.wasm from assets/ (so the test
   doesn't depend on the assets being pushed). With --pyodide, Pyodide is served by the mock too
   (the only change to the page: its Pyodide URL is pointed at the mock, because Playwright can't
   route a Web Worker's requests); else it comes from the CDN. No other external request is allowed.
3. Drives the page: Start pattern, choose the video, wait for the map, Save to WLED. Checks the
   pattern calls and decodes the posted VMAP map: measured LEDs vs the simulator's truth after a
   similarity alignment.

Needs: node with `playwright` (require-able) and its Chromium, ffmpeg, and a Python with TreeLights'
dependencies (numpy, opencv, av, scipy).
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


def simulate_walk(treelights: Path, work: Path, n: int, duration: float, seed: int) -> tuple[Path, np.ndarray]:
    """WebM VP9 of a simulated walk and the true LED positions (cached in `work`)."""
    sys.path.insert(0, str(treelights / "server"))
    tag = f"walk_n{n}_d{duration:g}_s{seed}"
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
    simulate(tree, cfg, Faults(foliage=0.0, glint_prob=0.1, noise_sigma=1.5), str(mp4))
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


PYODIDE_CDN = "https://cdn.jsdelivr.net/pyodide/v314.0.8/full/"


class MockWled:
    def __init__(self, n: int, page_gz: bytes, assets: Path, pyodide: Path | None = None):
        self.n, self.page_gz, self.assets, self.pyodide = n, page_gz, assets, pyodide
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
                elif p.startswith("/pyodide/") and mock.pyodide:
                    f = mock.pyodide / p.rsplit("/", 1)[1]
                    if not f.is_file():
                        return self._send(404, b"not found", "text/plain")
                    ct = {".wasm": "application/wasm", ".js": "text/javascript", ".mjs": "text/javascript",
                          ".json": "application/json"}.get(f.suffix, "application/octet-stream")
                    self._send(200, f.read_bytes(), ct)
                elif p in ("/vol/py.zip", "/vol/kernels.wasm"):
                    f = mock.assets / ("py_bundle.zip" if p.endswith("zip") else "treelights_native.wasm")
                    if f.exists():
                        self._send(200, f.read_bytes(), "application/octet-stream")
                    else:
                        self._send(404, b"not found", "text/plain")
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
                elif self.path == "/vol/map":
                    if self.headers.get("Content-Type") != "application/octet-stream" or body[:4] != b"VMAP":
                        return self._send(400, b"bad map", "text/plain")
                    mock.maps.append(body)
                    self._json(mock.state())
                else:
                    self._send(404, b"not found", "text/plain")

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.port = self.httpd.server_address[1]
        if pyodide:
            html = gzip.decompress(page_gz).decode()
            assert PYODIDE_CDN in html
            html = html.replace(PYODIDE_CDN, f"http://127.0.0.1:{self.port}/pyodide/")
            self.page_gz = embed_assets.gzip_bytes(html.encode())
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def state(self) -> dict:
        m = {"present": False}
        if self.maps:
            m = {"present": True, "n": self.n, "id": 1, "measured": 0, "span_cm": 0}
        return {"n": self.n, "scan": dict(self.scan), "map": m, "fw": "vol-1"}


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
    video, truth = simulate_walk(Path(a.treelights), work, a.n, a.duration, a.seed)
    info = embed_assets.build(UMDIR)
    page_gz = page_from_header(Path(info["header"]))
    assert gzip.decompress(page_gz).startswith(b"<!DOCTYPE html>")
    mock = MockWled(a.n, page_gz, UMDIR / "assets", Path(a.pyodide) if a.pyodide else None)
    print(f"page {info['gz_bytes']} bytes gzipped; mock WLED on port {mock.port}")
    args = {"url": f"http://127.0.0.1:{mock.port}/vol", "video": str(video), "timeoutS": a.timeout,
            "headless": True, "verbose": a.verbose,
            "screenshot": str(work / "result.png")}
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
    if r.get("external"):
        fails.append(f"unexpected external requests: {r['external'][:5]}")
    T = r.get("T") or {}
    print("engine:", r.get("engine"), "|", (r.get("pwarn") or "").strip())
    print("frames:", r.get("frames"))
    print("result:", r.get("result"), "| warnings:", (r.get("warnings") or "").strip() or "none")
    if T:
        print(f"timings: engine load {T.get('load_s', 0):.1f} s, frames+blobs {T.get('decode_s', 0):.1f} s, "
              f"identify+solve {T.get('solve_s', 0):.1f} s, total {(T.get('done', 0) - T.get('start', 0)) / 1000:.1f} s")
    if [c.get("on") for c in mock.scan_calls] != [True, False]:
        fails.append(f"pattern calls {mock.scan_calls}")
    if not any(q == "GET /vol/py.zip" for q in mock.requests):
        fails.append("the page didn't try /vol/py.zip")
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
        print("FAIL:\n  " + "\n  ".join(fails))
        return 1
    print("PASS")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--treelights", required=True)
    ap.add_argument("--pyodide", default=None, help="local Pyodide 314.0.8 'full' folder (else the CDN)")
    ap.add_argument("--work", default=str(Path(os.environ.get("TMPDIR", "/tmp")) / "vol-e2e"))
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--duration", type=float, default=45.0)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--timeout", type=float, default=1500)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(a.treelights) / "server"))
    for tool in ("node", "ffmpeg"):
        if not shutil.which(tool):
            print(f"{tool} not found")
            return 2
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
