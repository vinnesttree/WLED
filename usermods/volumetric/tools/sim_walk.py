#!/usr/bin/env python3
"""Media for tools/test_live_browser.cjs, from TreeLights' walk simulator (phone/treelights/sim):
a walk around a simulated tree as the phone's camera would see it, the phone's orientation
during the walk, and the LEDs' true positions.

    python3 tools/sim_walk.py OUT_DIR [--n 120] [--duration 45] [--seed 3]

OUT_DIR/walk.mjpeg (Chromium's fake camera plays it), walk.webm (the same, as a video file), orientation.json ({"t": [s from the first
frame], "q": [[x, y, z, w], ...]}), truth.json ([[x, y, z], ...]), info.json. Needs ffmpeg and
the simulator's dependencies (numpy, opencv, av).
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "phone"))

from treelights.sim.scene import Faults  # noqa: E402
from treelights.sim.tree import make_tree  # noqa: E402
from treelights.sim.walksim import WalkConfig, simulate  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--n", type=int, default=120)
ap.add_argument("--duration", type=float, default=45.0)
ap.add_argument("--seed", type=int, default=3)
a = ap.parse_args()
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
k = (a.n / 600) ** 0.5
tree = make_tree(n=a.n, seed=a.seed, height=180 * k, base_radius=65 * k, bottom=25 * k)
cfg = WalkConfig(duration=a.duration, seed=a.seed, led_stale_prob=0.02, video_drop=0.0)
cap = simulate(tree, cfg, Faults(foliage=0.0, glint_prob=0.1, noise_sigma=1.5), str(out / "walk.mp4"))
subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(out / "walk.mp4"), "-q:v", "3", str(out / "walk.mjpeg")], check=True)
# the recorded-video path: Playwright's Chromium plays VP9, not H.264
subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(out / "walk.mp4"), "-c:v", "libvpx-vp9", "-crf", "20", "-b:v", "0",
                "-row-mt", "1", "-deadline", "good", "-cpu-used", "4", "-an", str(out / "walk.webm")], check=True)
t0 = cap.rec_start  # phone time of the first video frame
(out / "orientation.json").write_text(json.dumps({"t": [round(float(t) - t0, 4) for t in cap.log_t],
                                                  "q": [[round(float(v), 6) for v in q] for q in cap.log_q]}))
(out / "truth.json").write_text(json.dumps([[float(v) for v in p] for p in tree.positions]))
(out / "info.json").write_text(json.dumps({"n": a.n, "duration": a.duration, "width": cap.width, "height": cap.height}))
print(f"{out}: {a.n} LEDs, {a.duration:g} s, {cap.width}x{cap.height}")
