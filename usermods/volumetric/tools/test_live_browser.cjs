// End-to-end test of the live walk scan, in Chromium (Playwright), with no Python.
//
//   node tools/test_live_browser.cjs MEDIA_DIR [--tls BINARY] [--video]
//
// MEDIA_DIR: from tools/sim_walk.py (walk.mjpeg, orientation.json, truth.json, info.json).
// --tls: the HTTPS terminator built for this PC (tls/build_host.sh); built into a temp dir if
// not given.
//
// A mock WLED (this file; the usermod's routes) serves the page exactly as the firmware embeds it
// (vol_assets.h) and the engine (assets/WLED_volumetric_engine.wasm.gz). The test:
//  1. opens the page over plain HTTP at a host name that isn't localhost (wled.test, which Chromium
//     resolves to 127.0.0.1: so the page is not a secure context, as on a phone), checks
//     that it offers the secure page, and takes it: the page asks WLED to start HTTPS and goes to
//     https://wled.test:<port>/vol, served through the real TLS terminator (vol_tls.cpp, BearSSL)
//     in front of the mock;
//  2. walks: Chromium's fake camera plays the simulated walk, and a stand-in for the orientation
//     sensor (RelativeOrientationSensor) replays the simulator's orientation log;
//  3. checks the live feedback (pattern locked, LEDs identified, sides covered on the ring), stops,
//     waits for the map, saves it, and scores the saved VMAP against the true LED positions.
// Every request that leaves the mock and the terminator fails the test.
//
// --video: the other way in, on the plain-HTTP page: WLED has no engine yet, so the page asks for it;
// the test installs assets/WLED_volumetric_engine.wasm.gz with the page's button (the mock answers
// the first upload with 507, as WLED does while cached loops fill LittleFS, so the retry runs too),
// then starts the pattern, chooses walk.webm, waits for the map, saves it and scores it.
"use strict";
const fs = require("fs");
const os = require("os");
const path = require("path");
const http = require("http");
const zlib = require("zlib");
const { spawn, execFileSync } = require("child_process");
const { chromium } = require("playwright");

const UM = path.resolve(__dirname, "..");
const args = process.argv.slice(2);
const media = path.resolve(args[0] || "");
const opt = (k) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : null; };
if (!fs.existsSync(path.join(media, "walk.mjpeg"))) { console.error("usage: node tools/test_live_browser.cjs MEDIA_DIR"); process.exit(2); }
const info = JSON.parse(fs.readFileSync(path.join(media, "info.json"), "utf8"));
const truth = JSON.parse(fs.readFileSync(path.join(media, "truth.json"), "utf8"));
const N = info.n;
const VIDEO = args.includes("--video");

function pageGz() {
  execFileSync("python3", [path.join(UM, "tools", "embed_assets.py")], { stdio: "ignore" });   // the page as the firmware embeds it
  const h = fs.readFileSync(path.join(UM, "vol_assets.h"), "utf8");
  const body = h.slice(h.indexOf("VOL_PAGE_GZ[]")).split("{")[1].split("}")[0];
  return Buffer.from(body.match(/0x[0-9a-f]{2}/g).map((x) => parseInt(x, 16)));
}

// ---- the mock WLED ----
function mockWled(port, tlsPort) {
  const m = { requests: [], scan: { on: false, level: 48, level_max: 200, t_ms: 0 }, scanCalls: [], maps: [], https: false,
    engine: VIDEO ? null : fs.readFileSync(path.join(UM, "assets", "WLED_volumetric_engine.wasm.gz")), page: pageGz(),
    installs: [], installAttempts: 0 };
  const state = () => ({ n: N, scan: { ...m.scan }, map: m.maps.length ? { present: true, n: N, measured: 0 } : { present: false },
    engine: { present: !!m.engine, bytes: m.engine ? m.engine.length : 0 }, https: { on: m.https, port: tlsPort, error: "" }, fw: "vol-3" });
  const json = (res, o) => { const b = Buffer.from(JSON.stringify(o)); res.writeHead(200, { "Content-Type": "application/json", "Content-Length": b.length }); res.end(b); };
  m.server = http.createServer((req, res) => {
    const p = req.url.split("?")[0];
    m.requests.push(req.method + " " + p);
    const chunks = [];
    req.on("data", (d) => chunks.push(d));
    req.on("end", () => {
      const body = Buffer.concat(chunks);
      if (req.method === "GET" && p === "/vol") { res.writeHead(200, { "Content-Type": "text/html", "Content-Encoding": "gzip" }); return res.end(m.page); }
      if (req.method === "GET" && p === "/json/info") return json(res, { name: "Mock WLED", leds: { count: N } });
      if (req.method === "GET" && p === "/vol/state") return json(res, state());
      if (req.method === "GET" && p === "/vol/engine.wasm") {
        if (!m.engine) { res.writeHead(404); return res.end("not found"); }
        res.writeHead(200, { "Content-Type": "application/wasm", "Content-Encoding": "gzip", "Cache-Control": "no-cache" });
        return res.end(m.engine);
      }
      if (req.method === "POST" && p === "/vol/engine") {
        m.installAttempts++;
        if (body[0] !== 0x1f || body[1] !== 0x8b) { res.writeHead(400); return res.end('{"error":"not gzip"}'); }
        if (m.installAttempts === 1) { res.writeHead(507, { "Content-Type": "application/json" }); return res.end('{"error":"space"}'); }
        m.engine = body; m.installs.push(body.length);
        return json(res, state());
      }
      if (req.method === "POST" && p === "/vol/https") { m.https = JSON.parse(body || "{}").on !== false; return json(res, state()); }
      if (req.method === "POST" && p === "/vol/scan") {
        const o = JSON.parse(body);
        m.scanCalls.push(o);
        m.scan.on = !!o.on;
        if (o.level) m.scan.level = Math.min(o.level, m.scan.level_max);
        return json(res, state());
      }
      if (req.method === "POST" && p === "/vol/map") {
        if (body.slice(0, 4).toString() !== "VMAP") { res.writeHead(400); return res.end("bad map"); }
        m.maps.push(body);
        return json(res, state());
      }
      res.writeHead(404); res.end("not found");
    });
  });
  return new Promise((ok) => m.server.listen(port, "0.0.0.0", () => ok(m)));
}

// ---- scoring ----
function decodeVmap(b) {
  const n = b.readUInt32LE(8), out = { n, placed: b.readUInt16LE(28), x: [], y: [], z: [], status: [] };
  for (let i = 0; i < n; i++) {
    const o = 32 + 12 * i;
    out.x.push(b.readInt16LE(o) / 8192); out.y.push(b.readInt16LE(o + 2) / 8192); out.z.push(b.readInt16LE(o + 4) / 8192);
    out.status.push(b[o + 10]);
  }
  return out;
}
// The best rotation, scale and shift from P onto Y (Horn's quaternion method), and the residuals.
function alignError(P, Y) {
  const n = P.length, mp = [0, 0, 0], my = [0, 0, 0];
  for (let i = 0; i < n; i++) for (let a = 0; a < 3; a++) { mp[a] += P[i][a] / n; my[a] += Y[i][a] / n; }
  const S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  let pp = 0;
  for (let i = 0; i < n; i++) for (let a = 0; a < 3; a++) {
    pp += (P[i][a] - mp[a]) ** 2;
    for (let b = 0; b < 3; b++) S[a][b] += (P[i][a] - mp[a]) * (Y[i][b] - my[b]);
  }
  const [[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]] = S;
  const Nm = [[xx + yy + zz, yz - zy, zx - xz, xy - yx], [yz - zy, xx - yy - zz, xy + yx, zx + xz],
    [zx - xz, xy + yx, -xx + yy - zz, yz + zy], [xy - yx, zx + xz, yz + zy, -xx - yy + zz]];
  // Jacobi eigen-decomposition of the symmetric 4x4 matrix
  const A = Nm.map((r) => r.slice()), V = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  for (let sweep = 0; sweep < 60; sweep++) {
    for (let p = 0; p < 3; p++) for (let q = p + 1; q < 4; q++) {
      if (Math.abs(A[p][q]) < 1e-15) continue;
      const th = (A[q][q] - A[p][p]) / (2 * A[p][q]), t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 4; k++) { const akp = A[k][p], akq = A[k][q]; A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq; }
      for (let k = 0; k < 4; k++) { const apk = A[p][k], aqk = A[q][k]; A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk; }
      for (let k = 0; k < 4; k++) { const vkp = V[k][p], vkq = V[k][q]; V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq; }
    }
  }
  let best = 0;
  for (let k = 1; k < 4; k++) if (A[k][k] > A[best][best]) best = k;
  const [w, x, y, z] = [V[0][best], V[1][best], V[2][best], V[3][best]];
  const R = [[w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z]];
  let num = 0;
  const RP = P.map((p) => [0, 1, 2].map((a) => R[a][0] * (p[0] - mp[0]) + R[a][1] * (p[1] - mp[1]) + R[a][2] * (p[2] - mp[2])));
  for (let i = 0; i < n; i++) for (let a = 0; a < 3; a++) num += RP[i][a] * (Y[i][a] - my[a]);
  const sc = num / pp;
  const res = RP.map((r, i) => Math.hypot(...[0, 1, 2].map((a) => sc * r[a] + my[a] - Y[i][a])));
  res.upDeg = Math.acos(Math.max(-1, Math.min(1, R[1][1]))) * 180 / Math.PI;   // the map's +y against the true up
  return res;
}

// ---- the fake orientation sensor, replaying the simulator's log ----
const orientation = fs.readFileSync(path.join(media, "orientation.json"), "utf8");
const sensorScript = `(() => {
  const LOG = ${orientation};
  class RelativeOrientationSensor extends EventTarget {
    constructor() { super(); this.quaternion = null; this.timestamp = 0; }
    start() {
      const t0 = performance.now();
      let i = 0;
      this._timer = setInterval(() => {
        const t = (performance.now() - t0) / 1000;
        while (i + 1 < LOG.t.length && LOG.t[i + 1] <= t) i++;
        this.quaternion = LOG.q[i]; this.timestamp = performance.now();
        this.dispatchEvent(new Event("reading"));
      }, 1000 / 60);
    }
    stop() { clearInterval(this._timer); }
  }
  window.RelativeOrientationSensor = RelativeOrientationSensor;
})();`;

(async () => {
  const fails = [];
  const host = "wled.test", port = 18080 + Math.floor(Math.random() * 1000), tlsPort = port + 1000;
  let tlsBin = opt("--tls");
  if (!tlsBin) {
    tlsBin = path.join(os.tmpdir(), "vol_tls_host_" + process.pid);
    execFileSync("bash", [path.join(UM, "tls", "build_host.sh"), tlsBin], { stdio: "ignore" });
  }
  const mock = await mockWled(port, tlsPort);
  const tls = spawn(tlsBin, [String(tlsPort), String(port)], { stdio: ["ignore", "pipe", "inherit"] });
  await new Promise((ok, no) => { tls.stdout.once("data", ok); tls.once("exit", () => no(new Error("terminator exited"))); });
  const browser = await chromium.launch({ headless: true, args: ["--host-resolver-rules=MAP wled.test 127.0.0.1", "--no-proxy-server",
    "--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream",
    "--use-file-for-fake-video-capture=" + path.join(media, "walk.mjpeg"), "--autoplay-policy=no-user-gesture-required"] });
  const ctx = await browser.newContext({ viewport: { width: 412, height: 860 }, isMobile: true, hasTouch: true, ignoreHTTPSErrors: true });
  const external = [];
  const ours = (u) => u.startsWith(`http://${host}:${port}/`) || u.startsWith(`https://${host}:${tlsPort}/`) || u.startsWith("blob:") || u.startsWith("data:");
  // In this test environment Chromium's HTTPS to a mapped host name doesn't reach local ports (plain
  // HTTP does), so https://wled.test:<port> requests go to https://localhost:<port>: the same
  // terminator, while the page keeps its https://wled.test origin.
  const tlsOrigin = `https://${host}:${tlsPort}/`;
  await ctx.route(/.*/, (route) => {
    const u = route.request().url();
    if (u.startsWith(tlsOrigin)) return route.continue({ url: `https://localhost:${tlsPort}/` + u.slice(tlsOrigin.length) });
    if (ours(u)) return route.continue();
    external.push(u);
    return route.abort();
  });
  await ctx.addInitScript(sensorScript);
  const page = await ctx.newPage();
  const logs = [];
  page.on("console", (m) => logs.push("page: " + m.text()));
  page.on("pageerror", (e) => logs.push("pageerror: " + e.message));
  const t0 = Date.now();
  const res = {};
  try {
   if (VIDEO) {
    await page.goto(`http://${host}:${port}/vol`);
    await page.waitForFunction(() => window.__vol.engine === "missing", null, { timeout: 15000 });
    res.cardBefore = await page.evaluate(() => !document.getElementById("c0").classList.contains("h"));
    await page.setInputFiles("#feng", path.join(UM, "assets", "WLED_volumetric_engine.wasm.gz"));
    await page.waitForFunction(() => /Installed|Couldn't/.test(document.getElementById("engst").textContent + document.getElementById("err").textContent), null, { timeout: 60000 });
    res.install = (await page.textContent("#engst")) || (await page.textContent("#err"));
    res.cardAfter = await page.evaluate(() => !document.getElementById("c0").classList.contains("h"));
    await page.click("#c2 > summary");
    await page.click("#bon");
    await page.waitForFunction(() => /Pattern on/.test(document.getElementById("pst").textContent), null, { timeout: 10000 });
    await page.setInputFiles("#fpick", path.join(media, "walk.webm"));
   } else {
    // 1. plain HTTP: the page offers the secure page
    await page.goto(`http://${host}:${port}/vol`);
    await page.waitForFunction(() => /LEDs/.test(document.getElementById("dev").textContent), null, { timeout: 15000 });
    res.offered = await page.evaluate(() => !document.getElementById("insecure").classList.contains("h"));
    await Promise.all([page.waitForURL(`https://${host}:${tlsPort}/vol`, { timeout: 30000 }), page.click("#bsecure")]);
    await page.waitForFunction(() => window.isSecureContext && window.__vol.engine === "ok", null, { timeout: 30000 });
    res.secure = await page.evaluate(() => !document.getElementById("live").classList.contains("h"));
    // 2. walk
    await page.click("#bwalk");
    await page.waitForFunction(() => window.__vol.phase === "walking", null, { timeout: 30000 });
    const walkMs = (info.duration - 1.5) * 1000, start = Date.now();
    res.samples = [];
    while (Date.now() - start < walkMs) {
      await page.waitForTimeout(2500);
      const s = await page.evaluate(() => ({ live: window.__vol.live, lf: window.__vol.liveFrames, cam: (() => { const v = document.getElementById("cam"); return [v.paused, v.readyState, v.currentTime.toFixed(1)]; })(), banner: document.getElementById("banner").textContent, cstat: document.getElementById("cstat").textContent }));
      if (s.live) res.samples.push({ t: ((Date.now() - start) / 1000).toFixed(0), locked: s.live.locked, identified: s.live.identified, covered: s.live.covered, banner: s.banner, lf: s.lf, cam: s.cam, tm: s.live.timing, win: s.live.window, bpf: s.live.blobs_per_frame });
    }
    res.ring = await page.evaluate(() => window.__vol.live);
    res.pwarn = await page.textContent("#pwarn");
    await page.screenshot({ path: path.join(media, "walking.png") });
    await page.click("#bstop");
   }
    // 3. the map
    const deadline = Date.now() + 900000;
    for (;;) {
      const s = await page.evaluate(() => ({ phase: window.__vol.phase, err: window.__vol.error }));
      if (s.phase === "done" || s.phase === "error") { res.phase = s.phase; res.error = s.err; break; }
      if (Date.now() > deadline) throw new Error("timeout waiting for the map");
      await page.waitForTimeout(1000);
    }
    if (res.phase === "done") {
      res.result = await page.textContent("#rk");
      res.ups = await page.evaluate(() => window.__vol.ups);
      await page.click("#bsave");
      await page.waitForFunction(() => window.__vol.saved || /failed/.test(document.getElementById("rmsg").textContent), null, { timeout: 15000 });
      res.saveMsg = await page.textContent("#rmsg");
      await page.screenshot({ path: path.join(media, "result.png"), fullPage: true });
    }
  } catch (e) {
    res.error = String(e && e.message || e);
  }
  await browser.close();
  tls.kill();
  mock.server.close();
  if (!opt("--tls")) fs.rmSync(tlsBin, { force: true });

  console.log(`browser run ${((Date.now() - t0) / 1000).toFixed(0)} s`);
  for (const s of res.samples || []) console.log(`  walk ${s.t}s: locked ${s.locked}, ${s.identified} LEDs identified, ${s.covered}/12 sides | win ${JSON.stringify(s.win)} bpf ${s.bpf} timing ${JSON.stringify(s.tm)}${s.banner ? " | " + s.banner : ""}`);
  if (res.ring) console.log("ring at the end:", JSON.stringify(res.ring.sectors), "covered", res.ring.covered);
  console.log("result:", res.result, res.error ? "| error: " + res.error : "");
  if (res.pwarn) console.log("page warnings:", res.pwarn);
  if (res.saveMsg) console.log("save:", res.saveMsg);
  if (res.error) fails.push("error: " + res.error);
  if (VIDEO) {
    console.log("install:", res.install, "| card shown before:", res.cardBefore, "after:", res.cardAfter);
    if (!res.cardBefore || res.cardAfter) fails.push("the install card wasn't shown for the missing engine, or stayed after installing");
    const engBytes = fs.statSync(path.join(UM, "assets", "WLED_volumetric_engine.wasm.gz")).size;
    if (JSON.stringify(mock.installs) !== JSON.stringify([engBytes]) || mock.installAttempts !== 2)
      fails.push(`engine installs ${JSON.stringify(mock.installs)} in ${mock.installAttempts} attempts (expected a retry after 507)`);
  } else {
    if (!res.offered) fails.push("the plain-HTTP page didn't offer the secure page");
    if (!res.secure) fails.push("the secure page didn't show the live scan");
    if (!mock.https) fails.push("the page didn't ask WLED for HTTPS");
    if (!res.ring || !res.ring.locked) fails.push("the live feedback never locked onto the pattern");
    else {
      if (res.ring.identified < 0.8 * N) fails.push(`live feedback identified only ${res.ring.identified} of ${N}`);
      if (res.ring.covered < 10) fails.push(`only ${res.ring.covered}/12 sides covered on the ring`);
    }
  }
  if (JSON.stringify(mock.scanCalls.map((c) => c.on)) !== JSON.stringify([true, false]) && !(mock.scanCalls[0] && mock.scanCalls[0].on && mock.scanCalls[mock.scanCalls.length - 1].on === false))
    fails.push("pattern calls " + JSON.stringify(mock.scanCalls));
  if (external.length) fails.push("external requests: " + external.slice(0, 5).join(", "));
  if (mock.maps.length !== 1) fails.push(`${mock.maps.length} maps saved`);
  else {
    const d = decodeVmap(mock.maps[0]);
    const idx = d.status.map((s, i) => (s === 1 ? i : -1)).filter((i) => i >= 0);
    const P = idx.map((i) => [d.x[i], d.y[i], d.z[i]]), Y = idx.map((i) => truth[i]);
    const e0 = alignError(P, Y), upDeg = e0.upDeg, e = e0.slice().sort((a, b) => a - b);
    const ys = truth.map((p) => p[1]), span = Math.max(...ys) - Math.min(...ys);
    const med = e[Math.floor(e.length / 2)] / span, mx = e[e.length - 1] / span;
    console.log(`map: n=${d.n} placed=${d.placed} measured=${idx.length} (${Math.round(100 * idx.length / N)}%); error after similarity alignment: median ${med.toFixed(4)}, max ${mx.toFixed(4)} of the tree height`);
    if (idx.length < 0.85 * N) fails.push(`only ${idx.length} measured`);
    if (med > 0.01 || mx > 0.05) fails.push(`position error median ${med.toFixed(4)} max ${mx.toFixed(4)}`);
    console.log(`up direction: ${upDeg.toFixed(2)} degrees off` + (res.ups !== undefined ? ` (${res.ups} gravity readings from the walk)` : ""));
    if (upDeg > 3) fails.push(`the map's up is ${upDeg.toFixed(1)} degrees off`);
    if (!VIDEO && !(res.ups > 100)) fails.push(`only ${res.ups} gravity readings recorded`);
  }
  if (fails.length) {
    console.log(logs.slice(-30).join("\n"));
    console.log("FAIL:\n  " + fails.join("\n  "));
    process.exit(1);
  }
  console.log("PASS");
})();
