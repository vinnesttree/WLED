// Browser test of the 3D Peek (web/peek.html, served at /vol/peek) and of the UI's choice between it
// and the strip Peek (wled00/data/index.js), in Chromium (Playwright).
//
//   node usermods/volumetric/tools/test_peek_browser.cjs
//
// A mock WLED serves the UI from wled00/data, the peek page exactly as the firmware embeds it
// (vol_assets.h, VOL_PEEK_GZ), /json/info, /vol/map (a generated VMAP v1) and the WebSocket
// (Playwright's routeWebSocket: answers {"lv":true} with binary 'L' liveview frames like
// sendLiveLedsWs(), including the every-n-th-LED skip above 1024 LEDs). Checks:
//  1. peek page: decodes the map, colours the points from the frames (read back from the canvas),
//     status-0 LEDs are not drawn; with 1500 LEDs, frame entry k colours LED 2k (and 2k+1);
//  2. peek page without a map: shows a message;
//  3. index.js: the Peek shows the strip for a normal effect, the 3D page (overlay panel #mlv2D) for a
//     volumetric effect id from info.vol.fx, switches when the effect changes while open, and keeps
//     the strip when info has no "vol".
"use strict";
const fs = require("fs");
const path = require("path");
const http = require("http");
const { execFileSync } = require("child_process");
const { chromium } = require("playwright");

const UM = path.resolve(__dirname, "..");
const DATA = path.resolve(UM, "..", "..", "wled00", "data");
const VOL_FX = 190;   // id of the "volumetric" effect in the mock
let failures = 0;
function check(ok, what) { console.log((ok ? "  ok   " : "  FAIL ") + what); if (!ok) failures++; }

function peekGz() {
  execFileSync("python3", [path.join(UM, "tools", "embed_assets.py")], { stdio: "ignore" });
  const h = fs.readFileSync(path.join(UM, "vol_assets.h"), "utf8");
  const body = h.slice(h.indexOf("VOL_PEEK_GZ[]")).split("{")[1].split("}")[0];
  return Buffer.from(body.match(/0x[0-9a-f]{2}/g).map((x) => parseInt(x, 16)));
}

// ---- VMAP v1 ----
const CRC = new Int32Array(256).map((_, n) => { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; return c; });
const crc32 = (b) => { let c = -1; for (const x of b) c = CRC[(c ^ x) & 255] ^ (c >>> 8); return (c ^ -1) >>> 0; };
// LEDs on a cone-shaped helix, 4 turns; `unplaced`: indices with status 0
function makeMap(n, unplaced = []) {
  const rec = Buffer.alloc(n * 12), pos = [];
  for (let i = 0; i < n; i++) {
    const t = i / (n - 1), a = t * 4 * 2 * Math.PI, r = 0.3 * (1 - t) + 0.03;
    const p = [r * Math.cos(a), t, r * Math.sin(a)];
    pos.push(p);
    const o = i * 12;
    if (unplaced.includes(i)) continue;   // all zero, status 0
    rec.writeInt16LE(Math.round(p[0] * 8192), o); rec.writeInt16LE(Math.round(p[1] * 8192), o + 2); rec.writeInt16LE(Math.round(p[2] * 8192), o + 4);
    rec.writeInt16LE(Math.round(r * 8192), o + 6); rec.writeUInt16LE(Math.round(a / (2 * Math.PI) * 65535) & 0xffff, o + 8);
    rec[o + 10] = 1;
  }
  const h = Buffer.alloc(32);
  h.write("VMAP", 0); h.writeUInt16LE(1, 4); h.writeUInt16LE(32, 6); h.writeUInt32LE(n, 8);
  h.writeFloatLE(150, 12); h.writeFloatLE(0.33, 16); h.writeFloatLE(0.5, 20); h.writeUInt32LE(crc32(rec), 24);
  h.writeUInt16LE(n - unplaced.length, 28); h.writeUInt16LE(0, 30);
  return { buf: Buffer.concat([h, rec]), pos };
}

// a liveview frame as sendLiveLedsWs() builds it (1D): every n-th LED above 1024
function liveFrame(count, colour) {
  const n = Math.floor((count - 1) / 1024) + 1, m = Math.floor(count / n), b = Buffer.alloc(2 + m * 3);
  b[0] = 76; b[1] = 1;
  for (let k = 0; k < m; k++) colour(k * n).forEach((v, j) => { b[2 + k * 3 + j] = v; });
  return b;
}

// ---- the mock WLED ----
function mock() {
  const m = { count: 60, map: null, vol: true, fx: 0, colour: () => [0, 0, 0], lv: 0, frames: 0, peek: peekGz() };
  const names = Array.from({ length: 200 }, (_, i) => i === VOL_FX ? "3D Snow" : i ? "Effect " + i : "Solid");
  m.info = () => ({ ver: "17.0.0", vid: 2612200, name: "Mock WLED", brand: "WLED", product: "FOSS", arch: "esp32", core: "v4",
    leds: { count: m.count, pwr: 0, fps: 42, maxpwr: 0, maxseg: 32, seglc: [1], lc: 1, rgbw: false, wv: 0, cct: 0, bootps: 0 },
    str: false, udpport: 21324, live: false, liveseg: -1, lm: "", lip: "", ws: 1, fxcount: names.length, palcount: 71, cpalcount: 0,
    wifi: { bssid: "", rssi: -50, signal: 100, channel: 1 }, fs: { u: 10, t: 1000, pmt: 0 }, ndc: 0, freeheap: 100000, uptime: 100,
    opt: 0, mac: "000000000000", ip: "127.0.0.1", u: {},
    ...(m.vol ? { vol: { peek: "/vol/peek", fx: [VOL_FX, VOL_FX + 1] } } : {}) });
  m.state = () => ({ on: true, bri: 128, transition: 7, ps: -1, pl: -1, lor: 0, mainseg: 0,
    nl: { on: false, dur: 60, mode: 1, tbri: 0, rem: -1 }, udpn: { send: false, recv: true, sgrp: 1, rgrp: 1 },
    seg: [{ id: 0, start: 0, stop: m.count, len: m.count, grp: 1, spc: 0, of: 0, on: true, frz: false, bri: 255, cct: 127, set: 0,
      col: [[255, 160, 0], [0, 0, 0], [0, 0, 0]], fx: m.fx, sx: 128, ix: 128, pal: 0, c1: 128, c2: 128, c3: 16, sel: true,
      rev: false, mi: false, o1: false, o2: false, o3: false, si: 0, m12: 0 }] });
  const send = (res, type, b, extra = {}) => { res.writeHead(200, { "Content-Type": type, "Content-Length": b.length, ...extra }); res.end(b); };
  const json = (res, o) => send(res, "application/json", Buffer.from(JSON.stringify(o)));
  const statics = { "/": "index.htm", "/liveview": "liveview.htm", "/liveview2D": "liveviewws2D.htm" };
  m.server = http.createServer((req, res) => {
    const p = req.url.split("?")[0];
    req.resume();
    req.on("end", () => {
      if (p === "/vol/peek") return send(res, "text/html", m.peek, { "Content-Encoding": "gzip" });
      if (p === "/vol/map") { if (!m.map) { res.writeHead(404); return res.end(); } return send(res, "application/octet-stream", m.map); }
      if (p === "/json/info") return json(res, m.info());
      if (p === "/json/si" || p === "/json" || p === "/json/state") return json(res, req.method === "POST" ? { success: true } : { state: m.state(), info: m.info() });
      if (p === "/json/effects") return json(res, names);
      if (p === "/json/fxdata") return json(res, names.map(() => "!,!;!,!;!;1"));
      if (p === "/json/palettes") return json(res, ["Default"]);
      if (p === "/json/palx") return json(res, { m: 0, p: {} });
      if (p === "/skin.css") return send(res, "text/css", Buffer.alloc(0));
      if (p === "/presets.json") return json(res, { 0: {} });
      const f = statics[p] || p.slice(1);
      if (/^[\w.]+$/.test(f) && fs.existsSync(path.join(DATA, f))) {
        const ext = path.extname(f);
        return send(res, ext === ".js" ? "application/javascript" : ext === ".css" ? "text/css" : "text/html", fs.readFileSync(path.join(DATA, f)));
      }
      res.writeHead(404); res.end();
    });
  });
  // WebSocket: the UI's (ws://<host>/ws) and the peek page's own, if it opens one
  m.route = async (ctx) => ctx.routeWebSocket(/\/ws$/, (ws) => {
    m.sockets = (m.sockets || 0) + 1;
    let timer = null;
    ws.send(JSON.stringify({ state: m.state(), info: m.info() }));
    ws.onMessage((msg) => {
      let o; try { o = JSON.parse(msg); } catch (e) { return; }
      if ("lv" in o) {
        clearInterval(timer); timer = null;
        if (o.lv) { m.lv++; timer = setInterval(() => { ws.send(liveFrame(m.count, m.colour)); m.frames++; }, 40); }
      }
    });
    ws.onClose(() => clearInterval(timer));
  });
  return new Promise((ok) => m.server.listen(0, "127.0.0.1", () => { m.port = m.server.address().port; ok(m); }));
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, ms = 5000) { const t = Date.now(); while (Date.now() - t < ms) { if (await fn()) return true; await sleep(50); } return false; }

// pixels of the peek canvas at the LEDs' screen positions, drawn now
async function sample(frame, leds) {
  return frame.evaluate((leds) => {
    const P = window.__peek, c = document.getElementById("c"), ctx = c.getContext("2d");
    P.draw();
    const img = ctx.getImageData(0, 0, c.width, c.height).data, at = (x, y) => { const o = (Math.round(y) * c.width + Math.round(x)) * 4; return [img[o], img[o + 1], img[o + 2]]; };
    let max = 0;   // the most saturated red anywhere (unlit LEDs are grey)
    for (let i = 0; i < img.length; i += 4) max = Math.max(max, img[i] - Math.max(img[i + 1], img[i + 2]));
    return { px: leds.map((i) => at(P.sx[i], P.sy[i])), sy: leds.map((i) => P.sy[i]), col: leds.map((i) => Array.from(P.col.slice(i * 3, i * 3 + 3))), on: leds.map((i) => P.on[i]), max, n: P.n };
  }, leds);
}

async function testPeek(browser, m) {
  console.log("peek page, 60 LEDs (LED 7 without a position)");
  const ctx = await browser.newContext({ viewport: { width: 600, height: 600 } });
  await m.route(ctx);
  const page = await ctx.newPage();
  const errors = []; page.on("pageerror", (e) => errors.push(String(e)));
  m.count = 60; m.map = makeMap(60, [7]).buf;
  m.colour = (i) => [255, 0, 0];   // all red
  await page.goto(`http://127.0.0.1:${m.port}/vol/peek`);
  check(await until(() => page.evaluate(() => window.__peek && window.__peek.n === 60 && window.__peek.col[0] === 255)), "map decoded (60 LEDs) and colours received");
  let s = await sample(page, [0, 20, 40, 59, 7]);
  check(s.on.join() === "1,1,1,1,0", "status-0 LED not placed");
  check(s.px.slice(0, 4).every((p) => p[0] > 200 && p[1] < 60 && p[2] < 60), `placed LEDs drawn red at their positions ${JSON.stringify(s.px.slice(0, 4))}`);
  check(s.sy[0] - s.sy[3] > 300, `lowest LED near the bottom, highest near the top (y ${s.sy[0].toFixed(0)} vs ${s.sy[3].toFixed(0)})`);
  // one LED at a time
  for (const k of [3, 30, 55]) {
    m.colour = (i) => i === k ? [0, 255, 0] : [0, 0, 0];
    await until(() => page.evaluate((k) => window.__peek.col[k * 3 + 1] === 255 && window.__peek.col[0] === 0, k));
    s = await sample(page, [k, k > 30 ? 0 : 59]);
    check(s.px[0][1] > 200 && s.px[1][1] < 60, `only LED ${k} lit green: ${JSON.stringify(s.px)}`);
  }
  m.colour = (i) => i === 7 ? [255, 0, 0] : [0, 0, 0];
  await until(() => page.evaluate(() => window.__peek.col[21] === 255));
  s = await sample(page, [7]);
  check(s.max < 30, `the LED without a position, lit red, is not drawn (max red excess on the canvas ${s.max})`);
  check(errors.length === 0, "no page errors " + errors.join("; "));
  await ctx.close();

  console.log("peek page, 1500 LEDs (every 2nd LED sent)");
  const ctx2 = await browser.newContext({ viewport: { width: 700, height: 700 } });
  await m.route(ctx2);
  const p2 = await ctx2.newPage();
  m.count = 1500; m.map = makeMap(1500).buf;
  m.colour = (i) => [i & 255, i >> 8, 77];   // LED i -> (i & 255, i >> 8): sent for even i only
  await p2.goto(`http://127.0.0.1:${m.port}/vol/peek`);
  check(await until(() => p2.evaluate(() => window.__peek && window.__peek.n === 1500 && window.__peek.col[2] === 77)), "map decoded (1500 LEDs) and colours received");
  s = await sample(p2, [0, 1, 2, 3, 1000, 1001, 1498, 1499]);
  const want = [[0, 0], [0, 0], [2, 0], [2, 0], [1000 & 255, 3], [1000 & 255, 3], [1498 & 255, 5], [1498 & 255, 5]];
  check(s.col.every((c, j) => c[0] === want[j][0] && c[1] === want[j][1] && c[2] === 77), `frame entry k -> LEDs 2k, 2k+1: ${JSON.stringify(s.col)}`);
  m.colour = (i) => i === 1200 ? [0, 0, 255] : [0, 0, 0];
  await until(() => p2.evaluate(() => window.__peek.col[1200 * 3 + 2] === 255 && window.__peek.col[2] === 0));
  s = await sample(p2, [1200, 1201, 1202, 1199]);
  check(s.col.map((c) => c[2]).join() === "255,255,0,0", `entry 600 colours LEDs 1200 and 1201 only: ${JSON.stringify(s.col)}`);
  check(s.px[0][2] > 200, `LED 1200 drawn blue on the canvas ${JSON.stringify(s.px[0])}`);
  await ctx2.close();

  console.log("peek page, no map");
  const ctx3 = await browser.newContext();
  await m.route(ctx3);
  const p3 = await ctx3.newPage();
  m.map = null;
  await p3.goto(`http://127.0.0.1:${m.port}/vol/peek`);
  check(await until(() => p3.evaluate(() => /No 3D map/.test(document.body.innerText))), "shows 'No 3D map'");
  await ctx3.close();
}

async function testUi(browser, m) {
  console.log("UI (index.js): strip Peek or 3D Peek");
  m.count = 60; m.map = makeMap(60).buf; m.fx = 0; m.vol = true;
  m.colour = (i) => [0, 0, 255];
  const ctx = await browser.newContext({ viewport: { width: 1000, height: 800 } });
  let uiWs = null;
  await ctx.routeWebSocket(/\/ws$/, (ws) => {   // like m.route, remembering the UI's socket to push states
    if (!uiWs) uiWs = ws;
    let timer = null;
    ws.send(JSON.stringify({ state: m.state(), info: m.info() }));
    ws.onMessage((msg) => {
      let o; try { o = JSON.parse(msg); } catch (e) { return; }
      if ("lv" in o) { clearInterval(timer); timer = null; if (o.lv) timer = setInterval(() => ws.send(liveFrame(m.count, m.colour)), 40); }
    });
    ws.onClose(() => clearInterval(timer));
  });
  const page = await ctx.newPage();
  const errors = []; page.on("pageerror", (e) => errors.push(String(e)));
  if (process.env.DEBUG) { page.on("console", (c) => console.log("console:", c.text())); page.on("response", (r) => { if (r.status() >= 400) console.log(r.status(), r.url()); }); }
  await page.goto(`http://127.0.0.1:${m.port}/`);
  check(await until(() => page.evaluate(() => typeof ws !== "undefined" && ws && ws.readyState === 1 && lastinfo && lastinfo.vol), 15000), "UI loaded, WebSocket open, info has vol");
  const view = () => page.evaluate(() => ({
    isLv, lv3D, panel: gId("mlv2D").style.transform, strip: gId("liveview").style.display, stripSrc: gId("liveview").getAttribute("src"),
    src3D: gId("liveview2D") ? gId("liveview2D").getAttribute("src") : null }));
  const push = async (fx, vol = true) => { m.fx = fx; m.vol = vol; uiWs.send(JSON.stringify({ state: m.state(), info: m.info() })); await sleep(300); };

  await page.evaluate(() => toggleLiveview());
  let v = await view();
  check(v.isLv && !v.lv3D && v.strip === "block" && /\/liveview\?ws$/.test(v.stripSrc) && v.panel !== "translateY(0px)", `normal effect: strip Peek ${JSON.stringify(v)}`);

  await push(VOL_FX);
  v = await view();
  check(v.isLv && v.lv3D && v.strip === "none" && /\/vol\/peek$/.test(v.src3D || "") && v.panel === "translateY(0px)", `volumetric effect selected while open: 3D Peek in the panel ${JSON.stringify(v)}`);
  const frame = await until(() => page.frames().some((f) => /\/vol\/peek$/.test(f.url()))) && page.frames().find((f) => /\/vol\/peek$/.test(f.url()));
  check(!!frame && await until(() => frame.evaluate(() => window.__peek && window.__peek.n === 60 && window.__peek.col[2] === 255)), "3D Peek inside the UI: map decoded, live colours (UI's WebSocket reused)");
  if (frame) { const s = await sample(frame, [10, 50]); check(s.px.every((p) => p[2] > 200), `3D Peek points drawn blue ${JSON.stringify(s.px)}`); }

  await push(0);
  v = await view();
  check(v.isLv && !v.lv3D && v.strip === "block" && /\/liveview\?ws$/.test(v.stripSrc) && v.panel === "translateY(100%)", `back to a normal effect: strip Peek ${JSON.stringify(v)}`);

  await page.evaluate(() => toggleLiveview());   // close
  await push(VOL_FX + 1);
  await page.evaluate(() => toggleLiveview());   // open with a volumetric effect selected
  v = await view();
  check(v.lv3D && /\/vol\/peek$/.test(v.src3D || "") && v.panel === "translateY(0px)", `opened with a volumetric effect: 3D Peek ${JSON.stringify(v)}`);
  await page.evaluate(() => toggleInfo());       // Info closes the 3D Peek (same overlay area)
  v = await view();
  check(!v.isLv && v.panel === "translateY(100%)", `Info closes the 3D Peek ${JSON.stringify(v)}`);
  await page.evaluate(() => toggleInfo());

  await push(VOL_FX, false);                     // no map: info has no "vol"
  await page.evaluate(() => toggleLiveview());
  v = await view();
  check(v.isLv && !v.lv3D && v.strip === "block" && v.panel !== "translateY(0px)", `no "vol" in info: strip Peek ${JSON.stringify(v)}`);
  check(errors.length === 0, "no page errors " + errors.join("; "));
  await ctx.close();
}

(async () => {
  const m = await mock();
  const browser = await chromium.launch();
  try {
    await testPeek(browser, m);
    await testUi(browser, m);
  } finally {
    await browser.close();
    m.server.close();
  }
  console.log(failures ? `${failures} check(s) failed` : "all checks passed");
  process.exit(failures ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(1); });
