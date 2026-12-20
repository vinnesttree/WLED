// Test of the phone page's "Download the engine" button, in Chromium (Playwright), with no Python
// beyond tools/embed_assets.py (which bakes the engine's SHA-256 and download addresses into the page).
//
//   node tools/test_engine_download.cjs
//
// A mock WLED without an engine serves the page as the firmware embeds it (vol_assets.h), over plain
// HTTP at a host name that isn't localhost (so the page is not a secure context, as on a phone, and
// checks the SHA-256 with its own JS code). The test serves the page's download addresses itself
// (cdn.jsdelivr.net, raw.githubusercontent.com) and checks, each on a fresh page:
//  1. jsDelivr serves the engine: it is checked, POSTed to WLED (the mock answers the first upload
//     with 507, so the retry runs too) and loaded; the install card goes away;
//  2. jsDelivr unreachable: the page falls back to GitHub and installs from there;
//  3. both serve a damaged file: refused (checksum mismatch), nothing is POSTed;
//  4. both unreachable: refused with the "no internet" message, nothing is POSTed.
// Every other request outside the mock fails the test.
"use strict";
const fs = require("fs");
const path = require("path");
const http = require("http");
const zlib = require("zlib");
const { execFileSync } = require("child_process");
const { chromium } = require("playwright");

const UM = path.resolve(__dirname, "..");
const ENGINE = fs.readFileSync(path.join(UM, "assets", "WLED_volumetric_engine.wasm.gz"));

function pageGz() {
  execFileSync("python3", [path.join(UM, "tools", "embed_assets.py")], { stdio: "ignore" });
  const h = fs.readFileSync(path.join(UM, "vol_assets.h"), "utf8");
  const body = h.slice(h.indexOf("VOL_PAGE_GZ[]")).split("{")[1].split("}")[0];
  return Buffer.from(body.match(/0x[0-9a-f]{2}/g).map((x) => parseInt(x, 16)));
}

function mockWled(port) {
  const m = { page: pageGz(), engine: null, posts: [], attempts: 0 };
  const state = () => ({ n: 50, scan: { on: false, level: 48, level_max: 200, t_ms: 0 }, map: { present: false },
    engine: { present: !!m.engine, bytes: m.engine ? m.engine.length : 0 }, https: { on: false, port: 443, error: "" }, fw: "vol-3" });
  const json = (res, o) => { const b = Buffer.from(JSON.stringify(o)); res.writeHead(200, { "Content-Type": "application/json", "Content-Length": b.length }); res.end(b); };
  m.server = http.createServer((req, res) => {
    const p = req.url.split("?")[0], chunks = [];
    req.on("data", (d) => chunks.push(d));
    req.on("end", () => {
      const body = Buffer.concat(chunks);
      if (req.method === "GET" && p === "/vol") { res.writeHead(200, { "Content-Type": "text/html", "Content-Encoding": "gzip" }); return res.end(m.page); }
      if (req.method === "GET" && p === "/json/info") return json(res, { name: "Mock WLED", leds: { count: 50 } });
      if (req.method === "GET" && p === "/vol/state") return json(res, state());
      if (req.method === "GET" && p === "/vol/engine.wasm") {
        if (!m.engine) { res.writeHead(404); return res.end("not found"); }
        res.writeHead(200, { "Content-Type": "application/wasm", "Content-Encoding": "gzip" });
        return res.end(m.engine);
      }
      if (req.method === "POST" && p === "/vol/engine") {
        if (++m.attempts === 1) { res.writeHead(507, { "Content-Type": "application/json" }); return res.end('{"error":"space"}'); }
        m.engine = body; m.posts.push(body);
        return json(res, state());
      }
      res.writeHead(404); res.end("not found");
    });
  });
  return new Promise((ok) => m.server.listen(port, "0.0.0.0", () => ok(m)));
}

(async () => {
  const fails = [];
  const host = "wled.test", port = 19080 + Math.floor(Math.random() * 1000);
  const mock = await mockWled(port);
  const html = zlib.gunzipSync(mock.page).toString("utf8");
  const urls = (html.match(/engineUrls: "([^"]*)"/) || [])[1] || "";
  if (!/^https:\/\/cdn\.jsdelivr\.net\/gh\/.+@[0-9a-f]{40}\/.+ https:\/\/raw\.githubusercontent\.com\/.+\/[0-9a-f]{40}\/.+$/.test(urls)) {
    console.log("FAIL: no download addresses baked into the page (commit the engine asset first): " + JSON.stringify(urls));
    mock.server.close();
    process.exit(1);
  }
  console.log("download addresses:\n  " + urls.split(" ").join("\n  "));
  const bad = Buffer.from(ENGINE); for (let i = 1000; i < bad.length; i += 4096) bad[i] ^= 0x55;

  const browser = await chromium.launch({ headless: true, args: ["--host-resolver-rules=MAP wled.test 127.0.0.1", "--no-proxy-server"] });
  // serve: {jsdelivr, github}: a Buffer to serve, or null for "unreachable"
  async function run(name, serve, expect) {
    mock.engine = null; mock.posts = []; mock.attempts = 0;
    const ctx = await browser.newContext({ viewport: { width: 412, height: 860 }, isMobile: true, hasTouch: true });
    const external = [], fetched = [];
    await ctx.route(/.*/, (route) => {
      const u = route.request().url();
      if (u.startsWith(`http://${host}:${port}/`) || u.startsWith("blob:") || u.startsWith("data:")) return route.continue();
      const src = u.startsWith("https://cdn.jsdelivr.net/") ? "jsdelivr" : u.startsWith("https://raw.githubusercontent.com/") ? "github" : null;
      if (src && urls.split(" ").includes(u)) {
        fetched.push(src);
        if (!serve[src]) return route.abort("internetdisconnected");
        return route.fulfill({ status: 200, body: serve[src], headers: { "Content-Type": "application/gzip", "Access-Control-Allow-Origin": "*" } });
      }
      external.push(u);
      return route.abort();
    });
    const page = await ctx.newPage();
    const logs = [];
    page.on("pageerror", (e) => logs.push("pageerror: " + e.message));
    const r = {};
    try {
      await page.goto(`http://${host}:${port}/vol`);
      await page.waitForFunction(() => window.__vol.engine === "missing", null, { timeout: 15000 });
      r.secure = await page.evaluate(() => window.isSecureContext);
      r.cardBefore = await page.isVisible("#c0");
      await page.click("#beng");
      await page.waitForFunction(() => /Installed/.test(document.getElementById("engst").textContent) || !document.getElementById("err").classList.contains("h"), null, { timeout: 60000 });
      r.status = await page.textContent("#engst");
      r.err = (await page.isVisible("#err")) ? await page.textContent("#err") : "";
      r.engine = await page.evaluate(() => window.__vol.engine);
      r.cardAfter = await page.isVisible("#c0");
    } catch (e) { r.err = "test error: " + e.message; }
    await ctx.close();
    const f = [];
    if (r.secure !== false) f.push("the page was a secure context (the JS SHA-256 wasn't tested)");
    if (!r.cardBefore) f.push("no install card for the missing engine");
    if (external.length) f.push("external requests: " + external.join(", "));
    if (JSON.stringify(fetched) !== JSON.stringify(expect.fetched)) f.push(`fetched ${JSON.stringify(fetched)}, expected ${JSON.stringify(expect.fetched)}`);
    if (expect.ok) {
      if (r.err || !/Installed/.test(r.status)) f.push("not installed: " + (r.err || r.status));
      if (r.engine !== "ok" || r.cardAfter) f.push(`engine ${r.engine}, card still shown ${r.cardAfter}`);
      if (mock.posts.length !== 1 || !mock.posts[0].equals(ENGINE) || mock.attempts !== 2) f.push(`POSTs ${mock.posts.length} in ${mock.attempts} attempts, equal to the asset: ${!!mock.posts[0] && mock.posts[0].equals(ENGINE)} (expected one, after a 507)`);
    } else {
      if (!expect.err.test(r.err)) f.push("error message: " + JSON.stringify(r.err));
      if (mock.attempts) f.push(`${mock.attempts} POSTs to /vol/engine`);
      if (r.engine === "ok") f.push("engine loaded");
    }
    console.log(`${f.length ? "FAIL" : "ok  "} ${name}: ${r.err || r.status} (fetched ${fetched.join(", ")})`);
    if (f.length) { fails.push(...f.map((x) => name + ": " + x)); logs.forEach((l) => console.log("  " + l)); }
  }
  await run("jsDelivr", { jsdelivr: ENGINE, github: ENGINE }, { ok: true, fetched: ["jsdelivr"] });
  await run("jsDelivr unreachable, GitHub", { jsdelivr: null, github: ENGINE }, { ok: true, fetched: ["jsdelivr", "github"] });
  await run("damaged download", { jsdelivr: bad, github: bad }, { err: /checksum mismatch/, fetched: ["jsdelivr", "github"] });
  await run("offline", { jsdelivr: null, github: null }, { err: /no internet/, fetched: ["jsdelivr", "github"] });
  await browser.close();
  mock.server.close();
  if (fails.length) { console.log("FAIL:\n  " + fails.join("\n  ")); process.exit(1); }
  console.log("PASS");
})();
