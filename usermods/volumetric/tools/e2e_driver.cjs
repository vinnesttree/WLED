// Drives the phone page in Playwright's Chromium for test_e2e_browser.py.
// node e2e_driver.cjs '<json: {url, video, pyodideDir, timeoutS, headless, verbose, screenshot}>'  -> JSON result on the last stdout line.
"use strict";
const fs = require("fs");
const path = require("path");
const { chromium } = require("playwright");

const PYODIDE = "https://cdn.jsdelivr.net/pyodide/v314.0.8/full/";

(async () => {
  const a = JSON.parse(process.argv[2]);
  const browser = await chromium.launch({ headless: a.headless !== false, args: ["--autoplay-policy=no-user-gesture-required"] });
  const ctx = await browser.newContext({ viewport: { width: 412, height: 860 }, isMobile: true, hasTouch: true });
  const external = [];
  // Pyodide from a local copy if given, else from the CDN; nothing else may leave the mock WLED
  // (other attempts are recorded and aborted).
  await ctx.route(/^https?:\/\/(?!127\.0\.0\.1)/, (route) => {
    const u = route.request().url();
    if (u.startsWith(PYODIDE)) {
      if (!a.pyodideDir) return route.continue();
      const f = path.join(a.pyodideDir, path.basename(new URL(u).pathname));
      if (fs.existsSync(f)) {
        const ct = f.endsWith(".wasm") ? "application/wasm" : /\.m?js$/.test(f) ? "text/javascript" :
          f.endsWith(".json") ? "application/json" : "application/octet-stream";
        return route.fulfill({ path: f, headers: { "content-type": ct, "access-control-allow-origin": "*" } });
      }
    }
    external.push(u);
    return route.abort();
  });
  const page = await ctx.newPage();
  const logs = [];
  const log = (s) => { logs.push(s); if (a.verbose) console.error(s); };
  page.on("console", (m) => log("page: " + m.text()));
  page.on("pageerror", (e) => log("pageerror: " + e.message));
  page.on("worker", (w) => w.on("console", (m) => log("worker: " + m.text())));
  const t0 = Date.now();
  let result = {};
  try {
    await page.goto(a.url, { waitUntil: "load" });
    await page.waitForFunction(() => /LEDs/.test(document.getElementById("dev").textContent), null, { timeout: 15000 });
    result.device = await page.textContent("#dev");
    await page.click("#bon");  // start the pattern (also starts loading the engine)
    await page.waitForFunction(() => /Pattern on/.test(document.getElementById("pst").textContent), null, { timeout: 10000 });
    await page.setInputFiles("#fpick", a.video);
    let lastTxt = "";
    const deadline = Date.now() + a.timeoutS * 1000;
    for (;;) {
      const s = await page.evaluate(() => ({ phase: window.__vol.phase, err: window.__vol.error, txt: document.getElementById("ptxt").textContent }));
      if (s.txt !== lastTxt) { log(`[${((Date.now() - t0) / 1000).toFixed(0)} s] ${s.txt}`); lastTxt = s.txt; }
      if (s.phase === "done" || s.phase === "error") break;
      if (Date.now() > deadline) throw new Error("timeout in phase " + s.phase);
      await page.waitForTimeout(1000);
    }
    const st = await page.evaluate(() => ({ phase: window.__vol.phase, error: window.__vol.error, T: window.__vol.T, summary: window.__vol.summary,
      engine: document.getElementById("eng").textContent, pwarn: document.getElementById("pwarn").textContent,
      frames: document.getElementById("pk").textContent, result: document.getElementById("rk").textContent,
      warnings: document.getElementById("rwarn").textContent }));
    Object.assign(result, st);
    if (st.phase === "done") {
      await page.click("#bsave");
      await page.waitForFunction(() => window.__vol.saved || /failed/.test(document.getElementById("rmsg").textContent), null, { timeout: 15000 });
      result.saveMsg = await page.textContent("#rmsg");
      if (a.screenshot) await page.screenshot({ path: a.screenshot, fullPage: true });
    }
  } catch (e) {
    result.error = String(e && e.message || e);
  }
  result.wall_s = (Date.now() - t0) / 1000;
  result.external = external;
  result.logs = logs.slice(-60);
  await browser.close();
  console.log(JSON.stringify(result));
})();
