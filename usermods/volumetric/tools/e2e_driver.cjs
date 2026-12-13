// Drives the phone page in Playwright's Chromium for test_e2e_browser.py, offline.
// node e2e_driver.cjs '<json: {url, video, engine, timeoutS, headless, verbose, fast, screenshot}>'  -> JSON result on the last stdout line.
"use strict";
const { chromium } = require("playwright");

(async () => {
  const a = JSON.parse(process.argv[2]);
  const browser = await chromium.launch({ headless: a.headless !== false, args: ["--autoplay-policy=no-user-gesture-required"] });
  const ctx = await browser.newContext({ viewport: { width: 412, height: 860 }, isMobile: true, hasTouch: true });
  const external = [];
  // Nothing may leave the mock WLED: record and abort every other request.
  await ctx.route(/^https?:\/\/(?!127\.0\.0\.1)/, (route) => { external.push(route.request().url()); return route.abort(); });
  const page = await ctx.newPage();
  const logs = [];
  const log = (s) => { logs.push(s); if (a.verbose) console.error(s); };
  page.on("console", (m) => log("page: " + m.text()));
  page.on("pageerror", (e) => log("pageerror: " + e.message));
  page.on("worker", (w) => w.on("console", (m) => log("worker: " + m.text())));
  const t0 = Date.now();
  let result = {};
  const cardShown = () => page.evaluate(() => !document.getElementById("c0").classList.contains("h"));
  try {
    await page.goto(a.url, { waitUntil: "load" });
    await page.waitForFunction(() => /LEDs/.test(document.getElementById("dev").textContent), null, { timeout: 15000 });
    result.device = await page.textContent("#dev");
    // a first-time device: the page asks for the engine; install it with the button
    await page.waitForFunction(() => window.__vol.engine === "missing", null, { timeout: 15000 });
    result.cardBefore = await cardShown();
    await page.setInputFiles("#feng", a.engine);
    await page.waitForFunction(() => /Installed|Couldn't/.test(document.getElementById("engst").textContent + document.getElementById("err").textContent),
      null, { timeout: 30000 });
    result.install = (await page.textContent("#engst")) || (await page.textContent("#err"));
    result.cardAfter = await cardShown();
    if (a.fast) await page.check("#fast");
    await page.click("#bon");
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
