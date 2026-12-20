// The page's "Saved map" card in Chromium (Playwright), against a mock WLED that stores and serves /vol/map.
//
//   source ~/.venv-tl/bin/activate   # the reference encoder (phone/treelights/wled_volumetric.py)
//   node usermods/volumetric/tools/test_map_browser.cjs [--python PYTHON]
//
// The page is served as the firmware embeds it (vol_assets.h, made by tools/embed_assets.py). The test:
//  1. views the map WLED already has (encoded by wled_volumetric.encode_map) and checks the counts;
//  2. uploads a map.json for another LED count: refused;
//  3. uploads a map.json for this WLED and saves it: the first POST loses its connection (as when WLED
//     closes a keep-alive connection), the page retries, and the stored bytes equal encode_map's;
//  4. flips it upside down, tilts it, saves, and checks the stored map is the flipped one;
//  5. views the saved map again.
"use strict";
const fs = require("fs");
const os = require("os");
const path = require("path");
const http = require("http");
const { execFileSync } = require("child_process");
const { chromium } = require("playwright");

const UM = path.resolve(__dirname, "..");
const args = process.argv.slice(2);
const PY = args.includes("--python") ? args[args.indexOf("--python") + 1] : "python3";
const N = 120;

let seed = 7;
const rnd = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
function tree(n, st) {
  const leds = [];
  for (let i = 0; i < n; i++) {
    const y = 160 * rnd(), r = (160 - y) * 0.35, a = 2 * Math.PI * rnd(), placed = rnd() > 0.1;
    leds.push({ i, p: placed ? [r * Math.cos(a), y, r * Math.sin(a)] : null, status: placed ? st[i % st.length] : "unknown" });
  }
  return { leds, surface: { h: [0, 80, 160], r: [56, 28, 1] }, units: "cm", tree_height: 160, quality: { warnings: [] } };
}
const pyEncode = (maps) => JSON.parse(execFileSync(PY, ["-c", "import sys, json\nfrom treelights.wled_volumetric import encode_map\n" +
  "print(json.dumps([encode_map(m).hex() for m in json.load(sys.stdin)]))"], { cwd: path.join(UM, "phone"), input: JSON.stringify(maps) }).toString())
  .map((h) => Buffer.from(h, "hex"));
function decodeY(b) {
  const n = b.readUInt32LE(8), y = [], st = [];
  for (let i = 0; i < n; i++) { y.push(b.readInt16LE(32 + 12 * i + 2) / 8192); st.push(b[32 + 12 * i + 10]); }
  return { n, y, st, placed: b.readUInt16LE(28), spanCm: b.readFloatLE(12) };
}
function pageGz() {
  execFileSync("python3", [path.join(UM, "tools", "embed_assets.py")], { stdio: "ignore" });
  const h = fs.readFileSync(path.join(UM, "vol_assets.h"), "utf8");
  const body = h.slice(h.indexOf("VOL_PAGE_GZ[]")).split("{")[1].split("}")[0];
  return Buffer.from(body.match(/0x[0-9a-f]{2}/g).map((x) => parseInt(x, 16)));
}

const savedBefore = tree(N, ["measured", "single_view", "estimated", "manual"]);
const upload = tree(N, ["measured", "measured", "estimated"]);
const [vSaved, vUpload] = pyEncode([savedBefore, upload]);

function mockWled(port) {
  const m = { map: vSaved, posts: [], drops: 0, page: pageGz() };
  const state = () => {
    const d = m.map && decodeY(m.map);
    return { n: N, scan: { on: false, level: 48, level_max: 200, t_ms: 0 },
      map: d ? { present: true, n: d.n, id: m.map.readUInt32LE(24), measured: d.st.filter((s) => s === 1).length, placed: d.placed, span_cm: d.spanCm } : { present: false },
      engine: { present: false, bytes: 0 }, https: { on: false, port: 443, error: "" }, fw: "vol-3" };
  };
  const json = (res, o) => { const b = Buffer.from(JSON.stringify(o)); res.writeHead(200, { "Content-Type": "application/json", "Content-Length": b.length }); res.end(b); };
  m.server = http.createServer((req, res) => {
    const p = req.url.split("?")[0], chunks = [];
    req.on("data", (d) => chunks.push(d));
    req.on("end", () => {
      const body = Buffer.concat(chunks);
      if (req.method === "GET" && p === "/vol") { res.writeHead(200, { "Content-Type": "text/html", "Content-Encoding": "gzip" }); return res.end(m.page); }
      if (req.method === "GET" && p === "/json/info") return json(res, { name: "Mock WLED", leds: { count: N } });
      if (req.method === "GET" && p === "/vol/state") return json(res, state());
      if (req.method === "GET" && p === "/vol/map") {
        if (!m.map) { res.writeHead(404); return res.end(); }
        res.writeHead(200, { "Content-Type": "application/octet-stream", "Content-Length": m.map.length, "Cache-Control": "no-cache" });
        return res.end(m.map);
      }
      if (req.method === "POST" && p === "/vol/map") {
        if (m.drops === 0) { m.drops++; return req.socket.destroy(); }   // a lost connection: the page retries
        if (body.slice(0, 4).toString() !== "VMAP" || body.readUInt32LE(8) !== N) { res.writeHead(400); return res.end('{"error":"map"}'); }
        m.map = body; m.posts.push(body);
        return json(res, state());
      }
      res.writeHead(404); res.end("not found");
    });
  });
  return new Promise((ok) => m.server.listen(port, "127.0.0.1", () => ok(m)));
}

(async () => {
  const fails = [], check = (c, msg) => { if (!c) fails.push(msg); };
  const port = 19080 + Math.floor(Math.random() * 1000), mock = await mockWled(port);
  const tmp = fs.mkdtempSync(path.join(os.tmpdir(), "volmap-"));
  fs.writeFileSync(path.join(tmp, "map.json"), JSON.stringify(upload));
  fs.writeFileSync(path.join(tmp, "other.json"), JSON.stringify(tree(N + 5, ["measured"])));
  const browser = await chromium.launch({ headless: true, args: ["--no-proxy-server"] });
  const page = await (await browser.newContext({ viewport: { width: 412, height: 860 }, isMobile: true, hasTouch: true })).newPage();
  const logs = [];
  page.on("console", (m) => logs.push("page: " + m.text()));
  page.on("pageerror", (e) => logs.push("pageerror: " + e.message));
  const mv = () => page.evaluate(() => window.__vol.mv);
  const msg = () => page.textContent("#mmsg");
  try {
    await page.goto(`http://127.0.0.1:${port}/vol`);
    // 1. the saved map
    await page.waitForFunction(() => !document.getElementById("bview").classList.contains("h"), null, { timeout: 15000 });
    console.log("status:", await page.textContent("#mst"));
    await page.click("#bview");
    await page.waitForFunction(() => window.__vol.mv, null, { timeout: 10000 });
    let v = await mv(), d = decodeY(vSaved);
    console.log("viewed:", JSON.stringify(v), "|", (await page.textContent("#mk")).replace(/\s+/g, " "));
    check(v.n === N && v.placed === d.placed && v.src === "The saved map" && !v.dirty, "the saved map's view: " + JSON.stringify(v));
    check(JSON.stringify(v.counts) === JSON.stringify([0, 1, 2, 3, 4].map((s) => d.st.filter((x) => x === s).length)), "counts by status " + JSON.stringify(v.counts));
    check(await page.isDisabled("#bmsave"), "Save enabled for the unchanged saved map");
    check(/cm/.test(await page.textContent("#mk")), "the height (span_cm) isn't shown");
    // 2. a map.json for another LED count
    await page.setInputFiles("#fmap", path.join(tmp, "other.json"));
    await page.waitForFunction(() => /LEDs/.test(document.getElementById("mmsg").textContent), null, { timeout: 5000 });
    console.log("other LED count:", await msg());
    check(/125 LEDs.*120 LEDs/.test(await msg()), "a map for another LED count wasn't refused");
    // 3. upload and save
    await page.setInputFiles("#fmap", path.join(tmp, "map.json"));
    await page.waitForFunction(() => window.__vol.mv && window.__vol.mv.src === "From map.json", null, { timeout: 5000 });
    v = await mv();
    check(v.dirty && !(await page.isDisabled("#bmsave")), "the uploaded map can't be saved");
    await page.click("#bmsave");
    await page.waitForFunction(() => window.__vol.mvSaved || /failed/.test(document.getElementById("mmsg").textContent), null, { timeout: 10000 });
    console.log("save:", await msg(), "| connections dropped:", mock.drops, "| maps stored:", mock.posts.length);
    check(mock.posts.length === 1 && mock.drops === 1, "the save didn't retry once after the lost connection");
    check(mock.posts[0] && mock.posts[0].equals(vUpload), "the uploaded map as saved differs from wled_volumetric.encode_map");
    check(/WLED has a saved map: 120 LEDs/.test(await page.textContent("#mst")), "the status line didn't update");
    // 4. flip, tilt, save
    await page.click("#bflip");
    await page.click("#mv [data-r='1,5']");
    await page.click("#mv [data-r='1,-5']");
    await page.click("#bmsave");
    await page.waitForFunction(() => window.__vol.mv && !window.__vol.mv.dirty, null, { timeout: 10000 });
    check(mock.posts.length === 2, "the flipped map wasn't saved");
    if (mock.posts.length === 2) {
      const a = decodeY(mock.posts[0]), b = decodeY(mock.posts[1]);
      let err = 0;
      for (let i = 0; i < N; i++) if (a.st[i]) err = Math.max(err, Math.abs(b.y[i] - (1 - a.y[i])));
      console.log(`flipped: max |y' - (1 - y)| = ${err.toFixed(5)}, placed ${b.placed}, span_cm ${a.spanCm.toFixed(2)} -> ${b.spanCm.toFixed(2)}`);
      check(err < 2e-3 && b.placed === a.placed && JSON.stringify(a.st) === JSON.stringify(b.st), "the saved map isn't the flipped one");
    }
    // 5. view the saved map again
    await page.click("#bview");
    await page.waitForFunction(() => window.__vol.mv.src === "The saved map" && !window.__vol.mv.dirty, null, { timeout: 10000 });
    await page.click("#mv [data-r='0,5']");   // a saved map without its map.json can be turned too
    v = await mv();
    check(v.dirty && v.placed === decodeY(vUpload).placed, "turning the saved map: " + JSON.stringify(v));
    await page.screenshot({ path: path.join(tmp, "map.png"), fullPage: true });
    console.log("screenshot:", path.join(tmp, "map.png"));
  } catch (e) { fails.push("error: " + (e && e.message || e)); }
  await browser.close();
  mock.server.close();
  if (logs.some((l) => /pageerror/.test(l))) fails.push("page errors");
  if (fails.length) { console.log(logs.slice(-20).join("\n")); console.log("FAIL:\n  " + fails.join("\n  ")); process.exit(1); }
  console.log("PASS");
})();
