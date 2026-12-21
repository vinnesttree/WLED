// The page's VMAP encoder/decoder (web/index.html, between //<vmap> and //</vmap>) against the Python
// reference (phone/treelights/wled_volumetric.py encode_map / decode_map), byte for byte.
//
//   source ~/.venv-tl/bin/activate   # numpy; the treelights package is in usermods/volumetric/phone
//   node usermods/volumetric/tools/test_vmap_js.cjs [--python PYTHON]
//
// Note: encode_map pairs the LEDs' statuses with their positions by list order, not by "i", so for
// a map whose "leds" are listed out of order the page (which goes by "i", like the engine) is
// compared with Python on the same map sorted by "i".
"use strict";
const fs = require("fs");
const path = require("path");
const { execFileSync } = require("child_process");

const UM = path.resolve(__dirname, "..");
const html = fs.readFileSync(path.join(UM, "web", "index.html"), "utf8");
const src = html.slice(html.indexOf("//<vmap>"), html.indexOf("//</vmap>"));
if (!src) throw new Error("no //<vmap> block in index.html");
const VM = new Function(src + "\nreturn VM;")();
const args = process.argv.slice(2);
const PY = args.includes("--python") ? args[args.indexOf("--python") + 1] : "python3";

// ---- maps ----
let seed = 12345;
const rnd = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const STATUSES = ["measured", "single_view", "estimated", "manual", "unknown", "weird"];
function tree(n, o = {}) {
  const H = o.height || 180, leds = [];
  for (let i = 0; i < n; i++) {
    const y = (o.y0 || 0) + H * rnd(), r = (H - y + (o.y0 || 0)) * 0.35 * rnd(), a = 2 * Math.PI * rnd();
    const placed = rnd() > (o.unplaced ?? 0.1);
    leds.push({ i, p: placed ? [r * Math.cos(a) + (o.dx || 0), y, r * Math.sin(a)] : null, status: placed ? STATUSES[Math.floor(rnd() * (o.valid ? 4 : STATUSES.length))] : "unknown" });
  }
  const sh = [], sr = [];
  if (!o.noSurface) for (let k = 0; k <= 10; k++) { sh.push((o.y0 || 0) + H * k / 10 + (o.surfOff || 0)); sr.push(H * 0.4 * (1 - k / 10) + 1); }
  return { leds, surface: { h: sh, r: sr }, units: o.units ?? "cm", tree_height: o.th === undefined ? H : o.th };
}
const ties = () => {   // values whose x 8192 ends in .5 (span exactly 1: LEDs at y 0 and 1)
  const leds = [{ i: 0, p: [0, 0, 0], status: "measured" }, { i: 1, p: [0, 1, 0], status: "measured" }];
  for (let k = -6; k <= 6; k++) leds.push({ i: leds.length, p: [(k + 0.5) / 8192, (Math.abs(k) + 0.5) / 8192, (2 * k + 1.5) / 8192 * (k % 2 ? 1 : -1)], status: "estimated" });
  for (let k = 0; k < 4; k++) leds.push({ i: leds.length, p: [(k + 0.5) / 8192, 0.5, 0], status: "single_view" });   // rs = r, ties too
  leds.push({ i: leds.length, p: [-1, 0.25, 0], status: "measured" }, { i: leds.length + 1, p: [0, 0.75, -1], status: "measured" },
    { i: leds.length + 2, p: [0, 0.5, 1], status: "manual" }, { i: leds.length + 3, p: [1, 0.5, -0.0], status: "manual" });   // u at quarter turns
  return { leds, surface: { h: [], r: [] }, units: "normalised", tree_height: null };
};
const shuffled = (m) => { const l = m.leds.slice(); for (let i = l.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [l[i], l[j]] = [l[j], l[i]]; } return { ...m, leds: l }; };

const cases = [
  ["random 300, surface, cm", tree(300)],
  ["random 500, no surface, metres", tree(500, { noSurface: true, units: "m", height: 1.8 })],
  ["random 400, known statuses only, cm", tree(400, { valid: true })],
  ["random 200, known statuses only, no surface, metres", tree(200, { valid: true, noSurface: true, units: "m", height: 2.1 })],
  ["cm but no tree height", tree(200, { th: null })],
  ["cm, tree height 0", tree(50, { th: 0 })],
  ["negative coordinates (below 0, off-axis)", tree(250, { y0: -120, dx: -30 })],
  ["surface shorter than the tree (interp clamps)", tree(150, { surfOff: 40 })],
  ["half unplaced", tree(400, { unplaced: 0.5 })],
  ["none placed", tree(30, { unplaced: 1.1 })],
  ["one placed (span 1e-9, clamping)", { leds: [{ i: 0, p: [0.3, 2, -0.1], status: "measured" }, { i: 1, p: null, status: "unknown" }], surface: { h: [], r: [] }, units: "cm", tree_height: 100 }],
  ["huge coordinates (clamping)", { leds: [{ i: 0, p: [10, 0, -10], status: "measured" }, { i: 1, p: [-5, 1, 7], status: "estimated" }, { i: 2, p: [0.1, 0.5, 0], status: "measured" }], surface: { h: [0, 1], r: [9, 0] }, units: "cm", tree_height: 1 }],
  ["integer coordinates", { leds: [0, 1, 2, 3, 4].map((i) => ({ i, p: [i - 2, 10 * i, 3 - i], status: "measured" })), surface: { h: [0, 20, 40], r: [10, 5, 1] }, units: "cm", tree_height: 40 }],
  ["quantisation ties", ties()],
];
const shuf = shuffled(tree(300));
cases.push(["listed out of order", shuf, { ...shuf, leds: shuf.leds.slice().sort((a, b) => a.i - b.i) }]);

// ---- the reference ----
const py = `
import sys, json
from treelights.wled_volumetric import encode_map, decode_map
out = []
for m in json.load(sys.stdin):
    b = encode_map(m)
    d = decode_map(b)
    out.append({"hex": b.hex(), "dec": {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in d.items()}})
print(json.dumps(out))
`;
const ref = JSON.parse(execFileSync(PY, ["-c", py], { cwd: path.join(UM, "phone"), input: JSON.stringify(cases.map((c) => c[2] || c[1])), maxBuffer: 1 << 28 }).toString());

// ---- compare ----
const fails = [];
let checked = 0;
cases.forEach(([name, m], k) => {
  const b = VM.enc(m), hex = Buffer.from(b).toString("hex"), r = ref[k];
  if (hex !== r.hex) {
    let i = 0; while (hex[i] === r.hex[i]) i++;
    fails.push(`${name}: bytes differ from byte ${i >> 1} (js ${hex.slice(i & ~1, (i & ~1) + 24)} py ${r.hex.slice(i & ~1, (i & ~1) + 24)})`);
    return;
  }
  // decoding: the page's decoder against decode_map on the same bytes
  const d = VM.dec(b), pd = r.dec;
  for (const f of ["n", "span_cm", "rmax", "center_y", "id", "placed"]) if (d[f] !== pd[f]) fails.push(`${name}: decoded ${f} ${d[f]} != ${pd[f]}`);
  for (const [f, g] of [["x", "x"], ["y", "y"], ["z", "z"], ["rs", "rs"], ["u", "u"], ["st", "status"]])
    if (JSON.stringify(d[f]) !== JSON.stringify(pd[g])) fails.push(`${name}: decoded ${f} differs`);
  // a saved map turned back into a map.json and re-encoded keeps its positions and statuses (when every
  // LED with a position has a known status: others count for the height span but are stored as unplaced)
  const known = m.leds.every((l) => !(l.p && l.p.length) || ["measured", "single_view", "estimated", "manual"].includes(l.status));
  const d2 = VM.dec(VM.enc(VM.toJson(d)));
  for (const f of ["x", "y", "z", "st"]) if (known && d.placed && JSON.stringify(d2[f]) !== JSON.stringify(d[f])) fails.push(`${name}: toJson round trip changes ${f}`);
  if (known && Math.abs(d2.span_cm - d.span_cm) > 1e-3 * d.span_cm) fails.push(`${name}: toJson round trip span_cm ${d2.span_cm} != ${d.span_cm}`);
  checked++;
  console.log(`ok  ${name}: ${b.length} bytes, placed ${d.placed}, span_cm ${d.span_cm.toFixed(2)}, rmax ${d.rmax.toFixed(4)}, center_y ${d.center_y.toFixed(4)}`);
});
// the decoder refuses broken maps
const good = VM.enc(cases[0][1]);
for (const [name, b] of [["bad magic", Uint8Array.from(good, (v, i) => (i === 0 ? 0 : v))], ["truncated", good.slice(0, good.length - 1)],
  ["bad CRC", Uint8Array.from(good, (v, i) => (i === 40 ? v ^ 1 : v))]]) {
  try { VM.dec(b); fails.push(`decoder accepted a map with ${name}`); } catch (e) { console.log(`ok  refuses ${name}: ${e.message}`); }
}
for (const [name, m] of [["a repeated index", { leds: [{ i: 0, p: null, status: "unknown" }, { i: 0, p: null, status: "unknown" }], surface: { h: [], r: [] } }],
  ["an index out of range", { leds: [{ i: 1, p: null, status: "unknown" }], surface: { h: [], r: [] } }]]) {
  try { VM.enc(m); fails.push(`encoder accepted ${name}`); } catch (e) { console.log(`ok  refuses ${name}: ${e.message}`); }
}
if (fails.length) { console.log("FAIL:\n  " + fails.join("\n  ")); process.exit(1); }
console.log(`PASS (${checked} maps byte-identical to wled_volumetric.encode_map)`);
