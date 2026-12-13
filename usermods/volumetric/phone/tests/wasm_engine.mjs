// Runs the scan engine's WebAssembly build (native/wasm/engine.wasm) under Node for test_engine.py.
//   node wasm_engine.mjs engine.wasm process in.bin out_prefix   (frames' blobs -> map: out_prefix.{map.json,summary.json,vmap})
//   node wasm_engine.mjs engine.wasm blobs frame.raw W H out.f32  (one frame's green channel -> blob rows)
// in.bin: u32 n_leds, u32 width, u32 height, u32 frames, f64 height_cm, then per frame: f64 t, u32 k, k*6 f32.
import fs from "fs";

const [wasmPath, cmd, ...rest] = process.argv.slice(2);
const dec = new TextDecoder();
let E = null;
const progress = [];
const { instance } = await WebAssembly.instantiate(fs.readFileSync(wasmPath), {
  env: { vs_progress: (stage, frac, p, n) => progress.push([stage, frac, dec.decode(new Uint8Array(E.memory.buffer, p, n))]) },
});
E = instance.exports;
const out = (k) => new Uint8Array(E.memory.buffer, E.vs_out_ptr(k), E.vs_out_len(k)).slice();

if (cmd === "blobs") {
  const [framePath, W, H, outPath] = rest;
  const g = fs.readFileSync(framePath);
  const p = E.vs_alloc(g.length);
  new Uint8Array(E.memory.buffer, p, g.length).set(g);
  const k = E.vs_blobs(p, +W, +H);
  fs.writeFileSync(outPath, out(0).subarray(0, 24 * k));
} else if (cmd === "process") {
  const [inPath, prefix] = rest;
  const b = fs.readFileSync(inPath);
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  const n = dv.getUint32(0, true), w = dv.getUint32(4, true), h = dv.getUint32(8, true), nf = dv.getUint32(12, true);
  const hcm = dv.getFloat64(16, true);
  if (E.vs_start(n) < 0) throw new Error(dec.decode(out(3)));
  let o = 24;
  for (let f = 0; f < nf; f++) {
    const t = dv.getFloat64(o, true), k = dv.getUint32(o + 8, true);
    o += 12;
    const bytes = 24 * k, p = E.vs_alloc(Math.max(4, bytes));
    new Uint8Array(E.memory.buffer, p, bytes).set(b.subarray(o, o + bytes));
    if (E.vs_add_blobs(t, p, k, w, h) < 0) throw new Error(dec.decode(out(3)));
    E.vs_free(p, Math.max(4, bytes));
    o += bytes;
  }
  if (E.vs_process(hcm) < 0) {
    fs.writeFileSync(prefix + ".error", out(3));
  } else {
    fs.writeFileSync(prefix + ".map.json", out(0));
    fs.writeFileSync(prefix + ".summary.json", out(1));
    fs.writeFileSync(prefix + ".vmap", out(2));
  }
  fs.writeFileSync(prefix + ".progress.json", JSON.stringify(progress));
}
