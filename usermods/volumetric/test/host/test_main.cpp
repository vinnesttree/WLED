// Host tests for the volumetric usermod's portable core (vol_core.h). See README.md.
#include "../../vol_core.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace volcore;

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; std::printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static std::string REF;
static std::vector<uint8_t> readFile(const std::string& p) {
  std::ifstream f(p, std::ios::binary);
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// ---------------------------------------------------------------------------------------------
static void testCrc() {
  CHECK(crc32("123456789", 9) == 0xCBF43926u, "crc32 check value");
  CHECK(crc32("6789", 4, crc32("12345", 5)) == 0xCBF43926u, "running crc");
}

static void testCodes() {
  for (int n : {1, 600, 2048}) {
    std::ifstream f(REF + "/codes_" + std::to_string(n) + ".txt");
    std::string line;
    int i = 0, bad = 0;
    while (std::getline(f, line)) {
      uint16_t c = ledCode(i);
      for (int b = 0; b < 16; b++) if ((int)((c >> b) & 1) != line[b] - '0') bad++;
      i++;
    }
    CHECK(i == n, "code table rows %d vs %d", i, n);
    CHECK(bad == 0, "code table n=%d: %d bit mismatches", n, bad);
  }
}

static void testDims() {
  std::ifstream f(REF + "/dims.txt");
  int bad = 0;
  for (int lv = 0; lv < 256; lv++) { int d; f >> d; if (dimLevel(lv) != d) bad++; }
  CHECK(bad == 0, "dim level mismatches %d", bad);
}

static void testFrames() {
  std::ifstream f(REF + "/frames.txt");
  std::string line;
  int lines = 0, bad = 0;
  std::map<std::pair<int, int>, int> slots;
  while (std::getline(f, line)) {
    std::istringstream is(line);
    int n, lv, k;
    is >> n >> lv >> k;
    for (int i = 0; i < n; i++) {
      int r, g, b;
      is >> r >> g >> b;
      int eg = slotGreen((uint8_t)k, (uint8_t)lv, ledCode(i));
      if (r != 0 || b != 0 || g != eg) bad++;
    }
    slots[{n, lv}]++;
    lines++;
  }
  CHECK(lines == 8 * 36, "frame lines %d", lines);
  for (auto& kv : slots) CHECK(kv.second == 36, "slots for n=%d lv=%d: %d", kv.first.first, kv.first.second, kv.second);
  CHECK(bad == 0, "frame_for_slot mismatches: %d LEDs", bad);
  // slot timing
  CHECK(slotOfMs(0) == 0 && slotOfMs(199) == 0 && slotOfMs(200) == 1 && slotOfMs(7199) == 35 && slotOfMs(7200) == 0, "slots");
}

// ---------------------------------------------------------------------------------------------
static void testMap() {
  std::vector<uint8_t> blob = readFile(REF + "/map.bin");
  std::ifstream f(REF + "/map_expected.txt");
  unsigned n; uint32_t id; double rmax, cy, span; unsigned placed, measured;
  f >> n >> id >> rmax >> cy >> span >> placed >> measured;
  MapInfo mi;
  const char* err = validateMap(blob.data(), blob.size(), mi);
  CHECK(err == nullptr, "map valid: %s", err ? err : "");
  CHECK(mi.n == n && mi.id == id, "n/id %u %u", mi.n, mi.id);
  CHECK(std::fabs(mi.rmax - rmax) < 1e-6 && std::fabs(mi.centerY - cy) < 1e-6 && std::fabs(mi.spanCm - span) < 1e-4, "globals");
  CHECK(mi.placed == placed && mi.measured == measured && mi.placedHdr == placed, "counts %u %u", mi.placed, mi.measured);
  std::vector<uint8_t> block(GeomArrays::bytesFor(n));
  GeomArrays g;
  g.carve(block.data(), n);
  decodeMap(blob.data() + MAP_HDR, mi, g);
  int bad = 0, badQ = 0, badU = 0;
  double maxQ = 0;
  for (unsigned i = 0; i < n; i++) {
    double x, y, z, rs, u, x0, y0, z0, rs0; int st;
    f >> x >> y >> z >> rs >> u >> st >> x0 >> y0 >> z0 >> rs0;
    if (g.x[i] != (float)x || g.y[i] != (float)y || g.z[i] != (float)z || g.rs[i] != (float)rs || g.u[i] != (float)u || g.status[i] != st) bad++;
    if (st) {
      double q = std::max({std::fabs(g.x[i] - x0), std::fabs(g.y[i] - y0), std::fabs(g.z[i] - z0), std::fabs(g.rs[i] - rs0)});
      maxQ = std::max(maxQ, q);
      if (q > 0.5 / 8192 + 1e-6) badQ++;
      double th = std::atan2(-z0, x0) / (2 * M_PI);
      th -= std::floor(th);
      double du = std::fabs(g.u[i] - th);
      du = std::min(du, 1 - du);
      if (du > 1.0 / 65536 + 1e-6) badU++;
    } else if (g.x[i] != 0 || g.y[i] != 0 || g.z[i] != 0) bad++;
  }
  CHECK(bad == 0, "decoded records differ: %d", bad);
  CHECK(badQ == 0, "quantisation error too large: %d (max %g)", badQ, maxQ);
  CHECK(badU == 0, "angle u mismatches: %d", badU);
  volfx::Geom gm = g.geom();
  CHECK(gm.n == n && gm.x == g.x && gm.status == g.status && gm.rmax == g.rmax, "geom view");

  // round trip: re-encode the decoded values and compare bytes
  int rt = 0;
  for (unsigned i = 0; i < n; i++) {
    const uint8_t* r = blob.data() + MAP_HDR + i * MAP_REC;
    if (rdi16(r) != (int16_t)std::lround(g.x[i] * 8192) || rdi16(r + 2) != (int16_t)std::lround(g.y[i] * 8192) ||
        rdi16(r + 4) != (int16_t)std::lround(g.z[i] * 8192) || rdi16(r + 6) != (int16_t)std::lround(g.rs[i] * 8192) ||
        rd16(r + 8) != (uint16_t)std::lround(g.u[i] * 65536) || r[10] != g.status[i]) rt++;
  }
  CHECK(rt == 0, "re-encode mismatches %d", rt);

  // rejections
  auto bad_ = [&](std::vector<uint8_t> b, const char* what) {
    MapInfo m;
    const char* e = validateMap(b.data(), b.size(), m);
    CHECK(e != nullptr, "accepted bad map (%s)", what);
  };
  auto fixCrc = [](std::vector<uint8_t>& b) { wr32(b.data() + 24, crc32(b.data() + 32, b.size() - 32)); };
  { auto b = blob; b[0] = 'X'; bad_(b, "magic"); }
  { auto b = blob; wr16(b.data() + 4, 2); bad_(b, "version"); }
  { auto b = blob; b.pop_back(); bad_(b, "truncated"); }
  { auto b = blob; b.push_back(0); bad_(b, "extra byte"); }
  { auto b = blob; b[32 + 5] ^= 1; bad_(b, "crc"); }
  { auto b = blob; b[32 + 12 * 3 + 10] = 7; fixCrc(b); bad_(b, "status"); }
  { auto b = blob; float nanv = NAN; uint32_t u; memcpy(&u, &nanv, 4); wr32(b.data() + 16, u); bad_(b, "nan rmax"); }
  { auto b = blob; float inf = INFINITY; uint32_t u; memcpy(&u, &inf, 4); wr32(b.data() + 12, u); bad_(b, "inf span"); }
  { std::vector<uint8_t> b(32 + 3000 * 12, 0); memcpy(b.data(), blob.data(), 32); wr32(b.data() + 8, 3000); fixCrc(b); bad_(b, "n>2048"); }
  { std::vector<uint8_t> b(blob.begin(), blob.begin() + 32); wr32(b.data() + 8, 0); fixCrc(b); bad_(b, "n=0"); }
  bad_(std::vector<uint8_t>(10, 0), "short");
  // the largest map is accepted
  { std::vector<uint8_t> b(32 + 2048 * 12, 0); memcpy(b.data(), blob.data(), 32); wr32(b.data() + 8, 2048); fixCrc(b);
    MapInfo m; CHECK(validateMap(b.data(), b.size(), m) == nullptr && m.n == 2048 && m.placed == 0, "2048-LED map"); }
}

static void testSynthetic() {
  const uint16_t n = 500;
  std::vector<uint8_t> block(GeomArrays::bytesFor(n));
  GeomArrays g; g.carve(block.data(), n);
  syntheticGeom(g);
  int bad = 0;
  for (int i = 0; i < n; i++) {
    double s = i / double(n - 1);
    double r = std::hypot(g.x[i], g.z[i]);
    double th = std::atan2(-g.z[i], g.x[i]) / (2 * M_PI); th -= std::floor(th);
    double fu = 12 * s - std::floor(12 * s);
    double du = std::fabs(th - g.u[i]); du = std::min(du, 1 - du);
    double dfu = std::fabs(fu - g.u[i]); dfu = std::min(dfu, 1 - dfu);
    if (std::fabs(g.y[i] - s) > 1e-6 || std::fabs(r - 0.35 * (1 - s)) > 1e-5 || std::fabs(g.rs[i] - r) > 1e-5 ||
        (r > 1e-4 && du > 1e-4) || dfu > 1e-4 || g.status[i] != 1) bad++;
  }
  CHECK(bad == 0, "synthetic cone mismatches %d", bad);
  CHECK(g.rmax == 0.35f && g.centerY == 0.5f, "synthetic globals");
}

// ---------------------------------------------------------------------------------------------
// loop rendering
struct MemStore : FrameStore {
  std::vector<uint8_t> d; size_t fb;
  MemStore(size_t frames, size_t fb_) : d(frames * fb_, 0), fb(fb_) {}
  bool writeFrame(uint32_t s, const uint8_t* p) override { if ((s + 1) * fb > d.size()) return false; memcpy(&d[s * fb], p, fb); return true; }
  bool readFrame(uint32_t s, uint8_t* p) override { if ((s + 1) * fb > d.size()) return false; memcpy(p, &d[s * fb], fb); return true; }
  const uint8_t* at(uint32_t s) const { return &d[s * fb]; }
};

// stateful test effect: phases integrate dt (so a wrong dt or non-increasing T shows up)
class SineFx : public volfx::Effect {
 public:
  uint16_t len = 0; std::vector<double> ph, fr; double lastT = -1; int nonIncreasing = 0; int dtErrors = 0;
  void setup(const volfx::Geom&, uint16_t, uint16_t l, const volfx::Params&, const volfx::Palette&, uint32_t) override {
    len = l; ph.assign(l * 3, 0); fr.resize(l * 3);
    for (int i = 0; i < l * 3; i++) fr[i] = 0.13 + 0.0517 * (i % 7) + 0.011 * std::sqrt((double)i);
  }
  void render(float T, float dt, float* out) override {
    if (lastT >= 0) { if (!(T > lastT)) nonIncreasing++; if (std::fabs((T - lastT) - dt) > 1e-4) dtErrors++; }
    else if (T != 0 || dt != 0) nonIncreasing++;
    lastT = T;
    for (int i = 0; i < len * 3; i++) { ph[i] += dt * fr[i]; out[i] = (float)(0.5 + 0.5 * std::sin(2 * M_PI * ph[i] + i)); }
  }
};

static void renderAll(const LoopPlan& p, volfx::Effect& fx, uint16_t len, MemStore& st, const uint8_t* black = nullptr) {
  std::vector<float> f(len * 3); std::vector<uint8_t> cur(len * 3), tmp(len * 3);
  LoopRenderer r; r.begin(p, &fx, len, f.data(), cur.data(), tmp.data(), black);
  int res, steps = 0;
  while ((res = r.step(st)) == 0) steps++;
  CHECK(res == 1 && r.done() == p.storedFrames() && steps + 1 == (int)p.storedFrames(), "render completed");
}

static void testLoop() {
  const uint16_t len = 50;
  volfx::Geom g{}; volfx::Params prm{}; volfx::Palette pal{};
  LoopPlan p = planLoop(0, 1.0f, len * 3, 100u << 20, 25);
  CHECK(p.ok && p.loopMs == 20000 && p.F == 500 && p.FX == 38 && p.fps == 25, "plan 20 s: F=%u FX=%u L=%u", p.F, p.FX, p.loopMs);

  SineFx fx; fx.setup(g, 0, len, prm, pal, 1);
  MemStore st(p.storedFrames(), len * 3);
  renderAll(p, fx, len, st);
  CHECK(fx.nonIncreasing == 0 && fx.dtErrors == 0, "T strictly increasing from 0, dt consistent (%d %d)", fx.nonIncreasing, fx.dtErrors);

  // raw (un-blended) frames of the same render
  SineFx raw; raw.setup(g, 0, len, prm, pal, 1);
  std::vector<std::vector<uint8_t>> R(p.storedFrames(), std::vector<uint8_t>(len * 3));
  { std::vector<float> f(len * 3); float last = 0;
    for (uint32_t j = 0; j < p.storedFrames(); j++) { float T = p.rate * p.tOf(j); raw.render(T, j ? T - last : 0, f.data()); last = T;
      for (int i = 0; i < len * 3; i++) R[j][i] = toU8(f[i]); } }

  // identical to the raw render outside the tail
  int diff = 0;
  for (uint32_t s = 0; s < p.F; s++) diff += memcmp(st.at(s), R[s].data(), len * 3) != 0;
  CHECK(diff == 0, "frames outside the tail differ from the raw render: %d", diff);
  // tail = blend of R(j) and R(j-F)
  int tailBad = 0;
  for (uint32_t j = p.F; j < p.storedFrames(); j++) {
    uint32_t k = j - p.F;
    for (int i = 0; i < len * 3; i++) {
      double w = double(k) / p.FX;
      double e = (1 - w) * R[j][i] + w * R[k][i];
      if (std::fabs(st.at(j)[i] - e) > 0.5 + 1e-9) tailBad++;
    }
  }
  CHECK(tailBad == 0, "tail blend errors %d", tailBad);

  // continuity at the wrap of the played loop (played p = stored p + FX)
  auto played = [&](uint32_t q) { return st.at(storedIndex(q, p.FX)); };
  int maxStep = 0; double meanStep = 0;
  for (uint32_t q = 0; q + 1 < p.F; q++) {
    int m = 0;
    for (int i = 0; i < len * 3; i++) { int d = std::abs(played(q + 1)[i] - played(q)[i]); m = std::max(m, d); meanStep += d; }
    maxStep = std::max(maxStep, m);
  }
  meanStep /= double(p.F - 1) * len * 3;
  int wrap = 0; double wrapMean = 0;
  for (int i = 0; i < len * 3; i++) { int d = std::abs(played(0)[i] - played(p.F - 1)[i]); wrap = std::max(wrap, d); wrapMean += d; }
  wrapMean /= len * 3;
  int rawJump = 0; double rawJumpMean = 0;   // what a hard cut at L would look like
  for (int i = 0; i < len * 3; i++) { int d = std::abs(R[p.FX][i] - R[p.F + p.FX - 1][i]); rawJump = std::max(rawJump, d); rawJumpMean += d; }
  rawJumpMean /= len * 3;
  std::printf("  loop: max step %d (mean %.2f), wrap step %d (mean %.2f), hard cut would be %d (mean %.2f)\n",
              maxStep, meanStep, wrap, wrapMean, rawJump, rawJumpMean);
  CHECK(wrap <= maxStep + 255 / (int)p.FX + 1, "wrap discontinuity %d > %d", wrap, maxStep + 255 / (int)p.FX + 1);
  CHECK(wrapMean <= 2 * meanStep + 1, "wrap mean step %.2f vs %.2f", wrapMean, meanStep);
  CHECK(rawJumpMean > 10 * wrapMean, "test effect is not accidentally periodic");

  // black mask
  { std::vector<uint8_t> black(len, 0); black[3] = black[10] = 1;
    SineFx f2; f2.setup(g, 0, len, prm, pal, 1);
    MemStore s2(p.storedFrames(), len * 3); renderAll(p, f2, len, s2, black.data());
    int nz = 0; for (uint32_t s = 0; s < p.storedFrames(); s++) for (int c = 0; c < 3; c++) nz += s2.at(s)[9 + c] + s2.at(s)[30 + c];
    CHECK(nz == 0, "masked LEDs not black"); }

  // playback position / interpolation
  { PlayPos q = playPos(0, p.loopMs, p.F); CHECK(q.a == 0 && q.b == 1 && q.frac == 0, "pos 0"); }
  { PlayPos q = playPos(p.loopMs * 3 + 40 * 7, p.loopMs, p.F); CHECK(q.a == 7 && q.frac == 0, "pos frame 7: %u %u", q.a, q.frac); }
  { PlayPos q = playPos(40 * 7 + 20, p.loopMs, p.F); CHECK(q.a == 7 && q.frac == 128, "pos mid: %u %u", q.a, q.frac); }
  { PlayPos q = playPos(p.loopMs - 1, p.loopMs, p.F); CHECK(q.a == p.F - 1 && q.b == 0, "pos end wraps"); }
  CHECK(lerp8(10, 200, 0) == 10 && lerp8(0, 255, 128) == 128 && lerp8(200, 200, 77) == 200, "lerp8");
  // interpolated playback is continuous at the wrap too: just before loopMs -> just after
  { PlayPos a = playPos(p.loopMs - 1, p.loopMs, p.F), b = playPos(p.loopMs, p.loopMs, p.F);
    int m = 0;
    for (int i = 0; i < len * 3; i++) {
      int va = lerp8(played(a.a)[i], played(a.b)[i], a.frac), vb = lerp8(played(b.a)[i], played(b.b)[i], b.frac);
      m = std::max(m, std::abs(va - vb));
    }
    CHECK(m <= 2, "interpolated wrap jump %d", m); }
}

static void testPlan() {
  // whole periods
  for (float rate : {1.0f, 0.7f, 2.3f, 0.11f}) {
    LoopPlan p = planLoop(2.0f, rate, 300, 100u << 20, 25);
    double Ps = 2.0 / rate, L = p.loopMs / 1000.0, k = L / Ps;
    CHECK(p.ok && std::fabs(k - std::round(k)) < 2e-3 && L >= 4 - 1e-3 && L <= 20 + Ps / 2 + 1e-3, "periodic rate %g: L=%g k=%g", rate, L, k);
  }
  // budget: 600 LEDs, 768 KB
  { LoopPlan p = planLoop(0, 1, 1800, 768 * 1024 - CACHE_HDR, 25);
    CHECK(p.ok && p.fps == 25 && (uint64_t)p.storedFrames() * 1800 <= 768 * 1024 - CACHE_HDR && p.loopMs > 15000, "600 LEDs: L=%u F=%u", p.loopMs, p.F); }
  // 2048 LEDs, 768 KB: drops to 15 fps
  { LoopPlan p = planLoop(0, 1, 6144, 768 * 1024 - CACHE_HDR, 25);
    CHECK(p.ok && p.fps == 15 && (uint64_t)p.storedFrames() * 6144 <= 768 * 1024 && p.loopMs >= 4000, "2048 LEDs: fps=%u L=%u", p.fps, p.loopMs); }
  // too small
  { LoopPlan p = planLoop(0, 1, 6144, 200 * 1024, 25); CHECK(!p.ok, "tiny budget rejected"); }
  // one cycle (planCycle): exactly one period, no crossfade tail
  { LoopPlan p = planCycle(1.f / 0.3f, 1.f, 1800, 1u << 30, 25);
    CHECK(p.ok && p.FX == 0 && p.loopMs == 3333 && p.F == 83 && p.fps == 25, "cycle 3.33 s: L=%u F=%u FX=%u", p.loopMs, p.F, p.FX); }
  { LoopPlan p = planCycle(1.f / 0.3f, 1.f, 1800, 83 * 1800 - 1, 25);   // 25 fps doesn't fit: 15
    CHECK(p.ok && p.fps == 15 && p.F == 50, "cycle at 15 fps: F=%u fps=%u", p.F, p.fps); }
  { LoopPlan p = planCycle(1.f / 0.3f, 1.f, 1800, 83 * 1800 - 1, 25, 25); CHECK(!p.ok, "cycle without fps drop rejected"); }
  { LoopPlan p = planCycle(0, 1.f, 1800, 1u << 30, 25); CHECK(!p.ok, "no period: no cycle"); }
  { LoopPlan p = planCycle(1.f / 0.3f, 1.f, 1800, 1u << 30, 25, 15, CYCLE_FPS);
    CHECK(p.ok && p.fps == 50 && p.F == 167, "cycle at 50 fps when it fits: F=%u fps=%u", p.F, p.fps); }
  { LoopPlan p = planCycle(1.f / 0.3f, 1.f, 1800, 167 * 1800 - 1, 25, 15, CYCLE_FPS);
    CHECK(p.ok && p.fps == 25 && p.F == 83, "cycle back to 25 fps: F=%u fps=%u", p.F, p.fps); }
  { LoopPlan p = planCycle(2.f, 9.03f, 1800, 1u << 30, 25); CHECK(p.ok && p.F == 6 && p.loopMs == 221, "short cycle: F=%u L=%u", p.F, p.loopMs); }
  { CacheHeader h; h.key.len = 10; h.F = 83; h.FX = 0; h.loopMs = 3333; h.fps = 25; uint8_t b[CACHE_HDR]; h.encode(b);
    CacheHeader d; CHECK(d.decode(b) && d.FX == 0 && d.fileBytes() == CACHE_HDR + 83u * 30, "header with FX 0"); }
  // short loops: tail = L/4
  { LoopPlan p = planLoop(0, 1, 100, 100 * 5 * 25, 25); CHECK(p.ok && p.storedFrames() <= 125 && p.loopMs >= 4000, "short: L=%u F=%u FX=%u", p.loopMs, p.F, p.FX);
    double L = p.loopMs / 1000.0; double X = std::min(1.5, L / 4);
    CHECK(std::fabs(p.FX - X * p.F / L) <= 1, "tail: F=%u FX=%u", p.F, p.FX); }
  { LoopPlan p = planLoop(0, 1, 100, 100 * 5 * 15, 15);   // 15 fps only: L = 4 s, tail L/4
    CHECK(p.ok && p.loopMs == 4000 && p.F == 60 && p.FX == 15, "L/4 tail: L=%u F=%u FX=%u", p.loopMs, p.F, p.FX); }
}

static void testCacheHeader() {
  CacheKey k; k.fx = 3; k.speed = 128; k.intensity = 7; k.c1 = 1; k.c2 = 2; k.c3 = 31; k.checks = 5; k.palId = 9; k.palBlend = 1;
  k.fpsPref = 25; k.palCrc = 0xDEADBEEF; k.col[0] = 0xFF0000; k.col[1] = 0x00FF00; k.col[2] = 0x123456; k.mapId = 0xA5A5A5A5;
  k.layoutCrc = 77; k.fxCrc = 0x1234; k.start = 10; k.len = 600;
  CacheHeader h; h.key = k; h.F = 500; h.FX = 38; h.loopMs = 20000; h.fps = 25;
  uint8_t b[CACHE_HDR]; h.encode(b);
  CacheHeader d; CHECK(d.decode(b) && d.key == k && d.F == 500 && d.FX == 38 && d.loopMs == 20000 && d.fps == 25, "header round trip");
  CHECK(d.fileBytes() == CACHE_HDR + 538u * 1800u, "file size");
  CacheKey k2 = k; k2.col[2] ^= 1; CHECK(k2 != k && k2.crc() != k.crc(), "key sensitive to colours");
  CacheKey k3 = k; k3.mapId = 1; CHECK(k3 != k, "key sensitive to map id");
  CacheKey k4 = k; k4.palCrc++; CHECK(k4 != k, "key sensitive to palette");
  b[0] = 'X'; CHECK(!d.decode(b), "bad magic rejected");
}

// ---------------------------------------------------------------------------------------------
// ABL: simulate WLED's integer arithmetic (BusDigital::estimateCurrent, BusManager::applyABL,
// BusDigital::applyBriLimit, BusManager::initializeABL) for a frame with every LED at (0, g, 0)
static bool ablLimits(const std::vector<AblBus>& bs, uint32_t gmax, uint32_t esp, uint8_t busBri, uint32_t L) {
  uint32_t g = outLevel(L, busBri);
  std::vector<uint32_t> tot(bs.size());
  uint32_t sum = 0;
  for (size_t i = 0; i < bs.size(); i++) {
    const AblBus& b = bs[i];
    if (!b.abl) continue;
    uint32_t colorSum = b.len * g;   // r+g+b(+w) per pixel = g
    uint32_t mA = b.mAPerLed;
    if (mA == 255) { colorSum = b.len * g * 3; mA = 12; }   // max(r,g,b) * 3
    uint32_t units = b.channels >= 5 ? 5 * 255 : b.channels == 4 ? 4 * 255 : 3 * 255;
    tot[i] = (uint32_t)(((uint64_t)colorSum * mA) / units) + b.len;
    sum += tot[i];
  }
  if (gmax > 0) {
    uint32_t globalMax = gmax > esp ? gmax - esp : 1;
    return sum > globalMax;
  }
  size_t n = 0;
  for (auto& b : bs) if (b.abl && b.mAPerLed > 0 && b.maxMa > 0) n++;
  if (!n) return false;
  uint32_t share = esp / n;
  for (size_t i = 0; i < bs.size(); i++) {
    const AblBus& b = bs[i];
    if (!(b.abl && b.mAPerLed > 0 && b.maxMa > 0)) continue;
    uint32_t lim = b.maxMa > share ? b.maxMa - share : b.maxMa;
    if (lim < b.len) lim = b.len;
    if (lim > b.len) { if (tot[i] > lim) return true; }
    else return true;
  }
  return false;
}

static void testAbl() {
  struct Case { std::vector<AblBus> b; uint32_t gmax; uint8_t bri; };
  std::vector<Case> cases = {
    {{{600, 55, 0, 3, true}}, 5000, 255},
    {{{600, 55, 0, 3, true}}, 850, 255},
    {{{2048, 55, 0, 3, true}}, 10000, 255},
    {{{300, 55, 0, 3, true}, {300, 35, 0, 4, true}}, 3000, 255},
    {{{600, 255, 0, 3, true}}, 2000, 255},               // WS2815 model
    {{{600, 55, 0, 3, true}}, 5000, 127},                // brightness factor 50 %
    {{{300, 55, 1500, 3, true}, {300, 55, 4000, 3, true}}, 0, 255},   // per-bus limits
    {{{300, 55, 300, 3, true}}, 0, 255},                 // per-bus limit below standby
    {{{100, 55, 0, 3, true}}, 50000, 255},               // never limited
    {{{600, 0, 0, 3, true}}, 5000, 255},                 // no LED current set
  };
  for (size_t c = 0; c < cases.size(); c++) {
    auto& cs = cases[c];
    uint8_t cap = ablLevelCap(cs.b.data(), cs.b.size(), true, cs.gmax, 120, cs.bri);
    bool okCap = cap == 1 || !ablLimits(cs.b, cs.gmax, 120, cs.bri, cap);
    bool tight = cap == 255 || ablLimits(cs.b, cs.gmax, 120, cs.bri, cap + 1u);
    CHECK(okCap && tight, "ABL case %zu: cap %u (limited at cap: %d, at cap+1: %d)", c, cap,
          (int)ablLimits(cs.b, cs.gmax, 120, cs.bri, cap), (int)ablLimits(cs.b, cs.gmax, 120, cs.bri, cap + 1u));
    std::printf("  ABL case %zu: level_max %u\n", c, cap);
  }
  AblBus b{600, 55, 0, 3, true};
  CHECK(ablLevelCap(&b, 1, false, 850, 120, 255) == 255, "ABL off");
}

// ---------------------------------------------------------------------------------------------
#ifdef VOL_WITH_FX
// the real effects (fx/, agent C) through the loop renderer: integration smoke test
static void testRealEffects() {
  const uint16_t len = 300;
  std::vector<uint8_t> block(GeomArrays::bytesFor(len));
  GeomArrays g; g.carve(block.data(), len); syntheticGeom(g);
  volfx::Params prm{}; prm.speed = 128; prm.intensity = 128; prm.c1 = prm.c2 = prm.c3 = 128;
  prm.colors[0] = {255, 0, 0}; prm.colors[1] = {0, 255, 0}; prm.colors[2] = {0, 0, 255};
  volfx::Palette pal; for (int i = 0; i < 256; i++) pal.lut[i] = {(uint8_t)i, (uint8_t)(255 - i), 128};
  CHECK(volfx::N_EFFECTS >= 1 && volfx::N_EFFECTS <= 26, "N_EFFECTS %u", volfx::N_EFFECTS);
  for (uint8_t k = 0; k < volfx::N_EFFECTS; k++) {
    const volfx::Info& in = volfx::EFFECTS[k];
    CHECK(in.meta && std::strncmp(in.meta, "3D ", 3) == 0, "effect %u name", k);
    volfx::Effect* fx = in.create();
    CHECK(fx != nullptr, "create %u", k);
    if (!fx) continue;
    const volfx::Geom gv = g.geom();   // must outlive the effect (effects keep a pointer to it)
    fx->setup(gv, 0, len, prm, pal, 1234);
    LoopPlan p = planLoop(fx->period(), volfx::rate(prm.speed), len * 3, 200u * 1024, 25, 6.0f);
    CHECK(p.ok, "plan %u", k);
    MemStore st(p.storedFrames(), len * 3);
    auto t0 = std::chrono::steady_clock::now();
    renderAll(p, *fx, len, st);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    uint64_t sum = 0; for (uint8_t v : st.d) sum += v;
    const char* nm = in.meta; int nl = 0; while (nm[nl] && nm[nl] != '@') nl++;
    std::printf("  %-26.*s period %6.2f  L %5.2f s  F %3u  %6.3f ms/frame (host)  mean %5.1f\n", nl, nm, fx->period(),
                p.loopMs / 1000.0, p.F, ms / p.storedFrames(), double(sum) / st.d.size());
    delete fx;
  }
  // one cycle of each periodic effect: every played frame is the effect at that time, and the
  // wrap from the last frame to the first is no bigger a step than the others
  for (uint8_t k = 0; k < volfx::N_EFFECTS; k++) {
    const volfx::Info& in = volfx::EFFECTS[k];
    const volfx::Geom gv = g.geom();
    volfx::Effect* fx = in.create();
    volfx::Effect* raw = in.create();
    fx->setup(gv, 0, len, prm, pal, 1234); raw->setup(gv, 0, len, prm, pal, 1234);
    const float rate = volfx::rate(prm.speed);
    LoopPlan p = planCycle(fx->period(), rate, len * 3, 1u << 30, 25);
    if (!p.ok) { delete fx; delete raw; continue; }
    MemStore st(p.storedFrames(), len * 3);
    renderAll(p, *fx, len, st);
    std::vector<float> o(len * 3);
    double worst = 0, step = 0, wrap = 0;
    for (uint32_t a = 0; a < p.F; a++) {
      raw->render(rate * p.tOf(a), a ? rate * (p.tOf(a) - p.tOf(a - 1)) : 0.f, o.data());
      double d = 0; for (size_t i = 0; i < len * 3u; i++) d = std::max(d, std::fabs(double(st.at(a)[i]) - toU8(o[i])));
      worst = std::max(worst, d);
      const uint8_t* nx = st.at((a + 1) % p.F);
      double s2 = 0; for (size_t i = 0; i < len * 3u; i++) s2 += std::fabs(double(nx[i]) - st.at(a)[i]);
      if (a + 1 == p.F) wrap = s2; else step = std::max(step, s2);
    }
    const char* nm = in.meta; int nl = 0; while (nm[nl] && nm[nl] != '@') nl++;
    CHECK(worst <= 1.0, "%.*s: one-cycle frame off by %.0f", nl, nm, worst);
    CHECK(wrap <= 1.05 * step + len * 3, "%.*s: seam step %.0f vs largest step %.0f", nl, nm, wrap, step);
    std::printf("  %-26.*s one cycle: L %5.2f s  F %3u  seam step %8.0f  largest step %8.0f\n", nl, nm, p.loopMs / 1000.0, p.F, wrap, step);
    delete fx; delete raw;
  }
}
#endif

int main(int argc, char** argv) {
  REF = argc > 1 ? argv[1] : "ref";
  testCrc();
  testCodes();
  testDims();
  testFrames();
  testMap();
  testSynthetic();
  testPlan();
  testLoop();
  testCacheHeader();
  testAbl();
#ifdef VOL_WITH_FX
  testRealEffects();
#endif
  std::printf("%d checks, %d failed\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
