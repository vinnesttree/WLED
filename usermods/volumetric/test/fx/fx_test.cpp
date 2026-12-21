// Host test for the volumetric effects (usermods/volumetric/fx): compares every case of ref.bin
// (written by make_ref.py from the TreeLights Python effects) frame by frame, checks determinism,
// period() and the metadata table, and measures render time per LED.
//
//   fx_test REF.bin [--frames-only]
#include "../../fx/vol_fx.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace volfx;

namespace {

struct Reader {
  std::vector<uint8_t> d;
  size_t p = 0;
  bool ok = true;
  template <class T> T get() { T v{}; if (p + sizeof(T) > d.size()) { ok = false; return v; } memcpy(&v, &d[p], sizeof(T)); p += sizeof(T); return v; }
  void bytes(void* dst, size_t n) { if (p + n > d.size()) { ok = false; return; } memcpy(dst, &d[p], n); p += n; }
};

struct GeomData {
  std::vector<float> x, y, z, rs, u;
  std::vector<uint8_t> st;
  Geom g{};
  void read(Reader& r) {
    uint32_t n = r.get<uint32_t>();
    float rmax = r.get<float>(), cy = r.get<float>();
    for (auto* a : {&x, &y, &z, &rs, &u}) { a->resize(n); r.bytes(a->data(), n * 4); }
    st.resize(n);
    r.bytes(st.data(), n);
    g = Geom{(uint16_t)n, x.data(), y.data(), z.data(), rs.data(), u.data(), st.data(), rmax, cy};
  }
};

struct Case {
  std::string name;
  Params p{};
  uint32_t seed = 0;
  Palette pal{};
  std::vector<float> T, dt;
  uint32_t every = 1;
  std::vector<std::vector<float>> refs;
};

const Info* findEffect(const std::string& name) {
  for (int i = 0; i < N_EFFECTS; i++) {
    const char* m = EFFECTS[i].meta;
    size_t l = strcspn(m, "@");
    if (name.size() == l && strncmp(m, name.c_str(), l) == 0) return &EFFECTS[i];
  }
  return nullptr;
}

// Random/stateful effects: compared exactly as well (same RNG on both sides), but a float vs
// double difference may flip a random decision late in the run; for these the statistical check
// decides if the exact comparison fails.
bool isRandom(const std::string& n) {
  return n == "3D Ripples" || n == "3D Snowfall" || n == "3D Fireworks" || n == "3D Bouncing Balls" || n == "3D Explosions";
}

double frameMean(const float* a, size_t n) { double s = 0; for (size_t i = 0; i < n; i++) s += (double)a[i]; return s / (double)n; }

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s ref.bin\n", argv[0]); return 2; }
  Reader r;
  {
    FILE* f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    r.d.resize((size_t)sz);
    if (fread(r.d.data(), 1, (size_t)sz, f) != (size_t)sz) { fclose(f); return 2; }
    fclose(f);
  }
  char magic[4];
  r.bytes(magic, 4);
  if (memcmp(magic, "VFXR", 4) || r.get<uint32_t>() != 1) { fprintf(stderr, "bad ref file\n"); return 2; }
  GeomData geo, big;
  geo.read(r);
  big.read(r);
  uint32_t ncases = r.get<uint32_t>();
  const uint16_t n = geo.g.n;
  int failures = 0;

  // --- metadata table
  printf("Effects: %d\n", N_EFFECTS);
  if (N_EFFECTS > 26) { printf("FAIL: more than 26 effects\n"); failures++; }
  for (int i = 0; i < N_EFFECTS; i++) {
    if (strncmp(EFFECTS[i].meta, "3D ", 3) != 0 || !strchr(EFFECTS[i].meta, '@')) { printf("FAIL: bad meta %s\n", EFFECTS[i].meta); failures++; }
  }
  printf("rate(0)=%.4f rate(128)=%.4f rate(255)=%.4f\n", (double)rate(0), (double)rate(128), (double)rate(255));
  if (std::fabs(rate(128) - 1.f) > 1e-6f || std::fabs(rate(255) - std::pow(2.f, 127.f / 40.f)) > 1e-4f) { printf("FAIL: rate\n"); failures++; }

  printf("\n%-22s %3s %3s %3s %3s %3s  %8s %9s %8s  %s\n", "effect", "sx", "ix", "c1", "c2", "c3", "max|d|*255", "%>2/255", "mean d", "result");
  std::vector<float> out((size_t)n * 3), out2((size_t)n * 3);
  std::vector<bool> tested(N_EFFECTS, false);
  for (uint32_t ci = 0; ci < ncases && r.ok; ci++) {
    Case c;
    char nm[49] = {0};
    r.bytes(nm, 48);
    c.name = nm;
    c.p.speed = r.get<uint8_t>(); c.p.intensity = r.get<uint8_t>(); c.p.c1 = r.get<uint8_t>();
    c.p.c2 = r.get<uint8_t>(); c.p.c3 = r.get<uint8_t>();
    for (auto& col : c.p.colors) { col.r = r.get<uint8_t>(); col.g = r.get<uint8_t>(); col.b = r.get<uint8_t>(); }
    c.seed = r.get<uint32_t>();
    for (auto& e : c.pal.lut) { e.r = r.get<uint8_t>(); e.g = r.get<uint8_t>(); e.b = r.get<uint8_t>(); }
    uint32_t nf = r.get<uint32_t>();
    c.every = r.get<uint32_t>();
    c.T.resize(nf); c.dt.resize(nf);
    r.bytes(c.T.data(), nf * 4);
    r.bytes(c.dt.data(), nf * 4);
    uint32_t nref = (nf + c.every - 1) / c.every;
    c.refs.resize(nref);
    for (auto& f : c.refs) { f.resize((size_t)n * 3); r.bytes(f.data(), (size_t)n * 12); }
    if (!r.ok) { fprintf(stderr, "truncated ref file\n"); return 2; }

    const Info* info = findEffect(c.name);
    if (!info) { printf("FAIL: %s not ported\n", c.name.c_str()); failures++; continue; }
    tested[info - EFFECTS] = true;

    // render the sequence, compare at the reference frames
    Effect* e = info->create();
    e->setup(geo.g, 0, n, c.p, c.pal, c.seed);
    // the same effect on a sub-segment must give the matching slice of the full render
    const uint16_t segFirst = 100, segLen = 300;
    Effect* es = info->create();
    es->setup(geo.g, segFirst, segLen, c.p, c.pal, c.seed);
    std::vector<float> outSeg((size_t)segLen * 3);
    double segMax = 0;
    double maxd = 0, sumd = 0;
    size_t over = 0, cnt = 0;
    double meanC = 0, meanP = 0;
    size_t nonblackC = 0, nonblackP = 0;
    int firstBad = -1;
    for (uint32_t k = 0; k < nf; k++) {
      e->render(c.T[k], c.dt[k], out.data());
      es->render(c.T[k], c.dt[k], outSeg.data());
      for (size_t i = 0; i < outSeg.size(); i++)
        segMax = std::max(segMax, (double)std::fabs(outSeg[i] - out[(size_t)segFirst * 3 + i]));
      for (size_t i = 0; i < out.size(); i++) {
        float v = out[i];
        if (!(v >= 0.f && v <= 1.f + 1e-6f)) { printf("FAIL: %s out of range %g\n", c.name.c_str(), (double)v); failures++; break; }
      }
      if (info->needsMap)
        for (uint16_t i = 0; i < n; i++) if (!geo.g.status[i]) out[3 * i] = out[3 * i + 1] = out[3 * i + 2] = 0.f;
      if (k % c.every) continue;
      const std::vector<float>& ref = c.refs[k / c.every];
      size_t overHere = 0;
      for (size_t i = 0; i < out.size(); i++) {
        // reference values are float 0..1; both are compared after x255 (no gamma), as WLED stores them
        double d = std::fabs((double)out[i] - (double)ref[i]) * 255.0;
        maxd = std::max(maxd, d);
        sumd += d;
        cnt++;
        if (d > 2.0) { over++; overHere++; }
      }
      if (overHere && firstBad < 0) firstBad = (int)k;
      meanC += frameMean(out.data(), out.size());
      meanP += frameMean(ref.data(), ref.size());
      for (uint16_t i = 0; i < n; i++) {
        nonblackC += (out[3 * i] + out[3 * i + 1] + out[3 * i + 2]) > 0.02f;
        nonblackP += (ref[3 * i] + ref[3 * i + 1] + ref[3 * i + 2]) > 0.02f;
      }
    }
    float per = e->period();
    delete e;
    delete es;
    if (segMax > 1e-6) { printf("FAIL: %s sub-segment differs from the full render by %g\n", c.name.c_str(), segMax); failures++; }
    double frac = 100.0 * (double)over / (double)cnt;
    meanC /= nref; meanP /= nref;
    // determinism: same seed -> identical frames
    bool det = true;
    {
      Effect* a = info->create();
      Effect* b = info->create();
      a->setup(geo.g, 0, n, c.p, c.pal, c.seed);
      b->setup(geo.g, 0, n, c.p, c.pal, c.seed);
      for (uint32_t k = 0; k < nf; k++) {
        a->render(c.T[k], c.dt[k], out.data());
        b->render(c.T[k], c.dt[k], out2.data());
        if (memcmp(out.data(), out2.data(), out.size() * 4)) { det = false; break; }
      }
      delete a; delete b;
    }
    // exact: <= 0.1% of values off by more than 2/255 (float vs double at hard edges)
    bool exactOk = frac <= 0.1;
    const char* res;
    bool ok;
    if (isRandom(c.name)) {
      bool statOk = meanC > 0.01 && std::fabs(meanC - meanP) <= 0.25 * meanP + 0.01 &&
                    nonblackC > 0 && std::fabs((double)nonblackC - (double)nonblackP) <= 0.3 * (double)nonblackP + 10;
      ok = det && (exactOk || statOk);
      res = !det ? "FAIL (not deterministic)" : exactOk ? "ok (exact)" : statOk ? "ok (statistical)" : "FAIL";
    } else {
      ok = det && exactOk;
      res = !det ? "FAIL (not deterministic)" : exactOk ? "ok" : "FAIL";
    }
    if (!ok) failures++;
    printf("%-22s %3d %3d %3d %3d %3d  %8.2f %8.3f%% %8.4f  %s", c.name.c_str(), c.p.speed, c.p.intensity, c.p.c1, c.p.c2,
           c.p.c3, maxd, frac, sumd / (double)cnt, res);
    if (isRandom(c.name)) printf("  [mean C++ %.4f / Py %.4f, lit %zu / %zu]", meanC, meanP, nonblackC, nonblackP);
    if (firstBad >= 0) printf("  first frame >2/255: %d", firstBad);
    if (per > 0) printf("  period %.4f", (double)per);
    printf("\n");
  }
  for (int i = 0; i < N_EFFECTS; i++)
    if (!tested[i]) { printf("FAIL: no reference for %s\n", EFFECTS[i].meta); failures++; }

  // --- period(): frames one period apart must match
  printf("\nPeriod check (frame at T vs T + period, default sliders):\n");
  for (int i = 0; i < N_EFFECTS; i++) {
    Effect* e = EFFECTS[i].create();
    Params p{128, 128, 128, 128, 0, false, false, false, {{255, 160, 0}, {12, 24, 48}, {40, 0, 255}}};
    // defaults from the metadata string
    const char* d = strrchr(EFFECTS[i].meta, ';');
    for (const char* s = d; s && *s; s++) {
      int v;
      if (sscanf(s, ";ix=%d", &v) == 1 || sscanf(s, ",ix=%d", &v) == 1) p.intensity = (uint8_t)v;
      if (sscanf(s, ",c1=%d", &v) == 1) p.c1 = (uint8_t)v;
      if (sscanf(s, ",c2=%d", &v) == 1) p.c2 = (uint8_t)v;
    }
    Palette pal;
    for (int k = 0; k < 256; k++) pal.lut[k] = Rgb{(uint8_t)k, (uint8_t)(255 - k), (uint8_t)(k * 7)};
    e->setup(geo.g, 0, n, p, pal, 1);
    float per = e->period();
    if (per > 0) {
      e->render(3.f, 0.f, out.data());
      e->render(3.f + per, per, out2.data());
      double md = 0;
      for (size_t k = 0; k < out.size(); k++) md = std::max(md, (double)std::fabs(out[k] - out2[k]) * 255.0);
      bool ok = md <= 2.0;
      if (!ok) failures++;
      printf("  %-22.*s period %8.4f  max|d|*255 %.3f  %s\n", (int)strcspn(EFFECTS[i].meta, "@"), EFFECTS[i].meta, (double)per, md, ok ? "ok" : "FAIL");
    }
    delete e;
  }

  // --- robustness: maps with no placed LED and with a single LED (no crash, finite, in range)
  {
    bool ok = true;
    for (int variant = 0; variant < 2; variant++) {
      const uint16_t m = variant ? 1 : 40;
      std::vector<float> zx(m, 0.f), zy(m, variant ? 0.f : 0.3f), zz(m, 0.f), zr(m, 0.f), zu(m, 0.f);
      std::vector<uint8_t> zs(m, variant ? 1 : 0);
      Geom eg{m, zx.data(), zy.data(), zz.data(), zr.data(), zu.data(), zs.data(), 0.f, 0.f};
      std::vector<float> o((size_t)m * 3);
      for (int i = 0; i < N_EFFECTS; i++) {
        Params p{255, 255, 255, 255, 255, false, false, false, {{255, 160, 0}, {12, 24, 48}, {40, 0, 255}}};
        Palette pal;
        for (int k = 0; k < 256; k++) pal.lut[k] = Rgb{(uint8_t)k, 0, 0};
        Effect* e = EFFECTS[i].create();
        e->setup(eg, 0, m, p, pal, 3);
        for (int k = 0; k < 200; k++) {
          e->render(k * 0.3f, k ? 0.3f : 0.f, o.data());
          for (float v : o) if (!(v >= 0.f && v <= 1.f + 1e-6f)) { if (ok) printf("  bad value %g: %.20s variant %d frame %d\n", (double)v, EFFECTS[i].meta, variant, k); ok = false; }
        }
        delete e;
      }
    }
    printf("\nEmpty / one-LED maps: %s\n", ok ? "ok" : "FAIL");
    if (!ok) failures++;
  }

  // --- timing on the 2048-LED map
  printf("\nRender time on the host (%d LEDs, default sliders, 250 frames):\n", big.g.n);
  std::vector<float> ob((size_t)big.g.n * 3);
  for (int i = 0; i < N_EFFECTS; i++) {
    Params p{128, 128, 128, 128, 0, false, false, false, {{255, 160, 0}, {12, 24, 48}, {40, 0, 255}}};
    const char* d = strrchr(EFFECTS[i].meta, ';');
    for (const char* s = d; s && *s; s++) {
      int v;
      if (sscanf(s, ";ix=%d", &v) == 1 || sscanf(s, ",ix=%d", &v) == 1) p.intensity = (uint8_t)v;
      if (sscanf(s, ",c1=%d", &v) == 1) p.c1 = (uint8_t)v;
      if (sscanf(s, ",c2=%d", &v) == 1) p.c2 = (uint8_t)v;
      if (sscanf(s, ";sx=%d", &v) == 1) p.speed = (uint8_t)v;
    }
    Palette pal;
    for (int k = 0; k < 256; k++) pal.lut[k] = Rgb{(uint8_t)k, (uint8_t)(255 - k), (uint8_t)(k * 7)};
    Effect* e = EFFECTS[i].create();
    e->setup(big.g, 0, big.g.n, p, pal, 7);
    const int frames = 250;
    float dt = rate(p.speed) / 25.f;
    // warm up 2 s (stateful effects fill up), then time
    float T = 0;
    for (int k = 0; k < 50; k++) { e->render(T, k ? dt : 0.f, ob.data()); T += dt; }
    auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < frames; k++) { e->render(T, dt, ob.data()); T += dt; }
    auto t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>(t1 - t0).count() / frames / big.g.n;
    printf("  %-22.*s %7.1f ns/LED/frame\n", (int)strcspn(EFFECTS[i].meta, "@"), EFFECTS[i].meta, ns);
    delete e;
  }

  printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
