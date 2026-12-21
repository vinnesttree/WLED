// Surface patterns (TreeLights effects/surface.py), effects after Matt Parker's tree
// (effects/gift.py) and the test animations (effects/base.py: StatusColors, SweepTest).
#include "vol_fx_base.h"
#include <algorithm>
#include <new>

namespace volfx {
namespace detail {

// =============================================================================================
// Surface patterns. v = normalised height (P y), u = angle / 2 pi.

class CandyStripes : public SurfaceBase {
 public:
  void render(float T, float, float* out) override {
    const float n = (float)(1 + p_.intensity * 16 / 256);
    const float twist = (s1 - 0.5f) * 8.f;
    const float off = T * 0.3f;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      pal(n * (U[i] + twist * Y[i]) - off, o);
    }
    depthFade(out);
  }
  float period() const override { return 1.f / 0.3f; }
};

class Waves : public SurfaceBase {
 public:
  void render(float T, float, float* out) override {
    const float n = 0.5f + 8.f * sI;
    const float k = (float)(1 + p_.c2 * 8 / 256);
    const float amp = 1.2f * s1;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      pal(n * Y[i] + amp * fsin(TAU_F * k * U[i] - T * 2.f) - T * 0.2f, o);
    }
    depthFade(out);
  }
};

class PolkaDots : public SurfaceBase {
  static const int MAXROWS = 24;   // v <= 1, spacing >= 0.05: rows 0..20
  float sp_ = 0.1f;
  int cnt_[MAXROWS];
  float invCnt_[MAXROWS];
  void onSetup() override {
    SurfaceBase::onSetup();
    sp_ = 0.05f + 0.2f * s1;
    // mean circumference of each row over the placed LEDs of the whole map (row_circ)
    float tot[MAXROWS];
    int num[MAXROWS];
    for (int r = 0; r < MAXROWS; r++) { tot[r] = 0.f; num[r] = 0; }
    for (int i = 0; i < g_->n; i++) {
      if (!g_->status[i]) continue;
      int r = rowOf(g_->y[i]);
      tot[r] += circ(g_->rs[i]);
      num[r]++;
    }
    for (int r = 0; r < MAXROWS; r++) {
      float mean = num[r] ? tot[r] / (float)num[r] : circMid_;
      int c = iround(mean / sp_);
      cnt_[r] = c < 1 ? 1 : c;
      invCnt_[r] = 1.f / (float)cnt_[r];
    }
  }
  int rowOf(float v) const {
    int r = iround(v / sp_);
    return r < 0 ? 0 : (r >= MAXROWS ? MAXROWS - 1 : r);
  }
  static float hash01(int a, int b) {
    uint32_t h = (uint32_t)a * 0x8DA6B343u + (uint32_t)b * 0xD8163841u;
    h ^= h >> 13;
    h *= 0x5BD1E995u;
    h ^= h >> 15;
    return (float)h * (1.f / 4294967295.f);
  }

 public:
  void render(float T, float, float* out) override {
    const float radius = sp_ * 0.5f * (0.25f + 0.75f * sI);
    const float inv = 1.f / (0.3f * radius);
    const float off = T * 0.04f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float v = Y[i];
      int row = rowOf(v);
      int cnt = cnt_[row];
      float uu = (U[i] - off) * (float)cnt - 0.5f * (float)(row & 1);
      int j = iround(uu);
      float du = (uu - (float)j) * invCnt_[row] * circ(RS[i]);
      float dv = v - (float)row * sp_;
      float d = sqrtf(du * du + dv * dv);
      float a = clamp01((radius - d) * inv);
      if (a <= 0.f) { setBg(o); continue; }
      pal(hash01(row, imod(j, cnt)), c);
      overBg(o, a, c);
    }
    depthFade(out);
  }
  float period() const override { return 25.f; }
};

class Garland : public SurfaceBase {
 public:
  void render(float T, float, float* out) override {
    const float turns = 1.f + 7.f * s1;
    const float gg = (float)(1 + p_.c2 * 4 / 256);
    const float invgt = 1.f / (gg * turns);
    const float invw = 1.f / (0.008f + 0.06f * sI);
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float sv = Y[i] * turns + U[i];
      float phase = sv * gg - T * 0.25f;
      float d = (frac(phase + 0.5f) - 0.5f) * invgt;
      float a = clamp01(1.f - fabs_(d) * invw);
      if (a <= 0.f) { setBg(o); continue; }
      pal(0.5f * sv - T * 0.1f, c);
      overBg(o, a, c);
    }
    depthFade(out);
  }
  float period() const override { return 20.f; }
};

class Marble : public SurfaceBase {
 public:
  void render(float T, float, float* out) override {
    const float k = 0.6f + 4.f * sI;
    const float rad = k * circMid_ / TAU_F * 2.f;
    const float contrast = 1.f + 3.f * s1;
    const float oz = T * 0.3f, ou = T * 0.02f;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float s, c;
      fsincos(TAU_F * (U[i] - ou), s, c);
      float v = fbm3(c * rad, s * rad, Y[i] * k * 2.f - oz);
      v = clamp01((v - 0.5f) * contrast + 0.5f);
      pal(v * 0.97f, o);
    }
    depthFade(out);
  }
};

// =============================================================================================
// Gift effects

// Gift.glow: a solid ball with a soft edge
static inline float glow(float d, float invSize) { return clamp01((1.f - d * invSize) * (1.f / 0.35f)); }

class TwoTone : public Base {
 public:
  void render(float T, float, float* out) override {
    float sa, ca, st, ct;
    fsincos(T * 1.2f, sa, ca);
    fsincos((s1 - 0.5f) * PI_F * 0.9f, st, ct);
    const float nx = ca * ct, ny = st, nz = sa * ct;
    const float inv2s = 1.f / (2.f * (0.005f + 0.2f * s2));
    const float shift = T * 0.05f * sI * 4.f;
    float ca_[3], cb_[3];
    pal(0.25f + shift, ca_);
    pal(0.75f + shift, cb_);
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float d = X[i] * nx + (Y[i] - cy_) * ny + Z[i] * nz;
      float side = clamp01(0.5f + d * inv2s);
      o[0] = cb_[0] + (ca_[0] - cb_[0]) * side;
      o[1] = cb_[1] + (ca_[1] - cb_[1]) * side;
      o[2] = cb_[2] + (ca_[2] - cb_[2]) * side;
    }
  }
  // Without colour shift the pattern repeats every turn of the plane.
  float period() const override { return p_.intensity == 0 ? TAU_F / 1.2f : 0.f; }
};

class BouncingBalls : public Base {
  struct Ball { float x, y, z, vx, vy, vz, px, fade; float c[3]; };
  Ball b_[8];
  int nb_ = 0;
  float spawn_ = 1.f;
  uint16_t* order_ = nullptr;   // placed LEDs sorted by height (cone_radius interpolation)
  int nOrder_ = 0;
  static constexpr float G = 2.5f;

  void onSetup() override {
    nb_ = 0;
    spawn_ = 1.f;
    delete[] order_;
    order_ = nullptr;
    nOrder_ = placedCount();
    if (nOrder_) {
      order_ = new (std::nothrow) uint16_t[nOrder_];
      if (!order_) { nOrder_ = 0; return; }
      int k = 0;
      for (int i = 0; i < g_->n; i++) if (g_->status[i]) order_[k++] = (uint16_t)i;
      const float* y = g_->y;
      std::sort(order_, order_ + nOrder_, [y](uint16_t a, uint16_t b) { return y[a] < y[b]; });
    }
  }
  // np.interp(y, sorted heights, surface radius)
  float coneRadius(float y) const {
    if (!nOrder_) return rmax_;
    const float* yy = g_->y;
    const float* rs = g_->rs;
    if (y < yy[order_[0]]) return rs[order_[0]];
    if (y >= yy[order_[nOrder_ - 1]]) return rs[order_[nOrder_ - 1]];
    int lo = 0, hi = nOrder_ - 1;   // yy[lo] <= y < yy[hi]
    while (hi - lo > 1) {
      int m = (lo + hi) >> 1;
      if (yy[order_[m]] <= y) lo = m; else hi = m;
    }
    float y0 = yy[order_[lo]], y1 = yy[order_[hi]];
    float r0 = rs[order_[lo]], r1 = rs[order_[hi]];
    return y1 > y0 ? r0 + (r1 - r0) * (y - y0) / (y1 - y0) : r0;
  }
  void drop() {
    Ball& b = b_[nb_++];
    float y = rng.uniform(0.85f, 1.1f);
    float a = rng.uniform(0.f, TAU_F);
    float r = coneRadius(fminf_(y, 1.f)) * 0.5f + rmax_ * 0.4f * rng.random();
    float sp = rng.uniform(0.05f, 0.2f);
    float s, c, s2_, c2_;
    fsincos(a, s, c);
    fsincos(a + 2.f, s2_, c2_);
    b.x = r * c; b.y = y; b.z = r * s;
    b.vx = sp * c2_; b.vy = 0.f; b.vz = sp * s2_;
    b.px = rng.random();
    b.fade = 1.f;
    pal(b.px, b.c);
  }

 public:
  ~BouncingBalls() override { delete[] order_; }
  void render(float, float dt, float* out) override {
    const int want = 1 + p_.intensity * 8 / 256;
    spawn_ += dt * 0.8f;
    if (nb_ < want && spawn_ >= 1.f) { spawn_ = 0.f; drop(); }
    const float size = 0.05f + 0.15f * s1;
    const float e = 0.45f + 0.5f * s2;
    // steps = ceil(dt / 0.01), robust against float rounding of whole multiples
    float qd = dt * 100.f;
    int steps = (int)qd;
    if (qd - (float)steps > 1e-4f) steps++;
    if (steps < 1) steps = 1;
    const float h = dt / (float)steps;
    const float floorY = size * 0.6f;
    for (int st = 0; st < steps; st++) {
      for (int j = 0; j < nb_; j++) {
        Ball& b = b_[j];
        b.vy -= G * h;
        b.x += b.vx * h; b.y += b.vy * h; b.z += b.vz * h;
        if (b.y < floorY) {
          b.y = floorY;
          b.vy = fabs_(b.vy) * e;
          b.vx *= 0.9f;
          b.vz *= 0.9f;
        }
        float rr = sqrtf(b.x * b.x + b.z * b.z);
        float lim = fmaxf_(coneRadius(clamp01(b.y)) * 1.05f, rmax_ * 0.15f);
        if (rr > lim) {
          float nx = b.x / rr, nz = b.z / rr;
          float push = fmaxf_(b.vx * nx + b.vz * nz, 0.f);
          b.vx -= 2.f * push * nx;
          b.vz -= 2.f * push * nz;
          b.x = nx * lim;
          b.z = nz * lim;
        }
      }
    }
    int k = 0;
    for (int j = 0; j < nb_; j++) {
      Ball& b = b_[j];
      if (b.y <= size * 0.61f && fabs_(b.vy) < 0.15f) b.fade -= dt * 1.5f;
      if (b.fade > 0.f) b_[k++] = b;
    }
    nb_ = k;
    const float invSize = 1.f / size;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float acc[3] = {0.f, 0.f, 0.f}, alpha = 0.f;
      for (int j = 0; j < nb_; j++) {
        const Ball& b = b_[j];
        float dx = X[i] - b.x, dy = Y[i] - b.y, dz = Z[i] - b.z;
        float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= size * size) continue;
        float w = glow(sqrtf(d2), invSize) * clamp01(b.fade);
        acc[0] += w * b.c[0]; acc[1] += w * b.c[1]; acc[2] += w * b.c[2];
        alpha += w;
      }
      addOverBg(o, alpha, acc);
    }
  }
};

class Explosions : public Base {
  struct Boom { float x, y, z, age; };
  Boom b_[8];
  int nb_ = 0, nPlaced_ = 0;
  float spawn_ = 1.f;
  void onSetup() override { nb_ = 0; spawn_ = 1.f; nPlaced_ = placedCount(); }

 public:
  void render(float, float dt, float* out) override {
    spawn_ += dt * (0.2f + 2.f * sI);
    if (spawn_ >= 1.f && nb_ < 8 && nPlaced_) {
      spawn_ = 0.f;
      int k = placedIndex((int)rng.integers((uint32_t)nPlaced_));
      b_[nb_++] = Boom{g_->x[k], g_->y[k], g_->z[k], 0.f};
    }
    const float size = 0.12f + 0.4f * s1;
    float radius[8], invr[8], invs[8], life[8];
    for (int j = 0; j < nb_; j++) {
      b_[j].age += dt * 0.9f;
      float age = b_[j].age;
      radius[j] = size * (1.f - fexp(-age * 6.f));
      invr[j] = 1.f / fmaxf_(radius[j], 1e-3f);
      invs[j] = 1.f / (0.04f + 0.15f * radius[j]);
      life[j] = clamp01(1.15f - age);
    }
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float heat = 0.f;
      for (int j = 0; j < nb_; j++) {
        if (life[j] <= 0.f) continue;
        float dx = X[i] - b_[j].x, dy = Y[i] - b_[j].y, dz = Z[i] - b_[j].z;
        float d = sqrtf(dx * dx + dy * dy + dz * dz);
        float core = clamp01(1.f - d * invr[j]);
        if (core > 0.f) core = fpow(core, 0.6f);
        float shell = 0.8f * clamp01(1.f - fabs_(d - radius[j]) * invs[j]);
        float temp = fmaxf_(core, shell) * life[j];
        heat = fmaxf_(heat, temp);
      }
      float a = clamp01(heat * 4.f);
      if (a <= 0.f) { setBg(o); continue; }
      pal(heat * 0.96f, c);
      overBg(o, a, c);
    }
    int k = 0;
    for (int j = 0; j < nb_; j++)
      if (b_[j].age < 1.2f) b_[k++] = b_[j];
    nb_ = k;
  }
};

class RainbowBurst : public Base {
  float cy_c = 0.5f, dmax_ = 1.f;
  void onSetup() override {
    cy_c = 0.1f + 0.8f * s1;
    dmax_ = maxDist(0.f, cy_c, 0.f, 1.f);
  }

 public:
  void render(float T, float, float* out) override {
    const float t4 = T * 0.4f;
    const int cycle = ifloor(t4);
    const float phase = t4 - (float)cycle;
    const float front = phase * (dmax_ + 0.3f);
    const float width = 0.1f + 0.6f * sI;
    const float invw = 1.f / width, invw25 = 1.f / (width * 2.5f);
    const float shift = (float)cycle * 0.37f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float dy = Y[i] - cy_c;
      float d = sqrtf(X[i] * X[i] + dy * dy + Z[i] * Z[i]);
      float behind = front - d;
      float a = clamp01(behind * (1.f / 0.03f)) * clamp01(1.f - behind * invw25);
      if (a <= 0.f) { setBg(o); continue; }
      pal(behind * invw + shift, c);
      overBg(o, a, c);
    }
  }
};

class Heart : public Base {
 public:
  void render(float T, float, float* out) override {
    const float beat = frac(T * 1.1f);
    const float b1 = (beat - 0.1f) / 0.05f, b2 = (beat - 0.3f) / 0.05f;
    const float pulse = 1.f + 0.18f * fexp(-b1 * b1) + 0.1f * fexp(-b2 * b2);
    const float scale = rmax_ * (0.3f + 0.45f * sI) * pulse;
    const float inv = 1.f / scale;
    float s, c;
    fsincos(T * s1 * 1.5f, s, c);
    const float oy = 0.15f + rmax_ * 0.9f;
    const bool hollow = p_.c2 >= 128;
    const float gain = 0.55f + 0.45f * (pulse - 1.f) / 0.18f;
    float col[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float qx = X[i], qy = Y[i] - oy, qz = Z[i];
      float x = (qx * c + qz * s) * inv;
      float zz = (-qx * s + qz * c) * inv;
      float y = qy * inv + 0.15f;
      float g = x * x + 2.25f * zz * zz + y * y - 1.f;
      float y3 = y * y * y;
      float f = g * g * g - x * x * y3 - 0.1125f * zz * zz * y3;
      float a = hollow ? clamp01(1.f - fabs_(f) * (1.f / 0.08f)) : clamp01(-f * (1.f / 0.05f) + 0.5f);
      a *= gain;
      if (a <= 0.f) { setBg(o); continue; }
      pal(clamp01(0.5f - f) * 0.5f + 0.25f, col);
      overBg(o, a, col);
    }
  }
  // Without turning, only the beat moves.
  float period() const override { return p_.c1 == 0 ? 1.f / 1.1f : 0.f; }
};

// =============================================================================================
// Test animations

class Status : public Base {
 public:
  void render(float, float, float* out) override {
    static const float C[5][3] = {{0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {1.f, 0.8f, 0.f}, {1.f, 0.3f, 0.f}, {0.f, 0.3f, 1.f}};
    for (int i = 0; i < len_; i++) {
      const float* c = C[ST[i] < 5 ? ST[i] : 0];
      out[3 * i] = c[0]; out[3 * i + 1] = c[1]; out[3 * i + 2] = c[2];
    }
  }
  float period() const override { return 1.f; }   // static: any period is exact
};

// Rising plane -> rotating half-plane -> growing sphere, 6 s each (TreeLights uses wall time t;
// here effect time T, which equals t at speed 128).
class Sweep : public Base {
  float dmax_ = 1.f;
  void onSetup() override { dmax_ = fmaxf_(maxDist(0.f, cy_, 0.f, 1.f), 1e-3f); }

 public:
  void render(float T, float, float* out) override {
    const float PH = 6.f;
    const int k = imod(ifloor(T / PH), 3);
    const float u = fmodp(T, PH) / PH;
    const float invw = 1.f / (0.08f * dmax_);
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      if (k == 0) {
        float a = clamp01(1.f - fabs_(Y[i] - u) * (1.f / 0.06f));
        o[0] = a; o[1] = 0.2f * a; o[2] = 0.05f * a;
      } else if (k == 1) {
        float a = fmodp(TAU_F * U[i] - u * TAU_F + PI_F, TAU_F) - PI_F;
        a = clamp01(1.f - fabs_(a) * (1.f / 0.35f));
        o[0] = 0.1f * a; o[1] = a; o[2] = 0.2f * a;
      } else {
        float dy = Y[i] - cy_;
        float d = sqrtf(X[i] * X[i] + dy * dy + Z[i] * Z[i]);
        float a = clamp01(1.f - fabs_(d - u * dmax_) * invw);
        o[0] = 0.2f * a; o[1] = 0.4f * a; o[2] = a;
      }
    }
  }
  float period() const override { return 18.f; }
};

Effect* createCandyStripes() { return new (std::nothrow) CandyStripes(); }
Effect* createWaves() { return new (std::nothrow) Waves(); }
Effect* createPolkaDots() { return new (std::nothrow) PolkaDots(); }
Effect* createGarland() { return new (std::nothrow) Garland(); }
Effect* createMarble() { return new (std::nothrow) Marble(); }
Effect* createTwoTone() { return new (std::nothrow) TwoTone(); }
Effect* createBouncingBalls() { return new (std::nothrow) BouncingBalls(); }
Effect* createExplosions() { return new (std::nothrow) Explosions(); }
Effect* createRainbowBurst() { return new (std::nothrow) RainbowBurst(); }
Effect* createHeart() { return new (std::nothrow) Heart(); }
Effect* createStatus() { return new (std::nothrow) Status(); }
Effect* createSweep() { return new (std::nothrow) Sweep(); }

}  // namespace detail
}  // namespace volfx
