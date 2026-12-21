// 3D volumetric effects: port of TreeLights effects/volumetric.py (all 12).
#include "vol_fx_base.h"
#include <new>

namespace volfx {
namespace detail {

// ---------------------------------------------------------------------------------------------
class PlaneSweep : public Base {
  float R_ = 1.f;
  void onSetup() override { R_ = fmaxf_(maxDist(0.f, cy_, 0.f, 1.f), 1e-3f); }   // >0: one-LED maps

 public:
  void render(float T, float, float* out) override {
    float st, ct, sa, ca;
    fsincos(s1 * PI_F * 0.5f, st, ct);
    fsincos(T * 0.35f, sa, ca);
    const float nx = st * ca, ny = ct, nz = st * sa;
    const float pos = R_ * (2.f * tri(T * 0.22f) - 1.f);
    const float invw = 1.f / (0.02f + 0.25f * sI);
    const float base = T * 0.04f + 0.25f * pos / R_;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float proj = X[i] * nx + (Y[i] - cy_) * ny + Z[i] * nz;
      float a = clamp01(1.f - fabs_(proj - pos) * invw);
      if (a <= 0.f) { setBg(o); continue; }
      a *= sqrtf(a);   // ** 1.5
      pal(base + s2 * (U[i] + 0.5f * Y[i]), c);
      overBg(o, a, c);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Lighthouse : public Base {
 public:
  void render(float T, float, float* out) override {
    const int n = 1 + p_.intensity * 6 / 256;
    const float twist = (s1 - 0.5f) * 4.f;
    const float width = 0.05f + 0.6f * s2;
    const float invw = 1.f / width;
    const float fn = (float)n;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      // theta = 2*pi*u differs from atan2 by whole turns only: cos and k (mod n) are unchanged
      float phase = (TAU_F * U[i] - T * 1.6f - twist * TAU_F * Y[i]) * fn;
      float a = clamp01((fcos(phase) - (1.f - width)) * invw);
      if (a <= 0.f) { setBg(o); continue; }
      int k = imod(ifloor(phase * (1.f / TAU_F) + 0.5f), n);
      pal((float)k / fn + 0.3f * Y[i] + T * 0.02f, c);
      overBg(o, a, c);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Ripples : public Base {
  struct Rip { float x, y, z, r; float c[3]; };
  Rip rip_[12];
  int nr_ = 0;
  float spawn_ = 1.f;
  int nPlaced_ = 0;
  void onSetup() override { nr_ = 0; spawn_ = 1.f; nPlaced_ = placedCount(); }

 public:
  void render(float, float dt, float* out) override {
    spawn_ += dt * (0.3f + 3.f * sI);
    while (spawn_ >= 1.f && nr_ < 12) {
      spawn_ -= 1.f;
      Rip& r = rip_[nr_++];
      if (nPlaced_) {
        int k = placedIndex((int)rng.integers((uint32_t)nPlaced_));
        r.x = g_->x[k]; r.y = g_->y[k]; r.z = g_->z[k];
      } else {
        rng.integers(1);
        r.x = 0.f; r.y = cy_; r.z = 0.f;
      }
      r.r = 0.f;
      pal(rng.random(), r.c);
    }
    spawn_ = fminf_(spawn_, 1.f);
    const float invth = 1.f / (0.025f + 0.12f * s1);
    const float rmax = 0.9f;
    float amp[12];
    for (int j = 0; j < nr_; j++) {
      rip_[j].r += dt * 0.45f;
      amp[j] = fmaxf_(0.f, 1.f - rip_[j].r / rmax);
    }
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float acc[3] = {0.f, 0.f, 0.f}, alpha = 0.f;
      for (int j = 0; j < nr_; j++) {
        const Rip& r = rip_[j];
        float dx = X[i] - r.x, dy = Y[i] - r.y, dz = Z[i] - r.z;
        float d = sqrtf(dx * dx + dy * dy + dz * dz);
        float a = clamp01(1.f - fabs_(d - r.r) * invth) * amp[j];
        if (a <= 0.f) continue;
        acc[0] += a * r.c[0]; acc[1] += a * r.c[1]; acc[2] += a * r.c[2];
        alpha += a;
      }
      addOverBg(o, alpha, acc);
    }
    int k = 0;
    for (int j = 0; j < nr_; j++)
      if (rip_[j].r < rmax) rip_[k++] = rip_[j];
    nr_ = k;
  }
};

// ---------------------------------------------------------------------------------------------
class Plasma : public Base {
 public:
  void render(float T, float, float* out) override {
    const float f = 2.f + 12.f * sI;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float x = X[i], y = Y[i], z = Z[i];
      float r = sqrtf(x * x + (y - 0.5f) * (y - 0.5f) + z * z);
      float v = fsin(x * f + T) + fsin(y * f * 0.8f - T * 1.3f) + fsin((x + z) * f * 0.7f + T * 0.7f)
              + fsin(r * f * 1.5f - T * 1.1f);
      pal(v * 0.125f + 0.5f, o);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Clouds : public Base {
 public:
  void render(float T, float, float* out) override {
    const float sc = 1.f + 6.f * sI;
    const float T4 = T * 0.4f;
    const float ox = T4 * 0.6f, oy = -T4 * 0.25f, oz = T4 * 0.35f;
    const float contrast = 1.f + 3.f * s1;
    const float drift = T * 0.01f;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float v = fbm3(X[i] * sc + ox, Y[i] * sc + oy, Z[i] * sc + oz);
      v = clamp01((v - 0.5f) * contrast + 0.5f);
      pal(v * 0.97f + drift, o);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Fire : public Base {
 public:
  void render(float T, float, float* out) override {
    const float turb = 2.f + 6.f * s1;
    const float invh = 1.f / (0.25f + 1.f * sI);
    const float invr = 1.f / rmax_;
    const float oy = T * 2.2f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float x = X[i], y = Y[i], z = Z[i];
      float n = fbm3(x * turb, y * 4.f - oy, z * turb);
      float r = sqrtf(x * x + z * z) * invr;
      float heat = clamp01(n * (1.35f - y * invh) - 0.15f * r);
      float a = clamp01(heat * 3.f);
      if (a <= 0.f) { setBg(o); continue; }
      pal(heat * 0.94f, c);
      overBg(o, a, c);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Snowfall : public Base {
  static const int MAXF = 74;
  struct Flake { float x, y, z, px, ph; float c[3]; };
  Flake f_[MAXF];
  int nf_ = 0;
  void onSetup() override { nf_ = 0; }

  // numpy-style: each field is one array draw over all new flakes
  void make(const int* idx, int k, bool top) {
    uint32_t ka = rng.key(), kr = rng.key();
    uint32_t ky = top ? 0 : rng.key();
    uint32_t kx = rng.key(), kp = rng.key();
    for (int j = 0; j < k; j++) {
      Flake& f = f_[idx[j]];
      float a = TAU_F * Rng::at(ka, j);
      float rr = rmax_ * sqrtf(Rng::at(kr, j)) * 1.05f;
      float s, c;
      fsincos(a, s, c);
      f.x = rr * c;
      f.y = top ? 1.08f : 1.08f * Rng::at(ky, j);
      f.z = rr * s;
      f.px = Rng::at(kx, j);
      f.ph = TAU_F * Rng::at(kp, j);
      pal(f.px, f.c);
    }
  }

 public:
  void render(float T, float dt, float* out) override {
    int want = 4 + 70 * p_.intensity / 255;
    int idx[MAXF];
    if (nf_ < want) {
      int k = 0;
      for (int j = nf_; j < want; j++) idx[k++] = j;
      bool top = nf_ > 0;
      make(idx, k, top);
      nf_ = want;
    } else if (nf_ > want) {
      nf_ = want;
    }
    const float t13 = T * 1.3f, t11 = T * 1.1f;
    int ng = 0;
    for (int j = 0; j < nf_; j++) {
      Flake& f = f_[j];
      f.y -= dt * 0.16f * (0.75f + 0.5f * f.px);
      f.x += dt * 0.03f * fsin(t13 + f.ph);
      f.z += dt * 0.03f * fcos(t11 + f.ph);
      if (f.y < -0.06f) idx[ng++] = j;
    }
    if (ng) make(idx, ng, true);
    const float size = 0.02f + 0.09f * s1;
    const float inv = 1.f / (size * size);
    const float cut = 12.f;                 // exp(-12) = 6e-6: flakes further away are skipped
    const float cutd = sqrtf(cut) * size;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float x = X[i], y = Y[i], z = Z[i];
      float acc[3] = {0.f, 0.f, 0.f}, sw = 0.f;
      for (int j = 0; j < nf_; j++) {
        const Flake& f = f_[j];
        float dy = y - f.y;
        if (fabs_(dy) > cutd) continue;
        float dx = x - f.x, dz = z - f.z;
        float q = (dx * dx + dy * dy + dz * dz) * inv;
        if (q > cut) continue;
        float w = fexp(-q);
        sw += w;
        acc[0] += w * f.c[0]; acc[1] += w * f.c[1]; acc[2] += w * f.c[2];
      }
      addOverBg(o, sw, acc);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Fireworks : public Base {
  struct Rocket { float x, y, z, vy, top, px; float c[3]; };
  struct Shell { float x, y, z, age, px; };
  Rocket r_[8];
  Shell s_[8];
  int nr_ = 0, ns_ = 0;
  float spawn_ = 1.f;
  void onSetup() override { nr_ = ns_ = 0; spawn_ = 1.f; }

 public:
  void render(float, float dt, float* out) override {
    spawn_ += dt * (0.15f + 1.2f * sI);
    if (spawn_ >= 1.f && nr_ + ns_ < 8) {
      spawn_ = 0.f;
      float a = rng.uniform(0.f, TAU_F);
      float rr = rmax_ * 0.6f * sqrtf(rng.random());
      Rocket& r = r_[nr_++];
      float s, c;
      fsincos(a, s, c);
      r.x = rr * c; r.y = -0.02f; r.z = rr * s;
      r.vy = rng.uniform(0.9f, 1.2f);
      r.top = rng.uniform(0.45f, 0.85f);
      r.px = rng.random();
      float pc[3];
      pal(r.px, pc);
      r.c[0] = 0.5f + 0.5f * pc[0]; r.c[1] = 0.5f + 0.5f * pc[1]; r.c[2] = 0.5f + 0.5f * pc[2];
    }
    spawn_ = fminf_(spawn_, 1.f);
    // rockets climb; the ones at the top still glow this frame and become shells
    Rocket rk[8];
    int nrk = nr_, keep = 0;
    for (int j = 0; j < nr_; j++) {
      Rocket& r = r_[j];
      r.y += r.vy * dt;
      rk[j] = r;
      if (r.y >= r.top) {
        if (ns_ < 8) s_[ns_++] = Shell{r.x, r.y, r.z, 0.f, r.px};
      } else {
        r_[keep++] = r;
      }
    }
    nr_ = keep;
    const float size = 0.12f + 0.35f * s1;
    const float sparkle = s2;
    struct SP { float x, y, z, radius, invw, fade, px; uint32_t key; };
    SP sp[8];
    keep = 0;
    for (int j = 0; j < ns_; j++) {
      Shell& s = s_[j];
      s.age += dt;
      float age = s.age;
      SP& q = sp[j];
      q.radius = size * (1.f - fexp(-age * 3.5f));
      q.x = s.x; q.y = s.y - 0.12f * age * age; q.z = s.z;
      q.fade = fexp(-age * 1.4f);
      q.invw = 1.f / (0.03f + 0.25f * q.radius);
      q.px = s.px;
      q.key = sparkle > 0.f ? rng.key() : 0;
    }
    const int nsp = ns_;
    for (int j = 0; j < ns_; j++)
      if (sp[j].fade > 0.02f) s_[keep++] = s_[j];
    ns_ = keep;

    const float inv16 = 1.f / 0.0016f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float x = X[i], y = Y[i], z = Z[i];
      float acc[3] = {0.f, 0.f, 0.f}, alpha = 0.f;
      for (int j = 0; j < nrk; j++) {
        const Rocket& r = rk[j];
        float dx = x - r.x, dy = y - r.y, dz = z - r.z;
        float q = (dx * dx + dy * dy + dz * dz) * inv16;
        if (q > 12.f) continue;
        float a = fexp(-q);
        acc[0] += a * r.c[0]; acc[1] += a * r.c[1]; acc[2] += a * r.c[2];
        alpha += a;
      }
      for (int j = 0; j < nsp; j++) {
        const SP& s = sp[j];
        float dx = x - s.x, dy = y - s.y, dz = z - s.z;
        float d = sqrtf(dx * dx + dy * dy + dz * dz);
        float a = clamp01(1.f - fabs_(d - s.radius) * s.invw) * s.fade;
        if (a <= 0.f) continue;
        if (sparkle > 0.f) {
          float rr = Rng::at(s.key, (uint32_t)(first_ + i));
          a *= 1.f - sparkle * rr * rr;
        }
        pal(s.px + 0.15f * d, c);
        acc[0] += a * c[0]; acc[1] += a * c[1]; acc[2] += a * c[2];
        alpha += a;
      }
      addOverBg(o, alpha, acc);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Orbs : public Base {
  // numpy.random.default_rng(7): uniform(0.25, 0.7, (8, 3)), then uniform(0, 2*pi, (8, 3))
  static constexpr float FREQ[8][3] = {
      {0.53129296f, 0.65374621f, 0.599058561f}, {0.351343235f, 0.385074828f, 0.64309905f},
      {0.252369387f, 0.619552788f, 0.608681243f}, {0.460570729f, 0.386364592f, 0.375291525f},
      {0.364691314f, 0.450284338f, 0.477046717f}, {0.499073808f, 0.697975128f, 0.606697864f},
      {0.529980653f, 0.695032066f, 0.346888914f}, {0.322095415f, 0.525642822f, 0.269773904f}};
  static constexpr float PH[8][3] = {
      {0.224185803f, 3.23514187f, 2.92925885f}, {5.76273508f, 3.95354516f, 3.23029644f},
      {3.12194787f, 1.55518212f, 0.074104048f}, {1.20889832f, 4.34816605f, 1.26044922f},
      {2.32186512f, 0.0234629348f, 5.2153437f}, {0.970507595f, 1.68137602f, 5.53129006f},
      {3.20311013f, 5.32280198f, 4.0194615f}, {4.66068432f, 0.574883841f, 3.40010691f}};

 public:
  void render(float T, float, float* out) override {
    const int k = 1 + p_.intensity * 8 / 256;
    const float size = 0.05f + 0.25f * s1;
    const float inv = 1.f / (size * size);
    float cx[8], cy[8], cz[8], col[8][3];
    for (int j = 0; j < k; j++) {
      float y = 0.5f + 0.42f * fsin(T * FREQ[j][1] + PH[j][1]);
      float rad = rmax_ * (1.05f - y) * 0.75f;
      cx[j] = rad * fsin(T * FREQ[j][0] + PH[j][0]);
      cy[j] = y;
      cz[j] = rad * fcos(T * FREQ[j][2] + PH[j][2]);
      pal((float)j / (float)k + T * 0.02f, col[j]);
    }
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float acc[3] = {0.f, 0.f, 0.f}, alpha = 0.f;
      for (int j = 0; j < k; j++) {
        float dx = X[i] - cx[j], dy = Y[i] - cy[j], dz = Z[i] - cz[j];
        float q = (dx * dx + dy * dy + dz * dz) * inv;
        if (q > 12.f) continue;
        float a = fexp(-q);
        acc[0] += a * col[j][0]; acc[1] += a * col[j][1]; acc[2] += a * col[j][2];
        alpha += a;
      }
      addOverBg(o, alpha, acc);
    }
  }
};
constexpr float Orbs::FREQ[8][3];
constexpr float Orbs::PH[8][3];

// ---------------------------------------------------------------------------------------------
class Helix : public Base {
 public:
  void render(float T, float, float* out) override {
    const int strands = 1 + p_.c2 * 4 / 256;
    const float turns = 0.5f + 6.f * s1;
    const float invth = 1.f / (0.02f + 0.13f * sI);
    float cs[4], sn[4];
    for (int s = 0; s < strands; s++) fsincos(TAU_F * (float)s / (float)strands, sn[s], cs[s]);
    const float drift = T * 0.04f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float y = Y[i];
      float rc = RS[i] * 0.8f;
      float sb, cb;
      fsincos(TAU_F * turns * y - T * 1.5f, sb, cb);
      float acc[3] = {0.f, 0.f, 0.f}, alpha = 0.f;
      for (int s = 0; s < strands; s++) {
        float cp = cb * cs[s] - sb * sn[s];   // cos(phi + 2 pi s / strands)
        float sp = sb * cs[s] + cb * sn[s];
        float dx = X[i] - rc * cp, dz = Z[i] + rc * sp;
        float a = clamp01(1.f - sqrtf(dx * dx + dz * dz) * invth);
        if (a <= 0.f) continue;
        a = fpow(a, 1.3f);
        pal((float)s / (float)strands + 0.5f * y + drift, c);
        acc[0] += a * c[0]; acc[1] += a * c[1]; acc[2] += a * c[2];
        alpha += a;
      }
      addOverBg(o, alpha, acc);
    }
  }
};

// ---------------------------------------------------------------------------------------------
class Vortex : public Base {
 public:
  void render(float T, float, float* out) override {
    const float arms = (float)(1 + p_.intensity * 8 / 256);
    const float kr = (s1 - 0.5f) * 6.f / rmax_;
    const float ky = (s2 - 0.5f) * 4.f;
    const float off = T * 0.3f;
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float rn = sqrtf(X[i] * X[i] + Z[i] * Z[i]);
      pal(arms * U[i] + kr * rn + ky * Y[i] - off, o);
    }
  }
  float period() const override { return 1.f / 0.3f; }
};

// ---------------------------------------------------------------------------------------------
class Cube : public Base {
 public:
  void render(float T, float, float* out) override {
    float sa, ca, sb, cb;
    fsincos(T * 0.45f, sa, ca);   // rot_x
    fsincos(T * 0.7f, sb, cb);    // rot_y
    // R = rot_x(a) @ rot_y(b); q = R (P - center)
    const float R[3][3] = {{cb, 0.f, sb}, {sa * sb, ca, -sa * cb}, {-ca * sb, sa, ca * cb}};
    const float size = 0.12f + 0.38f * sI;
    const float invth = 1.f / (0.02f + 0.1f * s1);
    const float th = 0.02f + 0.1f * s1;
    const bool edges = p_.c2 >= 128;
    const float drift = T * 0.03f;
    float c[3];
    for (int i = 0; i < len_; i++) {
      float* o = out + 3 * i;
      if (!ST[i]) { black(o); continue; }
      float px = X[i], py = Y[i] - cy_, pz = Z[i];
      float q[3];
      for (int r = 0; r < 3; r++) q[r] = R[r][0] * px + R[r][1] * py + R[r][2] * pz;
      float aq[3] = {fabs_(q[0]), fabs_(q[1]), fabs_(q[2])};
      int am = 0;   // argmax (first on ties)
      if (aq[1] > aq[am]) am = 1;
      if (aq[2] > aq[am]) am = 2;
      // sorted: lo <= mid <= hi
      float hi = aq[am];
      float o1 = aq[(am + 1) % 3], o2 = aq[(am + 2) % 3];
      float mid = fmaxf_(o1, o2);
      float a;
      if (edges) {
        a = clamp01(1.f - fabs_(hi - size) * invth) * clamp01(1.f - fabs_(mid - size) * invth);
        if (!(hi < size + th)) a = 0.f;
      } else {
        a = clamp01(1.f - fabs_(hi - size) * invth);
      }
      if (a <= 0.f) { setBg(o); continue; }
      int face = am + (q[am] < 0.f ? 3 : 0);
      pal((float)face / 6.f + drift, c);
      overBg(o, a, c);
    }
  }
};

Effect* createPlaneSweep() { return new (std::nothrow) PlaneSweep(); }
Effect* createLighthouse() { return new (std::nothrow) Lighthouse(); }
Effect* createRipples() { return new (std::nothrow) Ripples(); }
Effect* createPlasma() { return new (std::nothrow) Plasma(); }
Effect* createClouds() { return new (std::nothrow) Clouds(); }
Effect* createFire() { return new (std::nothrow) Fire(); }
Effect* createSnowfall() { return new (std::nothrow) Snowfall(); }
Effect* createFireworks() { return new (std::nothrow) Fireworks(); }
Effect* createOrbs() { return new (std::nothrow) Orbs(); }
Effect* createHelix() { return new (std::nothrow) Helix(); }
Effect* createVortex() { return new (std::nothrow) Vortex(); }
Effect* createCube() { return new (std::nothrow) Cube(); }

}  // namespace detail
}  // namespace volfx
