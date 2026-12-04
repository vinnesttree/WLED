// Internal helpers for the volumetric effects: fast single-precision math, value noise,
// a small deterministic PRNG and the common effect base class. Portable C++17.
#pragma once
#include "vol_fx.h"
#include <math.h>
#include <string.h>

namespace volfx {
namespace detail {

constexpr float PI_F = 3.14159265358979f;
constexpr float TAU_F = 6.28318530717959f;

inline float clamp01(float v) { return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }
inline float fmaxf_(float a, float b) { return a > b ? a : b; }
inline float fminf_(float a, float b) { return a < b ? a : b; }
inline float fabs_(float a) { return a < 0.f ? -a : a; }
inline int ifloor(float x) { int i = (int)x; return (x < (float)i) ? i - 1 : i; }   // |x| < 2^31
inline float ffloor(float x) { return (float)ifloor(x); }
inline float frac(float x) { return x - ffloor(x); }                                  // Python x % 1.0
inline float fmodp(float x, float m) { return x - m * ffloor(x / m); }                // Python x % m, m > 0
inline int iround(float x) { return ifloor(x + 0.5f); }
inline int imod(int a, int m) { int r = a % m; return r < 0 ? r + m : r; }           // Python a % m
inline float tri(float x) { return 1.f - fabs_(frac(x) * 2.f - 1.f); }                // 0..1..0, period 1

// 2^x, about 2e-7 relative error.
inline float fexp2(float x) {
  if (x < -126.f) return 0.f;
  if (x > 127.f) x = 127.f;
  int i = iround(x);   // f in [-0.5, 0.5]
  float f = x - (float)i;
  float p = 1.f + f * (0.693147182f + f * (0.240226507f + f * (0.0555041087f + f * (0.00961812911f + f * (0.00133335581f + f * 0.000154035304f)))));
  union { uint32_t u; float f; } s;
  s.u = (uint32_t)(i + 127) << 23;
  return p * s.f;
}
inline float fexp(float x) { return fexp2(x * 1.44269504f); }
// log2 for x > 0, about 1e-6 absolute error.
inline float flog2(float x) {
  union { float f; uint32_t u; } v; v.f = x;
  int e = (int)((v.u >> 23) & 255) - 127;
  v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;   // mantissa in [1,2)
  float m = v.f;
  if (m > 1.41421356f) { m *= 0.5f; e++; }   // m in [0.707, 1.414]
  float t = (m - 1.f) / (m + 1.f), t2 = t * t;
  float ln = 2.f * t * (1.f + t2 * (0.333333333f + t2 * (0.2f + t2 * (0.142857143f + t2 * 0.111111111f))));
  return (float)e + ln * 1.44269504f;
}
inline float fpow(float a, float b) { return a <= 0.f ? 0.f : fexp2(b * flog2(a)); }   // a >= 0

// sin and cos with Cody-Waite range reduction (accurate to ~1e-7 for |x| < 1e4).
inline void fsincos(float x, float& s, float& c) {
  float qf = (float)iround(x * 0.636619772f);
  int q = (int)qf;
  float r = x - qf * 1.5703125f;
  r -= qf * 4.83751297e-4f;
  r -= qf * 7.54978995e-8f;
  float r2 = r * r;
  float sn = r + r * r2 * (-0.166666667f + r2 * (0.00833333333f + r2 * (-0.000198412698f + r2 * 2.75573192e-6f)));
  float cs = 1.f + r2 * (-0.5f + r2 * (0.0416666667f + r2 * (-0.00138888889f + r2 * 2.48015873e-5f)));
  switch (q & 3) {
    case 0: s = sn; c = cs; break;
    case 1: s = cs; c = -sn; break;
    case 2: s = -sn; c = -cs; break;
    default: s = -cs; c = sn; break;
  }
}
inline float fsin(float x) { float s, c; fsincos(x, s, c); return s; }
inline float fcos(float x) { float s, c; fsincos(x, s, c); return c; }

inline uint32_t fmix32(uint32_t h) {
  h ^= h >> 16; h *= 0x85EBCA6Bu; h ^= h >> 13; h *= 0xC2B2AE35u; h ^= h >> 16; return h;
}

// TreeLights noise.py, single precision.
float noise3(float x, float y, float z, uint32_t seed);
float fbm3(float x, float y, float z);   // fbm(octaves=3, seed=0)

// Deterministic PRNG (xorshift32). The Python test harness has the same generator, so random
// effects can be compared exactly: scalar draws use next(); a numpy-style array draw of size k
// takes one key() and element j is at(key, j).
struct Rng {
  uint32_t s = 1;
  void seed(uint32_t v) { s = fmix32(v ^ 0xA5A5A5A5u); if (!s) s = 0x6D2B79F5u; }
  uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  float random() { return (float)(next() >> 8) * (1.f / 16777216.f); }
  float uniform(float lo, float hi) { return lo + (hi - lo) * random(); }
  uint32_t integers(uint32_t n) { return n ? next() % n : 0; }
  uint32_t key() { return next(); }
  static float at(uint32_t key, uint32_t j) { return (float)(fmix32(key + (j + 1u) * 0x9E3779B9u) >> 8) * (1.f / 16777216.f); }
};

class Base : public Effect {
 public:
  void setup(const Geom& g, uint16_t first, uint16_t len, const Params& p, const Palette& pal, uint32_t seed) override;

 protected:
  const Geom* g_ = nullptr;
  uint16_t first_ = 0, len_ = 0;
  Params p_{};
  float lut_[256][3];
  float bg_[3], col0_[3], col2_[3];
  float sI = 0, s1 = 0, s2 = 0, s3 = 0;   // intensity, c1, c2, c3 as 0..1
  float rmax_ = 0.5f, cy_ = 0.5f;
  // segment views (index i = segment pixel)
  const float *X = nullptr, *Y = nullptr, *Z = nullptr, *RS = nullptr, *U = nullptr;
  const uint8_t* ST = nullptr;
  Rng rng;

  virtual void onSetup() {}

  // Palette colour at position x (wraps at 1), linear interpolation between LUT entries.
  inline void pal(float x, float* o) const {
    float p = frac(x) * 256.f;
    int i0 = ifloor(p);
    float f = p - (float)i0;
    i0 &= 255;
    const float* a = lut_[i0];
    const float* b = lut_[(i0 + 1) & 255];
    o[0] = a[0] + (b[0] - a[0]) * f;
    o[1] = a[1] + (b[1] - a[1]) * f;
    o[2] = a[2] + (b[2] - a[2]) * f;
  }
  // o = bg * (1 - a) + c * a
  inline void overBg(float* o, float a, const float* c) const {
    a = clamp01(a);
    o[0] = bg_[0] + (c[0] - bg_[0]) * a;
    o[1] = bg_[1] + (c[1] - bg_[1]) * a;
    o[2] = bg_[2] + (c[2] - bg_[2]) * a;
  }
  // o = bg * (1 - clip(alpha)) + clip(acc)
  inline void addOverBg(float* o, float alpha, const float* acc) const {
    float k = 1.f - clamp01(alpha);
    o[0] = bg_[0] * k + clamp01(acc[0]);
    o[1] = bg_[1] * k + clamp01(acc[1]);
    o[2] = bg_[2] * k + clamp01(acc[2]);
  }
  inline void setBg(float* o) const { o[0] = bg_[0]; o[1] = bg_[1]; o[2] = bg_[2]; }
  static inline void black(float* o) { o[0] = o[1] = o[2] = 0.f; }
  // Number of placed LEDs in the whole map, and the k-th of them.
  int placedCount() const;
  int placedIndex(int k) const;
  // Max distance of a placed LED (whole map) from (cx, cy, cz); `dflt` if none.
  float maxDist(float cx, float cy, float cz, float dflt) const;
};

// Surface patterns: the "Depth fade" slider (c3) dims LEDs inside the tree.
class SurfaceBase : public Base {
 protected:
  float circMid_ = 1.f;
  void onSetup() override;
  void depthFade(float* out) const;
  static inline float circ(float rs) { return fmaxf_(TAU_F * rs, 1e-3f); }
};

// Factories (one per effect), defined in vol_fx_3d.cpp and vol_fx_more.cpp.
Effect* createPlaneSweep();
Effect* createLighthouse();
Effect* createRipples();
Effect* createPlasma();
Effect* createClouds();
Effect* createFire();
Effect* createSnowfall();
Effect* createFireworks();
Effect* createOrbs();
Effect* createHelix();
Effect* createVortex();
Effect* createCube();
Effect* createCandyStripes();
Effect* createWaves();
Effect* createPolkaDots();
Effect* createGarland();
Effect* createMarble();
Effect* createTwoTone();
Effect* createBouncingBalls();
Effect* createExplosions();
Effect* createRainbowBurst();
Effect* createHeart();
Effect* createStatus();
Effect* createSweep();

}  // namespace detail
}  // namespace volfx
