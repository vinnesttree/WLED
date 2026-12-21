// Volumetric effects: registry, common base class and value noise.
#include "vol_fx_base.h"
#include <algorithm>
#include <new>

namespace volfx {

float rate(uint8_t speed) { return detail::fexp2(((float)speed - 128.f) / 40.f); }

namespace detail {

// ---------------------------------------------------------------------------------------------
// Value noise (TreeLights effects/noise.py)

static inline float hash3(uint32_t ix, uint32_t iy, uint32_t iz, uint32_t seed) {
  uint32_t h = ix * 0x8DA6B343u + iy * 0xD8163841u + iz * 0xCB1AB31Fu + seed * 0x9E3779B1u;
  h ^= h >> 13;
  h *= 0x5BD1E995u;
  h ^= h >> 15;
  return (float)h * (1.f / 4294967295.f);
}

static inline float fade(float t) { return t * t * t * (t * (t * 6.f - 15.f) + 10.f); }

float noise3(float x, float y, float z, uint32_t seed) {
  int fx = ifloor(x), fy = ifloor(y), fz = ifloor(z);
  float ux = fade(x - (float)fx), uy = fade(y - (float)fy), uz = fade(z - (float)fz);
  uint32_t ix = (uint32_t)fx, iy = (uint32_t)fy, iz = (uint32_t)fz;
  float c000 = hash3(ix, iy, iz, seed), c100 = hash3(ix + 1, iy, iz, seed);
  float c010 = hash3(ix, iy + 1, iz, seed), c110 = hash3(ix + 1, iy + 1, iz, seed);
  float c001 = hash3(ix, iy, iz + 1, seed), c101 = hash3(ix + 1, iy, iz + 1, seed);
  float c011 = hash3(ix, iy + 1, iz + 1, seed), c111 = hash3(ix + 1, iy + 1, iz + 1, seed);
  float x00 = c000 + (c100 - c000) * ux, x10 = c010 + (c110 - c010) * ux;
  float x01 = c001 + (c101 - c001) * ux, x11 = c011 + (c111 - c011) * ux;
  float y0 = x00 + (x10 - x00) * uy, y1 = x01 + (x11 - x01) * uy;
  return y0 + (y1 - y0) * uz;
}

float fbm3(float x, float y, float z) {
  // octaves = 3: amplitudes 1, 0.5, 0.25 (norm 1.75), frequencies 1, 2.03, 2.03^2, seeds 0, 17, 34
  float v = noise3(x, y, z, 0) + 0.5f * noise3(x * 2.03f, y * 2.03f, z * 2.03f, 17)
          + 0.25f * noise3(x * 4.1209f, y * 4.1209f, z * 4.1209f, 34);
  v *= (1.f / 1.75f);
  return clamp01((v - 0.5f) * 2.35f + 0.5f);
}

// ---------------------------------------------------------------------------------------------
// Base

void Base::setup(const Geom& g, uint16_t first, uint16_t len, const Params& p, const Palette& pal, uint32_t seed) {
  g_ = &g;
  first_ = first;
  len_ = len;
  p_ = p;
  for (int i = 0; i < 256; i++) {
    lut_[i][0] = pal.lut[i].r * (1.f / 255.f);
    lut_[i][1] = pal.lut[i].g * (1.f / 255.f);
    lut_[i][2] = pal.lut[i].b * (1.f / 255.f);
  }
  const Rgb* c = p.colors;
  col0_[0] = c[0].r / 255.f; col0_[1] = c[0].g / 255.f; col0_[2] = c[0].b / 255.f;
  bg_[0] = c[1].r / 255.f;   bg_[1] = c[1].g / 255.f;   bg_[2] = c[1].b / 255.f;
  col2_[0] = c[2].r / 255.f; col2_[1] = c[2].g / 255.f; col2_[2] = c[2].b / 255.f;
  sI = p.intensity / 255.f; s1 = p.c1 / 255.f; s2 = p.c2 / 255.f; s3 = p.c3 / 255.f;
  rmax_ = fmaxf_(g.rmax, 1e-3f);
  cy_ = g.centerY;
  X = g.x + first; Y = g.y + first; Z = g.z + first; RS = g.rs + first; U = g.u + first; ST = g.status + first;
  rng.seed(seed);
  onSetup();
}

int Base::placedCount() const {
  int k = 0;
  for (int i = 0; i < g_->n; i++) k += g_->status[i] != 0;
  return k;
}

int Base::placedIndex(int k) const {
  for (int i = 0; i < g_->n; i++)
    if (g_->status[i] && k-- == 0) return i;
  return -1;
}

float Base::maxDist(float cx, float cy, float cz, float dflt) const {
  float m2 = -1.f;
  for (int i = 0; i < g_->n; i++) {
    if (!g_->status[i]) continue;
    float dx = g_->x[i] - cx, dy = g_->y[i] - cy, dz = g_->z[i] - cz;
    float d2 = dx * dx + dy * dy + dz * dz;
    if (d2 > m2) m2 = d2;
  }
  return m2 < 0.f ? dflt : sqrtf(m2);
}

// ---------------------------------------------------------------------------------------------
// SurfaceBase

void SurfaceBase::onSetup() {
  // Median circumference over the placed LEDs of the whole map (numpy median: mean of the two
  // middle values for an even count). Temporary buffer, setup only.
  int n = placedCount();
  circMid_ = 1.f;
  if (!n) return;
  float* buf = new (std::nothrow) float[n];
  if (!buf) {   // out of memory: use the mean instead
    float sum = 0.f;
    for (int i = 0; i < g_->n; i++) if (g_->status[i]) sum += circ(g_->rs[i]);
    circMid_ = sum / (float)n;
    return;
  }
  int k = 0;
  for (int i = 0; i < g_->n; i++) if (g_->status[i]) buf[k++] = circ(g_->rs[i]);
  std::nth_element(buf, buf + n / 2, buf + n);
  float hiMid = buf[n / 2];
  if (n & 1) circMid_ = hiMid;
  else circMid_ = 0.5f * (*std::max_element(buf, buf + n / 2) + hiMid);
  delete[] buf;
}

void SurfaceBase::depthFade(float* out) const {
  float f = s3;
  if (f <= 0.f) return;
  float lo = f - 0.15f;
  for (int i = 0; i < len_; i++) {
    if (!ST[i]) continue;
    float r = sqrtf(X[i] * X[i] + Z[i] * Z[i]);
    float depth = r / fmaxf_(RS[i], 1e-9f);
    float w = clamp01((depth - lo) * (1.f / 0.15f));
    float* o = out + 3 * i;
    o[0] = bg_[0] + (o[0] - bg_[0]) * w;
    o[1] = bg_[1] + (o[1] - bg_[1]) * w;
    o[2] = bg_[2] + (o[2] - bg_[2]) * w;
  }
}

}  // namespace detail

// ---------------------------------------------------------------------------------------------
// Registry. Slider labels and defaults follow TreeLights' `controls`/`defaults`; pal= is the WLED
// palette closest to the TreeLights default palette. c3 defaults are in WLED's 0..31 range.

#define VOLFX_COLS ";Color 1,Background,Color 3;!;1;"
using namespace detail;

const Info EFFECTS[] = {
  {"3D Plane Sweep@Speed,Thickness,Tilt,Color spread" VOLFX_COLS "ix=70,c1=60,c2=80,pal=11", createPlaneSweep, true},
  {"3D Lighthouse@Speed,Beams,Twist,Width" VOLFX_COLS "ix=40,c1=128,c2=90,pal=6", createLighthouse, true},
  {"3D Ripples@Speed,Rate,Thickness" VOLFX_COLS "ix=110,c1=90,pal=6", createRipples, true},
  {"3D Plasma@Speed,Scale" VOLFX_COLS "ix=100,pal=6", createPlasma, true},
  {"3D Noise@Speed,Scale,Contrast" VOLFX_COLS "ix=90,c1=80,pal=7", createClouds, true},
  {"3D Fire@Speed,Flame height,Turbulence" VOLFX_COLS "ix=150,c1=100,pal=35", createFire, true},
  {"3D Snowfall@Speed,Density,Flake size" VOLFX_COLS "sx=110,ix=110,c1=90,pal=36", createSnowfall, true},
  {"3D Fireworks@Speed,Launch rate,Burst size,Sparkle" VOLFX_COLS "ix=100,c1=140,c2=120,pal=6", createFireworks, true},
  {"3D Orbs@Speed,Count,Size" VOLFX_COLS "ix=80,c1=110,pal=11", createOrbs, true},
  {"3D Helix@Speed,Thickness,Turns,Strands" VOLFX_COLS "ix=90,c1=70,c2=100,pal=6", createHelix, true},
  {"3D Vortex@Speed,Arms,Radial twist,Vertical twist" VOLFX_COLS "ix=60,c1=180,c2=150,pal=11", createVortex, true},
  {"3D Rotating Cube@Speed,Size,Thickness,Edges only" VOLFX_COLS "ix=140,c1=70,c2=0,pal=11", createCube, true},
  {"3D Candy Stripes@Speed,Stripes,Twist,,Depth fade" VOLFX_COLS "ix=50,c1=170,c3=0,pal=48", createCandyStripes, true},
  {"3D Waves@Speed,Bands,Amplitude,Waves around,Depth fade" VOLFX_COLS "ix=50,c1=110,c2=60,c3=0,pal=9", createWaves, true},
  {"3D Polka Dots@Speed,Dot size,Spacing,,Depth fade" VOLFX_COLS "ix=150,c1=90,c3=0,pal=6", createPolkaDots, true},
  {"3D Garland@Speed,Width,Turns,Ribbons,Depth fade" VOLFX_COLS "ix=70,c1=90,c2=0,c3=0,pal=47", createGarland, true},
  {"3D Marble@Speed,Scale,Contrast,,Depth fade" VOLFX_COLS "ix=80,c1=100,c3=0,pal=8", createMarble, true},
  {"3D Two-Tone Spin@Speed,Color shift,Tilt,Edge softness" VOLFX_COLS "ix=40,c1=50,c2=30,pal=54", createTwoTone, true},
  {"3D Bouncing Balls@Speed,Balls,Size,Bounciness" VOLFX_COLS "ix=100,c1=130,c2=190,pal=11", createBouncingBalls, true},
  {"3D Explosions@Speed,Rate,Size" VOLFX_COLS "ix=90,c1=140,pal=35", createExplosions, true},
  {"3D Rainbow Explosion@Speed,Band width,Center height" VOLFX_COLS "ix=110,c1=110,pal=11", createRainbowBurst, true},
  {"3D Pulsing Heart@Speed,Size,Turn speed,Hollow" VOLFX_COLS "ix=150,c1=60,c2=0,pal=49", createHeart, true},
  {"3D Map Status@;;;1", createStatus, true},
  {"3D Sweep Test@Speed;;;1", createSweep, true},
};
const uint8_t N_EFFECTS = sizeof(EFFECTS) / sizeof(EFFECTS[0]);

#undef VOLFX_COLS

}  // namespace volfx
