// Host-test stand-in for fx/vol_fx.h (used only when the real header is absent). Same interface as
// the spec "Interface B <-> C"; no effects.
#pragma once
#include <stdint.h>
namespace volfx {
struct Rgb { uint8_t r, g, b; };
struct Geom { uint16_t n; const float* x; const float* y; const float* z; const float* rs; const float* u;
              const uint8_t* status; float rmax, centerY; };
struct Params { uint8_t speed, intensity, c1, c2, c3; bool check1, check2, check3; Rgb colors[3]; };
struct Palette { Rgb lut[256]; };
class Effect {
 public:
  virtual ~Effect() {}
  virtual void setup(const Geom& g, uint16_t first, uint16_t len, const Params& p, const Palette& pal, uint32_t seed) = 0;
  virtual void render(float T, float dt, float* out) = 0;
  virtual float period() const { return 0; }
};
struct Info { const char* meta; Effect* (*create)(); bool needsMap; };
}  // namespace volfx
