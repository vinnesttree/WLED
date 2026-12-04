// Volumetric (3D-mapped) effects for WLED, ported from TreeLights (server/treelights/effects).
// Portable C++17: no Arduino/WLED headers, single-precision float math only.
// Interface "B <-> C" of the volumetric usermod spec.
#pragma once
#include <stdint.h>

namespace volfx {

struct Rgb { uint8_t r, g, b; };

struct Geom {                 // decoded map, owned by the caller
  uint16_t n;                 // LEDs (records), index = physical LED index
  const float* x; const float* y; const float* z;   // normalised (spec "Binary map")
  const float* rs;            // surface radius, normalised
  const float* u;             // angle / 2pi, 0..1
  const uint8_t* status;      // 0 = no position, 1 measured, 2 single_view, 3 estimated, 4 manual
  float rmax, centerY;
};

struct Params { uint8_t speed, intensity, c1, c2, c3; /* c3 already scaled to 0..255 */
                bool check1, check2, check3; Rgb colors[3]; };

struct Palette { Rgb lut[256]; };   // filled from the segment palette (ColorFromPalette(i), i=0..255)

class Effect {
 public:
  virtual ~Effect() {}
  // first = index of the segment's first LED in Geom; len = segment length. seed: deterministic RNG seed.
  // The Geom struct itself and the arrays it points to must stay valid until the effect is destroyed
  // (effects keep a pointer to the Geom); Params and Palette are copied.
  virtual void setup(const Geom& g, uint16_t first, uint16_t len, const Params& p, const Palette& pal, uint32_t seed) = 0;
  // T = effect time (already speed-scaled), dt = T step since the previous call. out: len*3 floats 0..1.
  // Called with strictly increasing T from 0 during one pre-render.
  virtual void render(float T, float dt, float* out) = 0;
  virtual float period() const { return 0; }  // natural period in T units (0 = none)
};

struct Info { const char* meta; /* WLED FX metadata string, name starts with "3D " */
              Effect* (*create)(); bool needsMap; };

extern const Info EFFECTS[];
extern const uint8_t N_EFFECTS;   // <= 26
float rate(uint8_t speed);        // 2^((speed-128)/40)

}  // namespace volfx
