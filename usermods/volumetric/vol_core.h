// Volumetric usermod: portable core (no Arduino / WLED headers).
//
// Everything that can be tested on a PC lives here: the scan pattern (TreeLights walk pattern +
// extended Hamming(16,11) code), the VMAP map format, the synthetic spiral-cone geometry, the loop
// planner, the incremental loop renderer with its crossfade tail, playback interpolation, the cache
// key/header and the ABL level cap. See SPEC.md / readme.md for the formats.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <cmath>

#if __has_include("fx/vol_fx.h")
  #include "fx/vol_fx.h"
#elif __has_include("vol_fx_standin.h")
  #include "vol_fx_standin.h"   // host tests only (usermods/volumetric/test/host/standin)
#else
  #error "volumetric: fx/vol_fx.h is missing"
#endif

namespace volcore {

// ------------------------------------------------------------------------------------------------
// little-endian helpers, CRC-32 (zlib)
// ------------------------------------------------------------------------------------------------
inline uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t rd32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
inline int16_t  rdi16(const uint8_t* p) { return (int16_t)rd16(p); }
inline float    rdf32(const uint8_t* p) { uint32_t u = rd32(p); float f; memcpy(&f, &u, 4); return f; }
inline void wr16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void wr32(uint8_t* p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

// zlib-compatible CRC-32; pass the previous result to continue a running CRC
inline uint32_t crc32(const void* data, size_t len, uint32_t crc = 0) {
  static const uint32_t T[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu };
  const uint8_t* p = (const uint8_t*)data;
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    crc = (crc >> 4) ^ T[crc & 15];
    crc = (crc >> 4) ^ T[crc & 15];
  }
  return ~crc;
}

// ------------------------------------------------------------------------------------------------
// Scan pattern (TreeLights walk/pattern.py + detection/binary.py)
// ------------------------------------------------------------------------------------------------
constexpr uint32_t SLOT_MS     = 200;
constexpr uint8_t  N_BITS      = 16;
constexpr uint8_t  N_SYNC      = 4;
constexpr uint8_t  CYCLE_SLOTS = N_SYNC + 2 * N_BITS;  // 36
constexpr uint16_t VOL_MAX_LEDS    = 2048;                 // 11 data bits
constexpr uint8_t  LEVEL_MIN   = 6;
constexpr uint8_t  LEVEL_DEFAULT = 48;

// value scrambling: (i*1031 + 517) mod 2048
inline uint16_t indexToValue(uint32_t i) { return (uint16_t)((i * 1031u + 517u) & 2047u); }

// extended Hamming(16,11): bit 0 = overall parity, bits 1..15 = Hamming positions,
// parity at 1,2,4,8, data (LSB first) at the remaining positions
inline uint16_t hammingEncode(uint16_t value) {
  static const uint8_t DATA_POS[11] = {3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15};
  uint16_t code = 0;
  for (int k = 0; k < 11; k++) if ((value >> k) & 1) code |= (uint16_t)(1u << DATA_POS[k]);
  for (int p = 1; p <= 8; p <<= 1) {
    unsigned x = 0;
    for (int i = 1; i < 16; i++) if ((i & p) && i != p) x ^= (code >> i) & 1;
    if (x) code |= (uint16_t)(1u << p);
  }
  unsigned all = 0;
  for (int i = 1; i < 16; i++) all ^= (code >> i) & 1;
  if (all) code |= 1u;
  return code;
}

// code word of LED i; bit b of the result = code_table(n)[i][b]
inline uint16_t ledCode(uint32_t i) { return hammingEncode(indexToValue(i)); }

// Python round(level * 0.25) (round half to even), at least 1
inline uint8_t dimLevel(uint8_t level) {
  unsigned q = level >> 2, r = level & 3;
  if (r > 2 || (r == 2 && (q & 1))) q++;
  return (uint8_t)(q < 1 ? 1 : q);
}

inline uint8_t slotOfMs(uint32_t msSinceStart) { return (uint8_t)((msSinceStart / SLOT_MS) % CYCLE_SLOTS); }

// green value of an LED with code word `code` in slot k (WalkPattern.frame_for_slot)
inline uint8_t slotGreen(uint8_t k, uint8_t level, uint16_t code) {
  k %= CYCLE_SLOTS;
  if (k < N_SYNC) return (k & 1) ? 0 : level;    // SYNC = bright, off, bright, off
  unsigned j = k - N_SYNC, bit = j >> 1;
  bool complement = j & 1;
  bool on = ((code >> bit) & 1) == (complement ? 0u : 1u);
  return on ? level : dimLevel(level);
}

// ------------------------------------------------------------------------------------------------
// VMAP v1 map format
// ------------------------------------------------------------------------------------------------
constexpr size_t MAP_HDR = 32;
constexpr size_t MAP_REC = 12;
constexpr float  MAP_SCALE = 8192.0f;
constexpr size_t MAP_MAX_BYTES = MAP_HDR + VOL_MAX_LEDS * MAP_REC;

struct MapInfo {
  uint32_t n = 0, id = 0;
  float spanCm = 0, rmax = 0, centerY = 0;
  uint16_t placedHdr = 0, flags = 0, hdrSize = MAP_HDR;
  uint16_t placed = 0, measured = 0;   // counted from the records: status != 0, status == 1
};

// returns nullptr if the map is valid, else a short reason
inline const char* validateMap(const uint8_t* d, size_t len, MapInfo& mi) {
  if (!d || len < MAP_HDR) return "short";
  if (memcmp(d, "VMAP", 4) != 0) return "magic";
  if (rd16(d + 4) != 1) return "version";
  uint16_t hs = rd16(d + 6);
  if (hs < MAP_HDR || hs > len) return "header size";
  uint32_t n = rd32(d + 8);
  if (n < 1 || n > VOL_MAX_LEDS) return "led count";
  if ((size_t)hs + (size_t)n * MAP_REC != len) return "size";
  float span = rdf32(d + 12), rmax = rdf32(d + 16), cy = rdf32(d + 20);
  if (!std::isfinite(span) || !std::isfinite(rmax) || !std::isfinite(cy) || span < 0 || rmax < 0) return "header values";
  uint32_t id = rd32(d + 24);
  const uint8_t* rec = d + hs;
  if (crc32(rec, n * MAP_REC) != id) return "crc";
  uint16_t placed = 0, measured = 0;
  for (uint32_t i = 0; i < n; i++) {
    uint8_t st = rec[i * MAP_REC + 10];
    if (st > 4) return "status";
    if (st) placed++;
    if (st == 1) measured++;
  }
  mi.n = n; mi.id = id; mi.spanCm = span; mi.rmax = rmax; mi.centerY = cy;
  mi.placedHdr = rd16(d + 28); mi.flags = rd16(d + 30); mi.hdrSize = hs;
  mi.placed = placed; mi.measured = measured;
  return nullptr;
}

// float arrays backing a volfx::Geom
struct GeomArrays {
  float *x = nullptr, *y = nullptr, *z = nullptr, *rs = nullptr, *u = nullptr;
  uint8_t* status = nullptr;
  uint16_t n = 0;
  float rmax = 0, centerY = 0;
  // bytes for n LEDs when carved out of one block (see carve())
  static size_t bytesFor(uint16_t n) { return (size_t)n * (5 * sizeof(float) + 1); }
  void carve(void* block, uint16_t count) {
    float* f = (float*)block;
    n = count; x = f; y = f + n; z = f + 2 * n; rs = f + 3 * n; u = f + 4 * n;
    status = (uint8_t*)(f + 5 * n);
  }
  volfx::Geom geom() const {
    volfx::Geom g;
    g.n = n; g.x = x; g.y = y; g.z = z; g.rs = rs; g.u = u; g.status = status;
    g.rmax = rmax; g.centerY = centerY;
    return g;
  }
};

// LEDs wound bottom -> top in 12 turns on a cone (radius 0.35 at y=0 -> 0 at y=1)
constexpr float SYN_TURNS = 12.0f, SYN_R0 = 0.35f, SYN_CENTER_Y = 0.5f;
// LED i of n: x, y, z, rs, u (status is always 1)
inline void syntheticLed(uint32_t i, uint32_t n, float& x, float& y, float& z, float& rs, float& u) {
  const float twoPi = 6.283185307179586f;
  float s = n > 1 ? (float)i / (float)(n - 1) : 0.5f;
  float r = SYN_R0 * (1.0f - s);
  float turns = SYN_TURNS * s;
  float a = twoPi * turns;
  x = r * cosf(a);
  z = -r * sinf(a);                     // theta = atan2(-z, x) = a
  y = s;
  rs = r;
  float fr = turns - floorf(turns);
  u = fr >= 1.0f ? 0.0f : fr;
}
inline void syntheticGeom(GeomArrays& g) {
  for (uint16_t i = 0; i < g.n; i++) {
    syntheticLed(i, g.n, g.x[i], g.y[i], g.z[i], g.rs[i], g.u[i]);
    g.status[i] = 1;
  }
  g.rmax = SYN_R0;
  g.centerY = SYN_CENTER_Y;
}

// one VMAP record -> arrays at position i
inline void decodeRecord(const uint8_t* rec, GeomArrays& g, uint32_t i) {
  g.status[i] = rec[10];
  g.x[i]  = rdi16(rec + 0) / MAP_SCALE;
  g.y[i]  = rdi16(rec + 2) / MAP_SCALE;
  g.z[i]  = rdi16(rec + 4) / MAP_SCALE;
  g.rs[i] = rdi16(rec + 6) / MAP_SCALE;
  g.u[i]  = rd16(rec + 8) / 65536.0f;
}
inline void clearRecord(GeomArrays& g, uint32_t i) { g.status[i] = 0; g.x[i] = g.y[i] = g.z[i] = g.rs[i] = g.u[i] = 0; }
inline void mapGlobals(const MapInfo& mi, GeomArrays& g) {
  g.rmax = mi.rmax > 1e-3f ? mi.rmax : 1e-3f;
  g.centerY = mi.centerY;
}
// decode all records of a validated map (rec = first record) into arrays sized mi.n
inline void decodeMap(const uint8_t* rec, const MapInfo& mi, GeomArrays& g) {
  for (uint32_t i = 0; i < mi.n; i++) decodeRecord(rec + i * MAP_REC, g, i);
  mapGlobals(mi, g);
}

// ------------------------------------------------------------------------------------------------
// Loop planning
// ------------------------------------------------------------------------------------------------
struct LoopPlan {
  bool ok = false;
  uint32_t F = 0;       // played frames (loop length L)
  uint32_t FX = 0;      // crossfade tail frames (X)
  uint32_t loopMs = 0;  // L in ms
  uint8_t fps = 0;      // nominal fps used (effective fps = F / L)
  float rate = 1;       // effect time per second
  uint32_t storedFrames() const { return F + FX; }  // head(FX) + middle(F-FX) + blended tail(FX)
  float tOf(uint32_t j) const { return (float)j * ((float)loopMs / 1000.0f) / (float)F; }
};

inline float tailSeconds(float L) { float x = L / 4.0f; return x < 1.5f ? x : 1.5f; }

// longest L (s) whose stored frames fit into maxFrames at fps
inline float maxLoopSeconds(uint32_t maxFrames, float fps) {
  float A = (float)maxFrames / fps;          // seconds that fit
  if (A - 1.5f >= 6.0f) return A - 1.5f;     // tail = 1.5 s
  return A / 1.25f;                          // tail = L/4
}

// periodT: natural period in effect-time units (0 = none); rate: effect time per second
inline LoopPlan planLoop(float periodT, float rate, uint32_t frameBytes, uint64_t budgetBytes,
                         uint8_t fpsPref, float Lpref = 20.0f, float Lmin = 4.0f, uint8_t fpsMin = 15,
                         uint32_t maxFramesCap = 60000) {
  LoopPlan p;
  p.rate = rate;
  if (frameBytes == 0 || fpsPref == 0) return p;
  uint64_t mf = budgetBytes / frameBytes;
  uint32_t maxFrames = (uint32_t)(mf > maxFramesCap ? maxFramesCap : mf);
  float fps = fpsPref;
  float Lmax = maxLoopSeconds(maxFrames, fps);
  const float Lgood = Lpref < 8.0f ? Lpref : 8.0f;
  if (Lmax < Lgood && fpsPref > fpsMin) {      // trade frame rate for loop length
    float L15 = maxLoopSeconds(maxFrames, fpsMin);
    if (L15 > Lmax) { fps = fpsMin; Lmax = L15; }
  }
  if (Lmax < Lmin) return p;
  float target = Lpref < Lmax ? Lpref : Lmax;
  float L = target;
  float Ps = (periodT > 0 && rate > 0) ? periodT / rate : 0;   // period in seconds
  if (Ps > 0 && std::isfinite(Ps)) {
    float kf = floorf(target / Ps + 0.5f);
    uint32_t k = kf < 1 ? 1 : (uint32_t)kf;
    while (k > 1 && k * Ps > Lmax) k--;
    if (k * Ps < Lmin) k = (uint32_t)ceilf(Lmin / Ps);
    if (k * Ps <= Lmax && k * Ps >= Lmin) L = k * Ps;           // whole periods
  }
  uint32_t F = (uint32_t)floorf(L * fps + 0.5f);
  if (F < 2) F = 2;
  uint32_t FX = (uint32_t)floorf(tailSeconds(L) * (float)F / L + 0.5f);
  if (FX < 1) FX = 1;
  if (FX > F) FX = F;
  while (F + FX > maxFrames && F > 2) F--;   // rounding guard (L stays, effective fps drops slightly)
  if (F + FX > maxFrames) return p;
  p.ok = true; p.F = F; p.FX = FX; p.fps = (uint8_t)fps;
  p.loopMs = (uint32_t)floorf(L * 1000.0f + 0.5f);
  if (p.loopMs == 0) p.loopMs = 1;
  return p;
}

// One cycle of a periodic effect (period periodT in T units, at `rate` T per second): the loop is
// exactly one period, so its end runs into its start without a crossfade (FX = 0). At fpsMax if that
// fits the budget (a cycle is short, and frames close together keep hard colour edges from blending
// during playback), else fpsPref, else fpsMin; not ok when the effect has no period or a cycle doesn't fit.
inline LoopPlan planCycle(float periodT, float rate, uint32_t frameBytes, uint64_t budgetBytes, uint8_t fpsPref,
                          uint8_t fpsMin = 15, uint8_t fpsMax = 0) {
  LoopPlan p;
  p.rate = rate;
  if (!(periodT > 0) || !(rate > 0) || frameBytes == 0 || fpsPref == 0) return p;
  const float Ps = periodT / rate;
  if (!std::isfinite(Ps) || Ps > 600.0f) return p;
  const uint32_t loopMs = (uint32_t)floorf(Ps * 1000.0f + 0.5f);
  if (loopMs == 0) return p;
  const uint8_t top = fpsMax > fpsPref ? fpsMax : fpsPref;
  const uint8_t tries[3] = {top, fpsPref, fpsMin};
  for (uint8_t fps : tries) {
    if (fps == 0 || fps > top) continue;
    uint32_t F = (uint32_t)floorf(Ps * fps + 0.5f);
    if (F < 2) F = 2;
    if ((uint64_t)F * frameBytes > budgetBytes) continue;
    p.ok = true; p.F = F; p.FX = 0; p.fps = fps; p.loopMs = loopMs;
    return p;
  }
  return p;
}

// ------------------------------------------------------------------------------------------------
// Incremental loop renderer
//
// Render frames j = 0 .. F+FX-1 at t_j = j*L/F (T = rate*t). Stored index s = j. Frames j >= F
// (times L..L+X) are blended with frame j-F (times 0..X): w = (j-F)/FX,
// out = (1-w)*R(j) + w*R(j-F). Playback plays stored frames FX .. F+FX-1 in a loop, so the frame
// after the last one is R(FX) = R(X), which the tail converges to.
// ------------------------------------------------------------------------------------------------
class FrameStore {
 public:
  virtual ~FrameStore() {}
  virtual bool writeFrame(uint32_t s, const uint8_t* rgb) = 0;
  virtual bool readFrame(uint32_t s, uint8_t* rgb) = 0;
};

inline uint8_t toU8(float v) {
  if (!(v > 0.0f)) return 0;           // also NaN
  if (v >= 1.0f) return 255;
  return (uint8_t)(v * 255.0f + 0.5f);
}

// blend k/FX of `head` into `cur` (k = j - F, 0 <= k < FX)
inline void blendTail(uint8_t* cur, const uint8_t* head, size_t bytes, uint32_t k, uint32_t FX) {
  const uint32_t a = FX - k, b = k;
  for (size_t i = 0; i < bytes; i++) cur[i] = (uint8_t)((cur[i] * a + head[i] * b + FX / 2) / FX);
}

class LoopRenderer {
 public:
  // fbuf: len*3 floats; cur, tmp: len*3 bytes each; black: optional per-LED mask (1 = force black)
  void begin(const LoopPlan& plan, volfx::Effect* fx, uint16_t len, float* fbuf, uint8_t* cur, uint8_t* tmp,
             const uint8_t* black) {
    _p = plan; _fx = fx; _len = len; _f = fbuf; _cur = cur; _tmp = tmp; _black = black;
    _j = 0; _lastT = 0;
  }
  // -1 = error (store failed), 0 = more frames to render, 1 = done
  int step(FrameStore& st) {
    const uint32_t total = _p.storedFrames();
    if (_j >= total) return 1;
    float T = _p.rate * _p.tOf(_j);
    float dt = _j ? T - _lastT : 0.0f;
    _lastT = T;
    _fx->render(T, dt, _f);
    const size_t bytes = (size_t)_len * 3;
    for (size_t i = 0; i < bytes; i++) _cur[i] = toU8(_f[i]);
    if (_black) for (uint16_t i = 0; i < _len; i++) if (_black[i]) { _cur[3*i] = _cur[3*i+1] = _cur[3*i+2] = 0; }
    if (_j >= _p.F) {
      uint32_t k = _j - _p.F;
      if (!st.readFrame(k, _tmp)) return -1;
      blendTail(_cur, _tmp, bytes, k, _p.FX);
    }
    if (!st.writeFrame(_j, _cur)) return -1;
    _j++;
    return _j >= total ? 1 : 0;
  }
  uint32_t done() const { return _j; }
  uint32_t total() const { return _p.storedFrames(); }
 private:
  LoopPlan _p;
  volfx::Effect* _fx = nullptr;
  uint16_t _len = 0;
  float* _f = nullptr;
  uint8_t *_cur = nullptr, *_tmp = nullptr;
  const uint8_t* _black = nullptr;
  uint32_t _j = 0;
  float _lastT = 0;
};

// playback position: played frame a (0..F-1), next frame b, fraction 0..255 between them
struct PlayPos { uint32_t a, b; uint8_t frac; };
inline PlayPos playPos(uint32_t nowMs, uint32_t loopMs, uint32_t F) {
  PlayPos pp;
  uint64_t pos = ((uint64_t)(nowMs % loopMs) * F * 256u) / loopMs;
  pp.a = (uint32_t)(pos >> 8);
  if (pp.a >= F) pp.a = F - 1;
  pp.frac = (uint8_t)(pos & 255);
  pp.b = pp.a + 1 >= F ? 0 : pp.a + 1;
  return pp;
}
inline uint32_t storedIndex(uint32_t played, uint32_t FX) { return played + FX; }
inline uint8_t lerp8(uint8_t x, uint8_t y, uint8_t frac) { return (uint8_t)((x * (256u - frac) + y * frac + 128u) >> 8); }

// ------------------------------------------------------------------------------------------------
// Cache key + header
// ------------------------------------------------------------------------------------------------
constexpr uint8_t CACHE_FMT = 2;   // 2: one-cycle loops (planCycle), at up to CYCLE_FPS
constexpr uint8_t CYCLE_FPS = 50;  // frame rate of one-cycle loops when they fit
struct CacheKey {
  uint8_t fx = 0, speed = 0, intensity = 0, c1 = 0, c2 = 0, c3 = 0, checks = 0;
  uint8_t palId = 0, palBlend = 0, fpsPref = 0;
  uint32_t palCrc = 0, col[3] = {0, 0, 0}, mapId = 0, layoutCrc = 0, fxCrc = 0;
  uint16_t start = 0, len = 0;
  static constexpr size_t BYTES = 48;
  void serialize(uint8_t* o) const {
    memset(o, 0, BYTES);
    o[0] = CACHE_FMT; o[1] = fx; o[2] = speed; o[3] = intensity; o[4] = c1; o[5] = c2; o[6] = c3; o[7] = checks;
    o[8] = palId; o[9] = palBlend; o[10] = fpsPref;
    wr32(o + 12, palCrc); wr32(o + 16, col[0]); wr32(o + 20, col[1]); wr32(o + 24, col[2]);
    wr32(o + 28, mapId); wr32(o + 32, layoutCrc); wr32(o + 36, fxCrc);
    wr16(o + 40, start); wr16(o + 42, len);
  }
  bool operator==(const CacheKey& k) const {
    uint8_t a[BYTES], b[BYTES]; serialize(a); k.serialize(b); return memcmp(a, b, BYTES) == 0;
  }
  bool operator!=(const CacheKey& k) const { return !(*this == k); }
  uint32_t crc() const { uint8_t a[BYTES]; serialize(a); return crc32(a, BYTES); }
};

// header: "VCF1" u16 hdrSize u16 len | key (48) | u32 F | u32 FX | u32 loopMs | u8 fps | pad -> 72
constexpr size_t CACHE_HDR = 72;
struct CacheHeader {
  CacheKey key;
  uint32_t F = 0, FX = 0, loopMs = 0;
  uint8_t fps = 0;
  void encode(uint8_t* o) const {
    memset(o, 0, CACHE_HDR);
    memcpy(o, "VCF1", 4); wr16(o + 4, CACHE_HDR); wr16(o + 6, key.len);
    key.serialize(o + 8);
    wr32(o + 56, F); wr32(o + 60, FX); wr32(o + 64, loopMs); o[68] = fps;
  }
  bool decode(const uint8_t* in) {
    if (memcmp(in, "VCF1", 4) != 0 || rd16(in + 4) != CACHE_HDR || in[8] != CACHE_FMT) return false;
    const uint8_t* k = in + 8;
    key.fx = k[1]; key.speed = k[2]; key.intensity = k[3]; key.c1 = k[4]; key.c2 = k[5]; key.c3 = k[6]; key.checks = k[7];
    key.palId = k[8]; key.palBlend = k[9]; key.fpsPref = k[10];
    key.palCrc = rd32(k + 12); key.col[0] = rd32(k + 16); key.col[1] = rd32(k + 20); key.col[2] = rd32(k + 24);
    key.mapId = rd32(k + 28); key.layoutCrc = rd32(k + 32); key.fxCrc = rd32(k + 36);
    key.start = rd16(k + 40); key.len = rd16(k + 42);
    F = rd32(in + 56); FX = rd32(in + 60); loopMs = rd32(in + 64); fps = in[68];
    return key.len == rd16(in + 6) && F >= 2 && FX <= F && loopMs > 0;   // FX 0: one whole cycle (planCycle)
  }
  size_t frameBytes() const { return (size_t)key.len * 3; }
  size_t fileBytes() const { return CACHE_HDR + (size_t)(F + FX) * frameBytes(); }
  size_t storedBytes() const { return (size_t)(F + FX) * frameBytes(); }
};

// ------------------------------------------------------------------------------------------------
// ABL level cap: highest level L such that a frame with every LED at (0, L, 0) is not dimmed by
// WLED's brightness limiter (BusManager::applyABL / BusDigital::estimateCurrent+applyBriLimit).
// ------------------------------------------------------------------------------------------------
struct AblBus {
  uint16_t len;          // LEDs on the bus
  uint8_t  mAPerLed;     // getLEDCurrent(): 0 = not limited, 255 = WS2815 model
  uint16_t maxMa;        // getMaxCurrent() (per-bus limit, used when the global limit is 0)
  uint8_t  channels;     // 3 RGB, 4 RGBW, 5 RGB+CCT (normalisation units, see estimateCurrent())
  bool     abl;          // digital bus that is ok (participates in ABL)
};

// output green value for level L after the bus brightness (color_fade(c, bri, false))
inline uint32_t outLevel(uint32_t L, uint8_t busBri) { return busBri == 255 ? L : (L * (busBri + 1u)) >> 8; }

// coefficient in mA per unit of output green for the whole bus (milliAmpsTotal = coef*g + len)
inline double ablCoef(const AblBus& b) {
  if (!b.abl || b.mAPerLed == 0) return 0.0;
  double units = (b.channels >= 5 ? 5 : b.channels == 4 ? 4 : 3) * 255.0;
  if (b.mAPerLed == 255) return b.len * 3.0 * 12.0 / units;   // colorSum += max(r,g,b); *3; 12 mA
  return b.len * (double)b.mAPerLed / units;
}

// returns 1..255; 255 when ABL is off or never reached
inline uint8_t ablLevelCap(const AblBus* buses, size_t nb, bool useABL, uint32_t globalMaxMa, uint32_t maForEsp,
                           uint8_t busBri) {
  if (!useABL) return 255;
  uint32_t outCap = 255;   // cap on the output green value
  if (globalMaxMa > 0) {
    double coef = 0; uint32_t lenSum = 0;
    for (size_t i = 0; i < nb; i++) if (buses[i].abl) { coef += ablCoef(buses[i]); lenSum += buses[i].len; }
    double budget = (globalMaxMa > maForEsp ? (double)(globalMaxMa - maForEsp) : 1.0) - lenSum;
    if (coef > 0) {
      double g = budget / coef;
      outCap = g < 0 ? 0 : (g > 255 ? 255 : (uint32_t)floor(g));
    }
  } else {
    size_t nAbl = 0;
    for (size_t i = 0; i < nb; i++) if (buses[i].abl && buses[i].mAPerLed > 0 && buses[i].maxMa > 0) nAbl++;
    if (nAbl == 0) return 255;
    uint32_t espShare = maForEsp / nAbl;
    for (size_t i = 0; i < nb; i++) {
      const AblBus& b = buses[i];
      if (!b.abl || b.mAPerLed == 0 || b.maxMa == 0) continue;
      uint32_t lim = b.maxMa > espShare ? b.maxMa - espShare : b.maxMa;
      if (lim < b.len) lim = b.len;
      double coef = ablCoef(b);
      if (lim <= b.len) { outCap = 0; break; }   // limiter always active
      if (coef > 0) {
        double g = (double)(lim - b.len) / coef;
        uint32_t c = g > 255 ? 255 : (uint32_t)floor(g);
        if (c < outCap) outCap = c;
      }
    }
  }
  // largest L whose output level stays within outCap
  uint32_t L = 255;
  while (L > 1 && outLevel(L, busBri) > outCap) L--;
  return (uint8_t)L;
}

}  // namespace volcore
