// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro commit 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// CSIPHY, CSID-lite and TFE RDI0 RAW10 capture with bounded DMA windows.
#pragma once
#include <stdint.h>
#include <string.h>
#include "CameraPower.h"
#include "CameraSmmu.h"
#include "CameraTables.h"   // generated from data/camera (tooling/camera/sensor-tables.py header)

namespace sm8750camera {

struct StreamOptions {
  unsigned frames = 2;            // BUF_DONEs to collect (1..8)
  bool live = false;              // one private DMA address queued at a time, until the owner cancels
  unsigned liveProbeFrames = 0;   // a bounded live run keeps its frames out of the client ring
  bool liveDiagnostics = false;
  bool full = false;              // full sensor readout instead of binning
  bool pattern = false;            // the rear's colour bars (0: the scene)
  unsigned timeoutMs = 3000;      // the stream's hard bound from stream-on (500..10000)
  unsigned firstFrameMs = 1000, frameMs = 200, lateMs = 100;
  unsigned staleUs = 1000;        // a BUF_DONE this soon after stream-on or the previous frame is stale, not a frame (30 fps: 33 ms)
  unsigned gain = 1024;             // the rear's analogue gain code with its colour bars (32 = 1x)
  int stopAt = 0;                 // power down after this step (300..331; 0: none)
  // The exposure loop (the scene: the front always, the rear without its colour bars): from the
  // driver's defaults, a sample of every frame after a change, exposure x gain scaled toward aeTarget above black, aeSteps samples
  // at most, aeSettle frames after each change before its sample (the sensors apply a new exposure a frame or two later).
  bool ae = true;
  unsigned aeTarget = 160, aeSteps = 8, aeSettle = 2;
  unsigned antiBandingHz = 0;     // AC-mains flicker suppression for live AE (0: off, 50: 10 ms, 60: 8.33 ms)
};

// One exposure-loop sample: rows in pairs (all four Bayer positions) spread over the frame.
struct AeStep {
  uint32_t exposure = 0, gain = 0;
  uint32_t mean[4] = {};          // per Bayer position, with the black level
  uint32_t above = 0;             // the mean of all four less the black level (0 at or below it)
  uint32_t hist[8] = {};          // all samples, 128 a bin
  uint32_t satPermille = 0;       // samples at or above kRawSaturated, per mille
  uint32_t samples = 0;
};
enum class AeVerdict : uint8_t { none, converged, dark, dim, bright, noResponse, steps, failed };
inline const char *aeVerdictName(AeVerdict v)
{
  switch (v) {
  case AeVerdict::none: return "not run";
  case AeVerdict::converged: return "converged (the mean within a quarter of the target)";
  case AeVerdict::dark: return "DARK at the longest exposure and the highest gain (no light reaches the sensor, or its analogue path is off)";
  case AeVerdict::bright: return "saturated at the shortest exposure and the lowest gain";
  case AeVerdict::noResponse: return "the mean does NOT follow exposure x gain (the controls do not reach the pixels)";
  case AeVerdict::steps: return "not converged within its steps";
  case AeVerdict::failed: return "a control write failed";
  case AeVerdict::dim: return "below the target at the longest exposure and the highest gain (a dim scene)";
  }
  return "?";
}
inline const char *aeVerdictShort(AeVerdict v)
{
  static const char *const names[] = {"off", "converged", "DARK", "dim", "saturated", "NO RESPONSE", "not converged", "write failed"};
  return unsigned(v) < sizeof names / sizeof names[0] ? names[unsigned(v)] : "?";
}

// The loop's rule, after a sample at exposure x gain `ev` (the sample before at `prevEv`, when there was one): a verdict that ends
// the loop, or none and the next exposure x gain in `next`. Converged within a quarter of the target with under 5 % saturated; more
// than a quarter saturated: a quarter of it; no signal (under 4 above black): 8 times it; else scaled to the target, by 8 at most
// either way; within the sensor's range. A change of 1.4 times or more that moved a mean of 8 or more by under 10 % is no response.
inline AeVerdict aeRule(const AeStep &s, const AeStep *prev, uint64_t ev, uint64_t prevEv, uint64_t evMin, uint64_t evMax,
                        unsigned target, uint64_t &next)
{
  const uint32_t m = s.above, sat = s.satPermille;
  next = ev;
  if (m >= target - target / 4 && m <= uint64_t(target) + target / 4 && sat < 50) return AeVerdict::converged;
  if (prev && prev->above >= 8 && m >= 8 && sat < 900 && prev->satPermille < 900) {
    const uint64_t low = ev < prevEv ? ev : prevEv, high = ev < prevEv ? prevEv : ev;
    const bool moved = high > low && (unsigned __int128)high * 5 >= (unsigned __int128)low * 7;
    const bool still = uint64_t(m) * 10 < uint64_t(prev->above) * 11 && uint64_t(prev->above) * 10 < uint64_t(m) * 11;
    if (moved && still) return AeVerdict::noResponse;
  }
  const uint64_t up = ev > UINT64_MAX / 8 ? UINT64_MAX : ev * 8;
  uint64_t n;
  if (sat > 250) {
    n = ev / 4;
  } else if (m < 4) {
    n = up;
  } else {
    // Split the quotient so only 64-bit division is needed in the kext.
    const uint64_t whole = ev / m, tail = ev % m * target / m;
    n = target && whole > (UINT64_MAX - tail) / target ? UINT64_MAX : whole * target + tail;
    if (n > up) n = up;
    if (n < ev / 8) n = ev / 8;
  }
  if (n < evMin) n = evMin;
  if (n > evMax) n = evMax;
  if (n == ev) {
    if (ev >= evMax) return m < 4 ? AeVerdict::dark : AeVerdict::dim;
    if (ev <= evMin) return AeVerdict::bright;
    return AeVerdict::steps;
  }
  next = n;
  return AeVerdict::none;
}
// Exposure lines per AC-mains flicker half-period (100 Hz for 50 Hz mains, 120 Hz for 60 Hz mains)
// given sensor VTS and measured frame period `frameUs` in microseconds.
inline uint32_t aeBandLines(uint32_t vts, uint32_t frameUs, unsigned mainsHz)
{
  if (!vts || !frameUs || (mainsHz != 50 && mainsHz != 60)) return 0;
  const uint64_t den = uint64_t(frameUs) * mainsHz;
  return uint32_t((uint64_t(vts) * 500000ull + den / 2) / den);
}
// Exposure x gain as the two controls: the exposure first (as long as the frame allows, at the lowest gain), then the gain.
// When `bandLines` is non-zero and exposure is near or above one flicker period, exposure snaps to an integer multiple of
// `bandLines` and analogue gain absorbs the remainder so rolling-shutter scanlines integrate equal mains cycles.
inline bool aeSplit(const ExposureFacts &f, uint32_t eMax, uint64_t ev, uint32_t &e, uint32_t &g,
                    uint32_t bandLines = 0, bool evenLines = false)
{
  if (!f.gMin || f.gMax < f.gMin || !f.eMin || eMax < f.eMin) return false;
  uint64_t x = ev / f.gMin;
  if (x > eMax) x = eMax;
  if (x < f.eMin) x = f.eMin;
  if (bandLines && bandLines <= eMax) {
    if (x >= bandLines) {
      const uint64_t q = (x / bandLines) * bandLines;
      if (q >= f.eMin) x = q;
    } else if (x * 6 >= uint64_t(bandLines) * 5) {
      x = bandLines;
    }
  }
  if (evenLines) x &= ~1u;
  uint64_t y = ev / x + (ev % x >= (x + 1) / 2);
  if (y < f.gMin) y = f.gMin;
  if (y > f.gMax) y = f.gMax;
  e = uint32_t(x);
  g = uint32_t(y);
  return true;
}

enum : int {
  kStepL3Sensor = 300, kStepL3Bus = 301, kStepL3Axi = 302, kStepL3Pll = 303, kStepL3Clocks = 304, kStepL3Versions = 305,
  kStepL3Smmu = 306, kStepL3Memory = 307, kStepL3CsidReset = 308, kStepL3Wm = 309, kStepL3Csid = 310, kStepL3Phy = 311,
  kStepL3Sensor2 = 312, kStepL3Stream = 320, kStepL3Stop = 330, kStepL3Stats = 331, kStepL3Down = 340,
};

enum class StreamFailure : uint8_t {
  none, sensor, refused, allowlist, votes, pll, rcg, branch, smmu, memory, csidReset, table, noFrame, frameTimeout, stopped, guard,
};
inline const char *streamFailureName(StreamFailure f)
{
  switch (f) {
  case StreamFailure::none: return "none";
  case StreamFailure::sensor: return "the sensor did not power up or answer (level 2)";
  case StreamFailure::refused: return "refused";
  case StreamFailure::allowlist: return "a store outside the allowlist";
  case StreamFailure::votes: return "MM1 was not voted";
  case StreamFailure::pll: return "CAMCC PLL0 did not lock (or runs at another rate)";
  case StreamFailure::rcg: return "a clock source did not update";
  case StreamFailure::branch: return "a clock branch did not run";
  case StreamFailure::smmu: return "the SMMU route could not be set up";
  case StreamFailure::memory: return "no frame buffer";
  case StreamFailure::csidReset: return "CSID-lite0 did not reset";
  case StreamFailure::table: return "a sensor table write failed";
  case StreamFailure::noFrame: return "no frame arrived";
  case StreamFailure::frameTimeout: return "the frames stopped (or the stream's deadline passed)";
  case StreamFailure::stopped: return "stopped on request";
  case StreamFailure::guard: return "the write master changed the DMA guard";
  }
  return "?";
}

// The owner's buffer: non-contiguous 4 KiB physical pages mapped into a virtually contiguous cacheable kernel view;
// with `tables`, L1 + L2 + L3 4 KiB table pages covering the arena.
struct Dma {
  uint64_t pa = 0, bytes = 0;                     // pa: first 4 KiB page PA (for diagnostics/logging)
  uint8_t *cpu = nullptr;
  uint64_t *pagePas = nullptr;                    // pageCount physical 4 KiB addresses of the frame buffer
  uint32_t pageCount = 0;
  uint64_t tablePa = 0;                           // L1 table page PA (TTBR0)
  uint64_t *tables = nullptr;                     // tablePages x 512 descriptors (L1, L2, L3...)
  uint64_t tablePagePa[iova::kMaxTablePages] = {};
  unsigned tablePages = 0;
  uint64_t tableBytes = 0;
  void *cookie = nullptr;
  void *tableCookie = nullptr;
};

struct ChannelStats {
  uint32_t min = 1023, max = 0;
  uint64_t sum = 0, count = 0;
  uint32_t hist[8] = {};
  uint32_t mean() const { return count ? uint32_t(sum / count) : 0; }
};
struct FrameStats {
  bool done = false;
  unsigned width = 0, height = 0;
  uint32_t bpl = 0, stride = 0;
  ChannelStats ch[4];           // Bayer positions (row 0 col 0), (0, 1), (1, 0), (1, 1)
  uint32_t band[8][4] = {};     // each position's mean in eight vertical bands
  uint64_t written = 0;         // one past the last byte that is not the fill (0x00), rounded up to 16 bytes
  bool guardIntact = false;
  uint32_t guardFirstBad = 0;   // offset into the guard of its first changed byte (when not intact)
  uint8_t head[32] = {};
  // The first rows' bytes (rows 0..3 and the last, at the stride found): each row's first 16 bytes and how many of its bytes per line
  // (bpl) are not the fill: a row the write master never reached reads 0 of bpl.
  unsigned rowIndex[5] = {};
  uint8_t rowHead[5][16] = {};
  uint32_t rowNonzero[5] = {};
};

struct StreamResult {
  bool attempted = false, streamed = false, ok = false, cleanOff = false, bufferFreed = false, wmStopped = false;
  Sensor which = Sensor::rear;
  int failedStep = 0;
  StreamFailure failure = StreamFailure::none;
  const char *why = nullptr;
  Route route = Route::refused;
  const char *routeWhy = nullptr;
  uint64_t busAddr = 0, pa = 0, bytes = 0;
  uint32_t frameBytes = 0, width = 0, height = 0;
  uint32_t csidVersion = 0, tfeVersion = 0, phyVersion = 0;
  uint8_t settle = 0;
  unsigned tableWrites = 0, controlWrites = 0, phyWritten = 0, phySkipped = 0;
  unsigned bufDone = 0, sof = 0, eof = 0, rupDone = 0, lateFrames = 0, passes = 0, staleBufDone = 0;
  unsigned liveTargets = 0, liveDrained = 0;   // live DMA targets used; in-flight BUF_DONEs drained after loop exit
  uint32_t topOr = 0, bufOr = 0, rxOr = 0, rdiOr = 0;
  uint32_t preTop = 0, preBuf = 0, preRx = 0, preRdi = 0;   // the status words just before stream-on (then cleared)
  // Per frame (up to kFrameLog): the time from stream-on of its SOF, EOF and BUF_DONE (the pass that saw them; 0: not seen), the
  // RDI0 and CSI2 RX words seen since the previous frame.
  static constexpr unsigned kFrameLog = 8;
  uint64_t sofUs[kFrameLog] = {}, eofUs[kFrameLog] = {}, bufUs[kFrameLog] = {};
  uint32_t frameRdi[kFrameLog] = {}, frameRx[kFrameLog] = {};
  uint32_t rxFirst = 0, rdiErrFirst = 0;       // the first nonzero CSI2 RX word and the first RDI0 error bits
  uint64_t rxFirstUs = 0, rdiErrFirstUs = 0;
  bool phyFirstRead = false;
  uint32_t phyStatusFirst[11] = {};            // the CSIPHY's status words at the first frame (or the stream's end without one)
  uint32_t phyStatus[11] = {};
  uint64_t firstFrameUs = 0, lastIntervalUs = 0, streamUs = 0;
  unsigned writes = 0, quietWrites = 0, refusedStores = 0, offWarnings = 0;
  uint32_t lastValue = 0;
  iova::Fault fault;            // the window's bank before its release (FSR nonzero: the write master went outside the buffer)
  bool faultRead = false;
  Release release;              // what the window's release kept (CameraSmmu.h)
  FrameStats stats;
  // The exposure loop: its samples, the verdict, the controls the final frames had, and what the sensor read back after the first.
  static constexpr unsigned kAeLog = 8;
  AeStep ae[kAeLog];
  unsigned aeCount = 0, aeFrames = 0, aeWrites = 0;
  AeVerdict aeVerdict = AeVerdict::none;
  uint32_t exposure = 0, gain = 0;
  bool readBack = false;
  uint32_t readExposure = 0, readGain = 0;
  SensorResult sensor;
};

struct StreamUndo {
  bool mm1 = false, hfAxi = false, pll = false, pllConfigured = false;
  bool rcg[kL3RcgCount] = {};
  uint32_t rcgCfg[kL3RcgCount] = {};
  bool branch[kL3BranchCount] = {};
  bool route = false, dma = false, wm = false, csid = false, phy = false, streaming = false;
};

struct FrameLayout {
  uint32_t packed = 0, stride = 0, payload = 0, arena = 0;
};

constexpr bool frameLayout(uint32_t width, uint32_t height, FrameLayout &layout)
{
  layout = {};
  if (!width || (width & 3u) || !height) return false;
  constexpr uint32_t limit = kMaxCameraArenaBytes, guard = 256u << 10;
  const uint64_t packed = uint64_t(width / 4) * 5, stride = (packed + 15) & ~15ull;
  if (stride > (limit - guard) / height) return false;
  const uint32_t payload = uint32_t(stride * height);
  const uint32_t arena = (payload + guard + kIovaBlockBytes - 1) & ~(kIovaBlockBytes - 1);
  if (arena > limit) return false;
  layout = {uint32_t(packed), uint32_t(stride), payload, arena};
  return true;
}

constexpr bool largestModeFillsArena()
{
  bool filled = false;
  for (const CameraTableMode &m : kCameraTableModes) {
    FrameLayout f;
    if (!frameLayout(m.width, m.height, f)) return false;
    filled = filled || f.arena == kMaxCameraArenaBytes;
  }
  return filled;
}
static_assert(largestModeFillsArena(), "kMaxCameraArenaBytes is not the largest camera mode's arena");

// Two live targets in one window, each a frame and a guard: A at 0, its guard up to `second` (4 KiB aligned), B at `second`, its
// guard up to `arena` (2 MiB aligned). The same 256 KiB guard minimum as frameLayout; a pair takes no more than the largest frame,
// so a full readout has one target.
struct PairLayout {
  uint32_t payload = 0, second = 0, arena = 0;
};
inline bool pairLayout(uint32_t width, uint32_t height, PairLayout &p)
{
  p = {};
  FrameLayout f;
  if (!frameLayout(width, height, f)) return false;
  constexpr uint32_t guard = 256u << 10;
  const uint64_t second = (uint64_t(f.payload) + guard + 4095u) & ~uint64_t(4095);
  const uint64_t arena = (second + f.payload + guard + kIovaBlockBytes - 1) & ~uint64_t(kIovaBlockBytes - 1);
  if (arena > kMaxCameraArenaBytes) return false;
  p = {f.payload, uint32_t(second), uint32_t(arena)};
  return true;
}

// One frame's statistics: RAW10 MIPI-packed (4 pixels in 5 bytes: the 8 high bits of each, then a byte of their 2 low bits, pixel 0
// in bits 1:0); the line stride is the packed line rounded up to 16 bytes when the written extent says so (frame mode's padding is
// what the first dump settles), else the packed line.
inline void frameStats(const uint8_t *buf, uint64_t bytes, uint32_t frameBytes, unsigned width, unsigned height, FrameStats &s)
{
  renew(s);
  FrameLayout layout;
  if (!buf || !frameLayout(width, height, layout) || frameBytes < uint64_t(layout.packed) * height ||
      frameBytes > layout.payload || bytes < frameBytes || bytes > layout.arena) return;
  s.width = width;
  s.height = height;
  s.bpl = layout.packed;
  uint64_t last = 0;
  for (uint64_t i = frameBytes; i-- > 0;)
    if (buf[i]) {
      last = i + 1;
      break;
    }
  s.written = (last + 15u) & ~uint64_t(15);   // in 16-byte units (a pixel group may end in a zero byte)
  s.stride = last > uint64_t(s.bpl) * height ? layout.stride : s.bpl;
  if (uint64_t(height) * s.stride > frameBytes) return;
  s.guardIntact = true;
  for (uint64_t i = frameBytes; i < bytes; ++i)
    if (buf[i] != 0xa5) {
      s.guardIntact = false;
      s.guardFirstBad = uint32_t(i - frameBytes);
      break;
    }
  memcpy(s.head, buf, frameBytes < sizeof s.head ? frameBytes : sizeof s.head);
  for (unsigned k = 0; k < 5; ++k) {
    const unsigned y = k < 4 ? k : (height ? height - 1 : 0);
    s.rowIndex[k] = y;
    if (y >= height) continue;
    const uint64_t at = uint64_t(y) * s.stride;
    if (at + s.bpl > frameBytes) continue;
    memcpy(s.rowHead[k], buf + at, s.bpl < 16 ? s.bpl : 16);
    for (uint32_t i = 0; i < s.bpl; ++i) s.rowNonzero[k] += buf[at + i] != 0;
  }
  uint64_t bandSum[8][4] = {}, bandCount[8][4] = {};
  for (unsigned y = 0; y < height; ++y) {
    const uint8_t *line = buf + uint64_t(y) * s.stride;
    if (uint64_t(y) * s.stride + s.bpl > frameBytes) break;
    for (unsigned x = 0; x + 3 < width; x += 4) {
      const uint8_t *g = line + x / 4 * 5;
      for (unsigned k = 0; k < 4; ++k) {
        const uint32_t v = uint32_t(g[k]) << 2 | ((g[4] >> (2 * k)) & 3u);
        const unsigned px = x + k, pos = (y & 1u) * 2 + (px & 1u), band = px * 8 / width;
        ChannelStats &c = s.ch[pos];
        if (v < c.min) c.min = v;
        if (v > c.max) c.max = v;
        c.sum += v;
        ++c.count;
        ++c.hist[v >> 7];
        bandSum[band][pos] += v;
        ++bandCount[band][pos];
      }
    }
  }
  for (unsigned b = 0; b < 8; ++b)
    for (unsigned p = 0; p < 4; ++p) s.band[b][p] = bandCount[b][p] ? uint32_t(bandSum[b][p] / bandCount[b][p]) : 0;
  s.done = true;
}

// The sensor tables' sections (the generated header).
inline const CameraTableMode *tableMode(const char *sensor, unsigned width, unsigned height)
{
  for (const CameraTableMode &m : kCameraTableModes)
    if (!strcmp(m.sensor, sensor) && m.width == width && m.height == height) return &m;
  return nullptr;
}

// Bytes as hex digits (no printf in the portable part: the kernel and the host tests format the rest).
inline const char *hexBytes(char *out, const uint8_t *p, unsigned n)
{
  static const char digits[] = "0123456789abcdef";
  for (unsigned i = 0; i < n; ++i) {
    out[2 * i] = digits[p[i] >> 4];
    out[2 * i + 1] = digits[p[i] & 15u];
  }
  out[2 * n] = 0;
  return out;
}

// Everything level 3 found, through ops.note: Stream::run logs it after the statistics and before its power-down, so that a fault in
// the power-down cannot lose it; the kernel adds the power-down's lines.
template <class O>
inline void reportStream(O &ops, const StreamResult &r, bool pattern, unsigned gain)
{
  const SensorFacts &f = kSensors[r.which == Sensor::rear ? 0 : 1];
  const uint32_t bpl = raw10Bytes(r.width), padded = (bpl + 15u) & ~15u;
  if (r.failedStep)
    ops.note("level 3 (before the power-down): %s %s %ux%u RAW10: FAILED at step %d: %s%s%s", f.name, f.part, r.width, r.height,
             -r.failedStep, streamFailureName(r.failure), r.why ? ": " : "", r.why ? r.why : "");
  else
    ops.note("level 3 (before the power-down): %s %s %ux%u RAW10: %u frame(s) collected", f.name, f.part, r.width, r.height, r.bufDone);
  ops.note("route: %s (%s); bus %#llx -> pa %#llx, %llu bytes (frame %u = %u x %u + a guard)", routeName(r.route), r.routeWhy ? r.routeWhy : "-",
           (unsigned long long)r.busAddr, (unsigned long long)r.pa, (unsigned long long)r.bytes, r.frameBytes, padded, r.height);
  ops.note("versions: csid-lite0 %08x tfe-lite0 %08x csiphy%u %08x; settle %u; lane table %u written, %u skipped; sensor %u table writes, "
           "%u controls (pattern %u, gain %u)",
           r.csidVersion, r.tfeVersion, f.csiphy, r.phyVersion, r.settle, r.phyWritten, r.phySkipped, r.tableWrites, r.controlWrites,
           pattern ? 1u : 0u, gain);
  if (!r.streamed) return;
  if (r.aeVerdict != AeVerdict::none)
    ops.note("ae: %u sample(s) over %u frames, %u control writes: %s; the frames below at exposure %u gain %u", r.aeCount, r.aeFrames,
             r.aeWrites, aeVerdictName(r.aeVerdict), r.exposure, r.gain);
  ops.note("stream: before stream-on: top %08x buf-done %08x csi2-rx %08x rdi0 %08x (cleared)", r.preTop, r.preBuf, r.preRx, r.preRdi);
  ops.note("stream: %u frame(s) (BUF_DONE) in %llu us: the first after %llu us, the last interval %llu us; SOF %u EOF %u RUP_DONE %u; "
           "stale BUF_DONE %u; late %u; %u passes",
           r.bufDone, (unsigned long long)r.streamUs, (unsigned long long)r.firstFrameUs, (unsigned long long)r.lastIntervalUs, r.sof,
           r.eof, r.rupDone, r.staleBufDone, r.lateFrames, r.passes);
  for (unsigned i = 0; i < r.bufDone && i < StreamResult::kFrameLog; ++i)
    ops.note("stream: frame %u: SOF +%llu us, EOF +%llu us, BUF_DONE +%llu us; rdi0 %08x csi2-rx %08x since the frame before", i + 1,
             (unsigned long long)r.sofUs[i], (unsigned long long)r.eofUs[i], (unsigned long long)r.bufUs[i], r.frameRdi[i], r.frameRx[i]);
  ops.note("irq seen: top %08x buf-done %08x csi2-rx %08x rdi0 %08x (error bits %08x); first csi2-rx word %08x at +%llu us, first rdi0 "
           "error %08x at +%llu us",
           r.topOr, r.bufOr, r.rxOr, r.rdiOr, r.rdiOr & kRdiErrors, r.rxFirst, (unsigned long long)r.rxFirstUs, r.rdiErrFirst,
           (unsigned long long)r.rdiErrFirstUs);
  for (unsigned k = 0; k < 2; ++k) {
    const uint32_t *w = k ? r.phyStatus : r.phyStatusFirst;
    if (!k && !r.phyFirstRead) continue;
    ops.note("csiphy%u status 0-10 %s: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x", f.csiphy,
             k ? "at the end" : "at the first frame", w[0] & 0xff, w[1] & 0xff, w[2] & 0xff, w[3] & 0xff,
             w[4] & 0xff, w[5] & 0xff, w[6] & 0xff, w[7] & 0xff, w[8] & 0xff, w[9] & 0xff, w[10] & 0xff);
  }
  if (r.faultRead)
    ops.note("smmu: the window's bank FSR %08x FAR %08x%08x FSYNR0 %08x GFSR %08x (%s)", r.fault.fsr, r.fault.farHi, r.fault.farLo,
             r.fault.fsynr0, r.fault.gfsr, (r.fault.fsr & iova::kFsrFaults) ? "a fault: the write master left the buffer" : "no fault");
  const FrameStats &s = r.stats;
  if (!s.done) return;
  ops.note("frame: written %llu bytes (%u unpadded, %u padded lines), stride %u; guard %s", (unsigned long long)s.written, bpl * r.height,
           padded * r.height, s.stride, s.guardIntact ? "intact" : "DAMAGED");
  if (!s.guardIntact) ops.note("frame: the guard's first changed byte at +%u: the write master wrote past the frame", s.guardFirstBad);
  static const char *const pos[4] = {"r0c0", "r0c1", "r1c0", "r1c1"};
  for (unsigned p = 0; p < 4; ++p)
    ops.note("frame: %s min %u mean %u max %u; histogram (128 a bin) %u %u %u %u %u %u %u %u", pos[p], s.ch[p].min, s.ch[p].mean(), s.ch[p].max,
             s.ch[p].hist[0], s.ch[p].hist[1], s.ch[p].hist[2], s.ch[p].hist[3], s.ch[p].hist[4], s.ch[p].hist[5], s.ch[p].hist[6],
             s.ch[p].hist[7]);
  // (each line under 240 characters: the console cuts a line at 255 with its prefix, and loses its newline: c3r's camcc lines)
  ops.note("frame: bands r0c0/r0c1/r1c0/r1c1: b0 %u/%u/%u/%u b1 %u/%u/%u/%u b2 %u/%u/%u/%u b3 %u/%u/%u/%u "
           "b4 %u/%u/%u/%u b5 %u/%u/%u/%u b6 %u/%u/%u/%u b7 %u/%u/%u/%u",
           s.band[0][0], s.band[0][1], s.band[0][2], s.band[0][3], s.band[1][0], s.band[1][1], s.band[1][2], s.band[1][3], s.band[2][0],
           s.band[2][1], s.band[2][2], s.band[2][3], s.band[3][0], s.band[3][1], s.band[3][2], s.band[3][3], s.band[4][0], s.band[4][1],
           s.band[4][2], s.band[4][3], s.band[5][0], s.band[5][1], s.band[5][2], s.band[5][3], s.band[6][0], s.band[6][1], s.band[6][2],
           s.band[6][3], s.band[7][0], s.band[7][1], s.band[7][2], s.band[7][3]);
  char hex[2 * 32 + 1];
  ops.note("frame: first %u bytes %s", unsigned(sizeof s.head), hexBytes(hex, s.head, sizeof s.head));
  for (unsigned k = 0; k < 5; ++k)
    ops.note("frame: row %u: %u of %u bytes not the fill; first 16 %s", s.rowIndex[k], s.rowNonzero[k], s.bpl, hexBytes(hex, s.rowHead[k], 16));
}

template <class O>
class Stream {
 public:
  Stream(O &ops, Session<O> &session, const StreamOptions &opt) : ops(ops), s(session), opt(opt) {}
  O &ops;
  Session<O> &s;
  StreamOptions opt;

  // The result is the stream's own (valid while it lives; a StreamResult is 1.5 KiB, never copied onto the camera thread's stack).
  const StreamResult &run(Sensor which, const Loader &loader, const Pmic &pmic, const SurveyOptions &so, Survey &survey)
  {
    if (u_.dma || quarantined_) return r_;   // an unsafe previous stop still owns this DMA
    renew(r_);
    renew(u_);
    renew(d_);
    renew(plan_);
    renew(window_);
    rup_ = 0;
    wmEver_ = false;
    mode_ = nullptr;
    aeStride_ = 0;
    sofTicks_ = sequence_ = completedSequence_ = 0;
    liveGuardIntact_ = true;
    targetPending_ = quarantined_ = false;
    guardBadValue_ = 0xa5;
    targets_ = 1;
    armed_ = kNone;
    done_ = guardBadTarget_ = 0;
    arming_ = true;
    draining_ = false;
    second_ = 0;
    for (Target &t : target_) t = Target();
    r_.attempted = true;
    r_.which = which;
    if (which != Sensor::rear && which != Sensor::front) {
      fail(kStepL3Sensor, StreamFailure::refused, "unknown sensor");
      r_.cleanOff = true;
      return r_;
    }
    rear_ = which == Sensor::rear;
    f_ = &kSensors[rear_ ? 0 : 1];
    const auto mode = erhaicamera::mode(rear_ ? erhaicamera::Sensor::rear : erhaicamera::Sensor::front, !opt.full);
    r_.width = mode.width;
    r_.height = mode.height;
    if (opt.pattern) {
      fail(kStepL3Sensor2, StreamFailure::refused, "SmartSens test pattern is not implemented");
      r_.cleanOff = true;
      return r_;
    }
    mode_ = tableMode(rear_ ? "sc1300cs" : "sc820cs", r_.width, r_.height);
    if (!mode_) {
      fail(kStepL3Sensor2, StreamFailure::table, "the mode's parameters are missing");
      r_.cleanOff = true;
      return r_;
    }
    if (up(which, loader, pmic, so, survey)) {
      stream();
      if (!quarantined_) stop();
      if (opt.live) {
        if (!quarantined_ && r_.wmStopped) checkLiveDma(kStepL3Stats);
      } else if (!quarantined_) {
        statistics();
      }
    } else if (u_.streaming || u_.wm) {
      stop();
    }
    if (u_.route && !quarantined_) {   // preserve the first fault across quarantine
      readDmaFault();
      if (opt.live && (r_.fault.fsr & iova::kFsrFaults)) {
        quarantineDma();
        fail(kStepL3Stats, StreamFailure::smmu, "live DMA translation fault; resources quarantined");
      } else if (opt.liveDiagnostics && r_.streamed && r_.wmStopped) {
        ops.note("dma final sensor=%u phase=%s frames=%u guard=intact fsr=%08x", rear_ ? 1 : 2,
                 livePhase(), r_.bufDone, r_.fault.fsr);
      }
    }
    if (!quarantined_) {
      if (r_.stats.done && r_.stats.guardIntact && !r_.failedStep && !(r_.fault.fsr & iova::kFsrFaults))
        ops.frameReady(d_.cpu, r_);
      reportStream(ops, r_, opt.pattern, opt.gain);
      down();
    } else {
      // Keep the translating bank, tables, DMA lease, clocks and rails pinned.
      // No speculative clock/power teardown with unconfirmed bus ownership.
      ops.note("dma quarantine sensor=%u pending=%u wm-stopped=%u bytes=%llu policy=live-dma-fence-v1", rear_ ? 1 : 2,
               targetPending_, r_.wmStopped, (unsigned long long)r_.bytes);
    }
    r_.sensor = s.result();
    r_.ok = !r_.failedStep && !(r_.fault.fsr & iova::kFsrFaults) && r_.cleanOff &&
            (opt.live ? liveGuardIntact_ : r_.bufDone >= opt.frames && r_.stats.done && r_.stats.guardIntact);
    return r_;
  }

  // ------------------------------------------------------------------------------------------------------ the allowlist
  bool writable(uint64_t pa) const
  {
    if (pa == kGcc + kGccCameraHfAxi) return true;
    if (pa >= kCamCc + kCcPll0 && pa <= kCamCc + kCcPll0 + 0x30 && !(pa & 3)) return true;
    for (unsigned i = 0; i < kL3RcgCount; ++i) {
      const uint64_t base = kCamCc + rcgOf(i);
      if (pa == base || pa == base + kRcgCfg) return true;
    }
    for (unsigned i = 0; i < kL3BranchCount; ++i)
      if (pa == kCamCc + branchOf(i)) return true;
    const uint64_t phy = csiphyBase(f_->csiphy);
    if (pa >= phy && pa < phy + kCsiphyBytes && !(pa & 3)) return true;
    if (pa >= kCsidLite0 && pa < kCsidLite0 + kCsidLiteBytes && !(pa & 3)) return true;
    if (pa == kTfeLite0 + kTfeCgcOverride || pa == kTfeLite0 + kTfeTestBus) return true;
    if (pa >= kTfeLite0 + kWm0 && pa < kTfeLite0 + kWm0 + 0x100 && !(pa & 3)) return true;
    if (pa >= kSmmu && pa < kSmmu + kSmmuBytes) return smmuWritable(plan_, uint32_t(pa - kSmmu));
    return false;
  }

 private:
  // --------------------------------------------------------------------------------------------------------- stores
  bool put(uint64_t pa, uint32_t v, const char *what)
  {
    if (!writable(pa)) {
      ++r_.refusedStores;
      ops.note("REFUSED store %08x to %#llx (%s): not on level 3's allowlist", v, (unsigned long long)pa, what);
      return false;
    }
    ++r_.writes;
    ops.wr(pa, v, what);
    return true;
  }
  bool putQuiet(uint64_t pa, uint32_t v)
  {
    if (!writable(pa)) {
      ++r_.refusedStores;
      return false;
    }
    ++r_.quietWrites;
    ops.wrQuiet(pa, v);
    return true;
  }
  bool poll(uint64_t pa, uint32_t mask, uint32_t want, unsigned us)
  {
    for (unsigned waited = 0;; ++waited) {
      r_.lastValue = ops.rd(pa);
      if ((r_.lastValue & mask) == want) return true;
      if (waited >= us) return false;
      ops.udelay(1);
    }
  }
  bool fail(int step, StreamFailure f, const char *why = nullptr)
  {
    if (!r_.failedStep) {
      r_.failedStep = -step;
      r_.failure = f;
      r_.why = why;
      ops.note("stream failed step=%d reason=%s detail=%s last=%08x", step, streamFailureName(f), why ? why : "-", r_.lastValue);
    }
    return false;
  }
  bool stopHere(int step)
  {
    checkpoint(step);
    if (opt.live && ops.liveCancelled()) return true;
    return opt.stopAt && step >= opt.stopAt ? !fail(step, StreamFailure::stopped) : false;
  }

  void checkpoint(int step)
  {
    const unsigned sensor = rear_ ? 1 : 2;
    switch (step) {
    case kStepL3Sensor:
      ops.note("checkpoint step=%d sensor=%u id=%04x mclk-hz=%u", step, sensor, s.result().id, s.result().mclkHz);
      break;
    case kStepL3Bus:
    case kStepL3Axi:
      ops.note("checkpoint step=%d sensor=%u mm1=%u hf-axi=%08x", step, sensor, u_.mm1, ops.rd(kGcc + kGccCameraHfAxi));
      break;
    case kStepL3Pll:
      ops.note("checkpoint step=%d sensor=%u pll-mode=%08x opmode=%08x l=%08x", step, sensor,
               ops.rd(kCamCc + kCcPll0), ops.rd(kCamCc + kCcPll0 + kPllOpmode), ops.rd(kCamCc + kCcPll0 + kTaycanL));
      break;
    case kStepL3Clocks:
      ops.note("checkpoint step=%d sensor=%u ife-lite=%08x csid=%08x phy=%08x timer-cfg=%08x", step, sensor,
               ops.rd(kCamCc + kCcIfeLite), ops.rd(kCamCc + kCcIfeLiteCsid),
               ops.rd(kCamCc + csiphyBranch(f_->csiphy)), ops.rd(kCamCc + csiTimerRcg(f_->csiphy) + kRcgCfg));
      break;
    case kStepL3Versions:
      ops.note("checkpoint step=%d sensor=%u csid-version=%08x tfe-version=%08x", step, sensor, r_.csidVersion, r_.tfeVersion);
      break;
    case kStepL3Smmu:
    case kStepL3Memory:
      ops.note("checkpoint step=%d sensor=%u group=%u smr=%08x s2cr=%08x bus=%#llx pa=%#llx bytes=%llu", step, sensor, plan_.slot,
               ops.rd(kSmmu + iova::smrOffset(plan_.slot)), ops.rd(kSmmu + iova::s2crOffset(plan_.slot)),
               (unsigned long long)r_.busAddr, (unsigned long long)d_.pa, (unsigned long long)d_.bytes);
      break;
    case kStepL3CsidReset:
      ops.note("checkpoint step=%d sensor=%u csid-top=%08x", step, sensor, ops.rd(kCsidLite0 + kCsidTopStatus));
      break;
    case kStepL3Wm:
      ops.note("checkpoint step=%d sensor=%u wm-cfg=%08x addr=%08x incr=%08x", step, sensor,
               ops.rd(kTfeLite0 + kWm0 + kWmCfg), ops.rd(kTfeLite0 + kWm0 + kWmImageAddr), ops.rd(kTfeLite0 + kWm0 + kWmFrameIncr));
      break;
    case kStepL3Csid:
      ops.note("checkpoint step=%d sensor=%u rx-cfg0=%08x rdi-cfg0=%08x cfg1=%08x ctrl=%08x", step, sensor,
               ops.rd(kCsidLite0 + kCsidRxCfg0), ops.rd(kCsidLite0 + kCsidRdiCfg0),
               ops.rd(kCsidLite0 + kCsidRdiCfg1), ops.rd(kCsidLite0 + kCsidRdiCtrl));
      break;
    case kStepL3Phy:
      ops.note("checkpoint step=%d sensor=%u phy=%u version=%08x ctrl5=%08x ctrl6=%08x settle=%u writes=%u", step, sensor,
               f_->csiphy, r_.phyVersion, ops.rd(ctrl(5)), ops.rd(ctrl(6)), r_.settle, r_.phyWritten);
      break;
    case kStepL3Sensor2:
      ops.note("checkpoint step=%d sensor=%u table-writes=%u controls=%u readback=%u exposure=%u gain=%u", step, sensor,
               r_.tableWrites, r_.controlWrites, r_.readBack, r_.readExposure, r_.readGain);
      break;
    }
  }

  uint32_t rcgOf(unsigned i) const { return i == kL3RcgTimer ? csiTimerRcg(f_->csiphy) : kL3Rcgs[i].off; }
  uint32_t branchOf(unsigned i) const
  {
    return i == kL3BranchPhy ? csiphyBranch(f_->csiphy) : i == kL3BranchTimer ? csiTimerBranch(f_->csiphy) : kL3Branches[i].off;
  }
  uint64_t common() const { return csiphyBase(f_->csiphy) + kCsiphyTableCommon; }
  uint64_t ctrl(unsigned n) const { return common() + 4u * n; }
  uint64_t status(unsigned n) const { return common() + kCsiphyTableStatus + 4u * n; }

  // The shared-RCG switch (level 2's rcgSet): the root forced on, CFG, UPDATE, the root released.
  bool rcgSet(uint64_t base, uint32_t cfg, const char *what)
  {
    if (!put(base, ops.rd(base) | kRcgRootEn, "RCG CMD: ROOT_EN (forced on for the switch)")) return false;
    bool ok = poll(base, kRcgRootOff, 0, kRcgUpdatePolls);
    if (ok) {
      ok = put(base + kRcgCfg, (ops.rd(base + kRcgCfg) & ~kRcgCfgMask) | cfg, what);
      ok = ok && put(base, ops.rd(base) | kRcgUpdate, "RCG CMD: UPDATE");
      ok = ok && poll(base, kRcgUpdate, 0, kRcgUpdatePolls);
    }
    put(base, ops.rd(base) & ~kRcgRootEn, "RCG CMD: ROOT_EN released");
    return ok;
  }

  // --------------------------------------------------------------------------------------------------------------- up
  bool up(Sensor which, const Loader &loader, const Pmic &pmic, const SurveyOptions &so, Survey &survey)
  {
    ops.step(kStepL3Sensor, "the sensor: level 2's power-up and chip ID (TITAN_TOP, CAMCC's domains, the rear's MCLK at 24 MHz)");
    if (!s.begin(which, loader, pmic, so, survey)) return fail(kStepL3Sensor, StreamFailure::sensor, failureName(s.result().failure));
    {   // the chip ID now (level 2's line comes after the power-down: c3rp/c3r never printed it)
      const SensorResult &id = s.result();
      ops.note("%s %s: chip ID %#06x (expected %#06x): OK over %s after %u tr%s; MCLK %u Hz", f_->name, f_->part, id.id, f_->idValue, id.bus,
               id.tries, id.tries == 1 ? "y" : "ies", id.mclkHz);
    }
    if (opt.live && s.viaCci()) ops.lensChanged(s.lens());
    if (!s.ownsTitan()) return fail(kStepL3Sensor, StreamFailure::refused, "TITAN_TOP was already on (someone else's CAMSS)");
    if (stopHere(kStepL3Sensor)) return false;

    ops.step(kStepL3Bus, "MM1 on (the camera NoC; the shared multimedia votes)");
    if (ops.mmBus(true)) return fail(kStepL3Bus, StreamFailure::votes);
    u_.mm1 = true;
    checkpoint(kStepL3Bus);
    ops.step(kStepL3Axi, "GCC camera HF AXI on (where off; halt check skipped, as Linux)");
    const uint32_t axi = ops.rd(kGcc + kGccCameraHfAxi);
    if (!branchEnabled(axi)) {
      ops.gccLock(true);
      const bool ok = put(kGcc + kGccCameraHfAxi, axi | kCbcrEnable, "GCC camera HF AXI: CLK_ENABLE");
      ops.gccLock(false);
      if (!ok) return fail(kStepL3Axi, StreamFailure::allowlist);
      u_.hfAxi = true;
    }
    if (stopHere(kStepL3Axi)) return false;

    ops.step(kStepL3Pll, "CAMCC PLL0 1200 MHz (Linux's configuration when not running), RUN, LOCK_DET, outputs, OUTCTRL");
    if (!pll0On()) return false;
    if (stopHere(kStepL3Pll)) return false;

    ops.step(kStepL3Clocks, "the clock sources (cphy_rx, the PHY timer, ife_lite, ife_lite_csid 400 MHz; camnoc_rt_axi 200 MHz), the branches");
    for (unsigned i = 0; i < kL3RcgCount; ++i) {
      const uint64_t base = kCamCc + rcgOf(i);
      const uint32_t cfg = ops.rd(base + kRcgCfg);
      if ((cfg & kRcgCfgMask) == kL3Rcgs[i].cfg) continue;
      u_.rcg[i] = true;
      u_.rcgCfg[i] = cfg;
      if (!rcgSet(base, kL3Rcgs[i].cfg, kL3Rcgs[i].name)) return fail(kStepL3Clocks, StreamFailure::rcg, kL3Rcgs[i].name);
    }
    for (unsigned i = 0; i < kL3BranchCount; ++i) {
      const uint64_t cbcr = kCamCc + branchOf(i);
      const uint32_t v = ops.rd(cbcr);
      if (branchEnabled(v) && (branchRunning(v) || !kL3Branches[i].halt)) continue;
      u_.branch[i] = true;
      if (!put(cbcr, v | kCbcrEnable, kL3Branches[i].name)) return fail(kStepL3Clocks, StreamFailure::allowlist);
      if (kL3Branches[i].halt && !poll(cbcr, kCbcrClkOff, 0, kBranchPollUs))
        return fail(kStepL3Clocks, StreamFailure::branch, kL3Branches[i].name);
    }
    if (stopHere(kStepL3Clocks)) return false;

    ops.step(kStepL3Versions, "CSID-lite0 and TFE-lite0 HW_VERSION");
    r_.csidVersion = ops.rd(kCsidLite0);
    r_.tfeVersion = ops.rd(kTfeLite0);
    ops.note("csid-lite0 HW_VERSION %08x, tfe-lite0 HW_VERSION %08x", r_.csidVersion, r_.tfeVersion);
    if (stopHere(kStepL3Versions)) return false;

    ops.step(kStepL3Smmu, "the SMMU route of stream 0x1c00 on apps_smmu 0x15000000 (as the boot chain left it, else our window)");
    {
    typename O::SmmuGuard smmuGuard(ops);
    if (!smmuGuard.held) return fail(kStepL3Smmu, StreamFailure::smmu, "SMMU lock busy");
    plan_ = planRoute(kSmmuBytes, [this](uint32_t off) { return ops.rd(kSmmu + off); });
    r_.route = plan_.route;
    r_.routeWhy = plan_.why;
    if (plan_.route == Route::window) {   // what the release puts back (CameraSmmu.h: only what this SMMU accepts)
      ops.note("smmu: window: group %u (found smr %08x s2cr %08x%s), bank %u of %u (found sctlr %08x cbar %08x%s cba2r %08x; tcr %08x "
               "ttbr0 %08x%08x mair0 %08x)",
               plan_.slot, plan_.foundSmr, plan_.foundS2cr, s2crRestorable(plan_.foundS2cr, plan_.window.banks) ? "" : ": not restorable",
               plan_.bank, plan_.window.banks, plan_.foundSctlr, plan_.foundCbar, cbarRestorable(plan_.foundCbar, plan_.window.idr0) ? "" : ": not restorable",
               plan_.foundCba2r, plan_.foundBank[1], plan_.foundBank[3], plan_.foundBank[2], plan_.foundBank[7]);
    } else {
      ops.note("smmu: route %s (%s): group %u smr %08x s2cr %08x", routeName(plan_.route), plan_.why ? plan_.why : "-", plan_.slot,
               plan_.smr, plan_.s2cr);
    }
    if (plan_.route != Route::window)
      return fail(kStepL3Smmu, StreamFailure::refused,
                  plan_.route == Route::bypass ? "RAW DMA requires a bounded translating window" : plan_.why);
    if (stopHere(kStepL3Smmu)) return false;

    ops.step(kStepL3Memory, "the frame buffer (stride x height + a guard, 4 KiB L3 pages), filled, cleaned to the PoC; the window applied");
    FrameLayout layout;
    if (!frameLayout(r_.width, r_.height, layout))
      return fail(kStepL3Memory, StreamFailure::memory, "the mode does not fit the guarded RAW10 window");
    r_.frameBytes = layout.payload;
    r_.bytes = layout.arena;
    // Live with two targets (binning): A and B with their guards in the same window; full readout does not fit (single).
    PairLayout pair;
    if (opt.live && pairLayout(r_.width, r_.height, pair)) {
      targets_ = 2;
      r_.bytes = pair.arena;
      second_ = pair.second;
    }
    r_.liveTargets = opt.live ? targets_ : 0;
    if (!ops.dmaAlloc(r_.bytes, true, d_)) return fail(kStepL3Memory, StreamFailure::memory);
    u_.dma = true;
    const uint32_t needPages = uint32_t(r_.bytes / kIovaPageBytes);
    const unsigned needTablePages = iova::tablePagesForRange(kIovaWindowBase, uint32_t(r_.bytes));
    if (!d_.cpu || !d_.pagePas || d_.pageCount < needPages || d_.bytes < r_.bytes ||
        !d_.tables || !d_.tablePa || (d_.tablePa & 0xfffu) || d_.tablePages < needTablePages ||
        d_.tableBytes < uint64_t(needTablePages) * kIovaPageBytes)
      return fail(kStepL3Memory, StreamFailure::memory, "invalid DMA allocation");
    const uint64_t paLimit = 1ull << iova::kPaBits[plan_.window.pasize];
    r_.pa = d_.pagePas[0];
    target_[0].cpu = d_.cpu;
    if (targets_ == 2) {
      target_[1].cpu = d_.cpu + second_;
      memset(d_.cpu, 0, r_.frameBytes);
      memset(d_.cpu + r_.frameBytes, 0xa5, size_t(second_ - r_.frameBytes));
      memset(d_.cpu + second_, 0, r_.frameBytes);
      memset(d_.cpu + second_ + r_.frameBytes, 0xa5, size_t(r_.bytes - second_ - r_.frameBytes));
    } else {
      memset(d_.cpu, 0, r_.frameBytes);
      memset(d_.cpu + r_.frameBytes, 0xa5, size_t(r_.bytes - r_.frameBytes));
    }
    ops.cacheClean(d_.cpu, r_.bytes);
    {
      if (!iova::buildPageWindow(window_, d_.tables, d_.tablePagePa, d_.tablePages, d_.pagePas, needPages,
                                 kIovaWindowBase, paLimit))
        return fail(kStepL3Memory, StreamFailure::smmu, "the window's table does not translate the buffer");
      for (uint32_t i = 0; i < needPages; ++i) {
        if (iova::translate(window_, uint64_t(kIovaWindowBase) + uint64_t(i) * kIovaPageBytes) != d_.pagePas[i])
          return fail(kStepL3Memory, StreamFailure::smmu, "the window's table does not translate every page");
      }
      if (iova::translate(window_, kIovaWindowBase - kIovaPageBytes) != 0 ||
          iova::translate(window_, kIovaWindowBase + r_.bytes - 1) != d_.pagePas[needPages - 1] + (kIovaPageBytes - 1) ||
          iova::translate(window_, kIovaWindowBase + r_.bytes) != 0)
        return fail(kStepL3Memory, StreamFailure::smmu, "the window's guard bounds failed");
      ops.cacheClean(d_.tables, d_.tableBytes);
      u_.route = true;
      unsigned spins = 0;
      const char *e = iova::apply(plan_.window, kCamStream, window_.tablePa, [this](uint32_t off) { return ops.rd(kSmmu + off); },
                                  [this](uint32_t off, uint32_t v) { put(kSmmu + off, v, "SMMU: the window"); },
                                  [this, &spins]() {
                                    ops.udelay(1);
                                    return ++spins > 10000;
                                  });
      if (opt.liveDiagnostics)
        ops.note("dma context sensor=%u phase=%s bank=%u sctlr=%08x policy=terminate-poll applied=%u", rear_ ? 1 : 2,
                 livePhase(), plan_.bank, ops.rd(kSmmu + plan_.window.cb + iova::kCbSctlr), !e);
      if (e) return fail(kStepL3Memory, StreamFailure::smmu, e);
      r_.busAddr = kIovaWindowBase;
      target_[0].bus = r_.busAddr;
      if (targets_ == 2) target_[1].bus = r_.busAddr + second_;
    }
    } // Release the SMMU transaction lock before receiver setup and streaming.
    if (stopHere(kStepL3Memory)) return false;

    ops.step(kStepL3CsidReset, "CSID-lite0 reset (RST_DONE within 500 ms)");
    const uint64_t c = kCsidLite0;
    if (!resetCsid()) return fail(kStepL3CsidReset, StreamFailure::csidReset);
    if (stopHere(kStepL3CsidReset)) return false;

    ops.step(kStepL3Wm, "TFE-lite0 write master 0: frame mode, the frame increment, the buffer's address");
    const uint64_t t = kTfeLite0, wm = kTfeLite0 + kWm0;
    u_.wm = true;
    wmEver_ = true;
    put(t + kTfeCgcOverride, kWmCgcAll, "TFE bus CGC override: all");
    put(t + kTfeTestBus, 0, "TFE bus test bus: off");
    put(wm + kWmFrameIncr, r_.frameBytes >> 8, "WM0 FRAME_INCR: stride x height >> 8");
    put(wm + kWmImageCfg0, 0xffff, "WM0 IMAGE_CFG_0: the default width");
    put(wm + kWmImageCfg2, 0xffff, "WM0 IMAGE_CFG_2: the default stride");
    put(wm + kWmPacker, 0, "WM0 PACKER_CFG: 0");
    put(wm + kWmSubPeriod, 0, "WM0 IRQ subsample period 0");
    put(wm + kWmSubPattern, 1, "WM0 IRQ subsample pattern 1");
    put(wm + kWmPrefetch, 1, "WM0 MMU prefetch on");
    put(wm + kWmPrefetchMax, 0xffffffffu, "WM0 MMU prefetch max offset");
    put(wm + kWmCfg, kWmEnable | kWmFrameMode, "WM0 CFG: enable, frame mode");
    put(wm + kWmImageAddr, uint32_t(r_.busAddr >> 8), "WM0 IMAGE_ADDR: the buffer >> 8");
    if (stopHere(kStepL3Wm)) return false;

    u_.csid = true;
    ops.step(kStepL3Csid, "CSID-lite0: RX (4 lanes, the PHY, lane map 3210), RDI0 RAW10 payload-only MIPI-packed, masks, AUP/RUP x2, start");
    put(c + kCsidRxCfg0, csidRxCfg0(f_->lanes, f_->csiphy), "CSID RX_CFG0: lanes - 1, lane map, PHY + 1");
    put(c + kCsidRxCfg1, 1, "CSID RX_CFG1: ECC correction");
    put(c + kCsidRdiCfg0, kRdiCfg0Base, "CSID RDI0 CFG0: RAW10 (0x2b), payload only, VC 0, timestamps");
    if (opt.liveDiagnostics)
      put(c + kCsidRdiMeasureCtrl, ops.rd(c + kCsidRdiMeasureCtrl) & ~kRdiMeasureCompare, "CSID RDI0: disable dimension comparisons");
    put(c + kCsidRdiCfg1, kRdiCfg1Mipi | (opt.liveDiagnostics ? kRdiMeasureEnable : 0), "CSID RDI0 CFG1: MIPI packing");
    put(c + kCsidRdiCtrl, 0, "CSID RDI0 CTRL: 0");
    put(c + kCsidRdiCfg0, ops.rd(c + kCsidRdiCfg0) | kRdiCfg0Enable, "CSID RDI0 CFG0: enable");
    put(c + kCsidRxMask, 0, "CSID CSI2 RX IRQ mask: none");
    put(c + kCsidRdiMask, kRdiStreamIrqs, "CSID RDI0 IRQ mask: SOF");
    put(c + kCsidTopMask, kCsidStreamIrqs, "CSID TOP_IRQ_MASK: RDI0, BUF_DONE");
    if (opt.live) {
      // Queue exactly one target. Repeating the AUP would permit hardware to
      // write the same address again while CPU consumption is in progress.
      put(c + kCsidRupAup, kCsidAupRdi0, "CSID RUP_AUP: single private DMA target");
      targetPending_ = true;
      armed_ = 0;   // target_[0]
      put(c + kCsidRupAup, kCsidRupRdi0, "CSID RUP_AUP: RUP RDI0");
      put(c + kCsidRupAup, kCsidRupRdi0, "CSID RUP_AUP: RUP RDI0");
    } else for (unsigned k = 0; k < 2; ++k) {
      rup_ |= kCsidAupRdi0;
      put(c + kCsidRupAup, rup_, "CSID RUP_AUP: AUP RDI0");
      rup_ |= kCsidRupRdi0;
      put(c + kCsidRupAup, rup_, "CSID RUP_AUP: RUP RDI0");
    }
    put(c + kCsidRdiCtrl, 1, "CSID RDI0 CTRL: start");
    if (stopHere(kStepL3Csid)) return false;

    ops.step(kStepL3Phy, "the CSIPHY: reset, version, lanes, the lane table with the settle count, interrupts masked");
    u_.phy = true;
    put(ctrl(0), 1, "CSIPHY CTRL0: reset");
    ops.udelay(kCsiphyResetUs);
    put(ctrl(0), 0, "CSIPHY CTRL0: out of reset");
    put(ctrl(6), kCsiphyShowRevId, "CSIPHY CTRL6: SHOW_REV_ID");
    r_.phyVersion = (ops.rd(status(12)) & 0xffu) | (ops.rd(status(13)) & 0xffu) << 8 | (ops.rd(status(14)) & 0xffu) << 16 |
                    (ops.rd(status(15)) & 0xffu) << 24;
    r_.settle = csiphySettle(f_->linkHz, kL3Rcgs[kL3RcgTimer].hz);
    put(ctrl(5), csiphyLaneMask(f_->lanes), "CSIPHY CTRL5: clock enable, data lanes 0-3");
    put(ctrl(6), kCsiphyPwrdnB, "CSIPHY CTRL6: COMMON_PWRDN_B");
    put(ctrl(7), kCsiphyCtrl7, "CSIPHY CTRL7: 2");
    put(ctrl(0), 0, "CSIPHY CTRL0: 0");
    const uint64_t phy = csiphyBase(f_->csiphy);
    for (const CsiphyLaneReg &e : kCsiphyLaneRegs) {
      if (e.kind == 4 || e.kind == 7) {   // dnp, skew calibration: not written (as the driver)
        ++r_.phySkipped;
        continue;
      }
      if (!putQuiet(phy + e.offset, e.kind == 2 ? r_.settle : e.value)) return fail(kStepL3Phy, StreamFailure::allowlist);
      ++r_.phyWritten;
      if (e.delayUs) ops.udelay(e.delayUs);
    }
    for (unsigned n = 11; n <= 21; ++n) putQuiet(ctrl(n), 0);
    ops.note("csiphy%u: version %08x; the lane table: %u entries written (settle %u for %u Hz), %u skipped (skew calibration); "
             "interrupts masked",
             f_->csiphy, r_.phyVersion, r_.phyWritten, r_.settle, f_->linkHz, r_.phySkipped);
    if (stopHere(kStepL3Phy)) return false;

    ops.step(kStepL3Sensor2, "SmartSens mode, exposure, gain and stream on");
    if (!sensorTables()) return false;
    return true;
  }

  bool pll0On()
  {
    const uint64_t p = kCamCc + kCcPll0;
    const uint32_t mode = ops.rd(p), opmode = ops.rd(p + kPllOpmode);
    if (pllRunning(mode, opmode)) {
      if ((ops.rd(p + kTaycanL) & 0xffffu) != (kPll0LVal & 0xffffu))
        return fail(kStepL3Pll, StreamFailure::pll, "PLL0 runs at another rate (someone else's)");
      ops.note("pll0: found running at Linux's rate: used as it is");
      return true;
    }
    if (ops.rd(p + kTaycanUserCtl) & (1u << 25)) return fail(kStepL3Pll, StreamFailure::pll, "PLL0 in FSM vote mode");
    // Match Linux camcc-sm8750.c / clk_lucid_evo_pll_configure: configure once, never rewrite while RESET_N is high on standby reopen.
    const bool configured = (mode & kPllResetN) && !(mode & kPllOutctrl) && !(opmode & 1u) &&
                            ops.rd(p + kTaycanL) == kPll0LVal && ops.rd(p + kTaycanAlpha) == kPll0Alpha &&
                            ops.rd(p + kTaycanConfigCtl) == kPll0ConfigCtl &&
                            ops.rd(p + kTaycanConfigCtlU) == kPll0ConfigCtlU &&
                            ops.rd(p + kTaycanConfigCtlU1) == kPll0ConfigCtlU1 &&
                            (ops.rd(p + kTaycanUserCtl) & ~kPllOutputs) == kPll0UserCtl &&
                            ops.rd(p + kTaycanUserCtlU) == kPll0UserCtlU;
    if (!configured) {
      if (mode & (kPllResetN | kPllOutctrl)) put(p, mode & ~(kPllResetN | kPllOutctrl), "PLL0 MODE: assert reset before configure");
      put(p + kTaycanL, kPll0LVal, "PLL0 L_VAL: 0x3e, CAL_L 0x44");
      put(p + kTaycanAlpha, kPll0Alpha, "PLL0 ALPHA: 0x8000 (1200 MHz)");
      put(p + kTaycanConfigCtl, kPll0ConfigCtl, "PLL0 CONFIG_CTL");
      put(p + kTaycanConfigCtlU, kPll0ConfigCtlU, "PLL0 CONFIG_CTL_U");
      put(p + kTaycanConfigCtlU1, kPll0ConfigCtlU1, "PLL0 CONFIG_CTL_U1");
      put(p + kTaycanUserCtl, kPll0UserCtl, "PLL0 USER_CTL: even /2, odd /3");
      put(p + kTaycanUserCtlU, kPll0UserCtlU, "PLL0 USER_CTL_U");
      put(p, ops.rd(p) & ~kPllOutctrl, "PLL0 MODE: OUTCTRL off");
      put(p + kPllOpmode, 0, "PLL0 OPMODE: standby");
      put(p, ops.rd(p) | kPllResetN, "PLL0 MODE: RESET_N");
      u_.pllConfigured = true;
    }
    u_.pll = true;
    put(p, ops.rd(p) | kPllResetN, "PLL0 MODE: RESET_N");
    put(p + kPllOpmode, 1, "PLL0 OPMODE: run");
    if (!poll(p, kPllLockDet, kPllLockDet, kPllLockUs)) return fail(kStepL3Pll, StreamFailure::pll, "no LOCK_DET within 1.5 ms");
    put(p + kTaycanUserCtl, ops.rd(p + kTaycanUserCtl) | kPllOutputs, "PLL0 USER_CTL: outputs on");
    put(p, ops.rd(p) | kPllOutctrl, "PLL0 MODE: OUTCTRL");
    return true;
  }
  void pll0Off()
  {
    if (!u_.pll) return;
    const uint64_t p = kCamCc + kCcPll0;
    put(p, ops.rd(p) & ~kPllOutctrl, "PLL0 MODE: OUTCTRL off");
    put(p + kTaycanUserCtl, ops.rd(p + kTaycanUserCtl) & ~kPllOutputs, "PLL0 USER_CTL: outputs off");
    put(p + kPllOpmode, 0, "PLL0 OPMODE: standby");
    u_.pll = false;
  }

  // The off table attempts every write, including stream-off itself, after a bus error.
  bool control(uint16_t reg, unsigned bytes, uint32_t value)
  {
    if (!s.sensorWrite(reg, bytes, value)) return fail(kStepL3Sensor2, StreamFailure::table, "a control");
    ++r_.controlWrites;
    return true;
  }
  bool sensorTables()
  {
    if (!s.configureSensor(!opt.full)) return fail(kStepL3Sensor2, StreamFailure::table, "SmartSens configuration");
    r_.exposure = 1000;
    r_.gain = 1024;
    r_.readBack = true;
    if (stopHere(kStepL3Sensor2)) {
      ops.note("stopped before stream-on (step %d): the tables and controls written, the stream-on table not", opt.stopAt);
      return false;
    }
    // What CSID-lite0 holds before any frame (a BUF_DONE or error set now is not the sensor's), logged and cleared, so the stream
    // counts only what comes after stream-on.
    const uint64_t c = kCsidLite0;
    r_.preTop = ops.rd(c + kCsidTopStatus);
    r_.preBuf = ops.rd(c + kCsidBufStatus);
    r_.preRx = ops.rd(c + kCsidRxStatus);
    r_.preRdi = ops.rd(c + kCsidRdiStatus);
    if (r_.preTop | r_.preBuf | r_.preRx | r_.preRdi) {
      putQuiet(c + kCsidTopClear, r_.preTop);
      putQuiet(c + kCsidBufClear, r_.preBuf);
      putQuiet(c + kCsidRxClear, r_.preRx);
      putQuiet(c + kCsidRdiClear, r_.preRdi);
      putQuiet(c + kCsidIrqCmd, 1);
    }
    u_.streaming = true;
    if (!s.startSensor()) return fail(kStepL3Sensor2, StreamFailure::table, "stream on");
    r_.streamed = true;
    uint8_t on = 0;
    const bool readOn = s.sensorRead(0x0100, &on, 1);
    ops.note("checkpoint step=312 sensor=%u event=stream-on reg0100=%02x readback=%u", rear_ ? 1 : 2, on, readOn);
    return true;
  }

  // ------------------------------------------------------------------------------------------------------------- stream
  // The exposure loop first when it runs (the scene: exposureLoop), then opt.frames frames (waitFrame).
  void stream()
  {
    ops.step(kStepL3Stream, "the stream: an interrupt at each SOF and BUF_DONE, the write master re-armed after each frame");
    ops.note("checkpoint step=320 sensor=%u event=wait-start top=%08x buf=%08x rx=%08x rdi=%08x wm=%08x", rear_ ? 1 : 2,
             ops.rd(kCsidLite0 + kCsidTopStatus), ops.rd(kCsidLite0 + kCsidBufStatus),
             ops.rd(kCsidLite0 + kCsidRxStatus), ops.rd(kCsidLite0 + kCsidRdiStatus), ops.rd(kTfeLite0 + kWm0 + kWmCfg));
    t0_ = ops.nowUs();
    // the exposure loop's frames on top of the stream's own bound
    const uint64_t loopUs = !opt.live && aeOn() ? uint64_t(opt.aeSteps) * (opt.aeSettle + 1) * opt.frameMs * 1000 : 0;
    deadline_ = t0_ + uint64_t(opt.timeoutMs) * 1000 + loopUs;
    frameDeadline_ = t0_ + uint64_t(opt.firstFrameMs) * 1000;
    last_ = t0_;
    rdiSince_ = rxSince_ = 0;
    sofLogged_ = eofLogged_ = 0;
    if (opt.live)
      streamLive();
    else if (!aeOn() || exposureLoop())
      while (r_.bufDone < opt.frames && waitFrame(true)) {
      }
    r_.streamUs = ops.nowUs() - t0_;
    if (!quarantined_) readPhyStatus(r_.phyStatus);
  }

  bool guardIntact()
  {
    if (targets_ == 2) return guardRange(r_.frameBytes, second_, 0) && guardRange(second_ + r_.frameBytes, r_.bytes, 1);
    return guardRange(r_.frameBytes, r_.bytes, 0);
  }
  bool guardRange(uint64_t from, uint64_t to, unsigned target)
  {
    ops.cacheInvalidate(d_.cpu + from, to - from);
    for (uint64_t i = from; i < to; ++i)
      if (d_.cpu[i] != 0xa5) {
        r_.stats.guardFirstBad = uint32_t(i - from);
        guardBadValue_ = d_.cpu[i];
        guardBadTarget_ = target;
        return false;
      }
    return true;
  }

  // ------------------------------------------------------------------------------------------- the live DMA targets
  // Linux drivers/media/platform/qcom/camss/camss-vfe.c (vfe_buf_done, vfe_queue_buffer_v2),
  // camss-vfe-gen4.c (vfe_wm_update) and camss-csid-980.c (__csid_aup_update):
  // VFE_BUS_WM_IMAGE_ADDR + CSID AUP latch the next write address at the SOF frame boundary, so no software sentinel check is
  // needed. Keep at most one address in flight (armed_ is kNone when arming).
  void armTarget(unsigned i)
  {
    putQuiet(kTfeLite0 + kWm0 + kWmImageAddr, uint32_t(target_[i].bus >> 8));
    putQuiet(kCsidLite0 + kCsidRupAup, kCsidAupRdi0);
    armed_ = i;
    targetPending_ = true;
  }
  // The target the last BUF_DONE wrote (target_[0] outside the live loop).
  uint8_t *frameCpu() const { return target_[done_].cpu; }

  const char *livePhase() const { return opt.liveProbeFrames ? "bounded" : "app"; }

  void readDmaFault()
  {
    r_.fault = iova::fault(plan_.window, [this](uint32_t off) { return ops.rd(kSmmu + off); });
    r_.faultRead = true;
  }

  void traceLiveFrame()
  {
    const uint64_t c = kCsidLite0, wm = kTfeLite0 + kWm0;
    const uint32_t measure = ops.rd(c + kCsidRdiMeasure0);
    const uint32_t ping = ops.rd(c + kCsidRdiBytesPing), pong = ops.rd(c + kCsidRdiBytesPong);
    ops.note("dma frame sensor=%u phase=%s n=%u bus=%#llx payload=%u window=%llu wm=%08x addr=%08x incr=%08x size0=%08x size2=%08x "
             "consumed=%08x last=%08x fifo=%08x current=%08x",
             rear_ ? 1 : 2, livePhase(), r_.bufDone, (unsigned long long)r_.busAddr, r_.frameBytes, (unsigned long long)r_.bytes,
             ops.rd(wm + kWmCfg), ops.rd(wm + kWmImageAddr), ops.rd(wm + kWmFrameIncr), ops.rd(wm + kWmImageCfg0),
             ops.rd(wm + kWmImageCfg2), ops.rd(wm + kWmLastConsumed), ops.rd(wm + kWmLastFrame), ops.rd(wm + kWmFifoCount),
             ops.rd(wm + kWmCurrentAddr));
    ops.note("dma rdi sensor=%u phase=%s n=%u lines=%u measure=%08x bytes-ping=%08x bytes-pong=%08x target=%u armed=%u",
             rear_ ? 1 : 2, livePhase(), r_.bufDone, measure >> 16, measure, ping, pong, done_, armed_);
  }

  // Called on the detecting thread before any error log, sensor transaction or
  // power teardown. A CFG readback alone is not a posted-write drain. Fault the
  // owned stream as well, and retain its mapping and backing memory until reboot.
  void quarantineDma()
  {
    putQuiet(kTfeLite0 + kWm0 + kWmCfg, 0);
    r_.wmStopped = !(ops.rd(kTfeLite0 + kWm0 + kWmCfg) & kWmEnable);
    u_.wm = !r_.wmStopped;
    quarantined_ = true;
    if (!u_.route) return;
    typename O::SmmuGuard smmuGuard(ops);
    if (!smmuGuard.held) { quarantined_ = true; return; }
    putQuiet(kSmmu + iova::s2crOffset(plan_.slot), kS2crFault);
    if (!(r_.fault.fsr & iova::kFsrFaults)) readDmaFault();
    ops.note("dma fault sensor=%u fsr=%08x far=%08x%08x fsynr=%08x gfsr=%08x phase=%s frame=%u", rear_ ? 1 : 2,
             r_.fault.fsr, r_.fault.farHi, r_.fault.farLo, r_.fault.fsynr0, r_.fault.gfsr, livePhase(), r_.bufDone);
    const uint32_t blocked = ops.rd(kSmmu + iova::s2crOffset(plan_.slot));
    ops.note("dma fence sensor=%u wm-stopped=%u s2cr=%08x pending=%u guard-offset=%u value=%02x target=%u armed=%u", rear_ ? 1 : 2,
             r_.wmStopped, blocked, targetPending_, r_.stats.guardFirstBad, guardBadValue_, guardBadTarget_, armed_);
  }

  // A pass reads only the fault status: the guard is a scan of the arena's tail, and an overrun stays inside it until
  // the frame's BUF_DONE, where it is checked before the CPU takes the frame.
  bool checkLiveDma(int step, bool guard = true)
  {
    if (!opt.live || !u_.route || !u_.dma) return true;
    if (ops.rd(kSmmu + plan_.window.cb + iova::kCbFsr) & iova::kFsrFaults) {
      readDmaFault();
      quarantineDma();
      return fail(step, StreamFailure::smmu, "live DMA translation fault; resources quarantined");
    }
    if (guard && !guardIntact()) {
      liveGuardIntact_ = false;
      quarantineDma();
      return fail(step, StreamFailure::guard, "live DMA guard changed; resources quarantined");
    }
    return true;
  }

  void streamLive()
  {
    AeStep current, previous;
    bool havePrevious = false;
    unsigned nextAe = 1;
    uint64_t firstBufUs = 0;
    uint64_t firstSeq = 0;
    uint32_t liveBand = 0;
    unsigned bandStage = 0;   // 0: unlatched, 1: quick latch (>=6 frames), 2: final latch (>=30 frames)
    ops.note("abi2 live %s mode %ux%u RAW10 stride %u targets=%u", f_->name, r_.width, r_.height,
             r_.frameBytes / r_.height, targets_);
    while (waitFrame(true)) {
      // BUF_DONE consumed the queued address. One target: it stays unarmed during cache synchronization, copy and AE sampling.
      // Two: waitFrame armed the other one already; this one (done_) is the CPU's until the loop comes round again.
      if (!checkLiveDma(kStepL3Stream) || ops.liveCancelled()) break;
      if (!firstBufUs && r_.bufDone == 1) {
        firstBufUs = last_;
        firstSeq = sequence_;
      }
      if (opt.liveDiagnostics && r_.bufDone <= 20) traceLiveFrame();
      if (opt.liveProbeFrames && r_.bufDone >= opt.liveProbeFrames) break;
      const bool deliver = !opt.liveProbeFrames && sofTicks_ && sequence_ > completedSequence_;
      const bool sample = aeOn() && r_.bufDone >= nextAe;
      if (deliver || sample) ops.cacheInvalidate(frameCpu(), r_.frameBytes);
      if (deliver) {
        ops.liveFrame(frameCpu(), r_, sequence_, sofTicks_, sequence_ - completedSequence_ - 1);
        completedSequence_ = sequence_;
      } else if (!opt.liveProbeFrames) {
        ops.livePaced(1);
      }
      sofTicks_ = 0;
      if (sample) {
        current = AeStep{};
        current.exposure = r_.exposure;
        current.gain = r_.gain;
        aeSample(current);
        const auto &f = xf();
        const uint32_t vts = mode_ ? (rear_ ? mode_->b : mode_->c) : 0;
        if (opt.antiBandingHz && firstBufUs && r_.bufDone > 1 && last_ > firstBufUs) {
          const uint64_t spanFrames = (sequence_ > firstSeq) ? (sequence_ - firstSeq) : uint64_t(r_.bufDone - 1);
          const unsigned wantStage = spanFrames >= 30 ? 2u : spanFrames >= 6 ? 1u : 0u;
          if (wantStage > bandStage) {
            const uint64_t frameUs64 = (last_ - firstBufUs) / spanFrames;
            if (frameUs64 >= 15000 && frameUs64 <= 60000) {
              const uint32_t frameUs = uint32_t(frameUs64);
              liveBand = aeBandLines(vts, frameUs, opt.antiBandingHz);
              if (rear_ && (liveBand & 1u)) liveBand = (liveBand + 1u) & ~1u;
              bandStage = wantStage;
              ops.note("abi2 live anti-banding stage=%u %uHz span=%llu frameUs=%u band=%u",
                       bandStage, opt.antiBandingHz, (unsigned long long)spanFrames, frameUs, liveBand);
            }
          }
        }
        const uint32_t band = liveBand;
        const uint32_t eCap =
            (band && eMax() >= band && (eMax() / band) * band >= f.eMin) ? (eMax() / band) * band : eMax();
        uint64_t ev = uint64_t(current.exposure) * current.gain, next = ev;
        const uint64_t prevEv = uint64_t(previous.exposure) * previous.gain;
        r_.aeVerdict = aeRule(current, havePrevious ? &previous : nullptr, ev, prevEv, uint64_t(f.eMin) * f.gMin,
                              uint64_t(eCap) * f.gMax, opt.aeTarget, next);
        ++r_.aeCount;
        const bool needSnap = band && band <= eCap &&
                              (current.exposure >= band || uint64_t(current.exposure) * 6 >= uint64_t(band) * 5) &&
                              (current.exposure % band) != 0;
        if (r_.aeVerdict == AeVerdict::none || needSnap) {
          uint32_t e, g;
          if (!aeSplit(f, eCap, next, e, g, band, rear_) ||
              ((e != current.exposure || g != current.gain) && !aeApply(e, g))) {
            fail(kStepL3Stream, StreamFailure::table, "continuous exposure control failed");
            break;
          }
        }
        previous = current;
        havePrevious = true;
        nextAe = r_.bufDone + 6;
      }
      if (ops.liveCancelled()) break;
      if (opt.liveProbeFrames && ops.nowUs() >= deadline_) {
        fail(kStepL3Stream, StreamFailure::frameTimeout, "bounded live stream deadline");
        break;
      }
      if (armed_ == kNone) armTarget(targets_ == 2 ? done_ ^ 1 : 0);
    }
    // Every exit with an address in flight (two targets: armed at the BUF_DONE) waits for its BUF_DONE before stop() disables the
    // write master: the frame bound (frameMs) applies, the bounded run's deadline does not; no BUF_DONE in time quarantines.
    arming_ = false;
    draining_ = true;
    while (targetPending_ && !quarantined_ && waitFrame(true)) {
    }
    draining_ = false;
  }

  // One frame (a BUF_DONE of RDI0 at least opt.staleUs after stream-on and after the previous frame), re-arming the write master
  // with the same buffer after it: `final` frames are the stream's (counted, timed, the last one not re-armed: only it is
  // analysed); the exposure loop's are counted apart and always re-armed. Every pass reads the four status words (each cleared once
  // seen), so nothing set between passes is lost. False (and the stream failed) when no frame came in time: the first within
  // firstFrameMs, each next within frameMs, all within the stream's bound.
  bool waitFrame(bool final)
  {
    const uint64_t c = kCsidLite0, wm = kTfeLite0 + kWm0;
    for (;;) {
      // Cancellation revokes future submissions, not the in-flight target.
      // Drain that target to BUF_DONE under the same bounded deadline first.
      if (opt.live && ops.liveCancelled() && !targetPending_) return false;
      if (!checkLiveDma(kStepL3Stream, false)) return false;
      const uint32_t seen = ops.interrupts();
      if (unsigned lens; opt.live && !draining_ && ops.lensWanted(lens)) {
        if (lens != s.lens().position() && s.lens().ready()) {
          s.moveLens(lens);
          ops.lensChanged(s.lens());
        }
      }
      ++r_.passes;
      const uint32_t top = ops.rd(c + kCsidTopStatus), buf = ops.rd(c + kCsidBufStatus), rx = ops.rd(c + kCsidRxStatus),
                     rdi = ops.rd(c + kCsidRdiStatus);
      const uint64_t now = ops.nowUs(), at = now - t0_;
      r_.topOr |= top;
      r_.bufOr |= buf;
      r_.rxOr |= rx;
      r_.rdiOr |= rdi;
      rdiSince_ |= rdi;
      rxSince_ |= rx;
      if (rx && !r_.rxFirst) {
        r_.rxFirst = rx;
        r_.rxFirstUs = at;
      }
      if ((rdi & kRdiErrors) && !r_.rdiErrFirst) {
        r_.rdiErrFirst = rdi & kRdiErrors;
        r_.rdiErrFirstUs = at;
      }
      if (final && (rdi & kRdiInputSof)) {
        if (opt.live) {
          ++sequence_;
          sofTicks_ = ops.hostTicks();
        }
        ++r_.sof;
        if (sofLogged_ < StreamResult::kFrameLog && sofLogged_ <= r_.bufDone) r_.sofUs[sofLogged_++] = at;
      }
      if (final && (rdi & kRdiInputEof)) {
        ++r_.eof;
        if (eofLogged_ < StreamResult::kFrameLog && eofLogged_ <= r_.bufDone) r_.eofUs[eofLogged_++] = at;
      }
      if (rdi & kRdiRupDone) {
        ++r_.rupDone;
        rup_ &= ~(kCsidRupRdi0 | kCsidAupRdi0);   // the hardware consumed them (the driver clears its copy here)
      }
      if (top | buf | rx | rdi) {
        putQuiet(c + kCsidTopClear, top);
        putQuiet(c + kCsidBufClear, buf);
        putQuiet(c + kCsidRxClear, rx);
        putQuiet(c + kCsidRdiClear, rdi);
        putQuiet(c + kCsidIrqCmd, 1);
      }
      if (buf & kCsidBufRdi0) {
        if (now - last_ < opt.staleUs) {   // too soon after stream-on or the last frame: not a frame of the sensor's
          ++r_.staleBufDone;
        } else {
          if (!r_.firstFrameUs) {
            ops.note("checkpoint step=320 sensor=%u event=first-done top=%08x buf=%08x rx=%08x rdi=%08x after-us=%llu", rear_ ? 1 : 2,
                     top, buf, rx, rdi, (unsigned long long)at);
            r_.firstFrameUs = at;
            readPhyStatus(r_.phyStatusFirst);
            r_.phyFirstRead = true;
          } else {
            r_.lastIntervalUs = now - last_;
          }
          bool rearm = true;
          if (opt.live) {
            targetPending_ = false;
            const unsigned was = armed_;
            armed_ = kNone;
            if (was != kNone) done_ = was;
            if (draining_) {   // the in-flight target after the loop: not a frame of the stream's
              ++r_.liveDrained;
              last_ = now;
              return true;
            }
            if (targets_ == 2 && arming_ && !ops.liveCancelled()) armTarget(done_ ^ 1);
          }
          if (final) {
            const unsigned i = r_.bufDone++;
            if (i < StreamResult::kFrameLog) {
              r_.bufUs[i] = at;
              r_.frameRdi[i] = rdiSince_;
              r_.frameRx[i] = rxSince_;
            }
            if (sofLogged_ < r_.bufDone) sofLogged_ = r_.bufDone;   // keep the per-frame columns aligned when an SOF was not seen
            if (eofLogged_ < r_.bufDone) eofLogged_ = r_.bufDone;
            rearm = !opt.live && r_.bufDone < opt.frames;   // the same buffer again (only the last frame is analysed)
          } else {
            ++r_.aeFrames;
          }
          rdiSince_ = rxSince_ = 0;
          last_ = now;
          frameDeadline_ = now + uint64_t(opt.frameMs) * 1000;
          if (rearm) {
            putQuiet(wm + kWmImageAddr, uint32_t(r_.busAddr >> 8));
            rup_ |= kCsidAupRdi0;
            putQuiet(c + kCsidRupAup, rup_);
          }
          return true;
        }
      }
      const bool bounded = !opt.live || (opt.liveProbeFrames && !draining_);
      const uint64_t until = bounded && deadline_ < frameDeadline_ ? deadline_ : frameDeadline_;
      if (now >= until) {
        if (opt.live && targetPending_) quarantineDma();
        ops.note("checkpoint step=320 sensor=%u event=timeout top=%08x buf=%08x rx=%08x rdi=%08x wm=%08x passes=%u", rear_ ? 1 : 2,
                 top, buf, rx, rdi, ops.rd(wm + kWmCfg), r_.passes);
        fail(kStepL3Stream, r_.bufDone || r_.aeFrames ? StreamFailure::frameTimeout : StreamFailure::noFrame);
        return false;
      }
      // An edge: the line rises again only after a pass that found it low.
      if (!(top & kCsidStreamIrqs)) ops.awaitInterrupt(seen, uint32_t((until - now + 999) / 1000));
    }
  }

  // ------------------------------------------------------------------------------------------------------- exposure loop
  bool aeOn() const { return opt.ae && (!rear_ || !opt.pattern); }
  const ExposureFacts &xf() const { return rear_ ? kRearExposure : kFrontExposure; }
  uint32_t eMax() const
  {
    const uint32_t cap = mode_ ? (rear_ ? mode_->b : mode_->c) - xf().eMargin : xf().eDefault;
    return rear_ ? cap & ~1u : cap;
  }
  bool aeApply(uint32_t e, uint32_t g)
  {
    if (!s.controlSensor(e, g)) return false;
    r_.aeWrites += 2;
    r_.exposure = e;
    r_.gain = g;
    return true;
  }
  // The line stride the write master uses, from where the first frame ends (the buffer was zeroed; the statistics' rule): the
  // packed line, or rounded up to 16 bytes when the frame runs past packed lines (the tablet's rear: 5104).
  uint32_t aeStride()
  {
    const uint32_t bpl = raw10Bytes(r_.width), padded = (bpl + 15u) & ~15u;
    if (padded == bpl || !aeStride_) {
      if (padded == bpl) return aeStride_ = bpl;
      const uint64_t from = r_.frameBytes > 65536 ? r_.frameBytes - 65536 : 0;
      const uint8_t *frame = frameCpu();
      uint64_t last = 0;
      for (uint64_t i = r_.frameBytes; i-- > from;)
        if (frame[i]) {
          last = i + 1;
          break;
        }
      aeStride_ = last > uint64_t(bpl) * r_.height ? padded : bpl;
    }
    return aeStride_;
  }
  // Rows in pairs at 64 places down the frame (all four Bayer positions), every pixel of them, from the buffer the last frame was
  // written to (the caller has invalidated the frame from the caches).
  void aeSample(AeStep &st)
  {
    const uint32_t bpl = raw10Bytes(r_.width), stride = aeStride();
    uint64_t sum[4] = {}, count[4] = {};
    uint32_t sat = 0;
    for (unsigned k = 0; k < 64; ++k) {
      const unsigned y0 = (k * (r_.height / 2) / 64) * 2;
      for (unsigned dy = 0; dy < 2; ++dy) {
        const unsigned y = y0 + dy;
        if (uint64_t(y) * stride + bpl > r_.frameBytes) break;
        const uint8_t *line = frameCpu() + uint64_t(y) * stride;
        for (unsigned x = 0; x + 3 < r_.width; x += 4) {
          const uint8_t *g = line + x / 4 * 5;
          for (unsigned j = 0; j < 4; ++j) {
            const uint32_t v = uint32_t(g[j]) << 2 | ((g[4] >> (2 * j)) & 3u);
            const unsigned pos = (y & 1u) * 2 + ((x + j) & 1u);
            sum[pos] += v;
            ++count[pos];
            ++st.hist[v >> 7];
            sat += v >= kRawSaturated;
          }
        }
      }
    }
    uint64_t all = 0, n = 0;
    for (unsigned p = 0; p < 4; ++p) {
      st.mean[p] = count[p] ? uint32_t(sum[p] / count[p]) : 0;
      all += sum[p];
      n += count[p];
    }
    st.samples = uint32_t(n);
    const uint32_t mean = n ? uint32_t(all / n) : 0;
    st.above = mean > kRawBlack ? mean - kRawBlack : 0;
    st.satPermille = n ? uint32_t(uint64_t(sat) * 1000 / n) : 0;
  }
  // From the driver's defaults: each sample (the first after stream-on, then aeSettle frames after each change and the next one)
  // logged as it is taken; the loop's rule (aeRule) gives the next exposure x gain or its verdict. The last controls stay for the
  // stream's frames. False when the stream failed.
  bool exposureLoop()
  {
    const ExposureFacts &f = xf();
    const uint64_t evMin = uint64_t(f.eMin) * f.gMin, evMax = uint64_t(eMax()) * f.gMax;
    ops.note("ae: the exposure loop: target %u above black (%u), at most %u samples, %u frames after each change; exposure %u..%u, "
             "gain %u..%u (%u = 1x)",
             opt.aeTarget, kRawBlack, opt.aeSteps, opt.aeSettle, f.eMin, eMax(), f.gMin, f.gMax, f.gUnit);
    unsigned wait = 1;
    for (unsigned k = 0; k < opt.aeSteps; ++k) {
      for (unsigned i = 0; i < wait; ++i)
        if (!waitFrame(false)) return false;
      ops.cacheInvalidate(frameCpu(), r_.frameBytes);
      AeStep &st = r_.ae[r_.aeCount < StreamResult::kAeLog ? r_.aeCount : StreamResult::kAeLog - 1];
      st = AeStep();
      st.exposure = r_.exposure;
      st.gain = r_.gain;
      aeSample(st);
      const AeStep *prev = r_.aeCount ? &r_.ae[r_.aeCount - 1] : nullptr;
      if (r_.aeCount < StreamResult::kAeLog) ++r_.aeCount;
      const uint64_t ev = uint64_t(st.exposure) * st.gain, prevEv = prev ? uint64_t(prev->exposure) * prev->gain : 0;
      uint64_t next = ev;
      AeVerdict v = aeRule(st, prev, ev, prevEv, evMin, evMax, opt.aeTarget, next);
      if (v == AeVerdict::none && k + 1 == opt.aeSteps) v = AeVerdict::steps;
      ops.note("ae %u: exposure %u gain %u (%u.%02ux): means %u/%u/%u/%u, %u above black; histogram %u %u %u %u %u %u %u %u; "
               "saturated %u.%u %%%s%s",
               k + 1, st.exposure, st.gain, st.gain / f.gUnit, st.gain % f.gUnit * 100 / f.gUnit, st.mean[0], st.mean[1], st.mean[2],
               st.mean[3], st.above, st.hist[0], st.hist[1], st.hist[2], st.hist[3], st.hist[4], st.hist[5], st.hist[6], st.hist[7],
               st.satPermille / 10, st.satPermille % 10, v == AeVerdict::none ? "" : ": ", v == AeVerdict::none ? "" : aeVerdictShort(v));
      if (v != AeVerdict::none) {
        r_.aeVerdict = v;
        return true;
      }
      uint32_t e = 0, g = 0;
      if (!aeSplit(f, eMax(), next, e, g, 0, rear_) || !aeApply(e, g)) {
        r_.aeVerdict = AeVerdict::failed;
        ops.note("ae: a control write failed (exposure %u gain %u): the stream goes on with the last controls", e, g);
        return true;
      }
      wait = opt.aeSettle + 1;
    }
    return true;
  }
  void readPhyStatus(uint32_t *w)
  {
    for (unsigned n = 0; n < 11; ++n) w[n] = ops.rd(status(n));
  }

  bool resetCsid()
  {
    const uint64_t c = kCsidLite0;
    put(c + kCsidTopClear, kCsidRstDone | kCsidTopBufDone, "CSID TOP_IRQ_CLEAR: RST_DONE, BUF_DONE");
    put(c + kCsidTopMask, kCsidRstDone | kCsidTopBufDone, "CSID TOP_IRQ_MASK: RST_DONE, BUF_DONE");
    put(c + kCsidBufClear, kCsidBufRdi0, "CSID BUF_DONE_IRQ_CLEAR: RDI0");
    put(c + kCsidBufMask, kCsidBufRdi0, "CSID BUF_DONE_IRQ_MASK: RDI0");
    put(c + kCsidIrqCmd, 1, "CSID IRQ_CMD: clear");
    put(c + kCsidRstCfg, kCsidRstValue, "CSID RST_CFG: mode, location");
    put(c + kCsidRstCmd, kCsidRstCmdValue, "CSID RST_CMD: hardware and IRQ reset");
    bool reset = false;
    for (unsigned ms = 0; ms <= kCsidResetMs && !reset; ++ms) {
      reset = (ops.rd(c + kCsidTopStatus) & kCsidRstDone) != 0;
      if (!reset) ops.msleep(1);
    }
    if (!reset) return false;
    put(c + kCsidTopClear, kCsidRstDone, "CSID TOP_IRQ_CLEAR: RST_DONE");
    put(c + kCsidIrqCmd, 1, "CSID IRQ_CMD: clear");
    return true;
  }

  // Stop delivery first, then stop the sensor and reset the receiver while its clocks and mapping are still live.
  void stop()
  {
    ops.step(kStepL3Stop, "stop: write master and RDI0 off, sensor off, CSIPHY and CSID reset");
    const uint64_t c = kCsidLite0, wm = kTfeLite0 + kWm0;
    if (u_.wm) {
      put(wm + kWmCfg, 0, "WM0 CFG: off");
      r_.wmStopped = (ops.rd(wm + kWmCfg) & kWmEnable) == 0;
      u_.wm = !r_.wmStopped;
      if (!r_.wmStopped) {
        quarantineDma();
        fail(kStepL3Stop, StreamFailure::refused, "WM disable unconfirmed; resources quarantined");
        return;
      }
    } else {
      r_.wmStopped = true;
    }
    if (!checkLiveDma(kStepL3Stop)) return;
    if (u_.csid) {
      put(c + kCsidRdiCtrl, 0, "CSID RDI0 CTRL: stop");
      put(c + kCsidRdiCfg0, ops.rd(c + kCsidRdiCfg0) & ~kRdiCfg0Enable, "CSID RDI0 CFG0: disable");
    }
    if (u_.streaming) {
      if (!s.stopSensor()) {
        ++r_.offWarnings;
        s.assertReset();
        fail(kStepL3Stop, StreamFailure::table, "sensor stream-off");
      }
      u_.streaming = false;
    }
    if (u_.phy) {
      put(ctrl(5), 0, "CSIPHY CTRL5: 0 (lanes off)");
      put(ctrl(6), 0, "CSIPHY CTRL6: 0 (powered down)");
      put(ctrl(0), 1, "CSIPHY CTRL0: reset");
      ops.udelay(kCsiphyResetUs);
      put(ctrl(0), 0, "CSIPHY CTRL0: out of reset");
      u_.phy = false;
    }
    if (u_.csid) {
      for (unsigned ms = 0; ms < opt.lateMs; ++ms) {
        if (!checkLiveDma(kStepL3Stop)) return;
        const uint32_t buf = ops.rd(c + kCsidBufStatus);
        if (buf & kCsidBufRdi0) {
          ++r_.lateFrames;
          putQuiet(c + kCsidBufClear, buf);
          putQuiet(c + kCsidIrqCmd, 1);
        }
        ops.msleep(1);
      }
      if (!resetCsid()) {
        quarantineDma();
        fail(kStepL3Stop, StreamFailure::csidReset, "receiver reset unconfirmed; resources quarantined");
        return;
      }
      u_.csid = false;
      targetPending_ = false;
    }
    ops.note("checkpoint step=330 sensor=%u wm=%08x stopped=%u rdi-ctrl=%08x phy-ctrl5=%08x late=%u", rear_ ? 1 : 2,
             ops.rd(wm + kWmCfg), r_.wmStopped, ops.rd(c + kCsidRdiCtrl), ops.rd(ctrl(5)), r_.lateFrames);
  }

  void statistics()
  {
    if (!r_.bufDone || !u_.dma || !r_.wmStopped) return;
    ops.step(kStepL3Stats, "the frame's statistics (the buffer invalidated from the caches first)");
    ops.cacheInvalidate(d_.cpu, r_.bytes);
    frameStats(d_.cpu, r_.bytes, r_.frameBytes, r_.width, r_.height, r_.stats);
  }

  // ---------------------------------------------------------------------------------------------------------------- down
  // Nothing is touched after its clock, power or vote is gone (c3rp/c3r): the SMMU window first, while the camera NoC is still voted
  // (MM1) and clocked (GCC's HF AXI, the CAMNOC branches): its release ends with the TLB invalidate and sync, which reach the camera's
  // TBU (inferred); stop() has stopped the sensor and write master and reset CSIPHY/CSID. Then the clocks in reverse,
  // PLL0, HF AXI, MM1; then level 2's power-down (the sensor's bus, TITAN_TOP collapsed, the MCLK, the rails, GCC, CAMCC's domains).
  void down()
  {
    ops.step(kStepL3Down, "power down: the SMMU window first (MM1 and the camera NoC's clocks on), the clocks, PLL0, HF AXI, MM1, then "
                          "level 2's");
    if (u_.route) {
      typename O::SmmuGuard smmuGuard(ops);
      if (!smmuGuard.held) { quarantineDma(); ++r_.offWarnings; return; }
      unsigned spins = 0;
      r_.release = releaseRoute(plan_, [this](uint32_t off) { return ops.rd(kSmmu + off); },
                                [this](uint32_t off, uint32_t v) { put(kSmmu + off, v, "SMMU: the window released"); },
                                [this, &spins]() {
                                  ops.udelay(1);
                                  return ++spins > 10000;
                                });
      if (r_.release.s2crKept)
        ops.note("smmu: group %u's S2CR left at fault (%08x): the found %08x is not a configuration of this SMMU (%u banks)", plan_.slot,
                 r_.release.s2cr, plan_.foundS2cr, plan_.window.banks);
      if (r_.release.cbarKept)
        ops.note("smmu: bank %u's CBAR/CBA2R left at %08x/%08x (stage 1, translation off): the found %08x/%08x is a context type "
                 "this SMMU lacks (IDR0 %08x)",
                 plan_.bank, r_.release.cbar, r_.release.cba2r, plan_.foundCbar, plan_.foundCba2r, plan_.window.idr0);
      if (r_.release.error) {
        ++r_.offWarnings;
        ops.note("smmu: release: %s", r_.release.error);
      } else {
        u_.route = false;
      }
    }
    bool ifeLiteOff = true;
    for (unsigned i = kL3BranchCount; i-- > 0;) {
      if (!u_.branch[i]) continue;
      const uint64_t cbcr = kCamCc + branchOf(i);
      put(cbcr, ops.rd(cbcr) & ~kCbcrEnable, kL3Branches[i].name);
      if (kL3Branches[i].halt && !poll(cbcr, kCbcrClkOff, kCbcrClkOff, kBranchPollUs)) {
        ++r_.offWarnings;
        if (branchOf(i) == kCcIfeLite) ifeLiteOff = false;
      }
      u_.branch[i] = false;
    }
    for (unsigned i = kL3RcgCount; i-- > 0;) {   // back to their sources as found, before PLL0 stops
      if (!u_.rcg[i]) continue;
      if (!rcgSet(kCamCc + rcgOf(i), u_.rcgCfg[i] & kRcgCfgMask, "RCG CFG: as found")) ++r_.offWarnings;
      u_.rcg[i] = false;
    }
    pll0Off();
    if (u_.hfAxi) {
      ops.gccLock(true);
      put(kGcc + kGccCameraHfAxi, ops.rd(kGcc + kGccCameraHfAxi) & ~kCbcrEnable, "GCC camera HF AXI: off (as found)");
      ops.gccLock(false);
      u_.hfAxi = false;
    }
    if (u_.mm1) {
      if (ops.mmBus(false)) ++r_.offWarnings;
      else u_.mm1 = false;
    }
    s.end();   // level 2's power-down: the sensor, its bus, TITAN_TOP collapsed, the MCLK, the rails, GCC, CAMCC's domains
    if (u_.dma) {
      if ((!wmEver_ || r_.wmStopped) && ifeLiteOff && !u_.route) {
        ops.dmaFree(d_);
        u_.dma = false;
        r_.bufferFreed = true;
      } else {
        ops.note("dma: the frame buffer %#llx (%llu bytes) is KEPT: the write master was not confirmed stopped or its route not released",
                 (unsigned long long)d_.pa, (unsigned long long)d_.bytes);
      }
    }
    r_.cleanOff = s.result().cleanOff && !u_.mm1 && !u_.hfAxi && !u_.pll && !u_.route && !u_.dma && !u_.streaming && !u_.phy && !u_.wm;
    for (bool b : u_.branch) r_.cleanOff = r_.cleanOff && !b;
    for (bool b : u_.rcg) r_.cleanOff = r_.cleanOff && !b;
    ops.note("checkpoint step=340 sensor=%u route-released=%u dma-returned=%u clean=%u hf-axi=%08x", rear_ ? 1 : 2,
             !u_.route, r_.bufferFreed, r_.cleanOff, ops.rd(kGcc + kGccCameraHfAxi));
  }

  StreamResult r_;
  StreamUndo u_;
  Dma d_;
  RoutePlan plan_;
  iova::Window window_;
  uint32_t rup_ = 0;
  bool wmEver_ = false;
  bool rear_ = true;
  const SensorFacts *f_ = &kSensors[0];
  const CameraTableMode *mode_ = nullptr;
  uint32_t aeStride_ = 0;
  uint64_t sofTicks_ = 0, sequence_ = 0, completedSequence_ = 0;
  bool liveGuardIntact_ = true;
  bool targetPending_ = false, quarantined_ = false;
  uint8_t guardBadValue_ = 0xa5;
  // The live DMA targets: armed_ the one the write master may write (kNone: none), done_ the one its last BUF_DONE wrote (the
  // CPU's); arming_ while the loop may arm the next at a BUF_DONE; draining_ while the in-flight one is waited for after it.
  static constexpr unsigned kNone = 2;
  struct Target {
    uint8_t *cpu = nullptr;
    uint64_t bus = 0;
  } target_[2];
  unsigned targets_ = 1, armed_ = kNone, done_ = 0, guardBadTarget_ = 0;
  bool arming_ = true, draining_ = false;
  uint32_t second_ = 0;
  // the stream's clock and its per-frame bookkeeping (waitFrame)
  uint64_t t0_ = 0, deadline_ = 0, frameDeadline_ = 0, last_ = 0;
  uint32_t rdiSince_ = 0, rxSince_ = 0;
  unsigned sofLogged_ = 0, eofLogged_ = 0;
};

}  // namespace sm8750camera
