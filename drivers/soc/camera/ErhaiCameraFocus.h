// SPDX-License-Identifier: BSD-2-Clause-Patent
// Contrast autofocus of the rear camera, shared by the app, the CLI and the CoreMediaIO extension: how sharp a RAW10 frame is, and
// which lens position to ask the driver for next.
#pragma once

#include "CameraIsp.h"
#include "Sm8750CameraABI.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifdef __APPLE__
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#endif

enum { kErhaiFocusOff, kErhaiFocusWait, kErhaiFocusCoarse, kErhaiFocusCheck, kErhaiFocusFine, kErhaiFocusHeld };
enum { kErhaiFocusCoarseSteps = 9 };
#define ERHAI_FOCUS_LINE_NS 10417.0    // SmartSens.h mode(): 3200 lines in 1/30 s
#define ERHAI_FOCUS_SETTLE_NS 14.3e6   // one lens period (LensMotor.h); the move itself takes three quarters of it
#define ERHAI_FOCUS_PEAK 1.15f         // a peak stands this far above its foot
#define ERHAI_FOCUS_ENOUGH .95f        // of the best sharpness seen: not worth another move
#define ERHAI_FOCUS_CHANGE 1.35f       // a scene that differs this much from the one in focus is another scene

typedef struct {
  float sharpness, light;   // neither depends on the exposure
  float mean, clipped;      // green above black in 10-bit steps; the share left out as clipped
} ErhaiFocusSample;

typedef struct {
  uint32_t state, want;             // want: the lens position to ask for
  uint32_t infinity, coarse;        // the factory's far position; the coarse step
  uint32_t first, step, count, n;   // the scan: n of count positions measured
  float s[kErhaiFocusCoarseSteps];
  float ref, light, last;
  uint32_t waited, odd, calm, again;
  uint32_t scans;                   // searches finished
  float sharpness;                  // of the last frame measured
} ErhaiFocus;

// The middle half of the frame each way, every other pair of rows: the energy of the second difference of green over 8 pixels,
// along rows and columns, by the squared mean. Noise adds the same to a second difference over any distance, and the lens leaves
// little else in the one over 2 pixels, so that is taken off. A slope in brightness leaves both alone, and the lens's change of
// magnification takes 6 % at most. A clipped lamp grows with its blur and would pull the lens away from focus: the stretch of row
// around it is left out.
static inline ErhaiFocusSample erhaiFocusMeasure(const uint8_t *raw, const Sm8750CameraLiveFrame *f)
{
  enum { kMax = 1024, kSpan = 4, kRows = 5, kStretch = 32 };   // in quads of 2x2 pixels; kRows: 8 rows of quads, every other one kept
  const uint32_t groups = f->width / 8u < kMax / 2u ? f->width / 8u : kMax / 2u, cols = groups * 2u;
  const uint32_t x0 = (f->width / 4u - groups) / 2u * 5u, y0 = f->height / 4u & ~1u, rows = f->height / 8u;
  const uint32_t p = sm8750BayerChannel(f->bayer, 0, 0) == 1 ? 0u : 1u, q = 1u - p;   // green's column in even and odd rows
  const int32_t black = 2 * (int32_t)f->black, clip = 2 * 1000 - black;
  int32_t ring[kRows][kMax];
  int64_t energy = 0, noise = 0, sum = 0;
  uint32_t used = 0, all = 0;
  for (uint32_t y = 0; y < rows; ++y) {
    const uint8_t *a = raw + (size_t)(y0 + 4u * y) * f->stride + x0, *b = a + f->stride;
    int32_t *g = ring[y % kRows];
    for (uint32_t i = 0; i < groups; ++i, a += 5, b += 5) {
      g[2 * i] = (int32_t)((a[p] << 2 | (a[4] >> 2 * p & 3)) + (b[q] << 2 | (b[4] >> 2 * q & 3))) - black;
      g[2 * i + 1] = (int32_t)((a[p + 2] << 2 | (a[4] >> (2 * p + 4) & 3)) + (b[q + 2] << 2 | (b[4] >> (2 * q + 4) & 3))) - black;
    }
    if (y < kRows - 1u) continue;
    const int32_t *up = ring[(y + 1u) % kRows], *mid = ring[(y + 3u) % kRows];
    for (uint32_t x = kSpan; x + kStretch + kSpan <= cols; x += kStretch, ++all) {
      int32_t e = 0, n = 0, s = 0, top = 0;
      for (uint32_t i = x; i < x + kStretch; ++i) {
        const int32_t c = mid[i], l = mid[i - kSpan], r = mid[i + kSpan], u = up[i], d = g[i];
        const int32_t across = l > r ? l : r, along = u > d ? u : d, most = across > along ? across : along;
        const int32_t h = 2 * c - l - r, v = 2 * c - u - d, k = 2 * c - mid[i - 1] - mid[i + 1];
        e += h * h + v * v;
        n += k * k;
        s += c;
        top = most > top ? most : top;
      }
      if (top >= clip) continue;
      energy += e;
      noise += n;
      sum += s;
      ++used;
    }
  }
  if (!used) return (ErhaiFocusSample){0};
  const double gain = (double)f->gain / (f->gainUnit ? f->gainUnit : 1024u), pixels = used * (double)kStretch;
  const double mean = (double)sum / pixels, grain = (double)noise / pixels;
  double e = (double)energy / (2.0 * pixels) - grain;
  if (e < grain / 32) e = grain / 32;   // no detail that can be told from noise
  const double m = mean > 1 ? mean : 1;
  return (ErhaiFocusSample){(float)(e / (m * m)), (float)(m / (gain * (f->exposure ? f->exposure : 1u))), (float)(mean / 2),
                            1.f - (float)used / (float)all};
}

static inline int erhaiFocusDiffers(float a, float b, float by) { return a > b * by || b > a * by; }

static inline void erhaiFocusScan(ErhaiFocus *f, uint32_t state, uint32_t first, uint32_t step, uint32_t count)
{
  f->state = state;
  f->want = f->first = first;
  f->step = step;
  f->count = count;
  f->n = f->waited = 0;
}
static inline void erhaiFocusRestart(ErhaiFocus *f)
{
  erhaiFocusScan(f, kErhaiFocusWait, f->infinity - f->coarse, f->coarse, kErhaiFocusCoarseSteps);
}
// `ref`: the sharpness to expect there; 0: what the next frame has.
static inline void erhaiFocusHold(ErhaiFocus *f, uint32_t position, float ref)
{
  f->state = kErhaiFocusHeld;
  f->want = position;
  f->ref = ref;
  f->light = f->last = 0.f;
  f->odd = f->calm = 0;
  ++f->scans;
}

// The top of the parabola through the logarithms around the best position (exact for a bell curve), within the three.
static inline uint32_t erhaiFocusPeak(const ErhaiFocus *f, uint32_t best)
{
  const uint32_t mid = best < 1u ? 1u : best > f->n - 2u ? f->n - 2u : best;
  float at = (float)best - (float)mid;
  const float s0 = f->s[mid - 1u], s1 = f->s[mid], s2 = f->s[mid + 1u];
  if (best == mid && s0 > 0.f && s1 > 0.f && s2 > 0.f) {
    const float a = logf(s0), b = logf(s1), c = logf(s2), bend = a - 2.f * b + c;
    if (bend < 0.f && isfinite(bend)) {
      const float p = 0.5f * (a - c) / bend;
      if (isfinite(p)) at = p;
    }
  }
  at = at < -1.f ? -1.f : at > 1.f ? 1.f : at;
  return f->first + (uint32_t)(((float)mid + at) * (float)f->step);
}

// One frame, exposed with the lens at rest at `want`.
static inline void erhaiFocusNext(ErhaiFocus *f, const ErhaiFocusSample *m)
{
  f->sharpness = m->sharpness;
  if (m->mean < 16.f) return;   // too dark or all clipped: the exposure is still on its way
  uint32_t best = 0, least = 0;
  switch (f->state) {
  case kErhaiFocusWait:
    if (m->clipped > .5f && ++f->waited < 15u) return;   // two rounds of the exposure control
    f->state = kErhaiFocusCoarse;
    // fall through
  case kErhaiFocusCoarse:
  case kErhaiFocusFine:
    f->s[f->n++] = m->sharpness;
    for (uint32_t i = 1; i < f->n; ++i) {
      if (f->s[i] > f->s[best]) best = i;
      if (f->s[i] < f->s[least]) least = i;
    }
    if (f->n < f->count && (f->n < 3u || f->s[f->n - 1u] * ERHAI_FOCUS_PEAK >= f->s[best])) {
      f->want = f->first + f->n * f->step;
    } else if (f->state == kErhaiFocusFine) {
      if (f->s[1] >= ERHAI_FOCUS_ENOUGH * f->s[best] || f->again >= 2u) erhaiFocusHold(f, erhaiFocusPeak(f, best), f->s[best]);
      else {   // the scene moved during the search
        ++f->again;
        erhaiFocusRestart(f);
      }
    } else if (f->s[least] * ERHAI_FOCUS_PEAK < f->s[best]) {
      f->state = kErhaiFocusCheck;
      f->want = erhaiFocusPeak(f, best);
      f->ref = f->s[best];
    } else {
      erhaiFocusHold(f, f->infinity, 0.f);
    }
    return;
  case kErhaiFocusCheck:
    if (m->sharpness < ERHAI_FOCUS_ENOUGH * f->ref && !erhaiFocusDiffers(m->sharpness, f->ref, ERHAI_FOCUS_CHANGE))
      erhaiFocusScan(f, kErhaiFocusFine, f->want - f->coarse / 2u, f->coarse / 2u, 3u);
    else erhaiFocusHold(f, f->want, f->again < 2u ? f->ref : 0.f);
    return;
  case kErhaiFocusHeld: {
    if (f->ref == 0.f) f->ref = m->sharpness;
    if (f->light == 0.f) f->light = m->light;
    const int moving = erhaiFocusDiffers(m->sharpness, f->last, 1.1f);
    const int other = erhaiFocusDiffers(m->sharpness, f->ref, ERHAI_FOCUS_CHANGE) ||
                      erhaiFocusDiffers(m->light, f->light, ERHAI_FOCUS_CHANGE);
    f->last = m->sharpness;
    f->odd = other && !moving ? f->odd + 1u : 0u;
    if (!other && ++f->calm >= 30u) f->again = 0;
    if (f->odd < 8u) return;
    ++f->again;
    erhaiFocusRestart(f);
    return;
  }
  }
}

// Whether a frame was exposed with the lens at rest at f->want. `f` starts zeroed; the caller asks the driver for f->want.
static inline int erhaiFocusDue(ErhaiFocus *f, const Sm8750CameraLiveFrame *frame, const Sm8750CameraLiveLensState *lens,
                                double nsPerTick)
{
  if (lens->state != kSm8750CameraLensOn) return 0;
  if (f->state == kErhaiFocusOff) {
    // The factory's near and far positions; the scan starts a step beyond the far one and ends two beyond the near one, since
    // the lens sags with the tablet's attitude and focuses nearer than the factory's near distance.
    const uint32_t near = lens->stored[0] | (uint32_t)lens->stored[1] << 8, far = lens->stored[2] | (uint32_t)lens->stored[3] << 8;
    const uint32_t coarse = near > far ? (near - far) / 5u : 0u;
    if (coarse < 10u || far < 2u * coarse || near + 3u * coarse > 1023u) return 0;   // an EEPROM not read: the lens rests
    f->infinity = far;
    f->coarse = coarse;
    erhaiFocusRestart(f);
  }
  const double open = (double)frame->sofTicks * nsPerTick + ((double)(frame->height / 4u) - frame->exposure) * ERHAI_FOCUS_LINE_NS;
  return lens->position == f->want && open >= (double)lens->movedTicks * nsPerTick + ERHAI_FOCUS_SETTLE_NS;
}

#ifdef __APPLE__
static inline void erhaiFocusLive(ErhaiFocus *f, io_connect_t connection, const uint8_t *raw, const Sm8750CameraLiveFrame *frame)
{
  if (frame->sensor != kSm8750CameraRear) return;
  Sm8750CameraLiveLensArgs ask = {kSm8750CameraLiveVersion, kSm8750CameraLensKeep};
  Sm8750CameraLiveLensState lens = {0};
  size_t size = sizeof lens;
  mach_timebase_info_data_t base = {0, 0};
  if (mach_timebase_info(&base) != KERN_SUCCESS ||
      IOConnectCallStructMethod(connection, kSm8750CameraLiveLens, &ask, sizeof ask, &lens, &size) != KERN_SUCCESS)
    return;
  if (erhaiFocusDue(f, frame, &lens, (double)base.numer / base.denom)) {
    const ErhaiFocusSample m = erhaiFocusMeasure(raw, frame);
    erhaiFocusNext(f, &m);
  }
  if (lens.state != kSm8750CameraLensOn || f->want == lens.position) return;
  ask.position = f->want;
  size = sizeof lens;
  IOConnectCallStructMethod(connection, kSm8750CameraLiveLens, &ask, sizeof ask, &lens, &size);
}
#endif
