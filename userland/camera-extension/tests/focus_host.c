// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ErhaiCameraFocus.h: the sharpness of synthetic frames, and the search against a lens with a measured focus curve.
#include "ErhaiCameraFocus.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static double noise(void)   // normal, mean 0, deviation 1
{
  double s = -6;
  for (int i = 0; i < 12; ++i) s += (double)rand() / RAND_MAX;
  return s;
}

// ------------------------------------------------------------------------------------------------------------ the pixels
enum { kW = 2104, kH = 1560, kStride = 2640 };
enum { kTexture, kSlope, kLamps };

// Random 13-pixel tiles, the same with clipped lamps, or a slope, box-blurred over 2 blur + 1 pixels; `level` in 10-bit steps at gain 1.
static ErhaiFocusSample frame(int scene, int blur, double level, uint32_t gain, double zoom)
{
  static double plane[kH][kW], sum[kH + 1][kW + 1];
  static uint8_t raw[kStride * kH], tile[400][400];
  for (int i = 0; i < 400; ++i)
    for (int j = 0; j < 400; ++j) tile[i][j] = (uint8_t)((i * 2654435761u ^ j * 40503u ^ (uint32_t)(i * j) * 97u) >> 7);
  for (int y = 0; y < kH; ++y)
    for (int x = 0; x < kW; ++x) {
      const double u = (x - kW / 2) / zoom + kW, v = (y - kH / 2) / zoom + kH;
      const int i = (int)(v / 13), j = (int)(u / 13);
      plane[y][x] = scene == kSlope ? .5 + (double)x / kW
                                    : scene == kLamps && i % 24 == 0 && j % 24 == 0 ? 60. : .6 + .8 * tile[i][j] / 255.;
    }
  for (int y = 0; y < kH; ++y)
    for (int x = 0; x < kW; ++x) sum[y + 1][x + 1] = plane[y][x] + sum[y][x + 1] + sum[y + 1][x] - sum[y][x];
  for (int y = 0; y < kH; ++y)
    for (int x = 0; x < kW; ++x) {
      const int a = y > blur ? y - blur : 0, b = y + blur + 1 < kH ? y + blur + 1 : kH;
      const int c = x > blur ? x - blur : 0, d = x + blur + 1 < kW ? x + blur + 1 : kW, g = (int)gain;
      const double light = level * g * (sum[b][d] - sum[a][d] - sum[b][c] + sum[a][c]) / ((b - a) * (d - c));
      const double value = 64.5 + light + noise() * sqrt((.154 * g + .0148) * light + .0706 * g * g + .669);
      const unsigned v = value < 0 ? 0 : value > 1023 ? 1023 : (unsigned)value;
      uint8_t *p = raw + y * kStride + x / 4 * 5;
      p[x & 3] = (uint8_t)(v >> 2);
      p[4] = (uint8_t)((p[4] & ~(3u << 2 * (x & 3))) | (v & 3) << 2 * (x & 3));
    }
  const Sm8750CameraLiveFrame f = {.sensor = kSm8750CameraRear, .width = kW, .height = kH, .stride = kStride, .bayer = 3,
                                   .black = 64, .exposure = 960, .gain = gain * 1024, .gainUnit = 1024, .bytes = sizeof raw};
  return erhaiFocusMeasure(raw, &f);
}

static int near(double a, double b, double by) { return fabs(a / b - 1) < by; }

static void test_pixels(void)
{
  const ErhaiFocusSample sharp = frame(kTexture, 0, 160, 1, 1);
  float last = sharp.sharpness;
  for (int blur = 2; blur <= 8; blur += 2) {
    const float s = frame(kTexture, blur, 160, 1, 1).sharpness;
    assert(s < last * .8f);
    last = s;
  }
  // The same scene at other exposures and gains, and magnified by the 3 % the lens changes it by over its whole range.
  const ErhaiFocusSample dim = frame(kTexture, 0, 40, 1, 1), dark = frame(kTexture, 0, 10, 16, 1);
  assert(near(dim.sharpness, sharp.sharpness, .03) && near(dark.sharpness, sharp.sharpness, .03));
  assert(near(dim.light * 4, sharp.light, .02) && near(dark.light * 16, sharp.light, .02) && near(sharp.mean, 160, .02));
  assert(near(frame(kTexture, 0, 160, 1, 1.03).sharpness, sharp.sharpness, .1));   // fewer edges in view: 6 % less
  // Nothing to focus on: noise at the highest gain and a slope read the same at any blur. Lamps grow with the blur, and do not
  // hide what the rest of the scene loses.
  assert(frame(kSlope, 0, 10, 16, 1).sharpness < sharp.sharpness * .1f);
  assert(near(frame(kSlope, 0, 10, 16, 1).sharpness, frame(kSlope, 8, 10, 16, 1).sharpness, .1));
  assert(frame(kLamps, 8, 100, 1, 1).sharpness < frame(kLamps, 0, 100, 1, 1).sharpness * .35f);
}

// ------------------------------------------------------------------------------------------------------------ the search
// Sharpness by lens position, measured on the tablet: one still scene near the tablet.
static const double kCurve[][2] = {{0, 7.13},    {200, 7.50},  {303, 10.84}, {350, 13.13}, {400, 13.58}, {450, 10.80},
                                   {497, 8.71},  {550, 7.34},  {620, 6.32},  {700, 5.78},  {1023, 5.5}};

typedef struct {
  double shift, detail, jitter, scale;   // the curve moved along the lens range, its height, its noise; brightness
  int shaking;
} Scene;

static double curve(const Scene *s, double position)
{
  if (!s->detail) return 7;
  position -= s->shift;
  if (position < 0) position = 0;
  int i = 0;
  while (kCurve[i + 1][0] < position) ++i;
  const double t = (position - kCurve[i][0]) / (kCurve[i + 1][0] - kCurve[i][0]);
  return kCurve[i][1] + t * (kCurve[i + 1][1] - kCurve[i][1]);
}

typedef struct {
  ErhaiFocus f;
  Sm8750CameraLiveLensState lens;
  double before, now, held;   // the position before the last move; ms; when the search last ended
  uint32_t exposure;
  unsigned moves;
} Rig;

static Rig rig(uint32_t exposure)
{
  Rig r = {.exposure = exposure, .now = 1000};
  r.lens = (Sm8750CameraLiveLensState){.state = kSm8750CameraLensOn, .stored = {500 & 255, 500 >> 8, 300 & 255, 300 >> 8, 255, 255}};
  return r;
}

// `ms` of frames. A frame exposed before the lens came to rest shows it where it was, which must not reach the search.
static void run(Rig *r, const Scene *s, double ms)
{
  for (const double end = r->now + ms; r->now < end; r->now += 1000. / 30) {
    const Sm8750CameraLiveFrame frame = {.height = kH, .exposure = r->exposure, .sofTicks = (uint64_t)(r->now * 1e3)};
    const double open = r->now + (kH / 4 - (double)r->exposure) * .010417;
    const double at = open < r->lens.movedTicks * 1e-3 + 10.7 ? r->before : r->lens.position;
    const double shake = s->shaking ? .2 + .4 * rand() / RAND_MAX : 1;
    const ErhaiFocusSample m = {(float)(curve(s, at) * shake * (1 + s->jitter * noise())), (float)s->scale,
                                (float)(s->scale * 80), 0};
    const uint32_t scans = r->f.scans;
    if (erhaiFocusDue(&r->f, &frame, &r->lens, 1e3)) erhaiFocusNext(&r->f, &m);
    if (r->f.scans != scans) r->held = r->now;
    if (r->f.want != r->lens.position) {
      r->before = r->lens.position;
      r->lens.position = r->f.want;
      r->lens.movedTicks = (uint64_t)((r->now + 18.5) * 1e3);   // the readout, 16.3 ms, and the way to the driver and back
      ++r->moves;
    }
  }
}

static double focused(const Rig *r, const Scene *s) { return curve(s, r->lens.position) / 13.58; }

static void test_search(void)
{
  // A still scene, in good light and at the longest exposure: in focus within a second, and then a minute without a move.
  for (uint32_t exposure = 960; exposure <= 2880; exposure += 1920)
    for (double shift = -90; shift <= 150; shift += 30) {
      Rig r = rig(exposure);
      Scene s = {.shift = shift, .detail = 1, .jitter = .01, .scale = 0.1};
      run(&r, &s, 300);   // the exposure still rising
      s.scale = 1;
      run(&r, &s, 60000);
      printf("exposure %u peak %.0f: held at %u after %.0f ms, %u moves\n", exposure, 385 + shift, r.lens.position,
             r.held - 1000, r.moves);
      assert(focused(&r, &s) >= .97 && r.held - 1000 <= 1000 && r.f.scans == 1);
    }
  {   // nothing to focus on: the far position, and no second search
    Rig r = rig(2880);
    const Scene s = {.jitter = .02, .scale = 1};
    run(&r, &s, 60000);
    assert(r.lens.position == 300 && r.f.scans == 1);
  }
  {   // the light doubles: one search; the scene moves: none while it does, one when it rests
    Rig r = rig(960);
    Scene s = {.detail = 1, .jitter = .01, .scale = 1};
    run(&r, &s, 3000);
    s.scale = 2;
    run(&r, &s, 10000);
    assert(focused(&r, &s) >= .97 && r.f.scans == 2);
    const uint32_t scans = r.f.scans;
    s.shaking = 1;
    run(&r, &s, 10000);
    assert(r.f.scans == scans);
    s.shaking = 0;
    s.shift = 120;
    run(&r, &s, 1500);
    assert(focused(&r, &s) >= .97 && r.f.scans == scans + 1);
    run(&r, &s, 60000);
    assert(r.f.scans == scans + 1);
  }
  for (double at = 100; at <= 700; at += 100) {   // the scene changes during the search
    Rig r = rig(960);
    Scene s = {.shift = 120, .detail = 1, .jitter = .01, .scale = 1};
    run(&r, &s, at);
    s.shift = -60;
    run(&r, &s, 4000);
    printf("changed after %.0f ms: held at %u, %.2f of the best, after %u searches\n", at, r.lens.position, focused(&r, &s),
           r.f.scans);
    assert(focused(&r, &s) * ERHAI_FOCUS_CHANGE >= 1 && r.f.scans <= 3);   // what a held focus tolerates
  }
  {   // no factory positions: the lens is left at rest
    Rig r = rig(960);
    const Scene s = {.detail = 1, .scale = 1};
    memset(r.lens.stored, 0, sizeof r.lens.stored);
    run(&r, &s, 1000);
    assert(!r.moves);
  }
  {   // zero, negative, and non-finite sharpness inputs around a peak must not produce NaN -> uint32_t UB
    const float cases[6][3] = {
        {0.f, 10.f, 0.f},
        {0.f, 10.f, 1.f},
        {1.f, 10.f, 0.f},
        {1.f, INFINITY, 1.f},
        {0.f, 10.f, NAN},
        {-1.f, 10.f, 1.f},
    };
    for (size_t k = 0; k < 6; ++k) {
      ErhaiFocus f = {.state = kErhaiFocusCoarse, .first = 300, .step = 40, .coarse = 40, .count = 3, .infinity = 300};
      for (uint32_t i = 0; i < 3; ++i) {
        const ErhaiFocusSample m = {cases[k][i], 1.f, 80.f, 0.f};
        erhaiFocusNext(&f, &m);
      }
      assert(f.state == kErhaiFocusCheck);
      assert(f.want == f.first + 1u * f.step);
    }
    // Verify a flat bright frame legitimately yields sharpness == 0.f from erhaiFocusMeasure().
    static uint8_t raw[kStride * kH];
    memset(raw, 0x96, sizeof raw);
    const Sm8750CameraLiveFrame frame = {.sensor = kSm8750CameraRear, .width = kW, .height = kH, .stride = kStride, .bayer = 3,
                                         .exposure = 1000, .gain = 100};
    const ErhaiFocusSample flat = erhaiFocusMeasure(raw, &frame);
    assert(flat.sharpness == 0.f && flat.mean >= 16.f);
  }
}

int main(void)
{
  test_search();
  test_pixels();
  puts("focus_host: passed");
  return 0;
}
