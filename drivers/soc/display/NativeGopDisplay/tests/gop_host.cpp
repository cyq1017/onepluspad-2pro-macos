// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of NativeGopDisplay's composition and swap pipeline (GopCompose.h):
//   - geometry: rectangles, clamping, clipping at the panel's four edges, the cursor's damage (one box or two rectangles);
//   - pixels: round(a * b / 255) exhaustively, premultiplied 'BGRA' over an opaque pixel against a reference, saturation, the half
//     float and extended-range conversions against references, every base format;
//   - the overlay: the glyph rectangle from IOSurface's origin-and-extents words, its place on the panel (off every edge, far away),
//     the row spans, and whole composed rows and damage rectangles against a per-pixel reference composition;
//   - the layers: mask bits, a null surface turning a layer off, unchanged layers, the surfaces taken and released, the cursor's origin;
//   - the jobs: the slot (refresh never over a swap's job, merges), the completion rule (admitSwap) in each mode, take and finish;
//   - the panel plan: copy mode (whole panel, the cursor's old and new rectangles) and flip mode (a cursor forces the copy and the boot
//     framebuffer back; flips resume once it hides; refreshes of a flipped surface do nothing);
//   - refresh copies: the ticks 1, 2, 4, 8, 16, 30, each policy, none while a swap waits;
//   - a simulation of WindowServer (three framebuffers in turn, drawn by a GPU that finishes after the swap, a moving and hiding
//     cursor at the panel's edges), the family (queue, current swap, completion handing the replaced surfaces back, which WindowServer
//     draws into at once), the VBL timer, the GPU's fences and the copy thread (20 ms full copies): with native-gop-display-defer=1 or
//     2 no copy ever reads a surface WindowServer is drawing, the panel equals the reference composition whenever everything is idle and
//     at the end; with defer=0 (before 2026-11-12) the same workload tears (the race of 2026-11-11, reproduced); a slow GPU (fence
//     waits that give up) still ends with the right frame; flip mode never shows a flipped surface while a cursor is on;
//   - the copy's prepare of a surface Sm8750Dpu's window also holds (sm8750PrepareSurface against XNU's read-only rule): never refused,
//     whichever came first and however the other prepared it (the black copies after the first flips of 2026-11-15, reproduced).
//   - the fixed refresh contract (GopRefresh.h): the 32.32 periods against the family's own constants (60 Hz
//     0x04444444, 24 Hz 0x0aaaaaaa), 120 Hz min = max = 0x02222222 and 8333333 ns, the accepted range, and the VBL tick's absolute
//     deadlines (phase kept across mid-period re-arms, missed ticks skipped without a burst, a fresh grid after a long stall).
//   c++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I.. gop_host.cpp -o /tmp/gop_host && /tmp/gop_host
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <queue>
#include <random>
#include <vector>
#include "../CopyRows.h"
#include "GopCompose.h"
#include "GopExternal.h"
#include "GopFrameInfo.h"
#include "SurfacePixels.h"
#include "GopRefresh.h"
#include "../Sm8750Dpu/Sm8750DpuFlipClient.h"           // sm8750PrepareSurface: how the copy's kept maps prepare a surface
#include "../../Sm8750Dpu/tests/prepare_model.h"       // XNU's read-only prepare rule, modelled

using namespace gopcompose;
static int failures, checks;
#define CHECK(c) do { ++checks; if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

// ------------------------------------------------------------------------------------------------------------------- geometry
static void testGeometry()
{
  CHECK(makeRect(0, 0, 0, 5).empty());
  CHECK(makeRect(5, 0, 4, 5).empty());
  CHECK((makeRect(-5, -5, 5, 5) == Rect{-5, -5, 10, 10}));
  const Rect panel = panelRect(3392, 2400);
  CHECK((panel == Rect{0, 0, 3392, 2400}));
  CHECK((intersect(makeRect(-10, -10, 20, 20), panel) == Rect{0, 0, 20, 20}));
  CHECK((intersect(makeRect(3382, 2394, 3492, 2464), panel) == Rect{3382, 2394, 10, 6}));
  CHECK(intersect(makeRect(4000, 0, 4100, 10), panel).empty());
  CHECK(intersect(makeRect(-200, 0, -72, 10), panel).empty());
  CHECK((intersect(makeRect(-(int64_t(1) << 40), 0, int64_t(1) << 40, 10), panel) == Rect{0, 0, 3392, 10}));   // clamped, no overflow
  CHECK((unite(Rect{}, Rect{1, 2, 3, 4}) == Rect{1, 2, 3, 4}));
  CHECK((unite(Rect{1, 2, 3, 4}, Rect{}) == Rect{1, 2, 3, 4}));
  CHECK((unite(Rect{0, 0, 2, 2}, Rect{10, 10, 2, 2}) == Rect{0, 0, 12, 12}));
  CHECK(Rect{}.area() == 0 && (Rect{0, 0, 3, 4}.area() == 12));
  Damage d = cursorDamage(Rect{}, Rect{});
  CHECK(d.count == 0);
  d = cursorDamage(Rect{}, Rect{10, 10, 64, 64});
  CHECK(d.count == 1 && (d.rect[0] == Rect{10, 10, 64, 64}));
  d = cursorDamage(Rect{10, 10, 64, 64}, Rect{});
  CHECK(d.count == 1 && (d.rect[0] == Rect{10, 10, 64, 64}));
  d = cursorDamage(Rect{10, 10, 64, 64}, Rect{20, 15, 64, 64});   // a small move: one box
  CHECK(d.count == 1 && (d.rect[0] == Rect{10, 10, 74, 69}));
  d = cursorDamage(Rect{10, 10, 64, 64}, Rect{80, 10, 64, 64});   // apart but close: still one box (134 x 64 <= 2 x 2 x 4096)
  CHECK(d.count == 1 && (d.rect[0] == Rect{10, 10, 134, 64}));
  d = cursorDamage(Rect{0, 0, 64, 64}, Rect{2000, 1500, 64, 64});  // a jump: the two rectangles, not the box between
  CHECK(d.count == 2 && (d.rect[0] == Rect{0, 0, 64, 64}) && (d.rect[1] == Rect{2000, 1500, 64, 64}));
}

// --------------------------------------------------------------------------------------------------------------------- pixels
static uint32_t referenceBlend(uint32_t dst, uint32_t src)
{
  const unsigned a = src >> 24;
  if (a == 255) return src;
  if (a == 0) return dst;
  uint32_t out = 0xff000000u;
  for (unsigned shift = 0; shift < 24; shift += 8) {
    const unsigned num = (src >> shift & 255) * a + (dst >> shift & 255) * (255 - a);
    const unsigned r = (2 * num + 255) / 510;
    out |= uint32_t(r > 255 ? 255 : r) << shift;
  }
  return out;
}
static double halfValue(uint16_t h)
{
  const int e = h >> 10 & 31, m = h & 1023;
  const double s = h & 0x8000 ? -1 : 1;
  if (e == 31) return m ? NAN : s * INFINITY;
  if (!e) return s * std::ldexp(m, -24);
  return s * std::ldexp(1024 + m, e - 25);
}
static void testPixels()
{
  bool exact = true;
  for (uint32_t a = 0; a < 256; a++)
    for (uint32_t b = 0; b < 256; b++)
      if (mul255(a, b) != (2 * a * b + 255) / 510) exact = false;
  CHECK(exact);
  CHECK(blendOver(0xff123456, 0xffabcdef) == 0xffabcdef);   // opaque source
  CHECK(blendOver(0xff123456, 0) == 0xff123456);            // transparent
  CHECK(blendOver(0xffffffff, 0x80000000) == 0xff7f7f7f);   // half black over white
  CHECK(blendOver(0xffffffff, 0x80ffffff) == 0xffffffff);   // half white over white
  CHECK(blendOver(0xff000000, 0x80ffffff) == 0xff808080);   // half straight-alpha white over black
  CHECK(blendOver(0xff000000, 0x06555555) == 0xff020202);   // WindowServer 2.4%-alpha white tip over black (no halo)
  std::mt19937 random(1);
  bool matches = true;
  for (int i = 0; i < 200000; i++) {
    const uint32_t a = random() % 256, dst = 0xff000000u | (random() & 0xffffff);
    uint32_t src = a << 24;
    for (unsigned shift = 0; shift < 24; shift += 8) src |= (a ? random() % (a + 1) : 0) << shift;   // premultiplied: channel <= alpha
    if (i % 7 == 0) src = random();                                                             // and anything at all
    if (blendOver(dst, src) != referenceBlend(dst, src)) matches = false;
  }
  CHECK(matches);
  uint32_t row[5] = {0xff000000, 0xffffffff, 0xff808080, 0xff102030, 0xff0000ff}, over[5] = {0, 0xff00ff00, 0x80000000, 0x01010101, 0x80800000};
  blendSpan(row, over, 5);
  CHECK(row[0] == 0xff000000 && row[1] == 0xff00ff00 && row[2] == 0xff404040);
  CHECK(row[3] == referenceBlend(0xff102030, 0x01010101) && row[4] == referenceBlend(0xff0000ff, 0x80800000));
  // half floats: every one of the 65536 against the decoded value
  bool halves = true;
  for (uint32_t h = 0; h < 65536; h++) {
    const double v = halfValue(uint16_t(h));
    const int want = std::isnan(v) || v <= 0 ? 0 : v >= 1 ? 255 : int(std::floor(v * 255 + 0.5));
    if (halfToByte(uint16_t(h)) != want) halves = false;
  }
  CHECK(halves);
  CHECK(halfToByte(0x3c00) == 255 && halfToByte(0x3800) == 128 && halfToByte(0) == 0 && halfToByte(0xbc00) == 0 && halfToByte(0x7e00) == 0);
  static Tables t;
  t.init();
  CHECK(t.xr10[384] == 0 && t.xr10[383] == 0 && t.xr10[894] == 255 && t.xr10[1023] == 255 && t.xr10[639] == 127);
  bool l10rTable = true;
  for (uint32_t v = 0; v < 1024; v++)
    if (t.unorm10[v] != uint8_t((v * 255u + 511u) / 1023u)) l10rTable = false;
  CHECK(l10rTable);
  CHECK(t.unorm10[0] == 0 && t.unorm10[511] == 127 && t.unorm10[512] == 128 && t.unorm10[1023] == 255);
  // the four base formats
  uint32_t bgra[4] = {0x80112233, 0xffaabbcc, 0, 0xff000000}, out[4];
  convertSpan(kFormatBGRA, bgra, out, 4, t);
  CHECK(!memcmp(out, bgra, sizeof(out)));
  uint32_t b3a8[3] = {894u << 20 | 384u << 10 | 639u, 0, 1023u << 20 | 1023u << 10 | 1023u};
  alignas(uint32_t) uint8_t unaligned[sizeof(b3a8) + 1];
  memcpy(unaligned + 1, b3a8, sizeof(b3a8));
  convertSpan(kFormatB3A8, unaligned + 1, out, 3, t);
  convertSpan(kFormatB3A8, b3a8, b3a8, 3, t);   // in place
  CHECK(b3a8[0] == 0xffff007f && b3a8[1] == 0xff000000 && b3a8[2] == 0xffffffff);
  CHECK(!memcmp(out, b3a8, sizeof(b3a8)));
  uint32_t l10r[4] = {1023u << 20 | 0u << 10 | 512u, 1u << 30 | 511u << 20 | 1023u << 10 | 0u, 3u << 30 | 0u, 2u << 30 | 1023u << 20 | 1023u << 10 | 1023u};
  alignas(uint32_t) uint8_t l10rUnaligned[sizeof(l10r) + 1];
  memcpy(l10rUnaligned + 1, l10r, sizeof(l10r));
  convertSpan(kFormatL10R, l10rUnaligned + 1, out, 4, t);
  convertSpan(kFormatL10R, l10r, l10r, 4, t);   // in place
  CHECK(l10r[0] == 0xffff0080 && l10r[1] == 0xff7fff00 && l10r[2] == 0xff000000 && l10r[3] == 0xffffffff);
  CHECK(!memcmp(out, l10r, sizeof(l10r)));
  uint64_t rgha[2] = {0x3c00ull << 48 | 0x0000ull << 32 | 0x3800ull << 16 | 0x3c00ull, 0xbc00ull << 32 | 0x7bffull << 16 | 0x2e66ull};
  convertSpan(kFormatRGhA, rgha, out, 2, t);
  CHECK(out[0] == (0xff000000u | 255u << 16 | uint32_t(t.half[0x3800 >> 2]) << 8 | 0));
  CHECK(out[1] == (0xff000000u | uint32_t(t.half[0x2e66 >> 2]) << 16 | 255u << 8 | 0));
  CHECK(baseFormat(kFormatBGRA) && baseFormat(kFormatRGhA) && baseFormat(kFormatB3A8) && baseFormat(kFormatL10R) &&
        !baseFormat(fourcc('4', '2', '0', 'v')));
  CHECK(bytesPerPixel(kFormatRGhA) == 8 && bytesPerPixel(kFormatBGRA) == 4 && bytesPerPixel(kFormatB3A8) == 4 &&
        bytesPerPixel(kFormatL10R) == 4);
}

// WindowServer's frames as IOSurface describes them.
static void testSurfacePixels()
{
  constexpr SurfacePixels rows = surfacePixels({4096, 3392, 2400, 13632, 4, 1, 0, 1, 32718848});
  static_assert(rows.offset == 4096 && rows.bytesPerRow == 13632 && rows.bytesPerPixel == 4 && !rows.flagsBytesPerRow);
  // The panel's, as WindowServer makes them: what Mesa's fdl6_layout_image and Linux's dpu_formats.c give for 3392 x 2400 in 4 bytes a pixel.
  constexpr SurfacePixels frame = surfacePixels({0, 3392, 2400, 13568, 4, 1, 2, 1, 33128448});
  static_assert(frame.offset == 0x26000 && frame.flagsBytes == 0x26000 && frame.flagsBytesPerRow == 256 && frame.bytesPerRow == 13568);
  constexpr SurfacePixels wide = surfacePixels({0, 40, 40, 512, 8, 1, 2, 1, 80000000});
  static_assert(wide.offset == 0 && wide.bytesPerRow == 512 && !wide.flagsBytesPerRow);
  static_assert(surfacePixels({0, 330, 201, 0, 4, 1, 1, 2, 80000000}).bytesPerRow == 1344);   // IOSurface knows no row length
  constexpr uint32_t universal = SurfaceCompressionUniversal;
  constexpr SurfacePixels tiles = surfacePixels({0, 3392, 2400, 217088, 1024, 256, universal, 1, 33128448});
  static_assert(tiles.offset == 0x26000 && tiles.flagsBytes == 0x26000 && tiles.flagsBytesPerRow == 256 && tiles.bytesPerRow == 13568);
  // Plain rows: no room for the flags, an offset between pages, a second plane, 8 bytes a pixel.
  constexpr SurfacePixels tight = surfacePixels({0, 3392, 2400, 217088, 1024, 256, universal, 1, 32718847});
  static_assert(tight.offset == 0 && tight.bytesPerRow == 13568 && !tight.flagsBytesPerRow);
  static_assert(!surfacePixels({1024, 3392, 2400, 217088, 1024, 256, universal, 1, 40000000}).flagsBytesPerRow);
  static_assert(!surfacePixels({0, 3392, 2400, 217088, 1024, 256, universal, 2, 50000000}).flagsBytesPerRow);
  static_assert(!surfacePixels({0, 3392, 2400, 434176, 2048, 256, universal, 1, 80000000}).flagsBytesPerRow);
  constexpr SurfacePixels alpha = surfacePixels({32768, 100, 100, 1792, 256, 256, universal, 2, 80000000});
  static_assert(alpha.offset == 32768 && alpha.bytesPerRow == 128 && alpha.bytesPerPixel == 1);
  static_assert(surfacePixels({0, 16, 16, 320, 320, 256, universal, 1, 80000000}).bytesPerPixel == 0);   // 10 bits a pixel
  CHECK(plainFormat(kFormatBGRALossless) == kFormatBGRA && plainFormat(kFormatB3A8) == kFormatB3A8 &&
        plainFormat(fourcc('&', 'b', '3', '8')) == kFormatB3A8 && plainFormat(kFormatL10R) == kFormatL10R);
}

// --------------------------------------------------------------------------------------------------------------------- overlay
static void testOverlay()
{
  CHECK((glyphRect(128, 128, nullptr) == Rect{0, 0, 128, 128}));
  const uint32_t inside[6] = {16, 8, 32, 48, 20, 10}, past[6] = {120, 100, 32, 64, 121, 101}, outside[6] = {200, 0, 8, 8, 0, 0},
                 none[6] = {0, 0, 0, 0, 0, 0}, flat[6] = {4, 4, 0, 8, 4, 4}, hotOut[6] = {16, 8, 32, 48, 60, 10},
                 hotPast[6] = {120, 100, 32, 64, 121, 130};
  CHECK((glyphRect(128, 128, inside) == Rect{16, 8, 32, 48}));
  CHECK((glyphRect(128, 128, past) == Rect{120, 100, 8, 28}));
  CHECK((glyphRect(128, 128, outside) == Rect{0, 0, 128, 128}));
  CHECK((glyphRect(128, 128, none) == Rect{0, 0, 128, 128}));
  CHECK((glyphRect(128, 128, flat) == Rect{0, 0, 128, 128}));
  CHECK((glyphRect(128, 128, hotOut) == Rect{0, 0, 128, 128}));    // a hot spot outside the glyph: the words are not trusted
  CHECK((glyphRect(128, 128, hotPast) == Rect{0, 0, 128, 128}));   // ... nor one outside the part of it inside the surface
  CHECK(glyphRect(0, 0, inside).empty());
  int32_t hx = -1, hy = -1;
  hotSpot(inside, &hx, &hy);
  CHECK(hx == 20 && hy == 10);
  Overlay o;
  o.visible = true;
  o.glyph = {0, 0, 128, 128};
  o.x = -10;
  o.y = -20;
  CHECK((overlayOnPanel(o, 3392, 2400) == Rect{0, 0, 118, 108}));   // the top left corner
  o.x = 3342;
  o.y = 2364;
  CHECK((overlayOnPanel(o, 3392, 2400) == Rect{3342, 2364, 50, 36}));   // the bottom right corner
  o.x = -128;
  o.y = 500;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());   // just off the left edge
  o.x = 3392;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());   // just off the right edge
  o.x = 100;
  o.y = -128;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());   // off the top
  o.y = 2400;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());   // off the bottom
  o.x = INT32_MIN;
  o.y = INT32_MAX;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());   // nonsense words: nothing, no overflow
  o.x = 1000;
  o.y = 600;
  o.glyph = {16, 8, 32, 48};
  CHECK((overlayOnPanel(o, 3392, 2400) == Rect{1016, 608, 32, 48}));   // only the glyph
  o.visible = false;
  CHECK(overlayOnPanel(o, 3392, 2400).empty());
  o.visible = true;
  o.x = -20;
  o.y = 0;
  o.glyph = {0, 0, 64, 64};
  const Rect on = overlayOnPanel(o, 3392, 2400);
  Span s = overlaySpan(o, on, 10, 0, 3392);
  CHECK(s.from == 0 && s.to == 44 && s.sx == 20 && s.sy == 10);
  s = overlaySpan(o, on, 10, 30, 40);
  CHECK(s.from == 30 && s.to == 40 && s.sx == 50 && s.sy == 10);
  CHECK(overlaySpan(o, on, 64, 0, 3392).empty() && overlaySpan(o, on, 10, 44, 3392).empty() && overlaySpan(o, Rect{}, 10, 0, 50).empty());
}

// A test surface: pixels and its RowSource.
struct TestSurface {
  uint32_t width = 0, height = 0, format = kFormatBGRA;
  uint64_t rowBytes = 0;
  std::vector<uint8_t> bytes;
  RowSource source() const {return {bytes.data(), rowBytes, width, height, format};}
  void make(uint32_t w, uint32_t h, uint32_t f, uint64_t pad)
  {
    width = w;
    height = h;
    format = f;
    rowBytes = uint64_t(w) * bytesPerPixel(f) + pad;
    bytes.assign(size_t(rowBytes * h), 0xcd);
  }
  uint32_t *word(uint32_t x, uint32_t y) {return reinterpret_cast<uint32_t *>(bytes.data() + y * rowBytes + uint64_t(x) * 4);}
  uint64_t *dword(uint32_t x, uint32_t y) {return reinterpret_cast<uint64_t *>(bytes.data() + y * rowBytes + uint64_t(x) * 8);}
};


// ---------------------------------------------------------------------------------------------------------------- parallel copy rows
static void testParallelRows()
{
  CHECK(gopcopy::sliceCount(INT32_MIN, INT32_MAX, 3) == 3);
  const gopcopy::RowSlice wide = gopcopy::sliceAt(INT32_MIN, INT32_MAX, 1, 0);
  CHECK(wide.y0 == INT32_MIN && wide.y1 == INT32_MAX);
  const gopcopy::RowSlice middle = gopcopy::sliceAt(INT32_MIN, INT32_MAX, 3, 1);
  CHECK(middle.y0 == -715827883 && middle.y1 == 715827882);
  const gopcopy::RowSlice last = gopcopy::sliceAt(INT32_MIN, INT32_MAX, 3, 2);
  CHECK(last.y0 == middle.y1 && last.y1 == INT32_MAX);

  // The kernel compositor uses the same half-open slices.  Check every
  // worker count used by the boot A/B (including the invalid/zero setting),
  // that slices are balanced, contiguous and cover each requested rectangle.
  const int32_t y0 = 3, y1 = 40;
  for (unsigned workers : {0u, 1u, 2u, 4u, 6u, 64u}) {
    const unsigned n = gopcopy::sliceCount(y0, y1, workers);
    CHECK(n == (workers ? (workers < unsigned(y1 - y0) ? workers : unsigned(y1 - y0)) : 1u));
    int32_t cursor = y0;
    for (unsigned i = 0; i < n; i++) {
      const gopcopy::RowSlice slice = gopcopy::sliceAt(y0, y1, workers, i);
      CHECK(slice.y0 == cursor && slice.y1 > slice.y0 && slice.y1 <= y1);
      cursor = slice.y1;
    }
    CHECK(cursor == y1);
    const gopcopy::RowSlice invalid = gopcopy::sliceAt(y0, y1, workers, n);
    CHECK(invalid.y0 == y1 && invalid.y1 == y1);
  }
  CHECK(gopcopy::sliceCount(8, 8, 4) == 0 && gopcopy::sliceAt(8, 8, 4, 0).y0 == 8);

  // Compose one frame serially and by row slices.  Each slice has private
  // scratch/line storage, as the worker path does; the resulting panel must
  // be byte-for-byte identical, including conversion and cursor blending.
  constexpr uint32_t width = 53, height = 37;
  TestSurface base, cursorSurface;
  base.make(width, height, kFormatBGRA, 16);
  cursorSurface.make(13, 11, kFormatBGRA, 8);
  std::mt19937 rng(0x51ce);
  for (uint32_t y = 0; y < height; y++)
    for (uint32_t x = 0; x < width; x++)
      *base.word(x, y) = 0xff000000u | (rng() & 0xffffffu);
  for (uint32_t y = 0; y < cursorSurface.height; y++)
    for (uint32_t x = 0; x < cursorSurface.width; x++) {
      const uint32_t a = (x + 3 * y) % 5 == 0 ? 0 : (rng() % 256);
      *cursorSurface.word(x, y) = (a << 24) | ((a * 3 / 4) << 16) | ((a * 2 / 3) << 8) | (a / 2);
    }
  Overlay overlay;
  overlay.visible = true;
  overlay.x = -4;
  overlay.y = 15;
  overlay.glyph = {0, 0, int32_t(cursorSurface.width), int32_t(cursorSurface.height)};
  const Rect whole = panelRect(width, height), on = overlayOnPanel(overlay, width, height);
  const RowSource baseRows = base.source(), cursorRows = cursorSurface.source();
  static Tables tables;
  tables.init();
  std::vector<uint32_t> serial(size_t(width) * height), sliced(serial.size());
  std::vector<uint8_t> scratch(width * 8);
  for (uint32_t y = 0; y < height; y++)
    composeRow(serial.data() + size_t(y) * width, scratch.data(), int32_t(y), 0, int32_t(width), &baseRows, &cursorRows, overlay, on,
               tables);
  for (unsigned workers : {1u, 2u, 4u, 6u}) {
    std::fill(sliced.begin(), sliced.end(), 0xdeadbeefu);
    const unsigned n = gopcopy::sliceCount(whole.y, whole.bottom(), workers);
    for (unsigned i = 0; i < n; i++) {
      const gopcopy::RowSlice s = gopcopy::sliceAt(whole.y, whole.bottom(), workers, i);
      std::vector<uint32_t> line(width);
      std::vector<uint8_t> workerScratch(width * 8);
      for (int32_t y = s.y0; y < s.y1; y++) {
        composeRow(line.data(), workerScratch.data(), int32_t(y), 0, int32_t(width), &baseRows, &cursorRows, overlay, on, tables);
        memcpy(sliced.data() + size_t(y) * width, line.data(), width * sizeof(uint32_t));
      }
    }
    CHECK(sliced == serial);
  }

  // The production sampler runs after all row bands join and reads complete scanout rows.
  // Sampling a worker's private line across the full panel would inspect unfilled columns;
  // the joined scanout must retain the frame's lit-pixel statistic for six workers.
  uint64_t joinedSamples = 0, joinedLit = 0;
  for (uint32_t y = 0; y < height; y += 16)
    for (uint32_t x = 0; x < width; x += 16) {
      const uint32_t p = sliced[size_t(y) * width + x];
      ++joinedSamples;
      joinedLit += (p & 0x00ffffffu) != 0;
    }
  CHECK(joinedSamples != 0 && joinedLit * 2 >= joinedSamples);
}

// The reference: pixel by pixel from the definitions (base converted, black outside it, the glyph blended where it lies).
static uint32_t referencePixel(int32_t x, int32_t y, TestSurface *base, TestSurface *cursor, const Overlay &o, const Tables &t)
{
  uint32_t p = kBlack;
  if (base && x >= 0 && y >= 0 && uint32_t(x) < base->width && uint32_t(y) < base->height) {
    if (base->format == kFormatRGhA)
      convertSpan(kFormatRGhA, base->dword(x, y), &p, 1, t);
    else
      convertSpan(base->format, base->word(x, y), &p, 1, t);
  }
  if (cursor && o.visible) {
    const int64_t sx = int64_t(x) - o.x, sy = int64_t(y) - o.y;
    if (sx >= o.glyph.x && sx < o.glyph.right() && sy >= o.glyph.y && sy < o.glyph.bottom()) p = blendOver(p, *cursor->word(uint32_t(sx), uint32_t(sy)));
  }
  return p;
}
static void testCompose()
{
  const uint64_t visible = 3392 * 4, stride = visible + 64, height = 2400, offset = 4096;
  const uint64_t length = offset + (height - 1) * stride + visible;
  CHECK(surfaceRowsFit(length, offset, stride, visible, height));
  CHECK(!surfaceRowsFit(length - 1, offset, stride, visible, height));
  CHECK(!surfaceRowsFit(length, offset, visible - 1, visible, height));
  CHECK(surfaceRowsFit(visible, 0, UINT64_MAX, visible, 1));
  CHECK(!surfaceRowsFit(visible, 0, UINT64_MAX, visible, 2));
  CHECK(!surfaceRowsFit(visible, UINT64_MAX, visible, visible, 1));

  static Tables t;
  t.init();
  std::mt19937 random(7);
  const uint32_t pw = 64, ph = 40;
  const uint32_t formats[4] = {kFormatBGRA, kFormatRGhA, kFormatB3A8, kFormatL10R};
  bool same = true;
  unsigned scenes = 0, blended = 0;
  for (int scene = 0; scene < 600; scene++) {
    TestSurface base, cursor;
    const uint32_t format = formats[scene % 4];
    const bool narrow = scene % 5 == 1, noBase = scene % 11 == 3;
    base.make(narrow ? 50 : pw, narrow ? 30 : ph, format, (scene % 4) * 16);
    for (uint32_t y = 0; y < base.height; y++)
      for (uint32_t x = 0; x < base.width; x++) {
        if (format == kFormatRGhA)
          *base.dword(x, y) = uint64_t(random()) << 32 | random();
        else
          *base.word(x, y) = format == kFormatBGRA ? (0xff000000u | (random() & 0xffffff)) : random();
      }
    cursor.make(16, 16, kFormatBGRA, (scene % 3) * 8);
    for (uint32_t y = 0; y < 16; y++)
      for (uint32_t x = 0; x < 16; x++) {
        const uint32_t a = random() % 4 == 0 ? 0 : random() % 4 == 0 ? 255 : random() % 256;
        uint32_t px = a << 24;
        for (unsigned shift = 0; shift < 24; shift += 8) px |= (a ? random() % (a + 1) : 0) << shift;
        *cursor.word(x, y) = px;
      }
    Overlay o;
    o.visible = scene % 9 != 4;
    o.x = int32_t(random() % (pw + 40)) - 20;
    o.y = int32_t(random() % (ph + 40)) - 20;
    uint32_t words[6] = {uint32_t(uint32_t(random() % 6)), uint32_t(uint32_t(random() % 6)), uint32_t(uint32_t(4 + random() % 14)), uint32_t(uint32_t(4 + random() % 14)), 0, 0};
    words[4] = words[0] + 1;
    words[5] = words[1] + 1;
    o.glyph = glyphRect(16, 16, scene % 2 ? words : nullptr);
    const Rect on = overlayOnPanel(o, pw, ph);
    const RowSource bs = base.source(), cs = cursor.source();
    // a whole panel, then a few rectangles of it (the damage path)
    std::vector<uint32_t> line(pw, 0x12345678);
    std::vector<uint8_t> scratch(pw * 8);
    for (int pass = 0; pass < 4; pass++) {
      Rect r = pass == 0 ? panelRect(pw, ph) : intersect(makeRect(random() % pw, random() % ph, random() % (pw + 1) + 1, random() % (ph + 1) + 1), panelRect(pw, ph));
      if (pass == 3) r = on.empty() ? panelRect(pw, ph) : intersect(makeRect(on.x - 3, on.y - 3, on.right() + 3, on.bottom() + 3), panelRect(pw, ph));
      if (r.empty()) continue;
      for (int32_t y = r.y; y < r.bottom(); y++) {
        composeRow(line.data(), scratch.data(), y, r.x, int32_t(r.right()), noBase ? nullptr : &bs, &cs, o, on, t);
        for (int32_t x = r.x; x < r.right(); x++)
          if (line[x] != referencePixel(x, y, noBase ? nullptr : &base, &cursor, o, t)) same = false;
      }
    }
    scenes++;
    if (!on.empty()) blended++;
  }
  CHECK(same);
  CHECK(scenes == 600 && blended > 200);
  // an overlay that is not 'BGRA' is not drawn; one whose geometry runs outside the surface is refused rather than read past
  TestSurface yuv;
  yuv.make(16, 16, fourcc('4', '2', '0', 'v'), 0);
  Overlay o;
  o.visible = true;
  o.glyph = {0, 0, 16, 16};
  const RowSource ys = yuv.source();
  uint32_t line[64];
  uint8_t scratch[512];
  for (auto &p : line) p = 0xff00ff00;
  CHECK(blendOverlayRow(line, scratch, 0, 0, 64, &ys, o, overlayOnPanel(o, 64, 40)) == 0 && line[0] == 0xff00ff00);
  TestSurface small;
  small.make(8, 8, kFormatBGRA, 0);
  const RowSource ss = small.source();
  CHECK(blendOverlayRow(line, scratch, 0, 0, 64, &ss, o, overlayOnPanel(o, 64, 40)) == 0);   // the glyph says 16 wide, the surface is 8
}

// --------------------------------------------------------------------------------------------------------------------- layers
static void testLayers()
{
  int a, b, c, cur, cur2;
  const void *A = &a, *B = &b, *C = &c, *K = &cur, *K2 = &cur2;
  LayerState s;
  SwapLayers w;
  w.mask = 0x7;   // WindowServer's first swap: the frame, layers 1 and 2 off
  w.surface[0] = A;
  LayerChange ch = applySwap(s, w);
  CHECK(ch.base && !ch.baseOff && !ch.overlay && ch.other && ch.taken[0] == A && !ch.released[0] && s.surface[0] == A);
  w = {};
  w.mask = 0x2;   // the cursor shows up at (100, 50)
  w.surface[1] = K;
  w.cursor.destination.x = 100;
  w.cursor.destination.y = 50;
  ch = applySwap(s, w);
  CHECK(!ch.base && ch.overlay && ch.taken[1] == K && s.surface[0] == A && s.surface[1] == K && s.cursor.destination.x == 100 && s.cursor.destination.y == 50);
  w.cursor.destination.x = 110;   // it moves (same surface): a change, nothing taken or released
  ch = applySwap(s, w);
  CHECK(ch.overlay && !ch.taken[1] && !ch.released[1] && s.cursor.destination.x == 110);
  w = {};
  w.mask = 0x1;   // a new frame; the cursor stays where it is
  w.surface[0] = B;
  ch = applySwap(s, w);
  CHECK(ch.base && !ch.overlay && ch.released[0] == A && ch.taken[0] == B && s.surface[1] == K && s.cursor.destination.x == 110);
  w = {};
  w.mask = 0x3;   // a frame and the cursor hidden (typing): the position is not read
  w.surface[0] = C;
  w.cursor.destination.x = 9999;
  ch = applySwap(s, w);
  CHECK(ch.base && ch.overlay && ch.released[0] == B && ch.released[1] == K && !s.surface[1] && s.cursor.destination.x == 110);
  w = {};
  w.mask = 0x2;   // hidden again: nothing changes
  ch = applySwap(s, w);
  CHECK(!ch.overlay && !ch.base && !ch.released[1]);
  w.surface[1] = K2;   // another cursor image
  w.cursor.destination.x = -30;
  w.cursor.destination.y = -40;
  ch = applySwap(s, w);
  CHECK(ch.overlay && ch.taken[1] == K2 && s.cursor.destination.x == -30 && s.cursor.destination.y == -40);
  w = {};
  w.mask = 0x5;   // the display goes to sleep: layers 0 and 2 off
  ch = applySwap(s, w);
  CHECK(!ch.base && ch.baseOff && ch.other && ch.released[0] == C && !s.surface[0] && s.surface[1] == K2);
  ch = applySwap(s, w);   // off again: no change on layer 0
  CHECK(!ch.baseOff && !ch.released[0]);
  w = {};
  w.mask = 0x1;   // the same surface twice in a row is a new frame of it
  w.surface[0] = A;
  applySwap(s, w);
  ch = applySwap(s, w);
  CHECK(ch.base && !ch.taken[0] && !ch.released[0]);
}

// --------------------------------------------------------------------------------------------------------------------- jobs
static void testJobs()
{
  int a, b, k;
  const void *A = &a, *B = &b, *K = &k;
  Slot slot;
  Job displaced, j1, j2, r;
  j1.kind = Job::kFull;
  j1.base = A;
  j1.serial = 1;
  CHECK(offer(slot, j1, &displaced) == Offer::Taken && slot.busy);
  r.kind = Job::kFull;
  r.refresh = true;
  r.base = A;
  r.serial = 2;
  CHECK(offer(slot, r, &displaced) == Offer::Dropped && slot.job.serial == 1);   // a refresh never displaces a swap's job
  j2.kind = Job::kCursor;
  j2.base = A;
  j2.overlay = K;
  j2.serial = 3;
  CHECK(offer(slot, j2, &displaced) == Offer::Merged && displaced.serial == 1);
  CHECK(slot.job.kind == Job::kFull && slot.job.overlay == K && slot.job.serial == 3 && !slot.job.refresh);
  Slot refreshSlot;
  offer(refreshSlot, r, &displaced);
  Job r2 = r;
  r2.serial = 4;
  r2.last = true;
  CHECK(offer(refreshSlot, r2, &displaced) == Offer::Merged && refreshSlot.job.refresh && refreshSlot.job.last);
  j2.serial = 5;
  CHECK(offer(refreshSlot, j2, &displaced) == Offer::Merged && !refreshSlot.job.refresh && !refreshSlot.job.last &&
        refreshSlot.job.kind == Job::kFull && refreshSlot.job.serial == 5);   // the swap's job takes the waiting refresh over
  // the completion rule
  Busy busy;
  LayerChange change;
  change.released[0] = A;
  Slot s2;
  Job next;
  next.kind = Job::kFull;
  next.base = B;
  next.serial = 7;
  Admission ad = admitSwap(s2, busy, next, change, kDeferWhenRead);
  CHECK(ad.hadJob && ad.offer == Offer::Taken && ad.waitSerial == 0);   // the copy thread idle: at once
  Job taken;
  CHECK(takeJob(s2, busy, &taken) && taken.serial == 7 && busy.serial == 7 && busy.base == B && !s2.busy);
  CHECK(!takeJob(s2, busy, &taken));
  LayerChange change2;
  change2.released[0] = B;   // the next swap takes B off the screen while the copy thread reads it
  Job third;
  third.kind = Job::kFull;
  third.base = A;
  third.serial = 8;
  ad = admitSwap(s2, busy, third, change2, kDeferWhenRead);
  CHECK(ad.waitSerial == 7);
  CHECK(admitSwap(s2, busy, third, change2, kDeferNever).waitSerial == 0);
  CHECK(admitSwap(s2, busy, third, change2, kDeferAlways).waitSerial == 8);
  LayerChange unrelated;
  unrelated.released[2] = K;
  CHECK(admitSwap(s2, busy, third, unrelated, kDeferWhenRead).waitSerial == 0);
  busy.overlay = K;   // the cursor surface it reads counts too
  CHECK(admitSwap(s2, busy, third, unrelated, kDeferWhenRead).waitSerial == 7);
  busy.overlay = nullptr;
  Job none;   // a swap with no job (layer 2 only) still waits when it releases what is read
  ad = admitSwap(s2, busy, none, change2, kDeferAlways);
  CHECK(!ad.hadJob && ad.waitSerial == 7);
  // a refresh in the way stops at its next row; a swap's job in the way is waited for
  Busy refreshing;
  refreshing.serial = 6;
  refreshing.base = B;
  refreshing.refresh = true;
  ad = admitSwap(s2, refreshing, third, change2, kDeferWhenRead);
  CHECK(ad.waitSerial == 6 && ad.abortBusy);
  ad = admitSwap(s2, refreshing, third, unrelated, kDeferWhenRead);
  CHECK(ad.waitSerial == 0 && !ad.abortBusy);   // nothing it reads is released: it finishes, the swap completes at once
  ad = admitSwap(s2, refreshing, third, unrelated, kDeferAlways);
  CHECK(ad.waitSerial == 8 && ad.abortBusy);    // the swap waits for its own job: the refresh before it stops
  CHECK(!admitSwap(s2, busy, third, change2, kDeferWhenRead).abortBusy);   // a frame's copy is never cut short
  Slot s3;
  Job r3;
  r3.kind = Job::kFull;
  r3.refresh = true;
  r3.serial = 11;
  offer(s3, r3, &displaced);
  Busy b3;
  CHECK(takeJob(s3, b3, &taken) && b3.refresh);
  uint64_t done = 0;
  CHECK(!finishJob(busy, &done, 0) && done == 7 && !busy.serial);
  Busy b2;
  b2.serial = 9;
  CHECK(finishJob(b2, &done, 9) && done == 9);
  b2.serial = 8;
  CHECK(!finishJob(b2, &done, 9) && done == 8);   // an earlier job: the swap waits on
}

// The cursor over the frame on the panel while the GPU draws the job's (takeCursor), and which swaps complete then (InFlight).
static void testCursorOvertakes()
{
  const int f1 = 0, f2 = 0, k1 = 0, k2 = 0;
  Pipeline pipe;
  LayerChange change;
  const auto frame = [&](const void *base) {
    SwapLayers s;
    s.mask = 1;
    s.surface[0] = base;
    return pipe.swapJob(s, true, &change);
  };
  const auto cursor = [&](const void *image, int32_t x) {
    SwapLayers s;
    s.mask = 2;
    s.surface[1] = image;
    s.cursor.destination.x = x;
    return pipe.swapJob(s, true, &change);
  };
  const auto both = [&](const void *base, const void *image) {
    SwapLayers s;
    s.mask = 3;
    s.surface[0] = base;
    s.surface[1] = image;
    return pipe.swapJob(s, true, &change);
  };
  // the surfaces a job holds references to, as counts that must not change in sum
  std::map<const void *, int> refs;
  const auto hold = [&](const Job &j, int n) {
    if (j.base) refs[j.base] += n;
    if (j.overlay) refs[j.overlay] += n;
  };
  const auto balanced = [&] {
    for (const auto &r : refs)
      if (r.second) return false;
    return true;
  };
  CHECK(!frame(&f1).ordered && cursor(&k1, 1).ordered);            // shown
  CHECK(!cursor(&k1, 2).ordered && !cursor(&k2, 2).ordered);       // moved, another image
  CHECK(both(&f1, &k1).ordered && !frame(&f1).ordered);            // with a frame
  CHECK(cursor(nullptr, 0).ordered && cursor(&k1, 3).ordered);     // hidden, shown again

  Slot slot;
  Busy busy;
  Job displaced, job;
  offer(slot, frame(&f1), &displaced);
  takeJob(slot, busy, &job);
  CHECK(!takeCursor(slot, busy, job).show);                        // no cursor changed
  // a cursor swap alone: the job does it, and hands over what the slot held
  const Job move = cursor(&k2, 4);
  offer(slot, move, &displaced);
  hold(job, 1);
  hold(slot.job, 1);
  CursorTaken t = takeCursor(slot, busy, job);
  CHECK(t.show && !t.shared && !slot.busy && job.overlay == &k2 && job.cursor.destination.x == 4 && job.kind == Job::kFull);
  CHECK(job.content != move.content && job.newestContent() == move.content);   // the frame is still to be counted
  CHECK(job.serial == move.serial && busy.serial == move.serial && busy.cursor == move.serial && busy.overlay == &k2);
  hold(job, -1);
  hold(t.dropped, -1);
  CHECK(balanced());
  CHECK(takeCursor(slot, busy, job).show);                         // refused: still to show
  job.overlayChanged = false;
  CHECK(!takeCursor(slot, busy, job).show);                        // shown: not again
  // merged into a newer frame that waits: that one stays, its cursor shown once
  const uint64_t serial = job.serial;
  offer(slot, frame(&f2), &displaced);
  const Job later = cursor(&k1, 5);
  offer(slot, later, &displaced);
  hold(job, 1);
  hold(slot.job, 1);
  t = takeCursor(slot, busy, job);
  CHECK(slot.job.content == later.content && job.newestContent() == move.content);   // the slot's frame, too
  CHECK(t.show && t.shared && slot.busy && slot.job.base == &f2 && slot.job.overlay == &k1 && !slot.job.overlayChanged);
  CHECK(job.base == &f1 && job.overlay == &k1 && job.serial == serial && busy.serial == serial && busy.cursor == later.serial);
  refs[job.overlay]++;   // the reference 'shared' asks for
  hold(job, -1);
  hold(slot.job, -1);
  hold(t.dropped, -1);
  CHECK(balanced());
  job.overlayChanged = false;
  CHECK(!takeCursor(slot, busy, job).show);
  // hidden and drawn into the waiting frame, also when a move follows: nothing of it goes ahead
  offer(slot, both(&f1, nullptr), &displaced);
  CHECK(!takeCursor(slot, busy, job).show && job.overlay == &k1);
  offer(slot, cursor(&k2, 6), &displaced);
  offer(slot, cursor(&k2, 7), &displaced);
  CHECK(!takeCursor(slot, busy, job).show && job.overlay == &k1 && slot.busy);
  // nor past a job that is itself such a change
  takeJob(slot, busy, &job);
  offer(slot, cursor(&k2, 8), &displaced);
  CHECK(job.ordered && !takeCursor(slot, busy, job).show && slot.busy);
  // a cursor swap the job took along with its frame
  Slot s2;
  offer(s2, frame(&f1), &displaced);
  offer(s2, cursor(&k1, 9), &displaced);
  takeJob(s2, busy, &job);
  CHECK(takeCursor(s2, busy, job).show && busy.cursor == job.serial);

  int swaps[6];
  InFlight<int, 4> list;
  InFlight<int, 4>::Entry e;
  list.push({&swaps[0], 0, 1, 0});
  list.push({&swaps[1], 1, 2, 0});
  CHECK(list.popDone(2, 0, &e) && e.serial == 1 && list.popDone(2, 0, &e) && e.serial == 2 && list.empty());   // now the ring wraps
  list.push({&swaps[2], 2, 3, 0});
  list.push({&swaps[3], 3, 4, 0, true});
  list.push({&swaps[4], 4, 5, 0});
  list.push({&swaps[5], 5, 6, 0, true});
  CHECK(!list.popDone(2, 3, &e) && list.full());
  list.readers = 1;
  CHECK(!list.popDone(2, 6, &e));
  list.readers = 0;
  CHECK(list.popDone(2, 6, &e) && e.serial == 4 && e.swap == &swaps[3]);
  CHECK(list.popDone(2, 6, &e) && e.serial == 6 && list.count == 2 && list.lastSerial() == 5);
  CHECK(!list.popDone(2, 6, &e));   // the frames wait for theirs
  CHECK(list.popDone(5, 6, &e) && e.serial == 3 && list.popDone(5, 6, &e) && e.serial == 5 && list.empty());
}

// --------------------------------------------------------------------------------------------------------------------- panel
static void testPanel()
{
  int a, k;
  const void *A = &a, *K = &k;
  const Rect whole = panelRect(3392, 2400), cursorA{100, 100, 64, 64}, cursorB{110, 104, 64, 64};
  PanelState p;
  Job j;
  j.kind = Job::kCursor;   // a cursor before any frame: only its rectangle, never the whole panel over the boot console
  j.overlay = K;
  Plan plan = planJob(p, j, cursorA, whole);
  CHECK(plan.count == 1 && !plan.full && (plan.rect[0] == cursorA));
  commitJob(p, plan, false, cursorA);
  CHECK(!p.current && (p.cursor == cursorA));
  j.kind = Job::kFull;   // the first frame
  j.base = A;
  plan = planJob(p, j, cursorA, whole);
  CHECK(plan.count == 1 && plan.full && (plan.rect[0] == whole) && !plan.tryFlip && !plan.bootBack);
  commitJob(p, plan, false, cursorA);
  CHECK(p.current && (p.cursor == cursorA));
  j.kind = Job::kCursor;   // a move: the old and new rectangles only
  plan = planJob(p, j, cursorB, whole);
  CHECK(plan.count == 1 && !plan.full && (plan.rect[0] == unite(cursorA, cursorB)));
  commitJob(p, plan, false, cursorB);
  CHECK((p.cursor == cursorB));
  plan = planJob(p, j, Rect{}, whole);   // hidden: its old rectangle redrawn without it
  CHECK(plan.count == 1 && (plan.rect[0] == cursorB));
  commitJob(p, plan, false, Rect{});
  CHECK(p.cursor.empty());
  plan = planJob(p, j, Rect{}, whole);   // hidden -> hidden
  CHECK(plan.count == 0);
  Job none;
  CHECK(planJob(p, none, cursorA, whole).count == 0);
  // flip mode
  PanelState f;
  Job fj;
  fj.kind = Job::kFull;
  fj.base = A;
  fj.flip = true;
  plan = planJob(f, fj, Rect{}, whole);   // no cursor: offered to the DPU
  CHECK(plan.tryFlip && !plan.cursorForced && plan.bootBack && plan.full);
  commitJob(f, plan, true, Rect{});
  CHECK(f.flipped && !f.current && f.cursor.empty());
  Job refresh = fj;
  refresh.refresh = true;
  refresh.flip = false;
  CHECK(planJob(f, refresh, Rect{}, whole).count == 0);   // the DPU reads the flipped surface itself
  Job cj;
  cj.kind = Job::kCursor;
  cj.base = A;
  cj.overlay = K;
  cj.flip = true;
  plan = planJob(f, cj, cursorA, whole);   // the cursor appears over a flipped frame: the whole composition, the boot framebuffer back
  CHECK(!plan.tryFlip && plan.full && plan.bootBack && plan.cursorForced);
  commitJob(f, plan, false, cursorA);
  CHECK(!f.flipped && f.current && (f.cursor == cursorA));
  fj.overlay = K;
  plan = planJob(f, fj, cursorA, whole);   // a new frame with the cursor on: copied, not flipped
  CHECK(!plan.tryFlip && plan.cursorForced && plan.full);
  commitJob(f, plan, false, cursorA);
  plan = planJob(f, cj, cursorB, whole);   // the cursor moves over the copied frame: its rectangles only
  CHECK(!plan.full && plan.count == 1 && !plan.bootBack);
  commitJob(f, plan, false, cursorB);
  plan = planJob(f, cj, Rect{}, whole);   // it hides: erased in the boot framebuffer
  CHECK(plan.count == 1 && (plan.rect[0] == cursorB));
  commitJob(f, plan, false, Rect{});
  fj.overlay = nullptr;
  plan = planJob(f, fj, Rect{}, whole);   // the next frame flips again
  CHECK(plan.tryFlip);
  commitJob(f, plan, false, Rect{});   // refused (e.g. 'RGhA'): composed, the boot framebuffer back
  CHECK(!f.flipped && f.current);
  plan = planJob(f, fj, Rect{}, whole);
  commitJob(f, plan, true, Rect{});
  Job hidden = cj;
  hidden.overlay = nullptr;
  CHECK(planJob(f, hidden, Rect{}, whole).count == 0);   // still no cursor over the flipped frame

  // flip mode with hardware cursor (hwCursor = true): desktop + cursor flip atomically, cursor-only updates keep base
  PanelState hc;
  fj.overlay = K;
  plan = planJob(hc, fj, cursorA, whole, false, true);
  CHECK(plan.tryFlip && !plan.cursorOnlyFlip && !plan.cursorForced && plan.bootBack && plan.full);
  commitJob(hc, plan, true, cursorA);
  CHECK(hc.flipped && !hc.current && (hc.cursor == cursorA));
  // Cursor moves over flipped desktop: cursor-only DPU flip.
  plan = planJob(hc, cj, cursorB, whole, false, true);
  CHECK(plan.tryFlip && plan.cursorOnlyFlip && !plan.cursorForced && plan.bootBack && plan.full);
  commitJob(hc, plan, true, cursorB);
  CHECK(hc.flipped && (hc.cursor == cursorB));
  // Cursor hides over flipped desktop: cursor-only DPU hide, then second hide is a no-op.
  plan = planJob(hc, hidden, Rect{}, whole, false, true);
  CHECK(plan.tryFlip && plan.cursorOnlyFlip && !plan.cursorForced);
  commitJob(hc, plan, true, Rect{});
  CHECK(hc.flipped && hc.cursor.empty());
  plan = planJob(hc, hidden, Rect{}, whole, false, true);
  CHECK(!plan.tryFlip && plan.count == 0);
  // If DPU refuses cursor-only flip, fallback composes into boot framebuffer and clears flipped.
  plan = planJob(hc, cj, cursorA, whole, false, true);
  CHECK(plan.tryFlip && plan.cursorOnlyFlip && plan.full && plan.bootBack);
  commitJob(hc, plan, false, cursorA);
  CHECK(!hc.flipped && hc.current && (hc.cursor == cursorA));
}

// --------------------------------------------------------------------------------------------------------------------- refresh
static void testRefresh()
{
  unsigned left = kRefreshTicks;
  std::vector<unsigned> due;
  bool last = false, sawLast = false;
  for (unsigned tick = 1; tick <= 40; tick++)
    if (refreshTick(left, &last)) {
      due.push_back(tick);
      if (last) sawLast = tick == 30;
    }
  CHECK((due == std::vector<unsigned>{1, 2, 4, 8, 16, 30}) && sawLast && left == 0);
  // The VBL tick while the display is off: it stops only dark, with nothing queued, waiting, refreshed or retried, and only with the
  // argument; every other combination keeps it.
  for (int stop = 0; stop < 2; stop++)
    for (int dark = 0; dark < 2; dark++)
      for (unsigned refresh : {0u, 1u, kRefreshTicks})
        for (int unfinished = 0; unfinished < 2; unfinished++)
          for (int waiting = 0; waiting < 2; waiting++)
            for (int queued = 0; queued < 2; queued++)
              CHECK(vblStops(stop, dark, refresh, unfinished, waiting, queued) ==
                    (stop && dark && !refresh && !unfinished && !waiting && !queued));
  // The queue at a tick: a swap behind one that waits for its copy is back-pressure, not a stall; only one with none current is.
  CHECK(queueTick(false, false) == QueueTick::Idle && queueTick(false, true) == QueueTick::Idle);
  CHECK(queueTick(true, true) == QueueTick::Behind && queueTick(true, false) == QueueTick::Stalled);
  CHECK(!refreshNeeded(kRefreshOff, false, true));
  CHECK(refreshNeeded(kRefreshUncovered, false, false) && !refreshNeeded(kRefreshUncovered, true, false) && refreshNeeded(kRefreshUncovered, true, true));
  CHECK(refreshNeeded(kRefreshAlways, true, false));
  // never a frame the GPU has not finished
  Job frame;
  frame.kind = Job::kFull;
  CHECK(verdict(frame, true, kRefreshUncovered, true) == Verdict::Draw);
  CHECK(verdict(frame, false, kRefreshUncovered, false) == Verdict::Unfinished);
  Job again;
  again.kind = Job::kFull;
  again.refresh = true;
  CHECK(verdict(again, true, kRefreshUncovered, true) == Verdict::NotNeeded);
  CHECK(verdict(again, true, kRefreshUncovered, false) == Verdict::Draw);
  CHECK(verdict(again, false, kRefreshUncovered, false) == Verdict::Unfinished);   // the frame on screen still drawn
  again.last = true;
  CHECK(verdict(again, true, kRefreshUncovered, true) == Verdict::Draw);
  int a, k;
  Pipeline pipe;
  SwapLayers w;
  w.mask = 1;
  w.surface[0] = &a;
  LayerChange ch;
  Job job = pipe.swapJob(w, false, &ch);
  CHECK(job.kind == Job::kFull && job.serial == 1 && job.base == &a && pipe.refreshLeft == kRefreshTicks);
  pipe.pending = true;
  Job r;
  CHECK(!pipe.refreshJob(&r) && pipe.refreshLeft == kRefreshTicks && !pipe.forcedRefreshJob(&r));   // nothing while a swap waits
  pipe.swapDone(false);
  CHECK(pipe.refreshJob(&r) && r.refresh && !r.last && r.kind == Job::kFull && r.serial == 2 && !r.flip);
  w = {};
  w.mask = 2;
  w.surface[1] = &k;
  w.cursor.destination.x = 5;
  job = pipe.swapJob(w, false, &ch);
  CHECK(job.kind == Job::kCursor && job.overlay == &k && job.base == &a && job.cursor.destination.x == 5 && pipe.refreshLeft == kRefreshTicks - 1);
  w = {};
  w.mask = 4;   // layer 2 only: no job
  job = pipe.swapJob(w, false, &ch);
  CHECK(job.kind == Job::kNone && job.serial == 0 && ch.other);
  pipe.swapDone(true);   // a flipped frame: no refresh copies
  CHECK(pipe.refreshLeft == 0 && !pipe.refreshJob(&r) && pipe.forcedRefreshJob(&r) && r.last);
  CHECK(!pipe.retryJob(false, &r) && pipe.retryJob(true, &r) && r.refresh && r.last && r.base == &a);
  w = {};
  w.mask = 1;   // layer 0 off: a full job (black), the countdown ends
  pipe.refreshLeft = 7;
  job = pipe.swapJob(w, false, &ch);
  CHECK(job.kind == Job::kFull && !job.base && pipe.refreshLeft == 0 && !pipe.refreshJob(&r) && !pipe.forcedRefreshJob(&r));
}

// --------------------------------------------------------------------------------------------------------------------- damage
static void testDamage()
{
  // the swap's dirty region: only with its bit, words that are panel pixels, clipped to the panel
  const uint32_t ok[4] = {100, 200, 300, 40}, past[4] = {3292, 2364, 300, 100}, empty[4] = {5, 5, 0, 9}, floaty[4] = {0x44480000, 0, 16, 16};
  CHECK(!dirtyRegion(false, ok, 3392, 2400).known);
  CHECK(!dirtyRegion(true, nullptr, 3392, 2400).known);
  DirtyRegion d = dirtyRegion(true, ok, 3392, 2400);
  CHECK(d.known && (d.rect == Rect{100, 200, 300, 40}));
  d = dirtyRegion(true, past, 3392, 2400);
  CHECK(d.known && (d.rect == Rect{3292, 2364, 100, 36}));
  d = dirtyRegion(true, empty, 3392, 2400);
  CHECK(d.known && d.rect.empty());                           // known: nothing of layer 0 changed
  CHECK(!dirtyRegion(true, floaty, 3392, 2400).known);         // a float or a flag word is no region
  const uint32_t big[4] = {0, 0, 65536, 65536}, bigger[4] = {0, 0, 65537, 10};
  CHECK(dirtyRegion(true, big, 3392, 2400).known && (dirtyRegion(true, big, 3392, 2400).rect == panelRect(3392, 2400)));
  CHECK(!dirtyRegion(true, bigger, 3392, 2400).known);
  // the audit points: never inside an excluded rectangle, on the panel, other points each time, none when all is excluded
  uint32_t state = 1;
  const Rect ex[3] = {{0, 0, 1696, 2400}, {2000, 100, 128, 128}, {}};
  bool outside = true, onPanel = true;
  unsigned total = 0;
  AuditPoints first = auditPoints(state, 3392, 2400, ex, 3);
  for (int round = 0; round < 200; round++) {
    const AuditPoints p = round ? auditPoints(state, 3392, 2400, ex, 3) : first;
    total += p.count;
    for (unsigned i = 0; i < p.count; i++) {
      if (inside(ex[0], p.x[i], p.y[i]) || inside(ex[1], p.x[i], p.y[i])) outside = false;
      if (p.x[i] < 0 || p.x[i] >= 3392 || p.y[i] < 0 || p.y[i] >= 2400) onPanel = false;
    }
  }
  CHECK(outside && onPanel && first.count == kAuditPoints && total > 199 * kAuditPoints);
  const AuditPoints second = auditPoints(state, 3392, 2400, ex, 3);
  CHECK(second.x[0] != first.x[0] || second.y[0] != first.y[0]);
  const Rect all = panelRect(64, 40);
  CHECK(auditPoints(state, 64, 40, &all, 1).count == 0 && auditPoints(state, 0, 40, nullptr, 0).count == 0);
  CHECK(auditPoints(state, 64, 40, nullptr, 0, 8).count == 8 && auditPoints(state, 64, 40, nullptr, 0, 99).count == kAuditPoints);
  // the jobs: a frame with a region names it (damage on), without one or with damage off the whole panel; layer 0 off, whole;
  // a cursor job nothing of layer 0; a countdown refresh no area; a forced one the whole panel
  int a, b, k;
  Pipeline pipe;
  pipe.damage = true;
  SwapLayers w;
  w.mask = 1;
  w.surface[0] = &a;
  w.dirty = dirtyRegion(true, ok, 3392, 2400);
  LayerChange ch;
  Job j = pipe.swapJob(w, false, &ch);
  CHECK(j.kind == Job::kFull && !j.frameAll && (j.frameDamage == Rect{100, 200, 300, 40}));
  w.surface[0] = &b;
  w.dirty = DirtyRegion();
  j = pipe.swapJob(w, false, &ch);
  CHECK(j.kind == Job::kFull && j.frameAll && j.frameDamage.empty());
  pipe.damage = false;
  w.surface[0] = &a;
  w.dirty = dirtyRegion(true, ok, 3392, 2400);
  CHECK(pipe.swapJob(w, false, &ch).frameAll);
  pipe.damage = true;
  SwapLayers c;
  c.mask = 2;
  c.surface[1] = &k;
  j = pipe.swapJob(c, false, &ch);
  CHECK(j.kind == Job::kCursor && !j.frameAll && j.frameDamage.empty());
  SwapLayers off;
  off.mask = 1;
  off.dirty = dirtyRegion(true, ok, 3392, 2400);
  CHECK(pipe.swapJob(off, false, &ch).frameAll);   // layer 0 off: black everywhere
  w.surface[0] = &b;
  CHECK(pipe.swapJob(w, false, &ch).frameAll);      // the first frame after it: the panel is black, not the frame before
  CHECK(!pipe.swapJob(w, false, &ch).frameAll);     // the next one is from its region again
  Job r;
  CHECK(pipe.refreshJob(&r) && r.refresh && !r.frameAll && r.frameDamage.empty());
  CHECK(pipe.forcedRefreshJob(&r) && r.frameAll);
  // merges: the union of what both had to compose; a whole one makes the whole
  Job f1, f2;
  f1.kind = f2.kind = Job::kFull;
  f1.frameAll = f2.frameAll = false;
  f1.frameDamage = {10, 10, 20, 20};
  f2.frameDamage = {100, 50, 5, 5};
  Job m = mergeJobs(f1, f2);
  CHECK(!m.frameAll && (m.frameDamage == Rect{10, 10, 95, 45}));
  Job cur;
  cur.kind = Job::kCursor;
  cur.frameAll = false;
  m = mergeJobs(f1, cur);
  CHECK(m.kind == Job::kFull && !m.frameAll && (m.frameDamage == f1.frameDamage));
  m = mergeJobs(cur, f2);
  CHECK(!m.frameAll && (m.frameDamage == f2.frameDamage));
  Job whole;
  whole.kind = Job::kFull;
  CHECK(mergeJobs(f1, whole).frameAll && mergeJobs(whole, f2).frameAll && mergeJobs(whole, f2).frameDamage.empty());
  // the plan
  const Rect panel = panelRect(3392, 2400), cursorA{500, 500, 128, 128}, cursorB{520, 510, 128, 128};
  PanelState p;
  Job frame;
  frame.kind = Job::kFull;
  frame.base = &a;
  frame.frameAll = false;
  frame.frameDamage = {100, 200, 300, 40};
  Plan plan = planJob(p, frame, Rect{}, panel, true);
  CHECK(plan.full && !plan.damage);                          // the first frame: the boot framebuffer does not hold it yet
  commitJob(p, plan, false, cursorA);
  CHECK(p.current && p.sinceFull.empty());
  plan = planJob(p, frame, cursorA, panel, false);
  CHECK(plan.full && !plan.damage);                          // no damage verdict: whole, as before
  plan = planJob(p, frame, cursorA, panel, true);
  CHECK(plan.damage && !plan.full && plan.count == 1 && (plan.rect[0] == frame.frameDamage) && (plan.frameRect == frame.frameDamage));
  CHECK(planArea(plan) == 300 * 40);
  commitJob(p, plan, false, cursorA);
  CHECK(p.current && (p.sinceFull == frame.frameDamage) && (p.cursor == cursorA));
  plan = planJob(p, frame, cursorB, panel, true);           // the frame and a cursor move: the damage, the cursor's box
  CHECK(plan.damage && plan.count == 2 && (plan.rect[0] == frame.frameDamage) && (plan.rect[1] == unite(cursorA, cursorB)));
  commitJob(p, plan, false, cursorB);
  Job near = frame;
  near.frameDamage = {600, 560, 100, 100};                   // overlapping the cursor, whose image changed: one rectangle
  near.overlayChanged = true;
  plan = planJob(p, near, cursorB, panel, true);
  CHECK(plan.count == 1 && (plan.rect[0] == unite(near.frameDamage, cursorB)) && (plan.frameRect == near.frameDamage));
  commitJob(p, plan, false, cursorB);
  CHECK((p.sinceFull == unite(frame.frameDamage, near.frameDamage)));
  Job nearSame = near;                                       // the same, the cursor unchanged: only the frame (blended where they meet)
  nearSame.overlayChanged = false;
  plan = planJob(p, nearSame, cursorB, panel, true);
  CHECK(plan.count == 1 && (plan.rect[0] == nearSame.frameDamage));
  Job nothing = frame;
  nothing.frameDamage = Rect();
  plan = planJob(p, nothing, cursorB, panel, true);
  CHECK(plan.damage && plan.count == 0);                     // nothing changed: nothing drawn
  plan = planJob(p, nothing, Rect{}, panel, true);
  CHECK(plan.damage && plan.count == 1 && (plan.rect[0] == cursorB));   // the cursor hides: only its rectangle
  Job past2 = frame;
  past2.frameDamage = {3292, 2364, 500, 500};
  plan = planJob(p, past2, cursorB, panel, true);
  CHECK((plan.frameRect == Rect{3292, 2364, 100, 36}));      // clipped
  Job refresh;
  refresh.kind = Job::kFull;
  refresh.refresh = true;
  refresh.frameAll = false;
  refresh.base = &a;
  plan = planJob(p, refresh, cursorB, panel, true);         // a refresh of a covered frame: what was drawn since the last whole one
  CHECK(plan.damage && (plan.frameRect == p.sinceFull) && plan.count == 1);
  plan = planJob(p, refresh, cursorB, panel, false);
  CHECK(plan.full);                                          // not covered: the whole panel, as before
  Job everything = frame;
  everything.frameAll = true;
  CHECK(planJob(p, everything, cursorB, panel, true).full);
  plan = planJob(p, everything, cursorB, panel, true);
  commitJob(p, plan, false, cursorB);
  CHECK(p.sinceFull.empty());
  // flip mode: a frame without a cursor is offered to the DPU; flipped, the next frame with a cursor is whole (the boot framebuffer
  // is stale); back on it, frames are damage copies again
  Job fl = frame;
  fl.flip = true;
  plan = planJob(p, fl, Rect{}, panel, true);
  CHECK(plan.tryFlip && plan.damage && !plan.bootBack);
  commitJob(p, plan, true, Rect{});
  CHECK(p.flipped && !p.current && p.sinceFull.empty());
  plan = planJob(p, fl, cursorA, panel, true);
  CHECK(plan.full && plan.bootBack && plan.cursorForced && !plan.tryFlip);
  commitJob(p, plan, false, cursorA);
  plan = planJob(p, fl, cursorA, panel, true);
  CHECK(plan.damage && plan.cursorForced && !plan.bootBack && !plan.tryFlip);
  plan = planJob(p, fl, Rect{}, panel, true);
  CHECK(plan.tryFlip && plan.damage);
  commitJob(p, plan, false, Rect{});                         // refused: composed from its damage, still the boot framebuffer
  CHECK(!p.flipped && p.current);
  // addRect: overlaps folded, three at most
  Plan q;
  addRect(q, Rect{0, 0, 10, 10});
  addRect(q, Rect{100, 0, 10, 10});
  addRect(q, Rect{5, 5, 100, 2});                            // reaches both: one rectangle
  CHECK(q.count == 1 && (q.rect[0] == Rect{0, 0, 110, 10}));
  addRect(q, Rect{});
  addRect(q, Rect{0, 100, 1, 1});
  addRect(q, Rect{0, 200, 1, 1});
  addRect(q, Rect{0, 300, 1, 1});
  CHECK(q.count == 3);
  // the swap numbers: the first frame, a gap (even one a cursor swap hides), a number that goes back
  SwapSequence seq;
  seq.next(5);
  CHECK(seq.takeGap() && !seq.takeGap());
  seq.next(6);
  CHECK(!seq.takeGap());
  seq.next(8);   // 7 never came (a cursor swap or a frame: unknown)
  seq.next(9);
  CHECK(seq.takeGap() && !seq.takeGap());
  seq.next(9);   // back or repeated
  CHECK(seq.takeGap());
  seq.next(10);
  seq.next(0xffffffffu);
  seq.next(0);   // wraps
  CHECK(seq.takeGap());
  // the damage verdict and the idle tick
  CHECK(damageAllowed(true, true, false) && !damageAllowed(false, true, false) && !damageAllowed(true, false, false) &&
        !damageAllowed(true, true, true));
  for (int stop = 0; stop < 2; stop++)
    for (unsigned left : {0u, 1u, kRefreshTicks})
      for (int unfinished = 0; unfinished < 2; unfinished++)
        for (int waiting = 0; waiting < 2; waiting++)
          for (int queued = 0; queued < 2; queued++)
            CHECK(vblIdleStops(stop, left, unfinished, waiting, queued) == (stop && !left && !unfinished && (waiting || !queued)));
}

// ------------------------------------------------------------------------------------------------------------------ simulation
namespace sim {
static constexpr int64_t kVbl = 16667;   // us
static constexpr uint32_t kGarbage = 0x01ffffffu;   // what a surface holds while the GPU draws it (white, alpha 1: the bands)

struct Surface {
  int id = 0;
  TestSurface pixels;
  bool cursor = false;
  bool writing = false;
  bool claimed = false;   // WindowServer is drawing it for a swap not yet submitted
  int64_t readFrom = -1, readUntil = -1;
  int frame = 0;
  bool pointer = false;   // the pointer is drawn into it
  uint32_t written = 0;   // the fence of its newest write, of those submitted
};
struct Config {
  uint32_t defer = kDeferAlways;
  uint32_t policy = kRefreshUncovered;
  bool flipMode = false;
  int64_t gpuMin = 2000, gpuMax = 15000;   // GPU time of a frame
  int64_t frameMin = 10000, frameMax = 60000;
  unsigned buffers = 3;                    // WindowServer's framebuffers in turn (the least recently used free one is drawn)
  int64_t fenceTimeout = 50000;           // the hang guard of the fence wait
  int64_t fullCopy = 20000, cursorCopy = 500;
  int64_t duration = 3000000;
  unsigned seed = 3;
  bool flipRefusesSome = false;
  // Damage (2026-11-12): what WindowServer's swaps say of their dirty region (0: nothing, the valid bit clear; 1: the part of the scene
  // the frame changed; 2: only the top-left quarter of it, a region that leaves changes out), and the driver's side
  // (native-gop-display-damage, the periodic whole composition).
  int dirty = 0;
  bool damageMode = false;
  int64_t fullPeriod = 400000;
  unsigned dropOneIn = 0;    // the family aborts a queued frame swap that a newer frame swap follows, one in N (0: never)
  bool gapGuard = true;      // the driver makes a frame whole after a swap-number gap (SwapSequence)
  int64_t shotEvery = 0, shotCopy = 12000;   // a screenshot of the flipped surface this often (0: none), and how long it reads
  bool shotHolds = true;                     // no swap completes while one reads (InFlight::readers)
  bool cursor = true;
  bool hwCursor = false;     // flip mode: the DPU shows layer 1 over the frame, and the fence wait has no guard
  // WindowServer now and then draws the pointer into its frames instead of layer 1, and goes back: 1, each time in one swap of both
  // layers; 2, in two swaps
  int handover = 0;
  bool priorityCursor = false;   // the family puts cursor-only swaps at the head of its queue (queue_move_entry_gated)
};
struct Result {
  unsigned torn = 0, garbage = 0, idleChecks = 0, idleMismatches = 0, timeouts = 0, frames = 0, swaps = 0, deferred = 0;
  unsigned copies = 0, cursorJobs = 0, skippedRefresh = 0, flips = 0, flippedWithCursor = 0;
  unsigned unfinished = 0, retries = 0, aborted = 0, earlyCompletions = 0;
  unsigned behind = 0, stalled = 0;   // swap_begin_gated left a swap queued behind a full in-flight list / with room
  unsigned outOfOrder = 0;            // swaps completed after a newer one
  unsigned damageCopies = 0, auditTrips = 0, auditPoints = 0, periodic = 0, familyDrops = 0, gaps = 0;
  unsigned shots = 0, shotsTorn = 0, flippedDuringShot = 0;
  int64_t damageArea = 0, copiedArea = 0;   // pixels composed by damage copies / by every frame's composition
  unsigned overtakes = 0, repeats = 0;   // cursor flips while a frame waits, those that showed no newer swap
  unsigned wrongPointers = 0;            // two pointers on the panel, or none
  unsigned staleCursors = 0;             // flips to a cursor surface WindowServer has back
  int64_t pointerGap = 0;                // the longest time a cursor swap waited to be shown, once the pointer is on the panel
  bool finalMatches = false;
};

class World {
public:
  explicit World(const Config &c) : cfg(c), random(c.seed)
  {
    tables.init();
    for (int i = 0; i < int(cfg.buffers); i++) {
      Surface s;
      s.id = i;
      s.pixels.make(kW, kH, kFormatBGRA, 0);
      fill(s, 0);
      surfaces.push_back(s);
    }
    for (int i = 0; i < 2; i++) {
      Surface s;
      s.id = 10 + i;
      s.cursor = true;
      s.pixels.make(16, 16, kFormatBGRA, 0);
      drawCursor(s, i);
      surfaces.push_back(s);
    }
    panel.assign(kW * kH, 0xff203050);
    pipe.damage = cfg.damageMode;
  }
  Result run()
  {
    at(0, [this] {wsFrame();});
    if (cfg.cursor) at(1000, [this] {wsCursor();});
    if (cfg.shotEvery) at(cfg.shotEvery, [this] {shoot();});
    armVbl();
    while (!events.empty()) {
      const Event e = events.top();
      events.pop();
      now = e.time;
      e.action();
      checkIdle();
      if (now > cfg.duration + 3000000) break;
    }
    result.finalMatches = idle() && panelMatches();
    return result;
  }

private:
  static constexpr uint32_t kW = 48, kH = 32;
  struct Event {
    int64_t time;
    uint64_t order;
    std::function<void()> action;
    bool operator<(const Event &o) const {return time != o.time ? time > o.time : order > o.order;}
  };
  struct FamilySwap {
    SwapLayers layers;
    uint32_t id = 0;   // the family's number (+980): one after the other
  };
  Config cfg;
  std::mt19937 random;
  Tables tables;
  std::vector<Surface> surfaces;
  std::vector<uint32_t> panel;
  std::priority_queue<Event> events;
  uint64_t order = 0;
  int64_t now = 0;
  Result result;
  // the family
  std::deque<FamilySwap> queue;
  uint32_t nextId = 0;
  SwapSequence sequence;
  FamilySwap current;   // the one being programmed
  struct Waiting {
    FamilySwap swap;
    uint64_t job = 0;   // its own job's serial (0: none)
    bool done = false;
  };
  InFlight<Waiting, 16> inFlight;   // programmed, waiting for their jobs (NativeGopDisplay's fInFlight)
  LayerState shown;   // what the family has on screen (completed swaps)
  // NativeGopDisplay
  Pipeline pipe;
  Slot slot;
  Busy busy;
  uint64_t doneSerial = 0;
  PanelState panelState;
  bool frameCovered = false;
  bool copyBusy = false;
  uint64_t vblGeneration = 0;
  unsigned framesThisCall = 0;
  const void *flippedSurface = nullptr, *flippedCursor = nullptr;
  int32_t flippedX = 0, flippedY = 0;
  uint64_t cursorSerial = 0;
  // the GPU
  uint32_t submitted = 0, retired = 0;
  int64_t gpuBusyUntil = 0;
  std::map<uint32_t, int64_t> retireTime;
  // WindowServer: the scene its frames show (each frame changes a part of it and draws all of it into its framebuffer)
  std::vector<uint32_t> scene = std::vector<uint32_t>(kW * kH, 0);
  bool sceneMade = false;
  // damage on the driver's side
  bool damageOff = false;
  uint32_t auditState = 12345;
  int64_t lastFull = 0;
  int frameNumber = 0;
  int cursorX = -20, cursorY = 3, cursorDx = 3, cursorDy = 2, cursorImage = 0;
  bool cursorVisible = true;
  std::vector<int64_t> lastUse = std::vector<int64_t>(8, 0);

  void at(int64_t t, std::function<void()> f) {events.push({t, order++, std::move(f)});}
  Surface &surf(const void *p) {return *static_cast<Surface *>(const_cast<void *>(p));}
  static uint32_t pattern(int id, int frame, uint32_t x, uint32_t y)
  {
    return 0xff000000u | ((uint32_t(frame) * 2654435761u + x * 40503u + y * 2246822519u + uint32_t(id) * 97u) & 0x00fefefe);
  }
  void fill(Surface &s, int frame)
  {
    s.frame = frame;
    for (uint32_t y = 0; y < s.pixels.height; y++)
      for (uint32_t x = 0; x < s.pixels.width; x++) *s.pixels.word(x, y) = pattern(s.id, frame, x, y);
  }
  void drawCursor(Surface &s, int image)
  {
    for (uint32_t y = 0; y < 16; y++)
      for (uint32_t x = 0; x < 16; x++) {
        const bool glyph = x >= 2 && x < 14 && y >= 1 && y < 15;
        const uint32_t a = glyph ? (x + y + image) % 3 == 0 ? 255 : (x * 16 + y * 5) % 200 : 0;
        *s.pixels.word(x, y) = glyph ? (a << 24 | (a / 2) << 16 | (a / 3) << 8 | a / 4) : 0xff00ff00;   // outside the glyph: opaque green
      }
  }
  void markWrite(Surface &s)
  {
    if (now >= s.readFrom && now < s.readUntil) result.torn++;   // the copy thread is reading it
    if (&s == flippedSurface || &s == flippedCursor) result.torn++;   // the DPU scans it
    if (&s == shotSurface) result.shotsTorn++;
  }
  // ---------------------------------------------------------------- a screenshot (NativeGopDisplay's shotSysctl)
  const void *shotSurface = nullptr;
  void shoot()
  {
    if (now > cfg.duration) return;
    if (flippedSurface) {
      if (cfg.shotHolds) inFlight.readers++;
      shotSurface = flippedSurface;
      result.shots++;
      at(now + cfg.shotCopy, [this, flips = result.flips] {
        if (result.flips != flips) result.flippedDuringShot++;
        shotSurface = nullptr;
        if (!cfg.shotHolds) return;
        inFlight.readers--;
        jobDone(panelState.flipped);
      });
    }
    at(now + cfg.shotEvery, [this] {shoot();});
  }
  // ---------------------------------------------------------------- WindowServer
  bool inUse(const Surface *s)
  {
    for (unsigned i = 0; i < kLayers; i++)
      if (shown.surface[i] == s) return true;
    for (unsigned k = 0; k < inFlight.count; k++)
      for (unsigned i = 0; i < kLayers; i++)
        if (inFlight.entry[(inFlight.first + k) % 16].swap->swap.layers.surface[i] == s) return true;
    for (const FamilySwap &q : queue)
      for (unsigned i = 0; i < kLayers; i++)
        if (q.layers.surface[i] == s) return true;
    if (held && heldSwap.layers.surface[0] == s) return true;
    return s->claimed || s->writing;
  }
  void wsFrame()
  {
    if (now > cfg.duration) return;
    Surface *pick = nullptr;
    for (int i = 0; i < int(cfg.buffers); i++)
      if (!inUse(&surfaces[i]) && (!pick || lastUse[i] < lastUse[pick->id])) pick = &surfaces[i];
    if (pick) {
      Surface &s = *pick;
      lastUse[s.id] = now;
      s.claimed = true;
      const int frame = ++frameNumber;
      s.pointer = cfg.handover && frame / 4 % 2;
      const int64_t start = std::max(now, gpuBusyUntil), end = start + cfg.gpuMin + int64_t(random() % (cfg.gpuMax - cfg.gpuMin + 1));
      gpuBusyUntil = end;
      const uint32_t fence = ++submitted;
      retireTime[fence] = end;
      s.written = fence;
      // what this frame changes of the scene: mostly a small part, sometimes all of it, sometimes nothing
      Rect changed;
      const unsigned roll = random() % 10;
      if (!sceneMade || roll == 0) {
        changed = panelRect(kW, kH);
        sceneMade = true;
      } else if (roll != 1) {
        const int32_t w = 1 + int32_t(random() % (cfg.dirty == 2 ? 30 : 16)), h = 1 + int32_t(random() % (cfg.dirty == 2 ? 20 : 10));
        changed = intersect(Rect{int32_t(random() % kW), int32_t(random() % kH), w, h}, panelRect(kW, kH));
      }
      for (int32_t y = changed.y; y < changed.bottom(); y++)
        for (int32_t x = changed.x; x < changed.right(); x++) scene[size_t(y) * kW + x] = pattern(99, frame, uint32_t(x), uint32_t(y));
      std::vector<uint32_t> picture = scene;
      DirtyRegion dirty;
      if (cfg.dirty) {
        Rect said = changed;
        if (cfg.dirty == 2 && !changed.empty()) said = Rect{changed.x, changed.y, (changed.w + 1) / 2, (changed.h + 1) / 2};
        const uint32_t words[4] = {uint32_t(said.x), uint32_t(said.y), uint32_t(said.w), uint32_t(said.h)};
        dirty = dirtyRegion(true, words, kW, kH);
      }
      at(start, [this, &s] {
        markWrite(s);
        s.writing = true;
        for (uint32_t y = 0; y < kH; y++)
          for (uint32_t x = 0; x < kW; x++) *s.pixels.word(x, y) = kGarbage;
      });
      at(end, [this, &s, frame, fence, picture] {
        s.frame = frame;
        for (uint32_t y = 0; y < kH; y++)
          for (uint32_t x = 0; x < kW; x++) *s.pixels.word(x, y) = picture[size_t(y) * kW + x];
        s.writing = false;
        retired = std::max(retired, fence);
        wakeFence();
      });
      // the swap goes when the command buffer is scheduled, before the GPU finished it
      at(now + 200, [this, &s, dirty] {
        s.claimed = false;
        SwapLayers l;
        l.mask = 1;
        l.surface[0] = &s;
        l.dirty = dirty;
        const bool change = cfg.handover && s.pointer != pointerDrawn;
        pointerDrawn = s.pointer;
        SwapLayers c;
        c.mask = 2;
        c.surface[1] = pointerDrawn ? nullptr : &surfaces[cfg.buffers + cursorImage];
        c.cursor.destination.x = cursorX;
        c.cursor.destination.y = cursorY;
        if (change && cfg.handover == 1) {
          l.mask = 3;
          l.surface[1] = c.surface[1];
          l.cursor.destination.x = c.cursor.destination.x;
          l.cursor.destination.y = c.cursor.destination.y;
        }
        if (change && cfg.handover == 2 && pointerDrawn) submit(c);
        submit(l);
        if (change && cfg.handover == 2 && !pointerDrawn) submit(c);
      });
      result.frames++;
    }
    at(now + cfg.frameMin + int64_t(random() % (cfg.frameMax - cfg.frameMin + 1)), [this] {wsFrame();});
  }
  bool pointerDrawn = false;   // the frames submitted last have the pointer in them
  void wsCursor()
  {
    if (now > cfg.duration) return;
    if (pointerDrawn) {
      at(now + 8000, [this] {wsCursor();});
      return;
    }
    SwapLayers l;
    l.mask = 2;
    const unsigned roll = random() % 40;
    if (roll == 0 && !cfg.hwCursor) cursorVisible = !cursorVisible;
    if (roll == 1) {   // another image, drawn by the CPU into the cursor surface not in use
      Surface &next = surfaces[cfg.buffers + (cursorImage ^ 1)];
      if (!inUse(&next)) {
        markWrite(next);
        drawCursor(next, int(random() % 5));
        cursorImage ^= 1;
      }
    }
    cursorX += cursorDx;
    cursorY += cursorDy;
    if (cursorX < -20 || cursorX > int(kW) + 4) cursorDx = -cursorDx;
    if (cursorY < -20 || cursorY > int(kH) + 4) cursorDy = -cursorDy;
    l.surface[1] = cursorVisible ? &surfaces[cfg.buffers + cursorImage] : nullptr;
    l.cursor.destination.x = cursorX;
    l.cursor.destination.y = cursorY;
    submit(l);
    at(now + 8000, [this] {wsCursor();});
  }
  // ---------------------------------------------------------------- the family
  void submit(const SwapLayers &l)
  {
    const FamilySwap swap{l, ++nextId};
    result.swaps++;
    // A frame aborted while a newer one is queued behind it is never shown, and its number never reaches the driver.
    if (cfg.dropOneIn && l.mask == 1) {
      if (held) {
        held = false;
        result.familyDrops++;
      }
      if (now < cfg.duration - 100000 && random() % cfg.dropOneIn == 0) {
        held = true;
        heldSwap = swap;
        return;
      }
    }
    if (cfg.priorityCursor && l.mask == 2)
      queue.push_front(swap);
    else
      queue.push_back(swap);
    swapBegin();
  }
  void complete(const FamilySwap &swap, uint64_t ownJob)
  {
    // the rule of defer=2 (and flip mode): the swap's own job is done before the swap completes
    if ((cfg.defer == kDeferAlways || cfg.flipMode) && ownJob && doneSerial < ownJob && cursorSerial < ownJob) result.earlyCompletions++;
    if (completedAny && int32_t(swap.id - lastCompleted) <= 0) result.outOfOrder++;
    completedAny = true;
    lastCompleted = swap.id;
    for (unsigned i = 0; i < kLayers; i++)
      if (swap.layers.mask >> i & 1) shown.surface[i] = swap.layers.surface[i];
    if (swap.layers.mask & 2 && swap.layers.surface[1]) {
      shown.cursor.destination.x = swap.layers.cursor.destination.x;
      shown.cursor.destination.y = swap.layers.cursor.destination.y;
    }
  }
  bool completedAny = false;
  uint32_t lastCompleted = 0;
  // ---------------------------------------------------------------- NativeGopDisplay (swap_begin_gated, program_hardware_gated)
  void swapBegin()
  {
    framesThisCall = 0;
    while (!inFlight.full() && !queue.empty()) {
      current = queue.front();
      queue.pop_front();
      program();
    }
    // the periodic line's counters, as swap_begin_gated keeps them
    const QueueTick q = queueTick(!queue.empty(), inFlight.full());
    if (q == QueueTick::Behind) result.behind++;
    if (q == QueueTick::Stalled) result.stalled++;
    Job r;
    Job displaced;
    if (!framesThisCall && pipe.refreshJob(&r)) {
      offer(slot, r, &displaced);
      kick();
    }
    if (pipe.retryJob(unfinished, &r)) {   // a swap's job was left undrawn: the whole panel again once the GPU is done
      offer(slot, r, &displaced);
      result.retries++;
      kick();
    }
    armVbl();
  }
  void armVbl()
  {
    const uint64_t generation = ++vblGeneration;
    at(now + kVbl, [this, generation] {
      if (generation == vblGeneration) swapBegin();
    });
  }
  void program()
  {
    sequence.next(current.id);   // program_hardware_gated: a frame after a gap in the numbers is whole
    if ((current.layers.mask & 1) && current.layers.surface[0] && sequence.takeGap() && current.layers.dirty.known && cfg.gapGuard) {
      current.layers.dirty.known = false;
      result.gaps++;
    }
    LayerChange change;
    const Job job = pipe.swapJob(current.layers, cfg.flipMode, &change);
    const uint64_t ownJob = job.kind != Job::kNone ? job.serial : 0;
    if (change.base) framesThisCall++;
    if (change.overlay) unshown.push_back({ownJob, now});
    const Admission a = admitSwap(slot, busy, job, change, cfg.flipMode ? uint32_t(kDeferAlways) : cfg.defer);
    if (a.abortBusy) abortRefresh();
    const uint64_t waitSerial = a.waitSerial > inFlight.lastSerial() ? a.waitSerial : inFlight.lastSerial();
    if (inFlight.mustWait(waitSerial, doneSerial)) {
      waiting.push_back({current, ownJob, false});
      inFlight.push({&waiting.back(), current.id, waitSerial, 0, job.kind == Job::kCursor && !job.ordered});
      pipe.pending = true;
      result.deferred++;
    } else {
      complete(current, ownJob);
    }
    kick();
  }
  std::deque<Waiting> waiting;   // the entries' storage
  bool held = false;             // a frame the family holds until a newer one makes it obsolete
  FamilySwap heldSwap;
  void jobDone(bool flipped)
  {
    decltype(inFlight)::Entry e;
    bool any = false;
    while (inFlight.popDone(doneSerial, cursorSerial, &e)) {
      complete(e.swap->swap, e.swap->job);
      e.swap->done = true;
      any = true;
    }
    while (!waiting.empty() && waiting.front().done) waiting.pop_front();
    if (!any) return;
    if (inFlight.empty()) pipe.swapDone(flipped);
    swapBegin();
  }
  // ---------------------------------------------------------------- the copy thread
  bool waitingFence = false;
  uint64_t fenceGeneration = 0, finishGeneration = 0;
  uint32_t fenceWanted = 0;
  Job job;
  bool unfinished = false;     // a swap's job was left undrawn (its fence had not passed): the ticks retry
  bool refreshRunning = false, refreshAborted = false;   // a refresh being drawn: composed when it ends, as far as it got
  int64_t refreshStart = 0, refreshCost = 0;
  Plan refreshPlan;
  Overlay refreshOverlay;
  Rect refreshOn;
  Surface *refreshReads[2] = {};
  void kick()
  {
    if (copyBusy) return;
    if (!takeJob(slot, busy, &job)) return;
    copyBusy = true;
    const uint32_t needs = std::max(job.base ? surf(job.base).written : 0, job.overlay ? surf(job.overlay).written : 0);
    if (!job.refresh && retired < needs) {   // until retired, at most the hang guard
      waitingFence = true;
      fenceWanted = needs;
      const uint64_t generation = ++fenceGeneration;
      if (cfg.hwCursor) return waitRefresh();
      at(now + cfg.fenceTimeout, [this, generation] {
        if (waitingFence && generation == fenceGeneration) {
          waitingFence = false;
          result.timeouts++;
          draw(false);
        }
      });
      return;
    }
    draw(retired >= needs);
  }
  // NativeGopDisplay's waitGpu and showCursor: once per refresh, 1 ms before it, the newest cursor over the frame on the panel
  void waitRefresh()
  {
    const uint64_t generation = fenceGeneration;
    at((now + 1000) / kVbl * kVbl + kVbl - 1000, [this, generation] {
      if (!waitingFence || generation != fenceGeneration) return;
      const bool shows = panelState.flipped && takeCursor(slot, busy, job).show;
      if (!shows) return waitRefresh();
      waitingFence = false;   // the flip holds the thread until the latch
      at(now + 1000, [this] {
        const bool before = flippedCursor;
        flipCursor(job);
        if (before != bool(flippedCursor)) result.wrongPointers++;
        result.overtakes++;
        if (cursorSerial == busy.cursor) result.repeats++;
        cursorSerial = busy.cursor;
        job.overlayChanged = false;
        jobDone(true);
        fenceWanted = std::max(job.base ? surf(job.base).written : 0, job.overlay ? surf(job.overlay).written : 0);
        waitingFence = true;
        ++fenceGeneration;
        if (retired >= fenceWanted) wakeFence(); else waitRefresh();
      });
    });
  }
  void flipCursor(const Job &j)
  {
    flippedCursor = j.overlay;
    flippedX = j.cursor.destination.x;
    flippedY = j.cursor.destination.y;
    if (flippedCursor && !inUse(&surf(flippedCursor))) result.staleCursors++;
    Surface *cursor = nullptr;
    panelState.cursor = overlayOnPanel(overlayFor(j, &cursor), kW, kH);
    for (; !unshown.empty() && unshown.front().first <= busy.cursor; unshown.pop_front())
      if (pointerSeen) result.pointerGap = std::max(result.pointerGap, now - unshown.front().second);
    pointerSeen |= flippedCursor != nullptr;
  }
  std::deque<std::pair<uint64_t, int64_t>> unshown;   // the cursor swaps not on the panel yet: serial, when programmed
  bool pointerSeen = false;
  void wakeFence()
  {
    if (waitingFence && retired >= fenceWanted) {
      waitingFence = false;
      ++fenceGeneration;
      draw(true);
    }
  }
  Overlay overlayFor(const Job &j, Surface **cursor)
  {
    Overlay o;
    *cursor = j.overlay ? &surf(j.overlay) : nullptr;
    if (*cursor) {
      o.visible = true;
      o.x = j.cursor.destination.x;
      o.y = j.cursor.destination.y;
      const uint32_t words[6] = {2, 1, 12, 14, 3, 2};
      o.glyph = glyphRect(16, 16, words);
    }
    return o;
  }
  // NativeGopDisplay's auditDamage and runJob's answer: points outside the plan and the cursor's rectangles must show the new frame;
  // one that does not turns damage off and the whole panel is composed at once (the plan given back is that one).
  void audit(Plan &plan, Surface &base, const Rect &on, const Job &j, const Overlay &o)
  {
    Rect exclude[5];
    unsigned n = 0;
    for (unsigned i = 0; i < plan.count; i++) exclude[n++] = plan.rect[i];
    exclude[n++] = panelState.cursor;
    exclude[n++] = on;
    const AuditPoints points = auditPoints(auditState, kW, kH, exclude, n, 8);
    result.auditPoints += points.count;
    bool bad = false;
    for (unsigned i = 0; i < points.count; i++)
      if (panel[size_t(points.y[i]) * kW + points.x[i]] != referencePixel(points.x[i], points.y[i], &base.pixels, nullptr, Overlay(), tables))
        bad = true;
    if (!bad) return;
    result.auditTrips++;
    damageOff = true;
    plan = planJob(panelState, j, on, panelRect(kW, kH), false);
    composeRows(plan, j, o, on, INT64_MAX);
  }
  // The plan's rows into the panel, the first rows of them only (a refresh stopped part way).
  void composeRows(const Plan &plan, const Job &j, const Overlay &o, const Rect &on, int64_t rows)
  {
    Surface *base = j.base ? &surf(j.base) : nullptr, *cursor = j.overlay ? &surf(j.overlay) : nullptr;
    const RowSource bs = base ? base->pixels.source() : RowSource(), cs = cursor ? cursor->pixels.source() : RowSource();
    std::vector<uint32_t> line(kW);
    std::vector<uint8_t> scratch(kW * 8);
    for (unsigned i = 0; i < plan.count; i++) {
      const Rect r = plan.rect[i];
      for (int32_t y = r.y; y < r.bottom() && rows > 0; y++, rows--) {
        composeRow(line.data(), scratch.data(), y, r.x, int32_t(r.right()), base ? &bs : nullptr, cursor ? &cs : nullptr, o, on, tables);
        memcpy(&panel[size_t(y) * kW + r.x], &line[r.x], size_t(r.w) * 4);
      }
    }
  }
  void draw(bool retiredNow)
  {
    if (job.kind == Job::kFull && !job.refresh) frameCovered = retiredNow;
    const Verdict v = verdict(job, retiredNow, cfg.policy, frameCovered);
    int64_t cost = 0;
    bool flipped = false;
    if (v == Verdict::NotNeeded) result.skippedRefresh++;
    if (v == Verdict::Unfinished) {   // never a frame the GPU is drawing: the previous composition stays, the ticks retry
      if (!job.refresh) {
        result.unfinished++;
        panelState.current = false;
      }
      unfinished = true;
    }
    if (v == Verdict::Draw) {
      Surface *cursor = nullptr;
      const Overlay o = overlayFor(job, &cursor);
      const Rect on = overlayOnPanel(o, kW, kH);
      const bool fullDue = cfg.fullPeriod && lastFull && now - lastFull >= cfg.fullPeriod;
      const bool damageOk = damageAllowed(cfg.damageMode && !damageOff, job.refresh ? frameCovered : retiredNow, fullDue);
      Plan plan = planJob(panelState, job, on, panelRect(kW, kH), damageOk, cfg.hwCursor);
      if (plan.full && fullDue && !job.refresh && cfg.damageMode && !damageOff && !job.frameAll) result.periodic++;
      if (plan.tryFlip) {
        flipped = !(cfg.flipRefusesSome && random() % 4 == 0);
        if (flipped) {
          if (!plan.cursorOnlyFlip) {
            if (surf(job.base).writing) result.garbage++;
            flippedSurface = job.base;
          }
          if (cfg.hwCursor) {
            flipCursor(job);
            if (cfg.handover && pointerSeen && surf(flippedSurface).pointer == bool(flippedCursor)) result.wrongPointers++;
          }
          result.flips++;
          cost = 300;
        }
      }
      if (!flipped && plan.count) {
        Surface *base = job.base ? &surf(job.base) : nullptr;
        cost = plan.full ? cfg.fullCopy : cfg.cursorCopy;
        if (plan.damage) cost = std::max(cfg.cursorCopy, cfg.fullCopy * planArea(plan) / int64_t(kW * kH));
        unsigned reads = 0;
        for (Surface *s : {base, cursor}) {
          if (!s) continue;
          if (s->writing) result.garbage++;   // read while the GPU draws it
          s->readFrom = now;
          s->readUntil = now + cost;
          refreshReads[reads++] = s;
        }
        if (job.refresh) {
          refreshRunning = true;
          refreshAborted = false;
          refreshStart = now;
          refreshCost = cost;
          refreshPlan = plan;
          refreshOverlay = o;
          refreshOn = on;
          if (reads < 2) refreshReads[reads] = nullptr;
        } else {
          composeRows(plan, job, o, on, INT64_MAX);
          if (plan.damage && base) audit(plan, *base, on, job, o);
          commitJob(panelState, plan, false, on);
          if (plan.full) unfinished = false;
        }
        if (plan.full) lastFull = now;
        if (!job.refresh && (plan.full || plan.damage)) result.copiedArea += planArea(plan);
        if (plan.damage && !job.refresh) {
          result.damageCopies++;
          result.damageArea += planArea(plan);
        }
        if (plan.full) result.copies++; else if (!plan.damage) result.cursorJobs++;
        if (plan.bootBack) flippedSurface = nullptr;
      } else {
        commitJob(panelState, plan, flipped, on);
        if (flipped) unfinished = false;
      }
    }
    finishAt(now + cost, flipped);
  }
  void finishAt(int64_t t, bool flipped)
  {
    const uint64_t generation = ++finishGeneration;
    at(t, [this, generation, flipped] {
      if (generation != finishGeneration) return;
      if (refreshRunning) {
        int64_t total = 0;
        for (unsigned i = 0; i < refreshPlan.count; i++) total += refreshPlan.rect[i].h;
        const int64_t elapsed = now - refreshStart, rows = elapsed >= refreshCost ? total : total * elapsed / refreshCost;
        composeRows(refreshPlan, job, refreshOverlay, refreshOn, rows);
        if (refreshAborted) {
          abortedJob(panelState, refreshPlan, refreshOn);
        } else {
          commitJob(panelState, refreshPlan, false, refreshOn);
          if (refreshPlan.full) unfinished = false;
        }
        refreshRunning = false;
      }
      const bool signal = finishJob(busy, &doneSerial, inFlight.empty() ? 0 : inFlight.front().serial);
      copyBusy = false;
      job = Job();
      if (signal) jobDone(flipped);
      kick();
    });
  }
  // admitSwap's abortBusy: the refresh in the way stops at its next row (here: 20 us from now)
  void abortRefresh()
  {
    if (!refreshRunning || refreshAborted) return;
    refreshAborted = true;
    result.aborted++;
    for (Surface *s : refreshReads)
      if (s && s->readUntil > now + 20) s->readUntil = now + 20;
    finishAt(now + 20, false);
  }
  // ---------------------------------------------------------------- checks
  bool idle() const
  {
    if (copyBusy || slot.busy || !inFlight.empty() || !queue.empty() || pipe.pending || gpuBusyUntil > now || waitingFence || unfinished)
      return false;
    for (const Surface &s : surfaces)
      if (s.writing || s.claimed) return false;
    return true;
  }
  bool panelMatches()
  {
    // what the screen must show: the family's layers (ours equal them when nothing is pending)
    Surface *base = shown.surface[0] ? &surf(shown.surface[0]) : nullptr, *cursor = shown.surface[1] ? &surf(shown.surface[1]) : nullptr;
    Overlay o;
    if (cursor) {
      o.visible = true;
      o.x = shown.cursor.destination.x;
      o.y = shown.cursor.destination.y;
      const uint32_t words[6] = {2, 1, 12, 14, 3, 2};
      o.glyph = glyphRect(16, 16, words);
    }
    if (panelState.flipped) {   // the DPU shows the base itself: only while no cursor is on the panel (one entirely off it is not)
      const bool cursorOn = !overlayOnPanel(o, kW, kH).empty();
      if (cfg.hwCursor)
        return flippedSurface == shown.surface[0] && panelState.cursor == overlayOnPanel(o, kW, kH) &&
               (!cursorOn || (flippedCursor == shown.surface[1] && flippedX == shown.cursor.destination.x && flippedY == shown.cursor.destination.y));
      if (cursorOn) result.flippedWithCursor++;
      return flippedSurface == shown.surface[0] && !cursorOn;
    }
    if (!base && !panelState.current) return true;   // nothing drawn yet
    for (uint32_t y = 0; y < kH; y++)
      for (uint32_t x = 0; x < kW; x++)
        if (panel[y * kW + x] != referencePixel(int32_t(x), int32_t(y), base ? &base->pixels : nullptr, cursor ? &cursor->pixels : nullptr, o, tables))
          return false;
    return true;
  }
  void checkIdle()
  {
    if (!idle() || pipe.refreshLeft) return;
    result.idleChecks++;
    if (!panelMatches()) result.idleMismatches++;
  }
};
}  // namespace sim

static void testSimulation()
{
  using sim::Config;
  using sim::Result;
  using sim::World;
  unsigned aborted = 0;
  for (unsigned seed = 1; seed <= 6; seed++) {
    for (unsigned buffers : {2u, 3u}) {
      for (uint32_t mode = 0; mode < 4; mode++) {
        const uint32_t defer = mode & 1 ? kDeferAlways : kDeferWhenRead;
        Config c;
        c.defer = defer;
        c.policy = mode & 2 ? kRefreshAlways : kRefreshUncovered;   // with every refresh copy, many are in a swap's way
        c.seed = seed;
        c.buffers = buffers;
        const Result r = World(c).run();
        CHECK(r.torn == 0);
        CHECK(r.garbage == 0);
        CHECK(r.timeouts == 0 && r.unfinished == 0);
        CHECK(r.earlyCompletions == 0);
        CHECK(r.idleChecks > 3 && r.idleMismatches == 0);
        CHECK(r.finalMatches);
        CHECK(r.frames > 30 && r.cursorJobs > 5 && r.deferred > 0);
        // Swaps faster than the copies do not queue behind one that waits: they are programmed into the next copy (#263).
        CHECK(r.stalled == 0 && r.behind == 0);
        aborted += r.aborted;
        if (seed == 1)
          std::printf("sim %u buffers, defer=%u refresh=%u: %u frames, %u swaps, %u deferred, %u full copies, %u cursor updates, %u "
                      "refreshes skipped, %u cut short, %u idle checks, %u behind, %u stalled\n", buffers, defer, c.policy, r.frames, r.swaps,
                      r.deferred, r.copies, r.cursorJobs, r.skippedRefresh, r.aborted, r.idleChecks, r.behind, r.stalled);
      }
      // the race of 2026-11-11: completing every swap at once lets WindowServer draw into a surface the copy thread is reading
      Config old;
      old.defer = kDeferNever;
      old.policy = kRefreshAlways;
      old.seed = seed;
      old.buffers = buffers;
      const Result r = World(old).run();
      if (buffers == 2) CHECK(r.torn > 0);   // with two framebuffers the one handed back is drawn next, at once
      CHECK(r.deferred == 0);
      CHECK(r.behind == 0 && r.stalled == 0);   // every swap completes at once: nothing ever waits behind one
      CHECK(r.garbage == 0);    // the fence rule holds in every mode
      CHECK(r.finalMatches);    // the refresh copies hide it once everything stops
      if (seed == 1)
        std::printf("sim %u buffers, defer=0 (before 2026-11-12): %u torn reads in %u frames\n", buffers, r.torn, r.frames);
    }
  }
  CHECK(aborted > 0);   // refresh copies in the way of a swap were cut short
  // #263: frames at the panel's rate with the cursor moving, the family putting every cursor swap first. The cursor swaps go into the
  // next commit with the frames instead of taking a refresh each, so the frames keep their rate and nothing is shown torn.
  for (unsigned seed = 1; seed <= 6; seed++) {
    Config c;
    c.seed = seed;
    c.flipMode = true;
    c.frameMin = c.frameMax = 8333;
    c.gpuMin = 1000;
    c.gpuMax = 6000;
    const Result fifo = World(c).run();
    c.priorityCursor = true;
    const Result r = World(c).run();
    CHECK(r.torn == 0 && r.garbage == 0 && r.earlyCompletions == 0 && r.stalled == 0 && r.behind == 0);
    CHECK(r.finalMatches && r.idleMismatches == 0);
    CHECK(r.frames * 10 >= fifo.frames * 9 && r.outOfOrder == 0);   // one swap per refresh: 10% fewer frames, 149 out of order
    if (seed == 1)
      std::printf("sim cursor first: %u frames (%u with the queue in order), %u swaps, %u completed after a newer one\n", r.frames,
                  fifo.frames, r.swaps, r.outOfOrder);
  }
  // A GPU that takes 265 ms for a frame (#563), with more frames waiting behind it: the pointer keeps moving at the
  // refreshes, each position shown once. A pointer that goes from its layer into the frame or back is on the panel once: that change
  // and the moves after it wait for the frame it came with, behind the one the GPU draws.
  for (unsigned seed = 1; seed <= 6; seed++)
    for (int handover = 0; handover < 3; handover++) {
      Config c;
      c.seed = seed;
      c.flipMode = c.hwCursor = true;
      c.handover = handover;
      c.frameMin = c.frameMax = 8333;
      c.gpuMin = c.gpuMax = 265000;
      const Result r = World(c).run();
      CHECK(r.torn == 0 && r.garbage == 0 && r.earlyCompletions == 0 && r.stalled == 0 && r.staleCursors == 0);
      CHECK(r.finalMatches && r.idleMismatches == 0 && r.wrongPointers == 0 && r.repeats == 0);
      CHECK(r.overtakes > (handover ? 20u : 100u));
      CHECK(r.pointerGap <= (handover ? 2 * c.gpuMax : 0) + 3 * sim::kVbl);
      if (!handover) CHECK(r.outOfOrder > 0);
      if (seed == 1)
        std::printf("sim slow GPU, DPU cursor, handover %d: %u frames, %u cursor flips while one waited, a cursor swap waited at most "
                    "%lld us, %u behind\n", handover, r.frames, r.overtakes, (long long)r.pointerGap, r.behind);
    }
  // Screenshots while every refresh brings a new frame: nobody draws into the surface one reads, and the flips go on.
  for (unsigned seed = 1; seed <= 6; seed++)
    for (unsigned buffers : {2u, 3u}) {
      Config c;
      c.seed = seed;
      c.buffers = buffers;
      c.flipMode = true;
      c.cursor = false;   // on the panel it would put the boot framebuffer back
      c.frameMin = c.frameMax = 8333;
      c.gpuMin = 1000;
      c.gpuMax = 6000;
      const Result none = World(c).run();
      c.shotEvery = 97000;
      const Result r = World(c).run();
      CHECK(r.shots >= 20 && r.shotsTorn == 0 && r.torn == 0 && r.garbage == 0 && r.outOfOrder == 0 && r.earlyCompletions == 0);
      CHECK(r.finalMatches && r.idleMismatches == 0);
      if (buffers == 3) CHECK(r.flippedDuringShot + 1 >= r.shots && r.frames + 2 >= none.frames);   // a third one to go on with
      c.shotHolds = false;
      const Result loose = World(c).run();
      if (buffers == 2) CHECK(loose.shotsTorn > 0);   // the frame handed back is drawn next, at once
      if (seed == 1)
        std::printf("sim screenshots, %u buffers: %u of 12 ms, %u frames (%u without); drawn into %u times when nothing holds the frame\n",
                    buffers, r.shots, r.frames, none.frames, loose.shotsTorn);
    }
  // Damage (2026-11-12): WindowServer's frames change a part of the scene and say so in their dirty region. With damage copies the
  // panel still equals the reference whenever everything is idle and at the end, no copy reads a frame in progress or a surface being
  // drawn, and the frames cost their region, not the panel; a region that leaves changes out trips the audit once (damage off, the
  // whole panel at once) and the run still ends right; swaps without a region, or damage off, compose every frame whole.
  for (unsigned seed = 1; seed <= 6; seed++)
    for (unsigned buffers : {2u, 3u})
      for (int flip = 0; flip < 2; flip++) {
        Config c;
        c.seed = seed;
        c.buffers = buffers;
        c.flipMode = flip;
        c.flipRefusesSome = flip && seed % 2;
        c.dirty = 1;
        c.damageMode = true;
        const Result r = World(c).run();
        CHECK(r.torn == 0 && r.garbage == 0 && r.earlyCompletions == 0 && r.stalled == 0);
        CHECK(r.idleChecks > 3 && r.idleMismatches == 0 && r.finalMatches);
        CHECK(r.auditTrips == 0 && r.auditPoints > 0);
        CHECK(r.damageCopies > (flip ? 0u : 20u) && r.damageArea < int64_t(r.damageCopies) * 48 * 32 / 2);   // the cursor is 16x16 of 48x32
        CHECK(r.flippedWithCursor == 0);
        if (seed == 1 && buffers == 3)
          std::printf("sim damage%s: %u frames, %u from their region (mean %lld of %u pixels), %u whole (%u periodic), %u flips, %u audit "
                      "points\n", flip ? " + flip mode" : "", r.frames, r.damageCopies,
                      (long long)(r.damageArea / (r.damageCopies ? r.damageCopies : 1)), 48u * 32u, r.copies, r.periodic, r.flips, r.auditPoints);
        // the same frames whole (damage off, or no region in the swaps): the area every frame cost
        Config wholeRun = c;
        wholeRun.damageMode = seed % 2;
        wholeRun.dirty = seed % 2 ? 0 : 1;
        const Result w = World(wholeRun).run();
        CHECK(w.damageCopies == 0 && w.idleMismatches == 0 && w.finalMatches && w.torn == 0 && w.garbage == 0);
        if (!flip) CHECK(r.copiedArea * 3 < w.copiedArea);
        if (seed == 1 && buffers == 3 && !flip)
          std::printf("sim damage: %lld pixels composed for the frames, %lld whole (%s)\n", (long long)r.copiedArea,
                      (long long)w.copiedArea, wholeRun.damageMode ? "no region in the swaps" : "damage off");
      }
  for (unsigned seed = 1; seed <= 6; seed++) {   // a region that leaves part of the change out
    Config c;
    c.seed = seed;
    c.dirty = 2;
    c.damageMode = true;
    const Result r = World(c).run();
    CHECK(r.auditTrips == 1);
    CHECK(r.finalMatches && r.torn == 0 && r.garbage == 0);
    if (seed == 1)
      std::printf("sim damage, a region that leaves changes out: the audit tripped after %u damage copies; %u idle mismatches before\n",
                  r.damageCopies, r.idleMismatches);
  }
  // The family drops aborted frames from its queue: the next frame's region does not name the dropped one's change. With
  // the swap numbers' gap rule the frame after a drop is whole and nothing is missed; without it the audit has to catch it.
  for (unsigned seed = 1; seed <= 6; seed++) {
    Config c;
    c.seed = seed;
    c.dirty = 1;
    c.damageMode = true;
    c.dropOneIn = 2;
    c.frameMin = 2000;
    c.frameMax = 12000;
    const Result r = World(c).run();
    CHECK(r.familyDrops > 0 && r.gaps > 0);
    CHECK(r.auditTrips == 0 && r.idleMismatches == 0 && r.finalMatches && r.torn == 0 && r.garbage == 0);
    CHECK(r.damageCopies > 0);
    Config unguarded = c;
    unguarded.gapGuard = false;
    const Result u = World(unguarded).run();
    CHECK(u.familyDrops > 0 && u.finalMatches);   // the audit or the whole compositions mend it, but only after the fact
    if (seed == 1)
      std::printf("sim damage, the family drops frames: %u dropped, %u frames whole after a gap, %u audit trips (without the gap rule: "
                  "%u trips, %u idle mismatches)\n", r.familyDrops, r.gaps, r.auditTrips, u.auditTrips, u.idleMismatches);
  }
  {   // a slow GPU: frames whose fence wait gave up are never composed from their damage (whole, once finished), and it ends right
    Config c;
    c.dirty = 1;
    c.damageMode = true;
    c.gpuMin = 30000;
    c.gpuMax = 90000;
    c.frameMin = 20000;
    c.frameMax = 80000;
    const Result r = World(c).run();
    CHECK(r.timeouts > 0 && r.unfinished > 0 && r.garbage == 0 && r.torn == 0 && r.finalMatches && r.idleMismatches == 0 && r.auditTrips == 0);
  }
  // a slow GPU (frames of 30-90 ms, the fence wait's hang guard at 50 ms): a frame is never read before the GPU finished it (the
  // previous one stays), the swap completes all the same, the ticks retry, and the finished frame ends on the panel
  for (unsigned seed = 1; seed <= 3; seed++) {
    for (uint32_t defer : {uint32_t(kDeferWhenRead), uint32_t(kDeferAlways)}) {
      Config c;
      c.seed = seed;
      c.defer = defer;
      c.gpuMin = 30000;
      c.gpuMax = 90000;
      c.frameMin = 20000;
      c.frameMax = 80000;
      const Result r = World(c).run();
      CHECK(r.timeouts > 0 && r.unfinished > 0 && r.retries > 0);
      CHECK(r.garbage == 0);
      CHECK(r.torn == 0);
      CHECK(r.stalled == 0);   // a slow GPU can fill the in-flight list: then swaps wait in the family's queue, never stall
      CHECK(r.finalMatches);
      CHECK(r.idleMismatches == 0);
      if (seed == 1)
        std::printf("sim slow GPU, defer=%u: %u fence waits hit the guard, %u frames kept back, %u tick retries, %u reads of a frame "
                    "in progress\n", defer, r.timeouts, r.unfinished, r.retries, r.garbage);
    }
  }
  // flip mode: swaps wait for their own job; a cursor on the panel forces the copy; never a flipped surface under a visible cursor
  for (unsigned seed = 1; seed <= 4; seed++) {
    Config c;
    c.flipMode = true;
    c.seed = seed;
    c.flipRefusesSome = seed % 2 == 0;
    const Result r = World(c).run();
    CHECK(r.torn == 0 && r.garbage == 0);
    CHECK(r.flippedWithCursor == 0);
    CHECK(r.earlyCompletions == 0);
    CHECK(r.idleMismatches == 0 && r.finalMatches);
    CHECK(r.flips > 0 && r.copies > 0);
    CHECK(r.stalled == 0 && r.behind == 0 && r.deferred > 0);   // flip mode always waits for the swap's own job, in flight
    if (seed == 1) std::printf("sim flip mode: %u flips, %u copies (cursor on or refused), %u cursor updates\n", r.flips, r.copies, r.cursorJobs);
  }
}

// 2026-11-15 (zcflip1, zcflip-nc1): after the first flips every copied frame was black, with one "IOMemoryDescriptor ... prepared read
// only" report per frame from this driver and "cannot map a 3392x2400 surface": Sm8750Dpu's windows had prepared WindowServer's three
// frames read-only first and kept them; the copy's prepare (the memory's own direction) was refused for as long. The copy now prepares
// by sm8750PrepareSurface: its own direction first, read-only when that is refused.
static void testSharedPrepare()
{
  // the tablet's sequence with the old window (read-only first): the old copy's prepare was refused, the rule reads read-only
  for (int frame = 0; frame < 3; ++frame) {
    PrepareModel md;
    CHECK(md.prepare(true));                                   // the window (old Sm8750Dpu)
    CHECK(!md.prepare(false) && md.refusals == 1);             // the old copy: refused, black
    CHECK(md.prepareShared() == sm8750PrepareReadOnly);         // the copy now: read through a read-only prepare
    md.complete();                                             // the copy's map dropped (evicted from its 8 slots)
    CHECK(md.wired == 1 && md.readOnly);                       // the window still holds it read-only
    CHECK(md.prepareShared() == sm8750PrepareReadOnly && md.refusals == 3);   // mapped again: read (one refused try per map)
    md.complete();
    md.complete();                                             // the window let go
    CHECK(md.wired == 0 && !md.readOnly);
  }
  // the fixed window (shared) and the copy, in either order: never refused, never read-only
  PrepareModel flippedFirst, copiedFirst;
  CHECK(flippedFirst.prepareShared() == sm8750PrepareShared && copiedFirst.prepareShared() == sm8750PrepareShared);
  CHECK(flippedFirst.prepareShared() == sm8750PrepareShared && copiedFirst.prepareShared() == sm8750PrepareShared);
  CHECK(!flippedFirst.readOnly && !copiedFirst.readOnly && flippedFirst.refusals + copiedFirst.refusals == 0);
  // a copy first, then (with the old window) the read-only prepare: allowed and no mark (the copy held it): why copies were right on
  // boots whose first frames were copied (zcflip-off1, zcflip-key1)
  PrepareModel offBoot;
  CHECK(offBoot.prepareShared() == sm8750PrepareShared && offBoot.prepare(true) && !offBoot.readOnly);
  CHECK(offBoot.prepareShared() == sm8750PrepareShared && offBoot.refusals == 0);
  // memory that cannot be prepared at all: none (the copy draws black, counted as a map failure)
  PrepareModel broken;
  broken.broken = true;
  CHECK(broken.prepareShared() == sm8750PrepareNone && broken.wired == 0);
}

static void testRefreshContract()
{
    using namespace goprefresh;
    // the family's constants (27.3 get_timing_attributes_gated: movk 0x0444,0x4444 / 0x0aaa,0xaaaa; 1/60 s as 0xfe502a ns)
    CHECK(periodFixed(60) == 0x04444444ull && periodFixed(24) == 0x0aaaaaaaull && periodNs(60) == 0xfe502aull);
    CHECK(periodFixed(120) == 0x02222222ull && periodNs(120) == 8333333ull);
    // 24 MHz timebase (the tablet's): ns * 24 / 1000
    auto toAbs = [](uint64_t ns) { return ns * 24 / 1000; };
    uint64_t w[kWords];
    for (auto &x : w) x = 0xdeadbeef;
    CHECK(fixedAttributes(120, toAbs, w));
    CHECK(w[kMinFixed] == 0x02222222ull && w[kMaxFixed] == w[kMinFixed] && w[kMinAbs] == 199999 && w[kMaxAbs] == w[kMinAbs] &&
          w[kStepFixed] == 0 && w[kStepAbs] == 0);
    // QuartzCore's heartbeat from displayMinRefreshInterval: value * 2^-32 seconds
    CHECK(std::fabs(double(w[kMinFixed]) / 4294967296.0 - 1.0 / 120) < 1e-9);
    CHECK(fixedAttributes(60, toAbs, w) && w[kMinFixed] == 0x04444444ull);
    for (const unsigned hz : {24u, 25u, 90u, 144u}) {
        CHECK(fixedAttributes(hz, toAbs, w));
        CHECK(std::fabs(double(w[kMinFixed]) / 4294967296.0 - 1.0 / hz) < 1e-9);
        CHECK(w[kMaxFixed] == w[kMinFixed] && w[kMaxAbs] == w[kMinAbs] && !w[kStepFixed] && !w[kStepAbs]);
        CHECK(nextDeadline(0, 1000, w[kMinAbs]) == 1000 + toAbs(periodNs(hz)));
    }
    CHECK(!fixedAttributes(0, toAbs, w));
    // the VBL tick: P = 200000 ticks (120 Hz at 24 MHz)
    const uint64_t P = 200000;
    CHECK(nextDeadline(0, 1000, P) == 1000 + P);                       // none armed
    CHECK(nextDeadline(5000 + P, 5000 + P / 2, P) == 5000 + P);        // a submission mid-period keeps the phase
    CHECK(nextDeadline(5000, 5000, P) == 5000 + P);                    // fired on time
    CHECK(nextDeadline(5000, 5000 + 3000, P) == 5000 + P);             // fired late, same grid
    CHECK(nextDeadline(5000, 5000 + 3 * P + 7, P) == 5000 + 4 * P);    // three missed: skipped, no burst
    CHECK(nextDeadline(5000, 5000 + 9 * P, P) == 5000 + 10 * P);       // more than 8 behind: a fresh grid from now (now + P)
    CHECK(nextDeadline(5000, 5000 + 8 * P, P) == 5000 + 9 * P);        // exactly 8 behind: still the grid
    CHECK(nextDeadline(7, 7, 0) == 7);
    // a 10 s run of ticks with a random work-loop latency 0..3 ms: no drift (the 1200th tick at its grid time), never two in a period
    std::mt19937 rng(120);
    uint64_t due = nextDeadline(0, 0, P), prev = 0;
    for (int i = 0; i < 1200; ++i) {
        const uint64_t fired = due + rng() % 72000;
        const uint64_t next = nextDeadline(due, fired, P);
        CHECK(next - due == P && next > fired);
        prev = due;
        due = next;
    }
    CHECK(prev == P * 1200 && due == P * 1201);
}

static void testModes()
{
    using namespace goprefresh;
    CHECK(timingScore(3, 0) > timingScore(3, 1) && timingScore(3, 1) > timingScore(3, 2) && timingScore(3, 2) > 0);
    const ModeBlock mode = {0, 100, 1001, {}};
    uint8_t bytes[44];
    memcpy(bytes, &mode, sizeof mode);
    for (unsigned i = 0; i < sizeof bytes; ++i)
        CHECK(bytes[i] == (i == 4 ? 100 : i == 8 ? 1001 & 0xff : i == 9 ? 1001 >> 8 : 0));
}

// The Night Shift observer's helpers (GopColorLog.h): two's-complement S31.32 as QuartzCore sends set_matrix's words, 16.16 corrections.
#include "../GopColorLog.h"
static void testColorLog()
{
    using namespace gopcolor;
    CHECK(!nightShiftEnabled(0) && !nightShiftEnabled(2) && !nightShiftEnabled(UINT32_MAX));
    CHECK(nightShiftEnabled(1) && kNightShiftLocation == 9);
    CHECK(s3132ToMilli(0x0000000100000000ull) == 1000);          // 1.0
    CHECK(s3132ToMilli(0xffffffff00000000ull) == -1000);         // -1.0 (two's complement, not sign-magnitude)
    CHECK(s3132ToMilli(0x0000000080000000ull) == 500);           // 0.5
    CHECK(s3132ToMilli(0xffffffffc0000000ull) == -250);          // -0.25
    CHECK(s3132ToMilli(0) == 0);
    CHECK(s3132ToMilli(0x00000000d1eb851full) == 820);           // 0.82, rounded
    CHECK(s3132ToMilli(0x8000000000000000ull) == -2147483648000ll);   // no overflow at the extreme
    CHECK(u1616ToMilli(0x10000) == 1000 && u1616ToMilli(0x8000) == 500 && u1616ToMilli(0) == 0);
    const uint64_t I[9] = {1ull << 32, 0, 0, 0, 1ull << 32, 0, 0, 0, 1ull << 32};
    const uint64_t blank[9] = {};
    const uint64_t warm[9] = {1ull << 32, 0, 0, 0, 0x00000000d1eb851full, 0, 0, 0, 0x0000000099999999ull};
    uint64_t gen[9];
    for (unsigned k = 0; k < 9; ++k) gen[k] = warm[k];
    gen[1] = 0xfffffffff0000000ull;   // a small negative off-diagonal term (a chromatic-adaptation matrix may have them)
    CHECK(shape(blank) == Shape::zero && shape(I) == Shape::identity && shape(warm) == Shape::diagonal && shape(gen) == Shape::general);
    CHECK(matrixHash(9, I) == matrixHash(9, I) && matrixHash(9, I) != matrixHash(8, I) && matrixHash(9, I) != matrixHash(9, warm));
    CHECK(logged(1) && logged(16) && !logged(17) && logged(100) && !logged(101));

    // swap_set_color_matrix planning: ABI-2 (120-byte struct with pre/post offsets) and ABI-1 (72-byte struct),
    // both without a PCC owner (default and Night Shift configurations) and with PCC enabled.
    uint64_t raw[9];
    auto plan = [&](const void *m, bool hasOffsets, bool hasPcc, uint32_t fn = 2u, unsigned int arg = 0u) {
        std::memset(raw, 0xaa, sizeof(raw));
        return planSwapColorMatrix(m, hasOffsets, hasPcc, fn, arg, raw);
    };
    CHECK(plan(nullptr, true, false) == SwapColorMatrixAction::noopIdentity && shape(raw) == Shape::identity);
    CHECK(plan(nullptr, false, false) == SwapColorMatrixAction::noopIdentity && shape(raw) == Shape::identity);
    CHECK(plan(nullptr, true, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::identity);

    uint64_t abi2[15] = {};
    std::memcpy(abi2 + 3, I, sizeof(I));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::noopIdentity && shape(raw) == Shape::identity);
    CHECK(plan(abi2, true, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::identity);

    // Out-of-range function or non-zero arg is rejected on the no-PCC no-op path.
    CHECK(plan(abi2, true, false, kSwapColorFunctions - 1, 0u) == SwapColorMatrixAction::noopIdentity);
    CHECK(plan(abi2, true, false, kSwapColorFunctions, 0u) == SwapColorMatrixAction::unsupported);
    CHECK(plan(abi2, true, false, UINT32_MAX, 0u) == SwapColorMatrixAction::unsupported);
    CHECK(plan(abi2, true, false, 2u, 1u) == SwapColorMatrixAction::unsupported);

    // Non-zero pre-offset or post-offset (both LSB and high-word S31.32 -1.0) is rejected even for identity 3x3.
    for (uint64_t offVal : {1ull, 0xffffffff00000000ull}) {
        for (unsigned idx : {0u, 1u, 2u, 12u, 13u, 14u}) {
            abi2[idx] = offVal;
            CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported);
            CHECK(plan(abi2, true, true) == SwapColorMatrixAction::unsupported);
            abi2[idx] = 0;
        }
    }

    // Non-identity 3x3 matrices (zero, diagonal, general, inverted diagonal, 1-ULP perturbations) are rejected without PCC.
    std::memcpy(abi2 + 3, blank, sizeof(blank));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::zero);
    CHECK(plan(abi2, true, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::zero);
    std::memcpy(abi2 + 3, warm, sizeof(warm));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::diagonal);
    CHECK(plan(abi2, true, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::diagonal);
    std::memcpy(abi2 + 3, gen, sizeof(gen));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::general);
    CHECK(plan(abi2, true, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::general);
    uint64_t nearId[9];
    std::memcpy(nearId, I, sizeof(I));
    nearId[0] = 0xffffffff00000000ull;   // -1.0 in S31.32
    std::memcpy(abi2 + 3, nearId, sizeof(nearId));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::diagonal);
    std::memcpy(nearId, I, sizeof(I));
    nearId[4] = (1ull << 32) + 1ull;     // 1-ULP diagonal perturbation
    std::memcpy(abi2 + 3, nearId, sizeof(nearId));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::diagonal);
    std::memcpy(nearId, I, sizeof(I));
    nearId[1] = 1ull;                    // 1-ULP off-diagonal perturbation
    std::memcpy(abi2 + 3, nearId, sizeof(nearId));
    CHECK(plan(abi2, true, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::general);

    // ABI-1 72-byte payload unpacks directly without offset words.
    CHECK(plan(I, false, false) == SwapColorMatrixAction::noopIdentity && shape(raw) == Shape::identity);
    CHECK(plan(warm, false, false) == SwapColorMatrixAction::unsupported && shape(raw) == Shape::diagonal);
    CHECK(plan(warm, false, true) == SwapColorMatrixAction::forwardToPcc && shape(raw) == Shape::diagonal);
}

static void testPresentationContent()
{
    using namespace gopcompose;
    Pipeline p;
    SwapLayers s{};
    s.mask=1;s.surface[0]=reinterpret_cast<const void *>(0x1000);
    LayerChange c;
    const Job first=p.swapJob(s, true,&c);
    CHECK(first.content==1);
    Job refresh;
    CHECK(p.forcedRefreshJob(&refresh) && refresh.content==first.content);
    CHECK(p.retryJob(true,&refresh) && refresh.content==first.content);
    s.surface[0]=reinterpret_cast<const void *>(0x2000);
    const Job second=p.swapJob(s, true,&c);
    CHECK(second.content==2);
    CHECK(p.forcedRefreshJob(&refresh) && refresh.content==second.content);
}

static void testVsyncPacing()
{
    using namespace goprefresh;
    // Hardware vsync suppresses software timer when hwIrqLive is active and work or vsync clients are present.
    auto d = chooseVblSource(true, false, true, true, 0, false, false, false, true, false, false);
    CHECK(d.source == VblSource::HardwareVsync && !d.armSoftTimer && d.keepHwVsync && !d.idleStopped);

    // Active VSync clients or timed-held swap keep hardware vsync alive even without queued/waiting swap.
    d = chooseVblSource(true, false, true, true, 0, false, false, false, false, true, false);
    CHECK(d.source == VblSource::HardwareVsync && !d.armSoftTimer && d.keepHwVsync && !d.idleStopped);
    d = chooseVblSource(true, false, true, true, 0, false, false, false, false, false, true);
    CHECK(d.source == VblSource::HardwareVsync && !d.armSoftTimer && d.keepHwVsync && !d.idleStopped);

    // Idle with no activity, no vsync clients, and no timed hold stops hardware vsync cleanly without arming software timer.
    d = chooseVblSource(true, false, true, true, 0, false, false, false, false, false, false);
    CHECK(d.source == VblSource::Stopped && !d.armSoftTimer && !d.keepHwVsync && d.idleStopped);

    // Fallback to software timer when hardware IRQ is unavailable (keeps running for queued swap, vsync clients, or timed hold).
    d = chooseVblSource(false, false, true, true, 0, false, false, true, true, false, false);
    CHECK(d.source == VblSource::SoftwareTimer && d.armSoftTimer);
    d = chooseVblSource(false, false, true, true, 0, false, false, false, false, true, false);
    CHECK(d.source == VblSource::SoftwareTimer && d.armSoftTimer);
    d = chooseVblSource(false, false, true, true, 0, false, false, false, false, false, true);
    CHECK(d.source == VblSource::SoftwareTimer && d.armSoftTimer);

    // Panel off with nothing pending stops both.
    d = chooseVblSource(true, true, true, true, 0, false, false, false, false, true, false);
    CHECK(d.source == VblSource::Stopped && !d.armSoftTimer && d.darkStopped);

    // A live interrupt stops when idle even without the idle-stop policy (no software timer as a fallback).
    d = chooseVblSource(true, false, false, true, 0, false, false, false, false, false, false);
    CHECK(d.source == VblSource::Stopped && !d.armSoftTimer && d.idleStopped);

    // GPU fence deadline projection onto hardware vsync grid (24 MHz ticks: 200000 = 8.333 ms, margin 12000 = 500 us).
    const uint64_t P = 200000, M = 12000;
    CHECK(fenceDeadlineAbs(1000000 + 50000, 1000000, P, M) == 1000000 + P - M);
    CHECK(fenceDeadlineAbs(1000000 + 2 * P + 10, 1000000, P, M) == 1000000 + 3 * P - M);
    // Stale (>120 periods) or zero lastVsyncAbs falls back to now + P - M.
    CHECK(fenceDeadlineAbs(500000, 0, P, M) == 500000 + P - M);
    CHECK(fenceDeadlineAbs(1000000 + 125 * P, 1000000, P, M) == 1000000 + 126 * P - M);
    CHECK(fenceDeadlineAbs(100, 0, P, P + 5000) == 0);  // no underflow

    // One display sets the GPU's clock: the fastest lit one, and never two or none while one is lit.
    const struct {uint32_t hz[2]; int one;} lit[] = {{{120, 0}, 0}, {{0, 60}, 1}, {{120, 60}, 0}, {{90, 120}, 1}, {{120, 120}, 0}, {{0, 0}, -1}};
    for (const auto &l : lit)
        CHECK(setsGpuClock(l.hz, 0) == (l.one == 0) && setsGpuClock(l.hz, 1) == (l.one == 1));

    // swap_wait packing preserves 16-bit IOReturns, 24-bit swapID, options bits [6:0] and bit 31.
    const uint32_t b = packSwapWaitB(static_cast<int32_t>(0xe00002d1u), 0);
    CHECK((b & 0xffffu) == 0x02d1u && (b >> 16) == 0u);
    const uint32_t c = packSwapWaitC(12345u, 0x80000003u);
    CHECK((c & 0x00ffffffu) == 12345u && ((c >> 24) & 0x7fu) == 3u && (c & 0x80000000u) != 0);
}

static void testPeriodTracker()
{
    using namespace goprefresh;
    constexpr uint64_t nominal = 200000;
    constexpr uint64_t actual = 200128;

    // 64-frame telescoping window cancels +/- intermediate IRQ jitter.
    VblankPeriodTracker tracker;
    uint64_t t = 1000000;
    CHECK(!tracker.record(t, nominal));
    bool updated = false;
    for (uint32_t i = 1; i <= VblankPeriodTracker::kCalibrationWindow; ++i) {
        const int64_t jitter = (i == VblankPeriodTracker::kCalibrationWindow) ? 0 : ((i & 1) ? 4000 : -4000);
        const uint64_t edge = t + i * actual + static_cast<uint64_t>(jitter);
        if (tracker.record(edge, nominal))
            updated = true;
    }
    CHECK(updated && tracker.calibrated() && tracker.periodAbs == actual);

    // Out-of-band gap (e.g. idle off) resets run without erasing calibrated periodAbs.
    const uint64_t afterIdle = t + VblankPeriodTracker::kCalibrationWindow * actual + 5 * nominal;
    CHECK(!tracker.record(afterIdle, nominal));
    CHECK(tracker.periodAbs == actual && tracker.steps == 0);

    // Second 64-frame span applies 3:1 EMA smoothing.
    constexpr uint64_t shifted = 200208;
    updated = false;
    for (uint32_t i = 1; i <= VblankPeriodTracker::kCalibrationWindow; ++i) {
        if (tracker.record(afterIdle + i * shifted, nominal))
            updated = true;
    }
    CHECK(updated && tracker.periodAbs == (actual * 3 + shifted + 2) / 4);

    tracker.reset();
    CHECK(!tracker.calibrated() && tracker.effective(nominal) == nominal);
}

static void testTimedPresent()
{
    using namespace goprefresh;
    constexpr uint64_t P = 200000;
    constexpr uint64_t H = 24000000;
    const uint64_t now = 100000000;

    // Immediate Due cases: 0 requested, past/near deadline, or beyond 1 s horizon.
    const PresentQuery base{now, now, now - P / 4, P, H, now - 1000, true};
    CHECK(evaluatePresent(0, base) == PresentVerdict::Due && presentReady(PresentVerdict::Due));
    CHECK(evaluatePresent(now + P / 2, base) == PresentVerdict::Due);
    CHECK(evaluatePresent(now + H + 100, base) == PresentVerdict::Due);

    // Sleep offset invariance: nowCont = nowAbs + asleep.
    const uint64_t asleep = 500000000ULL;
    const PresentQuery slept{now, now + asleep, now - P / 4, P, H, now + asleep - 1000, true};
    const uint64_t nextEdge = (now - P / 4) + P;
    CHECK(evaluatePresent(nextEdge + asleep + P, slept) == PresentVerdict::HoldUntilEdge);
    CHECK(!presentReady(PresentVerdict::HoldUntilEdge));

    // Anchor expiration & single-frame unphased pass vs explicit future hold.
    PresentQuery staleCal = base;
    staleCal.anchorAbs = now - 120 * P;
    CHECK(evaluatePresent(now + P + P / 32, staleCal) == PresentVerdict::DueUnphased);
    CHECK(evaluatePresent(now + 2 * P, staleCal) == PresentVerdict::HoldForPhase);

    PresentQuery staleRaw = base;
    staleRaw.calibrated = false;
    staleRaw.anchorAbs = now - 16 * P;
    CHECK(evaluatePresent(now + 2 * P, staleRaw) == PresentVerdict::HoldForPhase);

    // Explicit 60 fps target (>= nextEdge + P) holds; macOS 27.3 2-frame latch-up stamp (nextEdge + 0.875*P) escapes.
    CHECK(evaluatePresent(nextEdge + P, base) == PresentVerdict::HoldUntilEdge);
    CHECK(evaluatePresent(nextEdge + (P * 7) / 8, base) == PresentVerdict::EscapeLatchup);
    CHECK(presentReady(PresentVerdict::EscapeLatchup));

    // Drift uncertainty band: calibrated age=50 gives drift = 50*(200000/4096)=2400; gap<=drift triggers phase hold/unphased.
    PresentQuery nearBoundary = base;
    nearBoundary.anchorAbs = now - 50 * P - 1000;
    CHECK(evaluatePresent(now + P + P / 32, nearBoundary) == PresentVerdict::DueUnphased);
    CHECK(evaluatePresent(now + 2 * P, nearBoundary) == PresentVerdict::HoldForPhase);

    // Stale >2 periods anchor does not trigger latch-up escape for 0.875*P.
    PresentQuery aged = base;
    aged.anchorAbs = now - 3 * P - P / 4;
    CHECK(evaluatePresent(nextEdge + (P * 7) / 8, aged) == PresentVerdict::HoldUntilEdge);
}

static void testFrameInfo()
{
    static const char *const expected[] = {
        "Presentation_time",
        "Presentation_delta",
        "Requested_presentation",
        "Flags",
        "CA_mode",
    };
    for (unsigned i = 0; i < 5; ++i) {
        unsigned count = 0, mask = ~0u;
        char key[64];
        std::memset(key, 'x', sizeof key);
        CHECK(gopframeinfo::supported(i, &count, &key, &mask));
        CHECK(count == 5 && mask == 0);
        CHECK(!std::strcmp(key, expected[i]));
        for (unsigned j = unsigned(std::strlen(expected[i])) + 1; j < sizeof key; ++j)
            CHECK(key[j] == 0);
    }
    unsigned count = 0, mask = ~0u;
    char key[64];
    std::memset(key, 'x', sizeof key);
    CHECK(!gopframeinfo::supported(5, &count, &key, &mask));
    CHECK(count == 5 && mask == 0);
    for (unsigned j = 0; j < sizeof key; ++j)
        CHECK(key[j] == 0);
    CHECK(!gopframeinfo::supported(~0u, &count, &key, &mask));
    CHECK(count == 5 && mask == 0);
}

// A display on the USB-C port, as IOMobileFramebuffer is told of it.
static void testExternal()
{
  using namespace gopexternal;
  const Sm8750DpDisplay none = nothing(1000);
  CHECK(none.count == 1 && sm8750DpuMixers(none.modes[0].timing) == 1 && hertz(none.modes[0]) == 60 && !findMode(none, 1001));
  Sm8750DpDisplay d;
  memcpy(d.vendor, "DEL", 4);
  d.product = 0xa11e;
  d.serial = 0x4c34b1;
  d.week = 43;
  d.year = 2019;
  d.widthMm = 600;
  d.heightMm = 340;
  d.count = 3;
  d.modes[0] = {{2560, 48, 32, 80, 1440, 3, 5, 33, 241500, false, true}, 1000, 3928919};   // 59.95 Hz
  d.modes[1] = {{3840, 48, 32, 80, 1080, 3, 5, 23, 266500, false, true}, 1001, 60u << 16};
  d.modes[2] = {{1920, 88, 44, 148, 1080, 4, 5, 36, 148500, false, false}, 1002, 60u << 16};
  CHECK(vendorNumber(d.vendor) == 0x10ac);
  CHECK(hertz(d.modes[0]) == 60);
  CHECK(findMode(d, 1002) == &d.modes[2] && !findMode(d, 999) && !findMode(d, 1003));
  CHECK(largest(d).width == 3840 && largest(d).height == 1440);
  char id[37], other[37];
  uuid(d, id);
  CHECK(!strcmp(id, "10ACA11E-004C-34B1-2B07-E30002580154"));
  d.serial++;
  uuid(d, other);
  CHECK(strcmp(id, other));
  // The output starts while a swap waits: its frame is brought again behind it, and nothing when there is none.
  Pipeline pipe;
  LayerChange change;
  Job again;
  CHECK(!pipe.currentJob(&again));
  SwapLayers swap;
  swap.mask = 1;
  swap.surface[0] = &pipe;
  const Job first = pipe.swapJob(swap, true, &change);
  pipe.pending = true;
  CHECK(!pipe.forcedRefreshJob(&again) && pipe.currentJob(&again));
  CHECK(again.kind == Job::kFull && again.refresh && again.base == &pipe && again.content == first.content && again.serial > first.serial);
}

int main()
{
    testPresentationContent();
    testRefreshContract();
    testModes();
    testVsyncPacing();
    testPeriodTracker();
    testTimedPresent();
    testColorLog();
    testFrameInfo();
    testExternal();
  testGeometry();
  testParallelRows();
  testPixels();
  testSurfacePixels();
  testOverlay();
  testCompose();
  testLayers();
  testJobs();
  testCursorOvertakes();
  testPanel();
  testRefresh();
  testDamage();
  testSimulation();
  testSharedPrepare();
  std::printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "ok", checks, failures);
  return failures ? 1 : 0;
}
