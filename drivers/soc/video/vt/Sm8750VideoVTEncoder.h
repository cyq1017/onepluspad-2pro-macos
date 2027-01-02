// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026 OnePlus Pad 2 Pro macOS Port Contributors.
// Clean-room VideoToolbox paravirtualized H.264/HEVC encoder protocol helpers:
//   - Binary plist reader (eset/emul/efrm ,fpr) and inventory/property builders
//   - Annex-B to ISO BMFF AVCC/HVCC converters and avcC/hvcC builders (ISO/IEC 14496-15)
//   - macOS 27.3 paravirtualized =sbf (sbuf) serializer and 16 KiB Eemt fragmenter
//   - NV12 IOSurface active-plane copier to HFI linear RAW arena slots
// Wire facts verified via macOS 27.3 (26C5047e) VTParavirtualizationHostSession loopback.
#pragma once
#include <stdint.h>
#include <string.h>
#include "Sm8750VideoVTWire.h"
#include "Sm8750VideoVTContract.h"
#include "Sm8750VideoHEVC.h"
#include "../VideoEncGeometry.h"
#include "../VideoEncSession.h"

namespace sm8750video {
namespace vtenc {

constexpr const char *kAvcEncoderId = "com.apple.videotoolbox.videoencoder.ave.avc";
constexpr const char *kAvcEncoderName = "Sm8750Video native H.264 (HW)";
constexpr const char *kHevcEncoderId = "com.apple.videotoolbox.videoencoder.ave.hevc";
constexpr const char *kHevcEncoderName = "Sm8750Video native HEVC (HW)";
constexpr uint32_t kEemtChunkLimit = 0x4000u; // 16 KiB paravirtualized fragment ceiling (macOS 27.3)
constexpr uint32_t kMaxSpsPps = 256;
constexpr uint32_t kMaxAvcC = 640;
constexpr uint32_t kMaxHvcC = 1024;

// -----------------------------------------------------------------------------
// Bounded binary property list (bplist00) reader for eset/emul/efrm ,fpr.
// -----------------------------------------------------------------------------
class PlistView {
public:
  const uint8_t *data = nullptr;
  uint32_t size = 0;
  uint32_t offsetSize = 0, refSize = 0;
  uint64_t numObjects = 0, topObject = 0, offsetTable = 0;
  bool valid = false;

  bool parse(const uint8_t *p, uint32_t n)
  {
    *this = PlistView{};
    if (!p || n < 40 || memcmp(p, "bplist00", 8) != 0) return false;
    const uint8_t *t = p + n - 32;
    offsetSize = t[6];
    refSize = t[7];
    numObjects = vtwire::be64(t + 8);
    topObject = vtwire::be64(t + 16);
    offsetTable = vtwire::be64(t + 24);
    if (!offsetSize || offsetSize > 8 || !refSize || refSize > 8 || !numObjects ||
        topObject >= numObjects || offsetTable < 8 || offsetTable > n - 32 ||
        numObjects > (n - 32 - offsetTable) / offsetSize)
      return false;
    data = p;
    size = n;
    valid = true;
    return true;
  }

  bool objectOffset(uint64_t idx, uint64_t &off) const
  {
    if (!valid || idx >= numObjects) return false;
    off = 0;
    const uint64_t base = offsetTable + idx * offsetSize;
    for (uint32_t i = 0; i < offsetSize; ++i) off = (off << 8) | data[base + i];
    return off >= 8 && off < offsetTable;
  }

  bool readCount(uint64_t &at, uint8_t lowNibble, uint64_t &outCount) const
  {
    if (lowNibble < 0x0f) { outCount = lowNibble; return true; }
    if (at >= offsetTable) return false;
    const uint8_t m = data[at++];
    if ((m & 0xf0) != 0x10) return false;
    const uint32_t pow2 = m & 0x0f;
    if (pow2 > 3) return false;
    const uint32_t bytes = 1u << pow2;
    if (bytes > offsetTable - at) return false;
    outCount = 0;
    for (uint32_t i = 0; i < bytes; ++i) outCount = (outCount << 8) | data[at++];
    return true;
  }

  bool readRef(uint64_t pos, uint64_t &ref) const
  {
    if (refSize > offsetTable - pos) return false;
    ref = 0;
    for (uint32_t i = 0; i < refSize; ++i) ref = (ref << 8) | data[pos + i];
    return ref < numObjects;
  }

  bool asBool(uint64_t idx, bool &out) const
  {
    uint64_t off = 0;
    if (!objectOffset(idx, off)) return false;
    if (data[off] == 0x08) { out = false; return true; }
    if (data[off] == 0x09) { out = true; return true; }
    return false;
  }

  bool asInt(uint64_t idx, int64_t &out) const
  {
    uint64_t off = 0;
    if (!objectOffset(idx, off)) return false;
    const uint8_t m = data[off];
    if ((m & 0xf0) != 0x10) return false;
    const uint32_t pow2 = m & 0x0f;
    if (pow2 > 3) return false;
    const uint32_t bytes = 1u << pow2;
    if (off + 1 > offsetTable || bytes > offsetTable - off - 1) return false;
    uint64_t v = 0;
    for (uint32_t i = 0; i < bytes; ++i) v = (v << 8) | data[off + 1 + i];
    // bplist00 8-byte ints are two's complement signed; shorter ints are unsigned.
    out = int64_t(v);
    return true;
  }

  // Returns scaled fixed-point value (value * scale) from either integer or IEEE-754 real.
  // Avoids floating-point instructions in kernel builds where FPU is restricted.
  bool asNumberScaled(uint64_t idx, int64_t scale, int64_t &out) const
  {
    int64_t iv = 0;
    if (asInt(idx, iv)) {
      if (scale <= 0) return false;
      if (iv > INT64_MAX / scale || iv < INT64_MIN / scale) return false;
      out = iv * scale;
      return true;
    }
    uint64_t off = 0;
    if (!objectOffset(idx, off)) return false;
    const uint8_t m = data[off];
    if ((m & 0xf0) != 0x20 || scale <= 0) return false;
    const uint32_t pow2 = m & 0x0f;
    if (pow2 != 2 && pow2 != 3) return false;
    const uint32_t bytes = 1u << pow2;
    if (off + 1 > offsetTable || bytes > offsetTable - off - 1) return false;
    uint64_t bits = 0;
    for (uint32_t i = 0; i < bytes; ++i) bits = (bits << 8) | data[off + 1 + i];
    bool neg = false;
    int exp = 0;
    uint64_t mant = 0;
    if (pow2 == 2) {
      neg = (bits >> 31) != 0;
      const uint32_t rawExp = uint32_t((bits >> 23) & 0xffu);
      const uint32_t frac = uint32_t(bits & 0x7fffffu);
      if (rawExp == 0xffu) return false; // NaN / Inf
      if (!rawExp) { out = 0; return true; }
      exp = int(rawExp) - 127 - 23;
      mant = (1ull << 23) | frac;
    } else {
      neg = (bits >> 63) != 0;
      const uint32_t rawExp = uint32_t((bits >> 52) & 0x7ffu);
      const uint64_t frac = bits & 0xfffffffffffffull;
      if (rawExp == 0x7ffu) return false; // NaN / Inf
      if (!rawExp) { out = 0; return true; }
      exp = int(rawExp) - 1023 - 52;
      mant = (1ull << 52) | frac;
    }
    // Compute floor(mant * scale * 2^exp + 0.5) using 128-bit integer arithmetic.
    unsigned __int128 num = static_cast<unsigned __int128>(mant) * static_cast<unsigned __int128>(uint64_t(scale));
    uint64_t mag = 0;
    if (exp >= 0) {
      if (exp > 62) return false;
      num <<= exp;
      if (num > static_cast<unsigned __int128>(INT64_MAX)) return false;
      mag = uint64_t(num);
    } else {
      const int shift = -exp;
      if (shift >= 120) mag = 0;
      else {
        const unsigned __int128 half = static_cast<unsigned __int128>(1) << (shift - 1);
        const unsigned __int128 rounded = (num + half) >> shift;
        if (rounded > static_cast<unsigned __int128>(INT64_MAX)) return false;
        mag = uint64_t(rounded);
      }
    }
    out = neg ? -int64_t(mag) : int64_t(mag);
    return true;
  }

  bool asString(uint64_t idx, char *out, uint32_t cap) const
  {
    uint64_t off = 0;
    if (!cap || !objectOffset(idx, off)) return false;
    const uint8_t m = data[off];
    const uint8_t hi = m & 0xf0;
    if (hi != 0x50 && hi != 0x60) return false;
    uint64_t at = off + 1, count = 0;
    if (!readCount(at, m & 0x0f, count)) return false;
    if (count >= cap) return false;
    if (hi == 0x50) {
      if (count > offsetTable - at) return false;
      memcpy(out, data + at, size_t(count));
      out[count] = 0;
      return true;
    }
    // UTF-16BE string: accept ASCII subset for VideoToolbox property keys/values.
    if (count > (offsetTable - at) / 2) return false;
    for (uint64_t i = 0; i < count; ++i) {
      const uint16_t ch = uint16_t(vtwire::be16(data + at + 2 * i));
      if (ch > 0x7fu) return false;
      out[i] = char(ch);
    }
    out[count] = 0;
    return true;
  }

  template <class Fn>
  bool forEachDict(uint64_t idx, Fn fn) const
  {
    uint64_t off = 0;
    if (!objectOffset(idx, off)) return false;
    const uint8_t m = data[off];
    if ((m & 0xf0) != 0xd0) return false;
    uint64_t at = off + 1, count = 0;
    if (!readCount(at, m & 0x0f, count) || count > 64) return false;
    if (count * 2 > (offsetTable - at) / refSize) return false;
    for (uint64_t i = 0; i < count; ++i) {
      uint64_t kRef = 0, vRef = 0;
      if (!readRef(at + i * refSize, kRef) || !readRef(at + (count + i) * refSize, vRef)) return false;
      char key[96];
      if (!asString(kRef, key, sizeof key)) return false;
      if (!fn(key, vRef)) return false;
    }
    return true;
  }

  bool arrayItems(uint64_t idx, uint64_t *refs, uint32_t maxRefs, uint32_t &outCount) const
  {
    uint64_t off = 0;
    if (!objectOffset(idx, off)) return false;
    const uint8_t m = data[off];
    if ((m & 0xf0) != 0xa0) return false;
    uint64_t at = off + 1, count = 0;
    if (!readCount(at, m & 0x0f, count) || count > maxRefs) return false;
    if (count > (offsetTable - at) / refSize) return false;
    for (uint64_t i = 0; i < count; ++i)
      if (!readRef(at + i * refSize, refs[i])) return false;
    outCount = uint32_t(count);
    return true;
  }
};

// -----------------------------------------------------------------------------
// VideoToolbox H.264/HEVC compression settings & property contract.
// -----------------------------------------------------------------------------
// Encode non-negative rational (num / den) to IEEE-754 binary64 bits using integer math only (no kernel FPU).
inline uint64_t ieee754FromRatio(uint64_t num, uint64_t den)
{
  if (!num || !den) return 0ull;
  __uint128_t n = num, d = den;
  int e = 0;
  if (n >= d) {
    while ((d << 1) <= n) { d <<= 1; ++e; }
  } else {
    while (n < d) { n <<= 1; --e; }
  }
  // At this point d <= n < 2 * d; compute 53 quotient bits by shift-and-subtract
  // (avoids __uint128_t division, which emits libkern-absent ___udivti3).
  uint64_t sig = 0;
  for (int bit = 52; bit >= 0; --bit) {
    sig <<= 1;
    if (n >= d) { n -= d; sig |= 1ull; }
    if (bit > 0) n <<= 1;
  }
  const __uint128_t rem2 = n << 1;
  if (rem2 > d || (rem2 == d && (sig & 1u))) ++sig;
  if (sig >= (1ull << 53)) { sig >>= 1; ++e; }
  const uint64_t mant = sig & ((1ull << 52) - 1ull);
  return (uint64_t(1023 + e) << 52) | mant;
}

// The options of one frame that change how it is coded.
struct FrameOptions {
  bool key = false;           // EncoderForceKeyframe, or a frame type the encoder can only code as a key frame
  bool reportPictures = false, nonReference = false, longTerm = false;
  uint32_t qp = 0, temporalId = 0;
  int64_t replaces = -1;      // number of the long-term picture whose slot the new one takes
  int64_t references[4] = {};
  uint32_t referenceCount = 0;
  // HEVC: the place in output order, and the reference picture set as distances back from it.
  static constexpr uint32_t kMaxSet = 16;
  bool hasSet = false;
  uint32_t order = 0, setCount = 0, set[kMaxSet] = {};

  bool keeps(uint32_t pictureOrder) const
  {
    for (uint32_t i = 0; i < setCount; ++i) if (order - set[i] == pictureOrder) return true;
    return false;
  }

  void parseSet(const PlistView &pv, uint64_t info)
  {
    int64_t v = 0, count = -1;
    pv.forEachDict(info, [&](const char *k, uint64_t ref) {
      // The rate control numbers its sets by length: set n is the last n + 1 pictures.
      if (!strcmp(k, "ShortTermRefPicSetIdx")) {
        if (pv.asInt(ref, v) && v >= 0 && v < kMaxSet) count = v + 1;
        for (uint32_t i = 0; i < kMaxSet; ++i) set[i] = i + 1;
      } else if (!strcmp(k, "RPSData")) {
        pv.forEachDict(ref, [&](const char *rk, uint64_t rv) {
          if (!strcmp(rk, "NumNegativePics")) pv.asInt(rv, count);
          else if (!strcmp(rk, "DeltaPOCS0Minus1")) {
            uint64_t items[kMaxSet] = {};
            uint32_t n = 0, back = 0;
            pv.arrayItems(rv, items, kMaxSet, n);
            for (uint32_t i = 0; i < n; ++i) set[i] = back += pv.asInt(items[i], v) ? uint32_t(v) + 1 : 0;
          }
          return true;
        });
      }
      return true;
    });
    hasSet = count >= 0 && count <= kMaxSet;
    setCount = hasSet ? uint32_t(count) : 0;
  }

  void parse(const PlistView &pv)
  {
    pv.forEachDict(pv.topObject, [&](const char *k, uint64_t ref) {
      int64_t v = 0;
      // The string behind kVTEncodeFrameOptionKey_ForceKeyFrame.
      if (!strcmp(k, "EncoderForceKeyframe")) { bool b = false; if (pv.asBool(ref, b) && b) key = true; }
      // 3 = IDR, 0 = I, 1 = P, 2 = B. The firmware has no I picture that is not an IDR.
      else if (!strcmp(k, "UserFrameType")) { if (pv.asInt(ref, v) && (v == 3 || v == 0)) key = true; }
      else if (!strcmp(k, "AttachDPB")) pv.asBool(ref, reportPictures);
      else if (!strcmp(k, "RequestNonReferenceFrame")) pv.asBool(ref, nonReference);
      else if (!strcmp(k, "MarkCurrentFrameAsLTR")) pv.asBool(ref, longTerm);
      else if (!strcmp(k, "FrameNumForLTRToReplace")) pv.asInt(ref, replaces);
      else if (!strcmp(k, "SliceQP")) { if (pv.asInt(ref, v) && v >= 1 && v <= 63) qp = uint32_t(v); }
      else if (!strcmp(k, "TemporalID")) { if (pv.asInt(ref, v) && v >= 0 && v <= 1) temporalId = uint32_t(v); }
      else if (!strcmp(k, "POCLsb")) { if (pv.asInt(ref, v)) order = uint32_t(v); }
      else if (!strcmp(k, "RPSInfo")) parseSet(pv, ref);
      else if (!strcmp(k, "ReferenceL0")) {
        uint64_t items[4] = {};
        uint32_t n = 0;
        pv.arrayItems(ref, items, 4, n);
        for (uint32_t i = 0; i < n && i < 4 && referenceCount < 4; ++i)
          pv.forEachDict(items[i], [&](const char *rk, uint64_t rv) {
            if (!strcmp(rk, "ReferenceFrameNumDriver") && pv.asInt(rv, v)) references[referenceCount++] = v;
            return referenceCount < 4;
          });
      }
      return true;
    });
  }
};

struct CodedPicture {
  int32_t number = -1;
  bool reference = false, longTerm = false;
  uint32_t order = 0;
};

struct PictureReport {
  // The coded picture and up to 15 before it, the most an HEVC picture buffer holds.
  static constexpr uint32_t kMax = 16;
  CodedPicture picture[kMax];
  uint32_t count = 0;
  void add(const CodedPicture &p) { if (p.number >= 0 && count < kMax) picture[count++] = p; }
  void push(const CodedPicture &p)
  {
    if (count < kMax) ++count;
    for (uint32_t i = count - 1; i; --i) picture[i] = picture[i - 1];
    picture[0] = p;
  }
  template <typename F> void keep(F &&wanted)
  {
    uint32_t kept = 0;
    for (uint32_t i = 0; i < count; ++i) if (wanted(picture[i])) picture[kept++] = picture[i];
    count = kept;
  }
};

// The pictures the firmware can still predict from: the last reference picture and the long-term slots.
class ReferencePictures {
public:
  static constexpr uint32_t kSlots = 2; // Linux iris_platform_common.h MAX_LTR_FRAME_COUNT_GEN2

  // False if the frame asks for a picture that is gone. The rate control then starts again with a key frame.
  bool code(const FrameOptions &o, uint32_t slots, session::EncFrame &frame, PictureReport &report)
  {
    if (o.key) *this = ReferencePictures{next};
    bool useLast = o.key || !o.referenceCount;
    uint32_t mask = 0;
    for (uint32_t i = 0; !o.key && i < o.referenceCount; ++i) {
      if (o.references[i] == last) useLast = true;
      for (uint32_t l = 0; l < slots; ++l) if (o.references[i] == slot[l]) mask |= 1u << l;
    }
    if (!useLast && !mask) return false;
    int32_t mark = -1;
    if (o.longTerm && slots) {
      mark = 0;
      for (uint32_t l = 1; l < slots; ++l) if (slot[l] < slot[mark]) mark = int32_t(l);
      for (uint32_t l = 0; o.replaces >= 0 && l < slots; ++l) if (slot[l] == o.replaces) mark = int32_t(l);
    }
    frame.useLtr = useLast ? 0 : mask;
    frame.markLtr = mark;
    const CodedPicture current{next++, !o.nonReference, o.longTerm, o.order};
    // The rate control wants to find every picture here that its own buffer holds: in HEVC those the set names, in H.264
    // all it has not replaced. It predicts from the last one, and only after a loss from an older one.
    if (o.longTerm) marked.keep([&](const CodedPicture &p) { return p.number != o.replaces; });
    if (o.hasSet) recent.keep([&](const CodedPicture &p) { return o.keeps(p.order); });
    report = PictureReport{};
    report.add(current);
    for (uint32_t i = 0; i < marked.count; ++i) report.add(marked.picture[i]);
    for (uint32_t i = 0; i < recent.count; ++i) report.add(recent.picture[i]);
    if (mark >= 0) slot[mark] = current.number;
    if (!o.nonReference && !o.temporalId) last = current.number;
    if (current.longTerm) marked.push(current);
    else if (current.reference) recent.push(current);
    return true;
  }

  ReferencePictures() = default;

private:
  explicit ReferencePictures(int32_t first) : next(first) {}
  int32_t next = 0, last = -1, slot[kSlots] = {-1, -1};
  PictureReport marked, recent; // since the last key frame, the newest first
};

struct EncSettings {
  bool hevc = false;
  uint32_t width = 0, height = 0;
  uint32_t fps = 30;
  uint32_t averageBitRate = 0;
  uint32_t constantBitRate = 0;
  uint32_t peakBitRate = 0;
  uint64_t dataRateLimitBytes = 0;
  uint32_t dataRateLimitMs = 0;
  uint32_t maxKeyFrameInterval = 0;
  uint32_t maxKeyFrameDurationMs = 0;
  int32_t qualityMilli = -1; // 0..1000 when explicitly set
  // VideoToolbox max frame delay count (-1 = unset / default).
  int32_t maxFrameDelayCount = -1;
  uint32_t hfiProfile = 4;   // AVC: 0=BL, 1=CBL, 2=Main, 4=High, 5=CHigh; HEVC: 0=Main, 2=Main10
  static constexpr uint32_t kAutoLevel = UINT32_MAX;
  uint32_t hfiLevel = kAutoLevel; // kAutoLevel => auto from geometry & fps
  uint32_t bitDepth = 8;     // 8 (NV12) or 10 (HEVC Main10 P010)
  int32_t cabacOverride = -1;
  bool realTime = false;
  bool allowTemporal = true;
  bool prioritizeSpeed = false;
  // The client is the low-latency rate control: it decides type, quantiser and references of every picture.
  bool clientControl = false;
  bool longTerm = false;
  uint32_t layers = 0;
  bool fullRange = false;
  bool hasColorPrimaries = false, hasTransfer = false, hasMatrix = false;
  char colorPrimaries[48] = {};
  char transferFunction[48] = {};
  char ycbcrMatrix[48] = {};
  char profileLevelName[64] = "H264_High_AutoLevel";

  void configureCodec(bool isHevc)
  {
    hevc = isHevc;
    hfiLevel = kAutoLevel;
    bitDepth = 8;
    if (isHevc) {
      hfiProfile = 0; // HEVC Main (8-bit), matching Sm8750VideoHEVC.h hfiProfile()
      strncpy(profileLevelName, "HEVC_Main_AutoLevel", sizeof(profileLevelName) - 1);
    } else {
      hfiProfile = 4; // H.264 High
      strncpy(profileLevelName, "H264_High_AutoLevel", sizeof(profileLevelName) - 1);
    }
    profileLevelName[sizeof(profileLevelName) - 1] = 0;
  }

  // The frame size a level must allow: both standards also bound each side by sqrt(8 * the largest frame) (H.264 A.3.1, H.265 A.4.1).
  static uint64_t levelFrame(uint64_t w, uint64_t h)
  {
    const uint64_t side = w > h ? w : h, square = (side * side + 7) / 8;
    return w * h > square ? w * h : square;
  }

  static uint32_t autoLevel(uint32_t w, uint32_t h, uint32_t fps)
  {
    // HFI_H264_LEVEL_* enums (Linux iris_hfi_gen2_defines.h) & ITU-T H.264 Table A-1:
    // L3.1=9, L4.0=11, L4.2=13, L5.1=15, L5.2=16 (MaxMBPS 2,073,600), L6.0=17 (4K120).
    const uint64_t mw = (uint64_t(w) + 15) / 16, mh = (uint64_t(h) + 15) / 16;
    const uint64_t mbps = mw * mh * (fps ? fps : 30);
    const uint64_t mbs = levelFrame(mw, mh);
    if (mbs <= 3600 && mbps <= 108000) return 9;     // Level 3.1 (720p30)
    if (mbs <= 8192 && mbps <= 245760) return 11;    // Level 4.0 (1080p30)
    if (mbs <= 8704 && mbps <= 522240) return 13;    // Level 4.2 (1080p60)
    if (mbs <= 36864 && mbps <= 983040) return 15;   // Level 5.1 (4K30)
    if (mbs <= 36864 && mbps <= 2073600) return 16;  // Level 5.2 (4K60)
    return 17;                                       // Level 6.0 (4K120, 8K30)
  }

  static uint32_t autoHevcLevel(uint32_t w, uint32_t h, uint32_t fps)
  {
    // HFI HEVC level indices matching Sm8750VideoHEVC.h level():
    // L3.1=4, L4.0=5, L4.1=6, L5.0=7, L5.1=8, L5.2=9, L6.0=10, L6.1=11.
    const uint64_t pps = uint64_t(w) * uint64_t(h) * (fps ? fps : 30);
    const uint64_t px = levelFrame(w, h);
    if (px <= 983040ull && pps <= 33423360ull) return 4;   // Level 3.1 (720p30)
    if (px <= 2228224ull && pps <= 66846720ull) return 5;  // Level 4.0 (1080p30)
    if (px <= 2228224ull && pps <= 133693440ull) return 6; // Level 4.1 (1080p60)
    if (px <= 8912896ull && pps <= 267386880ull) return 7; // Level 5.0 (4K30)
    if (px <= 8912896ull && pps <= 534773760ull) return 8; // Level 5.1 (4K60)
    if (px <= 8912896ull && pps <= 1069547520ull) return 9;  // Level 5.2 (4K120)
    if (px <= 35651584ull && pps <= 1069547520ull) return 10; // Level 6.0 (8K30)
    return 11;                                             // Level 6.1 (8K60)
  }

  static bool parseHevcProfileLevel(const char *s, uint32_t &profile, uint32_t &level)
  {
    if (!s || strncmp(s, "HEVC_", 5) != 0) return false;
    const char *p = s + 5;
    if (strncmp(p, "Main_", 5) == 0) { profile = 0; p += 5; }
    else if (strncmp(p, "Main10_", 7) == 0) { profile = 2; p += 7; }
    else return false;
    if (!strcmp(p, "AutoLevel")) { level = kAutoLevel; return true; }
    // The low-latency rate control names every level of H.265 table A.8, 1 to 6.2.
    static const uint8_t kLevels[] = {10, 20, 21, 30, 31, 40, 41, 50, 51, 52, 60, 61, 62};
    for (const uint8_t l : kLevels)
      if (p[0] == '0' + l / 10 && p[1] == '_' && p[2] == '0' + l % 10 && !p[3]) { level = sm8750video::hevc::level(l * 3u); return true; }
    return false;
  }

  static uint32_t defaultBitrate(uint32_t w, uint32_t h)
  {
    const uint64_t px = uint64_t(w) * uint64_t(h);
    if (px >= 3840ull * 2160ull) return 24000000u;
    if (px >= 1920ull * 1080ull) return 8000000u;
    if (px >= 1280ull * 720ull) return 4000000u;
    return 2000000u;
  }

  // Exact Apple macOS SDK VTCompressionProperties.h kVTProfileLevel_H264_* set
  // (excluding Extended, which Iris VPU 3.5 does not support).
  static bool parseProfileLevel(const char *s, uint32_t &profile, uint32_t &level)
  {
    if (!s || strncmp(s, "H264_", 5) != 0) return false;
    const char *p = s + 5;
    if (strncmp(p, "Baseline_", 9) == 0) { profile = 0; p += 9; }
    else if (strncmp(p, "Main_", 5) == 0) { profile = 2; p += 5; }
    else if (strncmp(p, "High_", 5) == 0) { profile = 4; p += 5; }
    else if (strncmp(p, "ConstrainedBaseline_", 20) == 0) { profile = 1; p += 20; }
    else if (strncmp(p, "ConstrainedHigh_", 16) == 0) { profile = 5; p += 16; }
    else return false;

    if (!strcmp(p, "AutoLevel")) { level = kAutoLevel; return true; }
    if (profile == 1 || profile == 5) return false;
    if (profile == 0 && !strcmp(p, "1_3")) { level = 4; return true; }
    if (!strcmp(p, "3_0")) { level = 8; return true; }
    if (!strcmp(p, "3_1")) { level = 9; return true; }
    if (!strcmp(p, "3_2")) { level = 10; return true; }
    if (!strcmp(p, "4_0")) { level = 11; return true; }
    if (!strcmp(p, "4_1")) { level = 12; return true; }
    if (!strcmp(p, "4_2")) { level = 13; return true; }
    if (!strcmp(p, "5_0")) { level = 14; return true; }
    if (!strcmp(p, "5_1")) { level = 15; return true; }
    if (!strcmp(p, "5_2")) { level = 16; return true; }
    return false;
  }

  uint32_t packedColorInfo(bool isFullRange = false) const
  {
    // Linux iris_hfi_gen2_defines.h HFI_PROP_SIGNAL_COLOR_INFO bitfields:
    // [7:0] matrix, [15:8] transfer, [23:16] primaries, [24] descPresent, [25] fullRange, [28:26] fmt(5), [29] sigPresent.
    uint32_t prim = 1, xfer = 1, mat = 1; // Default BT.709
    bool desc = false;
    if (hasColorPrimaries) {
      desc = true;
      if (!strcmp(colorPrimaries, "ITU_R_709_2")) prim = 1;
      else if (!strcmp(colorPrimaries, "SMPTE_C")) prim = 6;
      else if (!strcmp(colorPrimaries, "EBU_3213")) prim = 5;
      else if (!strcmp(colorPrimaries, "ITU_R_2020")) prim = 9;
      else if (!strcmp(colorPrimaries, "P3_D65")) prim = 12;
      else prim = 2;
    }
    if (hasTransfer) {
      desc = true;
      if (!strcmp(transferFunction, "ITU_R_709_2")) xfer = 1;
      else if (!strcmp(transferFunction, "SMPTE_240M_1995")) xfer = 7;
      else if (!strcmp(transferFunction, "IEC_sRGB")) xfer = 13;
      else if (!strcmp(transferFunction, "ITU_R_2020")) xfer = 14;
      else if (!strcmp(transferFunction, "SMPTE_ST_2084_PQ")) xfer = 16;
      else if (!strcmp(transferFunction, "ITU_R_2100_HLG")) xfer = 18;
      else xfer = 2;
    }
    if (hasMatrix) {
      desc = true;
      if (!strcmp(ycbcrMatrix, "ITU_R_709_2")) mat = 1;
      else if (!strcmp(ycbcrMatrix, "ITU_R_601_4")) mat = 6;
      else if (!strcmp(ycbcrMatrix, "SMPTE_240M_1995")) mat = 7;
      else if (!strcmp(ycbcrMatrix, "ITU_R_2020")) mat = 9;
      else mat = 2;
    }
    if (!desc) {
      if (!isFullRange) return 0x14000003u; // unspecified video signal, limited range
      return 2u | (2u << 8) | (2u << 16) | (1u << 25) | (5u << 26) | (1u << 29);
    }
    return (mat & 0xffu) | ((xfer & 0xffu) << 8) | ((prim & 0xffu) << 16) |
           (1u << 24) | (isFullRange ? (1u << 25) : 0u) | (5u << 26) | (1u << 29);
  }

  uint32_t effectiveBitrate() const
  {
    uint32_t br = constantBitRate ? constantBitRate : averageBitRate ? averageBitRate : defaultBitrate(width, height);
    const uint32_t maxBr = (!hevc && hfiProfile <= 1) ? 160000000u : 245000000u;
    if (br < 64000u) br = 64000u;
    if (br > maxBr) br = maxBr;
    return br;
  }

  uint32_t effectiveGopFrames() const
  {
    if (!allowTemporal) return 0;
    if (clientControl) return INT32_MAX; // Linux iris_hfi_gen2.c GOP_SIZE maximum
    uint32_t interval = maxKeyFrameInterval;
    if (maxKeyFrameDurationMs) {
      const uint64_t frames = (uint64_t(maxKeyFrameDurationMs) * uint64_t(fps) + 500) / 1000;
      const uint32_t durationInterval = frames > 1 ? uint32_t(frames) : 1;
      if (!interval || durationInterval < interval) interval = durationInterval;
    }
    if (!interval) interval = fps * 2;
    if (interval > 600) interval = 600;
    return interval > 0 ? interval - 1 : 0;
  }

  uint32_t longTermSlots() const { return clientControl && longTerm ? ReferencePictures::kSlots : 0; }

  session::EncParams toHfiParams() const
  {
    session::EncParams p;
    p.hevc = hevc;
    p.width = width;
    p.height = height;
    p.fps = fps ? fps : 30;
    p.profile = hfiProfile;
    p.level = (hfiLevel != kAutoLevel) ? hfiLevel : (hevc ? autoHevcLevel(width, height, p.fps) : autoLevel(width, height, p.fps));
    p.tier = 0;
    p.bitDepth = hevc ? bitDepth : 8u;
    p.cabac = hevc ? 0u : ((hfiProfile <= 1) ? 0u : (cabacOverride >= 0 ? uint32_t(cabacOverride) : 1u));
    p.bitrate = effectiveBitrate();
    p.gopFrames = effectiveGopFrames();
    p.colorInfo = packedColorInfo(fullRange);
    if (clientControl) {
      p.rateControl = 3; // HFI_RC_OFF
      p.stage1 = true;
      p.ltrCount = longTermSlots();
      p.layers = layers;
    } else if (constantBitRate) {
      p.rateControl = 1; // HFI_RC_CBR_CFR
      p.peakBitrate = p.bitrate;
      p.stage1 = true;
    } else if (!averageBitRate && qualityMilli >= 0) {
      p.rateControl = 2; // HFI_RC_CQ
      p.stage1 = realTime || prioritizeSpeed;
      // Map Quality 0.0..1.0 -> QP 46..18 linearly.
      const int32_t qp = 46 - (qualityMilli * 28) / 1000;
      const uint8_t q = uint8_t(qp < 18 ? 18 : qp > 46 ? 46 : qp);
      p.minQp = q > 4 ? uint8_t(q - 4) : 12;
      p.maxQp = q < 47 ? uint8_t(q + 4) : 51;
      p.qpValid = true;
    } else {
      p.rateControl = 0; // HFI_RC_VBR_CFR
      p.peakBitrate = peakBitRate >= p.bitrate ? peakBitRate : 0;
      // iris_set_stage keeps VBR on stage 2, including real-time sessions.
    }
    return p;
  }

  // Returns 0 on accept, -12900 (kVTPropertyNotSupportedErr) if unknown,
  // -12901 (kVTPropertyReadOnlyErr) if locked, -12902 (kVTParameterErr) if malformed.
  int applyProperty(const char *key, const PlistView &pv, uint64_t valRef, bool profileLocked = false)
  {
    if (!key) return -12902;
    if (!strcmp(key, "ProfileLevel")) {
      if (profileLocked) return -12901;
      char s[64];
      uint32_t pr = 0, lv = 0;
      const bool ok = pv.asString(valRef, s, sizeof s) &&
                      (hevc ? parseHevcProfileLevel(s, pr, lv) : parseProfileLevel(s, pr, lv));
      if (!ok || (hevc && pr == 2 && width && !session::EncGeometry::supports(width, height, 10))) return -12902;
      hfiProfile = pr;
      hfiLevel = lv;
      if (hevc) bitDepth = (pr == 2) ? 10u : 8u;
      strncpy(profileLevelName, s, sizeof(profileLevelName) - 1);
      profileLevelName[sizeof(profileLevelName) - 1] = 0;
      return 0;
    }
    if (!strcmp(key, "AverageBitRate")) {
      int64_t v = 0;
      if (!pv.asNumberScaled(valRef, 1, v) || v < 0) return -12902;
      averageBitRate = v > 245000000 ? 245000000u : uint32_t(v);
      return 0;
    }
    if (!strcmp(key, "ConstantBitRate")) {
      int64_t v = 0;
      if (!pv.asNumberScaled(valRef, 1, v) || v < 0) return -12902;
      constantBitRate = v > 245000000 ? 245000000u : uint32_t(v);
      return 0;
    }
    if (!strcmp(key, "DataRateLimits")) {
      uint64_t refs[4] = {};
      uint32_t cnt = 0;
      if (!pv.arrayItems(valRef, refs, 4, cnt) || cnt < 2) return -12902;
      int64_t bytes = 0, secMs = 0;
      if (!pv.asNumberScaled(refs[0], 1, bytes) || !pv.asNumberScaled(refs[1], 1000, secMs) || bytes <= 0 || secMs <= 0)
        return -12902;
      const uint64_t bps = (uint64_t(bytes) * 8000ull) / uint64_t(secMs);
      dataRateLimitBytes = uint64_t(bytes);
      dataRateLimitMs = uint32_t(secMs);
      peakBitRate = bps > 245000000ull ? 245000000u : uint32_t(bps);
      return 0;
    }
    if (!strcmp(key, "Quality")) {
      int64_t q = 0;
      if (!pv.asNumberScaled(valRef, 1000, q) || q < 0 || q > 1000) return -12902;
      qualityMilli = int32_t(q);
      return 0;
    }
    if (!strcmp(key, "MaxKeyFrameInterval")) {
      int64_t v = 0;
      if (!pv.asNumberScaled(valRef, 1, v) || v < 0) return -12902;
      maxKeyFrameInterval = v > 600 ? 600u : uint32_t(v);
      return 0;
    }
    if (!strcmp(key, "MaxKeyFrameIntervalDuration")) {
      int64_t ms = 0;
      if (!pv.asNumberScaled(valRef, 1000, ms) || ms < 0) return -12902;
      maxKeyFrameDurationMs = ms > 60000 ? 60000u : uint32_t(ms);
      return 0;
    }
    if (!strcmp(key, "ExpectedFrameRate")) {
      int64_t v = 0;
      if (!pv.asNumberScaled(valRef, 1, v) || v <= 0) return -12902;
      fps = v > 120 ? 120u : uint32_t(v);
      return 0;
    }
    if (!strcmp(key, "RealTime")) {
      bool b = false;
      if (!pv.asBool(valRef, b)) return -12902;
      realTime = b;
      return 0;
    }
    if (!strcmp(key, "AllowFrameReordering")) {
      bool b = false;
      if (!pv.asBool(valRef, b)) return -12902;
      // B-frames remain disabled (MAX_B_FRAMES=0); silently accept per VT contract.
      return 0;
    }
    if (!strcmp(key, "AllowTemporalCompression")) {
      bool b = true;
      if (!pv.asBool(valRef, b)) return -12902;
      allowTemporal = b;
      return 0;
    }
    if (!strcmp(key, "PrioritizeEncodingSpeedOverQuality")) {
      bool b = false;
      if (!pv.asBool(valRef, b)) return -12902;
      prioritizeSpeed = b;
      return 0;
    }
    if (!strcmp(key, "EnableUserRefForFacetime") || !strcmp(key, "UseLongTermReference")) {
      bool b = false;
      if (!pv.asBool(valRef, b)) return -12902;
      if (profileLocked) return -12901;
      (key[0] == 'E' ? clientControl : longTerm) = b;
      return 0;
    }
    if (!strcmp(key, "NumberOfTemporalLayers")) {
      int64_t v = 0;
      if (!pv.asInt(valRef, v) || v < 1 || v > 2) return -12902;
      if (profileLocked) return -12901;
      layers = uint32_t(v);
      return 0;
    }
    if (!strcmp(key, "MaxFrameDelayCount")) {
      int64_t v = 0;
      if (!pv.asNumberScaled(valRef, 1, v) || v < -1) return -12902;
      maxFrameDelayCount = v > 64 ? 64 : int32_t(v);
      return 0;
    }
    if (!strcmp(key, "H264EntropyMode")) {
      if (hevc) return -12900;
      char s[32];
      if (!pv.asString(valRef, s, sizeof s)) return -12902;
      if (!strcmp(s, "CAVLC")) { cabacOverride = 0; return 0; }
      if (!strcmp(s, "CABAC")) { cabacOverride = 1; return 0; }
      return -12902;
    }
    if (!strcmp(key, "ColorPrimaries")) {
      if (!pv.asString(valRef, colorPrimaries, sizeof colorPrimaries)) return -12902;
      hasColorPrimaries = true;
      return 0;
    }
    if (!strcmp(key, "TransferFunction")) {
      if (!pv.asString(valRef, transferFunction, sizeof transferFunction)) return -12902;
      hasTransfer = true;
      return 0;
    }
    if (!strcmp(key, "YCbCrMatrix")) {
      if (!pv.asString(valRef, ycbcrMatrix, sizeof ycbcrMatrix)) return -12902;
      hasMatrix = true;
      return 0;
    }
    return -12900; // kVTPropertyNotSupportedErr
  }

  int copyProperty(const char *key, bool started, vtwire::Plist &p, int &outVal) const
  {
    if (!key) return -12900;
    if (!strcmp(key, "UsingHardwareAcceleratedVideoEncoder")) {
      outVal = p.boolean(started);
      return 0;
    }
    if (!strcmp(key, "AllowFrameReordering")) {
      outVal = p.boolean(false);
      return 0;
    }
    if (!strcmp(key, "AllowTemporalCompression")) {
      outVal = p.boolean(allowTemporal);
      return 0;
    }
    if (!strcmp(key, "RealTime")) {
      outVal = p.boolean(realTime);
      return 0;
    }
    if (!strcmp(key, "AverageBitRate")) {
      outVal = p.integer(int64_t(effectiveBitrate()));
      return 0;
    }
    if (!strcmp(key, "ConstantBitRate")) {
      outVal = p.integer(int64_t(constantBitRate));
      return 0;
    }
    if (!strcmp(key, "DataRateLimits")) {
      if (!dataRateLimitBytes || !dataRateLimitMs) return -12900;
      const int items[2] = {
        p.integer(int64_t(dataRateLimitBytes)),
        p.realBits(ieee754FromRatio(dataRateLimitMs, 1000u)),
      };
      outVal = p.array(items, 2);
      return 0;
    }
    if (!strcmp(key, "Quality")) {
      if (qualityMilli < 0) return -12900;
      outVal = p.realBits(ieee754FromRatio(uint64_t(qualityMilli), 1000u));
      return 0;
    }
    if (!strcmp(key, "ExpectedFrameRate")) {
      outVal = p.integer(int64_t(fps));
      return 0;
    }
    if (!strcmp(key, "MaxKeyFrameInterval")) {
      outVal = p.integer(int64_t(maxKeyFrameInterval));
      return 0;
    }
    if (!strcmp(key, "MaxKeyFrameIntervalDuration")) {
      outVal = p.realBits(ieee754FromRatio(maxKeyFrameDurationMs, 1000u));
      return 0;
    }
    if (!strcmp(key, "MaxFrameDelayCount")) {
      outVal = p.integer(int64_t(maxFrameDelayCount));
      return 0;
    }
    if (!strcmp(key, "PrioritizeEncodingSpeedOverQuality")) {
      outVal = p.boolean(prioritizeSpeed);
      return 0;
    }
    if (!strcmp(key, "ColorPrimaries")) {
      if (!hasColorPrimaries) return -12900;
      outVal = p.string(colorPrimaries);
      return 0;
    }
    if (!strcmp(key, "TransferFunction")) {
      if (!hasTransfer) return -12900;
      outVal = p.string(transferFunction);
      return 0;
    }
    if (!strcmp(key, "YCbCrMatrix")) {
      if (!hasMatrix) return -12900;
      outVal = p.string(ycbcrMatrix);
      return 0;
    }
    if (!strcmp(key, "ProfileLevel")) {
      outVal = p.string(profileLevelName);
      return 0;
    }
    if (!strcmp(key, "H264EntropyMode")) {
      if (hevc) return -12900;
      const bool cabac = (hfiProfile > 1) && (cabacOverride != 0);
      outVal = p.string(cabac ? "CABAC" : "CAVLC");
      return 0;
    }
    if (!strcmp(key, "EnableUserRefForFacetime")) {
      outVal = p.boolean(clientControl);
      return 0;
    }
    if (!strcmp(key, "UseLongTermReference")) {
      outVal = p.boolean(longTerm);
      return 0;
    }
    if (!strcmp(key, "NumberOfTemporalLayers")) {
      if (!layers) return -12900;
      outVal = p.integer(int64_t(layers));
      return 0;
    }
    return -12900;
  }
};

// Build encs inventory entry matching macOS 27.3 VTParavirtualizationHostCopyEncoderListReply:
// VTCodecType is the 32-bit FourCC integer ('avc1' or 'hvc1'), not a string array.
inline int inventoryEntry(vtwire::Plist &p, bool hevc = false)
{
  const int keys[5] = {
    p.string("CMClassImplementationID"),
    p.string("CMClassImplementationName"),
    p.string("VTCodecName"),
    p.string("VTCodecType"),
    p.string("VTRating"),
  };
  const int vals[5] = {
    p.string(hevc ? kHevcEncoderId : kAvcEncoderId),
    p.string(hevc ? kHevcEncoderName : kAvcEncoderName),
    p.string(hevc ? "HEVC" : "H.264"),
    p.integer(int64_t(vtwire::cc(hevc ? "hvc1" : "avc1"))),
    p.integer(400),
  };
  return p.dict(keys, vals, 5);
}

// Build esup supported-property dictionary (reuses shared metadata dicts to stay compact).
// VideoToolbox refuses a property that is not in it without asking the encoder.
inline int supportedProperties(vtwire::Plist &p, bool hevc = false)
{
  const int kPT = p.string("PropertyType"), kRW = p.string("ReadWriteStatus");
  const int vRO = p.string("ReadOnly"), vRW = p.string("ReadWrite");
  const int vBool = p.string("Boolean"), vNum = p.string("Number");

  auto mk = [&](int pt, int rw) {
    const int ks[2] = {kPT, kRW}, vs[2] = {pt, rw};
    return p.dict(ks, vs, 2);
  };
  const int dBoolRO = mk(vBool, vRO);
  const int dBoolRW = mk(vBool, vRW);
  const int dNumRW = mk(vNum, vRW);
  const int dAnyRW = p.dict(&kRW, &vRW, 1);

  // Exact macOS SDK VTCompressionProperties.h kVTProfileLevel_* values supported by this encoder.
  static const char *const kHevcSdkLevels[] = {
    "HEVC_Main_AutoLevel",
    "HEVC_Main10_AutoLevel",
  };
  static const char *const kH264SdkLevels[] = {
    "H264_Baseline_1_3", "H264_Baseline_3_0", "H264_Baseline_3_1", "H264_Baseline_3_2",
    "H264_Baseline_4_0", "H264_Baseline_4_1", "H264_Baseline_4_2", "H264_Baseline_5_0",
    "H264_Baseline_5_1", "H264_Baseline_5_2", "H264_Baseline_AutoLevel",
    "H264_ConstrainedBaseline_AutoLevel",
    "H264_Main_3_0", "H264_Main_3_1", "H264_Main_3_2", "H264_Main_4_0",
    "H264_Main_4_1", "H264_Main_4_2", "H264_Main_5_0", "H264_Main_5_1",
    "H264_Main_5_2", "H264_Main_AutoLevel",
    "H264_High_3_0", "H264_High_3_1", "H264_High_3_2", "H264_High_4_0",
    "H264_High_4_1", "H264_High_4_2", "H264_High_5_0", "H264_High_5_1",
    "H264_High_5_2", "H264_High_AutoLevel",
    "H264_ConstrainedHigh_AutoLevel",
  };
  const char *const *lvlList = hevc ? kHevcSdkLevels : kH264SdkLevels;
  const unsigned plCount = hevc ? unsigned(sizeof(kHevcSdkLevels) / sizeof(kHevcSdkLevels[0]))
                                : unsigned(sizeof(kH264SdkLevels) / sizeof(kH264SdkLevels[0]));
  int plItems[33] = {};
  for (unsigned i = 0; i < plCount; ++i) plItems[i] = p.string(lvlList[i]);
  const int plKeys[3] = {kPT, kRW, p.string("SupportedValueList")};
  const int plVals[3] = {p.string("Enumeration"), vRW, p.array(plItems, plCount)};
  const int dProfileEnumRW = p.dict(plKeys, plVals, 3);

  const int keys[] = {
    p.string("UsingHardwareAcceleratedVideoEncoder"),
    p.string("ProfileLevel"),
    p.string("AverageBitRate"),
    p.string("ConstantBitRate"),
    p.string("DataRateLimits"),
    p.string("Quality"),
    p.string("MaxKeyFrameInterval"),
    p.string("MaxKeyFrameIntervalDuration"),
    p.string("ExpectedFrameRate"),
    p.string("RealTime"),
    p.string("AllowFrameReordering"),
    p.string("AllowTemporalCompression"),
    p.string("ColorPrimaries"),
    p.string("TransferFunction"),
    p.string("YCbCrMatrix"),
    p.string("MaxFrameDelayCount"),
    p.string("PrioritizeEncodingSpeedOverQuality"),
    p.string("EnableUserRefForFacetime"),
    p.string("UseLongTermReference"),
    p.string("NumberOfTemporalLayers"),
    p.string("H264EntropyMode"),
  };
  const int vals[] = {
    dBoolRO, dProfileEnumRW, dNumRW, dNumRW, dAnyRW, dNumRW,
    dNumRW, dNumRW, dNumRW, dBoolRW, dBoolRW, dBoolRW,
    dAnyRW, dAnyRW, dAnyRW, dNumRW, dBoolRW,
    dBoolRW, dBoolRW, dNumRW, dAnyRW,
  };
  static_assert(sizeof keys == sizeof vals, "one descriptor for each key");
  return p.dict(keys, vals, sizeof keys / sizeof keys[0] - (hevc ? 1 : 0));
}

// Build Epba source CVPixelBuffer attributes (8-bit NV12 420v/420f + HEVC 10-bit P010 x420/xf20).
// Omit PlaneAlignment and keep BytesPerRowAlignment=16 (H.264 macroblock / 16-byte SIMD row
// alignment) because copyPlaneRows() reads arbitrary linear plane offsets/strides directly into
// the HFI RAW slot; advertising PlaneAlignment=4096 forces VideoToolbox to copy every standard
// macOS IOSurface (offset 0x200) on the CPU via VTPixelTransferSession.
inline int pixelBufferAttributes(vtwire::Plist &p, uint32_t w, uint32_t h, bool hevc = false)
{
  int fmts[4] = {};
  unsigned nFmt = 0;
  fmts[nFmt++] = p.integer(int64_t(vtwire::cc("420v")));
  fmts[nFmt++] = p.integer(int64_t(vtwire::cc("420f")));
  if (hevc) {
    fmts[nFmt++] = p.integer(int64_t(vtwire::cc("x420")));
    fmts[nFmt++] = p.integer(int64_t(vtwire::cc("xf20")));
  }
  const int keys[] = {
    p.string("Width"),
    p.string("Height"),
    p.string("PixelFormatType"),
    p.string("BytesPerRowAlignment"),
    p.string("IOSurfaceProperties"),
  };
  const int vals[] = {
    p.integer(int64_t(w)),
    p.integer(int64_t(h)),
    p.array(fmts, nFmt),
    p.integer(16),
    p.dict(nullptr, nullptr, 0),
  };
  return p.dict(keys, vals, 5);
}

// -----------------------------------------------------------------------------
// Annex-B to AVCC converter and ISO/IEC 14496-15 avcC builder.
// -----------------------------------------------------------------------------
struct AvcParamSets {
  uint8_t sps[kMaxSpsPps] = {};
  uint8_t pps[kMaxSpsPps] = {};
  uint32_t spsLen = 0, ppsLen = 0;
  bool valid() const { return spsLen >= 4 && ppsLen >= 2; }
};

inline uint32_t buildAvcC(const AvcParamSets &ps, uint8_t *out, uint32_t cap)
{
  if (!ps.valid() || !out) return 0;
  const uint8_t profile = ps.sps[1], compat = ps.sps[2], level = ps.sps[3];
  const bool highExt = (profile == 100 || profile == 110 || profile == 122 || profile == 144);
  const uint32_t need = 11u + ps.spsLen + ps.ppsLen + (highExt ? 4u : 0u);
  if (need > cap) return 0;

  uint32_t at = 0;
  out[at++] = 1;           // configurationVersion
  out[at++] = profile;     // AVCProfileIndication
  out[at++] = compat;      // profile_compatibility
  out[at++] = level;       // AVCLevelIndication
  out[at++] = 0xff;        // lengthSizeMinusOne = 3 (4-byte AVCC lengths)
  out[at++] = 0xe1;        // numOfSequenceParameterSets = 1
  out[at++] = uint8_t(ps.spsLen >> 8);
  out[at++] = uint8_t(ps.spsLen & 0xff);
  memcpy(out + at, ps.sps, ps.spsLen);
  at += ps.spsLen;
  out[at++] = 1;           // numOfPictureParameterSets = 1
  out[at++] = uint8_t(ps.ppsLen >> 8);
  out[at++] = uint8_t(ps.ppsLen & 0xff);
  memcpy(out + at, ps.pps, ps.ppsLen);
  at += ps.ppsLen;
  if (highExt) {
    // 4:2:0 8-bit High profile suffix (ISO/IEC 14496-15 §5.2.4.1.1).
    out[at++] = 0xfd; // reserved(6)=111111 + chroma_format=1 (4:2:0)
    out[at++] = 0xf8; // reserved(5)=11111 + bit_depth_luma_minus8=0
    out[at++] = 0xf8; // reserved(5)=11111 + bit_depth_chroma_minus8=0
    out[at++] = 0x00; // numOfSequenceParameterSetExt=0
  }
  return at;
}

// Single-pass Annex-B scanner: extracts SPS(7)/PPS(8), drops AUD(9)/Filler(12),
// rewrites VCL(1,5) and SEI(6) into 4-byte big-endian AVCC length-prefixed NALUs.
inline bool convertAnnexBToAvcc(const uint8_t *in, uint32_t inLen,
                                uint8_t *avccOut, uint32_t avccCap, uint32_t &avccLen,
                                AvcParamSets &ps, bool &isSync, bool &psUpdated)
{
  avccLen = 0;
  isSync = false;
  psUpdated = false;
  if (!in || inLen < 4 || !avccOut) return false;

  auto findStart = [&](uint32_t from, uint32_t &scLen) -> uint32_t {
    for (uint32_t i = from; i + 2 < inLen; ++i) {
      if (in[i] == 0 && in[i + 1] == 0) {
        if (in[i + 2] == 1) { scLen = 3; return i; }
        if (i + 3 < inLen && in[i + 2] == 0 && in[i + 3] == 1) { scLen = 4; return i; }
      }
    }
    scLen = 0;
    return inLen;
  };

  uint32_t scLen = 0;
  uint32_t pos = findStart(0, scLen);
  if (pos >= inLen) return false;

  bool hasVcl = false;
  while (pos < inLen) {
    const uint32_t nalStart = pos + scLen;
    uint32_t nextScLen = 0;
    const uint32_t nextPos = findStart(nalStart, nextScLen);
    uint32_t nalEnd = nextPos;
    while (nalEnd > nalStart && in[nalEnd - 1] == 0) --nalEnd;

    if (nalEnd > nalStart) {
      const uint32_t len = nalEnd - nalStart;
      const uint8_t hdr = in[nalStart];
      if (hdr & 0x80u) return false; // forbidden_zero_bit must be 0
      const uint8_t nalType = hdr & 0x1fu;
      if (nalType == 7) {
        if (len < 4 || len > kMaxSpsPps) return false;
        if (ps.spsLen != len || memcmp(ps.sps, in + nalStart, len) != 0) {
          memcpy(ps.sps, in + nalStart, len);
          ps.spsLen = len;
          psUpdated = true;
        }
      } else if (nalType == 8) {
        if (len < 2 || len > kMaxSpsPps) return false;
        if (ps.ppsLen != len || memcmp(ps.pps, in + nalStart, len) != 0) {
          memcpy(ps.pps, in + nalStart, len);
          ps.ppsLen = len;
          psUpdated = true;
        }
      } else if (nalType == 9 || nalType == 12) {
        // Drop AUD and Filler NALUs per ISO BMFF avc1 convention.
      } else if (nalType == 1 || nalType == 5 || nalType == 6) {
        if (nalType == 5) { isSync = true; hasVcl = true; }
        else if (nalType == 1) { hasVcl = true; }
        if (len + 4 > avccCap - avccLen) return false;
        vtwire::put32(avccOut + avccLen, len);
        memcpy(avccOut + avccLen + 4, in + nalStart, len);
        avccLen += len + 4;
      }
    }
    pos = nextPos;
    scLen = nextScLen;
  }
  return hasVcl && avccLen > 0;
}

// -----------------------------------------------------------------------------
// Annex-B to HVCC converter and ISO/IEC 14496-15 hvcC builder.
// -----------------------------------------------------------------------------
struct HevcParamSets {
  uint8_t vps[kMaxSpsPps] = {};
  uint8_t sps[kMaxSpsPps] = {};
  uint8_t pps[kMaxSpsPps] = {};
  uint32_t vpsLen = 0, spsLen = 0, ppsLen = 0;
  bool valid() const { return vpsLen >= 4 && spsLen >= 16 && ppsLen >= 2; }
};

inline uint32_t buildHvcC(const HevcParamSets &ps, uint8_t *out, uint32_t cap)
{
  if (!ps.valid() || !out) return 0;
  const uint32_t need = 23u + 15u + ps.vpsLen + ps.spsLen + ps.ppsLen;
  if (need > cap) return 0;

  // Minimal EBSP bitstream reader for HEVC SPS header (ISO/IEC 23008-2 §7.3.2.2.1).
  struct EbspBits {
    const uint8_t *p; uint32_t n, byte = 0, bit = 0, zeros = 0; bool good = true;
    uint32_t read(unsigned count)
    {
      if (!good || count > 32) { good = false; return 0; }
      uint32_t v = 0;
      for (unsigned i = 0; i < count; ++i) {
        if (!bit && byte < n && zeros >= 2 && p[byte] == 3) { ++byte; zeros = 0; }
        if (byte >= n) { good = false; return 0; }
        v = (v << 1) | ((p[byte] >> (7 - bit)) & 1u);
        if (++bit == 8) { zeros = p[byte] ? 0 : zeros + 1; ++byte; bit = 0; }
      }
      return v;
    }
    uint32_t ue()
    {
      unsigned z = 0;
      while (good && !read(1)) if (++z > 31) { good = false; return 0; }
      return good ? ((1u << z) - 1u) + read(z) : 0;
    }
  } b{ps.sps + 2, ps.spsLen - 2};

  (void)b.read(4); // sps_video_parameter_set_id
  const uint32_t maxSubMinus1 = b.read(3);
  const uint32_t numTemporalLayers = maxSubMinus1 + 1;
  const uint32_t temporalNested = b.read(1);
  if (maxSubMinus1 > 6) return 0;

  const uint32_t profileSpace = b.read(2), tierFlag = b.read(1), profileIdc = b.read(5);
  const uint32_t compat = b.read(32);
  const uint32_t cHi = b.read(16), cLo = b.read(32);
  const uint32_t levelIdc = b.read(8);
  bool subProf[7] = {}, subLvl[7] = {};
  for (uint32_t i = 0; i < maxSubMinus1; ++i) { subProf[i] = b.read(1); subLvl[i] = b.read(1); }
  if (maxSubMinus1 > 0) for (uint32_t i = maxSubMinus1; i < 8; ++i) (void)b.read(2);
  for (uint32_t i = 0; i < maxSubMinus1; ++i) {
    if (subProf[i]) { (void)b.read(32); (void)b.read(32); (void)b.read(24); }
    if (subLvl[i]) (void)b.read(8);
  }
  (void)b.ue(); // sps_seq_parameter_set_id
  const uint32_t chromaFmt = b.ue();
  if (chromaFmt > 3) return 0;
  if (chromaFmt == 3) (void)b.read(1);
  (void)b.ue(); (void)b.ue(); // pic_width / pic_height
  if (b.read(1)) { (void)b.ue(); (void)b.ue(); (void)b.ue(); (void)b.ue(); }
  const uint32_t bdLuma = b.ue(), bdChroma = b.ue();
  if (!b.good || bdLuma > 6 || bdChroma > 6) return 0;

  uint32_t at = 0;
  out[at++] = 1; // configurationVersion
  out[at++] = uint8_t((profileSpace << 6) | (tierFlag << 5) | (profileIdc & 0x1fu));
  vtwire::put32(out + at, compat); at += 4;
  out[at++] = uint8_t(cHi >> 8); out[at++] = uint8_t(cHi & 0xffu);
  vtwire::put32(out + at, cLo); at += 4;
  out[at++] = uint8_t(levelIdc);
  out[at++] = 0xf0; out[at++] = 0x00; // min_spatial_segmentation_idc = 0
  out[at++] = 0xfc;                   // parallelismType = 0
  out[at++] = uint8_t(0xfcu | (chromaFmt & 3u));
  out[at++] = uint8_t(0xf8u | (bdLuma & 7u));
  out[at++] = uint8_t(0xf8u | (bdChroma & 7u));
  out[at++] = 0; out[at++] = 0;       // avgFrameRate = 0
  out[at++] = uint8_t(((numTemporalLayers & 7u) << 3) | (temporalNested ? 4u : 0u) | 3u);
  out[at++] = 3;                      // numOfArrays (VPS, SPS, PPS)

  const struct { uint8_t type; const uint8_t *data; uint32_t len; } arrays[3] = {
    {32, ps.vps, ps.vpsLen}, {33, ps.sps, ps.spsLen}, {34, ps.pps, ps.ppsLen},
  };
  for (const auto &a : arrays) {
    out[at++] = uint8_t(0x80u | a.type);
    out[at++] = 0; out[at++] = 1;
    out[at++] = uint8_t(a.len >> 8); out[at++] = uint8_t(a.len & 0xffu);
    memcpy(out + at, a.data, a.len);
    at += a.len;
  }
  return at;
}

// Single-pass HEVC Annex-B scanner: extracts VPS(32)/SPS(33)/PPS(34), drops AUD(35)/Filler(38),
// rewrites VCL(0..31) and SEI(39,40) into 4-byte big-endian HVCC length-prefixed NALUs.
inline bool convertHevcAnnexBToHvcc(const uint8_t *in, uint32_t inLen,
                                    uint8_t *hvccOut, uint32_t hvccCap, uint32_t &hvccLen,
                                    HevcParamSets &ps, bool &isSync, bool &psUpdated)
{
  hvccLen = 0; isSync = false; psUpdated = false;
  if (!in || inLen < 5 || !hvccOut) return false;

  auto findStart = [&](uint32_t from, uint32_t &scLen) -> uint32_t {
    for (uint32_t i = from; i + 2 < inLen; ++i) {
      if (in[i] == 0 && in[i + 1] == 0) {
        if (in[i + 2] == 1) { scLen = 3; return i; }
        if (i + 3 < inLen && in[i + 2] == 0 && in[i + 3] == 1) { scLen = 4; return i; }
      }
    }
    scLen = 0; return inLen;
  };

  uint32_t scLen = 0, pos = findStart(0, scLen);
  if (pos >= inLen) return false;

  bool hasVcl = false;
  auto storePs = [&](uint8_t *dst, uint32_t &dstLen, const uint8_t *src, uint32_t len, uint32_t minLen) -> bool {
    if (len < minLen || len > kMaxSpsPps) return false;
    if (dstLen != len || memcmp(dst, src, len) != 0) { memcpy(dst, src, len); dstLen = len; psUpdated = true; }
    return true;
  };
  while (pos < inLen) {
    const uint32_t nalStart = pos + scLen;
    uint32_t nextScLen = 0;
    const uint32_t nextPos = findStart(nalStart, nextScLen);
    uint32_t nalEnd = nextPos;
    while (nalEnd > nalStart && in[nalEnd - 1] == 0) --nalEnd;

    if (nalEnd > nalStart) {
      const uint32_t len = nalEnd - nalStart;
      if (len < 2 || (in[nalStart] & 0x81u)) return false; // forbidden_zero_bit / layer MSB
      const uint8_t nalType = (in[nalStart] >> 1) & 0x3fu;
      if (nalType == 32) { if (!storePs(ps.vps, ps.vpsLen, in + nalStart, len, 4)) return false; }
      else if (nalType == 33) { if (!storePs(ps.sps, ps.spsLen, in + nalStart, len, 16)) return false; }
      else if (nalType == 34) { if (!storePs(ps.pps, ps.ppsLen, in + nalStart, len, 2)) return false; }
      else if (nalType == 35 || nalType == 38) {
        // Drop AUD and Filler Data NALUs per ISO BMFF hvc1 convention.
      } else if (nalType <= 31 || nalType == 39 || nalType == 40) {
        if (nalType <= 31) hasVcl = true;
        if (nalType == 19 || nalType == 20 || nalType == 21) isSync = true; // IDR_W_RADL / IDR_N_LP / CRA
        if (len + 4 > hvccCap - hvccLen) return false;
        vtwire::put32(hvccOut + hvccLen, len);
        memcpy(hvccOut + hvccLen + 4, in + nalStart, len);
        hvccLen += len + 4;
      }
    }
    pos = nextPos; scLen = nextScLen;
  }
  return hasVcl && hvccLen > 0;
}

// -----------------------------------------------------------------------------
// macOS 27.3 paravirtualized =sbf (sbuf) serializer and 16 KiB Eemt emitter.
// -----------------------------------------------------------------------------
struct AtomBuf {
  uint8_t *buf = nullptr;
  uint32_t cap = 0, len = 0;
  bool good = true;

  void bytes(const void *src, uint32_t n)
  {
    if (!good || n > cap - len) { good = false; return; }
    if (n) memcpy(buf + len, src, n);
    len += n;
  }
  uint32_t beginAtom(uint32_t type)
  {
    const uint32_t start = len;
    uint8_t h[8];
    vtwire::put32(h, 8);
    vtwire::put32(h + 4, type);
    bytes(h, 8);
    return start;
  }
  void endAtom(uint32_t start)
  {
    if (good) vtwire::put32(buf + start, len - start);
  }
  void atom(uint32_t type, const void *src, uint32_t n)
  {
    const uint32_t s = beginAtom(type);
    bytes(src, n);
    endAtom(s);
  }
  void idxKey(uint16_t idx)
  {
    const uint8_t b[2] = {uint8_t(idx & 0xffu), uint8_t(idx >> 8)};
    atom(vtwire::cc("idxk"), b, 2);
  }
  // Zero-stack single-object bplist00 emitters matching vtwire::Plist::write() byte-for-byte
  // (avoids 9.2 KiB vtwire::Plist locals on XNU's 16 KiB ARM64 kernel stack).
  void writeScalarBplistTrailer(uint32_t bplistStart)
  {
    if (!good) return;
    const uint32_t table = len - bplistStart;
    if (table > 0xffffu) { good = false; return; }
    const uint8_t off[2] = {0x00, 0x08};
    bytes(off, sizeof off);
    uint8_t trailer[32] = {};
    trailer[6] = 2;
    trailer[7] = 1;
    vtwire::put64(trailer + 8, 1);
    vtwire::put64(trailer + 16, 0);
    vtwire::put64(trailer + 24, table);
    bytes(trailer, sizeof trailer);
  }
  void writeBplistMarker(uint8_t high, uint32_t count)
  {
    if (count < 15u) {
      const uint8_t m = uint8_t(high | count);
      bytes(&m, 1);
    } else if (count < 256u) {
      const uint8_t m[3] = {uint8_t(high | 0x0fu), 0x10u, uint8_t(count)};
      bytes(m, sizeof m);
    } else if (count <= 0xffffu) {
      const uint8_t m[4] = {uint8_t(high | 0x0fu), 0x11u, uint8_t(count >> 8), uint8_t(count)};
      bytes(m, sizeof m);
    } else {
      good = false;
    }
  }
  void boolPlistAtom(uint32_t type, bool val)
  {
    const uint32_t s = beginAtom(type);
    const uint32_t bp = len;
    const uint8_t hdr[9] = {'b', 'p', 'l', 'i', 's', 't', '0', '0', uint8_t(val ? 0x09u : 0x08u)};
    bytes(hdr, sizeof hdr);
    writeScalarBplistTrailer(bp);
    endAtom(s);
  }
  void numberPlistAtom(int64_t val)
  {
    const uint32_t s = beginAtom(vtwire::cc("nmbv"));
    const uint32_t bp = len;
    bytes("bplist00\x13", 9);
    uint8_t be[8];
    for (unsigned i = 0; i < 8; ++i) be[i] = uint8_t(uint64_t(val) >> (56 - 8 * i));
    bytes(be, sizeof be);
    writeScalarBplistTrailer(bp);
    endAtom(s);
  }
  uint32_t beginNamed(const char *key)
  {
    const uint32_t s = beginAtom(vtwire::cc("keyv"));
    stringPlistAtom(vtwire::cc("strk"), key);
    return s;
  }
  void namedNumber(const char *key, int64_t val)
  {
    const uint32_t s = beginNamed(key);
    numberPlistAtom(val);
    endAtom(s);
  }
  void stringPlistAtom(uint32_t type, const char *str)
  {
    if (!str) { good = false; return; }
    const uint32_t n = uint32_t(strlen(str));
    const uint32_t s = beginAtom(type);
    const uint32_t bp = len;
    bytes("bplist00", 8);
    writeBplistMarker(0x50u, n);
    bytes(str, n);
    writeScalarBplistTrailer(bp);
    endAtom(s);
  }
  void dataPlistAtom(uint32_t type, const uint8_t *src, uint32_t n)
  {
    if (!src && n) { good = false; return; }
    const uint32_t s = beginAtom(type);
    const uint32_t bp = len;
    bytes("bplist00", 8);
    writeBplistMarker(0x40u, n);
    bytes(src, n);
    writeScalarBplistTrailer(bp);
    endAtom(s);
  }
};

// kVTSampleAttachment_GetDPB, without which the low-latency rate control drops the sample. It finds the pictures of its
// own list here by number and type, reads one more than NumberOfReferenceFrames (the coded picture itself), and needs
// the three dictionaries to exist, which describe data and buffers that stay in the firmware. VideoToolbox's reader
// refuses a sample with an empty dictionary (-12893), so each says so in one entry: no data, and no surface.
inline void writePictures(AtomBuf &ab, const PictureReport &r)
{
  using vtwire::cc;
  const uint32_t entry = ab.beginNamed("DecodedPictureBuffer"), dict = ab.beginAtom(cc("dict"));
  const uint32_t frames = ab.beginNamed("DPBReferenceFrames"), aray = ab.beginAtom(cc("aray"));
  for (uint32_t i = 0; i < r.count; ++i) {
    const CodedPicture &p = r.picture[i];
    const uint32_t d = ab.beginAtom(cc("dict"));
    ab.namedNumber("FrameNumber", p.number);
    ab.namedNumber("ReferenceType", p.longTerm ? 2 : p.reference ? 1 : 0);
    static const char *const kNone[][2] = {{"SWRCMetaData", "Reserved"}, {"OriginalBuffer", "IOSurfaceID"},
                                           {"RVRABuffer", "IOSurfaceID"}};
    for (const auto &k : kNone) {
      const uint32_t s = ab.beginNamed(k[0]), none = ab.beginAtom(cc("dict"));
      ab.namedNumber(k[1], 0);
      ab.endAtom(none);
      ab.endAtom(s);
    }
    ab.endAtom(d);
  }
  ab.endAtom(aray);
  ab.endAtom(frames);
  ab.namedNumber("NumberOfReferenceFrames", r.count - 1);
  ab.endAtom(dict);
  ab.endAtom(entry);
}

// Serialize a single encoded H.264/HEVC sample into macOS 27.3 paravirtualized sbuf wire bytes.
// Indexed keys match macOS 27.3 VTParavirtualization: 0=NotSync, 4=DependsOnOthers,
// 49=SampleDescriptionExtensionAtoms, 52=FormatName, 105=avcC, 112=hvcC.
inline uint32_t serializeSampleBuffer(const uint8_t *avcc, uint32_t avccLen,
                                      const uint8_t *avcC, uint32_t avcCLen,
                                      uint32_t width, uint32_t height,
                                      const vtwire::Time &pts, const vtwire::Time &dur,
                                      bool isSync, bool includeFormatDesc,
                                      const EncSettings *colorSettings,
                                      uint8_t *out, uint32_t outCap,
                                      bool hevc = false, const PictureReport *pictures = nullptr)
{
  if (!avcc || !avccLen || !out) return 0;
  AtomBuf ab{out, outCap, 0, true};
  const uint32_t sbuf = ab.beginAtom(vtwire::cc("sbuf"));

  // CoreMedia CMTime inside sbuf atoms uses native little-endian struct layout (24 bytes).
  struct LeTime { int64_t val; int32_t scale; uint32_t flags; int64_t epoch; };
  static_assert(sizeof(LeTime) == 24, "CMTime layout");
  const LeTime lePts = {pts.value, pts.timescale, pts.flags, pts.epoch};
  const LeTime leDur = {dur.value, dur.timescale, dur.flags, dur.epoch};
  const LeTime stia[3] = {leDur, lePts, lePts}; // B-frames disabled: dts == pts
  ab.atom(vtwire::cc("opts"), &lePts, sizeof lePts);
  ab.atom(vtwire::cc("stia"), stia, sizeof stia);
  ab.atom(vtwire::cc("sdat"), avcc, avccLen);
  const uint32_t nsmp = 1;
  ab.atom(vtwire::cc("nsmp"), &nsmp, 4);
  ab.atom(vtwire::cc("ssiz"), &avccLen, 4);

  if (includeFormatDesc && avcC && avcCLen) {
    const uint32_t fdsc = ab.beginAtom(vtwire::cc("fdsc"));
    const uint32_t mdia = vtwire::cc("vide"), codc = vtwire::cc(hevc ? "hvc1" : "avc1");
    const uint32_t vdim[2] = {width, height};
    ab.atom(vtwire::cc("mdia"), &mdia, 4);
    ab.atom(vtwire::cc("vdim"), vdim, 8);
    ab.atom(vtwire::cc("codc"), &codc, 4);

    const uint32_t extn = ab.beginAtom(vtwire::cc("extn"));
    const uint32_t dict = ab.beginAtom(vtwire::cc("dict"));
    {
      // idxk(49) = SampleDescriptionExtensionAtoms -> { idxk(105=avcC / 112=hvcC) : datv }
      const uint32_t kv = ab.beginAtom(vtwire::cc("keyv"));
      ab.idxKey(49);
      const uint32_t innerDict = ab.beginAtom(vtwire::cc("dict"));
      const uint32_t innerKv = ab.beginAtom(vtwire::cc("keyv"));
      ab.idxKey(hevc ? 112 : 105);
      ab.dataPlistAtom(vtwire::cc("datv"), avcC, avcCLen);
      ab.endAtom(innerKv);
      ab.endAtom(innerDict);
      ab.endAtom(kv);
    }
    {
      // idxk(52) = FormatName -> "H.264" / "HEVC"
      const uint32_t kv = ab.beginAtom(vtwire::cc("keyv"));
      ab.idxKey(52);
      ab.stringPlistAtom(vtwire::cc("strk"), hevc ? "HEVC" : "H.264");
      ab.endAtom(kv);
    }
    if (colorSettings) {
      auto addStrProp = [&](const char *k, const char *v) {
        const uint32_t kv = ab.beginAtom(vtwire::cc("keyv"));
        ab.stringPlistAtom(vtwire::cc("strk"), k);
        ab.stringPlistAtom(vtwire::cc("strk"), v);
        ab.endAtom(kv);
      };
      if (colorSettings->hasColorPrimaries) addStrProp("CVImageBufferColorPrimaries", colorSettings->colorPrimaries);
      if (colorSettings->hasTransfer) addStrProp("CVImageBufferTransferFunction", colorSettings->transferFunction);
      if (colorSettings->hasMatrix) addStrProp("CVImageBufferYCbCrMatrix", colorSettings->ycbcrMatrix);
    }
    ab.endAtom(dict);
    ab.endAtom(extn);
    ab.endAtom(fdsc);
  }

  // sary -> aray -> dict: DependsOnOthers (idx 4), NotSync (idx 0).
  {
    const uint32_t sary = ab.beginAtom(vtwire::cc("sary"));
    const uint32_t aray = ab.beginAtom(vtwire::cc("aray"));
    const uint32_t dict = ab.beginAtom(vtwire::cc("dict"));
    auto addBoolAtt = [&](uint16_t idx, bool val) {
      const uint32_t kv = ab.beginAtom(vtwire::cc("keyv"));
      ab.idxKey(idx);
      ab.boolPlistAtom(vtwire::cc("bulv"), val);
      ab.endAtom(kv);
    };
    if (isSync) {
      addBoolAtt(4, false); // DependsOnOthers = false
    } else {
      addBoolAtt(0, true);  // NotSync = true
      addBoolAtt(4, true);  // DependsOnOthers = true
    }
    if (pictures && pictures->count) writePictures(ab, *pictures);
    ab.endAtom(dict);
    ab.endAtom(aray);
    ab.endAtom(sary);
  }

  ab.endAtom(sbuf);
  return ab.good ? ab.len : 0;
}

// Build Efds host->guest message requesting a Guest CMVideoFormatDescription for avcC/hvcC.
// Caller supplies a heap-allocated vtwire::Plist so kernel workers stay well under 16 KiB stack.
inline uint32_t buildEfdsMessage(vtwire::Plist &p,
                                 const uint8_t sessionUuid[16], uint64_t reqId,
                                 uint32_t width, uint32_t height,
                                 const uint8_t *avcC, uint32_t avcCLen,
                                 const EncSettings &settings,
                                 uint8_t *out, uint32_t outCap,
                                 bool hevc = false)
{
  const int avcKey = p.string(hevc ? "hvcC" : "avcC"), avcVal = p.data(avcC, avcCLen);
  const int extAtoms = p.dict(&avcKey, &avcVal, 1);

  int keys[5] = {}, vals[5] = {};
  unsigned count = 0;
  keys[count] = p.string("FormatName");
  vals[count++] = p.string(hevc ? "HEVC" : "H.264");
  keys[count] = p.string("SampleDescriptionExtensionAtoms");
  vals[count++] = extAtoms;
  if (settings.hasColorPrimaries) {
    keys[count] = p.string("CVImageBufferColorPrimaries");
    vals[count++] = p.string(settings.colorPrimaries);
  }
  if (settings.hasTransfer) {
    keys[count] = p.string("CVImageBufferTransferFunction");
    vals[count++] = p.string(settings.transferFunction);
  }
  if (settings.hasMatrix) {
    keys[count] = p.string("CVImageBufferYCbCrMatrix");
    vals[count++] = p.string(settings.ycbcrMatrix);
  }
  const int extDict = p.dict(keys, vals, count);

  vtwire::Writer w(out, outCap);
  w.header(vtwire::cc("Efds"), vtwire::FlagHostRequest, sessionUuid, reqId);
  w.s32(vtwire::cc(",cod"), int32_t(vtwire::cc(hevc ? "hvc1" : "avc1")));
  w.s32(vtwire::cc(",wdt"), int32_t(width));
  w.s32(vtwire::cc(",hgt"), int32_t(height));
  w.plist(vtwire::cc(",ext"), p, extDict);
  return w.ok() ? w.size() : 0;
}

// Emit an Eemt message, automatically fragmenting into <= 16 KiB (0x4000) chunks when sbuf
// exceeds a single message (matching macOS 27.3 VTParavirtualizationHostEncoderSession).
// Non-final chunks use flags=FlagFragment (0x10), req=0; final chunk uses flags=FlagHostRequest (0x02), req=reqId.
template <class SendFn>
bool emitEemt(const uint8_t sessionUuid[16], uint64_t reqId, int64_t frameToken,
              int32_t err, uint32_t encodeFlags, const uint8_t *inputUuid,
              const uint8_t *sbuf, uint32_t sbufLen, uint8_t chunkBuf[kEemtChunkLimit],
              SendFn sendChunk)
{
  // Error-only or dropped-frame Eemt (no sbuf).
  if (!sbuf || !sbufLen) {
    vtwire::Writer w(chunkBuf, kEemtChunkLimit);
    w.header(vtwire::cc("Eemt"), vtwire::FlagHostRequest, sessionUuid, reqId);
    w.s64(vtwire::cc(",frm"), frameToken);
    w.s32(vtwire::cc(",err"), err);
    w.u32(vtwire::cc(",efl"), encodeFlags);
    if (inputUuid) w.uuid(vtwire::cc(",uui"), inputUuid);
    return w.ok() && sendChunk(chunkBuf, w.size(), true);
  }

  // First chunk overhead: 48(vtpv) + 24(,frm) + 20(,err) + 20(,efl) + (32 if ,uui) + 16(,sbf para header).
  const uint32_t firstMeta = vtwire::HeaderBytes + 24 + 20 + 20 + (inputUuid ? 32u : 0u) + 16;
  const uint32_t firstMax = kEemtChunkLimit - firstMeta;
  const uint32_t contMax = kEemtChunkLimit - (vtwire::HeaderBytes + 16);

  uint32_t off = 0;
  bool first = true;
  while (off < sbufLen) {
    const uint32_t maxSlice = first ? firstMax : contMax;
    const uint32_t rem = sbufLen - off;
    const uint32_t slice = rem < maxSlice ? rem : maxSlice;
    const bool finalChunk = (off + slice) == sbufLen;
    vtwire::Writer w(chunkBuf, kEemtChunkLimit);
    w.header(vtwire::cc("Eemt"),
             finalChunk ? vtwire::FlagHostRequest : vtwire::FlagFragment,
             sessionUuid, finalChunk ? reqId : 0);
    if (first) {
      w.s64(vtwire::cc(",frm"), frameToken);
      w.s32(vtwire::cc(",err"), err);
      w.u32(vtwire::cc(",efl"), encodeFlags);
      if (inputUuid) w.uuid(vtwire::cc(",uui"), inputUuid);
    }
    w.raw(vtwire::cc(",sbf"), vtwire::cc("=sbf"), sbuf + off, slice);
    if (!w.ok() || !sendChunk(chunkBuf, w.size(), finalChunk)) return false;
    off += slice;
    first = false;
  }
  return true;
}

// Validate an incoming NV12 (420v/420f) or 10-bit P010 (x420/xf20) IOSurface for encoding.
// Delegates layout, padding, alignment, and plane-non-overlap checks to vtcontract::surface()
// while enforcing the encoder's active-frame dimension envelope.
inline bool validEncodeSurface(const vtcontract::Surface &s, uint32_t width, uint32_t height, uint32_t bitDepth = 8)
{
  return session::EncGeometry::supports(width, height, bitDepth) && vtcontract::surface(s, width, height, s.format);
}

inline void copyPlaneRows(uint8_t *dst, uint32_t dstStride, const uint8_t *src, uint64_t srcStride,
                          uint32_t width, uint32_t rows, bool src10, bool dst10)
{
  for (uint32_t y = 0; y < rows; ++y) {
    uint8_t *d = dst + uint64_t(y) * dstStride;
    const uint8_t *s = src + uint64_t(y) * srcStride;
    if (src10 == dst10) {
      memcpy(d, s, size_t(width) * (dst10 ? 2u : 1u));
    } else if (src10) {
      for (uint32_t x = 0; x < width; ++x) d[x] = s[size_t(x) * 2u + 1u]; // P010 top 8 MSBs -> NV12
    } else {
      for (uint32_t x = 0; x < width; ++x) { d[size_t(x) * 2u] = 0; d[size_t(x) * 2u + 1u] = s[x]; }
    }
  }
}

// Copy active NV12 or P010 Y and UV rows from a validated caller IOSurface into an HFI RAW buffer.
inline bool copySurfaceToRaw(const vtcontract::Surface &s, const uint8_t *src,
                             const session::EncGeometry &g, uint8_t *dst, uint32_t dstCap)
{
  const bool src10 = (s.format == vtwire::cc("x420") || s.format == vtwire::cc("xf20"));
  const bool dst10 = (g.bitDepth == 10);
  const uint64_t dstRowBytes = uint64_t(g.width) * (dst10 ? 2u : 1u);
  if (!src || !dst || !validEncodeSurface(s, g.width, g.height, g.bitDepth) || g.raw > dstCap) return false;
  if (!vtcontract::extent(0, g.stride, g.height, dstRowBytes, g.raw) ||
      !vtcontract::extent(g.uvOffset, g.stride, g.height / 2, dstRowBytes, g.raw))
    return false;
  copyPlaneRows(dst, g.stride, src + s.plane[0].offset, s.plane[0].stride, g.width, g.height, src10, dst10);
  copyPlaneRows(dst + g.uvOffset, g.stride, src + s.plane[1].offset, s.plane[1].stride,
                g.width, g.height / 2, src10, dst10);
  return true;
}

// Verify every 4 KiB page spanned by [pa, pa + run) uses normal cacheable
// attributes before reading through a cacheable direct physical aperture.
template <class AttrFn>
inline bool cacheablePhysicalRun(uint64_t pa, uint64_t run, AttrFn &&attrFn,
                                 unsigned wimgMask, unsigned defaultAttr, unsigned copybackAttr)
{
  if (!run || run > UINT64_MAX - pa) return false;
  const uint64_t endPa = pa + run;
  for (uint64_t page = pa & ~4095ull; page < endPa; page += 4096ull) {
    const unsigned wimg = attrFn(page) & wimgMask;
    if (wimg != defaultAttr && wimg != copybackAttr) return false;
    if (page > UINT64_MAX - 4096ull) break;
  }
  return true;
}

// Copy active Y and UV planes from a physically segmented caller IOSurface
// (e.g. XNU direct physical aperture via phystokv_range(), avoiding per-frame
// kernel VA map/unmap and cross-CPU TLB shootdowns) into an HFI RAW buffer.
template <class WindowFn>
inline bool copySurfaceSegmentsToRaw(const vtcontract::Surface &s, const session::EncGeometry &g,
                                     uint8_t *dst, uint32_t dstCap, WindowFn &&window)
{
  if (!dst || !validEncodeSurface(s, g.width, g.height, g.bitDepth) || g.raw > dstCap) return false;
  const bool src10 = (s.format == vtwire::cc("x420") || s.format == vtwire::cc("xf20"));
  const bool dst10 = (g.bitDepth == 10);
  const uint32_t srcRowBytes = g.width * (src10 ? 2u : 1u);
  const uint32_t dstRowBytes = g.width * (dst10 ? 2u : 1u);
  if (!vtcontract::extent(0, g.stride, g.height, dstRowBytes, g.raw) ||
      !vtcontract::extent(g.uvOffset, g.stride, g.height / 2, dstRowBytes, g.raw))
    return false;

  auto copyPlane = [&](uint8_t *planeDst, uint64_t planeOff, uint64_t planeStride, uint32_t rows) -> bool {
    for (uint32_t y = 0; y < rows; ++y) {
      uint8_t *d = planeDst + uint64_t(y) * g.stride;
      const uint64_t rowOff = planeOff + uint64_t(y) * planeStride;
      uint32_t done = 0;
      while (done < srcRowBytes) {
        const uint8_t *va = nullptr;
        uint64_t segLen = 0;
        if (!window(rowOff + done, va, segLen) || !va || !segLen) return false;
        const uint32_t take = segLen < (srcRowBytes - done) ? uint32_t(segLen) : (srcRowBytes - done);
        if (src10 == dst10) {
          memcpy(d + done, va, take);
        } else if (src10) {
          for (uint32_t k = 0; k < take; ++k) {
            const uint32_t pos = done + k;
            if (pos & 1u) d[pos >> 1] = va[k];
          }
        } else {
          for (uint32_t k = 0; k < take; ++k) {
            const uint32_t px = done + k;
            d[px * 2u] = 0;
            d[px * 2u + 1u] = va[k];
          }
        }
        done += take;
      }
    }
    return true;
  };
  return copyPlane(dst, s.plane[0].offset, s.plane[0].stride, g.height) &&
         copyPlane(dst + g.uvOffset, s.plane[1].offset, s.plane[1].stride, g.height / 2);
}

} // namespace vtenc
} // namespace sm8750video
