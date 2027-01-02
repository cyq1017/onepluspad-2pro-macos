// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026 OnePlus Pad 2 Pro macOS Port Contributors.
// Host ASan+UBSan unit tests for VideoToolbox paravirtualized H.264 encoder protocol:
//   - encs / esup / Epba / Efds / Eemt wire builders & 16 KiB fragmentation
//   - bplist00 PlistView (bool/int/IEEE-754 float&double/string/array/dict)
//   - EncSettings compression property mapping & AutoLevel calculation
//   - Annex-B -> AVCC conversion & avcC cross-checked by Sm8750VideoAVC.h
//   - sbuf (=sbf) serialization cross-checked by Sm8750VideoVTContract.h
//   - NV12 (420v / 420f) IOSurface -> HFI RAW active-plane copy
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include "vt/Sm8750VideoVTEncoder.h"
#include "vt/Sm8750VideoAVC.h"
#include "vt/Sm8750VideoHEVC.h"
#include "vt/Sm8750VideoCodec.h"
#include "vt/Sm8750VideoVTContract.h"
#include "HEVCFixture.h"
#include "VideoFixture.h"

using namespace vtwire;
using namespace sm8750video;
using namespace sm8750video::vtenc;

namespace {

// Helper to craft a single-object bplist00 real (float32 or float64) for PlistView tests.
std::vector<uint8_t> makeRealPlist(uint64_t ieeeBits, bool isDouble)
{
  std::vector<uint8_t> b;
  const char hdr[8] = {'b','p','l','i','s','t','0','0'};
  b.insert(b.end(), hdr, hdr + 8);
  b.push_back(isDouble ? 0x23 : 0x22);
  const unsigned nbytes = isDouble ? 8 : 4;
  for (int i = int(nbytes) - 1; i >= 0; --i) b.push_back(uint8_t((ieeeBits >> (i * 8)) & 0xff));
  const uint32_t tbl = uint32_t(b.size());
  b.push_back(8); // offset of object 0
  uint8_t trailer[32] = {};
  trailer[6] = 1; // offsetSize
  trailer[7] = 1; // refSize
  put64(trailer + 8, 1);
  put64(trailer + 16, 0);
  put64(trailer + 24, tbl);
  b.insert(b.end(), trailer, trailer + 32);
  return b;
}

void testInventoryAndProperties()
{
  // 1. encs inventory entry matches macOS 27.3 format (VTCodecType is integer 'avc1').
  {
    Plist p;
    const int entry = inventoryEntry(p);
    const int arr = p.array(&entry, 1);
    uint8_t buf[1024];
    const uint32_t len = p.write(arr, buf, sizeof buf);
    assert(len > 40);
    PlistView pv;
    assert(pv.parse(buf, len));
    uint64_t refs[2] = {};
    uint32_t cnt = 0;
    assert(pv.arrayItems(pv.topObject, refs, 2, cnt) && cnt == 1);
    bool sawId = false, sawType = false, sawRating = false, sawName = false;
    assert(pv.forEachDict(refs[0], [&](const char *k, uint64_t vr) {
      if (!strcmp(k, "CMClassImplementationID")) {
        char s[64]; assert(pv.asString(vr, s, sizeof s) && !strcmp(s, kAvcEncoderId));
        sawId = true;
      } else if (!strcmp(k, "VTCodecType")) {
        int64_t v = 0; assert(pv.asInt(vr, v) && uint32_t(v) == cc("avc1"));
        sawType = true;
      } else if (!strcmp(k, "VTRating")) {
        int64_t v = 0; assert(pv.asInt(vr, v) && v == 400);
        sawRating = true;
      } else if (!strcmp(k, "VTCodecName")) {
        char s[32]; assert(pv.asString(vr, s, sizeof s) && !strcmp(s, "H.264"));
        sawName = true;
      }
      return true;
    }));
    assert(sawId && sawType && sawRating && sawName);
  }

  // 2. esup supported property dictionary builds cleanly inside Plist limits.
  {
    Plist p;
    const int sup = supportedProperties(p);
    assert(p.ok());
    uint8_t buf[2048];
    const uint32_t len = p.write(sup, buf, sizeof buf);
    assert(len > 100);
    PlistView pv;
    assert(pv.parse(buf, len));
    unsigned props = 0;
    bool sawProfileEnum = false;
    std::vector<std::string> names;
    assert(pv.forEachDict(pv.topObject, [&](const char *k, uint64_t v) {
      ++props;
      names.push_back(k);
      if (!strcmp(k, "ProfileLevel")) {
        bool isEnum = false; uint32_t valCount = 0;
        assert(pv.forEachDict(v, [&](const char *pk, uint64_t pvRef) {
          char s[32] = {};
          if (!strcmp(pk, "PropertyType") && pv.asString(pvRef, s, sizeof s) && !strcmp(s, "Enumeration")) isEnum = true;
          if (!strcmp(pk, "SupportedValueList")) {
            uint64_t refs[40] = {};
            assert(pv.arrayItems(pvRef, refs, 40, valCount));
          }
          return true;
        }));
        assert(isEnum && valCount == 33);
        sawProfileEnum = true;
      }
      return true;
    }));
    assert(props == 21 && sawProfileEnum);
    // VideoToolbox does not pass on a property that is missing here, and the low-latency rate control goes on without it.
    for (const char *k : {"EnableUserRefForFacetime", "UseLongTermReference", "NumberOfTemporalLayers"})
      assert(std::find(names.begin(), names.end(), k) != names.end());
  }

  // 3. Epba source pixel buffer attributes declare both 420v and 420f.
  {
    Plist p;
    const int pba = pixelBufferAttributes(p, 1920, 1080);
    uint8_t buf[512];
    const uint32_t len = p.write(pba, buf, sizeof buf);
    assert(len > 40);
    PlistView pv;
    assert(pv.parse(buf, len));
    bool sawFmts = false;
    assert(pv.forEachDict(pv.topObject, [&](const char *k, uint64_t vr) {
      if (!strcmp(k, "PixelFormatType")) {
        uint64_t refs[4] = {}; uint32_t cnt = 0;
        assert(pv.arrayItems(vr, refs, 4, cnt) && cnt == 2);
        int64_t f0 = 0, f1 = 0;
        assert(pv.asInt(refs[0], f0) && pv.asInt(refs[1], f1));
        assert(uint32_t(f0) == cc("420v") && uint32_t(f1) == cc("420f"));
        sawFmts = true;
      }
      return true;
    }));
    assert(sawFmts);
  }

  // 4. EncSettings property parsing (including IEEE-754 float/double Quality & AutoLevel).
  {
    for (bool realTime : {false, true}) {
      for (bool speed : {false, true}) {
        EncSettings vga;
        vga.width = 640; vga.height = 480; vga.fps = 30;
        vga.averageBitRate = 6000000;
        vga.realTime = realTime; vga.prioritizeSpeed = speed;
        const auto vbr = vga.toHfiParams();
        assert(vbr.rateControl == 0 && !vbr.stage1 && vbr.level == 9 && vbr.bitrate == 6000000);
        vga.averageBitRate = 0; vga.qualityMilli = 750;
        const auto cq = vga.toHfiParams();
        assert(cq.rateControl == 2 && cq.stage1 == (realTime || speed));
        vga.constantBitRate = 6000000;
        const auto cbr = vga.toHfiParams();
        assert(cbr.rateControl == 1 && cbr.stage1);
      }
    }
    EncSettings gop;
    gop.fps = 30;
    gop.maxKeyFrameDurationMs = 1000;
    gop.maxKeyFrameInterval = 120;
    assert(gop.toHfiParams().gopFrames == 29);
    gop.maxKeyFrameInterval = 15;
    assert(gop.toHfiParams().gopFrames == 14);

    EncSettings st;
    st.width = 3840; st.height = 2160; st.fps = 60;
    assert(st.toHfiParams().level == 16); // Level 5.2 for 4K60
    st.fps = 30;
    assert(st.toHfiParams().level == 15); // Level 5.1 for 4K30
    st.width = 1920; st.height = 1080; st.fps = 60;
    assert(st.toHfiParams().level == 13); // Level 4.2 for 1080p60

    // Set Quality = 0.75 (IEEE-754 double 0x3fe8000000000000) and float32 0.5 (0x3f000000).
    auto q75 = makeRealPlist(0x3fe8000000000000ull, true);
    PlistView pv;
    assert(pv.parse(q75.data(), uint32_t(q75.size())));
    assert(st.applyProperty("Quality", pv, pv.topObject) == 0);
    assert(st.qualityMilli == 750);
    auto hp = st.toHfiParams();
    assert(hp.rateControl == 2 && hp.qpValid && hp.minQp < hp.maxQp);

    auto q50 = makeRealPlist(0x3f000000u, false);
    assert(pv.parse(q50.data(), uint32_t(q50.size())));
    assert(st.applyProperty("Quality", pv, pv.topObject) == 0);
    assert(st.qualityMilli == 500);

    // Set ConstantBitRate -> RC=1, stage1=true.
    Plist p;
    const int br = p.integer(6000000);
    uint8_t buf[256];
    uint32_t len = p.write(br, buf, sizeof buf);
    assert(pv.parse(buf, len));
    assert(st.applyProperty("ConstantBitRate", pv, pv.topObject) == 0);
    hp = st.toHfiParams();
    assert(hp.rateControl == 1 && hp.stage1 && hp.bitrate == 6000000u && hp.peakBitrate == 6000000u);

    // AllowFrameReordering=true is accepted and clamped to false on readback.
    Plist pb; const int tNode = pb.boolean(true);
    len = pb.write(tNode, buf, sizeof buf);
    assert(pv.parse(buf, len));
    assert(st.applyProperty("AllowFrameReordering", pv, pv.topObject) == 0);
    Plist ro; int roVal = -1;
    assert(st.copyProperty("AllowFrameReordering", true, ro, roVal) == 0);
    len = ro.write(roVal, buf, sizeof buf);
    assert(pv.parse(buf, len));
    bool bOut = true;
    assert(pv.asBool(pv.topObject, bOut) && !bOut);

    // Unknown property returns kVTPropertyNotSupportedErr (-12900).
    assert(st.applyProperty("NonExistentProperty", pv, pv.topObject) == -12900);

    // ProfileLevel lock once esta/session starts returns kVTPropertyReadOnlyErr (-12901).
    {
      Plist pp;
      const int pl = pp.string("H264_Main_AutoLevel");
      len = pp.write(pl, buf, sizeof buf);
      assert(pv.parse(buf, len));
      assert(st.applyProperty("ProfileLevel", pv, pv.topObject, true) == -12901);
      assert(st.applyProperty("ProfileLevel", pv, pv.topObject, false) == 0);
      assert(st.hfiProfile == 2);
    }

    // packedColorInfo maps PQ (16), HLG (18), and fullRange bit 25.
    {
      EncSettings cs;
      assert(cs.packedColorInfo(false) == 0x14000003u);
      assert((cs.packedColorInfo(true) & (1u << 25)) != 0);
      cs.hasColorPrimaries = true; strcpy(cs.colorPrimaries, "ITU_R_2020");
      cs.hasTransfer = true; strcpy(cs.transferFunction, "SMPTE_ST_2084_PQ");
      cs.hasMatrix = true; strcpy(cs.ycbcrMatrix, "ITU_R_2020");
      const uint32_t pqLim = cs.packedColorInfo(false);
      assert(((pqLim >> 16) & 0xffu) == 9 && ((pqLim >> 8) & 0xffu) == 16 && (pqLim & 0xffu) == 9);
      assert((pqLim & (1u << 24)) != 0 && (pqLim & (1u << 25)) == 0);
      const uint32_t pqFull = cs.packedColorInfo(true);
      assert((pqFull & (1u << 25)) != 0);

      strcpy(cs.transferFunction, "ITU_R_2100_HLG");
      const uint32_t hlg = cs.packedColorInfo(false);
      assert(((hlg >> 8) & 0xffu) == 18);
    }

    // copyProperty covers every esup property cleanly (-12900 when unset, round-trip when set).
    {
      EncSettings cp;
      Plist out;
      int node = -1;
      assert(cp.copyProperty("DataRateLimits", false, out, node) == -12900);
      assert(cp.copyProperty("Quality", false, out, node) == -12900);
      assert(cp.copyProperty("ColorPrimaries", false, out, node) == -12900);
      assert(cp.copyProperty("TransferFunction", false, out, node) == -12900);
      assert(cp.copyProperty("YCbCrMatrix", false, out, node) == -12900);
      assert(cp.copyProperty("NumberOfTemporalLayers", false, out, node) == -12900);

      Plist ap;
      const int drItems[2] = {ap.integer(2500000), ap.realBits(0x3ff0000000000000ull)};
      uint8_t abuf[512];
      uint32_t alen = ap.write(ap.array(drItems, 2), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("DataRateLimits", pv, pv.topObject) == 0);
      assert(pv.parse(q75.data(), uint32_t(q75.size())) && cp.applyProperty("Quality", pv, pv.topObject) == 0);
      Plist mkd; alen = mkd.write(mkd.realBits(0x4004000000000000ull), abuf, sizeof abuf); // 2.5 s
      assert(pv.parse(abuf, alen) && cp.applyProperty("MaxKeyFrameIntervalDuration", pv, pv.topObject) == 0);
      Plist mfd; alen = mfd.write(mfd.integer(3), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("MaxFrameDelayCount", pv, pv.topObject) == 0);
      Plist ps; alen = ps.write(ps.boolean(true), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("PrioritizeEncodingSpeedOverQuality", pv, pv.topObject) == 0);
      Plist cpr; alen = cpr.write(cpr.string("ITU_R_2020"), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("ColorPrimaries", pv, pv.topObject) == 0);
      Plist xfr; alen = xfr.write(xfr.string("SMPTE_ST_2084_PQ"), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("TransferFunction", pv, pv.topObject) == 0);
      Plist mat; alen = mat.write(mat.string("ITU_R_2020"), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("YCbCrMatrix", pv, pv.topObject) == 0);
      Plist eur; alen = eur.write(eur.boolean(true), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("EnableUserRefForFacetime", pv, pv.topObject) == 0);
      Plist ltr; alen = ltr.write(ltr.boolean(true), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("UseLongTermReference", pv, pv.topObject) == 0);
      Plist ntl; alen = ntl.write(ntl.integer(2), abuf, sizeof abuf);
      assert(pv.parse(abuf, alen) && cp.applyProperty("NumberOfTemporalLayers", pv, pv.topObject) == 0);

      auto readBack = [&](const char *k, std::vector<uint8_t> &rawOut) -> PlistView {
        Plist out;
        node = -1;
        assert(cp.copyProperty(k, true, out, node) == 0);
        rawOut.resize(512);
        const uint32_t ol = out.write(node, rawOut.data(), uint32_t(rawOut.size()));
        assert(ol > 0);
        rawOut.resize(ol);
        PlistView res;
        assert(res.parse(rawOut.data(), ol));
        return res;
      };
      {
        std::vector<uint8_t> tmp;
        auto rv = readBack("DataRateLimits", tmp);
        uint64_t refs[2] = {}; uint32_t cnt = 0;
        int64_t bytes = 0, ms = 0;
        assert(rv.arrayItems(rv.topObject, refs, 2, cnt) && cnt == 2);
        assert(rv.asInt(refs[0], bytes) && bytes == 2500000);
        assert(rv.asNumberScaled(refs[1], 1000, ms) && ms == 1000);
      }
      {
        std::vector<uint8_t> tmp;
        auto rv = readBack("Quality", tmp);
        int64_t qv = 0;
        assert(rv.asNumberScaled(rv.topObject, 1000, qv) && qv == 750);
      }
      {
        std::vector<uint8_t> tmp;
        auto rv = readBack("MaxKeyFrameIntervalDuration", tmp);
        int64_t dv = 0;
        assert(rv.asNumberScaled(rv.topObject, 1000, dv) && dv == 2500);
      }
      {
        std::vector<uint8_t> tmp;
        auto rv = readBack("MaxFrameDelayCount", tmp);
        int64_t iv = 0;
        assert(rv.asInt(rv.topObject, iv) && iv == 3);
      }
      {
        std::vector<uint8_t> tmp;
        auto rv = readBack("PrioritizeEncodingSpeedOverQuality", tmp);
        bool bv = false;
        assert(rv.asBool(rv.topObject, bv) && bv);
      }
      {
        char sbuf[64] = {};
        std::vector<uint8_t> tmp1, tmp2, tmp3;
        auto rv1 = readBack("ColorPrimaries", tmp1);
        assert(rv1.asString(rv1.topObject, sbuf, sizeof sbuf) && !strcmp(sbuf, "ITU_R_2020"));
        auto rv2 = readBack("TransferFunction", tmp2);
        assert(rv2.asString(rv2.topObject, sbuf, sizeof sbuf) && !strcmp(sbuf, "SMPTE_ST_2084_PQ"));
        auto rv3 = readBack("YCbCrMatrix", tmp3);
        assert(rv3.asString(rv3.topObject, sbuf, sizeof sbuf) && !strcmp(sbuf, "ITU_R_2020"));
      }
      {
        std::vector<uint8_t> tmp1, tmp2, tmp3;
        bool bv = false;
        int64_t iv = 0;
        auto rv1 = readBack("EnableUserRefForFacetime", tmp1);
        assert(rv1.asBool(rv1.topObject, bv) && bv);
        auto rv2 = readBack("UseLongTermReference", tmp2);
        assert(rv2.asBool(rv2.topObject, bv) && bv);
        auto rv3 = readBack("NumberOfTemporalLayers", tmp3);
        assert(rv3.asInt(rv3.topObject, iv) && iv == 2);
      }
      // Every key advertised in supportedProperties (H.264 and HEVC) must be handled by copyProperty when configured.
      for (bool hevc : {false, true}) {
        Plist sp;
        const int spNode = supportedProperties(sp, hevc);
        uint8_t sbuf[4096];
        const uint32_t slen = sp.write(spNode, sbuf, sizeof sbuf);
        assert(slen > 0);
        PlistView spv;
        assert(spv.parse(sbuf, slen));
        uint32_t count = 0;
        assert(spv.forEachDict(spv.topObject, [&](const char *k, uint64_t) -> bool {
          ++count;
          Plist outOne;
          int nOne = -1;
          assert(cp.copyProperty(k, hevc, outOne, nOne) == 0);
          return true;
        }) && count > 0);
      }
    }
  }
  std::printf("vt_enc_host: inventory, esup, Epba & EncSettings PASS\n");
}

void testAnnexBAndAvccAndSbuf()
{
  // Real Baseline 320x240 SPS/PPS + IDR from VideoFixture.h (known valid for Sm8750VideoAVC.h!).
  // Use the exact H.264 320x240 Baseline SPS/PPS and IDR slice from session::kAccessUnit.
  const uint8_t *fix = session::kAccessUnit;
  const uint32_t fixLen = sizeof(session::kAccessUnit);

  // Build an Annex-B bitstream mixing 4-byte & 3-byte start codes, AUD, Filler, SPS, PPS, SEI, and IDR.
  std::vector<uint8_t> annexb;
  auto pushBytes = [&](std::initializer_list<uint8_t> bs) { annexb.insert(annexb.end(), bs); };
  // AUD (type 9) with 4-byte start code -> must be stripped
  pushBytes({0, 0, 0, 1, 0x09, 0x10});
  // SPS + PPS + IDR from fixture (already 4-byte Annex-B!)
  annexb.insert(annexb.end(), fix, fix + fixLen);
  // Filler (type 12) with 3-byte start code -> must be stripped
  pushBytes({0, 0, 1, 0x0c, 0xff, 0xff, 0x80, 0x00});

  AvcParamSets ps;
  uint8_t avcc[4096];
  uint32_t avccLen = 0;
  bool isSync = false, psUpdated = false;
  assert(convertAnnexBToAvcc(annexb.data(), uint32_t(annexb.size()), avcc, sizeof avcc, avccLen, ps, isSync, psUpdated));
  assert(isSync && psUpdated && ps.valid());

  // Build avcC and cross-verify against Sm8750VideoAVC.h::config() and ::accessUnit()!
  uint8_t avcC[kMaxAvcC];
  const uint32_t avcCLen = buildAvcC(ps, avcC, sizeof avcC);
  assert(avcCLen > 11);
  codec::Config decodedCfg;
  assert(codec::parseAvc(avcC, avcCLen, decodedCfg));
  assert(decodedCfg.s.width == 320 && decodedCfg.s.height == 240);
  codec::Picture pic;
  assert(codec::accessUnit(avcc, avccLen, decodedCfg, pic));
  assert(pic.idr);

  // Serialize IDR =sbf (with fdsc) and cross-verify against Sm8750VideoVTContract.h!
  EncSettings settings;
  settings.width = 320; settings.height = 240;
  const Time pts{0, 90000, 1, 0}, dur{3000, 90000, 1, 0};
  uint8_t sbuf[16384];
  const uint32_t sbufLen = serializeSampleBuffer(
    avcc, avccLen, avcC, avcCLen, 320, 240, pts, dur, true, true, &settings, sbuf, sizeof sbuf);
  assert(sbufLen > avccLen);

  Atom sbufAtom, fdscAtom, saryAtom, arayAtom, dictAtom, attVal;
  assert(vtcontract::unique(sbuf, sbufLen, cc("sbuf"), sbufAtom));
  assert(vtcontract::unique(sbufAtom.body, sbufAtom.size, cc("fdsc"), fdscAtom));
  // Sm8750VideoVTContract::sampleFormat validates mdia/codc/vdim/extn/dict/idxk(49)/idxk(105)/avcC!
  assert(vtcontract::sampleFormat(fdscAtom, decodedCfg));
  // Verify sary -> aray -> dict -> idxk(4) DependsOnOthers = false.
  assert(vtcontract::unique(sbufAtom.body, sbufAtom.size, cc("sary"), saryAtom));
  assert(vtcontract::unique(saryAtom.body, saryAtom.size, cc("aray"), arayAtom));
  assert(vtcontract::unique(arayAtom.body, arayAtom.size, cc("dict"), dictAtom));
  assert(vtcontract::dictionaryEntry(dictAtom.body, dictAtom.size, 4, "DependsOnOthers", attVal));
  assert(attVal.type == cc("bulv"));
  PlistView bp;
  bool dep = true;
  assert(bp.parse(attVal.body, attVal.size) && bp.asBool(bp.topObject, dep) && !dep);

  // Also test non-keyframe P-frame sary: NotSync(0)=true & DependsOnOthers(4)=true.
  const uint8_t pSliceAnnexB[] = {0, 0, 1, 0x41, 0x9a, 0x24, 0x00, 0x80};
  uint32_t pLen = 0;
  bool pSync = true, pUpd = true;
  assert(convertAnnexBToAvcc(pSliceAnnexB, sizeof pSliceAnnexB, avcc, sizeof avcc, pLen, ps, pSync, pUpd));
  assert(!pSync && !pUpd && pLen == 9);
  const uint32_t pSbufLen = serializeSampleBuffer(
    avcc, pLen, avcC, avcCLen, 320, 240, Time{3000, 90000, 1, 0}, dur, false, false, nullptr, sbuf, sizeof sbuf);
  assert(pSbufLen > pLen);
  assert(vtcontract::unique(sbuf, pSbufLen, cc("sbuf"), sbufAtom));
  assert(!find(sbufAtom.body, sbufAtom.size, cc("fdsc"), fdscAtom));
  assert(vtcontract::unique(sbufAtom.body, sbufAtom.size, cc("sary"), saryAtom));
  assert(vtcontract::unique(saryAtom.body, saryAtom.size, cc("aray"), arayAtom));
  assert(vtcontract::unique(arayAtom.body, arayAtom.size, cc("dict"), dictAtom));
  assert(vtcontract::dictionaryEntry(dictAtom.body, dictAtom.size, 0, "NotSync", attVal));
  bool notSync = false;
  assert(bp.parse(attVal.body, attVal.size) && bp.asBool(bp.topObject, notSync) && notSync);
  assert(vtcontract::dictionaryEntry(dictAtom.body, dictAtom.size, 4, "DependsOnOthers", attVal));
  assert(bp.parse(attVal.body, attVal.size) && bp.asBool(bp.topObject, dep) && dep);

  // What the low-latency rate control reads of the coded pictures.
  auto number = [&](const Atom &d, const char *name) {
    Atom v; int64_t n = -1;
    assert(vtcontract::dictionaryEntry(d.body, d.size, 0xffff, name, v) && v.type == cc("nmbv"));
    assert(bp.parse(v.body, v.size) && bp.asInt(bp.topObject, n));
    return n;
  };
  using Pictures = std::vector<std::pair<int64_t, int64_t>>; // number, type
  auto reported = [&](const PictureReport &report) {
    const uint32_t n = serializeSampleBuffer(avcc, pLen, avcC, avcCLen, 320, 240, pts, dur, false, false, nullptr,
                                             sbuf, sizeof sbuf, false, &report);
    Atom held, frames, list;
    assert(n && vtcontract::unique(sbuf, n, cc("sbuf"), sbufAtom));
    assert(vtcontract::unique(sbufAtom.body, sbufAtom.size, cc("sary"), saryAtom));
    assert(vtcontract::unique(saryAtom.body, saryAtom.size, cc("aray"), arayAtom));
    assert(vtcontract::unique(arayAtom.body, arayAtom.size, cc("dict"), dictAtom));
    assert(vtcontract::dictionaryEntry(dictAtom.body, dictAtom.size, 0xffff, "DecodedPictureBuffer", held) && held.type == cc("dict"));
    assert(vtcontract::dictionaryEntry(held.body, held.size, 0xffff, "DPBReferenceFrames", list) && list.type == cc("aray"));
    Pictures out;
    const uint8_t *at = list.body, *end = at + list.size;
    while (next(at, end, frames)) {
      assert(frames.type == cc("dict"));
      out.push_back({number(frames, "FrameNumber"), number(frames, "ReferenceType")});
      // The guest refuses a sample with an empty dictionary.
      for (const char *k : {"SWRCMetaData", "OriginalBuffer", "RVRABuffer"})
        assert(vtcontract::dictionaryEntry(frames.body, frames.size, 0xffff, k, attVal) && attVal.type == cc("dict") && attVal.size);
    }
    // The reader takes one picture more than this number says.
    assert(number(held, "NumberOfReferenceFrames") == int64_t(out.size()) - 1);
    return out;
  };
  struct PictureSet { int64_t index; std::vector<int> back; }; // one of the sequence, or how far back each picture is
  auto options = [&](std::initializer_list<std::pair<const char *, int64_t>> set, std::initializer_list<int64_t> refs,
                     const PictureSet &held = {-1, {}}) {
    Plist p; uint8_t b[2048]; int k[12], v[12], l0[4]; unsigned n = 0, r = 0;
    for (const auto &e : set) {
      k[n] = p.string(e.first);
      const bool flag = !strcmp(e.first, "AttachDPB") || !strcmp(e.first, "RequestNonReferenceFrame") ||
                        !strcmp(e.first, "MarkCurrentFrameAsLTR");
      v[n++] = flag ? p.boolean(e.second) : p.integer(e.second);
    }
    const int name = p.string("ReferenceFrameNumDriver");
    for (int64_t ref : refs) { const int val = p.integer(ref); l0[r++] = p.dict(&name, &val, 1); }
    if (r) { k[n] = p.string("ReferenceL0"); v[n++] = p.array(l0, r); }
    if (held.index >= 0) {
      const int sk[] = {p.string("ShortTermRefPicSetIdx"), p.string("ShortTermRefPicSetSPSFlag")};
      const int sv[] = {p.integer(held.index), p.boolean(true)};
      k[n] = p.string("RPSInfo"); v[n++] = p.dict(sk, sv, 2);
    } else if (held.back.size()) {
      int deltas[16], at = 0;
      for (unsigned i = 0; i < 16; ++i) {
        deltas[i] = p.integer(i < held.back.size() ? held.back[i] - at - 1 : 0);
        if (i < held.back.size()) at = held.back[i];
      }
      const int sk[] = {p.string("DeltaPOCS0Minus1"), p.string("NumNegativePics"), p.string("UsedByCurrPicS0Flag")};
      const int sv[] = {p.array(deltas, 16), p.integer(int64_t(held.back.size())), p.integer(1)};
      const int name = p.string("RPSData"), data = p.dict(sk, sv, 3);
      k[n] = p.string("RPSInfo"); v[n++] = p.dict(&name, &data, 1);
    }
    PlistView pv;
    assert(pv.parse(b, p.write(p.dict(k, v, n), b, sizeof b)));
    FrameOptions o;
    o.parse(pv);
    return o;
  };
  {
    ReferencePictures pictures;
    PictureReport report;
    auto code = [&](const FrameOptions &o) { session::EncFrame f; assert(pictures.code(o, 2, f, report)); return f; };
    FrameOptions o = options({{"UserFrameType", 3}, {"SliceQP", 28}, {"AttachDPB", 1}}, {});
    assert(o.key && o.qp == 28 && o.reportPictures);
    code(o);
    assert((reported(report) == Pictures{{0, 1}}));
    o = options({{"UserFrameType", 1}}, {0});
    assert(!o.key);
    code(o);
    assert((reported(report) == Pictures{{1, 1}, {0, 1}}));

    // A picture that is no reference, or of the upper layer, leaves the one before it usable.
    code(options({{"UserFrameType", 1}, {"RequestNonReferenceFrame", 1}, {"TemporalID", 1}}, {1}));
    assert((reported(report) == Pictures{{2, 0}, {1, 1}, {0, 1}}));
    session::EncFrame f;
    assert(!pictures.code(options({{"UserFrameType", 1}}, {2}), 2, f, report));
    code(options({{"UserFrameType", 1}, {"TemporalID", 1}}, {1}));
    assert((reported(report) == Pictures{{3, 1}, {1, 1}, {0, 1}}));
    assert(!pictures.code(options({{"UserFrameType", 1}}, {3}), 2, f, report));
    code(options({{"UserFrameType", 3}}, {}));
    assert((reported(report) == Pictures{{4, 1}}));

    // Long-term pictures: marked, predicted from after the last picture was lost, replaced by number.
    const std::pair<const char *, int64_t> p{"UserFrameType", 1}, longTerm{"MarkCurrentFrameAsLTR", 1};
    assert(code(options({p, longTerm}, {4})).markLtr == 0);
    assert((reported(report) == Pictures{{5, 2}, {4, 1}}));
    assert(code(options({p, longTerm}, {5})).markLtr == 1);
    assert((reported(report) == Pictures{{6, 2}, {5, 2}, {4, 1}}));
    f = code(options({p}, {5}));
    assert(f.useLtr == 1 && f.markLtr == -1);
    assert((reported(report) == Pictures{{7, 1}, {6, 2}, {5, 2}, {4, 1}}));
    f = code(options({p, longTerm, {"FrameNumForLTRToReplace", 5}}, {7}));
    assert(!f.useLtr && f.markLtr == 0);
    assert((reported(report) == Pictures{{8, 2}, {6, 2}, {7, 1}, {4, 1}}));

    // More of them than slots: each stays listed until it is replaced, the newest two are held.
    assert(code(options({p, longTerm}, {8})).markLtr == 1);
    assert((reported(report) == Pictures{{9, 2}, {8, 2}, {6, 2}, {7, 1}, {4, 1}}));
    code(options({p}, {9}));
    assert(!pictures.code(options({p}, {6}), 2, f, report));
    assert(code(options({p}, {8})).useLtr == 1 && code(options({p}, {9})).useLtr == 2);

    // A long-term key frame, and a session without long-term slots.
    assert(code(options({{"UserFrameType", 3}, longTerm}, {})).markLtr == 0);
    assert((reported(report) == Pictures{{13, 2}}));
    code(options({p}, {13}));
    assert(code(options({p}, {13})).useLtr == 1);
    assert(pictures.code(options({{"UserFrameType", 3}, longTerm}, {}), 0, f, report) && f.markLtr == -1);
    assert((reported(report) == Pictures{{16, 2}}));

    // The list never outgrows a picture buffer, and drops the oldest short-term picture first.
    for (int i = 0; i < 20; ++i) code(options({p}, {}));
    const Pictures full = reported(report);
    assert(full.size() == 16 && full[0] == (std::pair<int64_t, int64_t>{36, 1}) && full[1] == (std::pair<int64_t, int64_t>{16, 2}) && full.back().first == 22);

    // A key frame empties the buffer.
    code(options({{"UserFrameType", 3}}, {}));
    assert((reported(report) == Pictures{{37, 1}}));
  }
  {
    // HEVC: the list is what the reference picture set of the frame names, however old, and nothing else.
    ReferencePictures pictures;
    PictureReport report;
    session::EncFrame f;
    auto code = [&](int64_t order, std::initializer_list<int64_t> refs, const PictureSet &held, int64_t layer = 0) {
      const FrameOptions o = options({{"UserFrameType", order ? 1 : 3}, {"POCLsb", order}, {"TemporalID", layer}}, refs, held);
      assert(o.hasSet == (order != 0));
      return pictures.code(o, 2, f, report);
    };
    assert(code(0, {}, {-1, {}}));
    for (int i = 1; i <= 5; ++i) assert(code(i, {i - 1}, {i - 1, {}}));
    assert((reported(report) == Pictures{{5, 1}, {4, 1}, {3, 1}, {2, 1}, {1, 1}, {0, 1}}));
    for (int i = 6; i <= 40; ++i) assert(code(i, {i - 1}, {-1, {1, 2, 3, 4, i}}));
    assert((reported(report) == Pictures{{40, 1}, {39, 1}, {38, 1}, {37, 1}, {36, 1}, {0, 1}}));
    assert(!code(41, {0}, {-1, {1, 41}})); // listed for the rate control, but not held to predict from
    assert(code(41, {40}, {1, {}}));
    assert((reported(report) == Pictures{{41, 1}, {40, 1}, {39, 1}}));

    // Two layers, output order from the key frame on: the lower layer keeps its last 8 pictures, the upper none.
    assert(code(0, {}, {-1, {}}));
    for (int i = 1; i <= 18; ++i) {
      PictureSet held{-1, {}};
      for (int back = i & 1 ? 1 : 2; back <= i && held.back.size() < 8; back += 2) held.back.push_back(back);
      assert(code(i, {42 + i - (i & 1 ? 1 : 2)}, held, i & 1));
      if (i == 16) assert((reported(report) == Pictures{{58, 1}, {56, 1}, {54, 1}, {52, 1}, {50, 1}, {48, 1}, {46, 1}, {44, 1}, {42, 1}}));
    }
    assert(report.count == 9 && report.picture[8].number == 44);

    assert(!options({}, {}, {16, {}}).hasSet);
    assert(!options({}, {}, {-1, {}}).hasSet);
  }
  {
    // Duplicate ReferenceFrameNumDriver keys inside one item or duplicate ReferenceL0 keys must not overflow references[4].
    Plist p;
    uint8_t b[2048];
    const int refKey = p.string("ReferenceFrameNumDriver");
    const int dupKeys[4] = {refKey, refKey, refKey, refKey};
    const int dupVals[4] = {p.integer(1), p.integer(2), p.integer(3), p.integer(4)};
    const int item0 = p.dict(dupKeys, dupVals, 4);
    const int v5 = p.integer(1000);
    const int item1 = p.dict(&refKey, &v5, 1);
    const int v6 = p.integer(6);
    const int item2 = p.dict(&refKey, &v6, 1);
    const int items[3] = {item0, item1, item2};
    const int topKey = p.string("ReferenceL0");
    const int topVal = p.array(items, 3);
    PlistView pv;
    assert(pv.parse(b, p.write(p.dict(&topKey, &topVal, 1), b, sizeof b)));
    FrameOptions o;
    o.parse(pv);
    assert(o.referenceCount == 4);
    assert(o.references[0] == 1 && o.references[1] == 2 && o.references[2] == 3 && o.references[3] == 4);
  }
  {
    Plist p;
    uint8_t b[2048];
    const int refKey = p.string("ReferenceFrameNumDriver");
    int first[4], second[2];
    for (int i = 0; i < 4; ++i) {
      const int val = p.integer(10 + i);
      first[i] = p.dict(&refKey, &val, 1);
    }
    const int s0 = p.integer(1000), s1 = p.integer(99);
    second[0] = p.dict(&refKey, &s0, 1);
    second[1] = p.dict(&refKey, &s1, 1);
    const int l0Key = p.string("ReferenceL0");
    const int topKeys[2] = {l0Key, l0Key};
    const int topVals[2] = {p.array(first, 4), p.array(second, 2)};
    PlistView pv;
    assert(pv.parse(b, p.write(p.dict(topKeys, topVals, 2), b, sizeof b)));
    FrameOptions o;
    o.parse(pv);
    assert(o.referenceCount == 4);
    assert(o.references[0] == 10 && o.references[1] == 11 && o.references[2] == 12 && o.references[3] == 13);
  }

  // Reject malformed Annex-B (forbidden bit set, truncated, no start code, zero capacity).
  const uint8_t badForbidden[] = {0, 0, 0, 1, 0xe5, 0x00};
  assert(!convertAnnexBToAvcc(badForbidden, sizeof badForbidden, avcc, sizeof avcc, pLen, ps, pSync, pUpd));
  const uint8_t noStart[] = {0x11, 0x22, 0x33, 0x44, 0x55};
  assert(!convertAnnexBToAvcc(noStart, sizeof noStart, avcc, sizeof avcc, pLen, ps, pSync, pUpd));
  assert(!convertAnnexBToAvcc(annexb.data(), uint32_t(annexb.size()), avcc, 4, pLen, ps, pSync, pUpd));

  std::printf("vt_enc_host: Annex-B -> AVCC, avcC & sbuf PASS\n");
}

void testHevcSettingsAnnexBHvcCAndSbuf()
{
  // 1. HEVC encs inventory entry ('hvc1', "HEVC", VTRating=400).
  {
    Plist p;
    const int entry = inventoryEntry(p, true);
    uint8_t buf[512];
    const uint32_t n = p.write(entry, buf, sizeof buf);
    assert(n > 0);
    PlistView pv;
    assert(pv.parse(buf, n));
    bool sawId = false, sawCodec = false, sawName = false, sawRating = false;
    uint32_t entryKeys = 0;
    assert(pv.forEachDict(pv.topObject, [&](const char *k, uint64_t v) {
      char s[96] = {};
      int64_t iv = 0;
      ++entryKeys;
      if (!strcmp(k, "CMClassImplementationID") && pv.asString(v, s, sizeof s) && !strcmp(s, kHevcEncoderId)) sawId = true;
      if (!strcmp(k, "VTCodecName") && pv.asString(v, s, sizeof s) && !strcmp(s, "HEVC")) sawName = true;
      if (!strcmp(k, "VTCodecType") && pv.asInt(v, iv) && uint32_t(iv) == cc("hvc1")) sawCodec = true;
      if (!strcmp(k, "VTRating") && pv.asInt(v, iv) && iv == 400) sawRating = true;
      assert(strcmp(k, "SupportedSelectionProperties") != 0);
      return true;
    }));
    assert(sawId && sawCodec && sawName && sawRating && entryKeys == 5);
  }

  // 2. HEVC settings & auto-level matching Sm8750VideoHEVC.h level().
  {
    EncSettings st;
    st.configureCodec(true);
    st.width = 3840; st.height = 2160; st.fps = 60;
    auto hp = st.toHfiParams();
    assert(hp.hevc && hp.profile == 0 && hp.tier == 0 && hp.level == sm8750video::hevc::level(153));
    assert(EncSettings::autoHevcLevel(1280, 720, 30) == sm8750video::hevc::level(93));
    assert(EncSettings::autoHevcLevel(1920, 1080, 30) == sm8750video::hevc::level(120));
    assert(EncSettings::autoHevcLevel(1920, 1080, 60) == sm8750video::hevc::level(123));
    assert(EncSettings::autoHevcLevel(3840, 2160, 30) == sm8750video::hevc::level(150));
    assert(EncSettings::autoHevcLevel(3840, 2160, 120) == sm8750video::hevc::level(156));
    assert(EncSettings::autoHevcLevel(4480, 2520, 30) == sm8750video::hevc::level(180));
    assert(EncSettings::autoHevcLevel(7680, 4320, 30) == sm8750video::hevc::level(180));
    assert(EncSettings::autoHevcLevel(7680, 4320, 60) == sm8750video::hevc::level(183));
    assert(EncSettings::autoHevcLevel(8192, 256, 30) == sm8750video::hevc::level(150)); // 8192 > sqrt(8 * 2228224)

    auto setStr = [&](const char *k, const char *val) {
      Plist p; uint8_t b[256]; const uint32_t n = p.write(p.string(val), b, sizeof b);
      PlistView pv; assert(pv.parse(b, n));
      return st.applyProperty(k, pv, pv.topObject);
    };
    assert(setStr("H264EntropyMode", "CABAC") == -12900);
    assert(setStr("ProfileLevel", "HEVC_Main12_AutoLevel") == -12902);
    assert(setStr("ProfileLevel", "HEVC_Main444_AutoLevel") == -12902);
    assert(setStr("ProfileLevel", "HEVC_Main_7_0") == -12902);
    assert(setStr("ProfileLevel", "HEVC_Main_1_0") == 0 && st.toHfiParams().level == sm8750video::hevc::level(30));
    assert(setStr("ProfileLevel", "HEVC_Main10_6_2") == 0 && st.toHfiParams().level == sm8750video::hevc::level(186));
    assert(setStr("ProfileLevel", "HEVC_Main10_5_1") == 0);
    assert(st.bitDepth == 10 && st.toHfiParams().profile == 2 && st.toHfiParams().bitDepth == 10 &&
           st.toHfiParams().level == sm8750video::hevc::level(153));
    assert(setStr("ProfileLevel", "HEVC_Main_4_1") == 0);
    assert(st.bitDepth == 8 && st.toHfiParams().profile == 0 && st.toHfiParams().level == sm8750video::hevc::level(123));
    st.width = 7680; st.height = 4320;
    assert(setStr("ProfileLevel", "HEVC_Main10_AutoLevel") == -12902 && st.bitDepth == 8);
    assert(setStr("ProfileLevel", "HEVC_Main_AutoLevel") == 0);
    // Verify H.264 autoLevel (up to 6.0 for 4K120) and exact macOS SDK ProfileLevel acceptance/rejection.
    {
      assert(EncSettings::autoLevel(3840, 2160, 60) == 16);
      assert(EncSettings::autoLevel(3840, 2160, 120) == 17);
      assert(EncSettings::autoLevel(7680, 4320, 30) == 17);
      assert(EncSettings::autoLevel(4096, 128, 30) == 11); // 256 macroblocks > sqrt(8 * 3600)
      EncSettings avcSt; avcSt.width = 1920; avcSt.height = 1080; avcSt.fps = 30;
      auto setAvc = [&](const char *val) {
        Plist p; uint8_t b[256]; const uint32_t n = p.write(p.string(val), b, sizeof b);
        PlistView pv; assert(pv.parse(b, n));
        return avcSt.applyProperty("ProfileLevel", pv, pv.topObject);
      };
      assert(setAvc("H264_Baseline_1_0") == -12902);
      assert(setAvc("H264_Baseline_1_b") == -12902);
      assert(setAvc("H264_Main_1_3") == -12902);
      assert(setAvc("H264_High_6_2") == -12902);
      assert(setAvc("H264_ConstrainedBaseline_3_1") == -12902);
      assert(setAvc("H264_Baseline_1_3") == 0 && avcSt.toHfiParams().level == 4);
      assert(setAvc("H264_High_5_2") == 0 && avcSt.toHfiParams().level == 16);
      assert(setAvc("H264_High_AutoLevel") == 0 && avcSt.toHfiParams().level == 11);
    }
    // Verify esup ProfileLevel Enumeration + SupportedValueList for both HEVC (2 SDK values) and
    // H.264 (33 SDK values), fitting inside the 2048-byte esup reply buffer and matching applyProperty().
    for (bool hevcMode : {false, true}) {
      Plist sp; uint8_t sb[2048];
      const int root = supportedProperties(sp, hevcMode);
      assert(root >= 0);
      const uint32_t sn = sp.write(root, sb, sizeof sb);
      assert(sn > 100 && sn <= sizeof(sb) - 96);
      PlistView spv; assert(spv.parse(sb, sn));
      bool sawEnum = false;
      assert(spv.forEachDict(spv.topObject, [&](const char *k, uint64_t v) {
        if (!strcmp(k, "ProfileLevel")) {
          bool isEnum = false;
          uint32_t cnt = 0;
          assert(spv.forEachDict(v, [&](const char *pk, uint64_t pvRef) {
            char s[32] = {};
            if (!strcmp(pk, "PropertyType") && spv.asString(pvRef, s, sizeof s) && !strcmp(s, "Enumeration")) isEnum = true;
            if (!strcmp(pk, "SupportedValueList")) {
              uint64_t refs[40] = {};
              assert(spv.arrayItems(pvRef, refs, 40, cnt) && cnt == (hevcMode ? 2u : 33u));
              for (uint32_t i = 0; i < cnt; ++i) {
                char ps[64] = {}; assert(spv.asString(refs[i], ps, sizeof ps));
                EncSettings chk; chk.configureCodec(hevcMode);
                Plist p1; uint8_t b1[128]; const uint32_t n1 = p1.write(p1.string(ps), b1, sizeof b1);
                PlistView pv1; assert(pv1.parse(b1, n1));
                assert(chk.applyProperty("ProfileLevel", pv1, pv1.topObject) == 0);
              }
            }
            return true;
          }));
          assert(isEnum && cnt == (hevcMode ? 2u : 33u));
          sawEnum = true;
        }
        return true;
      }));
      assert(sawEnum);
    }
    Plist cp; int outNode = -1;
    assert(st.copyProperty("H264EntropyMode", true, cp, outNode) == -12900);

    // Verify Epba pixel formats: omit PlaneAlignment and use BytesPerRowAlignment=16
    // so standard macOS IOSurfaces (offset 0x200) bypass userspace VTPixelTransfer copy.
    for (bool hevcMode : {false, true}) {
      Plist ep; uint8_t eb[512];
      const uint32_t en = ep.write(pixelBufferAttributes(ep, 1920, 1080, hevcMode), eb, sizeof eb);
      PlistView epv; assert(epv.parse(eb, en));
      bool sawX420 = false, sawXf20 = false, saw420v = false, saw420f = false, sawPlaneAlign = false;
      int64_t alignVal = 0;
      assert(epv.forEachDict(epv.topObject, [&](const char *k, uint64_t v) {
        if (!strcmp(k, "PixelFormatType")) {
          uint64_t refs[4] = {}; uint32_t cnt = 0;
          assert(epv.arrayItems(v, refs, 4, cnt) && cnt == (hevcMode ? 4u : 2u));
          for (uint32_t i = 0; i < cnt; ++i) {
            int64_t f = 0; assert(epv.asInt(refs[i], f));
            if (uint32_t(f) == cc("x420")) sawX420 = true;
            if (uint32_t(f) == cc("xf20")) sawXf20 = true;
            if (uint32_t(f) == cc("420v")) saw420v = true;
            if (uint32_t(f) == cc("420f")) saw420f = true;
          }
        }
        if (!strcmp(k, "BytesPerRowAlignment")) assert(epv.asInt(v, alignVal));
        if (!strcmp(k, "PlaneAlignment")) sawPlaneAlign = true;
        return true;
      }));
      assert(alignVal == 16 && !sawPlaneAlign);
      assert(saw420v && saw420f);
      if (hevcMode) assert(sawX420 && sawXf20);
      else          assert(!sawX420 && !sawXf20);
    }

    // ProfileLevel mutation from HEVC_Main_4_1 -> HEVC_Main10_AutoLevel once locked returns -12901.
    {
      Plist p; uint8_t b[256];
      const uint32_t n = p.write(p.string("HEVC_Main10_AutoLevel"), b, sizeof b);
      PlistView pv; assert(pv.parse(b, n));
      assert(st.applyProperty("ProfileLevel", pv, pv.topObject, true) == -12901);
      assert(st.bitDepth == 8 && st.toHfiParams().bitDepth == 8);
    }
  }

  // 3. Real HEVC Annex-B (AUD + VPS + SPS + PPS + Filler + IDR_W_RADL) -> HVCC + hvcC,
  //    reverse-verified through Sm8750VideoHEVC.h::config() & accessUnit() AND vtcontract::sampleFormat()!
  {
    hevcfixture::Fixture fx(8, true, 1920, 1080, 120);
    const auto idrSlice = fx.slice(19, 2); // IDR_W_RADL
    const auto pSlice = fx.slice(1, 1);    // TRAIL_R
    const auto craSlice = fx.slice(21, 2); // CRA_NUT

    std::vector<uint8_t> annexb;
    auto putSc = [&](const uint8_t *nal, size_t len) {
      annexb.insert(annexb.end(), {0, 0, 0, 1});
      annexb.insert(annexb.end(), nal, nal + len);
    };
    const uint8_t aud[] = {0x46, 0x01, 0x10};    // AUD (type 35) -> must be dropped
    const uint8_t filler[] = {0x4c, 0x01, 0xff}; // FD (type 38) -> must be dropped
    putSc(aud, sizeof aud);
    putSc(fx.vps.data(), fx.vps.size());
    putSc(fx.sps.data(), fx.sps.size());
    putSc(fx.pps.data(), fx.pps.size());
    putSc(filler, sizeof filler);
    putSc(idrSlice.data(), idrSlice.size());

    HevcParamSets ps;
    uint8_t hvcc[4096];
    uint32_t hvccLen = 0;
    bool isSync = false, psUpd = false;
    assert(convertHevcAnnexBToHvcc(annexb.data(), uint32_t(annexb.size()),
                                   hvcc, sizeof hvcc, hvccLen, ps, isSync, psUpd));
    assert(isSync && psUpd && ps.valid());
    hevcfixture::Bytes expectedHvcc;
    hevcfixture::append(expectedHvcc, idrSlice);
    assert(hvccLen == expectedHvcc.size() && memcmp(hvcc, expectedHvcc.data(), hvccLen) == 0);

    uint8_t hvcC[kMaxHvcC];
    const uint32_t hvcCLen = buildHvcC(ps, hvcC, sizeof hvcC);
    assert(hvcCLen == fx.hvcc.size());
    assert(memcmp(hvcC, fx.hvcc.data(), hvcCLen) == 0);

    // Reverse-validate through existing Sm8750VideoHEVC.h admission parser!
    sm8750video::hevc::Config cfg;
    assert(sm8750video::hevc::config(hvcC, hvcCLen, cfg));
    assert(cfg.s.width == 1920 && cfg.s.height == 1080 && cfg.s.depth == 8);
    assert(cfg.hfiProfile() == 0 && cfg.hfiTier() == 0 && cfg.hfiLevel() == 5);
    assert(sm8750video::hevc::accessUnit(hvcc, hvccLen) == 19);

    // Serialize HEVC IDR sbuf and reverse-validate through vtcontract::sampleFormat()!
    codec::Config decodedCfg;
    assert(codec::parseHevc(hvcC, hvcCLen, decodedCfg));
    Time pts{0, 90000, 1, 0}, dur{3000, 90000, 1, 0};
    uint8_t sbuf[4096];
    const uint32_t sbufLen = serializeSampleBuffer(
      hvcc, hvccLen, hvcC, hvcCLen, 1920, 1080, pts, dur, true, true, nullptr, sbuf, sizeof sbuf, true);
    assert(sbufLen > 0);
    Atom sbufAtom, fdscAtom;
    assert(vtcontract::unique(sbuf, sbufLen, cc("sbuf"), sbufAtom));
    assert(vtcontract::unique(sbufAtom.body, sbufAtom.size, cc("fdsc"), fdscAtom));
    assert(vtcontract::sampleFormat(fdscAtom, decodedCfg));

    // Verify TRAIL_R P-frame is non-sync and CRA_NUT is sync.
    std::vector<uint8_t> pAnnex{0, 0, 0, 1};
    pAnnex.insert(pAnnex.end(), pSlice.begin(), pSlice.end());
    uint32_t pLen = 0; bool pSync = true, pUpd = true;
    assert(convertHevcAnnexBToHvcc(pAnnex.data(), uint32_t(pAnnex.size()),
                                   hvcc, sizeof hvcc, pLen, ps, pSync, pUpd));
    assert(!pSync && !pUpd);
    assert(sm8750video::hevc::accessUnit(hvcc, pLen) == 1);

    std::vector<uint8_t> craAnnex{0, 0, 0, 1};
    craAnnex.insert(craAnnex.end(), craSlice.begin(), craSlice.end());
    bool craSync = false, craUpd = false;
    assert(convertHevcAnnexBToHvcc(craAnnex.data(), uint32_t(craAnnex.size()),
                                   hvcc, sizeof hvcc, pLen, ps, craSync, craUpd));
    assert(craSync);

    // Verify HEVC Efds message carries ,cod='hvc1' and valid ,ext plist.
    const uint8_t sessUuid[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    EncSettings st; st.configureCodec(true);
    uint8_t efds[1536];
    auto efdsP = std::make_unique<Plist>();
    const uint32_t efdsLen = buildEfdsMessage(*efdsP, sessUuid, 202, 1920, 1080, hvcC, hvcCLen, st, efds, sizeof efds, true);
    assert(efdsLen > HeaderBytes && vtcontract::message(efds, efdsLen));
    int32_t cod = 0;
    assert(paramS32(efds, efdsLen, cc(",cod"), cod) && uint32_t(cod) == cc("hvc1"));
  }

  // 4. Real HEVC 10-bit Main10 Annex-B -> HVCC + 10-bit hvcC, reverse-verified by Sm8750VideoHEVC.h!
  {
    hevcfixture::Fixture fx10(10, true, 3840, 2160, 153);
    const auto idr10 = fx10.slice(19, 2);
    std::vector<uint8_t> annexb;
    auto putSc = [&](const std::vector<uint8_t> &n) {
      annexb.insert(annexb.end(), {0, 0, 0, 1});
      annexb.insert(annexb.end(), n.begin(), n.end());
    };
    putSc(fx10.vps); putSc(fx10.sps); putSc(fx10.pps); putSc(idr10);

    HevcParamSets ps; uint8_t hvcc[4096]; uint32_t hvccLen = 0; bool isSync = false, psUpd = false;
    assert(convertHevcAnnexBToHvcc(annexb.data(), uint32_t(annexb.size()), hvcc, sizeof hvcc, hvccLen, ps, isSync, psUpd));
    assert(isSync && psUpd && ps.valid());
    uint8_t hvcC[kMaxHvcC];
    const uint32_t hvcCLen = buildHvcC(ps, hvcC, sizeof hvcC);
    assert(hvcCLen == fx10.hvcc.size() && memcmp(hvcC, fx10.hvcc.data(), hvcCLen) == 0);
    assert((hvcC[1] & 31) == 2 && (hvcC[17] & 7) == 2 && (hvcC[18] & 7) == 2); // Main10 + 10-bit luma/chroma

    sm8750video::hevc::Config cfg;
    assert(sm8750video::hevc::config(hvcC, hvcCLen, cfg));
    assert(cfg.s.depth == 10 && cfg.hfiProfile() == 2 && cfg.hfiLevel() == 8 && cfg.s.width == 3840 && cfg.s.height == 2160);
    assert(sm8750video::hevc::accessUnit(hvcc, hvccLen) == 19);
  }
  std::printf("vt_enc_host: HEVC 8+10-bit encs, settings, Annex-B -> HVCC/hvcC (Sm8750VideoHEVC.h) & sbuf PASS\n");
}

void testEfdsAndEemtFragmentation()
{
  const uint8_t sessUuid[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
  const uint8_t inUuid[16] = {0xaa,0xbb,0xcc,1,2,3,4,5,6,7,8,9,10,11,12,13};

  // 1. Efds wire message layout check (,cod, ,wdt, ,hgt, ,ext).
  {
    const uint8_t dummyAvcC[16] = {1, 0x64, 0, 0x28, 0xff, 0xe1, 0, 4, 0x67, 0x64, 0, 0x28, 1, 0, 2, 0x68};
    EncSettings st;
    st.hasColorPrimaries = true; strcpy(st.colorPrimaries, "ITU_R_709_2");
    uint8_t msg[1024];
    auto efdsP = std::make_unique<Plist>();
    const uint32_t len = buildEfdsMessage(*efdsP, sessUuid, 201, 1920, 1080, dummyAvcC, sizeof dummyAvcC, st, msg, sizeof msg);
    assert(len > HeaderBytes && vtcontract::message(msg, len));
    Header h;
    assert(header(msg, len, h) && h.type == cc("Efds") && h.flags == FlagHostRequest && h.request == 201);
    int32_t cod = 0, w = 0, ht = 0;
    assert(paramS32(msg, len, cc(",cod"), cod) && uint32_t(cod) == cc("avc1"));
    assert(paramS32(msg, len, cc(",wdt"), w) && w == 1920);
    assert(paramS32(msg, len, cc(",hgt"), ht) && ht == 1080);
    Param ext;
    assert(param(msg, len, cc(",ext"), ext) && ext.type == cc("=pls"));
    PlistView pv;
    assert(pv.parse(ext.value, ext.size));
  }

  // 2. Large 500 KiB sbuf fragments cleanly into <= 16 KiB Eemt chunks and reassembles byte-for-byte!
  {
    std::vector<uint8_t> bigSbuf(500 * 1024);
    for (size_t i = 0; i < bigSbuf.size(); ++i) bigSbuf[i] = uint8_t((i * 131u + 7u) & 0xffu);
    uint8_t chunk[kEemtChunkLimit];
    std::vector<uint8_t> reassembled;
    unsigned chunkCount = 0;
    bool sawFinal = false;

    const bool ok = emitEemt(
      sessUuid, 305, 1000, 0, 1u, inUuid, bigSbuf.data(), uint32_t(bigSbuf.size()), chunk,
      [&](const uint8_t *bytes, uint32_t n, bool isFinal) {
        assert(n <= kEemtChunkLimit && vtcontract::message(bytes, n));
        Header h;
        assert(header(bytes, n, h) && h.type == cc("Eemt"));
        if (isFinal) {
          assert(h.flags == FlagHostRequest && h.request == 305);
          sawFinal = true;
        } else {
          assert(h.flags == FlagFragment && h.request == 0);
        }
        if (chunkCount == 0) {
          int64_t tok = 0; int32_t err = -1, efl = 0; Param uui;
          assert(paramS64(bytes, n, cc(",frm"), tok) && tok == 1000);
          assert(paramS32(bytes, n, cc(",err"), err) && err == 0);
          assert(paramS32(bytes, n, cc(",efl"), efl) && efl == 1);
          assert(param(bytes, n, cc(",uui"), uui) && uui.size == 16 && memcmp(uui.value, inUuid, 16) == 0);
        }
        Param sbf;
        assert(param(bytes, n, cc(",sbf"), sbf) && sbf.type == cc("=sbf") && sbf.size > 0);
        reassembled.insert(reassembled.end(), sbf.value, sbf.value + sbf.size);
        ++chunkCount;
        return true;
      });
    assert(ok && sawFinal && chunkCount >= 31);
    assert(reassembled == bigSbuf);
  }

  // 3. Small sbuf emits in a single unfragmented Eemt chunk.
  {
    const uint8_t small[128] = {1, 2, 3, 4};
    uint8_t chunk[kEemtChunkLimit];
    unsigned count = 0;
    assert(emitEemt(sessUuid, 306, 1001, 0, 1u, inUuid, small, sizeof small, chunk,
                    [&](const uint8_t *bytes, uint32_t n, bool isFinal) {
                      Header h;
                      assert(header(bytes, n, h) && h.flags == FlagHostRequest && h.request == 306 && isFinal);
                      ++count;
                      return true;
                    }));
    assert(count == 1);
  }
  std::printf("vt_enc_host: Efds & 16 KiB Eemt fragmentation PASS\n");
}

void testSurfaceCopy()
{
  session::EncGeometry g;
  assert(g.configure(320, 240));
  for (uint32_t fmt : {cc("420v"), cc("420f")}) {
    vtcontract::Surface s;
    s.id = 7;
    s.format = fmt;
    s.planes = 2;
    s.plane[0] = {320, 240, 0, 352, 0};          // padded stride 352 != HFI stride 384
    s.plane[1] = {160, 120, 352 * 240, 352, 0};
    s.size = 352 * 360;

    std::vector<uint8_t> src(s.size, 0);
    for (uint32_t y = 0; y < 240; ++y)
      for (uint32_t x = 0; x < 320; ++x)
        src[s.plane[0].offset + y * 352 + x] = uint8_t((x + y) & 0xff);
    for (uint32_t y = 0; y < 120; ++y)
      for (uint32_t x = 0; x < 320; ++x)
        src[s.plane[1].offset + y * 352 + x] = uint8_t((0x80 + x - y) & 0xff);

    std::vector<uint8_t> raw(g.raw, 0);
    assert(copySurfaceToRaw(s, src.data(), g, raw.data(), uint32_t(raw.size())));
    for (uint32_t y = 0; y < 240; ++y)
      for (uint32_t x = 0; x < 320; ++x)
        assert(raw[y * g.stride + x] == uint8_t((x + y) & 0xff));
    for (uint32_t y = 0; y < 120; ++y)
      for (uint32_t x = 0; x < 320; ++x)
        assert(raw[g.uvOffset + y * g.stride + x] == uint8_t((0x80 + x - y) & 0xff));

    // Reject nonlinear or unsupported format (BGRA).
    s.plane[0].nonlinear = 1;
    assert(!copySurfaceToRaw(s, src.data(), g, raw.data(), uint32_t(raw.size())));
    s.plane[0].nonlinear = 0;
    s.format = cc("BGRA");
    assert(!copySurfaceToRaw(s, src.data(), g, raw.data(), uint32_t(raw.size())));
    s.format = cc("x420");
    assert(!copySurfaceToRaw(s, src.data(), g, raw.data(), uint32_t(raw.size())));
  }

  // P010 10-bit (x420 / xf20) 16-bit/sample active-plane copy into 256-byte aligned HFI RAW buffer.
  session::EncGeometry g10;
  assert(g10.configure(320, 240, false, false, true, 10));
  for (uint32_t fmt : {cc("x420"), cc("xf20")}) {
    const uint32_t srcStride = 704; // padded > 640 (320 * 2)
    vtcontract::Surface s;
    s.id = 8; s.format = fmt; s.planes = 2;
    s.plane[0] = {320, 240, 0, srcStride, 0};
    s.plane[1] = {160, 120, uint64_t(srcStride) * 240, srcStride, 0};
    s.size = uint64_t(srcStride) * 360;
    std::vector<uint8_t> src(size_t(s.size), 0), raw(g10.raw, 0);
    for (uint32_t y = 0; y < 240; ++y)
      for (uint32_t x = 0; x < 640; ++x) src[y * srcStride + x] = uint8_t((x * 3 + y) & 0xff);
    for (uint32_t y = 0; y < 120; ++y)
      for (uint32_t x = 0; x < 640; ++x) src[s.plane[1].offset + y * srcStride + x] = uint8_t((0x40 + x - y) & 0xff);
    assert(copySurfaceToRaw(s, src.data(), g10, raw.data(), uint32_t(raw.size())));
    for (uint32_t y = 0; y < 240; ++y)
      for (uint32_t x = 0; x < 640; ++x) assert(raw[y * g10.stride + x] == uint8_t((x * 3 + y) & 0xff));
    for (uint32_t y = 0; y < 120; ++y)
      for (uint32_t x = 0; x < 640; ++x) assert(raw[g10.uvOffset + y * g10.stride + x] == uint8_t((0x40 + x - y) & 0xff));
    // Verify cross-depth surface conversion: 420v (NV12) -> P010 and x420 (P010) -> NV12.
    s.format = cc("420v");
    s.plane[0] = {320, 240, 0, 352, 0};
    s.plane[1] = {160, 120, 352 * 240, 352, 0};
    s.size = 352 * 360;
    std::vector<uint8_t> nvSrc(s.size, 0x9a);
    std::fill(raw.begin(), raw.end(), 0);
    assert(copySurfaceToRaw(s, nvSrc.data(), g10, raw.data(), uint32_t(raw.size())));
    assert(raw[0] == 0x00 && raw[1] == 0x9a && raw[g10.uvOffset] == 0x00 && raw[g10.uvOffset + 1] == 0x9a);

    s.format = cc("x420");
    s.plane[0] = {320, 240, 0, srcStride, 0};
    s.plane[1] = {160, 120, srcStride * 240, srcStride, 0};
    s.size = srcStride * 360;
    std::fill(raw.begin(), raw.end(), 0);
    assert(copySurfaceToRaw(s, src.data(), g, raw.data(), uint32_t(raw.size())));
    for (uint32_t y = 0; y < 240; ++y)
      for (uint32_t x = 0; x < 320; ++x) assert(raw[y * g.stride + x] == src[y * srcStride + x * 2 + 1]);

    // Padded decoder output (e.g. ExtendedPixelsBottom=16: 320x256 for 320x240 active) is accepted;
    // excessive padding or undersized planes are rejected.
    vtcontract::Surface padded{};
    padded.format = cc("420v");
    padded.planes = 2;
    padded.plane[0] = {384, 256, 512, 384, 0};
    padded.plane[1] = {192, 128, 512 + 384 * 256, 384, 0};
    padded.size = 512 + 384 * 384;
    assert(validEncodeSurface(padded, 320, 240));
    std::vector<uint8_t> padSrc(size_t(padded.size), 0x44);
    assert(copySurfaceToRaw(padded, padSrc.data(), g, raw.data(), uint32_t(raw.size())));
    assert(raw[0] == 0x44 && raw[g.uvOffset] == 0x44);
    padded.plane[0].height = 400; // exceeds coded padding bound
    assert(!validEncodeSurface(padded, 320, 240));
    padded.plane[0].height = 238; // smaller than active height
    assert(!validEncodeSurface(padded, 320, 240));
    // Verify vtcontract::surface() invariants enforced via validEncodeSurface():
    // overlapping Y/UV planes, odd plane-0 height, mismatched plane-1 dimensions, and odd 10-bit alignment.
    {
      vtcontract::Surface bad = padded;
      bad.plane[0] = {384, 256, 512, 384, 0};
      bad.plane[1] = {192, 128, 512 + 384 * 100, 384, 0}; // overlaps Y plane
      assert(!validEncodeSurface(bad, 320, 240));
      bad.plane[1].offset = 512 + 384 * 256;
      bad.plane[0].height = 241; // odd plane-0 height
      assert(!validEncodeSurface(bad, 320, 240));
      bad.plane[0].height = 256;
      bad.plane[1].width = 160; // != plane[0].width / 2
      assert(!validEncodeSurface(bad, 320, 240));
      vtcontract::Surface bad10{};
      bad10.format = cc("x420"); bad10.planes = 2;
      bad10.plane[0] = {320, 240, 1, 640, 0}; // odd 10-bit offset
      bad10.plane[1] = {160, 120, 1 + 640 * 240, 640, 0};
      bad10.size = 1 + 640 * 360;
      assert(!validEncodeSurface(bad10, 320, 240, 10));
    }

    // Segmented physical-aperture copy parity across odd/4096-byte page boundaries (NV12, P010, cross-depth).
    for (uint32_t segStep : {4096u, 333u}) {
      auto makeWin = [&](const std::vector<uint8_t> &buf) {
        return [&buf, segStep](uint64_t off, const uint8_t *&va, uint64_t &len) -> bool {
          if (off >= buf.size()) return false;
          const uint64_t rem = buf.size() - off;
          const uint64_t toBoundary = segStep - (off % segStep);
          va = buf.data() + off;
          len = rem < toBoundary ? rem : toBoundary;
          return true;
        };
      };
      // P010 -> P010
      s.format = cc("x420");
      s.plane[0] = {320, 240, 0, srcStride, 0};
      s.plane[1] = {160, 120, uint64_t(srcStride) * 240, srcStride, 0};
      s.size = uint64_t(srcStride) * 360;
      std::vector<uint8_t> refRaw(g10.raw, 0), segRaw(g10.raw, 0);
      assert(copySurfaceToRaw(s, src.data(), g10, refRaw.data(), uint32_t(refRaw.size())));
      assert(copySurfaceSegmentsToRaw(s, g10, segRaw.data(), uint32_t(segRaw.size()), makeWin(src)));
      assert(refRaw == segRaw);
      // P010 -> NV12 (exercises odd-byte cross-segment boundary)
      std::vector<uint8_t> ref8(g.raw, 0), seg8(g.raw, 0);
      assert(copySurfaceToRaw(s, src.data(), g, ref8.data(), uint32_t(ref8.size())));
      assert(copySurfaceSegmentsToRaw(s, g, seg8.data(), uint32_t(seg8.size()), makeWin(src)));
      assert(ref8 == seg8);
      // NV12 -> P010
      s.format = cc("420v");
      s.plane[0] = {320, 240, 0, 352, 0};
      s.plane[1] = {160, 120, 352 * 240, 352, 0};
      s.size = 352 * 360;
      std::fill(refRaw.begin(), refRaw.end(), 0);
      std::fill(segRaw.begin(), segRaw.end(), 0);
      assert(copySurfaceToRaw(s, nvSrc.data(), g10, refRaw.data(), uint32_t(refRaw.size())));
      assert(copySurfaceSegmentsToRaw(s, g10, segRaw.data(), uint32_t(segRaw.size()), makeWin(nvSrc)));
      assert(refRaw == segRaw);
    }

    // Physical-aperture cacheability guard: accept default/copyback runs, reject any WCOMB page in span.
    {
      constexpr unsigned kMask = 0x7u, kDef = 0u, kWb = 3u, kWcomb = 4u;
      auto allWb = [](uint64_t p) { return ((p >> 12) & 1u) ? kWb : kDef; };
      auto secondWc = [](uint64_t p) { return (p >> 12) == 0x11u ? kWcomb : kDef; };
      assert(cacheablePhysicalRun(0x10200ull, 8192u, allWb, kMask, kDef, kWb));
      assert(!cacheablePhysicalRun(0x10200ull, 8192u, secondWc, kMask, kDef, kWb)); // crosses into WC page 0x11
      assert(cacheablePhysicalRun(0x10200ull, 0x0e00u, secondWc, kMask, kDef, kWb)); // ends cleanly at 0x11000
      assert(!cacheablePhysicalRun(0x10200ull, 0x0e01u, secondWc, kMask, kDef, kWb)); // 1 byte into WC page 0x11
      assert(!cacheablePhysicalRun(0x10000ull, 0u, allWb, kMask, kDef, kWb));
    }
  }
  std::printf("vt_enc_host: NV12 420v/420f & P010 x420/xf20 active-plane copy PASS\n");
}

void testScalarBplistParity()
{
  // Verify zero-stack AtomBuf scalar bplist00 emitters match vtwire::Plist::write() byte-for-byte.
  for (bool v : {false, true}) {
    auto p = std::make_unique<Plist>();
    const int top = p->boolean(v);
    uint8_t ref[128] = {}, atomOut[128] = {};
    const uint32_t refLen = p->write(top, ref, sizeof ref);
    AtomBuf ab{atomOut, sizeof atomOut, 0, true};
    ab.boolPlistAtom(cc("bulv"), v);
    assert(ab.good && ab.len == 8 + refLen && memcmp(atomOut + 8, ref, refLen) == 0);
  }
  const char *strs[] = {"", "H.264", "12345678901234", "123456789012345", "CVImageBufferColorPrimaries"};
  for (const char *s : strs) {
    auto p = std::make_unique<Plist>();
    const int top = p->string(s);
    uint8_t ref[512] = {}, atomOut[512] = {};
    const uint32_t refLen = p->write(top, ref, sizeof ref);
    AtomBuf ab{atomOut, sizeof atomOut, 0, true};
    ab.stringPlistAtom(cc("strk"), s);
    assert(ab.good && ab.len == 8 + refLen && memcmp(atomOut + 8, ref, refLen) == 0);
  }
  const uint32_t dataLens[] = {0u, 14u, 15u, 48u, 255u, 256u, 320u};
  for (uint32_t dl : dataLens) {
    std::vector<uint8_t> blob(dl ? dl : 1u, 0);
    for (uint32_t i = 0; i < dl; ++i) blob[i] = uint8_t((i * 37 + 11) & 0xffu);
    auto p = std::make_unique<Plist>();
    const int top = p->data(blob.data(), dl);
    uint8_t ref[1024] = {}, atomOut[1024] = {};
    const uint32_t refLen = p->write(top, ref, sizeof ref);
    AtomBuf ab{atomOut, sizeof atomOut, 0, true};
    ab.dataPlistAtom(cc("datv"), blob.data(), dl);
    assert(ab.good && ab.len == 8 + refLen && memcmp(atomOut + 8, ref, refLen) == 0);
  }
  std::printf("vt_enc_host: zero-stack scalar bplist00 parity PASS\n");
}

} // namespace

int main()
{
  testInventoryAndProperties();
  testAnnexBAndAvccAndSbuf();
  testHevcSettingsAnnexBHvcCAndSbuf();
  testEfdsAndEemtFragmentation();
  testSurfaceCopy();
  testScalarBplistParity();
  std::printf("vt_enc_host: ALL PASS\n");
  return 0;
}
