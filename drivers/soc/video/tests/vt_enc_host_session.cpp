// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026 OnePlus Pad 2 Pro macOS Port Contributors.
// Host ASan+UBSan end-to-end state-machine test for vt/Sm8750VideoVTEncHost.cpp:
// tests +enc, esup, eset/emul/ecop, esta->Epba->esta, epfr, efrm->Efds->Eemt
// (both single-chunk and >16 KiB fragmented), ecfr, einv, -enc, busy core (-12915),
// and explicit rejection of multi-pass/tile messages (-12910).
#include <algorithm>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

#include "EncHostFixture.h"
#include "vt/Sm8750VideoVTEncHost.h"
#include "vt/Sm8750VideoVTEncoder.h"
#include "vt/Sm8750VideoVTCallerSurface.h"
#include "GpuFrame.h"
#include "VideoFixture.h"
#include "HEVCFixture.h"

// Minimal host runtime backing for IOKit/XNU shims (provided via -I test_stubs).
namespace host_stub {

// IOSurface admits only `owner` to the surface. Its memory starts with allocOffset guard bytes (0xee)
// ahead of the pixels (0x55), so a read that ignores the allocation offset shows up in the RAW buffer.
struct FakeSurface {
  uint32_t id = 0;
  uint32_t width = 320, height = 240;
  uint32_t format = vtwire::cc("420v");
  void *owner = nullptr;
  uint64_t allocOffset = 4096;
  std::vector<uint8_t> data;
};
static int gClientTag, gOtherTag;
static void *const kClientTask = &gClientTag;  // the task that opened the user client
static void *const kOtherTask = &gOtherTag;

static std::mutex gNativeMtx;
static std::condition_variable gNativeCv;
static uint32_t gEventSeq = 0;
static bool gNativeReady = true;
static bool gForceBusy = false;
static bool gInjectNativeError = false;
static bool gForceLargeBs = false;
static bool gActiveHevc = false;
static uint32_t gActiveDepth = 8;
static uint32_t gNextSid = 0x56360100u;
static uint32_t gActiveSid = 0;
static sm8750video::session::EncGeometry gGeom;
static std::vector<uint8_t> gRawArena[4];
static std::vector<uint8_t> gBsArena[4];
static bool gRawBusy[4] = {};
static uint32_t gRawSlotLimit = 4;
static bool gHoldRawOnSubmit = false;
static unsigned gWaitCalls = 0;
static unsigned gAcquireBusyCalls = 0;
static std::vector<std::pair<uint32_t, uint64_t>> gHeldRawQueue;
static std::vector<uint64_t> gReadyTokens;
static std::vector<uint32_t> gSubmittedColorInfos;
static std::vector<sm8750video::session::EncFrame> gSubmittedOptions;
static sm8750video::session::EncParams gParams;
static unsigned gSubmittedFrames = 0;
static unsigned gClosedCount = 0;
static FakeSurface gFakeSurface;
static unsigned gLookups = 0, gRefusals = 0, gHeld = 0, gLocks = 0, gUnlocks = 0, gForeignRaw = 0;
static IOReturn gNextLockResult = kIOReturnSuccess;
static void *gLookupTask = nullptr;
static uint32_t gLockOptions = ~0u;

inline uint64_t hostNowUs()
{
  return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
}

void reset(bool forceBusy = false, bool largeBs = false, bool nativeErr = false, bool main10 = false)
{
  std::lock_guard<std::mutex> lk(gNativeMtx);
  gNativeReady = true;
  gForceBusy = forceBusy;
  gInjectNativeError = nativeErr;
  gForceLargeBs = largeBs;
  gRawSlotLimit = 4;
  gHoldRawOnSubmit = false;
  gWaitCalls = 0;
  gAcquireBusyCalls = 0;
  gHeldRawQueue.clear();
  gActiveHevc = false;
  gActiveDepth = main10 ? 10 : 8;
  gActiveSid = 0;
  for (int i = 0; i < 4; ++i) gRawBusy[i] = false;
  gReadyTokens.clear();
  gSubmittedColorInfos.clear();
  gSubmittedOptions.clear();
  gSubmittedFrames = 0;
  gFakeSurface.id = 77;
  gFakeSurface.width = 320;
  gFakeSurface.height = 240;
  gFakeSurface.format = main10 ? vtwire::cc("x420") : vtwire::cc("420v");
  gFakeSurface.owner = kClientTask;
  gFakeSurface.data.assign(gFakeSurface.allocOffset, 0xee);
  gFakeSurface.data.resize(gFakeSurface.allocOffset + (main10 ? 768 : 384) * 360, 0x55);
  gLookups = gRefusals = gLocks = gUnlocks = gForeignRaw = 0;
  gNextLockResult = kIOReturnSuccess;
  gLookupTask = nullptr;
  gLockOptions = ~0u;
}

void completeNextHeldRaw()
{
  {
    std::lock_guard<std::mutex> lk(gNativeMtx);
    assert(!gHeldRawQueue.empty());
    const auto item = gHeldRawQueue.front();
    gHeldRawQueue.erase(gHeldRawQueue.begin());
    gRawBusy[item.first] = false;
    gReadyTokens.push_back(item.second);
    ++gEventSeq;
  }
  gNativeCv.notify_all();
}

// Every input read went through IOSurface with the client's task, inside a read-only device lock, from
// the pixels at the allocation offset, and no surface is left held.
void checkSurfaceUse()
{
  std::lock_guard<std::mutex> lk(gNativeMtx);
  assert(gLookups >= 1 && gRefusals == 0 && gLookupTask == kClientTask);
  assert(gLocks == gLookups && gUnlocks == gLocks && gLockOptions == sm8750video::vtsurface::kLockReadOnly);
  assert(gForeignRaw == 0 && gHeld == 0);
}

} // namespace host_stub

namespace host_stub {
struct FakeSurfaceObject : OSObject {
  FakeSurface surface;
  IOMemoryDescriptor memory;
  // The GPU still draws it: its pixels are there once sm8750_gpu_frame_wait returned.
  explicit FakeSurfaceObject(const FakeSurface &s) : surface(s)
  {
    std::fill(surface.data.begin() + long(surface.allocOffset), surface.data.end(), uint8_t(0x11));
    memory.addr = surface.data.data();
    memory.len = surface.data.size();
    ++gHeld;
  }
  ~FakeSurfaceObject() override { --gHeld; }
  uint64_t rowBytes() const
  {
    return (surface.format == vtwire::cc("x420") || surface.format == vtwire::cc("xf20")) ? 768 : 384;
  }
};
const FakeSurfaceObject &fake(const OSObject *o) { return *static_cast<const FakeSurfaceObject *>(o); }
} // namespace host_stub

namespace sm8750video {
namespace vtsurface {
OSObject *rootLookupSurface(OSObject *, uint32_t id, task_t task)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  ++host_stub::gLookups;
  host_stub::gLookupTask = task;
  if (id != host_stub::gFakeSurface.id || task != host_stub::gFakeSurface.owner) {
    ++host_stub::gRefusals;
    return nullptr;
  }
  return new host_stub::FakeSurfaceObject(host_stub::gFakeSurface);
}
IOMemoryDescriptor *surfaceMemory(const OSObject *o)
{
  return const_cast<IOMemoryDescriptor *>(&host_stub::fake(o).memory);
}
uint64_t surfaceAllocOffset(const OSObject *o) { return host_stub::fake(o).surface.allocOffset; }
uint64_t surfaceAllocSize(const OSObject *o)
{
  return host_stub::fake(o).surface.data.size() - host_stub::fake(o).surface.allocOffset;
}
uint32_t surfacePixelFormat(const OSObject *o) { return host_stub::fake(o).surface.format; }
uint32_t surfacePlaneCount(const OSObject *) { return 2; }
uint64_t surfacePlaneWidth(const OSObject *o, uint32_t p) { return host_stub::fake(o).surface.width >> p; }
uint64_t surfacePlaneHeight(const OSObject *o, uint32_t p) { return host_stub::fake(o).surface.height >> p; }
uint64_t surfacePlaneOffset(const OSObject *o, uint32_t p)
{
  return p ? host_stub::fake(o).rowBytes() * host_stub::fake(o).surface.height : 0;
}
uint64_t surfacePlaneBytesPerRow(const OSObject *o, uint32_t) { return host_stub::fake(o).rowBytes(); }
uint8_t surfacePlaneCompression(const OSObject *, uint32_t) { return 0; }
IOReturn deviceLockSurface(OSObject *, uint32_t options)
{
  ++host_stub::gLocks;
  host_stub::gLockOptions = options;
  const IOReturn rc = host_stub::gNextLockResult;
  host_stub::gNextLockResult = kIOReturnSuccess;
  return rc;
}
IOReturn deviceUnlockSurface(OSObject *, uint32_t options)
{
  ++host_stub::gUnlocks;
  assert(options == host_stub::gLockOptions);
  return kIOReturnSuccess;
}
} // namespace vtsurface
} // namespace sm8750video

extern "C" {
int sm8750_gpu_frame_wait(GpuFrame *frame)
{
  auto *object = static_cast<host_stub::FakeSurfaceObject *>(const_cast<OSObject *>(static_cast<const OSObject *>(frame->surfaces[0])));
  assert(object && frame->deadline == UINT64_MAX);
  std::copy(host_stub::gFakeSurface.data.begin(), host_stub::gFakeSurface.data.end(), object->surface.data.begin());
  return kIOReturnSuccess;
}

bool sm8750_video_native_ready(void) { return host_stub::gNativeReady; }

uint32_t sm8750_video_native_event_seq(void)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  return host_stub::gEventSeq;
}

void sm8750_video_native_wake(void)
{
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    ++host_stub::gEventSeq;
  }
  host_stub::gNativeCv.notify_all();
}

int sm8750_video_native_wait(uint32_t seen, uint64_t deadlineUs)
{
  std::unique_lock<std::mutex> lk(host_stub::gNativeMtx);
  if (host_stub::gEventSeq != seen) return 0;
  ++host_stub::gWaitCalls;
  if (deadlineUs == UINT64_MAX) {
    host_stub::gNativeCv.wait(lk, [&] { return host_stub::gEventSeq != seen; });
    return 0;
  }
  const uint64_t now = host_stub::hostNowUs();
  if (now >= deadlineUs) return 1;
  const uint64_t waitUs = deadlineUs - now;
  const bool woke = host_stub::gNativeCv.wait_for(
    lk, std::chrono::microseconds(waitUs), [&] { return host_stub::gEventSeq != seen; });
  return woke ? 0 : 1;
}

uint64_t sm8750_video_native_enc_deadline_us(uint32_t session)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (session != host_stub::gActiveSid) return UINT64_MAX;
  if (!host_stub::gReadyTokens.empty()) return host_stub::hostNowUs();
  for (bool b : host_stub::gRawBusy) {
    if (b) return host_stub::hostNowUs() + 5000000ull;
  }
  return UINT64_MAX;
}

int sm8750_video_native_open(uint32_t *session)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (host_stub::gForceBusy || host_stub::gActiveSid) return -16;
  host_stub::gActiveSid = ++host_stub::gNextSid;
  *session = host_stub::gActiveSid;
  return 0;
}

int sm8750_video_native_enc_prepare(uint32_t session, const sm8750video::session::EncParams *params)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (!params || session != host_stub::gActiveSid) return -22;
  if (!host_stub::gGeom.configure(params->width, params->height, params->stage1,
                                  params->rateControl == 2 || params->rateControl == 3, params->hevc, params->bitDepth, params->ltrCount))
    return -22;
  host_stub::gParams = *params;
  host_stub::gActiveHevc = params->hevc;
  host_stub::gActiveDepth = params->bitDepth;
  for (int i = 0; i < 4; ++i) {
    host_stub::gRawArena[i].assign(host_stub::gGeom.raw, 0);
    host_stub::gBsArena[i].assign(host_stub::gGeom.bitstream, 0);
    host_stub::gRawBusy[i] = false;
  }
  return 0;
}

int sm8750_video_native_enc_acquire_input(uint32_t session, uint32_t *index, uint8_t **cpu, uint32_t *capacity)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (session != host_stub::gActiveSid) return -22;
  for (uint32_t i = 0; i < host_stub::gRawSlotLimit && i < 4; ++i) {
    if (!host_stub::gRawBusy[i]) {
      host_stub::gRawBusy[i] = true;
      *index = i;
      *cpu = host_stub::gRawArena[i].data();
      *capacity = uint32_t(host_stub::gRawArena[i].size());
      return 0;
    }
  }
  ++host_stub::gAcquireBusyCalls;
  return 1;
}

void sm8750_video_native_enc_abort_input(uint32_t session, uint32_t index)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (session == host_stub::gActiveSid && index < 4) host_stub::gRawBusy[index] = false;
}

int sm8750_video_native_enc_submit_input(uint32_t session, uint32_t index, uint64_t token, const sm8750video::session::EncFrame *frame)
{
  bool wake = false;
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    if (session != host_stub::gActiveSid || index >= 4 || !host_stub::gRawBusy[index]) return -22;
    const auto &raw = host_stub::gRawArena[index];
    if (raw.empty() || raw[0] == 0xee || std::count(raw.begin(), raw.end(), 0x55) == 0) ++host_stub::gForeignRaw;
    ++host_stub::gSubmittedFrames;
    host_stub::gSubmittedColorInfos.push_back(frame->colorInfo);
    host_stub::gSubmittedOptions.push_back(*frame);
    if (host_stub::gHoldRawOnSubmit) {
      host_stub::gHeldRawQueue.push_back({index, token});
    } else {
      host_stub::gRawBusy[index] = false;
      host_stub::gReadyTokens.push_back(token);
      ++host_stub::gEventSeq;
      wake = true;
    }
  }
  if (wake) host_stub::gNativeCv.notify_all();
  return 0;
}

int sm8750_video_native_enc_poll(uint32_t session, sm8750video::native::EncOutput *out)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (session != host_stub::gActiveSid) return -22;
  if (host_stub::gInjectNativeError) return -5;
  if (!out || host_stub::gReadyTokens.empty()) return 1;

  const uint64_t tok = host_stub::gReadyTokens.front();
  host_stub::gReadyTokens.erase(host_stub::gReadyTokens.begin());
  auto &bs = host_stub::gBsArena[0];
  if (host_stub::gActiveHevc) {
    (void)&hevcfixture::append;
    hevcfixture::Fixture fx(host_stub::gActiveDepth, true, 320, 240, 120);
    size_t total = 0;
    auto putNal = [&](const std::vector<uint8_t> &n) {
      static const uint8_t sc[4] = {0, 0, 0, 1};
      memcpy(bs.data() + total, sc, 4); total += 4;
      memcpy(bs.data() + total, n.data(), n.size()); total += n.size();
    };
    if (tok == 1000) {
      putNal(fx.vps); putNal(fx.sps); putNal(fx.pps); putNal(fx.slice(19, 2));
      if (host_stub::gForceLargeBs) {
        // Append 24 KiB PREFIX_SEI (type 39 -> header 0x4e, 0x01) to trigger >16 KiB Eemt fragmentation.
        const uint8_t sc[6] = {0, 0, 0, 1, 0x4e, 0x01};
        memcpy(bs.data() + total, sc, 6); total += 6;
        memset(bs.data() + total, 0xaa, 24 * 1024); total += 24 * 1024;
      }
    } else {
      putNal(fx.slice(1, 1));
    }
    out->bytes = uint32_t(total);
  } else if (tok == 1000) {
    // First frame: real Annex-B SPS+PPS+IDR from VideoFixture.h (+ optional SEI padding to force >16 KiB fragmentation).
    const size_t baseLen = sizeof(sm8750video::session::kAccessUnit);
    memcpy(bs.data(), sm8750video::session::kAccessUnit, baseLen);
    size_t total = baseLen;
    if (host_stub::gForceLargeBs) {
      // Append an SEI NALU (type 6) of 24 KiB so serialized sbuf exceeds 16 KiB and triggers fragmentation!
      const uint8_t sc[5] = {0, 0, 0, 1, 0x06};
      memcpy(bs.data() + total, sc, 5);
      total += 5;
      memset(bs.data() + total, 0xaa, 24 * 1024);
      total += 24 * 1024;
    }
    out->bytes = uint32_t(total);
  } else {
    // Subsequent frame: non-IDR P-slice Annex-B.
    const uint8_t p[] = {0, 0, 0, 1, 0x41, 0x9a, 0x24, 0x00, 0x80};
    memcpy(bs.data(), p, sizeof p);
    out->bytes = sizeof p;
  }
  out->cpu = bs.data();
  out->index = 0;
  out->flags = 0;
  out->token = tok;
  return 0;
}

int sm8750_video_native_enc_release_output(uint32_t session, uint32_t index)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  return (session == host_stub::gActiveSid && index < 4) ? 0 : -22;
}

void sm8750_video_native_enc_cancel(uint32_t) {}

int sm8750_video_native_enc_close(uint32_t session)
{
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  if (session == host_stub::gActiveSid) {
    host_stub::gActiveSid = 0;
    ++host_stub::gClosedCount;
  }
  return 0;
}
} // extern "C"

namespace {

using namespace vtwire;
using namespace sm8750video::vtenc;

struct OutMsg {
  std::vector<uint8_t> bytes;
};

struct Transport {
  std::mutex mtx;
  std::condition_variable cv;
  std::vector<OutMsg> msgs;
  void *sessionSlot = nullptr;
  HostCallbacks cb;
  unsigned epbaReplies = 0, efdsReplies = 0, eemtFinalCount = 0, eemtFragCount = 0;
  bool gotEstaOk = false, gotEcfrOk = false, gotEinvOk = false;
  int lastErr = 0;

  static bool sendCb(void *ctx, const uint8_t *bytes, uint32_t len)
  {
    auto *t = static_cast<Transport *>(ctx);
    std::vector<uint8_t> copy(bytes, bytes + len);
    Header h;
    assert(header(copy.data(), uint32_t(copy.size()), h));
    {
      std::lock_guard<std::mutex> lk(t->mtx);
      t->msgs.push_back(OutMsg{copy});
      if (h.type == cc("esta") && h.flags == FlagReply) {
        int32_t e = -1; paramS32(copy.data(), uint32_t(copy.size()), cc(",err"), e);
        t->lastErr = e;
        if (e == 0) t->gotEstaOk = true;
      } else if (h.type == cc("ecfr") && h.flags == FlagReply) {
        int32_t e = -1; paramS32(copy.data(), uint32_t(copy.size()), cc(",err"), e);
        t->lastErr = e;
        if (e == 0) t->gotEcfrOk = true;
      } else if (h.type == cc("einv") && h.flags == FlagReply) {
        int32_t e = -1; paramS32(copy.data(), uint32_t(copy.size()), cc(",err"), e);
        t->lastErr = e;
        if (e == 0) t->gotEinvOk = true;
      } else if (h.type == cc("Eemt") && h.flags == FlagFragment) {
        ++t->eemtFragCount;
      } else if (h.type == cc("Eemt") && h.flags == FlagHostRequest) {
        ++t->eemtFinalCount;
      }
    }
    t->cv.notify_all();
    return true;
  }

  // Pump pending host->guest requests (Epba, Efds, Eemt) by replying as Guest.
  void pumpGuestReplies(size_t &cursor)
  {
    for (;;) {
      std::vector<uint8_t> m;
      {
        std::lock_guard<std::mutex> lk(mtx);
        if (cursor >= msgs.size()) break;
        m = msgs[cursor++].bytes;
      }
      Header h;
      assert(header(m.data(), uint32_t(m.size()), h));
      if (h.flags == FlagHostRequest && (h.type == cc("Epba") || h.type == cc("Efds") || h.type == cc("Eemt"))) {
        uint8_t rep[128];
        Writer w(rep, sizeof rep);
        w.header(h.type, FlagGuestReply, h.uuid, h.request);
        w.s32(cc(",err"), 0);
        assert(sm8750_video_vtenc_message(&sessionSlot, &cb, rep, w.size(), nullptr, 0) == 0);
        if (h.type == cc("Epba")) ++epbaReplies;
        else if (h.type == cc("Efds")) ++efdsReplies;
      }
    }
  }
};

void runFullSession(bool largeFragmented, bool hevc = false, bool main10 = false)
{
  host_stub::reset(false, largeFragmented, false, main10);
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 1234};
  const uint8_t uuid[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
  uint64_t req = 1;
  size_t cursor = 0;

  // 1. Inventory check (uniformly exposes both H.264 and HEVC encoders).
  {
    Plist p;
    int entries[2] = {};
    assert(sm8750_video_vtenc_inventory(&p, entries, 2) == 2);
  }

  // 2. +enc
  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    const int cid = p.string(hevc ? kHevcEncoderId : kAvcEncoderId);
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.s32(cc(",cod"), int32_t(cc(hevc ? "hvc1" : "avc1")));
    w.u32(cc(",ver"), 6);
    w.plist(cc(",cid"), p, cid);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    assert(t.sessionSlot != nullptr);
    uint8_t other[16]; memcpy(other, uuid, 16); other[15] ^= 1;
    assert(sm8750_video_vtenc_owns(t.sessionSlot, uuid) && !sm8750_video_vtenc_owns(t.sessionSlot, other) &&
           !sm8750_video_vtenc_owns(nullptr, uuid));
  }

  // 3. esup, eset (AverageBitRate + DataRateLimits + Quality + color + delay), ecop round-trip
  {
    uint8_t buf[256]; Writer w(buf, sizeof buf);
    w.header(cc("esup"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    auto sendSet = [&](const char *key, auto buildVal) {
      uint8_t buf[512]; Writer w(buf, sizeof buf); Plist pk, pv;
      w.header(cc("eset"), FlagRequest, uuid, req++);
      w.plist(cc(",key"), pk, pk.string(key));
      w.plist(cc(",val"), pv, buildVal(pv));
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
      std::lock_guard<std::mutex> lk(t.mtx);
      const auto &last = t.msgs.back().bytes;
      int32_t err = -1;
      assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == 0);
    };
    sendSet("AverageBitRate", [](Plist &p) { return p.integer(5000000); });
    sendSet("DataRateLimits", [](Plist &p) {
      const int it[2] = {p.integer(1000000), p.realBits(0x3ff0000000000000ull)};
      return p.array(it, 2);
    });
    sendSet("MaxKeyFrameIntervalDuration", [](Plist &p) { return p.realBits(0x4000000000000000ull); });
    sendSet("MaxFrameDelayCount", [](Plist &p) { return p.integer(4); });
    sendSet("PrioritizeEncodingSpeedOverQuality", [](Plist &p) { return p.boolean(true); });
    sendSet("ColorPrimaries", [](Plist &p) { return p.string("ITU_R_2020"); });
    sendSet("TransferFunction", [](Plist &p) { return p.string("SMPTE_ST_2084_PQ"); });
    sendSet("YCbCrMatrix", [](Plist &p) { return p.string("ITU_R_2020"); });

    // Every esup property (outside Quality which is unset alongside AverageBitRate, tested after)
    // must be copyable via ecop.
    const char *keys[] = {
      "DataRateLimits", "MaxKeyFrameIntervalDuration", "MaxFrameDelayCount",
      "PrioritizeEncodingSpeedOverQuality", "ColorPrimaries", "TransferFunction",
      "YCbCrMatrix", "AverageBitRate", "ProfileLevel",
    };
    for (const char *k : keys) {
      uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk;
      w.header(cc("ecop"), FlagRequest, uuid, req++);
      w.plist(cc(",key"), pk, pk.string(k));
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
      std::lock_guard<std::mutex> lk(t.mtx);
      const auto &last = t.msgs.back().bytes;
      int32_t err = -1;
      Param vp;
      assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == 0);
      assert(param(last.data(), uint32_t(last.size()), cc(",val"), vp) && vp.type == cc("=pls"));
      PlistView pv;
      assert(pv.parse(vp.value, vp.size));
    }
    sendSet("Quality", [](Plist &p) { return p.realBits(0x3fe8000000000000ull); });
    {
      uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk;
      w.header(cc("ecop"), FlagRequest, uuid, req++);
      w.plist(cc(",key"), pk, pk.string("Quality"));
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
      std::lock_guard<std::mutex> lk(t.mtx);
      const auto &last = t.msgs.back().bytes;
      int32_t err = -1; Param vp; PlistView pv; int64_t scaled = 0;
      assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == 0);
      assert(param(last.data(), uint32_t(last.size()), cc(",val"), vp) && pv.parse(vp.value, vp.size));
      assert(pv.asNumberScaled(pv.topObject, 1000, scaled) && scaled == 750);
    }
  }
  if (main10) {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk, pv;
    w.header(cc("eset"), FlagRequest, uuid, req++);
    w.plist(cc(",key"), pk, pk.string("ProfileLevel"));
    w.plist(cc(",val"), pv, pv.string("HEVC_Main10_AutoLevel"));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  // 4. Reject unsupported tile/multipass messages cleanly with -12910.
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ebps"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    const auto &last = t.msgs.back().bytes;
    int32_t err = 0; assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == -12910);
  }

  // 5. esta (320x240) -> Host sends Epba (420v/420f for AVC; 420v/420f/x420/xf20 for HEVC) -> Guest ACKs Epba -> esta reply(0)!
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      bool sawEpba = false;
      for (size_t i = cursor; i < t.msgs.size(); ++i) {
        Header h;
        if (header(t.msgs[i].bytes.data(), uint32_t(t.msgs[i].bytes.size()), h) && h.type == cc("Epba")) {
          Param pba;
          assert(param(t.msgs[i].bytes.data(), uint32_t(t.msgs[i].bytes.size()), cc(",pba"), pba));
          PlistView pv;
          assert(pv.parse(pba.value, pba.size));
          bool sawFmts = false;
          assert(pv.forEachDict(pv.topObject, [&](const char *k, uint64_t vr) {
            if (!strcmp(k, "PixelFormatType")) {
              uint64_t refs[4] = {}; uint32_t cnt = 0;
              assert(pv.arrayItems(vr, refs, 4, cnt) && cnt == (hevc ? 4u : 2u));
              int64_t f0 = 0, f1 = 0;
              assert(pv.asInt(refs[0], f0) && pv.asInt(refs[1], f1));
              assert(uint32_t(f0) == cc("420v") && uint32_t(f1) == cc("420f"));
              if (hevc) {
                int64_t f2 = 0, f3 = 0;
                assert(pv.asInt(refs[2], f2) && pv.asInt(refs[3], f3));
                assert(uint32_t(f2) == cc("x420") && uint32_t(f3) == cc("xf20"));
              }
              sawFmts = true;
            }
            return true;
          }));
          assert(sawFmts);
          sawEpba = true;
        }
      }
      assert(sawEpba);
    }
    t.pumpGuestReplies(cursor);
    assert(t.epbaReplies == 1 && t.gotEstaOk);
  }

  // 5b. For HEVC Main10, setting ProfileLevel AFTER esta (matching Apple VTCompressionSessionCreate -> VTSessionSetProperty) must succeed!
  if (main10) {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk, pv;
    w.header(cc("eset"), FlagRequest, uuid, req++);
    w.plist(cc(",key"), pk, pk.string("ProfileLevel"));
    w.plist(cc(",val"), pv, pv.string("HEVC_Main10_AutoLevel"));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    const auto &last = t.msgs.back().bytes;
    int32_t err = -1;
    assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == 0);
  }

  // 6. epfr (PrepareToEncodeFrames) — locks ProfileLevel once HFI session is prepared.
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("epfr"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  // 6b. ProfileLevel must be rejected (-12901 kVTPropertyReadOnlyErr) after epfr (nativePrepared).
  {
    const char *newPl = hevc ? (main10 ? "HEVC_Main_4_1" : "HEVC_Main10_AutoLevel") : "H264_Main_AutoLevel";
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk, pv;
    w.header(cc("eset"), FlagRequest, uuid, req++);
    w.plist(cc(",key"), pk, pk.string("ProfileLevel"));
    w.plist(cc(",val"), pv, pv.string(newPl));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    const auto &last = t.msgs.back().bytes;
    int32_t err = 0;
    assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == -12901);
  }
  {
    const char *newPl = hevc ? (main10 ? "HEVC_Main_4_1" : "HEVC_Main10_AutoLevel") : "H264_Main_AutoLevel";
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pm;
    const int k = pm.string("ProfileLevel");
    const int v = pm.string(newPl);
    w.header(cc("emul"), FlagRequest, uuid, req++);
    w.plist(cc(",pro"), pm, pm.dict(&k, &v, 1));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    const auto &last = t.msgs.back().bytes;
    int32_t err = 0;
    assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == -12901);
  }

  // 7. Submit 2 frames (IDR token 1000 as limited-range + P token 1001 as 420f/xf20 full-range) + ecfr
  for (int f = 0; f < 2; ++f) {
    if (f == 1 && !largeFragmented) {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      host_stub::gFakeSurface.format = main10 ? cc("xf20") : cc("420f");
    }
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000 + f);
    uint8_t pts[24] = {}, dur[24] = {};
    put64(pts, uint64_t(f * 3000)); put32(pts + 8, 90000); put32(pts + 12, 1);
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    uint8_t inUuid[16] = {0xaa, 0xbb, uint8_t(f + 1)};
    w.uuid(cc(",uui"), inUuid);
    Plist options;
    const int forceKey = options.string("EncoderForceKeyframe"), yes = options.boolean(true);
    if (f == 1) w.plist(cc(",fpr"), options, options.dict(&forceKey, &yes, 1));
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
    if (f == 0 && !largeFragmented) {
      // Wait briefly until frame 0 has been submitted before mutating shared fake surface format.
      const auto waitLim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < waitLim) {
        {
          std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
          if (host_stub::gSubmittedColorInfos.size() >= 1) break;
        }
        t.pumpGuestReplies(cursor);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  // Pump Guest replies until ecfr completes (bounded 3 s wait).
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!t.gotEcfrOk && std::chrono::steady_clock::now() < deadline) {
    t.pumpGuestReplies(cursor);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  t.pumpGuestReplies(cursor);
  assert(t.gotEcfrOk);
  assert(t.efdsReplies == 1);
  assert(t.eemtFinalCount == 2);
  if (largeFragmented) assert(t.eemtFragCount >= 1);
  else {
    assert(t.eemtFragCount == 0);
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    assert(host_stub::gSubmittedColorInfos.size() == 2);
    assert(host_stub::gSubmittedColorInfos[0] == 0);
    assert((host_stub::gSubmittedColorInfos[1] & (1u << 25)) != 0);
    assert(!host_stub::gSubmittedOptions[0].key && host_stub::gSubmittedOptions[1].key);
  }

  // 8. einv + -enc clean teardown.
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("einv"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    const auto einvDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!t.gotEinvOk && std::chrono::steady_clock::now() < einvDeadline) {
      t.pumpGuestReplies(cursor);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assert(t.gotEinvOk);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("-enc"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    assert(t.sessionSlot == nullptr);
  }
  host_stub::checkSurfaceUse();
}

// A surface IOSurface does not admit the client's task to is never read: the frame fails and the
// session reports it, with no other way to the pixels.
void testForeignSurfaceRefused()
{
  host_stub::reset();
  host_stub::gFakeSurface.owner = host_stub::kOtherTask;
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 2468};
  const uint8_t uuid[16] = {7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7};
  uint64_t req = 1;
  size_t cursor = 0;
  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  {
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000);
    uint8_t pts[24] = {}, dur[24] = {};
    put32(pts + 8, 90000); put32(pts + 12, 1);
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    const uint8_t inUuid[16] = {0xdd, 1};
    w.uuid(cc(",uui"), inUuid);
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  int err = 0;
  while (!err && std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      err = t.lastErr;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(err == -12909);  // kBadData, the failed input read
  sm8750_video_vtenc_destroy(&t.sessionSlot);
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  assert(host_stub::gLookups >= 1 && host_stub::gRefusals == host_stub::gLookups);
  assert(host_stub::gLookupTask == host_stub::kClientTask);
  assert(host_stub::gSubmittedFrames == 0 && host_stub::gLocks == 0 && host_stub::gHeld == 0);
}

// A surface whose deviceLockSurface() fails is never read or submitted and never unlocked.
void testSurfaceLockFailureRefused()
{
  host_stub::reset();
  host_stub::gNextLockResult = kIOReturnNotFound;
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 2469};
  const uint8_t uuid[16] = {8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8};
  uint64_t req = 1;
  size_t cursor = 0;
  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  {
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000);
    uint8_t pts[24] = {}, dur[24] = {};
    put32(pts + 8, 90000); put32(pts + 12, 1);
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    const uint8_t inUuid[16] = {0xdd, 2};
    w.uuid(cc(",uui"), inUuid);
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  int err = 0;
  while (!err && std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      err = t.lastErr;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(err == -12909);  // kBadData, the failed input read
  sm8750_video_vtenc_destroy(&t.sessionSlot);
  std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
  assert(host_stub::gLookups == 1 && host_stub::gRefusals == 0);
  assert(host_stub::gLocks == 1 && host_stub::gUnlocks == 0);
  assert(host_stub::gSubmittedFrames == 0 && host_stub::gHeld == 0);
}

void testHardwareBusyFallback()
{
  host_stub::reset(true, false, false);
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 4321};
  const uint8_t uuid[16] = {9,8,7,6,5,4,3,2,1};
  uint64_t req = 1;
  size_t cursor = 0;

  // +enc -> esta must reserve VPU early and return kVTVideoEncoderNotAvailableNowErr (-12915) when busy,
  // allowing VideoToolbox to fall back to software during VTCompressionSessionCreate.
  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    const auto &last = t.msgs.back().bytes;
    int32_t err = 0; assert(paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == -12915);
  }
  sm8750_video_vtenc_destroy(&t.sessionSlot);
  assert(t.sessionSlot == nullptr);
}

} // namespace

// The host answers esta with the pixel formats it takes (Epba), or refuses the size at once.
void testFrameSizes()
{
  const struct { uint32_t w, h; bool ok; } sizes[] = {
    {4480, 2520, true}, {2160, 3840, true}, {8192, 4352, true}, {8192, 4354, false}, {8194, 4320, false}, {126, 128, false},
  };
  for (const auto &size : sizes) {
    host_stub::reset(false, false, false, false);
    Transport t;
    t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 5678};
    const uint8_t uuid[16] = {3};
    {
      uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
      w.header(cc("+enc"), FlagRequest, uuid, 1);
      w.plist(cc(",cid"), p, p.string(kHevcEncoderId));
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    }
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, 2);
    uint8_t dim[8]; put32(dim, size.w); put32(dim + 4, size.h);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      const auto &last = t.msgs.back().bytes;
      Header h; int32_t err = 0;
      assert(header(last.data(), uint32_t(last.size()), h));
      assert(size.ok ? h.type == cc("Epba")
                     : h.type == cc("esta") && paramS32(last.data(), uint32_t(last.size()), cc(",err"), err) && err == -12910);
    }
    sm8750_video_vtenc_destroy(&t.sessionSlot);
  }
}

// The low-latency rate control sets type and quantiser of every frame and waits for each one, with the list of pictures.
void testClientRateControl()
{
  host_stub::reset();
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 5679};
  const uint8_t uuid[16] = {4};
  uint64_t req = 1;
  size_t cursor = 0;
  uint8_t buf[1024];
  auto send = [&](const Writer &w, const uint32_t *surface = nullptr) {
    return sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), surface, surface ? 1 : 0);
  };
  {
    Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(send(w) == 0);
  }
  // As VideoToolbox does: only a property of the encoder's list is passed on.
  std::string listed;
  {
    Writer w(buf, sizeof buf);
    w.header(cc("esup"), FlagRequest, uuid, req++);
    assert(send(w) == 0);
    std::lock_guard<std::mutex> lk(t.mtx);
    listed.assign(t.msgs.back().bytes.begin(), t.msgs.back().bytes.end());
  }
  for (const char *key : {"EnableUserRefForFacetime", "UseLongTermReference"}) {
    assert(listed.find(key) != std::string::npos);
    Writer w(buf, sizeof buf); Plist pk, pv;
    w.header(cc("eset"), FlagRequest, uuid, req++);
    w.plist(cc(",key"), pk, pk.string(key));
    w.plist(cc(",val"), pv, pv.boolean(true));
    assert(send(w) == 0);
  }
  {
    Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(send(w) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  auto frame = [&](int f, int type, int qp, int reference) {
    Writer w(buf, sizeof buf); Plist p;
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000 + f);
    uint8_t time[24] = {};
    put64(time, uint64_t(f * 3000)); put32(time + 8, 90000); put32(time + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), time, 24);
    w.raw(cc(",dur"), cc("=tim"), time, 24);
    const uint8_t input[16] = {0xee, uint8_t(f + 1)};
    w.uuid(cc(",uui"), input);
    const int name = p.string("ReferenceFrameNumDriver"), number = p.integer(reference);
    const int picture = p.dict(&name, &number, 1);
    const int keys[] = {p.string("UserFrameType"), p.string("SliceQP"), p.string("AttachDPB"), p.string("ReferenceL0")};
    const int vals[] = {p.integer(type), p.integer(qp), p.boolean(true), p.array(&picture, 1)};
    w.plist(cc(",fpr"), p, p.dict(keys, vals, type == 1 ? 4 : 3));
    const uint32_t sid = host_stub::gFakeSurface.id;
    return send(w, &sid);
  };
  for (int f = 0; f < 3; ++f) {
    assert(frame(f, f ? 1 : 3, 30 + f, f - 1) == 0);
    t.gotEcfrOk = false;
    Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(send(w) == 0);
    const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!t.gotEcfrOk && std::chrono::steady_clock::now() < lim) {
      t.pumpGuestReplies(cursor);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assert(t.gotEcfrOk && t.eemtFinalCount == unsigned(f + 1));
    std::lock_guard<std::mutex> lk(t.mtx);
    unsigned lists = 0;
    for (const auto &m : t.msgs) {
      const std::string text(m.bytes.begin(), m.bytes.end());
      lists += text.find("DecodedPictureBuffer") != std::string::npos;
    }
    assert(lists == unsigned(f + 1));
  }
  assert(frame(3, 1, 33, 0) == -12902); // frame 0 is gone after frame 1
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    const auto &p = host_stub::gParams;
    assert(p.rateControl == 3 && p.stage1 && p.gopFrames == INT32_MAX && p.ltrCount == 2 && !p.layers);
    const auto &o = host_stub::gSubmittedOptions;
    assert(o.size() == 3 && o[0].key && !o[1].key && !o[2].key && o[0].qp == 30 && o[1].qp == 31 && o[2].qp == 32);
  }
  sm8750_video_vtenc_destroy(&t.sessionSlot);
}

void testPipelinedTwoSlotWaitAndMixedRange(bool main10 = false)
{
  host_stub::reset(false, false, false, main10);
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    host_stub::gRawSlotLimit = 2;
    host_stub::gHoldRawOnSubmit = true;
  }
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 5678};
  const uint8_t uuid[16] = {2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,1};
  uint64_t req = 1;
  size_t cursor = 0;

  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(main10 ? kHevcEncoderId : kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  if (main10) {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist pk, pv;
    w.header(cc("eset"), FlagRequest, uuid, req++);
    w.plist(cc(",key"), pk, pk.string("ProfileLevel"));
    w.plist(cc(",val"), pv, pv.string("HEVC_Main10_AutoLevel"));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("epfr"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  auto sendFrame = [&](int f) {
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000 + f);
    uint8_t pts[24] = {}, dur[24] = {};
    put64(pts, uint64_t(f * 3000)); put32(pts + 8, 90000); put32(pts + 12, 1);
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    uint8_t inUuid[16] = {0xcc, uint8_t(f + 1)};
    w.uuid(cc(",uui"), inUuid);
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
  };

  // Frame 0: limited range (420v). Wait until slot 0 is acquired & held.
  sendFrame(0);
  const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      if (host_stub::gHeldRawQueue.size() == 1) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    assert(host_stub::gHeldRawQueue.size() == 1);
    host_stub::gFakeSurface.format = main10 ? cc("xf20") : cc("420f");
  }

  // Frame 1 (420f full-range) fills slot 1; Frame 2 stays Queued while 2 RAW slots are busy.
  sendFrame(1);
  while (std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      if (host_stub::gHeldRawQueue.size() == 2) {
        host_stub::gAcquireBusyCalls = 0;
        host_stub::gWaitCalls = 0;
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  sendFrame(2);
  unsigned busy0 = 0, wait0 = 0;
  while (std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      if (host_stub::gHeldRawQueue.size() == 2 && host_stub::gAcquireBusyCalls >= 1 && host_stub::gWaitCalls >= 1) {
        busy0 = host_stub::gAcquireBusyCalls;
        wait0 = host_stub::gWaitCalls;
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(busy0 >= 1 && wait0 >= 1);
  // Confirm worker sleeps in sm8750_video_native_wait rather than busy-spinning on Queued frame 2.
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    assert(host_stub::gAcquireBusyCalls == busy0 && host_stub::gWaitCalls == wait0);
    // Switch frame 2 to limited range 420v/x420 before releasing frame 0's slot.
    host_stub::gFakeSurface.format = main10 ? cc("x420") : cc("420v");
  }

  // Release frame 0 (limited) AFTER frame 1 (full-range) was already submitted; frame 2 takes slot 0.
  host_stub::completeNextHeldRaw();
  while (std::chrono::steady_clock::now() < lim) {
    t.pumpGuestReplies(cursor);
    bool gotF2 = false;
    {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      if (host_stub::gSubmittedColorInfos.size() == 3) gotF2 = true;
    }
    {
      std::lock_guard<std::mutex> tk(t.mtx);
      if (gotF2 && t.eemtFinalCount >= 1) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  host_stub::completeNextHeldRaw();
  host_stub::completeNextHeldRaw();
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  while (!t.gotEcfrOk && std::chrono::steady_clock::now() < lim) {
    t.pumpGuestReplies(cursor);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  t.pumpGuestReplies(cursor);
  assert(t.gotEcfrOk && t.eemtFinalCount == 3);
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    assert(host_stub::gSubmittedColorInfos.size() == 3);
    assert(host_stub::gSubmittedColorInfos[0] == 0);
    assert((host_stub::gSubmittedColorInfos[1] & (1u << 25)) != 0);
    assert(host_stub::gSubmittedColorInfos[2] != 0 && (host_stub::gSubmittedColorInfos[2] & (1u << 25)) == 0);
  }
  sm8750_video_vtenc_destroy(&t.sessionSlot);
  assert(t.sessionSlot == nullptr);
  host_stub::checkSurfaceUse();
}

void testInvalidateWithInFlightAndHeldFrames()
{
  host_stub::reset();
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    host_stub::gRawSlotLimit = 4;
    host_stub::gHoldRawOnSubmit = true;
  }
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 6101};
  const uint8_t uuid[16] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  uint64_t req = 1;
  size_t cursor = 0;

  auto sendFrame = [&](int f) {
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000 + f);
    uint8_t pts[24] = {}, dur[24] = {};
    put64(pts, uint64_t(f * 3000)); put32(pts + 8, 90000); put32(pts + 12, 1);
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    uint8_t inUuid[16] = {0xaa, uint8_t(f + 1)};
    w.uuid(cc(",uui"), inUuid);
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
  };

  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("epfr"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  for (int f = 0; f < 5; ++f) sendFrame(f);
  const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
      if (host_stub::gHeldRawQueue.size() == 4) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    assert(host_stub::gHeldRawQueue.size() == 4);
  }

  // Complete frame 0 and answer Efds, then leave its Eemt unanswered when einv arrives.
  host_stub::completeNextHeldRaw();
  size_t eemtCursor = cursor;
  while (std::chrono::steady_clock::now() < lim) {
    std::vector<uint8_t> m;
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      if (cursor < t.msgs.size()) m = t.msgs[cursor].bytes;
    }
    if (m.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    Header h;
    assert(header(m.data(), uint32_t(m.size()), h));
    if (h.flags == FlagHostRequest && h.type == cc("Eemt")) {
      eemtCursor = cursor;
      break;
    }
    ++cursor;
    if (h.flags == FlagHostRequest && (h.type == cc("Epba") || h.type == cc("Efds"))) {
      uint8_t rep[128]; Writer w(rep, sizeof rep);
      w.header(h.type, FlagGuestReply, h.uuid, h.request);
      w.s32(cc(",err"), 0);
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, rep, w.size(), nullptr, 0) == 0);
    }
  }
  {
    std::lock_guard<std::mutex> lk(t.mtx);
    assert(t.eemtFinalCount == 1);
  }

  // Invalidate with 1 unanswered Eemt, 3 frames in flight, and 1 frame held in Admitting.
  uint64_t einvReq = req++;
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("einv"), FlagRequest, uuid, einvReq);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }

  // Wait until the held 5th frame is admitted and all 4 remaining frames emit dropped Eemt.
  while (std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      if (t.eemtFinalCount >= 5) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  // einv must NOT reply until all owed Eemt guest replies arrive.
  {
    std::lock_guard<std::mutex> lk(t.mtx);
    assert(!t.gotEinvOk);
    assert(t.eemtFinalCount == 5);
  }
  unsigned efrmReplies = 0;
  std::vector<int64_t> eemtTokens;
  {
    std::lock_guard<std::mutex> lk(t.mtx);
    for (const auto &m : t.msgs) {
      Header h;
      assert(header(m.bytes.data(), uint32_t(m.bytes.size()), h));
      if (h.type == cc("efrm") && h.flags == FlagReply) {
        int32_t err = -1, inf = 0;
        assert(paramS32(m.bytes.data(), uint32_t(m.bytes.size()), cc(",err"), err) && err == 0);
        assert(paramS32(m.bytes.data(), uint32_t(m.bytes.size()), cc(",inf"), inf) && inf == 1);
        ++efrmReplies;
      } else if (h.type == cc("Eemt") && h.flags == FlagHostRequest) {
        int64_t tok = -1; int32_t err = -1, efl = -1;
        assert(paramS64(m.bytes.data(), uint32_t(m.bytes.size()), cc(",frm"), tok));
        assert(paramS32(m.bytes.data(), uint32_t(m.bytes.size()), cc(",err"), err) && err == 0);
        assert(paramS32(m.bytes.data(), uint32_t(m.bytes.size()), cc(",efl"), efl));
        assert(efl == (tok == 1000 ? 1 : 3));
        eemtTokens.push_back(tok);
      }
    }
  }
  assert(efrmReplies == 5);
  std::sort(eemtTokens.begin(), eemtTokens.end());
  assert((eemtTokens == std::vector<int64_t>{1000, 1001, 1002, 1003, 1004}));

  // Answer every owed Eemt reply; each FlagGuestReply must return 0 and einv completes only after the last.
  size_t replyCursor = eemtCursor;
  unsigned answered = 0;
  for (;;) {
    std::vector<uint8_t> m;
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      if (replyCursor >= t.msgs.size()) break;
      m = t.msgs[replyCursor++].bytes;
    }
    Header h;
    assert(header(m.data(), uint32_t(m.size()), h));
    if (h.flags == FlagHostRequest && h.type == cc("Eemt")) {
      {
        std::lock_guard<std::mutex> lk(t.mtx);
        assert(!t.gotEinvOk);
      }
      uint8_t rep[128]; Writer w(rep, sizeof rep);
      w.header(h.type, FlagGuestReply, h.uuid, h.request);
      w.s32(cc(",err"), 0);
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, rep, w.size(), nullptr, 0) == 0);
      ++answered;
    }
  }
  assert(answered == 5 && t.gotEinvOk);
  sm8750_video_vtenc_destroy(&t.sessionSlot);
}

void testErrorPathOwedReplyAndNoDuplicateEemt()
{
  host_stub::reset();
  Transport t;
  t.cb = HostCallbacks{&t, Transport::sendCb, host_stub::kClientTask, 6102};
  const uint8_t uuid[16] = {0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99};
  uint64_t req = 1;
  size_t cursor = 0;

  {
    uint8_t buf[256]; Writer w(buf, sizeof buf); Plist p;
    w.header(cc("+enc"), FlagRequest, uuid, req++);
    w.plist(cc(",cid"), p, p.string(kAvcEncoderId));
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("esta"), FlagRequest, uuid, req++);
    uint8_t dim[8]; put32(dim, 320); put32(dim + 4, 240);
    w.raw(cc(",vdi"), cc("=wxh"), dim, 8);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
    t.pumpGuestReplies(cursor);
    assert(t.gotEstaOk);
  }
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("epfr"), FlagRequest, uuid, req++);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  {
    uint8_t buf[512]; Writer w(buf, sizeof buf);
    w.header(cc("efrm"), FlagRequest, uuid, req++);
    w.s64(cc(",frm"), 1000);
    uint8_t pts[24] = {}, dur[24] = {};
    put64(dur, 3000); put32(dur + 8, 90000); put32(dur + 12, 1);
    w.raw(cc(",pts"), cc("=tim"), pts, 24);
    w.raw(cc(",dur"), cc("=tim"), dur, 24);
    uint8_t inUuid[16] = {0xbb, 1};
    w.uuid(cc(",uui"), inUuid);
    const uint32_t sid = host_stub::gFakeSurface.id;
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), &sid, 1) == 0);
  }

  // Answer Efds, then stop right at Eemt so the worker blocks in waitGuestReply.
  const auto lim = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  size_t eemtCursor = cursor;
  while (std::chrono::steady_clock::now() < lim) {
    std::vector<uint8_t> m;
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      if (cursor < t.msgs.size()) m = t.msgs[cursor].bytes;
    }
    if (m.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    Header h;
    assert(header(m.data(), uint32_t(m.size()), h));
    if (h.flags == FlagHostRequest && h.type == cc("Eemt")) {
      eemtCursor = cursor;
      break;
    }
    ++cursor;
    if (h.flags == FlagHostRequest && (h.type == cc("Epba") || h.type == cc("Efds"))) {
      uint8_t rep[128]; Writer w(rep, sizeof rep);
      w.header(h.type, FlagGuestReply, h.uuid, h.request);
      w.s32(cc(",err"), 0);
      assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, rep, w.size(), nullptr, 0) == 0);
    }
  }
  {
    std::lock_guard<std::mutex> lk(t.mtx);
    assert(t.eemtFinalCount == 1);
  }
  // Inject a native HFI error while waitGuestReply is waiting for Eemt's guest reply.
  {
    std::lock_guard<std::mutex> lk(host_stub::gNativeMtx);
    host_stub::gInjectNativeError = true;
    ++host_stub::gEventSeq;
  }
  sm8750_video_native_wake();
  // Send ecfr so we observe worker exit via its error reply without tearing down the session.
  {
    uint8_t buf[128]; Writer w(buf, sizeof buf);
    w.header(cc("ecfr"), FlagRequest, uuid, req++);
    uint8_t inv[24] = {};
    w.raw(cc(",pts"), cc("=tim"), inv, 24);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, buf, w.size(), nullptr, 0) == 0);
  }
  int ecfrErr = 0;
  while (!ecfrErr && std::chrono::steady_clock::now() < lim) {
    {
      std::lock_guard<std::mutex> lk(t.mtx);
      if (t.lastErr < 0) ecfrErr = t.lastErr;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(ecfrErr < 0);
  // Worker must NOT have emitted a duplicate Eemt for token 1000, and the owed Eemt reply must be accepted.
  {
    std::lock_guard<std::mutex> lk(t.mtx);
    assert(t.eemtFinalCount == 1);
  }
  // A bogus non-Efds/Eemt reply must be rejected without draining unanswered.
  {
    uint8_t bad[128]; Writer w(bad, sizeof bad);
    w.header(cc("Xbad"), FlagGuestReply, uuid, 999);
    w.s32(cc(",err"), 0);
    assert(sm8750_video_vtenc_message(&t.sessionSlot, &t.cb, bad, w.size(), nullptr, 0) == -1);
  }
  t.pumpGuestReplies(eemtCursor);
  sm8750_video_vtenc_destroy(&t.sessionSlot);
}

int main()
{
  runFullSession(false, false);
  runFullSession(true, false);
  runFullSession(false, true, false);
  runFullSession(true, true, false);
  runFullSession(false, true, true);
  runFullSession(true, true, true);
  testPipelinedTwoSlotWaitAndMixedRange(false);
  testPipelinedTwoSlotWaitAndMixedRange(true);
  testHardwareBusyFallback();
  testClientRateControl();
  testFrameSizes();
  testForeignSurfaceRefused();
  testSurfaceLockFailureRefused();
  testInvalidateWithInFlightAndHeldFrames();
  testErrorPathOwedReplyAndNoDuplicateEemt();
  sm8750video::vtsurface::releaseSurfaceRoot();
  std::printf("vt_enc_host_session: ALL PASS (AVC+HEVC8+HEVC10 unfragmented + >16KiB fragmented + busy-fallback"
              " + frame sizes + foreign surface refused)\n");
  return 0;
}
