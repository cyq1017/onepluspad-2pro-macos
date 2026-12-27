// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026 OnePlus Pad 2 Pro macOS Port Contributors.
// VideoToolbox paravirtual H.264/HEVC encoder host, the same for every client.
#include <IOKit/IOLib.h>
#include <LogLine.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <string.h>
#include "Sm8750VideoVTEncHost.h"
#include "Sm8750VideoVTEncoder.h"
#include "Sm8750VideoVTCallerSurface.h"
#include "Sm8750VideoNative.h"
#include "GpuFrame.h"
#include "../VideoStreamState.h"

using namespace vtwire;
namespace enc = sm8750video::vtenc;
namespace contract = sm8750video::vtcontract;

#ifdef KERNEL
#include <vm/memory_types.h>
extern "C" {
int arm_aperture_contains_pa(unsigned long long pa);
boolean_t pmap_valid_address(uint64_t pa);
unsigned pmap_cache_attributes(ppnum_t pn);
vm_offset_t phystokv_range(uint64_t pa, vm_size_t *length);
}
#endif

namespace {

// Standard VideoToolbox OSStatus error codes (VideoToolbox/VTErrors.h).
constexpr int kPropNotSupported = -12900;
constexpr int kPropReadOnly = -12901;
constexpr int kParamErr = -12902;
constexpr int kBadState = -12903;
constexpr int kNoMemory = -12904;
constexpr int kBadData = -12909;
constexpr int kUnsupported = -12910;
constexpr int kEncodeMalfunction = -12911;
constexpr int kEncoderBusy = -12915; // kVTVideoEncoderNotAvailableNowErr

// Bounded waits matching VideoStreamState.h (Guest 2 s) and Sm8750VideoVTHost.cpp (900 ms hold).
constexpr uint64_t kGuestReplyWaitMs = 2000;
constexpr uint64_t kQueueRetryWaitMs = 2000;
constexpr uint64_t kHoldReplyMs = 900;
// Worker tick matching VideoStreamState.h and Linux iris_core.h polling cadence.
constexpr uint32_t kWorkerPollMs = 1;

constexpr unsigned kPendingCap = 8;
constexpr unsigned kPublishedWindow = 4;

uint64_t nowMs()
{
  uint64_t t = 0, ns = 0;
  clock_get_uptime(&t);
  absolutetime_to_nanoseconds(t, &ns);
  return ns / 1000000ull;
}

struct FrameSlot {
  enum State : uint8_t { Free = 0, Admitting, Queued, Submitted } state = Free;
  int64_t token = 0;
  Time pts, dur;
  uint8_t inputUuid[16] = {};
  uint32_t surfaceId = 0;
  uint64_t efrmReq = 0;
  uint64_t efrmDeadline = 0;
  uint64_t serial = 0;
  bool fullRange = false;
  bool emitted = false;
  sm8750video::session::EncFrame frame;
  enc::PictureReport pictures;
};

struct EncHostSession {
  enc::HostCallbacks cb;
  uint8_t uuid[16] = {};
  IOLock *lock = nullptr;
  enc::EncSettings settings;
  sm8750video::session::EncGeometry geom;
  enc::AvcParamSets paramSets;
  enc::HevcParamSets hevcParamSets;
  uint8_t avcC[enc::kMaxHvcC] = {};
  uint32_t avcCLen = 0;

  uint32_t native = 0;
  bool startedSession = false;  // esta completed
  bool nativePrepared = false;  // HFI encoder started
  bool efdsDone = false;        // Guest CMFormatDescription created
  bool stopping = false;
  bool workerRunning = false;
  uint64_t invalidateRequest = 0;
  unsigned unanswered = 0;   // host->guest requests owed a FlagGuestReply
  bool busyWake = false;
  bool hfiFullRange = false;
  int firstError = 0, closeError = 0;

  // Dynamic parameter updates queued by eset/emul during active encode.
  uint32_t pendingDynBitrate = 0;
  int32_t pendingDynGop = -1;

  // Deferred esta completion awaiting Guest Epba reply.
  bool estaPending = false;
  uint64_t estaRequest = 0;
  uint64_t epbaRequest = 0;

  // Worker -> Guest synchronous host request state (Efds / Eemt).
  uint64_t nextRequest = 200;
  sm8750video::stream::Guest guest;
  int guestReplyErr = 0;

  // Frame queue & CompleteFrames barrier.
  FrameSlot slots[kPendingCap] = {};
  uint64_t nextSerial = 0;
  enc::ReferencePictures references;
  unsigned pendingCount = 0;
  unsigned framesIn = 0, framesOut = 0;
  bool completeWanted = false;
  uint64_t completeRequest = 0;

  unsigned surfaceDiagLogs = 0;

  // Worker scratch buffers (heap-allocated once per session).
  uint8_t *avccScratch = nullptr;
  uint32_t avccScratchCap = 0;
  uint8_t *sbufScratch = nullptr;
  uint32_t sbufScratchCap = 0;
  uint8_t chunkBuf[enc::kEemtChunkLimit] = {};
};

bool sendRaw(const enc::HostCallbacks &cb, const uint8_t *bytes, uint32_t size)
{
  return cb.send && cb.send(cb.transport, bytes, size);
}

bool sendWriter(const enc::HostCallbacks &cb, const Writer &w, const uint8_t *bytes)
{
  return w.ok() && sendRaw(cb, bytes, w.size());
}

bool sendStatus(const enc::HostCallbacks &cb, const Header &h, int err)
{
  uint8_t b[128];
  Writer w(b, sizeof b);
  w.header(h.type, FlagReply, h.uuid, h.request);
  w.s32(cc(",err"), err);
  return sendWriter(cb, w, b);
}

void noteFailure(EncHostSession *s, uint32_t stage, int err)
{
  if (!s) return;
  bool first = false;
  IOLockLock(s->lock);
  if (!s->stopping && !s->firstError) { s->firstError = err; first = true; }
  IOLockUnlock(s->lock);
  sm8750_video_native_wake();
  if (first)
    IOLog("Sm8750VideoVTEnc: first-error stage %u status %d session %08x pid %d\n",
          stage, err, s->native, s->cb.pid);
}

// -----------------------------------------------------------------------------
// The client's input IOSurface, read inside IOSurface's read-only device lock.
// -----------------------------------------------------------------------------
bool readSurfaceIntoRaw(EncHostSession *s, uint32_t id, uint8_t *rawDst, uint32_t rawCap, bool &surfFullRange)
{
  surfFullRange = false;
  if (!rawDst) return false;
  sm8750video::vtsurface::Caller c;
  const bool found = sm8750video::vtsurface::resolve(s->cb.task, id, c);
  const contract::Surface &v = c.layout;
  bool ok = false;
  if (found && enc::validEncodeSurface(v, s->geom.width, s->geom.height, s->geom.bitDepth) && !c.memory->prepare()) {
    // The client submits a frame when its GPU work is scheduled, not when it is done.
    GpuFrame frame{{c.surface, nullptr}, UINT64_MAX, 0, 0, 0, 0};
    sm8750_gpu_frame_wait(&frame);
    if (sm8750video::vtsurface::lock(c, sm8750video::vtsurface::kLockReadOnly)) {
#ifdef KERNEL
    struct PhysicalReadWindow {
      IOMemoryDescriptor *md;
      uint64_t baseOff, limit;
      mutable uint64_t curOff = 0, curLen = 0;
      mutable const uint8_t *curVa = nullptr;
      bool operator()(uint64_t offset, const uint8_t *&va, uint64_t &len) const
      {
        if (offset >= limit) return false;
        if (curVa && offset >= curOff && offset < curOff + curLen) {
          const uint64_t delta = offset - curOff;
          va = curVa + delta;
          len = curLen - delta;
          return true;
        }
        IOByteCount segLen = 0;
        const addr64_t pa = md->getPhysicalSegment(IOByteCount(baseOff + offset), &segLen, kIOMemoryMapperNone);
        if (!pa || !segLen) return false;
        const uint64_t maxWant = limit - offset;
        vm_size_t run = segLen < maxWant ? vm_size_t(segLen) : vm_size_t(maxWant);
        if (!arm_aperture_contains_pa(pa) || !pmap_valid_address(pa)) return false;
        const vm_offset_t addr = phystokv_range(pa, &run);
        if (!addr || !run || run > maxWant || run > UINTPTR_MAX - addr) return false;
        // phystokv_range() maps DRAM as cacheable Normal WB-RWA. The GPU's
        // and WindowServer IOSurfaces use VM_WIMG_WCOMB (Normal Non-Cacheable);
        // reject any non-default-cacheable page so readSurfaceIntoRaw() falls back
        // to createMappingInTask(), honoring pmap_cache_attributes(pn).
        if (!enc::cacheablePhysicalRun(pa, uint64_t(run),
                                       [](uint64_t p) { return pmap_cache_attributes(ppnum_t(atop(p))); },
                                       VM_WIMG_MASK, VM_WIMG_USE_DEFAULT, VM_WIMG_COPYBACK))
          return false;
        curOff = offset;
        curVa = reinterpret_cast<const uint8_t *>(addr);
        curLen = uint64_t(run);
        va = curVa;
        len = curLen;
        return true;
      }
    } window{c.memory, c.offset, v.size};
    ok = enc::copySurfaceSegmentsToRaw(v, s->geom, rawDst, rawCap, window);
    if (!ok) {
      IOMemoryMap *map = c.memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere, c.offset, v.size);
      const uint8_t *src = map ? reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) : nullptr;
      ok = src && map->getLength() >= v.size && enc::copySurfaceToRaw(v, src, s->geom, rawDst, rawCap);
      OSSafeReleaseNULL(map);
    }
#else
    IOMemoryMap *map = c.memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere, c.offset, v.size);
    const uint8_t *src = map ? reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) : nullptr;
    ok = src && map->getLength() >= v.size && enc::copySurfaceToRaw(v, src, s->geom, rawDst, rawCap);
    OSSafeReleaseNULL(map);
#endif
    if (ok) surfFullRange = (v.format == cc("420f") || v.format == cc("xf20"));
    sm8750video::vtsurface::unlock(c);
    }
    c.memory->complete();
  }
  if (!ok && s->surfaceDiagLogs < 4) {
    ++s->surfaceDiagLogs;
    erhai_log::logf("Sm8750VideoVTEnc: ",
          "surface read failed id %u pid %d %s fmt %08x planes %u "
          "p0 %llux%llu off %llu bpr %llu p1 %llux%llu off %llu bpr %llu sz %llu want %ux%u %ub raw %u",
          id, s->cb.pid, found ? "layout" : "refused", v.format, v.planes,
          (unsigned long long)v.plane[0].width, (unsigned long long)v.plane[0].height,
          (unsigned long long)v.plane[0].offset, (unsigned long long)v.plane[0].stride,
          (unsigned long long)v.plane[1].width, (unsigned long long)v.plane[1].height,
          (unsigned long long)v.plane[1].offset, (unsigned long long)v.plane[1].stride,
          (unsigned long long)v.size, s->geom.width, s->geom.height, s->geom.bitDepth, s->geom.raw);
  }
  sm8750video::vtsurface::release(c);
  return ok;
}

// -----------------------------------------------------------------------------
// Frame slot helpers (caller holds s->lock).
// -----------------------------------------------------------------------------
FrameSlot *findSlotByToken(EncHostSession *s, int64_t token)
{
  for (auto &f : s->slots)
    if (f.state != FrameSlot::Free && f.token == token) return &f;
  return nullptr;
}

unsigned publishedCount(const EncHostSession *s)
{
  unsigned n = 0;
  for (const auto &f : s->slots)
    if (f.state == FrameSlot::Queued || f.state == FrameSlot::Submitted) ++n;
  return n;
}

FrameSlot *oldestInState(EncHostSession *s, FrameSlot::State want)
{
  FrameSlot *best = nullptr;
  for (auto &f : s->slots)
    if (f.state == want && (!best || f.serial < best->serial)) best = &f;
  return best;
}

// Caller holds s->lock.
void answerInvalidate(EncHostSession *s)
{
  if (!s->invalidateRequest || s->workerRunning || s->unanswered) return;
  Header rep;
  rep.type = cc("einv");
  rep.request = s->invalidateRequest;
  memcpy(rep.uuid, s->uuid, 16);
  s->invalidateRequest = 0;
  sendStatus(s->cb, rep, s->closeError ? kEncodeMalfunction : 0);
}

bool answerEfrmAdmission(EncHostSession *s, FrameSlot &f, uint64_t reqId)
{
  if (s->stopping || s->firstError || f.state != FrameSlot::Admitting) return false;
  uint8_t b[128];
  Writer w(b, sizeof b);
  w.header(cc("efrm"), FlagReply, s->uuid, reqId);
  w.s32(cc(",err"), 0);
  w.u32(cc(",inf"), 1u); // kVTEncodeInfo_Asynchronous
  const bool sent = sendWriter(s->cb, w, b);
  if (sent) {
    f.state = FrameSlot::Queued;
    f.efrmReq = 0;
    f.efrmDeadline = 0;
  } else {
    s->stopping = true;
  }
  return sent;
}

uint64_t nextHostRequest(EncHostSession *s)
{
  IOLockLock(s->lock);
  const uint64_t reqId = s->nextRequest++;
  IOLockUnlock(s->lock);
  return reqId;
}

// Wait for a Guest FlagGuestReply to Efds or Eemt while pumping HFI in the background.
bool waitGuestReply(EncHostSession *s, uint64_t reqId, uint32_t type, int &replyErr)
{
  const uint64_t endMs = nowMs() + kGuestReplyWaitMs;
  const uint64_t endUs = endMs * 1000ull;
  for (;;) {
    const uint32_t seen = sm8750_video_native_event_seq();
    IOLockLock(s->lock);
    const bool stop = s->stopping || s->firstError;
    const bool done = s->guest.type == type && s->guest.request == reqId && s->guest.replied;
    if (done) {
      replyErr = s->guestReplyErr;
      s->guest.clear();
    }
    IOLockUnlock(s->lock);
    if (done) return true;
    if (stop || nowMs() >= endMs) return false;
    uint64_t deadlineUs = endUs;
    if (s->nativePrepared) {
      const int prc = sm8750_video_native_enc_poll(s->native, nullptr);
      if (prc < 0) { noteFailure(s, 32, prc); return false; }
      const uint64_t natDl = sm8750_video_native_enc_deadline_us(s->native);
      if (natDl < deadlineUs) deadlineUs = natDl;
    }
    // Bounded event-driven wait for Guest paravirtualized reply (kVTParavirtualizationDefaultReplyTimeout).
    sm8750_video_native_wait(seen, deadlineUs);
  }
}

bool sendWithBackpressure(EncHostSession *s, const uint8_t *bytes, uint32_t len, bool countOwed,
                          int64_t markEmittedToken = 0, bool ignoreStop = false)
{
  const uint64_t end = nowMs() + kQueueRetryWaitMs;
  for (;;) {
    IOLockLock(s->lock);
    const bool stop = !ignoreStop && (s->stopping || s->firstError);
    if (!stop && sendRaw(s->cb, bytes, len)) {
      if (countOwed) {
        ++s->unanswered;
        if (markEmittedToken)
          if (FrameSlot *sf = findSlotByToken(s, markEmittedToken)) sf->emitted = true;
      }
      IOLockUnlock(s->lock);
      return true;
    }
    IOLockUnlock(s->lock);
    if (stop || nowMs() >= end) return false;
    // Retry while Guest dequeue thread drains IOSharedDataQueue (QueueBytes=256 KiB).
    IOSleep(kWorkerPollMs);
  }
}

int ensureNativePrepared(EncHostSession *s)
{
  if (s->nativePrepared) return 0;
  if (!s->native) {
    const int openRc = sm8750_video_native_open(&s->native);
    if (openRc) return openRc == -16 ? kEncoderBusy : kEncodeMalfunction;
  }
  IOLockLock(s->lock);
  const auto params = s->settings.toHfiParams();
  IOLockUnlock(s->lock);
  if (!s->geom.configure(params.width, params.height, params.stage1,
                         params.rateControl == 2 || params.rateControl == 3, params.hevc, params.bitDepth, params.ltrCount)) {
    sm8750_video_native_enc_close(s->native);
    s->native = 0;
    return kParamErr;
  }
  const int prepRc = sm8750_video_native_enc_prepare(s->native, &params);
  if (prepRc) {
    sm8750_video_native_enc_close(s->native);
    s->native = 0;
    return prepRc == -16 ? kEncoderBusy : kEncodeMalfunction;
  }
  s->avccScratchCap = s->geom.bitstream;
  s->sbufScratchCap = s->geom.bitstream + 16384u; // the longest list of coded pictures takes 14.5 KiB
  s->avccScratch = static_cast<uint8_t *>(IOMalloc(s->avccScratchCap));
  s->sbufScratch = static_cast<uint8_t *>(IOMalloc(s->sbufScratchCap));
  if (!s->avccScratch || !s->sbufScratch) {
    if (s->avccScratch) { IOFree(s->avccScratch, s->avccScratchCap); s->avccScratch = nullptr; }
    if (s->sbufScratch) { IOFree(s->sbufScratch, s->sbufScratchCap); s->sbufScratch = nullptr; }
    sm8750_video_native_enc_close(s->native);
    s->native = 0;
    return kNoMemory;
  }
  s->nativePrepared = true;
  IOLog("Sm8750VideoVTEnc: HFI %s %u-bit encoder started session %08x %ux%u fps %u br %u rc %u gop %u stage %u\n",
        params.hevc ? "HEVC" : "H.264", params.bitDepth, s->native, params.width, params.height, params.fps, params.bitrate,
        params.rateControl, params.gopFrames, params.stage1 ? 1u : 2u);
  return 0;
}

void encWorker(void *arg, wait_result_t)
{
  EncHostSession *s = static_cast<EncHostSession *>(arg);
  thread_set_thread_name(current_thread(), "sm8750-video-enc");

  for (;;) {
    const uint32_t seen = sm8750_video_native_event_seq();
    bool didWork = false;
    bool rawFull = false;
    IOLockLock(s->lock);
    const bool stop = s->stopping || s->firstError;
    if (!stop) {
      FrameSlot *adm = oldestInState(s, FrameSlot::Admitting);
      if (adm && adm->efrmReq) {
        if (nowMs() >= adm->efrmDeadline) {
          IOLockUnlock(s->lock);
          noteFailure(s, 40, kEncodeMalfunction);
          break;
        }
        if (publishedCount(s) < kPublishedWindow && answerEfrmAdmission(s, *adm, adm->efrmReq))
          didWork = true;
      }
    }
    const bool stop2 = s->stopping || s->firstError;
    IOLockUnlock(s->lock);
    if (stop || stop2) break;

    // 1. Poll HFI for completed BITSTREAM frames and emit Efds / Eemt.
    if (s->nativePrepared) {
      sm8750video::native::EncOutput out;
      const int prc = sm8750_video_native_enc_poll(s->native, &out);
      if (prc < 0) { noteFailure(s, 41, prc); break; }
      if (prc == 0) {
        didWork = true;
        IOLockLock(s->lock);
        const bool isHevc = s->settings.hevc;
        IOLockUnlock(s->lock);
        uint32_t avccLen = 0;
        bool isSync = false, psUpdated = false;
        const bool okConv = isHevc
          ? enc::convertHevcAnnexBToHvcc(
              const_cast<const uint8_t *>(out.cpu), out.bytes,
              s->avccScratch, s->avccScratchCap, avccLen,
              s->hevcParamSets, isSync, psUpdated)
          : enc::convertAnnexBToAvcc(
              const_cast<const uint8_t *>(out.cpu), out.bytes,
              s->avccScratch, s->avccScratchCap, avccLen,
              s->paramSets, isSync, psUpdated);
        const int relRc = sm8750_video_native_enc_release_output(s->native, out.index);
        if (relRc) { noteFailure(s, 42, relRc); break; }

        IOLockLock(s->lock);
        FrameSlot *slot = findSlotByToken(s, int64_t(out.token));
        FrameSlot copy = slot ? *slot : FrameSlot{};
        if (slot && copy.state == FrameSlot::Submitted) s->settings.fullRange = copy.fullRange;
        const enc::EncSettings settingsSnap = s->settings;
        IOLockUnlock(s->lock);
        if (!slot || copy.state != FrameSlot::Submitted) { noteFailure(s, 43, kBadData); break; }

        const bool psReady = isHevc ? s->hevcParamSets.valid() : s->paramSets.valid();
        if (!okConv || !psReady) { noteFailure(s, 44, kEncodeMalfunction); break; }

        // Request Guest CMVideoFormatDescription via Efds on first IDR or parameter-set update.
        bool sendFdsc = false;
        if (!s->efdsDone || psUpdated) {
          s->avcCLen = isHevc ? enc::buildHvcC(s->hevcParamSets, s->avcC, sizeof s->avcC)
                              : enc::buildAvcC(s->paramSets, s->avcC, sizeof s->avcC);
          if (!s->avcCLen) { noteFailure(s, 45, kEncodeMalfunction); break; }
          Plist *efdsPlist = new Plist();
          if (!efdsPlist) { noteFailure(s, 46, kNoMemory); break; }
          const uint64_t reqId = nextHostRequest(s);
          const uint32_t efdsLen = enc::buildEfdsMessage(
            *efdsPlist, s->uuid, reqId, s->geom.width, s->geom.height,
            s->avcC, s->avcCLen, settingsSnap, s->chunkBuf, sizeof s->chunkBuf, isHevc);
          delete efdsPlist;
          if (!efdsLen) { noteFailure(s, 46, kEncodeMalfunction); break; }

          IOLockLock(s->lock);
          const bool admitted = !s->stopping && !s->firstError &&
                                s->guest.begin(reqId, cc("Efds"), nowMs());
          IOLockUnlock(s->lock);
          if (!admitted || !sendWithBackpressure(s, s->chunkBuf, efdsLen, true)) { noteFailure(s, 47, kEncodeMalfunction); break; }

          int repErr = kEncodeMalfunction;
          if (!waitGuestReply(s, reqId, cc("Efds"), repErr) || repErr) {
            noteFailure(s, 48, repErr ? repErr : kEncodeMalfunction);
            break;
          }
          s->efdsDone = true;
          sendFdsc = true;
        }

        const uint32_t sbufLen = enc::serializeSampleBuffer(
          s->avccScratch, avccLen, s->avcC, s->avcCLen,
          s->geom.width, s->geom.height, copy.pts, copy.dur,
          isSync, sendFdsc, &settingsSnap, s->sbufScratch, s->sbufScratchCap, isHevc, &copy.pictures);
        if (!sbufLen) { noteFailure(s, 49, kEncodeMalfunction); break; }

        const uint64_t eemtReq = nextHostRequest(s);
        IOLockLock(s->lock);
        const bool admitted = !s->stopping && !s->firstError &&
                              s->guest.begin(eemtReq, cc("Eemt"), nowMs());
        IOLockUnlock(s->lock);
        if (!admitted) { noteFailure(s, 50, kEncodeMalfunction); break; }

        // Once the first fragment is queued, finish the rest even if einv sets stopping so no
        // dangling FlagFragment is left ahead of cleanup Eemt messages.
        bool startedEemt = false;
        const bool sent = enc::emitEemt(
          s->uuid, eemtReq, copy.token, 0, 1u, copy.inputUuid,
          s->sbufScratch, sbufLen, s->chunkBuf,
          [&](const uint8_t *bytes, uint32_t len, bool finalChunk) {
            const bool ok = sendWithBackpressure(s, bytes, len, finalChunk,
                                                   finalChunk ? copy.token : 0, startedEemt);
            if (ok) startedEemt = true;
            return ok;
          });
        if (!sent) { noteFailure(s, 51, kEncodeMalfunction); break; }

        int repErr = kEncodeMalfunction;
        if (!waitGuestReply(s, eemtReq, cc("Eemt"), repErr) || repErr) {
          noteFailure(s, 52, repErr ? repErr : kEncodeMalfunction);
          break;
        }

        IOLockLock(s->lock);
        if (FrameSlot *done = findSlotByToken(s, copy.token)) {
          done->state = FrameSlot::Free;
          if (s->pendingCount) --s->pendingCount;
          ++s->framesOut;
        }
        IOLockUnlock(s->lock);
      }
    }

    // 2. Submit the oldest queued input frame to HFI if a RAW slot is available.
    IOLockLock(s->lock);
    FrameSlot *q = oldestInState(s, FrameSlot::Queued);
    FrameSlot nextIn = q ? *q : FrameSlot{};
    IOLockUnlock(s->lock);
    if (q) {
      if (!s->nativePrepared) {
        const int prepErr = ensureNativePrepared(s);
        if (prepErr) { noteFailure(s, 53, prepErr); break; }
      }
      uint32_t rawIdx = 0, rawCap = 0;
      uint8_t *rawDst = nullptr;
      const int acq = sm8750_video_native_enc_acquire_input(s->native, &rawIdx, &rawDst, &rawCap);
      if (acq < 0) { noteFailure(s, 54, acq); break; }
      if (acq == 0) {
        bool surfFullRange = false;
        const bool copied = readSurfaceIntoRaw(s, nextIn.surfaceId, rawDst, rawCap, surfFullRange);
        if (!copied) {
          sm8750_video_native_enc_abort_input(s->native, rawIdx);
          noteFailure(s, 55, kBadData);
          break;
        }
        IOLockLock(s->lock);
        if (surfFullRange != s->hfiFullRange) {
          s->hfiFullRange = surfFullRange;
          nextIn.frame.colorInfo = s->settings.packedColorInfo(surfFullRange);
        }
        IOLockUnlock(s->lock);
        const int subRc = sm8750_video_native_enc_submit_input(
          s->native, rawIdx, uint64_t(nextIn.token), &nextIn.frame);
        if (subRc) { noteFailure(s, 56, subRc); break; }
        IOLockLock(s->lock);
        if (FrameSlot *sf = findSlotByToken(s, nextIn.token)) {
          sf->state = FrameSlot::Submitted;
          sf->fullRange = surfFullRange;
        }
        IOLockUnlock(s->lock);
        didWork = true;
      } else {
        rawFull = true;
      }
    }

    // 3. CompleteFrames (ecfr) barrier: reply once all pending frames have been emitted & ACKed.
    IOLockLock(s->lock);
    if (s->completeWanted && s->pendingCount == 0 && !s->stopping && !s->firstError) {
      Header h;
      h.type = cc("ecfr");
      h.request = s->completeRequest;
      memcpy(h.uuid, s->uuid, 16);
      s->completeWanted = false;
      sendStatus(s->cb, h, 0);
    }
    IOLockUnlock(s->lock);

    if (didWork) continue;

    // 4. Wait for Iris IRQ, guest reply, new frame, or deadline without busy polling.
    uint64_t deadlineUs = UINT64_MAX;
    IOLockLock(s->lock);
    const bool wakeNow = s->stopping || s->firstError ||
                         (!rawFull && oldestInState(s, FrameSlot::Queued) != nullptr) ||
                         (s->completeWanted && s->pendingCount == 0);
    if (!wakeNow) {
      for (const auto &f : s->slots) {
        if (f.state == FrameSlot::Admitting && f.efrmReq) {
          const uint64_t d = f.efrmDeadline * 1000ull;
          if (d < deadlineUs) deadlineUs = d;
        }
      }
    }
    IOLockUnlock(s->lock);
    if (wakeNow) continue;
    if (s->nativePrepared) {
      const uint64_t natDl = sm8750_video_native_enc_deadline_us(s->native);
      if (natDl < deadlineUs) deadlineUs = natDl;
    }
    sm8750_video_native_wait(seen, deadlineUs);
  }

  // Fail-closed cleanup on exit. Admit any held async efrm first, then complete every accepted
  // frame that has not already emitted Eemt (so invalidation never hangs the caller waiting for
  // Eemt, and an error during waitGuestReply never sends a duplicate Eemt).
  IOLockLock(s->lock);
  const bool invalidated = s->invalidateRequest != 0;
  const int err = s->firstError ? s->firstError : kEncodeMalfunction;
  const int dropErr = (invalidated && !s->firstError) ? 0 : err;
  s->stopping = true;
  s->guest.cancel();
  const bool finishPending = s->completeWanted;
  const uint64_t finishReq = s->completeRequest;
  s->completeWanted = false;
  for (auto &f : s->slots) {
    if (f.state == FrameSlot::Admitting && f.efrmReq) {
      uint8_t b[128];
      Writer w(b, sizeof b);
      w.header(cc("efrm"), FlagReply, s->uuid, f.efrmReq);
      w.s32(cc(",err"), 0);
      w.u32(cc(",inf"), 1u); // kVTEncodeInfo_Asynchronous
      f.efrmReq = 0;
      const bool admitted = sendWriter(s->cb, w, b);
      if (!admitted) {
        f.state = FrameSlot::Free;
        if (s->pendingCount) --s->pendingCount;
        continue;
      }
      f.state = FrameSlot::Queued;
    }
    if (f.state != FrameSlot::Free) {
      const FrameSlot drop = f;
      f.state = FrameSlot::Free;
      if (s->pendingCount) --s->pendingCount;
      if (!drop.emitted) {
        const uint64_t reqId = s->nextRequest++;
        (void)enc::emitEemt(
          s->uuid, reqId, drop.token, dropErr, 3u, drop.inputUuid,
          nullptr, 0, s->chunkBuf,
          [&](const uint8_t *bytes, uint32_t len, bool finalChunk) {
            const bool sent = sendRaw(s->cb, bytes, len);
            if (sent && finalChunk) ++s->unanswered;
            return sent;
          });
      }
    }
  }
  IOLockUnlock(s->lock);

  if (finishPending) {
    Header h;
    h.type = cc("ecfr");
    h.request = finishReq;
    memcpy(h.uuid, s->uuid, 16);
    sendStatus(s->cb, h, err);
  }
  if (s->native) {
    sm8750_video_native_enc_cancel(s->native);
    s->closeError = sm8750_video_native_enc_close(s->native);
    IOLog("Sm8750VideoVTEnc: worker close session %08x status %d frames-in %u frames-out %u\n",
          s->native, s->closeError, s->framesIn, s->framesOut);
    s->native = 0;
    s->nativePrepared = false;
  }
  if (s->avccScratch) { IOFree(s->avccScratch, s->avccScratchCap); s->avccScratch = nullptr; }
  if (s->sbufScratch) { IOFree(s->sbufScratch, s->sbufScratchCap); s->sbufScratch = nullptr; }

  IOLockLock(s->lock);
  s->workerRunning = false;
  answerInvalidate(s);
  IOLockWakeup(s->lock, &s->workerRunning, false);
  IOLockUnlock(s->lock);
  thread_terminate(current_thread());
}

void teardownEncSession(EncHostSession *s)
{
  if (!s) return;
  IOLockLock(s->lock);
  s->stopping = true;
  IOLockWakeup(s->lock, &s->busyWake, false);
  sm8750_video_native_wake();
  while (s->workerRunning) IOLockSleep(s->lock, &s->workerRunning, THREAD_UNINT);
  IOLockUnlock(s->lock);
  if (s->native) {
    s->closeError = sm8750_video_native_enc_close(s->native);
    s->native = 0;
    s->nativePrepared = false;
  }
  if (s->avccScratch) { IOFree(s->avccScratch, s->avccScratchCap); s->avccScratch = nullptr; }
  if (s->sbufScratch) { IOFree(s->sbufScratch, s->sbufScratchCap); s->sbufScratch = nullptr; }
}

bool startEncWorker(EncHostSession *s)
{
  IOLockLock(s->lock);
  if (s->workerRunning) { IOLockUnlock(s->lock); return true; }
  s->workerRunning = true;
  IOLockUnlock(s->lock);
  thread_t t = nullptr;
  if (kernel_thread_start(encWorker, s, &t) != KERN_SUCCESS) {
    IOLockLock(s->lock);
    s->workerRunning = false;
    s->stopping = true;
    IOLockUnlock(s->lock);
    return false;
  }
  thread_deallocate(t);
  return true;
}

} // namespace

extern "C" {

unsigned sm8750_video_vtenc_inventory(vtwire::Plist *plist, int *entries, unsigned maxEntries)
{
  if (!plist || !entries || !maxEntries || !sm8750_video_native_ready()) return 0;
  unsigned n = 0;
  entries[n++] = enc::inventoryEntry(*plist, false);
  if (maxEntries >= 2) entries[n++] = enc::inventoryEntry(*plist, true);
  return n;
}

void sm8750_video_vtenc_destroy(void **sessionSlot)
{
  if (!sessionSlot || !*sessionSlot) return;
  auto *s = static_cast<EncHostSession *>(*sessionSlot);
  *sessionSlot = nullptr;
  teardownEncSession(s);
  IOLockFree(s->lock);
  delete s;
}

bool sm8750_video_vtenc_owns(const void *session, const uint8_t uuid[16])
{
  return session && !memcmp(static_cast<const EncHostSession *>(session)->uuid, uuid, 16);
}

int sm8750_video_vtenc_message(void **sessionSlot, const enc::HostCallbacks *cb,
                              const uint8_t *m, uint32_t n,
                              const uint32_t *surfaces, unsigned surfaceCount)
{
  Header h;
  if (!sessionSlot || !cb || !m || !header(m, n, h)) return -1;
  auto *s = static_cast<EncHostSession *>(*sessionSlot);

  // Guest replies to host-initiated requests (Epba, Efds, Eemt).
  if (h.flags == FlagGuestReply) {
    if (!s || memcmp(s->uuid, h.uuid, 16) != 0) return -1;
    int32_t err = 0;
    paramS32(m, n, cc(",err"), err);
    if (h.type == cc("Epba")) {
      uint32_t dropSid = 0;
      IOLockLock(s->lock);
      const bool match = s->estaPending && s->epbaRequest == h.request;
      const bool live = match && !s->stopping;
      const bool owed = match && s->unanswered > 0;
      const uint64_t estaReq = s->estaRequest;
      if (match) {
        s->estaPending = false;
        s->epbaRequest = 0;
        if (live && !err) {
          s->startedSession = true;
        } else {
          dropSid = s->native;
          s->native = 0;
        }
      }
      if (owed) {
        --s->unanswered;
        answerInvalidate(s);
      }
      IOLockUnlock(s->lock);
      if (dropSid) sm8750_video_native_enc_close(dropSid);
      if (!live) return owed ? 0 : -1;
      Header rep;
      rep.type = cc("esta");
      rep.request = estaReq;
      memcpy(rep.uuid, s->uuid, 16);
      sendStatus(*cb, rep, err);
      return 0;
    }
    if (h.type != cc("Efds") && h.type != cc("Eemt")) return -1;
    IOLockLock(s->lock);
    const bool owed = !s->estaPending && s->unanswered > 0;
    const bool awaited = !s->stopping && !s->guest.expired(nowMs()) && s->guest.reply(h.request, h.type);
    if (awaited) s->guestReplyErr = err;
    if (owed) {
      --s->unanswered;
      answerInvalidate(s);
    }
    IOLockUnlock(s->lock);
    if (awaited) sm8750_video_native_wake();
    return owed ? 0 : -1;
  }

  if (h.flags != FlagRequest && h.flags != 0) return kBadData;

  if (h.type == cc("+enc")) {
    int32_t codec = 0;
    Param cidParam;
    char cid[96] = {};
    const bool gotCid = param(m, n, cc(",cid"), cidParam) && cidParam.type == cc("=pls") &&
                        plistString(cidParam.value, cidParam.size, cid, sizeof cid);
    const bool isAvc = gotCid && !strcmp(cid, enc::kAvcEncoderId);
    const bool isHevc = gotCid && !strcmp(cid, enc::kHevcEncoderId);
    const uint32_t wantCodec = isHevc ? cc("hvc1") : cc("avc1");
    const bool codOk = !param(m, n, cc(",cod"), cidParam) ||
                       (paramS32(m, n, cc(",cod"), codec) && uint32_t(codec) == wantCodec);
    if (s || (!isAvc && !isHevc) || !codOk || !sm8750_video_native_ready()) {
      sendStatus(*cb, h, kUnsupported);
      return 0;
    }
    s = new EncHostSession();
    if (s) s->lock = IOLockAlloc();
    if (!s || !s->lock) {
      delete s;
      sendStatus(*cb, h, kNoMemory);
      return 0;
    }
    s->cb = *cb;
    memcpy(s->uuid, h.uuid, 16);
    s->settings.configureCodec(isHevc);
    *sessionSlot = s;

    Plist *p = new Plist();
    if (!p) {
      sendStatus(*cb, h, kNoMemory);
      return 0;
    }
    uint8_t b[320];
    const int k = p->string("VTHostBuildVersion");
    const int v = p->string(isHevc ? "Sm8750Video native HEVC encoder" : "Sm8750Video native H.264 encoder");
    const int info = p->dict(&k, &v, 1);
    Writer w(b, sizeof b);
    w.header(h.type, FlagReply, h.uuid, h.request);
    w.s32(cc(",err"), 0);
    w.u32(cc(",ver"), 6);
    w.plist(cc(",hin"), *p, info);
    sendWriter(*cb, w, b);
    delete p;
    IOLog("Sm8750VideoVTEnc: +enc opened %s pid %d\n", isHevc ? enc::kHevcEncoderId : enc::kAvcEncoderId, cb->pid);
    return 0;
  }

  if (!s || memcmp(s->uuid, h.uuid, 16) != 0) {
    if (h.type == cc("efrm")) return kBadState;
    if (h.flags & FlagRequest) sendStatus(*cb, h, kBadState);
    return 0;
  }

  switch (h.type) {
  case cc("esup"): {
    Plist *p = new Plist();
    if (!p) { sendStatus(*cb, h, kNoMemory); break; }
    uint8_t b[2048];
    const int root = enc::supportedProperties(*p, s->settings.hevc);
    Writer w(b, sizeof b);
    w.header(h.type, FlagReply, h.uuid, h.request);
    w.s32(cc(",err"), 0);
    w.plist(cc(",sup"), *p, root);
    sendWriter(*cb, w, b);
    delete p;
    break;
  }
  case cc("ecop"): {
    Param kp;
    char key[96] = {};
    if (!param(m, n, cc(",key"), kp) || kp.type != cc("=pls") ||
        !plistString(kp.value, kp.size, key, sizeof key)) {
      sendStatus(*cb, h, kParamErr);
      break;
    }
    Plist *p = new Plist();
    if (!p) { sendStatus(*cb, h, kNoMemory); break; }
    int valNode = -1;
    IOLockLock(s->lock);
    const bool active = s->startedSession && !s->stopping;
    const int rc = s->settings.copyProperty(key, active, *p, valNode);
    IOLockUnlock(s->lock);
    if (rc) {
      delete p;
      sendStatus(*cb, h, rc);
      break;
    }
    uint8_t b[512];
    Writer w(b, sizeof b);
    w.header(h.type, FlagReply, h.uuid, h.request);
    w.s32(cc(",err"), 0);
    w.plist(cc(",val"), *p, valNode);
    sendWriter(*cb, w, b);
    delete p;
    break;
  }
  case cc("eset"): {
    Param kp, vp;
    char key[96] = {};
    enc::PlistView pv;
    if (!param(m, n, cc(",key"), kp) || kp.type != cc("=pls") ||
        !plistString(kp.value, kp.size, key, sizeof key) ||
        !param(m, n, cc(",val"), vp) || vp.type != cc("=pls") ||
        !pv.parse(vp.value, vp.size)) {
      sendStatus(*cb, h, kParamErr);
      break;
    }
    IOLockLock(s->lock);
    const bool profileLocked = s->nativePrepared;
    const int rc = s->settings.applyProperty(key, pv, pv.topObject, profileLocked);
    if (!rc && s->nativePrepared) {
      if (!strcmp(key, "AverageBitRate") || !strcmp(key, "ConstantBitRate"))
        s->pendingDynBitrate = s->settings.effectiveBitrate();
      else if (!strcmp(key, "MaxKeyFrameInterval") || !strcmp(key, "MaxKeyFrameIntervalDuration") ||
               !strcmp(key, "AllowTemporalCompression"))
        s->pendingDynGop = int32_t(s->settings.effectiveGopFrames());
    }
    IOLockUnlock(s->lock);
    sendStatus(*cb, h, rc);
    break;
  }
  case cc("emul"): {
    Param pp;
    enc::PlistView pv;
    if (!param(m, n, cc(",pro"), pp) || pp.type != cc("=pls") || !pv.parse(pp.value, pp.size)) {
      sendStatus(*cb, h, kParamErr);
      break;
    }
    int firstRc = 0;
    IOLockLock(s->lock);
    const bool profileLocked = s->nativePrepared;
    const bool walked = pv.forEachDict(pv.topObject, [&](const char *key, uint64_t valRef) {
      const int rc = s->settings.applyProperty(key, pv, valRef, profileLocked);
      // Ignore unsupported optional keys in bulk set unless a known key is malformed or locked.
      if ((rc == kParamErr || rc == kPropReadOnly) && !firstRc) firstRc = rc;
      if (!rc && s->nativePrepared) {
        if (!strcmp(key, "AverageBitRate") || !strcmp(key, "ConstantBitRate"))
          s->pendingDynBitrate = s->settings.effectiveBitrate();
        else if (!strcmp(key, "MaxKeyFrameInterval") || !strcmp(key, "MaxKeyFrameIntervalDuration") ||
                 !strcmp(key, "AllowTemporalCompression"))
          s->pendingDynGop = int32_t(s->settings.effectiveGopFrames());
      }
      return true;
    });
    IOLockUnlock(s->lock);
    sendStatus(*cb, h, walked ? firstRc : kParamErr);
    break;
  }
  case cc("esta"): {
    int32_t w = 0, ht = 0;
    if (!paramWxh(m, n, cc(",vdi"), w, ht) ||
        !sm8750video::session::EncGeometry::supports(uint32_t(w), uint32_t(ht), s->settings.bitDepth)) {
      sendStatus(*cb, h, kUnsupported);
      break;
    }
    IOLockLock(s->lock);
    const bool busyState = s->startedSession || s->estaPending || s->stopping || s->native != 0;
    IOLockUnlock(s->lock);
    if (busyState) {
      sendStatus(*cb, h, kBadState);
      break;
    }
    uint32_t reservedSid = 0;
    const int openRc = sm8750_video_native_open(&reservedSid);
    if (openRc) {
      sendStatus(*cb, h, openRc == -16 ? kEncoderBusy : kEncodeMalfunction);
      break;
    }
    IOLockLock(s->lock);
    if (s->startedSession || s->estaPending || s->stopping || s->native != 0) {
      IOLockUnlock(s->lock);
      sm8750_video_native_enc_close(reservedSid);
      sendStatus(*cb, h, kBadState);
      break;
    }
    s->native = reservedSid;
    s->settings.width = uint32_t(w);
    s->settings.height = uint32_t(ht);
    const bool isHevc = s->settings.hevc;
    const uint64_t epbaReq = s->nextRequest++;
    s->estaPending = true;
    s->estaRequest = h.request;
    s->epbaRequest = epbaReq;
    IOLockUnlock(s->lock);

    // Send Epba asynchronously; reply to esta when Guest ACKs Epba (no wait inside selector3).
    Plist *p = new Plist();
    if (!p) {
      IOLockLock(s->lock);
      s->estaPending = false;
      s->epbaRequest = 0;
      const uint32_t dropSid = s->native;
      s->native = 0;
      IOLockUnlock(s->lock);
      if (dropSid) sm8750_video_native_enc_close(dropSid);
      sendStatus(*cb, h, kNoMemory);
      break;
    }
    uint8_t b[640];
    const int pba = enc::pixelBufferAttributes(*p, uint32_t(w), uint32_t(ht), isHevc);
    Writer wr(b, sizeof b);
    wr.header(cc("Epba"), FlagHostRequest, s->uuid, epbaReq);
    wr.plist(cc(",pba"), *p, pba);
    IOLockLock(s->lock);
    bool sent = false;
    const bool stopped = s->stopping;
    if (!stopped) {
      sent = sendWriter(*cb, wr, b);
      if (sent) ++s->unanswered;
    }
    if (!sent) {
      s->estaPending = false;
      s->epbaRequest = 0;
      const uint32_t dropSid = s->native;
      s->native = 0;
      IOLockUnlock(s->lock);
      delete p;
      if (dropSid) sm8750_video_native_enc_close(dropSid);
      sendStatus(*cb, h, stopped ? kBadState : kEncodeMalfunction);
      break;
    }
    IOLockUnlock(s->lock);
    delete p;
    break;
  }
  case cc("epfr"): {
    IOLockLock(s->lock);
    const bool ready = s->startedSession && !s->stopping && !s->firstError;
    IOLockUnlock(s->lock);
    if (!ready) { sendStatus(*cb, h, kBadState); break; }
    const int prepErr = ensureNativePrepared(s);
    if (prepErr) { sendStatus(*cb, h, prepErr); break; }
    if (!startEncWorker(s)) { sendStatus(*cb, h, kNoMemory); break; }
    sendStatus(*cb, h, 0);
    break;
  }
  case cc("efrm"): {
    int64_t token = 0;
    Time pts, dur;
    Param uuiParam, fprParam;
    if (!paramS64(m, n, cc(",frm"), token) || !paramTime(m, n, cc(",pts"), pts) ||
        !paramTime(m, n, cc(",dur"), dur) || !param(m, n, cc(",uui"), uuiParam) ||
        uuiParam.type != cc("=uui") || uuiParam.size != 16 ||
        surfaceCount < 1 || !surfaces || !surfaces[0]) {
      return kBadData;
    }
    enc::FrameOptions options;
    enc::PlistView pv;
    if (param(m, n, cc(",fpr"), fprParam) && fprParam.type == cc("=pls") && pv.parse(fprParam.value, fprParam.size))
      options.parse(pv);
    IOLockLock(s->lock);
    if (!s->startedSession || s->stopping || s->firstError || s->completeWanted ||
        s->pendingCount >= kPendingCap || findSlotByToken(s, token)) {
      IOLockUnlock(s->lock);
      return kBadState;
    }
    if (!s->workerRunning) {
      IOLockUnlock(s->lock);
      if (!startEncWorker(s)) return kNoMemory;
      IOLockLock(s->lock);
    }
    FrameSlot *slot = nullptr;
    for (auto &f : s->slots) if (f.state == FrameSlot::Free) { slot = &f; break; }
    if (!slot) { IOLockUnlock(s->lock); return kBadState; }
    *slot = FrameSlot{};
    slot->state = FrameSlot::Admitting;
    slot->token = token;
    slot->pts = pts;
    slot->dur = dur;
    memcpy(slot->inputUuid, uuiParam.value, 16);
    slot->surfaceId = surfaces[0];
    if (s->settings.clientControl && !s->references.code(options, s->settings.longTermSlots(), slot->frame, slot->pictures)) {
      slot->state = FrameSlot::Free;
      IOLockUnlock(s->lock);
      return kParamErr;
    }
    if (!options.reportPictures) slot->pictures.count = 0;
    slot->serial = ++s->nextSerial;
    slot->frame.key = options.key;
    slot->frame.qp = options.qp;
    slot->frame.layers = options.temporalId ? options.temporalId + 1 : 0;
    slot->frame.bitrate = s->pendingDynBitrate;
    slot->frame.gop = s->pendingDynGop;
    s->pendingDynBitrate = 0;
    s->pendingDynGop = -1;
    ++s->pendingCount;
    ++s->framesIn;

    const bool defer = publishedCount(s) >= kPublishedWindow || oldestInState(s, FrameSlot::Admitting) != slot;
    bool sent = false;
    if (defer) {
      slot->efrmReq = h.request;
      slot->efrmDeadline = nowMs() + kHoldReplyMs;
    } else {
      sent = answerEfrmAdmission(s, *slot, h.request);
      if (!sent) {
        slot->state = FrameSlot::Free;
        if (s->pendingCount) --s->pendingCount;
      }
    }
    IOLockUnlock(s->lock);
    sm8750_video_native_wake();
    if (!defer && !sent) return kEncodeMalfunction;
    break;
  }
  case cc("ecfr"): {
    IOLockLock(s->lock);
    if (!s->startedSession || s->invalidateRequest != 0) {
      IOLockUnlock(s->lock);
      sendStatus(*cb, h, kBadState);
      break;
    }
    if (s->firstError) {
      const int e = s->firstError;
      IOLockUnlock(s->lock);
      sendStatus(*cb, h, e);
      break;
    }
    if (!s->workerRunning || s->pendingCount == 0) {
      IOLockUnlock(s->lock);
      sendStatus(*cb, h, 0);
      break;
    }
    if (s->completeWanted) {
      IOLockUnlock(s->lock);
      sendStatus(*cb, h, kBadState);
      break;
    }
    s->completeWanted = true;
    s->completeRequest = h.request;
    IOLockUnlock(s->lock);
    sm8750_video_native_wake();
    break;
  }
  case cc("einv"): {
    uint32_t dropSid = 0;
    uint8_t *dropAvcc = nullptr, *dropSbuf = nullptr;
    uint32_t dropAvccCap = 0, dropSbufCap = 0;
    IOLockLock(s->lock);
    s->stopping = true;
    s->invalidateRequest = h.request;
    IOLockWakeup(s->lock, &s->busyWake, false);
    if (!s->workerRunning) {
      dropSid = s->native;
      s->native = 0;
      s->nativePrepared = false;
      dropAvcc = s->avccScratch; dropAvccCap = s->avccScratchCap; s->avccScratch = nullptr;
      dropSbuf = s->sbufScratch; dropSbufCap = s->sbufScratchCap; s->sbufScratch = nullptr;
      IOLockUnlock(s->lock);
      const int closeRc = dropSid ? sm8750_video_native_enc_close(dropSid) : 0;
      if (dropAvcc) IOFree(dropAvcc, dropAvccCap);
      if (dropSbuf) IOFree(dropSbuf, dropSbufCap);
      IOLockLock(s->lock);
      if (dropSid) s->closeError = closeRc;
    }
    answerInvalidate(s);
    IOLockUnlock(s->lock);
    sm8750_video_native_wake();
    break;
  }
  case cc("-enc"):
    sm8750_video_vtenc_destroy(sessionSlot);
    break;
  // Multi-pass, tile, and multi-image encode paths are explicitly declined.
  case cc("ebps"): case cc("eeps"): case cc("ests"): case cc("etil"):
  case cc("epti"): case cc("ecti"): case cc("emif"):
    sendStatus(*cb, h, kUnsupported);
    break;
  default:
    if (h.flags & FlagRequest) sendStatus(*cb, h, kPropNotSupported);
    break;
  }
  return 0;
}

} // extern "C"
