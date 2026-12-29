// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026 OnePlus Pad 2 Pro macOS Port Contributors.
// vt/Sm8750VideoVTHost.cpp against a guest that keeps the books VideoToolbox keeps: VTDecompressionSessionInvalidate sends dinv,
// drops the decoder's session on the answer, and then waits without a limit until every asynchronous frame has completed, which
// takes a Demt that arrives while the session is still there. A frame left over hangs the caller's thread.
#include <cassert>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include "EncHostFixture.h"
#include "vt/Sm8750VideoNative.h"
#include "vt/Sm8750VideoVTCallerSurface.h"
#include "vt/Sm8750VideoVTEncHost.h"
#include "VideoFixture.h"
using namespace vtwire;

extern "C" {
void *droidvm_vthost_client_open(void *transport, bool (*send)(void *, const uint8_t *, uint32_t), task_t task, int pid);
void droidvm_vthost_client_close(void *host);
int droidvm_vthost_message(void *host, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount);
}

namespace {
struct Firmware {
  std::mutex lock;
  std::condition_variable event;
  uint32_t sequence = 0, session = 0;
  int error = 0;
  std::vector<uint64_t> submitted;
  struct Output { uint64_t token; uint32_t index; bool visible = false; };
  std::vector<Output> ready;
  IOMemoryDescriptor raw;
  bool rawBusy = false;   // The one RAW slot is unavailable while queued or on loan.
  void change(const std::function<void()> &f)
  {
    { std::lock_guard<std::mutex> l(lock); f(); ++sequence; }
    event.notify_all();
  }
} firmware;

struct Guest {
  std::mutex lock;
  std::condition_variable event;
  void *host = nullptr;
  uint8_t uuid[16] = {7};
  uint64_t request = 100;
  std::vector<std::vector<uint8_t>> requests;          // the host's, not answered yet
  std::map<uint64_t, std::pair<int32_t, int32_t>> replies;   // by request: ,err ,inf
  std::map<int64_t, std::pair<int32_t, int32_t>> completed;  // by frame: ,err ,inf
  std::set<int64_t> inFlight;
  uint64_t invalidate = 0;

  Guest() { host = droidvm_vthost_client_open(this, receive, this, 42); }
  ~Guest() { droidvm_vthost_client_close(host); }

  static bool receive(void *self, const uint8_t *bytes, uint32_t size)
  {
    auto *g = static_cast<Guest *>(self);
    Header h;
    assert(header(bytes, size, h));
    {
      std::lock_guard<std::mutex> l(g->lock);
      if (h.flags == FlagReply) {
        int32_t error = 0, info = 0;
        paramS32(bytes, size, cc(",err"), error);
        paramS32(bytes, size, cc(",inf"), info);
        assert(g->replies.emplace(h.request, std::make_pair(error, info)).second);
        // From here a Demt finds no session: the frames still in flight would never complete.
        if (h.request == g->invalidate) assert(g->inFlight.empty() && g->requests.empty());
      } else if (h.flags == FlagHostRequest) {
        g->requests.emplace_back(bytes, bytes + size);
      }
    }
    g->event.notify_all();
    return true;
  }
  int send(const std::vector<uint8_t> &m) { return droidvm_vthost_message(host, m.data(), uint32_t(m.size()), nullptr, 0); }
  std::vector<uint8_t> message(uint32_t type, const std::function<void(Writer &)> &body = nullptr)
  {
    std::vector<uint8_t> m(4096);
    Writer w(m.data(), uint32_t(m.size()));
    w.header(type, FlagRequest, uuid, ++request);
    if (body) body(w);
    assert(w.ok());
    m.resize(w.size());
    return m;
  }
  template <class F> void wait(F done)
  {
    std::unique_lock<std::mutex> l(lock);
    assert(event.wait_for(l, std::chrono::seconds(5), done));
  }
  int32_t call(uint32_t type, const std::function<void(Writer &)> &body = nullptr)
  {
    assert(send(message(type, body)) == 0);
    const uint64_t id = request;
    wait([&] { return replies.count(id); });
    return replies[id].first;
  }
  void waitRequests(size_t n) { wait([&] { return requests.size() == n; }); }
  // The oldest request, as VideoToolbox's receive thread takes it: a Demt completes its frame, then goes the answer.
  void answer(uint32_t expectedType = 0, int64_t expectedFrame = 0)
  {
    std::vector<uint8_t> m;
    Header h;
    {
      std::lock_guard<std::mutex> l(lock);
      m = requests.front();
      requests.erase(requests.begin());
      assert(header(m.data(), uint32_t(m.size()), h));
      int64_t frame = 0;
      assert(paramS64(m.data(), uint32_t(m.size()), cc(",frm"), frame));
      if (expectedType) assert(h.type == expectedType && frame == expectedFrame);
      if (h.type == cc("Demt")) {
        int32_t error = 0, info = 0;
        assert(inFlight.erase(frame) == 1);
        paramS32(m.data(), uint32_t(m.size()), cc(",err"), error);
        paramS32(m.data(), uint32_t(m.size()), cc(",inf"), info);
        completed[frame] = {error, info};
      }
    }
    uint8_t reply[128];
    Writer w(reply, sizeof reply);
    w.header(h.type, FlagGuestReply, uuid, h.request);
    w.s32(cc(",err"), h.type == cc("Dbuf") ? -12904 : 0);
    assert(send({reply, reply + w.size()}) == 0);
  }
  void start()
  {
    using sm8750video::session::kAccessUnit;
    const uint8_t *sps = kAccessUnit + 4, *pps = kAccessUnit + 30;
    constexpr uint32_t kSps = 22, kPps = 5, kAvcc = 11 + kSps + kPps;
    std::vector<uint8_t> fds(86);
    put32(fds.data() + 4, cc("avc1"));
    put32(fds.data() + 32, (320u << 16) | 240u);
    uint8_t atom[8];
    put32(atom, 8 + kAvcc);
    put32(atom + 4, cc("avcC"));
    fds.insert(fds.end(), atom, atom + 8);
    fds.insert(fds.end(), {1, sps[1], sps[2], sps[3], 0xff, 0xe1, 0, uint8_t(kSps)});
    fds.insert(fds.end(), sps, sps + kSps);
    fds.insert(fds.end(), {1, 0, uint8_t(kPps)});
    fds.insert(fds.end(), pps, pps + kPps);
    put32(fds.data(), uint32_t(fds.size()));
    assert(call(cc("+dec"), [](Writer &w) { w.s32(cc(",cod"), int32_t(cc("avc1"))); }) == 0);
    assert(call(cc("dsta"), [&](Writer &w) { w.raw(cc(",fds"), cc("=fds"), fds.data(), uint32_t(fds.size())); }) == 0);
  }
  // Asynchronous frames (,dfl 1), or 3 for one that shows no picture.
  uint64_t decode(int64_t frame, uint32_t flags = 1)
  {
    const uint8_t *idr = sm8750video::session::kAccessUnit + 38;
    const uint32_t bytes = uint32_t(sizeof sm8750video::session::kAccessUnit) - 38;
    std::vector<uint8_t> sbuf(20);
    put32(sbuf.data(), 20 + bytes);
    put32(sbuf.data() + 4, cc("sbuf"));
    put32(sbuf.data() + 8, 12 + bytes);
    put32(sbuf.data() + 12, cc("sdat"));
    put32(sbuf.data() + 16, bytes);
    sbuf.insert(sbuf.end(), idr, idr + bytes);
    { std::lock_guard<std::mutex> l(lock); inFlight.insert(frame); }
    assert(send(message(cc("dfrm"), [&](Writer &w) {
      w.s64(cc(",frm"), frame);
      w.u32(cc(",dfl"), flags);
      w.raw(cc(",sbf"), cc("=sbf"), sbuf.data(), uint32_t(sbuf.size()));
    })) == 0);
    return request;
  }
  void sendInvalidate()
  {
    const auto m = message(cc("dinv"));
    invalidate = request;
    assert(send(m) == 0);
  }
  bool invalidated() { std::lock_guard<std::mutex> l(lock); return replies.count(invalidate); }
  // Answers what the host still asks until it answers dinv.
  int32_t invalidateAnswer()
  {
    for (;;) {
      wait([&] { return replies.count(invalidate) || !requests.empty(); });
      if (invalidated()) return replies[invalidate].first;
      answer();
    }
  }
};

constexpr std::pair<int32_t, int32_t> kDropped = {0, 3}, kFailed = {-12911, 3};

// Three frames in the firmware and a Dbuf the guest has not answered.
void framesInFirmware()
{
  Guest g;
  g.start();
  for (int64_t f = 1; f <= 3; ++f) g.decode(f);
  g.waitRequests(1);
  g.sendInvalidate();
  assert(g.invalidateAnswer() == 0);
  assert(g.completed.size() == 3);
  for (int64_t f = 1; f <= 3; ++f) assert(g.completed[f] == kDropped);
}

// A frame's own Demt is on its way: it is not repeated, and dinv is not answered before the guest has taken it.
void completionInFlight()
{
  Guest g;
  g.start();
  g.decode(1, 3);
  firmware.change([] { firmware.ready.push_back({1, ~0u}); });
  g.waitRequests(1);
  g.sendInvalidate();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  assert(!g.invalidated());
  assert(g.invalidateAnswer() == 0);
  assert(g.completed.size() == 1 && g.completed[1] == kDropped);
}

// A hidden AV1 frame returns the internal RAW queued after Dbuf was refused.
void emptyRawAfterRefusedDbuf()
{
  Guest g;
  g.start();
  g.decode(1);
  g.waitRequests(1);
  g.answer(cc("Dbuf"), 1);
  firmware.change([] { firmware.ready.push_back({1, 0}); });
  g.waitRequests(1);
  g.answer(cc("Demt"), 1);
  assert(g.completed[1] == kDropped);
  g.decode(2);
  g.waitRequests(1);
  g.answer(cc("Dbuf"), 2);
  g.sendInvalidate();
  assert(g.invalidateAnswer() == 0);
}

// The copy consumes its own Dbuf even when the next frame is already waiting for a RAW.
void visibleRawAfterRefusedDbuf()
{
  Guest g;
  g.start();
  g.decode(1);
  g.waitRequests(1);
  g.answer(cc("Dbuf"), 1);
  g.decode(2);
  firmware.change([] { firmware.ready.push_back({1, 0, true}); });
  g.waitRequests(1);
  g.answer(cc("Dbuf"), 1);
  g.waitRequests(1);
  g.answer(cc("Demt"), 1);
  assert(g.completed[1] == kFailed);
  g.waitRequests(1);
  g.answer(cc("Dbuf"), 2);
  g.sendInvalidate();
  assert(g.invalidateAnswer() == 0);
}

// The fifth dfrm's reply is held back until an earlier frame has completed: the caller's thread is still inside it. A decoder
// that fails first completes each frame with the error, and takes the answers to those Demts.
void heldAdmission(bool failed)
{
  Guest g;
  g.start();
  uint64_t held = 0;
  for (int64_t f = 1; f <= 5; ++f) held = g.decode(f);
  g.waitRequests(1);
  assert(!g.replies.count(held));
  if (failed) {
    firmware.change([] { firmware.error = -5; });
    g.waitRequests(6);
  }
  g.sendInvalidate();
  assert(g.invalidateAnswer() == 0);
  assert(g.replies.at(held) == std::make_pair(0, 1) && g.completed.size() == 5);
  for (int64_t f = 1; f <= 5; ++f) assert(g.completed[f] == (failed ? kFailed : kDropped));
}

void nothingInFlight()
{
  Guest g;
  g.start();
  g.sendInvalidate();
  assert(g.invalidateAnswer() == 0 && g.completed.empty());
  assert(g.send(g.message(cc("-dec"))) == 0);
}
} // namespace

namespace sm8750video { namespace vtsurface {
OSObject *rootLookupSurface(OSObject *, uint32_t, task_t) { return nullptr; }
IOMemoryDescriptor *surfaceMemory(const OSObject *) { return nullptr; }
uint64_t surfaceAllocOffset(const OSObject *) { return 0; }
uint64_t surfaceAllocSize(const OSObject *) { return 0; }
uint32_t surfacePixelFormat(const OSObject *) { return 0; }
uint32_t surfacePlaneCount(const OSObject *) { return 0; }
uint64_t surfacePlaneWidth(const OSObject *, uint32_t) { return 0; }
uint64_t surfacePlaneHeight(const OSObject *, uint32_t) { return 0; }
uint64_t surfacePlaneOffset(const OSObject *, uint32_t) { return 0; }
uint64_t surfacePlaneBytesPerRow(const OSObject *, uint32_t) { return 0; }
uint8_t surfacePlaneCompression(const OSObject *, uint32_t) { return 0; }
IOReturn deviceLockSurface(OSObject *, uint32_t) { return kIOReturnSuccess; }
IOReturn deviceUnlockSurface(OSObject *, uint32_t) { return kIOReturnSuccess; }
} }

extern "C" {
int arm_aperture_contains_pa(unsigned long long) { return 0; }
boolean_t pmap_valid_address(uint64_t) { return 0; }
vm_offset_t phystokv_range(uint64_t, vm_size_t *) { return 0; }
unsigned sm8750_video_vtenc_inventory(Plist *, int *, unsigned) { return 0; }
int sm8750_video_vtenc_message(void **, const sm8750video::vtenc::HostCallbacks *, const uint8_t *, uint32_t, const uint32_t *,
                              unsigned) { return -1; }
void sm8750_video_vtenc_destroy(void **) {}
bool sm8750_video_vtenc_owns(const void *, const uint8_t *) { return false; }

bool sm8750_video_native_ready(void) { return true; }
int sm8750_video_native_open(uint32_t *session)
{
  std::lock_guard<std::mutex> l(firmware.lock);
  assert(!firmware.session);
  firmware.error = 0;
  firmware.rawBusy = false;
  firmware.submitted.clear();
  firmware.ready.clear();
  *session = firmware.session = 1;
  return 0;
}
int sm8750_video_native_prepare(uint32_t, const sm8750video::codec::Config *) { return 0; }
int sm8750_video_native_submit(uint32_t, const uint8_t *, uint32_t, uint64_t token, bool)
{
  std::lock_guard<std::mutex> l(firmware.lock);
  firmware.submitted.push_back(token);
  return 0;
}
int sm8750_video_native_poll(uint32_t, sm8750video::native::Frame *frame)
{
  std::lock_guard<std::mutex> l(firmware.lock);
  if (firmware.error) return firmware.error;
  if (frame->hasFrame() || firmware.ready.empty() || firmware.submitted.empty()) return 1;
  const auto &output = firmware.ready.front();
  if (output.index != ~0u && !firmware.rawBusy) return 1;
  frame->memory = output.index == ~0u ? nullptr : &firmware.raw;
  frame->noOutput = !output.visible;
  frame->token = output.token;
  frame->index = output.index;
  firmware.ready.erase(firmware.ready.begin());
  return 0;
}
int sm8750_video_native_frame_release(uint32_t, sm8750video::native::Frame *frame) { *frame = {}; return 0; }
int sm8750_video_native_frame_release_ext(uint32_t, sm8750video::native::Frame *frame, uint32_t, int, bool requeue)
{
  if (frame->index != ~0u) firmware.rawBusy = requeue;
  *frame = {};
  return 0;
}
bool sm8750_video_native_layout(uint32_t, sm8750video::native::Layout *out) { *out = {}; return true; }
bool sm8750_video_native_zerocopy_init(uint32_t) { return true; }
int sm8750_video_native_zerocopy_bind(uint32_t, IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t *, int *) { return 1; }
void sm8750_video_native_zerocopy_release_inflight(uint32_t, int) {}
int sm8750_video_native_raw_free_index(uint32_t) { return firmware.rawBusy ? -1 : 0; }
int sm8750_video_native_raw_requeue(uint32_t, uint32_t, uint32_t, int) { firmware.rawBusy = true; return 0; }
void sm8750_video_native_cancel(uint32_t) {}
int sm8750_video_native_close(uint32_t)
{
  std::lock_guard<std::mutex> l(firmware.lock);
  firmware.session = 0;
  return 0;
}
uint32_t sm8750_video_native_event_seq(void)
{
  std::lock_guard<std::mutex> l(firmware.lock);
  return firmware.sequence;
}
void sm8750_video_native_wake(void) { firmware.change([] {}); }
int sm8750_video_native_wait(uint32_t seen, uint64_t deadlineUs)
{
  std::unique_lock<std::mutex> l(firmware.lock);
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(deadlineUs == UINT64_MAX ? 60 : 1);
  return firmware.event.wait_until(l, until, [&] { return firmware.sequence != seen; }) ? 1 : 2;
}
uint64_t sm8750_video_native_deadline_us(uint32_t) { return UINT64_MAX; }
uint64_t sm8750_video_native_irq_count(void) { return 0; }
}

int main()
{
  framesInFirmware();
  completionInFlight();
  emptyRawAfterRefusedDbuf();
  visibleRawAfterRefusedDbuf();
  heldAdmission(false);
  heldAdmission(true);
  nothingInFlight();
  std::puts("VT decoder host session PASS: every frame completes before dinv is answered");
}
