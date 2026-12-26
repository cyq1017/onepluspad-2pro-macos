// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests for RootCommands.h coherent DMA path (sm8750.dtsi ufs_mem_hc dma-coherent):
//   1. hostPrepareTransfer orders UTRD/UCD/PRDT writes with ufsDmaWmb() before doorbell (no per-I/O cache maintenance)
//   2. hostPrepareTransfer validates PRD arguments (null PRD, zero dataBytes, > kMaxPrds)
//   3. hostPrepareRequeue resets OCS/response and issues ufsDmaWmb()
//   4. HardwareTransferPort::completedOcs() and hostCompleteTransfer() issue ufsDmaRmb() before reading OCS / response UPIU
//   5. hostStoreSubmitPagesBatchAsync + hostStoreAsyncComplete complete multi-command batches with barriers only
//   6. SMMU CBAR upgrade from bypass 0x10000 to coherent stage-1 0x1f300 (MemAttr=WB, BPSHCFG=NSH)
#define NATIVE_UFS_DATA_WRITES 1
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "RootDiagnostics.h"
#include "RootUnmap.h"
#include "SmmuTakeover.h"
#include "TransferPoll.h"
#include "UfsAsyncQueue.h"

namespace {

#include "RootTransportLayout.h"

using IOReturn = int;
using IOLock = int;
constexpr IOReturn kIOReturnSuccess = 0;
constexpr IOReturn kIOReturnBadArgument = 1;
constexpr IOReturn kIOReturnNotReady = 2;
constexpr IOReturn kIOReturnNotWritable = 3;
constexpr IOReturn kIOReturnIOError = 4;
constexpr IOReturn kIOReturnTimeout = 5;
constexpr IOReturn kIOReturnBusy = 6;
constexpr IOReturn kIOReturnError = 7;
constexpr IOReturn kIOReturnUnsupported = 8;
constexpr unsigned kMicrosecondScale = 1;
constexpr int THREAD_UNINT = 0;

struct FakeHost {
  uintptr_t hc = 1;
  uint8_t *virt = nullptr;
  uint64_t phys = 0x880000000ULL;
  bool ready = true;
  bool down = false;
  IOLock *lock = nullptr;
} gHost;

UfsRootDiagnostics gRootDiagnostic;
uint32_t gHcIs = 0;
uint32_t gHcDb = 0;
bool gIrqMode = false;
bool gRecovering = false;
bool gRecoverOwner = false;
bool gAsyncDown = false;
uint64_t gNowTick = 1000;
uint64_t gDmaLimit = 1ULL << 36;
unsigned gStoreModeVal = 2;

enum class Event { Wmb, Rmb, Doorbell, AsyncSubmit };
std::vector<Event> gEvents;
struct SubmittedAsync {
  unsigned slot = 0;
  UfsAsyncCallback cb = nullptr;
  void *ctx = nullptr;
};
std::vector<SubmittedAsync> gSubmitted;

void ufsDmaWmb () { gEvents.push_back (Event::Wmb); }
void ufsDmaRmb () { gEvents.push_back (Event::Rmb); }

uint32_t read32 (uintptr_t, unsigned off)
{
  if (off == 0x20) return gHcIs;
  if (off == 0x58) return gHcDb;
  return 0;
}
void hostWrite (unsigned off, uint32_t v)
{
  if (off == 0x20) gHcIs &= ~v;
  if (off == 0x58) { gHcDb |= v; gEvents.push_back (Event::Doorbell); }
}
IOReturn recordTransport (IOReturn r, uint32_t ocs)
{
  gRootDiagnostic.result = static_cast<uint32_t> (r);
  gRootDiagnostic.ocs = ocs;
  return r;
}
uint64_t mach_absolute_time () { return gNowTick; }
uint64_t hostMicros (uint64_t ticks) { return ticks; }
void clock_interval_to_deadline (uint32_t val, unsigned, uint64_t *dl) { *dl = gNowTick + val; }
void IODelay (unsigned) { ++gNowTick; }
void IOSleep (unsigned) { ++gNowTick; }
void IOLockLock (IOLock *) {}
void IOLockUnlock (IOLock *) {}
void IOLockSleep (IOLock *, void *, int) {}
void IOLockWakeup (IOLock *, void *, bool) {}

struct UfsSlot;
bool hostInterruptMode () { return gIrqMode; }
bool hostAsyncDown () { return gAsyncDown; }
bool hostAsyncRecovering () { return gRecovering; }
bool hostRecoverOwner () { return gRecoverOwner; }
bool hostRecoverFault (const char *) { return false; }
void hostRequeueLater (unsigned) {}
void hostCpuQosBegin () {}
void hostCpuQosEnd () {}
void hostAccountStoreOp (bool, uint64_t) {}
uint32_t hostFatalStatusMask () { return ufsFatalStatusMask (false, false); }
uint64_t hostDmaAddress (const void *va)
{
  const auto addr = reinterpret_cast<uintptr_t> (va);
  return (addr & 4095) ? 0 : (0x890000000ULL + (addr & 0xffffffU));
}
bool hostAsyncSubmit (const UfsSlot &slot, uint64_t, UfsAsyncCallback cb, void *ctx);
bool hostAsyncSubmitDirect (const UfsSlot &, uint64_t) { return true; }
void hostAsyncWaitDirect (unsigned, int *status, uint32_t *ocs, bool *live)
{
  *status = kUfsAsyncOk; *ocs = 0; *live = false;
}

#include "RootCommands.h"

unsigned storeMode () { return gStoreModeVal; }

bool hostAsyncSubmit (const UfsSlot &slot, uint64_t, UfsAsyncCallback cb, void *ctx)
{
  gEvents.push_back (Event::AsyncSubmit);
  gSubmitted.push_back ({ slot.index, cb, ctx });
  return true;
}

alignas (4096) uint8_t gRegionA[kDmaBytesOneSlot];
alignas (4096) uint8_t gExtraUtrd[4096];
alignas (4096) uint8_t gExtraUcd[4 * kUcdStride];
alignas (4096) uint8_t gExtraData[4 * kDataMax];
UfsPrd gPrdStorage[kSlots][kMaxPrds];

void setupSlots ()
{
  gEvents.clear ();
  gSubmitted.clear ();
  gHcIs = 0;
  gHcDb = 0;
  gIrqMode = false;
  gRecovering = false;
  gRecoverOwner = false;
  gAsyncDown = false;
  gHost.virt = gRegionA;
  gHost.ready = true;
  gHost.down = false;
  gSlotPrds = gPrdStorage;
  gAllowedData = { 100, 10000 };
  gStoreRegionFirst = 100;
  gStoreRegionBlocks = 4096;
  memset (gExtraUtrd, 0, sizeof (gExtraUtrd));
  memset (gExtraUcd, 0, sizeof (gExtraUcd));
  memset (gExtraData, 0, sizeof (gExtraData));
  for (unsigned s = 0; s < 4; ++s) {
    hostSlotGeometry (s, gExtraUtrd + 32 * s, s, gExtraUcd + s * kUcdStride, 0x881000000ULL + s * kUcdStride,
                      gExtraData + s * kDataMax, 0x882000000ULL + s * kDataMax);
  }
  hostSlotsInit (4, nullptr);
}

void testPrepareIssueAndCompleteBarriers ()
{
  setupSlots ();
  const UfsSlot slot = ufsSlot (0);

  // Validation: non-zero prds requires non-null prd and non-zero dataBytes.
  uint64_t deadline = 0;
  uint32_t ocs = 15;
  assert (hostPrepareTransfer (slot, 2, 4096, 1000, &deadline, &ocs, nullptr, 1) == kIOReturnBadArgument);
  UfsPrd onePrd { 0x890000000ULL, 4096 };
  assert (hostPrepareTransfer (slot, 0, 0, 1000, &deadline, &ocs, &onePrd, 1) == kIOReturnBadArgument);
  assert (hostPrepareTransfer (slot, 2, 4096, 1000, &deadline, &ocs, &onePrd, kMaxPrds + 1) == kIOReturnBadArgument);
  assert (gEvents.empty ());

  // Polled NOP/READ issue: ufsDmaWmb() MUST precede ringing doorbell.
  slot.ucd[0] = 0x01;
  slot.ucd[1] = 0x40;
  slot.ucd[2] = 0;
  slot.ucd[3] = 0;
  assert (hostIssue (slot, 2, 4096, 1000, &deadline, &ocs, &onePrd, 1) == kIOReturnSuccess);
  assert (gEvents.size () == 2 && gEvents[0] == Event::Wmb && gEvents[1] == Event::Doorbell);
  assert (gHcDb == slot.bit);

  // Simulated hardware completion: clear doorbell, write OCS=0 and RESPONSE UPIU header.
  gHcDb = 0;
  reinterpret_cast<uint32_t *> (slot.utrd)[2] = 0;
  slot.ucd[kRspOffset + 0] = 0x21;
  slot.ucd[kRspOffset + 2] = 0;
  slot.ucd[kRspOffset + 3] = 0;
  slot.ucd[kRspOffset + 6] = 0;
  slot.ucd[kRspOffset + 7] = 0;

  gEvents.clear ();
  assert (hostAwait (slot, deadline, &ocs) == kIOReturnSuccess);
  assert (ocs == 0);
  // completedOcs() issues ufsDmaRmb(), then hostCompleteTransfer() issues ufsDmaRmb() before reading response UPIU.
  assert (gEvents.size () == 2 && gEvents[0] == Event::Rmb && gEvents[1] == Event::Rmb);
  assert (gRootDiagnostic.response == 0x21000000U);

  // hostPrepareRequeue resets OCS to 0x0f, clears response UPIU, and issues ufsDmaWmb().
  gEvents.clear ();
  hostPrepareRequeue (0);
  assert ((reinterpret_cast<uint32_t *> (slot.utrd)[2] & 0xffU) == 0x0fU);
  assert (slot.ucd[kRspOffset] == 0);
  assert (gEvents.size () == 1 && gEvents[0] == Event::Wmb);
}

void testPhysPagesBatchCoherentPath ()
{
  setupSlots ();
  gIrqMode = true;

  struct LinearSegments {
    uint64_t base;
    uint64_t operator() (uint64_t at, uint64_t *len) const
    {
      *len = 4096;
      return base + at;
    }
  } segs { 0x8a0000000ULL };

  struct BatchState {
    unsigned done = 0;
    unsigned ok = 0;
  } st;
  auto cb = [] (void *ctx, int ok, bool live) {
    auto *s = static_cast<BatchState *> (ctx);
    assert (!live);
    ++s->done;
    if (ok) ++s->ok;
  };

  // Submit a 2-command batch (300 x 4 KiB blocks = 1 MiB + 176 KiB) with coherent DMA barriers only.
  const int submitted = hostStoreSubmitPagesBatchAsync (false, false, 100, 300, segs, 0, cb, &st);
  assert (submitted == 2 && gSubmitted.size () == 2);
  // Each sub-command issued Wmb before AsyncSubmit.
  assert (gEvents.size () == 4 && gEvents[0] == Event::Wmb && gEvents[1] == Event::AsyncSubmit &&
          gEvents[2] == Event::Wmb && gEvents[3] == Event::AsyncSubmit);

  gEvents.clear ();
  for (const auto &item : gSubmitted) {
    const UfsSlot slot = ufsSlot (item.slot);
    memset (slot.ucd + kRspOffset, 0, 64);
    slot.ucd[kRspOffset + 0] = 0x21;
    slot.ucd[kRspOffset + 2] = 0;
    slot.ucd[kRspOffset + 3] = static_cast<uint8_t> (slot.entry);
    item.cb (item.ctx, kUfsAsyncOk, 0, false);
  }
  assert (st.done == 2 && st.ok == 2);
  assert (gEvents.size () == 2 && gEvents[0] == Event::Rmb && gEvents[1] == Event::Rmb);
  assert (gSlotPool.isIdle ());

  // Exercise single-command async submit + region-A geometry + recovery slot helpers too.
  alignas (4096) uint8_t buf[4096] = {};
  gEvents.clear ();
  gSubmitted.clear ();
  assert (hostStoreSubmitAsync (true, true, 100, 1, buf, cb, &st) == kIOReturnSuccess);
  assert (gSubmitted.size () == 1 && gEvents.size () == 2 && gEvents[0] == Event::Wmb && gEvents[1] == Event::AsyncSubmit);
  {
    const UfsSlot slot = ufsSlot (gSubmitted[0].slot);
    memset (slot.ucd + kRspOffset, 0, 64);
    slot.ucd[kRspOffset + 0] = 0x21;
    slot.ucd[kRspOffset + 3] = static_cast<uint8_t> (slot.entry);
    gSubmitted[0].cb (gSubmitted[0].ctx, kUfsAsyncOk, 0, false);
  }
  assert (st.done == 3 && st.ok == 3 && gSlotPool.isIdle ());
  assert (hostRecoverySlot ().index == 3);

  hostSlotGeometryRegionA (1);
  assert (ufsSlot (0).utrd == gHost.virt);

  // Reference the remaining static entry points in RootCommands.h so -Wunused-function stays clean under -Werror.
  (void) &hostNop;
  (void) &hostScsi;
  (void) &hostQueryRead;
  (void) &hostSyncCache;
  (void) &hostStoreAsyncRetry;
  (void) &hostUnmap4k;
  (void) &hostScsiReadShort;
  (void) &hostRead4k;
  (void) &hostWrite4k;
}

void testCoherentCbarUpgrade ()
{
  static_assert (kSmmuCbarS1Coherent == 0x1f300U, "Linux arm-smmu coherent stage-1 CBAR");

  std::map<unsigned, uint32_t> reg;
  reg[0x20] = 0x4c017e7fU;
  reg[0x24] = 0x60000053U;
  reg[0x28] = 0x5111U;
  // Simulate UEFI handoff reuse on top bank 82 with CBAR=0x10000, CBA2R=1, SCTLR=0.
  reg[0x800U + 4U * 2U] = 0x80000000U | kUfsStream;
  reg[0xc00U + 4U * 2U] = 82U;
  reg[0x1000U + 4U * 82U] = 0x10000U;
  reg[0x1800U + 4U * 82U] = 1U;
  auto rd = [&] (unsigned off) -> uint32_t { return reg[off]; };
  auto wr = [&] (unsigned off, uint32_t v) { reg[off] = v; };

  UfsSmmuPlan plan = planUfsSmmu (kUfsStream, 0x880000000ULL, 0x100000ULL, rd);
  assert (!plan.error && plan.reuse && plan.bank == 82U);
  assert (!prepareUfsContext (plan, rd, wr));
  assert (reg[0x1000U + 4U * 82U] == 0x10000U);

  // Upgrade CBAR to 0x1f300 while SCTLR.M=0 so stage-1 WB-RWA ISH PTEs are not overridden to Device-nGnRnE.
  assert (!prepareUfsCoherentCbar (plan, rd, wr));
  assert (reg[0x1000U + 4U * 82U] == 0x1f300U);

  // Refuses CBAR update if SCTLR.M is already set.
  reg[(plan.pages + plan.bank) * 4096U] = 0x67U;
  assert (prepareUfsCoherentCbar (plan, rd, wr) != nullptr);
  reg[(plan.pages + plan.bank) * 4096U] = 0U;

  // Detects CBAR readback mismatch.
  auto dropWrite = [] (unsigned, uint32_t) {};
  reg[0x1000U + 4U * 82U] = 0x10000U;
  const char *err = prepareUfsCoherentCbar (plan, rd, dropWrite);
  assert (err && std::strcmp (err, "SMMU coherent CBAR readback") == 0);

  (void) &attachUfsStream<decltype (rd), decltype (wr)>;
}

void testPollFallbackPropagatesLiveDma ()
{
  alignas (4096) static uint8_t alignedBuf[4096];
  std::memset (alignedBuf, 0, sizeof (alignedBuf));
  std::vector<uint8_t> mem (64 * 1024, 0);
  gHost.virt = mem.data ();
  gHost.ready = true;
  gHost.down = false;
  gIrqMode = false;
  gRecoverOwner = false;
  gHcIs = 0;
  gHcDb = 0;
  gNowTick = 1000;
  gEvents.clear ();

  struct Outcome {
    bool called = false;
    int ok = -1;
    bool live = false;
  } outcome;
  auto cb = [] (void *ctx, int ok, bool live) {
    auto *o = static_cast<Outcome *> (ctx);
    o->called = true;
    o->ok = ok;
    o->live = live;
  };
  const IOReturn rc = hostStoreSubmitAsync (false, false, 1, 1, alignedBuf, cb, &outcome);
  assert (rc == kIOReturnSuccess);
  assert (outcome.called && outcome.ok == 0 && outcome.live);
  gHost.ready = true;
  gHost.down = false;
  gHcDb = 0;
}

}  // namespace

int main ()
{
  testPrepareIssueAndCompleteBarriers ();
  testPhysPagesBatchCoherentPath ();
  testCoherentCbarUpgrade ();
  testPollFallbackPropagatesLiveDma ();
  std::printf ("ufs-coherent-dma: all tests passed\n");
  return 0;
}
