// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Wifi level 8, the data path: the rings the host programs itself and the frames that go through them — a portable piece
// the owner steps from the ladder's thread (host tests: tests/dp_host.cpp, against a model of the chip's rings). New code for
// this repository; the registers, ring identifiers, descriptor layouts and bit positions are WifiHw.h's (§13.6), facts of the
// Ubuntu tree of docs/drivers/wifi.md §3 for WCN7860 (QCC2072's HAL), read for those facts only — no code, comment or table of
// it is here.
//
// The rings (all in the 32-bit window; each the copy engine's register layout, programmed through the chip window):
//   transmit      TCL data ring 1 (host -> TCL), its completions on WBM2SW0: a frame of en0 (802.3) goes out as one
//                 descriptor naming a transmit buffer of ours; its completion gives the buffer back
//   receive       REO2SW1: every received MSDU of our peer, reordered (the hash steering of the reorder unit all to this ring);
//                 REO2SW0: the reorder unit's exceptions (counted and passed over); WBM2SW3, the receive error ring: receive
//                 buffers the hardware released (given back); the WBM idle link ring and its link descriptors (the lists the
//                 receive DMA and the reorder unit build); SW2WBM0 returns owned link descriptors from REO2SW0 to the idle list.
//                 While AWDL receives (dpPollEx), the receive DMA's non-monitor destination ring is ours too.
//                 WBM2SW1 is left alone: this chip's own host never programs it (the
//                 buffers' manager "software ring 1" names them as the host's, the releases come on ring 3), and a ring the
//                 firmware may own is not ours to reprogram.
//   refill        the data interface's refill ring (WifiHtt.h): every receive buffer that comes back is posted again, so the
//                 radio never runs dry (before level 8 the 511 buffers were handed out once)
// Received frames are 802.3 (the device's receive decapsulation is Ethernet since level 7's parameters): the frame starts at
// the receive descriptor's end plus its L3 padding. An EAPOL frame (type 0x888e) goes to the owner's 802.1X path, every other
// frame to en0. Nothing here allocates, maps or sleeps.
#pragma once
#include <stdint.h>
#include "Sm8750WifiNet.h"
#include "WifiCe.h"
#include "WifiHtt.h"
#include "WifiHw.h"
#include "WifiMhi.h"

namespace sm8750wifi {

// WCN7860 data-path ring sizes from Linux ath12k (erhai-v1.0.2, ATH12K_QMI_MEMORY_MODE_DEFAULT per wifi7/pci.c:168):
// DP_TCL_DATA_RING_SIZE=512 (dp.h:205, dp.c:464), DP_REO_DST_RING_SIZE=2048 (dp.h:209, dp_rx.c:314),
// DP_REO_EXCEPTION_RING_SIZE=128 (dp.h:211, dp.c:498), WBM2SW3 rx_release_ring_size=16384 (core.c:56, dp.c:489-491),
// WBM idle link=32768 (dp.c:709-734, dp.h:188-194, hal.h:45-48: 2730+227+4681+10922=18560 rounded up to power of 2;
// direct ring since 32768*8=256 KiB < 2 MiB threshold at dp.c:788-793). TX copies frames into DMA-window buffers rather than
// Linux's 32768-entry pool (core.c:51,54, dp.c:473), sized to firmware MSDU descriptors kWmiCfgNumMsduDesc=0x400 (wifi7/wmi.c:92).
constexpr uint32_t kDpTclEntries = 512, kDpTxCompEntries = kWmiCfgNumMsduDesc, kDpReoEntries = 2048, kDpReoExcEntries = 128,
                   kDpRelEntries = 16384, kDpIdleEntries = 32768;
static_assert(SM8750_WIFI_NET_QUEUE_SLOTS == kDpTclEntries, "software TX queue tracks TCL ring depth");
constexpr uint32_t kDpTxBuffers = kDpTxCompEntries - 1, kDpTxBufferBytes = 2048;
// Linux ath12k/dp.h:204 DP_WBM_RELEASE_RING_SIZE = 64.
constexpr uint32_t kDpLinkReturnEntries = 64;
// Linux ath12k/pci.c netif_napi_add (NAPI_POLL_WEIGHT=64) and wifi7/dp_rx.c:785.
constexpr uint32_t kDpRxBudget = 64;
constexpr uint32_t kDpReoErrQueueAddrZero = 0;   // the reorder unit's error 0: no queue descriptor for the frame's TID
constexpr uint32_t kDpLinkDescBytes = 128;
// An MSDU link descriptor (the exception ring's entries name these): a 4-byte header, the next descriptor's address info at 4
// (8), a word, the PN (16), then six MSDU details of 16 bytes each (the buffer's address info, cookie in 31:12 of its second
// word; the MSDU info at 8). 32 + 6 * 16 = 128 (layout facts as ath12k's hal_rx_msdu_link; no code taken).
constexpr uint32_t kDpLinkNextAt = 4, kDpLinkMsduAt = 32, kDpLinkMsduBytes = 16, kDpLinkMsduInfoAt = 8, kDpMsdusPerLink = 6;
static_assert(kDpLinkMsduAt + kDpMsdusPerLink * kDpLinkMsduBytes == kDpLinkDescBytes, "MSDU link descriptor layout");
// The longest link chain one SW2WBM0 batch returns.
constexpr uint32_t kDpMaxLinkChain = kDpLinkReturnEntries - 1u;
constexpr uint32_t kDpFrameMax = 1600;   // an 802.3 frame of en0 (1514 and a VLAN tag, rounded)
// An AWDL MSDU over several receive buffers (an A-MSDU up to 7935 bytes, ath12k's 5-buffer limit).
constexpr uint32_t kDpReasmBytes = 8192, kDpReasmMaxBufs = 5;

// sm8750-wifi-l8=N, level 8's switches (each the A/B of a default): bit 0 the receive buffers return to software ring 1 (the
// refill ring's manager; off: the firmware's own, as levels 6 and 7 have it), bit 1 the receive ring selection sent for both
// radio buffer rings, bit 2 the data path's rings programmed at all (off: level 8 does nothing), bit 3 EAPOL frames
// also to en0 (by default only to the 802.1X port), bit 4 the transmit side (off: nothing is sent, the receive side runs).
// Bit 5: the rings programmed at level 6's start, before the copy engine (off: at level 7's start). Boot 10c's reset at that
// placement was the ladder's stack overflowing (10d's mailbox), not the rings.
constexpr uint32_t kL8RbmSw1 = 1u << 0, kL8RxSelection = 1u << 1, kL8Rings = 1u << 2, kL8EapolToEn0 = 1u << 3, kL8Tx = 1u << 4,
                   kL8AtLevel6 = 1u << 5;
// Since boots 10f-a/b (2026-11-14): software ring 1 for the buffers, confirmed on the tablet (with the firmware's manager the
// firmware asserts as the first data frames come; 10f-b), and the rings at level 6's start so that a buffer released during
// the scan finds its ring: 0x37.
constexpr uint32_t kL8Default = kL8RbmSw1 | kL8RxSelection | kL8Rings | kL8Tx | kL8AtLevel6;

struct DpTxBuf {
  uint8_t *va = nullptr;
  uint64_t bus = 0;
  uint32_t length = 0;
  uint16_t nextFree = 0;
  bool busy = false;
};

// An A-MSDU's rx_mpdu_start, from its first MSDU: the receive DMA does not write it into the later MSDUs' buffers (Linux
// reads it per MSDU, but drops no unicast frame on it; en0's check while AWDL receives does).
struct DpMpduMeta {
  uint16_t peerId = 0xffffu;
  uint16_t fctrl = 0;
  uint8_t tid = 0;
  bool toDs = false;
  bool fromDs = false;
  bool encrypted = false;
  bool addrValid = false;
  uint8_t addr1[6] = {};
  uint8_t addr2[6] = {};
  uint8_t addr3[6] = {};
};

// An AWDL header can span polls on REO2SW1, but never authorizes an en0 subframe.
struct DpAwdlAmsdu {
  DpMpduMeta mpdu;
  bool active = false;
};

// What the descriptor says about a received MSDU, for AWDL's classifier and en0's isolation check while AWDL receives.
struct DpRxMeta {
  uint16_t peerId = 0xffffu;
  uint16_t fctrl = 0;
  uint32_t peerMeta = 0;
  uint32_t decap = 0;
  uint32_t csumValid = 0;
  uint8_t tid = 0;
  bool first = false;
  bool last = false;
  bool toDs = false;
  bool fromDs = false;
  bool encrypted = false;
  bool mcbc = false;
  bool addrValid = false;
  bool fromErrDst = false;
  uint8_t addr1[6] = {};
  uint8_t addr2[6] = {};
  uint8_t addr3[6] = {};
  uint64_t ppduTs = 0;
};

// One released receive buffer as the release ring and the buffer itself describe it (boot 10f-c: 1891 releases after the
// keys, no frame delivered): the release's source and its push reason and error code, the descriptor's error bits, and two
// protocol facts of the frame (group addressed or not, its Ethernet type). Nothing private: no address, no payload.
struct DpRelRecord {
  uint32_t source = 0, rxdmaPush = 0, rxdmaError = 0, reoPush = 0, reoError = 0, info13 = 0, length = 0, etherType = 0;
  bool groupAddressed = false, descRead = false;
};
constexpr unsigned kDpRelRecords = 16;

struct DpStats {
  // receive
  uint64_t rxBytes = 0;
  uint32_t rxEntries = 0, rxFrames = 0, rxEapol = 0, rxNotDone = 0, rxBadCookie = 0, rxErrors = 0, rxNullData = 0,
           rxMulti = 0, rxNotEthernet = 0, rxTooLong = 0, rxLinkDesc = 0, rxRecycled = 0, rxRecycleFull = 0;
  uint32_t excEntries = 0, relEntries = 0, relRecycled = 0, relOther = 0, relDelivered = 0;
  uint32_t excLinks = 0, excBufRecycled = 0, excBufOther = 0, excLinkForeign = 0;   // the exception ring's buffers taken back
  uint32_t excLinksReturned = 0, excLinkReturnFull = 0;                             // SW2WBM0 link descriptor returns
  uint32_t errDstEntries = 0, errDstLinks = 0, errDstBufRecycled = 0, errDstDelivered = 0, errDstForeign = 0;
  uint32_t errDstCoalesced = 0, errDstCoalesceDrop = 0;
  uint32_t lastErrDstPush = 0, lastErrDstCode = 0, lastErrDstDecap = 0, lastErrDstInfo13 = 0, lastErrDstLen = 0,
           lastErrDstFc = 0;
  uint32_t relBySource[8] = {}, relRxdmaError[32] = {}, relReoError[32] = {}, relGroup = 0, relUnicast = 0;
  DpRelRecord rel[kDpRelRecords];   // the first kDpRelRecords releases
  uint32_t relRecorded = 0;
  uint32_t groupRead = 0, groupMissed = 0, groupMissedKey = 0;   // the access point's group frames; the last missed one's key index
  uint32_t lastEapolLength = 0, lastDecap = 0, lastErrors = 0, lastPushReason = 0, lastErrorCode = 0;
  // transmit
  uint64_t txBytes = 0;
  uint32_t txFrames = 0, txNoBuffer = 0, txRingFull = 0, txTooLong = 0, txNotReady = 0, txCompletions = 0,
           txAcked = 0, txNotAcked = 0, txFwReleased = 0, txOtherRelease = 0, txBadCookie = 0, txEapol = 0;
  uint32_t lastTxReason = 0, lastTxSource = 0;
};

struct Dp {
  CeRing tcl, txComp, reo, reoExc, rel3, idle, linkReturn;
  uint8_t *linkVa = nullptr;
  uint64_t linkBus = 0;
  uint32_t linkDescs = 0;
  DpTxBuf tx[kDpTxBuffers];
  static_assert(kDpTxBuffers <= UINT16_MAX);
  uint32_t freeTx = 0;             // index of first free TX cookie, kDpTxBuffers ends the list
  HttRx *rx = nullptr;             // the refill ring the receive buffers go back into
  bool planned = false, programmed = false, txReady = false, rxInContinuation = false, rxAmsduActive = false;
  DpMpduMeta rxAmsduMpdu;
  DpAwdlAmsdu rxAwdlAmsdu;
  uint8_t bssid[6] = {};           // the station's access point, for the group frames' counts
  uint32_t vdevId = 0, pdevId = 0, bank = 0, tclMetadata = 0, searchIndex = 0, cacheSet = 0, tid = 0;
  uint32_t writes = 0;
  uint32_t reoCookieCfg = 0, wbmCookieConvert = 0;   // read back at programming, for the log (WifiHw.h)
  uint32_t probeGen = 0, probeIdleMisc = 0;          // block 0's two reads
  uint32_t blocksDone = 0;                           // how many of dpProgramBlocks' blocks ran
  uint8_t errDstReasm[kDpReasmBytes] = {};           // an AWDL MSDU over several buffers of the non-monitor destination ring
  DpStats st;
};

namespace dpdetail {

inline void put32(uint8_t *at, uint32_t v)
{
  for (unsigned i = 0; i < 4; ++i) at[i] = uint8_t(v >> (8 * i));
}
inline uint32_t get32(const uint8_t *at)
{
  uint32_t v = 0;
  for (unsigned i = 0; i < 4; ++i) v |= uint32_t(at[i]) << (8 * i);
  return v;
}
inline uint32_t get16(const uint8_t *at) { return uint32_t(at[0] | at[1] << 8); }

inline void write(Dp &dp, const ChipIo &io, uint32_t address, uint32_t value)
{
  ++dp.writes;
  io.write(io.ctx, address, value);
}

inline bool plan(CeRing &r, Arena &arena, uint32_t entries, uint32_t words, uint32_t r0, uint32_t r2, uint32_t ringId,
                 uint8_t *pointers, uint64_t pointersBus, uint32_t &index)
{
  uint64_t bus = 0;
  uint8_t *va = arenaAlloc(arena, entries * words * 4, &bus);
  if (!va) return false;
  r.va = va;
  r.bus = bus;
  r.entries = entries;
  r.words = words;
  r.r0 = r0;
  r.r2 = r2;
  r.ringId = ringId;
  r.ours = r.taken = 0;
  r.theirs = reinterpret_cast<volatile uint32_t *>(pointers + 4 * index);
  r.theirsBus = pointersBus + 4 * index;
  ++index;
  return true;
}

inline uint32_t slotOf(const CeRing &r, uint32_t pointer)
{
  const uint32_t size = r.entries * r.words;
  return size ? (pointer % size) / r.words : 0;
}

inline uint32_t load(const volatile uint32_t *at)
{
  if (!at) return 0;
  const uint32_t v = *at;
  dmaRmb();
  return v;
}

// Linux ath12k/hal.c ath12k_hal_srng_access_end: mb() completes DMA reads before releasing destination slots via MMIO.
inline void publishTail(Dp &dp, const ChipIo &io, CeRing &r)
{
  mb();
  write(dp, io, r.r2 + 4, r.ours * r.words);
}

inline uint32_t pending(const CeRing &r)
{
  const uint32_t head = slotOf(r, load(r.theirs));
  return head >= r.ours ? head - r.ours : r.entries - r.ours + head;
}

// The cookie of a buffer address info (bits 31:12 of its second word), its manager (11:8), and its address.
inline uint32_t cookieOf(const uint8_t *e) { return get32(e + 4) >> 12; }
inline uint32_t rbmOf(const uint8_t *e) { return (get32(e + 4) >> 8) & 0xfu; }
inline uint64_t addrOf(const uint8_t *e) { return uint64_t(get32(e)) | uint64_t(get32(e + 4) & 0xffu) << 32; }

inline bool isOwnedLinkDesc(const Dp &dp, const uint8_t *e)
{
  if (!(get32(e + 28) & kDpReoBufTypeLinkDesc) || !dp.linkVa) return false;
  const uint32_t index = cookieOf(e);
  return index < dp.linkDescs && rbmOf(e) == kDpRbmIdleDescDev0 &&
         addrOf(e) == dp.linkBus + uint64_t(index) * kDpLinkDescBytes;
}

inline bool isOwnedLinkAddr(const Dp &dp, const uint8_t *bufAddr)
{
  if (!dp.linkVa || !bufAddr) return false;
  const uint32_t index = cookieOf(bufAddr);
  return index < dp.linkDescs && rbmOf(bufAddr) == kDpRbmIdleDescDev0 &&
         addrOf(bufAddr) == dp.linkBus + uint64_t(index) * kDpLinkDescBytes;
}

// How many owned link descriptors a chain holds (at most kDpMaxLinkChain; a cycle ends the count).
inline uint32_t countOwnedLinkChain(const Dp &dp, const uint8_t *firstBufAddr)
{
  auto nextOf = [&](const uint8_t *p) -> const uint8_t * {
    if (!p || !isOwnedLinkAddr(dp, p)) return nullptr;
    return dp.linkVa + uint64_t(cookieOf(p)) * kDpLinkDescBytes + kDpLinkNextAt;
  };
  const uint8_t *slow = firstBufAddr;
  const uint8_t *fast = nextOf(firstBufAddr);
  uint32_t count = 0;
  while (count < kDpMaxLinkChain && slow && isOwnedLinkAddr(dp, slow)) {
    ++count;
    slow = nextOf(slow);
    if (fast) fast = nextOf(fast);
    if (fast) fast = nextOf(fast);
    if (slow && fast && isOwnedLinkAddr(dp, slow) && isOwnedLinkAddr(dp, fast) && cookieOf(slow) == cookieOf(fast))
      break;
  }
  return count;
}

inline uint32_t linkReturnFree(const Dp &dp)
{
  const CeRing &release = dp.linkReturn;
  if (!release.entries) return 0;
  const uint32_t tail = slotOf(release, load(release.theirs));
  const uint32_t used = (release.ours + release.entries - tail) % release.entries;
  return release.entries - 1u - used;
}

inline void pushLinkReturn(CeRing &release, uint32_t lo, uint32_t hi)
{
  uint8_t *cmd = release.va + release.ours * release.words * 4;
  put32(cmd + 0, lo);
  put32(cmd + 4, hi);
  put32(cmd + 8, kDpRelSrcSw | (kDpRelBmActPutInIdle << kDpRelBmActShift) | (kDpRelDescTypeMsduLink << kDpRelDescTypeShift));
  for (uint32_t w = 3; w < release.words; ++w) put32(cmd + w * 4, 0);
  release.ours = (release.ours + 1) % release.entries;
}

inline bool reoExcPending(const Dp &dp)
{
  if (!pending(dp.reoExc)) return false;
  const uint8_t *e = dp.reoExc.va + dp.reoExc.ours * dp.reoExc.words * 4;
  const uint32_t need = isOwnedLinkDesc(dp, e) ? countOwnedLinkChain(dp, e) : 0u;
  return need == 0 || linkReturnFree(dp) >= need;
}

inline bool errDstPending(const Dp &dp)
{
  if (!dp.rx || !dp.rx->errDstOwnedByDp) return false;
  const HttRing &errors = dp.rx->ring[kHttErrDst];
  if (!errors.announced) return false;
  if (httdetail::slotOf(errors, httdetail::load(errors.head)) == errors.ours) return false;
  const uint8_t *e = errors.va + errors.ours * errors.entryWords * 4;
  const uint32_t need = countOwnedLinkChain(dp, e);
  return need == 0 || linkReturnFree(dp) >= need;
}

}  // namespace dpdetail

// Every ring, the link descriptors and the transmit buffers out of the window. False when it has no room.
inline bool dpPlan(Dp &dp, Arena &arena, HttRx *rx)
{
  using namespace dpdetail;
  renew(dp);
  dp.rx = rx;
  uint64_t pointersBus = 0;
  uint8_t *pointers = arenaAlloc(arena, 4 * 8, &pointersBus);
  if (!pointers) return false;
  uint32_t index = 0;
  if (!plan(dp.tcl, arena, kDpTclEntries, kDpTclEntryWords, kDpTcl1R0, kDpTcl1R2, 0, pointers, pointersBus, index) ||
      !plan(dp.txComp, arena, kDpTxCompEntries, kDpWbmEntryWords, kDpWbm2Sw0R0, kDpWbm2Sw0R2, kDpRingIdWbm2Sw0, pointers,
            pointersBus, index) ||
      !plan(dp.reo, arena, kDpReoEntries, kDpReoEntryWords, kDpReo2Sw1R0, kDpReo2Sw1R2, kDpRingIdReo2Sw1, pointers, pointersBus,
            index) ||
      !plan(dp.reoExc, arena, kDpReoExcEntries, kDpReoEntryWords, kDpReo2Sw0R0, kDpReo2Sw0R2, kDpRingIdReo2Sw0, pointers,
            pointersBus, index) ||
      !plan(dp.rel3, arena, kDpRelEntries, kDpWbmEntryWords, kDpWbm2Sw0R0 + 3 * kDpWbm2SwR0Stride,
            kDpWbm2Sw0R2 + 3 * kDpWbm2SwR2Stride, kDpRingIdWbm2Sw0 + 3, pointers, pointersBus, index) ||
      !plan(dp.idle, arena, kDpIdleEntries, kDpIdleEntryWords, kDpIdleLinkR0, kDpIdleLinkR2, 0, pointers, pointersBus, index) ||
      !plan(dp.linkReturn, arena, kDpLinkReturnEntries, kDpWbmEntryWords, kDpSw2Wbm0R0, kDpSw2Wbm0R2, 0, pointers,
            pointersBus, index))
    return false;
  dp.linkDescs = kDpIdleEntries - 1;
  dp.linkVa = arenaAlloc(arena, dp.linkDescs * kDpLinkDescBytes, &dp.linkBus);   // 128-byte aligned (the arena's rule)
  if (!dp.linkVa) return false;
  for (uint32_t i = 0; i < kDpTxBuffers; ++i) {
    DpTxBuf &b = dp.tx[i];
    b.nextFree = uint16_t(i + 1);
    b.va = arenaAlloc(arena, kDpTxBufferBytes, &b.bus);
    if (!b.va) return false;
  }
  dp.freeTx = 0;
  dp.planned = true;
  return true;
}

// The register blocks dpProgram writes, in order (boot 10c, 2026-11-14, reset the tablet right after the firmware's mode with
// these programmed at level 6's start and no line of it printed: each block is now named, with its addresses, before its first
// access, and the owner may stop after any of them). Block 0 only reads.
enum DpBlock : uint32_t {
  kDpBlockProbe = 0,    // reads: the reorder unit's general enable, the idle link ring's misc
  kDpBlockTcl = 1,      // TCL data ring 1
  kDpBlockTxComp = 2,   // WBM2SW0, its completions
  kDpBlockReo = 3,      // REO2SW1
  kDpBlockReoExc = 4,   // REO2SW0
  kDpBlockRel = 5,      // WBM2SW3
  kDpBlockIdle = 6,     // the WBM idle link ring and the SW2WBM0 link-descriptor return ring
  kDpBlockReoSetup = 7, // the reorder unit's set-up and the cookie conversion's enables (read)
  kDpBlocks = 8
};

inline const char *dpBlockName(uint32_t block)
{
  switch (block) {
  case kDpBlockProbe: return "two reads of the data path's units (REO1_GEN_ENABLE, the WBM idle link ring's misc)";
  case kDpBlockTcl: return "TCL data ring 1 (transmit)";
  case kDpBlockTxComp: return "WBM2SW0 (transmit completions)";
  case kDpBlockReo: return "REO2SW1 (received MSDUs)";
  case kDpBlockReoExc: return "REO2SW0 (the reorder unit's exceptions)";
  case kDpBlockRel: return "WBM2SW3 (the receive error release ring)";
  case kDpBlockIdle: return "the WBM idle link and SW2WBM0 return rings";
  case kDpBlockReoSetup: return "the reorder unit's set-up (general enable, misc, aging, the hash's destinations; the cookie enables read)";
  default: return "?";
  }
}

// A block's addresses: its R0 range and its R2 pair, or for the set-up blocks the lowest and highest register they touch.
struct DpBlockRange {
  uint32_t first = 0, last = 0, r2 = 0;
};
inline DpBlockRange dpBlockRange(const Dp &dp, uint32_t block)
{
  auto ring = [](const CeRing &r, bool hostProduces) {
    DpBlockRange g;
    g.first = r.r0;
    g.last = r.r0 + (hostProduces ? kSrcRingConsumerInt1 : kRingMsiData);
    g.r2 = r.r2;
    return g;
  };
  switch (block) {
  case kDpBlockProbe: return DpBlockRange{kDpReoGenEnable, kDpIdleLinkR0 + kRingMisc, 0};
  case kDpBlockTcl: return ring(dp.tcl, true);
  case kDpBlockTxComp: return ring(dp.txComp, false);
  case kDpBlockReo: return ring(dp.reo, false);
  case kDpBlockReoExc: return ring(dp.reoExc, false);
  case kDpBlockRel: return ring(dp.rel3, false);
  case kDpBlockIdle: return ring(dp.idle, true);
  case kDpBlockReoSetup: return DpBlockRange{kDpReoGenEnable, kDpReoMiscCtrl, 0};
  default: return DpBlockRange{};
  }
}

// The rings' registers, the idle link ring filled with every link descriptor, and the reorder unit's set-up, block by block.
// `trace(ctx, block)` runs before each block's first access (the owner logs it and lets the console take the line); blocks
// above `lastBlock` are left out, and then the data path is not "programmed" (nothing polls a half-made set of rings).
// The rings the chip produces into send their MSI to `msiAddress`; the others send none, as ath12k has them (dp.c
// ath12k_dp_srng_calculate_msi_group).
template <class Trace>
inline void dpProgramBlocks(Dp &dp, const ChipIo &io, uint64_t msiAddress, uint32_t lastBlock, Trace trace)
{
  using namespace dpdetail;
  using cedetail::programRing;
  if (!dp.planned) return;
  const RingIrq received = {msiAddress, kMsiVectorDp, kDpRxIrqEntries, kDpRxIrqUs},
                completed = {msiAddress, kMsiVectorDp, kDpTxIrqEntries, kDpTxIrqUs},
                refused = {msiAddress, kMsiVectorDp, 1, kDpErrIrqUs};
  dp.rxInContinuation = false;
  dp.rxAmsduActive = false;
  dp.rxAmsduMpdu = DpMpduMeta{};
  dp.rxAwdlAmsdu = {};
  for (uint32_t block = 0; block < kDpBlocks; ++block) {
    if (block > lastBlock) return;
    trace(block);
    switch (block) {
    case kDpBlockProbe:
      dp.probeGen = io.read(io.ctx, kDpReoGenEnable);
      dp.probeIdleMisc = io.read(io.ctx, kDpIdleLinkR0 + kRingMisc);
      break;
    case kDpBlockTcl: programRing(dp.writes, io, dp.tcl, true, {}); break;
    case kDpBlockTxComp: programRing(dp.writes, io, dp.txComp, false, completed); break;
    case kDpBlockReo: programRing(dp.writes, io, dp.reo, false, received); break;
    case kDpBlockReoExc: programRing(dp.writes, io, dp.reoExc, false, refused); break;
    case kDpBlockRel: programRing(dp.writes, io, dp.rel3, false, refused); break;
    case kDpBlockIdle: {
      programRing(dp.writes, io, dp.idle, true, {}, true);
      // each link descriptor one entry of the idle ring (its address, manager "WBM idle descriptor list", cookie = its index)
      for (uint32_t i = 0; i < dp.linkDescs; ++i) {
        uint8_t *e = dp.idle.va + i * dp.idle.words * 4;
        const uint64_t bus = dp.linkBus + uint64_t(i) * kDpLinkDescBytes;
        put32(e, uint32_t(bus & 0xffffffffu));
        put32(e + 4, uint32_t((bus >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | (i & 0xfffffu) << 12);
      }
      dp.idle.ours = dp.linkDescs;
      dmaWmb();
      write(dp, io, dp.idle.r2, dp.idle.ours * dp.idle.words);
      programRing(dp.writes, io, dp.linkReturn, true, {});
      break;
    }
    case kDpBlockReoSetup: {
      // aging on, fragments and BARs to the exception ring, the aging thresholds, every hash entry to REO2SW1
      const uint32_t gen = io.read(io.ctx, kDpReoGenEnable);
      write(dp, io, kDpReoGenEnable, gen | kDpReoGenAgingList | kDpReoGenAgingFlush);
      const uint32_t misc = io.read(io.ctx, kDpReoMiscCtrl) & ~(kDpReoMiscFragMask | kDpReoMiscBarMask);
      write(dp, io, kDpReoMiscCtrl, misc | kDpRingIdReo2Sw0 << 17 | kDpRingIdReo2Sw0 << 21);
      write(dp, io, kDpReoAgingIx0 + 0, kDpReoAgingBeUs);
      write(dp, io, kDpReoAgingIx0 + 4, kDpReoAgingBeUs);
      write(dp, io, kDpReoAgingIx0 + 8, kDpReoAgingBeUs);
      write(dp, io, kDpReoAgingIx0 + 12, kDpReoAgingVoUs);
      write(dp, io, kDpReoDestIx2, kDpReoHashAllSw1);
      write(dp, io, kDpReoDestIx3, kDpReoHashAllSw1);
      dp.reoCookieCfg = io.read(io.ctx, kDpReoSwCookieCfg1);
      dp.wbmCookieConvert = io.read(io.ctx, kDpWbmCookieConvert);
      break;
    }
    default: break;
    }
    dp.blocksDone = block + 1;
  }
  dp.programmed = true;
}

inline void dpProgram(Dp &dp, const ChipIo &io, uint64_t msiAddress)
{
  dpProgramBlocks(dp, io, msiAddress, kDpBlocks - 1, [](uint32_t) {});
}

// True when the hardware would rewrite the entries' cookies (something else set conversion up): the log says so.
inline bool dpCookieConversionOn(const Dp &dp)
{
  return (dp.reoCookieCfg & kDpReoCookieEnables) || (dp.wbmCookieConvert & kDpWbmCookieEnables);
}

// The transmit side for a joined station: the bank's configuration (bank 0), the TCL metadata naming the device and its radio,
// and the access point's search index (the peer map's hardware peer and hash, which only the second and third peer-map forms
// carry; the first gives none, and then they are 0, as this chip's host leaves them).
inline void dpTxSetup(Dp &dp, const ChipIo &io, uint32_t vdevId, uint32_t pdevId, uint32_t searchIndex, uint32_t cacheSet)
{
  using namespace dpdetail;
  dp.vdevId = vdevId;
  dp.pdevId = pdevId;
  dp.bank = 0;
  dp.tclMetadata = kDpTclMetaVdevType | (vdevId & 0xffu) << kDpTclMetaVdevShift | (pdevId & 0x3u) << kDpTclMetaPdevShift;
  dp.searchIndex = searchIndex & 0xfffffu;
  dp.cacheSet = cacheSet & 0xfu;
  write(dp, io, kDpTclBankConfig + 4 * dp.bank, kDpBankStation);
  dp.txReady = dp.programmed;
}

// The same from the access point's peer map (null: no map, index 0).
inline void dpTxSetupPeer(Dp &dp, const ChipIo &io, uint32_t vdevId, uint32_t pdevId, const HttPeerMap *peer)
{
  const bool search = peer && peer->hasSearch;
  dpTxSetup(dp, io, vdevId, pdevId, search ? peer->hwPeerId : 0, search ? peer->astHash : 0);
}

inline void dpTxStop(Dp &dp)
{
  dp.txReady = false;
  dp.rxInContinuation = false;
  dp.rxAmsduActive = false;
  dp.rxAmsduMpdu = DpMpduMeta{};
  dp.rxAwdlAmsdu = {};
}

// The receive DMA's ring selection for radio buffer ring `radio` (0, 1): what this chip's host sends for each of them — data
// frames (unicast, multicast, null data) and BARs to the host, the descriptor's TLVs (MPDU start, MSDU end, the packet) at the
// offsets QCC2072's descriptor has them. `awdlRx` adds the monitor-direct and monitor-other data frames (ath12k dp_htt.h bits
// 19, 20, 22, 23), so AWDL peers outside the station's AST reach the host. Returns its length.
inline uint32_t httBuildRxSelection(uint8_t *at, uint32_t capacity, uint32_t radio, bool awdlRx = false)
{
  using namespace dpdetail;
  const uint32_t bytes = kHttRxSelectionWords * 4;
  if (!at || capacity < bytes) return 0;
  for (uint32_t i = 0; i < bytes; ++i) at[i] = 0;
  put32(at + 0, kHttMsgRxRingSelectionCfg | ((radio + 1) & 0xffu) << 8 | kHttRingRxdmaHostBuf << 16 | kHttRxSelOffsetValid |
                    kHttRxSelRxMon);
  put32(at + 4, kRxBufferBytes & 0xffffu);
  put32(at + 4 * 4, kHttRxSelCtrlBar);
  put32(at + 4 * 5, kHttRxSelDataMcast | kHttRxSelDataUcast | kHttRxSelDataNull | (awdlRx ? kHttRxSelDataAwdl : 0u));
  put32(at + 4 * 6, kHttRxSelTlvs);
  put32(at + 4 * 7, (kRxDescBytes & 0xffffu) | (kRxDescPktHdr & 0xffffu) << 16);
  put32(at + 4 * 8, (kRxDescMpduStartTag & 0xffffu) << 16);
  put32(at + 4 * 9, kRxDescMsduEndTag & 0xffffu);
  return bytes;
}

// Reap WBM2SW0 transmit completions and push freed cookies onto dp.freeTx,
// matching ath12k/dp_tx.c ath12k_dp_tx_release_txbuf().
inline uint32_t dpReapTx(Dp &dp, const ChipIo &io)
{
  using namespace dpdetail;
  uint32_t seen = 0;
  CeRing &r = dp.txComp;
  const uint32_t head = slotOf(r, load(r.theirs));
  bool moved = false;
  while (r.ours != head) {
    const uint8_t *e = r.va + r.ours * r.words * 4;
    const uint32_t cookie = cookieOf(e), info0 = get32(e + 8);
    const uint32_t source = info0 & kDpRelSrcMask, reason = (info0 >> kDpTqmReasonShift) & kDpTqmReasonMask;
    ++dp.st.txCompletions;
    dp.st.lastTxSource = source;
    dp.st.lastTxReason = reason;
    if (source == kDpRelSrcTqm) {
      if (reason == 0) ++dp.st.txAcked;
      else ++dp.st.txNotAcked;
    } else if (source == kDpRelSrcFw) {
      ++dp.st.txFwReleased;
    } else {
      ++dp.st.txOtherRelease;
    }
    if (cookie < kDpTxBuffers && dp.tx[cookie].busy && addrOf(e) == dp.tx[cookie].bus) {
      dp.tx[cookie].busy = false;
      dp.tx[cookie].nextFree = uint16_t(dp.freeTx);
      dp.freeTx = cookie;
    } else ++dp.st.txBadCookie;
    r.ours = (r.ours + 1) % r.entries;
    moved = true;
    ++seen;
  }
  if (moved) publishTail(dp, io, r);
  return seen;
}

// Translate SM8750_WIFI_CSUM_* transmit offload requests into TCL descriptor info2 enable bits.
inline uint32_t dpTclCksumBits(uint32_t flags)
{
  uint32_t bits = 0;
  if (flags & SM8750_WIFI_CSUM_IP4) bits |= kDpTclCksumIp4;
  if (flags & SM8750_WIFI_CSUM_TCP4) bits |= kDpTclCksumTcp4;
  if (flags & SM8750_WIFI_CSUM_UDP4) bits |= kDpTclCksumUdp4;
  if (flags & SM8750_WIFI_CSUM_TCP6) bits |= kDpTclCksumTcp6;
  if (flags & SM8750_WIFI_CSUM_UDP6) bits |= kDpTclCksumUdp6;
  return bits;
}

// Translate QCC2072 msdu_end info11/info13 into verified SM8750_WIFI_CSUM_* bits.
// Linux ath12k/wifi7/dp_rx.c:329-334 clears checksum offload when either IP or L4 checksum fails;
// fragmented packets and packets with IP extension headers also fall back to software verification.
inline uint32_t dpRxCksumValid(uint32_t info11, uint32_t info13)
{
  if ((info11 & (kRxDescIpFrag | kRxDescIpExtnHdrValid)) || !(info11 & kRxDescIpFixedHdrValid)) return 0;
  if (info13 & (kRxDescIpCksumFail | kRxDescTcpUdpCksumFail)) return 0;
  const bool v4 = (info11 & kRxDescIpv4) != 0;
  const bool v6 = (info11 & kRxDescIpv6) != 0;
  if (v4 == v6) return 0;
  uint32_t valid = v4 ? SM8750_WIFI_CSUM_IP4 : 0u;
  const bool tcp = (info11 & kRxDescTcp) != 0;
  const bool udp = (info11 & kRxDescUdp) != 0;
  if (tcp != udp && (info11 & kRxDescTcpUdpHdrValid)) {
    if (v4 && tcp) valid |= SM8750_WIFI_CSUM_TCP4;
    else if (v4 && udp) valid |= SM8750_WIFI_CSUM_UDP4;
    else if (v6 && tcp) valid |= SM8750_WIFI_CSUM_TCP6;
    else if (v6 && udp) valid |= SM8750_WIFI_CSUM_UDP6;
  }
  return valid;
}

// Stage one 802.3 frame into a TX buffer and the TCL ring in memory without MMIO.
// Caller must reap completions beforehand if dp.freeTx == kDpTxBuffers and call dpFlushTx() after a non-empty batch.
inline bool dpStageTx(Dp &dp, const uint8_t *frame, uint32_t length, uint32_t csumFlags = 0)
{
  using namespace dpdetail;
  if (!dp.txReady) {
    ++dp.st.txNotReady;
    return false;
  }
  if (!frame || length < 14 || length > kDpTxBufferBytes) {
    ++dp.st.txTooLong;
    return false;
  }
  const uint32_t buffer = dp.freeTx;
  if (buffer == kDpTxBuffers) {
    ++dp.st.txNoBuffer;
    return false;
  }
  CeRing &r = dp.tcl;
  const uint32_t theirs = slotOf(r, load(r.theirs));
  if ((r.ours + 1) % r.entries == theirs) {
    ++dp.st.txRingFull;
    return false;
  }
  DpTxBuf &b = dp.tx[buffer];
  dp.freeTx = b.nextFree;
  __builtin_memcpy(b.va, frame, length);
  b.length = length;
  b.busy = true;
  uint8_t *e = r.va + r.ours * r.words * 4;
  put32(e + 0, uint32_t(b.bus & 0xffffffffu));
  put32(e + 4, uint32_t((b.bus >> 32) & 0xffu) | kDpRbmSw0 << 8 | (uint32_t(buffer) & 0xfffffu) << 12);
  put32(e + 8, (dp.bank & 0x3fu) << kDpTclBankShift);                          // a buffer, bank 0
  put32(e + 12, (dp.tclMetadata & 0xffffu) << kDpTclCmdNumShift);
  put32(e + 16, (length & 0xffffu) | dpTclCksumBits(csumFlags));               // no offset, not to the firmware
  put32(e + 20, kDpTclTidOverwrite | (dp.tid & 0xfu) << kDpTclTidShift | (dp.vdevId & 0xffu) << kDpTclVdevShift);
  put32(e + 24, dp.searchIndex | dp.cacheSet << kDpTclCacheSetShift);
  put32(e + 28, 0);
  r.ours = (r.ours + 1) % r.entries;
  ++dp.st.txFrames;
  dp.st.txBytes += length;
  if (frame[12] == 0x88 && frame[13] == 0x8e) ++dp.st.txEapol;
  return true;
}

// Publish all staged TCL descriptors to hardware with one DMA barrier and doorbell write.
inline void dpFlushTx(Dp &dp, const ChipIo &io)
{
  using namespace dpdetail;
  CeRing &r = dp.tcl;
  dmaWmb();
  write(dp, io, r.r2, r.ours * r.words);
}

// What a received frame is to the owner: 0 an 802.3 frame for en0, 1 an EAPOL frame (for the 802.1X path), 2 a frame only AWDL
// may take (dpPollEx).
enum DpRxKind : uint32_t { kDpRxEthernet = 0, kDpRxEapol = 1, kDpRxOther = 2 };

// en0's check while AWDL receives (strictFilter): a frame of the monitor rings or the non-monitor destination ring reaches en0
// only from our access point (from DS, not to DS, address 2 the BSSID), to us or group addressed, and encrypted on an RSN
// association unless it is EAPOL.
inline bool dpAllowEn0Frame(DpRxKind kind, const DpRxMeta &meta, bool staLive, bool staRsn, const uint8_t bssid[6],
                            const uint8_t selfMac[6], bool strictFilter)
{
  if (kind == kDpRxOther) return false;
  if (!strictFilter) return true;
  if (!staLive || !meta.addrValid || !meta.fromDs || meta.toDs) return false;
  for (unsigned i = 0; i < 6u; ++i)
    if (meta.addr2[i] != bssid[i]) return false;
  bool dstUs = (meta.addr1[0] & 0x01u) != 0u;
  if (!dstUs) {
    dstUs = true;
    for (unsigned i = 0; i < 6u; ++i)
      if (meta.addr1[i] != selfMac[i]) {
        dstUs = false;
        break;
      }
  }
  if (!dstUs) return false;
  if (staRsn && kind != kDpRxEapol && !meta.encrypted) return false;
  return true;
}

namespace dpdetail {
// RFC 1042 LLC/SNAP header (aa:aa:03:00:00:00) appearing as the first A-MSDU subframe's Ethernet DA indicates
// a forged QoS A-MSDU Present bit on a non-A-MSDU frame (CVE-2020-24588; net/wireless/util.c:936-943, ath10k/htt_rx.c:2270-2278).
inline bool isRfc1042Da(const uint8_t *frame)
{
  return frame[0] == 0xaa && frame[1] == 0xaa && frame[2] == 0x03 && frame[3] == 0x00 && frame[4] == 0x00 && frame[5] == 0x00;
}

inline bool sameMac(const uint8_t *a, const uint8_t *b)
{
  for (unsigned i = 0; i < 6; ++i)
    if (a[i] != b[i]) return false;
  return true;
}

// A buffer the receive DMA gave up with `error`: counted when it is a group frame of the access point's that did not decrypt.
// Such a frame keeps its 802.11 header (on the tablet its address 2 is the BSSID) and its CCMP or TKIP one, with the key index.
inline void countGroupMissed(Dp &dp, const uint8_t *va, uint32_t push, uint32_t error)
{
  if (push != kDpEntrPushErrDetected || error != kDpRxdmaErrDecrypt || !(get32(va + kRxDescInfo13) & kRxDescMcbc)) return;
  const uint32_t pad = (get16(va + kRxDescInfo5) >> kRxDescL3PadShift) & kRxDescL3PadMask;
  const uint32_t length = get32(va + kRxDescInfo10) & kRxDescMsduLenMask;
  const uint8_t *f = va + kRxDescBytes + pad;
  const uint32_t header = kDot11HeaderBytes + ((f[0] & 0x80u) ? 2u : 0u);   // QoS data
  if (length < header + kCcmpHdrBytes || !(f[4] & 1u) || !sameMac(f + 10, dp.bssid)) return;
  ++dp.st.groupMissed;
  dp.st.groupMissedKey = f[header + 3] >> 6;
}

// One received MSDU out of its buffer: the descriptor's checks (done, no error, not null data, Ethernet II, a length that
// fits), then deliver(kind, frame, length, csumValid). `first`/`last` are the MSDU's place in its MPDU; WCN7860 decapsulates
// each single-buffer A-MSDU subframe into its own 802.3 buffer. `allowAmsdu` is true on REO2SW1 and false on WBM2SW3; EAPOL,
// group-addressed MPDUs, and RFC 1042 first-subframe DAs inside an A-MSDU (including 1-subframe A-MSDUs marked by
// RX_MPDU_START_INFO6_AMSDU_PRESENT, CVE-2020-24588) are always rejected. A group inner DA in a unicast A-MSDU is kept, as
// mac80211 keeps it for a station (802.11v DMS sends mDNS and ND that way). Returns true when the frame was delivered.
// Deliver receives csumValid (SM8750_WIFI_CSUM_* verified by hardware; 0 for EAPOL).
template <class Deliver>
inline bool deliverBuffer(Dp &dp, const uint8_t *va, bool first, bool last, bool allowAmsdu, Deliver &deliver)
{
  const uint32_t info14 = get32(va + kRxDescInfo14), info13 = get32(va + kRxDescInfo13);
  const uint32_t info5 = get16(va + kRxDescInfo5), info7 = get16(va + kRxDescInfo7), info11 = get32(va + kRxDescInfo11);
  const uint32_t mpduInfo6 = get32(va + kRxDescMpduInfo6);
  const uint32_t pad = (info5 >> kRxDescL3PadShift) & kRxDescL3PadMask;
  const uint32_t length = get32(va + kRxDescInfo10) & kRxDescMsduLenMask;
  const uint32_t decap = (info11 >> kRxDescDecapShift) & kRxDescDecapMask;
  const bool amsdu = !first || !last || ((mpduInfo6 & kRxDescMpduAmsduPresent) != 0);
  dp.st.lastDecap = decap;
  if (!(info14 & kRxDescMsduDone)) {
    ++dp.st.rxNotDone;
  } else if ((info13 & kRxDescErrors) || (info7 & kRxDescAmsduParserErr)) {
    ++dp.st.rxErrors;
    dp.st.lastErrors = (info13 & kRxDescErrors) | ((info7 & kRxDescAmsduParserErr) ? kRxDescAmsduErr : 0u);
  } else if (info13 & kRxDescNullData) {
    ++dp.st.rxNullData;
  } else if (amsdu && !allowAmsdu) {
    ++dp.st.rxMulti;
  } else if (decap != kRxDecapEthernet) {
    ++dp.st.rxNotEthernet;
  } else if (length < 14 || kRxDescBytes + pad + length > kRxBufferBytes) {
    ++dp.st.rxTooLong;
  } else {
    const uint8_t *frame = va + kRxDescBytes + pad;
    const bool eapol = frame[12] == 0x88 && frame[13] == 0x8e;
    const bool group = (info13 & kRxDescMcbc) != 0;
    if (amsdu && ((first && isRfc1042Da(frame)) || eapol || group)) {
      ++dp.st.rxMulti;
      return false;
    }
    ++dp.st.rxFrames;
    dp.st.rxBytes += length;
    // (while AWDL receives, its peers' group frames come here too)
    if (group && (!(get32(va + kRxDescMpduInfo4) & kRxMpduAddr2Valid) || sameMac(va + kRxDescMpduAddr2, dp.bssid)))
      ++dp.st.groupRead;
    if (eapol) {
      ++dp.st.rxEapol;
      dp.st.lastEapolLength = length;
    }
    const uint32_t csumValid = eapol ? 0u : dpRxCksumValid(info11, info13);
    deliver(eapol ? kDpRxEapol : kDpRxEthernet, frame, length, csumValid);
    return true;
  }
  return false;
}

// ---- AWDL's receive (dpPollEx only)
inline uint32_t decapOf(const uint8_t *va) { return (get32(va + kRxDescInfo11) >> kRxDescDecapShift) & kRxDescDecapMask; }

inline void extractRxMeta(DpRxMeta &meta, const uint8_t *mpduVa, const uint8_t *endVa, bool first, bool last)
{
  const uint32_t info5 = get16(endVa + kRxDescInfo5), info13 = get32(endVa + kRxDescInfo13);
  const uint32_t mpduInfo2 = get32(mpduVa + kRxDescMpduInfo2);
  const uint32_t mpduInfo4 = get32(mpduVa + kRxDescMpduInfo4);
  meta.peerId = uint16_t(get16(mpduVa + kRxDescPeerId));
  meta.peerMeta = get32(endVa + kRxDescPeerMeta);
  meta.decap = decapOf(endVa);
  meta.tid = uint8_t((mpduInfo2 >> kRxDescTidShift) & kRxDescTidMask);
  meta.first = first;
  meta.last = last;
  meta.toDs = ((info5 & kRxDescInfo5ToDs) != 0) || ((mpduInfo4 & kRxMpduToDs) != 0);
  meta.fromDs = ((info5 & kRxDescInfo5FromDs) != 0) || ((mpduInfo4 & kRxMpduFromDs) != 0);
  meta.encrypted = (mpduInfo4 & kRxMpduEncrypted) != 0;
  meta.mcbc = (info13 & kRxDescMcbc) != 0;
  meta.addrValid = (mpduInfo4 & kRxMpduCoreAddrValid) == kRxMpduCoreAddrValid;
  meta.fctrl = uint16_t(get16(mpduVa + kRxDescMpduFctrl));
  for (unsigned i = 0; i < 6; ++i) {
    meta.addr1[i] = mpduVa[kRxDescMpduAddr1 + i];
    meta.addr2[i] = mpduVa[kRxDescMpduAddr2 + i];
    meta.addr3[i] = mpduVa[kRxDescMpduAddr3 + i];
  }
  meta.ppduTs = uint64_t(get32(endVa + kRxDescPpduTsLo)) | (uint64_t(get32(endVa + kRxDescPpduTsHi)) << 32);
}

inline void captureMpduMeta(DpMpduMeta &out, const DpRxMeta &meta)
{
  out.peerId = meta.peerId;
  out.fctrl = meta.fctrl;
  out.tid = meta.tid;
  out.toDs = meta.toDs;
  out.fromDs = meta.fromDs;
  out.encrypted = meta.encrypted;
  out.addrValid = meta.addrValid;
  for (unsigned i = 0; i < 6; ++i) {
    out.addr1[i] = meta.addr1[i];
    out.addr2[i] = meta.addr2[i];
    out.addr3[i] = meta.addr3[i];
  }
}

// Per-MSDU metadata for a non-first A-MSDU subframe: QCC2072 writes rx_mpdu_start only on the first MSDU (and httRefillFlush
// clears kRxDescMpduInfo4 while AWDL receives), so inherit MPDU header fields from sub0 and read only msdu_end from endVa.
inline void extractRxMetaWithMpdu(DpRxMeta &meta, const DpMpduMeta &mpdu, const uint8_t *endVa, bool first, bool last)
{
  const uint32_t info5 = get16(endVa + kRxDescInfo5), info13 = get32(endVa + kRxDescInfo13);
  meta.peerId = mpdu.peerId;
  meta.peerMeta = get32(endVa + kRxDescPeerMeta);
  meta.decap = decapOf(endVa);
  meta.tid = mpdu.tid;
  meta.first = first;
  meta.last = last;
  meta.toDs = mpdu.toDs || ((info5 & kRxDescInfo5ToDs) != 0);
  meta.fromDs = mpdu.fromDs;
  meta.encrypted = mpdu.encrypted;
  meta.mcbc = (info13 & kRxDescMcbc) != 0;
  meta.addrValid = mpdu.addrValid;
  meta.fctrl = mpdu.fctrl;
  for (unsigned i = 0; i < 6; ++i) {
    meta.addr1[i] = mpdu.addr1[i];
    meta.addr2[i] = mpdu.addr2[i];
    meta.addr3[i] = mpdu.addr3[i];
  }
  meta.ppduTs = uint64_t(get32(endVa + kRxDescPpduTsLo)) | (uint64_t(get32(endVa + kRxDescPpduTsHi)) << 32);
}

// An en0 frame through deliverBuffer, handed to deliverEx with its metadata. For a multi-subframe A-MSDU, saves sub0's
// rx_mpdu_start into `amsduMpdu` and applies it to subsequent subframes of the same MPDU so dpAllowEn0Frame sees the MPDU's
// verified header even though hardware leaves rx_mpdu_start unpopulated on non-first MSDUs.
template <class DeliverEx>
inline bool deliverEn0(Dp &dp, const uint8_t *va, bool first, bool last, bool allowAmsdu, bool fromErrDst,
                       DpMpduMeta *amsduMpdu, bool hasAmsduMpdu, DeliverEx &deliverEx)
{
  if (!first && (!amsduMpdu || !hasAmsduMpdu)) return false;
  auto withMeta = [&](uint32_t kind, const uint8_t *frame, uint32_t length, uint32_t csumValid) {
    DpRxMeta meta;
    if (!first && amsduMpdu && hasAmsduMpdu) {
      extractRxMetaWithMpdu(meta, *amsduMpdu, va, first, last);
    } else {
      extractRxMeta(meta, va, va, first, last);
      if (first && !last && amsduMpdu) captureMpduMeta(*amsduMpdu, meta);
    }
    meta.fromErrDst = fromErrDst;
    meta.csumValid = csumValid;
    deliverEx(DpRxKind(kind), meta, frame, length);
  };
  return deliverBuffer(dp, va, first, last, allowAmsdu, withMeta);
}

// A frame only AWDL may take (kDpRxOther): done, one buffer, not null data, no error — with `relaxCrypto` (frames the receive
// DMA released, which an unencrypted AWDL peer's are) the decryption and TKIP MIC errors pass. Station counters untouched.
template <class DeliverEx>
inline bool deliverOther(const uint8_t *va, bool first, bool last, bool continuation, bool relaxCrypto, bool fromErrDst,
                         DeliverEx &deliverEx, DpAwdlAmsdu *amsdu = nullptr)
{
  const uint32_t info14 = get32(va + kRxDescInfo14), info13 = get32(va + kRxDescInfo13);
  const uint32_t info5 = get16(va + kRxDescInfo5);
  const uint32_t pad = (info5 >> kRxDescL3PadShift) & kRxDescL3PadMask;
  const uint32_t length = get32(va + kRxDescInfo10) & kRxDescMsduLenMask;
  const uint32_t decap = decapOf(va);
  const uint32_t errors = relaxCrypto ? kRxDescErrors & ~((1u << 29) | (1u << 28)) : kRxDescErrors;
  const uint32_t minLen = (decap == kRxDecapNativeWifi || decap == kRxDecapRaw) ? 24u : 14u;
  if (!(info14 & kRxDescMsduDone) || (info13 & errors) || (info13 & kRxDescNullData) || continuation ||
      length < minLen || kRxDescBytes + pad + length > kRxBufferBytes ||
      (amsdu && decap == kRxDecap8023 && (get16(va + kRxDescInfo7) & kRxDescAmsduParserErr))) {
    if (amsdu) *amsdu = {};
    return false;
  }
  DpRxMeta meta;
  if (amsdu && amsdu->active && !first && decap == kRxDecap8023) {
    extractRxMetaWithMpdu(meta, amsdu->mpdu, va, first, last);
    // FromDS on this MSDU rules out AWDL, but cannot establish en0 eligibility.
    meta.fromDs = meta.fromDs || ((info5 & kRxDescInfo5FromDs) != 0);
  } else {
    extractRxMeta(meta, va, va, first, last);
  }
  if (amsdu) {
    if (last || decap != kRxDecap8023) *amsdu = {};
    else if (first) {
      captureMpduMeta(amsdu->mpdu, meta);
      amsdu->active = true;
    }
  }
  meta.fromErrDst = fromErrDst;
  deliverEx(kDpRxOther, meta, va + kRxDescBytes + pad, length);
  return true;
}

// An AWDL MSDU over 2..kDpReasmMaxBufs buffers of the non-monitor destination ring, copied into dp.errDstReasm and delivered
// as kDpRxOther: mpdu_start and the payload's L3 padding in buffer 0, the finished msdu_end (done, total length, decapsulation,
// errors) in the last buffer, each later buffer's payload right after its descriptor.
template <class DeliverEx>
inline bool deliverCoalescedEx(Dp &dp, const uint8_t *const *vas, uint32_t count, bool first, bool last, DeliverEx &deliver)
{
  if (!vas || count < 2u || count > kDpReasmMaxBufs) return false;
  const uint8_t *lastVa = vas[count - 1u];
  if (!lastVa) return false;
  const uint32_t info14 = get32(lastVa + kRxDescInfo14), info13 = get32(lastVa + kRxDescInfo13);
  const uint32_t info5 = get16(lastVa + kRxDescInfo5);
  const uint32_t pad = (info5 >> kRxDescL3PadShift) & kRxDescL3PadMask;
  const uint32_t totalLen = get32(lastVa + kRxDescInfo10) & kRxDescMsduLenMask;
  const uint32_t decap = decapOf(lastVa);
  constexpr uint32_t kRxDescAwdlRejectErrors = kRxDescErrors & ~((1u << 29) | (1u << 28));
  const uint32_t minLen = (decap == kRxDecapNativeWifi || decap == kRxDecapRaw) ? 24u : 14u;
  if (!(info14 & kRxDescMsduDone) || (info13 & kRxDescAwdlRejectErrors) || (info13 & kRxDescNullData)) return false;
  if (totalLen < minLen || totalLen > kDpReasmBytes || kRxDescBytes + pad >= kRxBufferBytes) return false;
  const uint32_t firstCap = kRxBufferBytes - kRxDescBytes - pad;
  const uint32_t contCap = kRxBufferBytes - kRxDescBytes;
  uint32_t rem = totalLen;
  uint32_t outOff = 0;
  for (uint32_t i = 0; i < count; ++i) {
    if (!vas[i]) return false;
    const uint32_t hdrOff = (i == 0u) ? (kRxDescBytes + pad) : kRxDescBytes;
    const uint32_t cap = (i == 0u) ? firstCap : contCap;
    uint32_t take = 0;
    if (i + 1u < count) {
      if (rem <= cap) return false;   // a continuation buffer is full and more bytes follow
      take = cap;
    } else {
      if (rem == 0u || rem > cap) return false;
      take = rem;
    }
    __builtin_memcpy(dp.errDstReasm + outOff, vas[i] + hdrOff, take);
    outOff += take;
    rem -= take;
  }
  if (rem != 0u || outOff != totalLen) return false;
  DpRxMeta meta;
  extractRxMeta(meta, vas[0], lastVa, first, last);
  meta.fromErrDst = true;
  deliver(kDpRxOther, meta, dp.errDstReasm, totalLen);
  return true;
}
}  // namespace dpdetail

// Recheck hardware ring heads and deferred refill credit before sleeping,
// matching ath12k/pci.c ath12k_pci_ext_grp_napi_poll (work_done < budget).
inline bool dpTrafficPending(const Dp &dp)
{
  if (!dp.programmed) return false;
  return dpdetail::pending(dp.reo) || dpdetail::pending(dp.txComp) || dpdetail::reoExcPending(dp) ||
         dpdetail::errDstPending(dp) || dpdetail::pending(dp.rel3) || (dp.rx && dp.rx->returnCount && httRefillFree(*dp.rx));
}

// With nothing pending: whether entries wait for room the chip makes without an interrupt (in the link return ring or in the
// refill ring).
inline bool dpWaitsForRoom(const Dp &dp)
{
  return dp.programmed && (dpdetail::pending(dp.reoExc) || (dp.rx && dp.rx->returnCount));
}

// AWDL's receive on or off (WifiAwdlBridge.h, from the MD/MO selection's first send until it is taken back): while on, the
// receive DMA's non-monitor destination ring is the data path's (httTurn passes it over) and a buffer given back loses its done
// and mpdu_start words before it is posted again. Off, the station's data path is as without AWDL.
inline void dpAwdlRx(Dp &dp, bool on)
{
  if (dp.rx && dp.rx->errDstOwnedByDp != on) {
    dp.rx->errDstOwnedByDp = on;
    // Fail-closed across dpPollEx <-> dpPoll transitions so a sub0 rejected by dpAllowEn0Frame at a budget boundary cannot
    // leak sub1 into unfiltered dpPoll on the next turn (and vice versa).
    dp.rxAmsduActive = false;
    dp.rxAmsduMpdu = DpMpduMeta{};
    dp.rxAwdlAmsdu = {};
  }
}

namespace dpdetail {
template <bool Awdl, class Deliver, class DeliverEx>
inline uint32_t poll(Dp &dp, const ChipIo &io, Deliver &deliver, DeliverEx &deliverEx, bool allowNonEth)
{
  uint32_t seen = 0;
  if (!dp.programmed) return 0;
  if (!allowNonEth && dp.rxAwdlAmsdu.active) dp.rxAwdlAmsdu = {};
  auto en0 = [&](const uint8_t *va, bool first, bool last, bool allowAmsdu, bool fromErrDst, DpMpduMeta *amsduMpdu,
                 bool hasAmsduMpdu) {
    if constexpr (Awdl) return deliverEn0(dp, va, first, last, allowAmsdu, fromErrDst, amsduMpdu, hasAmsduMpdu, deliverEx);
    else return deliverBuffer(dp, va, first, last, allowAmsdu, deliver);
  };
  // ---- transmit completions
  seen += dpReapTx(dp, io);
  // ---- received MSDUs
  {
    CeRing &r = dp.reo;
    const uint32_t available = pending(r);
    const uint32_t budget = available < kDpRxBudget ? available : kDpRxBudget;
    bool moved = false;
    for (uint32_t i = 0; i < budget; ++i) {
      const uint8_t *e = r.va + r.ours * r.words * 4;
      r.ours = (r.ours + 1) % r.entries;
      moved = true;
      ++seen;
      ++dp.st.rxEntries;
      const uint32_t info0 = get32(e + 28), msdu = get32(e + 16);
      if (info0 & kDpReoBufTypeLinkDesc) {   // a link descriptor on the data ring: not ours to read at this level
        dp.rxAmsduActive = false;
        dp.rxAmsduMpdu = DpMpduMeta{};
        dp.rxAwdlAmsdu = {};
        ++dp.st.rxLinkDesc;
        continue;
      }
      // Track multi-buffer MSDU continuation chains (ath12k/wifi7/dp_rx.c:778-783) and per-MPDU A-MSDU allow-list state
      // (CVE-2020-24588): non-first subframes are delivered only while every prior subframe of the same MPDU passed cleanly
      // on REO2SW1, preventing forged subframe-2 delivery after subframe 1 fails or is diverted to another ring.
      const bool cont = (msdu & kDpMsduContinuation) != 0;
      const bool first = (msdu & kDpMsduFirst) != 0;
      const bool last = (msdu & kDpMsduLast) != 0;
      const bool wasInCont = dp.rxInContinuation;
      const bool inCont = wasInCont || cont;
      dp.rxInContinuation = cont;
      if (first && !wasInCont) {
        dp.rxAmsduActive = false;
        dp.rxAmsduMpdu = DpMpduMeta{};
      }
      const uint32_t cookie = cookieOf(e);
      HttRx *rx = dp.rx;
      if (!rx || cookie + 1 >= kRxRefillEntries || addrOf(e) != rx->refillBus[cookie]) {
        dp.rxAmsduActive = false;
        dp.rxAmsduMpdu = DpMpduMeta{};
        dp.rxAwdlAmsdu = {};
        ++dp.st.rxBadCookie;
        continue;
      }
      const uint8_t *va = rx->refillVa[cookie];
      if (Awdl && allowNonEth && va && decapOf(va) != kRxDecapEthernet) {
        dp.rxAmsduActive = false;
        dp.rxAmsduMpdu = DpMpduMeta{};
        deliverOther(va, first, last, inCont, false, false, deliverEx, &dp.rxAwdlAmsdu);
      } else if (inCont || (!first && !dp.rxAmsduActive)) {
        dp.rxAmsduActive = false;
        dp.rxAmsduMpdu = DpMpduMeta{};
        dp.rxAwdlAmsdu = {};
        ++dp.st.rxMulti;
      } else {
        if (dp.rxAwdlAmsdu.active) dp.rxAwdlAmsdu = {};
        const bool delivered = va && en0(va, first, last, true, false, &dp.rxAmsduMpdu, dp.rxAmsduActive);
        dp.rxAmsduActive = delivered && !last;
        if (!dp.rxAmsduActive) dp.rxAmsduMpdu = DpMpduMeta{};
      }
      // Retain completed buffers until all synchronous deliver callbacks finish; flush once at end of poll.
      if (httRefillReturn(*rx, cookie, rx->refillBus[cookie])) ++dp.st.rxRecycled;
    }
    if (moved) publishTail(dp, io, r);
  }
  // ---- the reorder unit's exceptions (2026-11-20, WIFI-RX-STALL.md): the frames are dropped, their receive buffers are not.
  // An entry names an MSDU link descriptor (one of ours: its cookie is its index in the bank, its address that slot's, its
  // manager kDpRbmIdleDescDev0) whose MSDU details carry the receive buffers, or, with buffer type MSDU, one receive buffer
  // itself. A frame of more than kDpMsdusPerLink buffers has a chain of link descriptors. Every such buffer goes back into the
  // refill ring, and each owned link descriptor is returned to WBM's idle list via SW2WBM0 (ath12k wifi7/dp_rx.c:117-146,
  // wifi7/hal_rx.c:535-546). If SW2WBM0 has no room for the whole chain, leave the entry at r.ours so a later poll recycles its
  // buffers and returns its descriptors once.
  {
    CeRing &r = dp.reoExc;
    CeRing &release = dp.linkReturn;
    const uint32_t available = pending(r);
    const uint32_t budget = available < kDpRxBudget ? available : kDpRxBudget;
    uint32_t releaseFree = linkReturnFree(dp);
    const uint32_t releaseStart = release.ours;
    bool moved = false;
    for (uint32_t i = 0; i < budget; ++i) {
      const uint8_t *e = r.va + r.ours * r.words * 4;
      const uint32_t info0 = get32(e + 28);
      const bool isLink = (info0 & kDpReoBufTypeLinkDesc) != 0;
      const uint32_t ownedChain = isOwnedLinkDesc(dp, e) ? countOwnedLinkChain(dp, e) : 0u;
      if (ownedChain > releaseFree) {
        ++dp.st.excLinkReturnFull;
        break;
      }
      dp.st.lastPushReason = (info0 >> kDpReoPushShift) & 0x3u;
      dp.st.lastErrorCode = (info0 >> kDpReoErrShift) & 0x1fu;
      r.ours = (r.ours + 1) % r.entries;
      moved = true;
      ++seen;
      ++dp.st.excEntries;
      HttRx *rx = dp.rx;
      auto takeBack = [&](const uint8_t *info) {
        const uint64_t bus = addrOf(info);
        const uint32_t cookie = cookieOf(info);
        if (rx && httRefillReturn(*rx, cookie, bus))
          ++dp.st.excBufRecycled;
        else if (bus)
          ++dp.st.excBufOther;
      };
      if (!isLink) {
        takeBack(e);
        continue;
      }
      if (!ownedChain) {
        ++dp.st.excLinkForeign;
        continue;
      }
      uint32_t curLo = get32(e + 0), curHi = get32(e + 4);
      for (uint32_t hop = 0; hop < ownedChain; ++hop) {
        ++dp.st.excLinks;
        const uint32_t index = curHi >> 12;
        const uint8_t *link = dp.linkVa + uint64_t(index) * kDpLinkDescBytes;
        const uint32_t nextLo = get32(link + kDpLinkNextAt + 0);
        const uint32_t nextHi = get32(link + kDpLinkNextAt + 4);
        for (uint32_t m = 0; m < kDpMsdusPerLink; ++m) {
          const uint8_t *info = link + kDpLinkMsduAt + m * kDpLinkMsduBytes;
          if (!addrOf(info)) break;
          takeBack(info);
        }
        pushLinkReturn(release, curLo, curHi);
        --releaseFree;
        ++dp.st.excLinksReturned;
        curLo = nextLo;
        curHi = nextHi;
      }
    }
    if (release.ours != releaseStart) {
      // Complete DMA reads of dp.linkVa and stores to release.va before releasing ownership via UMAC MMIO
      // (Linux ath12k/hal.c ath12k_hal_srng_access_end).
      mb();
      write(dp, io, release.r2, release.ours * release.words);
    }
    if (moved) publishTail(dp, io, r);
  }
  // ---- AWDL: the receive DMA's non-monitor destination ring (hal_reo_entrance_ring). With the MD/MO selection, frames of AWDL
  // peers outside the AST come here as MSDU link descriptor chains (or single buffers); so may some of en0's own. Every buffer
  // goes back to the refill ring and every owned link descriptor to the idle list; a clean 802.3 MSDU (routed, no error) goes
  // through en0's checks marked fromErrDst, anything else non-fatal to AWDL only (allowNonEth). A chain the return ring has no
  // room for waits at errors.ours.
  if (Awdl && dp.rx && dp.rx->errDstOwnedByDp && dp.rx->ring[kHttErrDst].announced) {
    HttRx *rx = dp.rx;
    HttRing &errors = rx->ring[kHttErrDst];
    CeRing &release = dp.linkReturn;
    const uint32_t head = httdetail::slotOf(errors, httdetail::load(errors.head));
    const uint32_t available = (head + errors.entries - errors.ours) % errors.entries;
    const uint32_t budget = available < kDpRxBudget ? available : kDpRxBudget;
    uint32_t releaseFree = linkReturnFree(dp);
    const uint32_t releaseStart = release.ours;
    bool moved = false;
    bool amsduOk = false;   // en0's A-MSDU state within one MPDU, as on REO2SW1 (CVE-2020-24588)
    DpMpduMeta errAmsduMpdu;
    DpAwdlAmsdu errAwdlAmsdu;
    auto resetErrAmsdu = [&]() {
      amsduOk = false;
      errAmsduMpdu = DpMpduMeta{};
      errAwdlAmsdu = {};
    };
    auto maybeDeliver = [&](const uint8_t *va, uint32_t rxdmaPush, uint32_t rxdmaErr, bool fatalErr, bool isFirst,
                            bool isLast, bool cont) {
      if (va) countGroupMissed(dp, va, rxdmaPush, rxdmaErr);
      if (isFirst) resetErrAmsdu();
      if (fatalErr || !va) {
        resetErrAmsdu();
        return;
      }
      const uint32_t info5 = get16(va + kRxDescInfo5);
      const uint32_t pad = (info5 >> kRxDescL3PadShift) & kRxDescL3PadMask;
      const uint32_t length = get32(va + kRxDescInfo10) & kRxDescMsduLenMask;
      const uint32_t decap = decapOf(va);
      const bool cleanEth = rxdmaPush == kDpEntrPushRouting && rxdmaErr == 0u && decap == kRxDecapEthernet;
      if (!allowNonEth && !cleanEth) {
        resetErrAmsdu();
        return;
      }
      dp.st.lastErrDstPush = rxdmaPush;
      dp.st.lastErrDstCode = rxdmaErr;
      dp.st.lastErrDstDecap = decap;
      dp.st.lastErrDstInfo13 = get32(va + kRxDescInfo13);
      dp.st.lastErrDstLen = length;
      dp.st.lastErrDstFc = (length >= 2u && kRxDescBytes + pad + 2u <= kRxBufferBytes) ? get16(va + kRxDescBytes + pad)
                                                                                        : get16(va + kRxDescMpduFctrl);
      bool delivered = false;
      if (cleanEth) {
        errAwdlAmsdu = {};
        if (!cont && (isFirst || amsduOk))
          delivered = en0(va, isFirst, isLast, true, true, &errAmsduMpdu, amsduOk);
        amsduOk = delivered && !isLast;
        if (!amsduOk) errAmsduMpdu = DpMpduMeta{};
      } else {
        amsduOk = false;
        errAmsduMpdu = DpMpduMeta{};
        delivered = deliverOther(va, isFirst, isLast, cont, true, true, deliverEx, &errAwdlAmsdu);
      }
      if (delivered) ++dp.st.errDstDelivered;
    };
    for (uint32_t i = 0; i < budget; ++i) {
      const uint8_t *e = errors.va + errors.ours * errors.entryWords * 4;
      const uint32_t ownedChain = countOwnedLinkChain(dp, e);
      if (ownedChain > releaseFree) {
        ++dp.st.excLinkReturnFull;
        break;
      }
      const uint32_t info1 = get32(e + kDpEntrInfo1At);
      const uint32_t rxdmaPush = info1 & kDpEntrRxdmaPushMask;
      const uint32_t rxdmaErr = (info1 >> kDpEntrRxdmaErrShift) & kDpEntrRxdmaErrMask;
      const bool fatalErr = (rxdmaPush > kDpEntrPushRouting) ||
                            (rxdmaPush == kDpEntrPushErrDetected && ((1u << rxdmaErr) & kDpRxdmaFatalErrMask) != 0);
      errors.ours = (errors.ours + 1) % errors.entries;
      moved = true;
      ++seen;
      ++rx->errorsSeen;
      ++dp.st.errDstEntries;
      resetErrAmsdu();
      if (ownedChain) {
        uint32_t curLo = get32(e + 0), curHi = get32(e + 4);
        const uint8_t *contVas[kDpReasmMaxBufs] = {};
        uint32_t contCount = 0;
        bool contFirst = false;
        bool contPoisoned = false;
        for (uint32_t hop = 0; hop < ownedChain; ++hop) {
          const uint32_t index = curHi >> 12;
          const uint8_t *link = dp.linkVa + uint64_t(index) * kDpLinkDescBytes;
          const uint32_t nextLo = get32(link + kDpLinkNextAt + 0);
          const uint32_t nextHi = get32(link + kDpLinkNextAt + 4);
          ++dp.st.errDstLinks;
          for (uint32_t m = 0; m < kDpMsdusPerLink; ++m) {
            const uint8_t *det = link + kDpLinkMsduAt + m * kDpLinkMsduBytes;
            const uint64_t bus = addrOf(det);
            if (!bus) break;   // the first empty slot ends the list (ath12k wifi7/hal_rx.c:304-312)
            const uint32_t cookie = cookieOf(det);
            const uint32_t msduInfo0 = get32(det + kDpLinkMsduInfoAt);
            const bool ours = cookie + 1 < kRxRefillEntries && bus == rx->refillBus[cookie];
            const bool cont = (msduInfo0 & kDpMsduContinuation) != 0;
            if (ours && rx->refillVa[cookie]) {
              const uint8_t *va = rx->refillVa[cookie];
              const uint32_t info5 = get16(va + kRxDescInfo5);
              const bool isFirst = ((info5 & kRxDescFirstMsdu) != 0) || ((msduInfo0 & kDpMsduFirst) != 0);
              const bool isLast = ((info5 & kRxDescLastMsdu) != 0) || ((msduInfo0 & kDpMsduLast) != 0);
              if (cont) {
                resetErrAmsdu();
                if (contCount == 0u) contFirst = isFirst;
                if (!contPoisoned && contCount + 1u < kDpReasmMaxBufs) contVas[contCount++] = va;
                else contPoisoned = true;
              } else if (contCount > 0u || contPoisoned) {
                resetErrAmsdu();
                if (!contPoisoned && allowNonEth && !fatalErr && contCount < kDpReasmMaxBufs) {
                  contVas[contCount++] = va;
                  if (deliverCoalescedEx(dp, contVas, contCount, contFirst, isLast, deliverEx)) {
                    ++dp.st.errDstCoalesced;
                    dp.st.errDstDelivered += contCount;
                  } else {
                    ++dp.st.errDstCoalesceDrop;
                  }
                } else if (allowNonEth) {
                  ++dp.st.errDstCoalesceDrop;
                }
                contCount = 0u;
                contFirst = false;
                contPoisoned = false;
              } else {
                maybeDeliver(va, rxdmaPush, rxdmaErr, fatalErr, isFirst, isLast, false);
              }
            } else if (cont) {
              resetErrAmsdu();
              contPoisoned = true;
            } else if (contCount > 0u || contPoisoned) {
              resetErrAmsdu();
              if (allowNonEth) ++dp.st.errDstCoalesceDrop;
              contCount = 0u;
              contFirst = false;
              contPoisoned = false;
            } else {
              resetErrAmsdu();
            }
            if (httRefillReturn(*rx, cookie, bus)) ++dp.st.errDstBufRecycled;
            else ++dp.st.excBufOther;
          }
          pushLinkReturn(release, curLo, curHi);
          --releaseFree;
          ++dp.st.excLinksReturned;
          curLo = nextLo;
          curHi = nextHi;
        }
        if ((contCount > 0u || contPoisoned) && allowNonEth) ++dp.st.errDstCoalesceDrop;
      } else {
        const uint64_t bus = addrOf(e);
        const uint32_t cookie = cookieOf(e);
        if (cookie + 1 < kRxRefillEntries && bus == rx->refillBus[cookie]) {
          if (rx->refillVa[cookie]) {
            const uint8_t *va = rx->refillVa[cookie];
            const uint32_t info5 = get16(va + kRxDescInfo5);
            const bool isFirst = (info5 & kRxDescFirstMsdu) != 0;
            const bool isLast = (info5 & kRxDescLastMsdu) != 0;
            maybeDeliver(va, rxdmaPush, rxdmaErr, fatalErr, isFirst, isLast, !isFirst && !isLast);
          }
          if (httRefillReturn(*rx, cookie, bus)) ++dp.st.errDstBufRecycled;
        } else if (bus) {
          ++dp.st.errDstForeign;
        }
      }
    }
    if (release.ours != releaseStart) {
      mb();
      write(dp, io, release.r2, release.ours * release.words);
    }
    if (moved) {
      dmaMb();
      httdetail::store(errors.tail, errors.ours * errors.entryWords);
    }
  }
  // ---- released receive buffers (ring 3, this chip's host's receive error ring)
  {
    CeRing &r = dp.rel3;
    const uint32_t available = pending(r);
    const uint32_t budget = available < kDpRxBudget ? available : kDpRxBudget;
    bool moved = false;
    for (uint32_t i = 0; i < budget; ++i) {
      const uint8_t *e = r.va + r.ours * r.words * 4;
      const uint32_t cookie = cookieOf(e);
      r.ours = (r.ours + 1) % r.entries;
      moved = true;
      ++seen;
      ++dp.st.relEntries;
      HttRx *rx = dp.rx;
      const bool ours = rx && cookie + 1 < kRxRefillEntries && addrOf(e) == rx->refillBus[cookie];
      // why it was released: info0 (word 2) the source (2:0), the receive DMA's push reason (18:17) and error (23:19), the
      // reorder unit's push reason (25:24) and error (30:26)
      const uint32_t info0 = get32(e + 8);
      DpRelRecord rec;
      rec.source = info0 & kDpRelSrcMask;
      rec.rxdmaPush = (info0 >> 17) & 0x3u;
      rec.rxdmaError = (info0 >> 19) & 0x1fu;
      rec.reoPush = (info0 >> 24) & 0x3u;
      rec.reoError = (info0 >> 26) & 0x1fu;
      ++dp.st.relBySource[rec.source];
      if (rec.source == kDpRelSrcRxdma) ++dp.st.relRxdmaError[rec.rxdmaError];
      if (rec.source == kDpRelSrcReo) ++dp.st.relReoError[rec.reoError];
      if (ours && rx->refillVa[cookie]) {
        const uint8_t *va = rx->refillVa[cookie];
        rec.descRead = true;
        if (rec.source == kDpRelSrcRxdma) countGroupMissed(dp, va, rec.rxdmaPush, rec.rxdmaError);
        rec.info13 = get32(va + kRxDescInfo13);
        rec.length = get32(va + kRxDescInfo10) & kRxDescMsduLenMask;
        const uint32_t pad = (get16(va + kRxDescInfo5) >> kRxDescL3PadShift) & kRxDescL3PadMask;
        const uint8_t *frame = va + kRxDescBytes + pad;
        if (rec.length >= 14 && kRxDescBytes + pad + 14 <= kRxBufferBytes) {
          rec.groupAddressed = (frame[0] & 1) != 0;
          rec.etherType = uint32_t(frame[12]) << 8 | frame[13];
        }
        if (rec.groupAddressed || (rec.info13 & kRxDescMcbc)) ++dp.st.relGroup;
        else ++dp.st.relUnicast;
      }
      if (dp.st.relRecorded < kDpRelRecords) dp.st.rel[dp.st.relRecorded++] = rec;
      // The reorder unit releases a frame for which it has no queue (push reason 0, error 0: the queue descriptor's address is
      // zero) — this chip's group-addressed frames when they are not routed to the non-QoS queue (boot 10g: every ARP and
      // IPv4 broadcast of the access point came this way, decrypted, with no error bit). This chip's host passes such a frame
      // up after the same checks as any other; so does this one.
      if (ours && rec.source == kDpRelSrcReo && rec.reoPush == 0 && rec.reoError == kDpReoErrQueueAddrZero && rx->refillVa[cookie]) {
        const uint8_t *va = rx->refillVa[cookie];
        const uint32_t info5 = get16(va + kRxDescInfo5);
        if (en0(va, (info5 & kRxDescFirstMsdu) != 0, (info5 & kRxDescLastMsdu) != 0, false, false, nullptr, false))
          ++dp.st.relDelivered;
      } else if (Awdl && ours && allowNonEth && rec.source == kDpRelSrcRxdma && rec.rxdmaPush <= 1u && rx->refillVa[cookie]) {
        // On the AWDL device a peer's data frame (address 2 not the BSSID) is released by the receive DMA with push reason 0
        // (error detected) or 1 (routing), never 2 (flush): a single-buffer one goes to AWDL only.
        const uint8_t *va = rx->refillVa[cookie];
        const uint32_t info5 = get16(va + kRxDescInfo5);
        const bool isFirst = (info5 & kRxDescFirstMsdu) != 0;
        const bool isLast = (info5 & kRxDescLastMsdu) != 0;
        deliverOther(va, isFirst, isLast, !isFirst && !isLast, true, false, deliverEx);
      }
      if (ours && httRefillReturn(*rx, cookie, rx->refillBus[cookie]))
        ++dp.st.relRecycled;
      else
        ++dp.st.relOther;
    }
    if (moved) publishTail(dp, io, r);
  }
  if (dp.rx && dp.rx->returnCount) {
    bool deferred = false;
    httRefillFlush(*dp.rx, &deferred);
    if (deferred) ++dp.st.rxRecycleFull;
  }
  return seen;
}
}  // namespace dpdetail

// One turn: the transmit completions, the received MSDUs (each delivered and its buffer posted again), the release rings'
// buffers posted again, the exception ring passed over. `deliver(kind, frame, length, csumValid)` gets each frame; the frame
// lives in the receive buffer only until deliver returns. Returns how many entries were seen.
template <class Deliver>
inline uint32_t dpPoll(Dp &dp, const ChipIo &io, Deliver deliver)
{
  auto none = [](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) {};
  return dpdetail::poll<false>(dp, io, deliver, none, false);
}

// The same turn while AWDL receives (dpAwdlRx on): `deliverEx(kind, meta, frame, length)` gets en0's frames with their
// metadata (meta.csumValid as dpPoll's csumValid; the caller applies dpAllowEn0Frame) and, with `allowNonEth`, AWDL's frames
// as kDpRxOther; the non-monitor destination ring is drained too.
template <class DeliverEx>
inline uint32_t dpPollEx(Dp &dp, const ChipIo &io, DeliverEx deliverEx, bool allowNonEth)
{
  auto none = [](uint32_t, const uint8_t *, uint32_t, uint32_t) {};
  return dpdetail::poll<true>(dp, io, none, deliverEx, allowNonEth);
}

}  // namespace sm8750wifi
