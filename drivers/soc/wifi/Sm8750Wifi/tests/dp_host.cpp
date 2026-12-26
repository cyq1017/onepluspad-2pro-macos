// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of Sm8750Wifi level 8, the data path (WifiDp.h, the level 8 parts of WifiHtt.h): the rings' registers as the chip
// reads them, the idle link list, the reorder unit's set-up, the receive ring selection message, a received MSDU read out of
// its buffer (an EAPOL frame and an Ethernet one, each delivered and its buffer posted again), the frames that must not be
// delivered (not done, errors, null data, a bad cookie, a link descriptor), the release rings' buffers given back, a frame
// sent (every field of its descriptor) and its completion, and the transmit side's limits.
//   c++ -std=c++20 -Wall -Wextra -Werror -I.. dp_host.cpp -o /tmp/dp_host && /tmp/dp_host
#include "WifiDp.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

using namespace sm8750wifi;
static constexpr uint64_t kMsiAddress = 0x120c01000ull;
static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static void put32(uint8_t *at, uint32_t v)
{
  for (unsigned i = 0; i < 4; ++i) at[i] = uint8_t(v >> (8 * i));
}
static uint32_t get32(const uint8_t *at)
{
  uint32_t v = 0;
  for (unsigned i = 0; i < 4; ++i) v |= uint32_t(at[i]) << (8 * i);
  return v;
}

// The chip's registers: every write kept, a read gives the last value written (or what the test put there).
struct Chip {
  std::map<uint32_t, uint32_t> regs;
  std::vector<std::pair<uint32_t, uint32_t>> writes;
};
static uint32_t chipRead(void *ctx, uint32_t address)
{
  auto &c = *static_cast<Chip *>(ctx);
  auto it = c.regs.find(address);
  return it == c.regs.end() ? 0 : it->second;
}
static void chipWrite(void *ctx, uint32_t address, uint32_t value)
{
  auto &c = *static_cast<Chip *>(ctx);
  c.regs[address] = value;
  c.writes.push_back({address, value});
}
static bool written(const Chip &c, uint32_t address) { return c.regs.count(address) != 0; }

static const uint8_t kOwn[6] = {0x02, 0x50, 0x49, 0x41, 0x4e, 0x04};
static const uint8_t kAp[6] = {0x3c, 0x52, 0xa1, 0x10, 0x20, 0x30};

// A received MSDU as the hardware leaves it: the descriptor's fields in the buffer, the frame after it and its padding.
static void fillRx(HttRx &rx, uint32_t cookie, const std::vector<uint8_t> &frame, uint32_t pad, uint32_t info13 = 0,
                   bool done = true, uint32_t decap = kRxDecapEthernet, uint32_t info11Extra = 0)
{
  uint8_t *va = rx.refillVa[cookie];
  std::memset(va, 0, kRxBufferBytes);
  put32(va + kRxDescInfo14, done ? kRxDescMsduDone : 0);
  put32(va + kRxDescInfo13, info13);
  const uint32_t info5 = (pad & kRxDescL3PadMask) << kRxDescL3PadShift | kRxDescFirstMsdu | kRxDescLastMsdu;
  va[kRxDescInfo5] = uint8_t(info5);
  va[kRxDescInfo5 + 1] = uint8_t(info5 >> 8);
  put32(va + kRxDescInfo10, uint32_t(frame.size()) & kRxDescMsduLenMask);
  put32(va + kRxDescInfo11, (decap << kRxDescDecapShift) | info11Extra);
  std::memcpy(va + kRxDescBytes + pad, frame.data(), frame.size());
}

static void setRxAmsdu(HttRx &rx, uint32_t cookie, uint32_t info7, uint32_t mpduInfo6, bool first, bool last)
{
  uint8_t *va = rx.refillVa[cookie];
  uint32_t info5 = uint32_t(va[kRxDescInfo5] | va[kRxDescInfo5 + 1] << 8);
  info5 &= ~(kRxDescFirstMsdu | kRxDescLastMsdu);
  if (first) info5 |= kRxDescFirstMsdu;
  if (last) info5 |= kRxDescLastMsdu;
  va[kRxDescInfo5] = uint8_t(info5);
  va[kRxDescInfo5 + 1] = uint8_t(info5 >> 8);
  va[kRxDescInfo7] = uint8_t(info7);
  va[kRxDescInfo7 + 1] = uint8_t(info7 >> 8);
  put32(va + kRxDescMpduInfo6, mpduInfo6);
}

// One REO destination entry naming refill buffer `cookie` (its address as the refill ring gave it, or a wrong one).
static void reoEntry(Dp &dp, uint32_t slot, uint64_t bus, uint32_t cookie, uint32_t length, uint32_t msdu = kDpMsduFirst | kDpMsduLast,
                     uint32_t info0 = 0)
{
  uint8_t *e = dp.reo.va + slot * dp.reo.words * 4;
  std::memset(e, 0, dp.reo.words * 4);
  put32(e, uint32_t(bus));
  put32(e + 4, (uint32_t(bus >> 32) & 0xffu) | kDpRbmSw1 << 8 | cookie << 12);
  put32(e + 16, msdu | (length & kDpMsduLenMask) << kDpMsduLenShift);
  put32(e + 28, info0);
}

static std::vector<uint8_t> ethFrame(uint16_t type, uint32_t payload, uint8_t fill)
{
  std::vector<uint8_t> f(14 + payload, fill);
  std::memcpy(f.data(), kOwn, 6);
  std::memcpy(f.data() + 6, kAp, 6);
  f[12] = uint8_t(type >> 8);
  f[13] = uint8_t(type);
  return f;
}

int main()
{
  // ---- the window: one arena, as the kext's (bus addresses above 4 GiB, to see the high bits carried)
  const uint32_t bytes = 32u << 20;
  uint8_t *window = static_cast<uint8_t *>(std::aligned_alloc(1u << 20, bytes));
  Arena arena;
  arenaInit(arena, window, 0x1'2340'0000ull, bytes);
  HttRx rx;
  CHECK(httPlan(rx, arena, true));
  const uint32_t httUsed = arena.used;
  httFill(rx);
  CHECK(rx.rbm == kRxBufRbmSw1);
  for (uint32_t i = 0; i + 1 < kRxRefillEntries; ++i) CHECK(rx.refillVa[i] && rx.refillVa[i] == window + (rx.refillBus[i] - arena.bus));
  Dp dp;
  CHECK(dpPlan(dp, arena, &rx));
  CHECK(kRxRefillEntries == 8192 && kRxMacBufEntries == 4096 && kRxErrDstEntries == 1024);
  CHECK(kDpTclEntries == 512 && kDpTxCompEntries == 1024 && kDpReoEntries == 2048);
  CHECK(kDpReoExcEntries == 128 && kDpRelEntries == 16384 && kDpIdleEntries == 32768 && kDpTxBuffers == 1023);
  CHECK(kDpLinkReturnEntries == 64 && dp.linkReturn.entries == 64 && dp.linkReturn.words == 8);
  CHECK(httUsed == 17264640u && arena.used == 27260928u && arena.used < kDmaWindowBytesL5);
  CHECK(dp.planned && dp.linkDescs == kDpIdleEntries - 1);
  CHECK((dp.linkBus & 127) == 0);
  Chip chip;
  ChipIo io{&chip, chipRead, chipWrite};
  chip.regs[kDpReoMiscCtrl] = 0xffffffffu;   // what is there already: only the fragment and BAR fields change
  chip.regs[kDpReoGenEnable] = 0x1;
  dpProgram(dp, io, kMsiAddress);
  CHECK(dp.programmed);
  // The rings the chip produces into interrupt, with ath12k's thresholds (an entry is eight words; the timer counts 8 us).
  const struct { uint32_t r0, entries, us; } interrupts[] = {
      {kDpReo2Sw1R0, 128, 500}, {kDpWbm2Sw0R0, 256, 1000}, {kDpReo2Sw0R0, 1, 256}, {kDpWbm2Sw0R0 + 3 * kDpWbm2SwR0Stride, 1, 256}};
  for (const auto &want : interrupts) {
    CHECK(chip.regs[want.r0 + kDstRingProducerInt] == (want.us / 8 << 16 | want.entries * 8));
    CHECK(chip.regs[want.r0 + kRingMsiAddrLo] == uint32_t(kMsiAddress));
    CHECK(chip.regs[want.r0 + kRingMsiAddrHi] == (uint32_t(kMsiAddress >> 32) | 1u << 8));
    CHECK(chip.regs[want.r0 + kRingMsiData] == kMsiVectorDp);
  }
  for (const uint32_t r0 : {kDpTcl1R0, kDpIdleLinkR0, kDpSw2Wbm0R0})   // the host's own rings: none, their registers left alone
    CHECK(!written(chip, r0 + kRingMsiAddrLo) && !written(chip, r0 + kRingMsiAddrHi) && !written(chip, r0 + kRingMsiData));

  // ---- the rings' registers
  // the transmit ring (host -> TCL): base, size in words, entry size, no ring identifier, the tail pointer's address
  CHECK(chip.regs[kDpTcl1R0] == uint32_t(dp.tcl.bus));
  CHECK(chip.regs[kDpTcl1R0 + kRingBaseMsb] == (uint32_t(dp.tcl.bus >> 32) | (kDpTclEntries * 8) << kRingBaseMsbSizeShift));
  CHECK(chip.regs[kDpTcl1R0 + kRingId] == 8);
  CHECK(chip.regs[kDpTcl1R0 + kSrcRingTpAddrLo] == uint32_t(dp.tcl.theirsBus));
  CHECK(chip.regs[kDpTcl1R0 + kSrcRingTpAddrHi] == uint32_t(dp.tcl.theirsBus >> 32));
  CHECK(chip.regs[kDpTcl1R0 + kRingMisc] == (kRingMiscEnable | kRingMiscLoopCountDisable));
  // its completions (WBM2SW0, ring 128), the received MSDUs (REO2SW1, ring 1), the exceptions (REO2SW0, ring 0)
  CHECK(chip.regs[kDpWbm2Sw0R0 + kRingId] == (8u | 128u << kRingIdRingIdShift));
  CHECK(chip.regs[kDpWbm2Sw0R0 + kDstRingHpAddrLo] == uint32_t(dp.txComp.theirsBus));
  CHECK(chip.regs[kDpWbm2Sw0R0 + kRingMisc] == kRingMiscEnable);
  CHECK(chip.regs[kDpReo2Sw1R0] == uint32_t(dp.reo.bus));
  CHECK(chip.regs[kDpReo2Sw1R0 + kRingId] == (8u | 1u << kRingIdRingIdShift));
  CHECK(chip.regs[kDpReo2Sw1R0 + kRingBaseMsb] == (uint32_t(dp.reo.bus >> 32) | (kDpReoEntries * 8) << kRingBaseMsbSizeShift));
  CHECK(chip.regs[kDpReo2Sw0R0 + kRingId] == 8u);
  CHECK(chip.regs[kDpReo2Sw0R0 + kDstRingHpAddrLo] == uint32_t(dp.reoExc.theirsBus));
  // the receive error release ring at its stride (WBM2SW3 at +3 * 0x78, ring 131); WBM2SW1 is never touched
  CHECK(chip.regs[kDpWbm2Sw0R0 + 3 * 0x78 + kRingId] == (8u | 131u << kRingIdRingIdShift));
  CHECK(chip.regs[kDpWbm2Sw0R0 + 3 * 0x78 + kRingBaseMsb] == (uint32_t(dp.rel3.bus >> 32) | (kDpRelEntries * 8) << kRingBaseMsbSizeShift));
  for (uint32_t off = 0; off < 0x78; off += 4) CHECK(!written(chip, kDpWbm2Sw0R0 + 0x78 + off));
  CHECK(!written(chip, kDpWbm2Sw0R2 + 8) && !written(chip, kDpWbm2Sw0R2 + 12));
  CHECK(written(chip, kDpWbm2Sw0R2 + 3 * 8) && written(chip, kDpWbm2Sw0R2 + 3 * 8 + 4));
  // every ring's pointers in host memory are distinct
  const volatile uint32_t *ptrs[] = {dp.tcl.theirs, dp.txComp.theirs, dp.reo.theirs, dp.reoExc.theirs, dp.rel3.theirs,
                                     dp.idle.theirs, dp.linkReturn.theirs};
  for (unsigned i = 0; i < 7; ++i)
    for (unsigned k = i + 1; k < 7; ++k) CHECK(ptrs[i] != ptrs[k]);
  // SW2WBM0 link-descriptor return ring: source ring, 8-word entries, tail pointer address programmed
  CHECK(kDpSw2Wbm0R0 == 0x00a3437cu && kDpSw2Wbm0R2 == 0x00a37010u);
  CHECK(chip.regs[kDpSw2Wbm0R0] == uint32_t(dp.linkReturn.bus));
  CHECK(chip.regs[kDpSw2Wbm0R0 + kRingBaseMsb] ==
        (uint32_t(dp.linkReturn.bus >> 32) | (kDpLinkReturnEntries * 8) << kRingBaseMsbSizeShift));
  CHECK(chip.regs[kDpSw2Wbm0R0 + kRingId] == 8);
  CHECK(chip.regs[kDpSw2Wbm0R0 + kSrcRingTpAddrLo] == uint32_t(dp.linkReturn.theirsBus));
  CHECK(chip.regs[kDpSw2Wbm0R0 + kSrcRingTpAddrHi] == uint32_t(dp.linkReturn.theirsBus >> 32));
  CHECK(chip.regs[kDpSw2Wbm0R0 + kRingMisc] == (kRingMiscEnable | kRingMiscLoopCountDisable));
  CHECK(chip.regs[kDpSw2Wbm0R2] == 0);
  // the idle link ring: no ring identifier check, no tail address, every link descriptor in it, its head after the last one
  CHECK(chip.regs[kDpIdleLinkR0 + kRingBaseMsb] == (uint32_t(dp.idle.bus >> 32) | (kDpIdleEntries * 2) << kRingBaseMsbSizeShift));
  CHECK(chip.regs[kDpIdleLinkR0 + kRingMisc] == (kRingMiscEnable | kRingMiscLoopCountDisable | kRingMiscNoRingId));
  CHECK(!written(chip, kDpIdleLinkR0 + kSrcRingTpAddrLo) && !written(chip, kDpIdleLinkR0 + kSrcRingTpAddrHi));
  CHECK(chip.regs[kDpIdleLinkR0 + kRingId] == 2);
  CHECK(chip.regs[kDpIdleLinkR2] == dp.linkDescs * 2);
  for (uint32_t i : {0u, 1u, 500u, dp.linkDescs - 1}) {
    const uint8_t *e = dp.idle.va + i * 8;
    const uint64_t bus = dp.linkBus + uint64_t(i) * kDpLinkDescBytes;
    CHECK(get32(e) == uint32_t(bus));
    CHECK(get32(e + 4) == ((uint32_t(bus >> 32) & 0xffu) | 1u << 8 | i << 12));
  }
  // the reorder unit: aging on (and what was set kept), fragments and BARs to REO2SW0, the thresholds, the hash all to SW1
  CHECK(chip.regs[kDpReoGenEnable] == (0x1u | kDpReoGenAgingList | kDpReoGenAgingFlush));
  CHECK(chip.regs[kDpReoMiscCtrl] == (0xffffffffu & ~(kDpReoMiscFragMask | kDpReoMiscBarMask)));
  CHECK(chip.regs[kDpReoAgingIx0] == 100000 && chip.regs[kDpReoAgingIx0 + 12] == 40000);
  CHECK(chip.regs[kDpReoDestIx2] == 0x11111111u && chip.regs[kDpReoDestIx3] == 0x11111111u);
  CHECK(!dpCookieConversionOn(dp));
  // the idle ring's head is written after its entries: the last write to it
  {
    size_t lastEntryWrite = 0, headWrite = 0;
    for (size_t i = 0; i < chip.writes.size(); ++i) {
      if (chip.writes[i].first == kDpIdleLinkR0 + kRingMisc) lastEntryWrite = i;
      if (chip.writes[i].first == kDpIdleLinkR2 && chip.writes[i].second) headWrite = i;
    }
    CHECK(headWrite > lastEntryWrite);
  }

  // ---- the receive ring selection for radio buffer ring 1 (the radio field 2)
  {
    uint8_t m[128] = {};
    CHECK(httBuildRxSelection(m, 8, 0) == 0);
    CHECK(httBuildRxSelection(m, sizeof m, 1) == 72);
    CHECK(get32(m) == (0x0cu | 2u << 8 | 0u << 16 | 1u << 26 | 1u << 28));
    CHECK(get32(m + 4) == 2048);
    CHECK(get32(m + 8) == 0 && get32(m + 12) == 0);
    CHECK(get32(m + 16) == 1u << 24);
    CHECK(get32(m + 20) == (1u << 18 | 1u << 21 | 1u << 24));
    CHECK(get32(m + 24) == 0xdu);
    CHECK(get32(m + 28) == (392u | 264u << 16));
    CHECK(get32(m + 32) == 140u << 16);
    CHECK(get32(m + 36) == 0);
    for (unsigned i = 10; i < 18; ++i) CHECK(get32(m + 4 * i) == 0);
  }

  // ---- the receive side: the firmware has taken 20 buffers out of the refill ring (its tail), so 20 slots are free again
  HttRing &refill = rx.ring[kHttRefill];
  refill.announced = true;
  *refill.tail = 20 * refill.entryWords;
  CHECK(httRefillFree(rx) == 20);
  const uint32_t refillBefore = refill.ours;
  std::vector<uint8_t> eapol = ethFrame(kEtherTypeEapol, 99 - 14, 0x5a);
  eapol[14] = 2;   // EAPOL version 2, type 3 (Key)
  eapol[15] = 3;
  std::vector<uint8_t> ip = ethFrame(0x0800, 300, 0x11);
  fillRx(rx, 5, eapol, 2);
  fillRx(rx, 6, ip, 0);
  reoEntry(dp, 0, rx.refillBus[5], 5, uint32_t(eapol.size()));
  reoEntry(dp, 1, rx.refillBus[6], 6, uint32_t(ip.size()));
  *dp.reo.theirs = 2 * dp.reo.words;
  struct Got {
    uint32_t kind, length, csumValid;
    std::vector<uint8_t> bytes;
  };
  std::vector<Got> got;
  const uint32_t postedBefore = rx.refillPosted;
  auto deliver = [&](uint32_t kind, const uint8_t *frame, uint32_t length, uint32_t csumValid) {
    got.push_back({kind, length, csumValid, std::vector<uint8_t>(frame, frame + length)});
  };
  CHECK(dpPoll(dp, io, [&](uint32_t kind, const uint8_t *frame, uint32_t length, uint32_t csumValid) {
    CHECK(rx.refillPosted == postedBefore && *refill.head == refillBefore * refill.entryWords);
    deliver(kind, frame, length, csumValid);
  }) == 2);
  CHECK(got.size() == 2);
  CHECK(got[0].kind == kDpRxEapol && got[0].length == 99 && got[0].bytes == eapol);
  CHECK(got[1].kind == kDpRxEthernet && got[1].length == ip.size() && got[1].bytes == ip);
  CHECK(dp.st.rxEapol == 1 && dp.st.rxFrames == 2 && dp.st.lastEapolLength == 99 && dp.st.rxRecycled == 2);
  CHECK(chip.regs[kDpReo2Sw1R2 + 4] == 2 * 8);          // our tail, in words
  CHECK(refill.ours == (refillBefore + 2) % refill.entries);
  CHECK(*refill.head == refill.ours * refill.entryWords);
  // the posted entries name the same buffers with the same cookies and software ring 1
  {
    const uint8_t *e = refill.va + refillBefore * refill.entryWords * 4;
    CHECK(get32(e) == uint32_t(rx.refillBus[5]));
    CHECK(((get32(e + 4) >> kRxBufRbmShift) & 0xf) == kDpRbmSw1);
    CHECK(((get32(e + 4) >> kRxBufCookieShift) & kRxBufCookieMask) == 5);
  }
  // the frames that are not delivered, each counted, each buffer (but the unknown one) posted again
  got.clear();
  fillRx(rx, 7, ip, 0, 0, false);                       // not done
  fillRx(rx, 8, ip, 0, 1u << 31);                       // an FCS error
  fillRx(rx, 9, ip, 0, kRxDescNullData);                // null data
  fillRx(rx, 10, ip, 0, 0, true, kRxDecapNativeWifi);   // not Ethernet
  reoEntry(dp, 2, rx.refillBus[7], 7, 300);
  reoEntry(dp, 3, rx.refillBus[8], 8, 300);
  reoEntry(dp, 4, rx.refillBus[9], 9, 300);
  reoEntry(dp, 5, rx.refillBus[10], 10, 300);
  reoEntry(dp, 6, rx.refillBus[11] + 4096, 11, 300);    // an address that is not the cookie's
  reoEntry(dp, 7, rx.refillBus[12], 12, 300, kDpMsduFirst | kDpMsduContinuation);
  reoEntry(dp, 8, rx.refillBus[17], 17, 300, kDpMsduLast);  // trailing continuation buffer must also be dropped
  reoEntry(dp, 9, dp.linkBus, 0, 0, 0, kDpReoBufTypeLinkDesc);
  *dp.reo.theirs = 10 * dp.reo.words;
  fillRx(rx, 12, ip, 0);
  fillRx(rx, 17, ip, 0);
  CHECK(dpPoll(dp, io, deliver) == 8);
  CHECK(got.empty());
  CHECK(dp.st.rxNotDone == 1 && dp.st.rxErrors == 1 && dp.st.lastErrors == 1u << 31 && dp.st.rxNullData == 1);
  CHECK(dp.st.rxNotEthernet == 1 && dp.st.rxBadCookie == 1 && dp.st.rxMulti == 2 && dp.st.rxLinkDesc == 1);
  CHECK(dp.st.rxRecycled == 2 + 6 && !dp.rxInContinuation);
  // the refill ring full: a buffer that comes back while there is no room is counted
  *refill.tail = refill.ours * refill.entryWords;       // the firmware has taken everything up to our head: all free
  CHECK(httRefillFree(rx) == refill.entries - 1);
  // the reorder ring wraps: the last entry and entry 0 read in one turn
  {
    got.clear();
    dp.reo.ours = kDpReoEntries - 1;
    fillRx(rx, 14, ip, 0);
    fillRx(rx, 15, eapol, 0);
    reoEntry(dp, kDpReoEntries - 1, rx.refillBus[14], 14, uint32_t(ip.size()));
    reoEntry(dp, 0, rx.refillBus[15], 15, uint32_t(eapol.size()));
    *dp.reo.theirs = 1 * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 2);
    CHECK(got.size() == 2 && got[0].kind == kDpRxEthernet && got[1].kind == kDpRxEapol && dp.st.rxEapol == 2);
    CHECK(dp.reo.ours == 1 && chip.regs[kDpReo2Sw1R2 + 4] == 8);
  }
  // no room in the refill ring: the buffer is retained and published once firmware advances tail
  {
    *refill.tail = ((refill.ours + 1) % refill.entries) * refill.entryWords;   // the firmware has taken nothing new
    CHECK(httRefillFree(rx) == 0);
    fillRx(rx, 16, ip, 0);
    reoEntry(dp, 1, rx.refillBus[16], 16, uint32_t(ip.size()));
    *dp.reo.theirs = 2 * dp.reo.words;
    const uint32_t full = dp.st.rxRecycleFull, posted = rx.refillPosted;
    CHECK(dpPoll(dp, io, deliver) == 1);
    CHECK(dp.st.rxRecycleFull == full + 1 && rx.returnCount == 1 && rx.held[16] && rx.refillPosted == posted);
    CHECK(!httRefillReturn(rx, 16, rx.refillBus[16]));
    *refill.tail = refill.ours * refill.entryWords;
    CHECK(dpPoll(dp, io, deliver) == 0 && rx.refillPosted == posted + 1 && !rx.returnCount && !rx.held[16]);
  }

  // ---- the release rings: a receive buffer back on WBM2SW3 is posted again; an unknown one is only counted
  {
    uint8_t *e = dp.rel3.va;
    put32(e, uint32_t(rx.refillBus[13]));
    put32(e + 4, (uint32_t(rx.refillBus[13] >> 32) & 0xffu) | kDpRbmSw1 << 8 | 13u << 12);
    put32(e + 8, kDpRelSrcRxdma | 4u << 19);   // released by the receive DMA, its error 4
    std::vector<uint8_t> group = ethFrame(0x0806, 50, 0x22);
    group[0] = 0xff;                          // a broadcast
    fillRx(rx, 13, group, 0, 1u << 28 | kRxDescMcbc);
    put32(e + 32, 0x12345678);   // the next entry: not a buffer of ours
    put32(e + 36, 0xffu << 12);
    put32(e + 40, kDpRelSrcReo | 1u << 24 | 7u << 26);
    *dp.rel3.theirs = 2 * dp.rel3.words;
    const uint32_t before = dp.st.rxRecycled;
    CHECK(dpPoll(dp, io, deliver) == 2);
    CHECK(dp.st.relEntries == 2 && dp.st.relRecycled == 1 && dp.st.relOther == 1 && dp.st.rxRecycled == before);
    // why: by source and code, and the first one read out of its buffer
    CHECK(dp.st.relBySource[kDpRelSrcRxdma] == 1 && dp.st.relRxdmaError[4] == 1 && dp.st.relBySource[kDpRelSrcReo] == 1 &&
          dp.st.relReoError[7] == 1 && dp.st.relGroup == 1 && dp.st.relUnicast == 0 && dp.st.relRecorded == 2);
    CHECK(dp.st.rel[0].descRead && dp.st.rel[0].groupAddressed && dp.st.rel[0].etherType == 0x0806 &&
          (dp.st.rel[0].info13 & (1u << 28)) && dp.st.rel[0].length == group.size());
    CHECK(!dp.st.rel[1].descRead && dp.st.rel[1].reoPush == 1 && dp.st.rel[1].reoError == 7);
    // boot 10g: a group frame the reorder unit released for want of a queue (push 0, error 0), decrypted and whole, is
    // delivered; one with a descriptor error is not
    got.clear();
    std::vector<uint8_t> arp = ethFrame(0x0806, 46, 0x33);
    arp[0] = 0xff;
    fillRx(rx, 20, arp, 2, kRxDescMcbc);
    fillRx(rx, 21, arp, 0, kRxDescMcbc | 1u << 29);
    uint8_t *f = dp.rel3.va + 2 * 32;
    put32(f, uint32_t(rx.refillBus[20]));
    put32(f + 4, (uint32_t(rx.refillBus[20] >> 32) & 0xffu) | kDpRbmSw1 << 8 | 20u << 12);
    put32(f + 8, kDpRelSrcReo);
    put32(f + 32, uint32_t(rx.refillBus[21]));
    put32(f + 36, (uint32_t(rx.refillBus[21] >> 32) & 0xffu) | kDpRbmSw1 << 8 | 21u << 12);
    put32(f + 40, kDpRelSrcReo);
    *dp.rel3.theirs = 4 * dp.rel3.words;
    const uint32_t frames = dp.st.rxFrames;
    CHECK(dpPoll(dp, io, deliver) == 2);
    CHECK(got.size() == 1 && got[0].kind == kDpRxEthernet && got[0].bytes == arp);
    CHECK(dp.st.relDelivered == 1 && dp.st.rxFrames == frames + 1 && dp.st.relRecycled == 3);
    CHECK(chip.regs[kDpWbm2Sw0R2 + 3 * 8 + 4] == 4 * 8);
  }
  // ---- the exception ring: counted, its push reason and error kept, passed over
  {
    uint8_t *e = dp.reoExc.va;
    put32(e + 28, 1u << kDpReoPushShift | 5u << kDpReoErrShift);
    *dp.reoExc.theirs = dp.reoExc.words;
    CHECK(dpPoll(dp, io, deliver) == 1);
    CHECK(dp.st.excEntries == 1 && dp.st.lastPushReason == 1 && dp.st.lastErrorCode == 5);
    CHECK(chip.regs[kDpReo2Sw0R2 + 4] == 8);
  }
  // ---- 2026-11-20 (WIFI-RX-STALL.md): an exception naming one of our MSDU link descriptors gives its receive buffers back
  {
    const uint32_t index = 7;
    uint8_t *link = dp.linkVa + index * kDpLinkDescBytes;
    std::memset(link, 0, kDpLinkDescBytes);
    for (uint32_t m = 0; m < 2; ++m) {
      const uint32_t cookie = 30 + m;
      uint8_t *info = link + kDpLinkMsduAt + m * kDpLinkMsduBytes;
      put32(info, uint32_t(rx.refillBus[cookie]));
      put32(info + 4, (uint32_t(rx.refillBus[cookie] >> 32) & 0xffu) | kDpRbmSw1 << 8 | cookie << 12);
    }
    uint8_t *e = dp.reoExc.va + 1 * dp.reoExc.words * 4;
    const uint64_t bus = dp.linkBus + index * kDpLinkDescBytes;
    put32(e, uint32_t(bus));
    put32(e + 4, (uint32_t(bus >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | index << 12);
    put32(e + 28, kDpReoBufTypeLinkDesc | 2u << kDpReoPushShift);
    uint8_t *f = dp.reoExc.va + 2 * dp.reoExc.words * 4;   // a foreign link descriptor: counted, nothing taken back
    put32(f, 0x1000);
    put32(f + 4, 900u << 12);
    put32(f + 28, kDpReoBufTypeLinkDesc);
    uint8_t *g = dp.reoExc.va + 3 * dp.reoExc.words * 4;   // an MSDU buffer itself
    put32(g, uint32_t(rx.refillBus[33]));
    put32(g + 4, (uint32_t(rx.refillBus[33] >> 32) & 0xffu) | kDpRbmSw1 << 8 | 33u << 12);
    put32(g + 28, 0);
    uint8_t *badRbm = dp.reoExc.va + 4 * dp.reoExc.words * 4;   // matching address/cookie but wrong RBM: treated as foreign
    put32(badRbm, uint32_t(bus));
    put32(badRbm + 4, (uint32_t(bus >> 32) & 0xffu) | kDpRbmSw1 << 8 | index << 12);
    put32(badRbm + 28, kDpReoBufTypeLinkDesc);
    std::memset(dp.linkReturn.va, 0xff, dp.linkReturn.words * 4);
    *dp.reoExc.theirs = 5 * dp.reoExc.words;
    const uint32_t posted = rx.refillPosted;
    CHECK(dpPoll(dp, io, deliver) == 4);
    CHECK(dp.st.excEntries == 5 && dp.st.excLinks == 1 && dp.st.excLinkForeign == 2);
    CHECK(dp.st.excLinksReturned == 1 && dp.st.excLinkReturnFull == 0);
    CHECK(dp.st.excBufRecycled == 3 && rx.refillPosted == posted + 3);
    CHECK(dp.linkReturn.ours == 1 && chip.regs[kDpSw2Wbm0R2] == 8);
    CHECK(get32(dp.linkReturn.va + 0) == uint32_t(bus));
    CHECK(get32(dp.linkReturn.va + 4) == ((uint32_t(bus >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | index << 12));
    CHECK(get32(dp.linkReturn.va + 8) == 0x44u);
    for (uint32_t w = 3; w < dp.linkReturn.words; ++w) CHECK(get32(dp.linkReturn.va + w * 4) == 0);

    // SW2WBM0 full-ring backpressure: leave the owned exception unconsumed without spinning dpTrafficPending, then drain once
    // WBM advances the tail.
    const uint32_t index2 = 8;
    uint8_t *link2 = dp.linkVa + index2 * kDpLinkDescBytes;
    std::memset(link2, 0, kDpLinkDescBytes);
    uint8_t *info2 = link2 + kDpLinkMsduAt;
    put32(info2, uint32_t(rx.refillBus[34]));
    put32(info2 + 4, (uint32_t(rx.refillBus[34] >> 32) & 0xffu) | kDpRbmSw1 << 8 | 34u << 12);
    const uint64_t bus2 = dp.linkBus + index2 * kDpLinkDescBytes;
    uint8_t *h = dp.reoExc.va + 5 * dp.reoExc.words * 4;
    put32(h, uint32_t(bus2));
    put32(h + 4, (uint32_t(bus2 >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | index2 << 12);
    put32(h + 28, kDpReoBufTypeLinkDesc | 3u << kDpReoPushShift | 9u << kDpReoErrShift);
    dp.linkReturn.ours = dp.linkReturn.entries - 1;
    *dp.linkReturn.theirs = 0;
    uint8_t *slotLast = dp.linkReturn.va + dp.linkReturn.ours * dp.linkReturn.words * 4;
    std::memset(slotLast, 0xff, dp.linkReturn.words * 4);
    *dp.reoExc.theirs = 6 * dp.reoExc.words;
    const uint32_t postedFull = rx.refillPosted;
    const uint32_t excEntriesBefore = dp.st.excEntries;
    CHECK(!dpTrafficPending(dp) && dpWaitsForRoom(dp));   // nothing for a turn now, but no interrupt will say when there is
    CHECK(dpPoll(dp, io, deliver) == 0);
    CHECK(dp.reoExc.ours == 5 && dp.st.excEntries == excEntriesBefore && dp.st.excLinkReturnFull == 1);
    CHECK(dp.st.excLinksReturned == 1 && rx.refillPosted == postedFull);
    // Non-link exceptions stay actionable in dpTrafficPending even when SW2WBM0 is full.
    put32(h + 28, 0);
    CHECK(dpTrafficPending(dp));
    put32(h + 28, kDpReoBufTypeLinkDesc | 3u << kDpReoPushShift | 9u << kDpReoErrShift);
    CHECK(!dpTrafficPending(dp));
    // WBM frees one slot: dpTrafficPending wakes and dpPoll recycles the buffer + returns link2 cleanly.
    *dp.linkReturn.theirs = dp.linkReturn.words;
    CHECK(dpTrafficPending(dp));
    CHECK(dpPoll(dp, io, deliver) == 1);
    CHECK(!dpTrafficPending(dp) && !dpWaitsForRoom(dp) && dp.reoExc.ours == 6 && dp.st.excEntries == excEntriesBefore + 1);
    CHECK(dp.st.excLinks == 2 && dp.st.excLinksReturned == 2 && rx.refillPosted == postedFull + 1);
    CHECK(dp.linkReturn.ours == 0 && chip.regs[kDpSw2Wbm0R2] == 0);
    CHECK(get32(slotLast + 0) == uint32_t(bus2));
    CHECK(get32(slotLast + 4) == ((uint32_t(bus2 >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | index2 << 12));
    CHECK(get32(slotLast + 8) == 0x44u);
    for (uint32_t w = 3; w < dp.linkReturn.words; ++w) CHECK(get32(slotLast + w * 4) == 0);
    *dp.linkReturn.theirs = 0;
  }

  // ---- REO2SW0 multi-link chain with sparse MSDU slots and multi-slot SW2WBM0 backpressure
  {
    const uint32_t idxA = 10, idxB = 11;
    uint8_t *linkA = dp.linkVa + idxA * kDpLinkDescBytes;
    uint8_t *linkB = dp.linkVa + idxB * kDpLinkDescBytes;
    std::memset(linkA, 0, kDpLinkDescBytes);
    std::memset(linkB, 0, kDpLinkDescBytes);
    auto fillMsdu = [&](uint8_t *link, uint32_t slot, uint32_t cookie) {
      uint8_t *info = link + kDpLinkMsduAt + slot * kDpLinkMsduBytes;
      put32(info, uint32_t(rx.refillBus[cookie]));
      put32(info + 4, (uint32_t(rx.refillBus[cookie] >> 32) & 0xffu) | kDpRbmSw1 << 8 | cookie << 12);
    };
    fillMsdu(linkA, 0, 40);
    // slot 1 intentionally empty (zero address) to verify sparse-slot scanning continues to slot 2
    fillMsdu(linkA, 2, 41);
    const uint64_t busA = dp.linkBus + idxA * kDpLinkDescBytes;
    const uint64_t busB = dp.linkBus + idxB * kDpLinkDescBytes;
    put32(linkA + kDpLinkNextAt + 0, uint32_t(busB));
    put32(linkA + kDpLinkNextAt + 4, (uint32_t(busB >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | idxB << 12);
    fillMsdu(linkB, 0, 42);

    uint8_t *e = dp.reoExc.va + dp.reoExc.ours * dp.reoExc.words * 4;
    put32(e + 0, uint32_t(busA));
    put32(e + 4, (uint32_t(busA >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | idxA << 12);
    put32(e + 28, kDpReoBufTypeLinkDesc | 2u << kDpReoPushShift | 7u << kDpReoErrShift);

    // Only 1 SW2WBM0 slot free for a 2-link chain: defer without spinning dpTrafficPending.
    const uint32_t excOursBefore = dp.reoExc.ours;
    const uint32_t excEntriesBefore = dp.st.excEntries;
    const uint32_t excLinksBefore = dp.st.excLinks;
    const uint32_t excRetBefore = dp.st.excLinksReturned;
    const uint32_t excFullBefore = dp.st.excLinkReturnFull;
    const uint32_t excBufBefore = dp.st.excBufRecycled;
    const uint32_t postedBefore = rx.refillPosted;
    dp.linkReturn.ours = dp.linkReturn.entries - 2;
    *dp.linkReturn.theirs = 0;
    const uint32_t retStart = dp.linkReturn.ours;
    *dp.reoExc.theirs = ((excOursBefore + 1) % dp.reoExc.entries) * dp.reoExc.words;
    CHECK(!dpTrafficPending(dp) && dpWaitsForRoom(dp));
    CHECK(dpPoll(dp, io, deliver) == 0);
    CHECK(dp.reoExc.ours == excOursBefore && dp.st.excEntries == excEntriesBefore);
    CHECK(dp.st.excLinkReturnFull == excFullBefore + 1 && dp.st.excLinksReturned == excRetBefore);
    CHECK(dp.st.excBufRecycled == excBufBefore && rx.refillPosted == postedBefore);

    // Advance WBM tail so 2 slots are free: both descriptors and all 3 RX buffers drain cleanly.
    *dp.linkReturn.theirs = dp.linkReturn.words;
    CHECK(dpTrafficPending(dp));
    CHECK(dpPoll(dp, io, deliver) == 1);
    CHECK(!dpTrafficPending(dp) && !dpWaitsForRoom(dp));
    CHECK(dp.reoExc.ours == (excOursBefore + 1) % dp.reoExc.entries);
    CHECK(dp.st.excEntries == excEntriesBefore + 1);
    CHECK(dp.st.excLinks == excLinksBefore + 2 && dp.st.excLinksReturned == excRetBefore + 2);
    CHECK(dp.st.excBufRecycled == excBufBefore + 3 && rx.refillPosted == postedBefore + 3);
    const uint8_t *cmdA = dp.linkReturn.va + retStart * dp.linkReturn.words * 4;
    const uint8_t *cmdB = dp.linkReturn.va + ((retStart + 1) % dp.linkReturn.entries) * dp.linkReturn.words * 4;
    CHECK(get32(cmdA + 0) == uint32_t(busA));
    CHECK(get32(cmdA + 4) == ((uint32_t(busA >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | idxA << 12));
    CHECK(get32(cmdB + 0) == uint32_t(busB));
    CHECK(get32(cmdB + 4) == ((uint32_t(busB >> 32) & 0xffu) | kDpRbmIdleDescDev0 << 8 | idxB << 12));
    *dp.linkReturn.theirs = 0;
  }

  // ---- the peer map's search entry (the second and third forms) and the first form's none
  {
    HttRx h;
    uint8_t m[16] = {};
    put32(m, kHttT2hPeerMap2 | 1u << 8 | 2u << 16);
    put32(m + 4, uint32_t(kAp[0] | kAp[1] << 8 | kAp[2] << 16 | uint32_t(kAp[3]) << 24));
    put32(m + 8, uint32_t(kAp[4] | kAp[5] << 8) | 58u << 16);
    put32(m + 12, 0x0123);
    httReceive(h, m, 16);
    const HttPeerMap *p = httPeerMapOf(h, 1, kAp);
    CHECK(p && p->hasSearch && p->hwPeerId == 58 && p->astHash == 0x123 && p->peerId == 2);
    put32(m, kHttT2hPeerMap3 | 1u << 8 | 3u << 16);
    put32(m + 12, 61u | 0x0456u << 16);
    httReceive(h, m, 16);
    p = httPeerMapOf(h, 1, kAp);
    CHECK(p && p->hasSearch && p->hwPeerId == 61 && p->astHash == 0x456 && p->peerId == 3);
    put32(m, kHttT2hPeerMap | 1u << 8 | 4u << 16);
    httReceive(h, m, 12);
    p = httPeerMapOf(h, 1, kAp);
    CHECK(p && !p->hasSearch && p->peerId == 4);
  }

  // ---- RX checksum offload classification (ath12k/wifi7/dp_rx.c:329-334 & hal_qcc2072.c:349-359)
  {
    const uint32_t v4Tcp = kRxDescIpv4 | kRxDescTcp | kRxDescIpFixedHdrValid | kRxDescTcpUdpHdrValid;
    const uint32_t v4Udp = kRxDescIpv4 | kRxDescUdp | kRxDescIpFixedHdrValid | kRxDescTcpUdpHdrValid;
    const uint32_t v6Tcp = kRxDescIpv6 | kRxDescTcp | kRxDescIpFixedHdrValid | kRxDescTcpUdpHdrValid;
    const uint32_t v6Udp = kRxDescIpv6 | kRxDescUdp | kRxDescIpFixedHdrValid | kRxDescTcpUdpHdrValid;
    CHECK(dpRxCksumValid(v4Tcp, 0) == (SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_TCP4));
    CHECK(dpRxCksumValid(v4Udp, 0) == (SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_UDP4));
    CHECK(dpRxCksumValid(v6Tcp, 0) == SM8750_WIFI_CSUM_TCP6);
    CHECK(dpRxCksumValid(v6Udp, 0) == SM8750_WIFI_CSUM_UDP6);
    CHECK(dpRxCksumValid(kRxDescIpv4 | kRxDescIpFixedHdrValid, 0) == SM8750_WIFI_CSUM_IP4);
    CHECK(dpRxCksumValid(kRxDescIpv6 | kRxDescIpFixedHdrValid, 0) == 0);
    // Either IP or L4 failure clears offload for the entire packet.
    CHECK(dpRxCksumValid(v4Tcp, kRxDescIpCksumFail) == 0);
    CHECK(dpRxCksumValid(v4Tcp, kRxDescTcpUdpCksumFail) == 0);
    CHECK(dpRxCksumValid(v6Tcp, kRxDescTcpUdpCksumFail) == 0);
    // Fragmented, extension header, missing fixed IP header, or contradictory v4+v6 / tcp+udp clear offload.
    CHECK(dpRxCksumValid(v4Tcp | kRxDescIpFrag, 0) == 0);
    CHECK(dpRxCksumValid(v6Tcp | kRxDescIpExtnHdrValid, 0) == 0);
    CHECK(dpRxCksumValid(v4Tcp & ~kRxDescIpFixedHdrValid, 0) == 0);
    CHECK(dpRxCksumValid(v4Tcp | kRxDescIpv6, 0) == 0);
    CHECK(dpRxCksumValid(v4Tcp | kRxDescUdp, 0) == SM8750_WIFI_CSUM_IP4);
    // End-to-end delivery: valid IPv4 TCP carries offload bits; EAPOL never carries checksum offload.
    got.clear();
    const uint32_t slot0 = dp.reo.ours, slot1 = (slot0 + 1) % dp.reo.entries;
    fillRx(rx, 40, ip, 0, 0, true, kRxDecapEthernet, v4Tcp);
    fillRx(rx, 41, eapol, 0, 0, true, kRxDecapEthernet, v4Tcp);
    reoEntry(dp, slot0, rx.refillBus[40], 40, uint32_t(ip.size()));
    reoEntry(dp, slot1, rx.refillBus[41], 41, uint32_t(eapol.size()));
    *dp.reo.theirs = ((slot1 + 1) % dp.reo.entries) * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 2 && got.size() == 2);
    CHECK(got[0].kind == kDpRxEthernet && got[0].csumValid == (SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_TCP4));
    CHECK(got[1].kind == kDpRxEapol && got[1].csumValid == 0);
  }
  // ---- RX A-MSDU subframes, CVE-2020-24588 guards, A-MSDU parser/address errors, and multi-buffer continuation across polls
  {
    const uint32_t v4Tcp = kRxDescIpv4 | kRxDescTcp | kRxDescIpFixedHdrValid | kRxDescTcpUdpHdrValid;
    std::vector<uint8_t> sub0 = ethFrame(0x0800, 100, 0xa1);
    std::vector<uint8_t> sub1 = ethFrame(0x0800, 120, 0xa2);
    std::vector<uint8_t> sub2 = ethFrame(0x0800, 140, 0xa3);
    std::vector<uint8_t> mcast = ethFrame(0x0800, 80, 0xb1);
    mcast[0] = 0x01;  // multicast DA
    // 1. Multi-subframe unicast A-MSDU (first / middle / last) delivered on REO2SW1 with checksum offload intact.
    got.clear();
    uint32_t slot = dp.reo.ours;
    fillRx(rx, 50, sub0, 0, 0, true, kRxDecapEthernet, v4Tcp);
    setRxAmsdu(rx, 50, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 51, sub1, 2, 0, true, kRxDecapEthernet, v4Tcp);
    setRxAmsdu(rx, 51, 0, 0, false, false);
    fillRx(rx, 52, sub2, 0, 0, true, kRxDecapEthernet, v4Tcp);
    setRxAmsdu(rx, 52, 0, 0, false, true);
    reoEntry(dp, slot, rx.refillBus[50], 50, uint32_t(sub0.size()), kDpMsduFirst);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[51], 51, uint32_t(sub1.size()), 0);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[52], 52, uint32_t(sub2.size()), kDpMsduLast);
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 3 && got.size() == 3);
    CHECK(got[0].bytes == sub0 && got[0].csumValid == (SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_TCP4));
    CHECK(got[1].bytes == sub1 && got[2].bytes == sub2);

    // 2. CVE-2020-24588 & A-MSDU error rejections on REO2SW1:
    //    - 1-subframe A-MSDU EAPOL / MCBC / RFC 1042 DA (first & last, mpduInfo6 bit 30 set)
    //    - Forged 2-subframe A-MSDUs where subframe 1 fails (RFC 1042 DA, AMSDU_ADDR_MISMATCH, or decap=802.3)
    //      followed by a clean unicast subframe 2: subframe 2 must be dropped (0 delivered).
    //    - Orphan non-first subframe (simulating subframe 1 diverted to reoExc/rel3): 0 delivered.
    //    - Mid-A-MSDU multicast and parser-error subframes after a valid first subframe: tainted tail dropped.
    got.clear();
    std::vector<uint8_t> rfc1042 = ethFrame(0x0800, 100, 0xc1);
    rfc1042[0] = 0xaa; rfc1042[1] = 0xaa; rfc1042[2] = 0x03;
    rfc1042[3] = 0x00; rfc1042[4] = 0x00; rfc1042[5] = 0x00;
    const uint32_t multiBefore = dp.st.rxMulti, errBefore = dp.st.rxErrors, notEthBefore = dp.st.rxNotEthernet;
    // 1-subframe A-MSDU rejections (EAPOL, MCBC, RFC 1042 DA)
    fillRx(rx, 53, eapol, 0);
    setRxAmsdu(rx, 53, 0, kRxDescMpduAmsduPresent, true, true);
    fillRx(rx, 54, sub0, 0, kRxDescMcbc);
    setRxAmsdu(rx, 54, 0, kRxDescMpduAmsduPresent, true, true);
    fillRx(rx, 55, rfc1042, 0);
    setRxAmsdu(rx, 55, 0, kRxDescMpduAmsduPresent, true, true);
    // Forged 2-subframe A-MSDU #1: sub0 has RFC 1042 DA (no HW error bits), sub1 is clean unicast IPv4
    fillRx(rx, 56, rfc1042, 0);
    setRxAmsdu(rx, 56, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 57, sub1, 0);
    setRxAmsdu(rx, 57, 0, kRxDescMpduAmsduPresent, false, true);
    // Forged 2-subframe A-MSDU #2: sub0 has AMSDU_ADDR_MISMATCH, sub1 is clean unicast IPv4
    fillRx(rx, 58, sub0, 0, kRxDescAmsduAddrMismatch);
    setRxAmsdu(rx, 58, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 59, sub2, 0);
    setRxAmsdu(rx, 59, 0, kRxDescMpduAmsduPresent, false, true);
    // Forged 2-subframe A-MSDU #3: sub0 has decap=kRxDecap8023, sub1 is clean unicast IPv4
    fillRx(rx, 60, sub0, 0, 0, true, kRxDecap8023);
    setRxAmsdu(rx, 60, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 61, sub1, 0);
    setRxAmsdu(rx, 61, 0, kRxDescMpduAmsduPresent, false, true);
    // Orphan non-first subframe (sub0 never appeared on REO2SW1)
    fillRx(rx, 62, sub2, 0);
    setRxAmsdu(rx, 62, 0, kRxDescMpduAmsduPresent, false, true);
    const std::pair<uint32_t, uint32_t> cveSeq[] = {
      {53u, kDpMsduFirst | kDpMsduLast}, {54u, kDpMsduFirst | kDpMsduLast}, {55u, kDpMsduFirst | kDpMsduLast},
      {56u, kDpMsduFirst}, {57u, kDpMsduLast},
      {58u, kDpMsduFirst}, {59u, kDpMsduLast},
      {60u, kDpMsduFirst}, {61u, kDpMsduLast},
      {62u, kDpMsduLast},
    };
    for (const auto &item : cveSeq) {
      reoEntry(dp, slot, rx.refillBus[item.first], item.first, uint32_t(sub0.size()), item.second);
      slot = (slot + 1) % dp.reo.entries;
    }
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 10 && got.empty());
    CHECK(dp.st.rxMulti == multiBefore + 8 && dp.st.rxErrors == errBefore + 1 && dp.st.rxNotEthernet == notEthBefore + 1);

    // 2b. Forged 3-subframe A-MSDU split across two dpPoll turns (sub0 RFC 1042 DA in poll 1; clean sub1/sub2 + normal frame in poll 2).
    got.clear();
    fillRx(rx, 63, rfc1042, 0);
    setRxAmsdu(rx, 63, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 64, sub1, 0);
    setRxAmsdu(rx, 64, 0, kRxDescMpduAmsduPresent, false, false);
    fillRx(rx, 65, sub2, 0);
    setRxAmsdu(rx, 65, 0, kRxDescMpduAmsduPresent, false, true);
    fillRx(rx, 66, sub0, 0);
    reoEntry(dp, slot, rx.refillBus[63], 63, uint32_t(rfc1042.size()), kDpMsduFirst);
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 1 && got.empty() && !dp.rxAmsduActive);
    reoEntry(dp, slot, rx.refillBus[64], 64, uint32_t(sub1.size()), 0);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[65], 65, uint32_t(sub2.size()), kDpMsduLast);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[66], 66, uint32_t(sub0.size()), kDpMsduFirst | kDpMsduLast);
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 3 && got.size() == 1 && got[0].bytes == sub0);

    // 2c. A group inner DA in a unicast A-MSDU is delivered with its neighbours; a parser error sets kRxDescAmsduErr.
    got.clear();
    const uint32_t errParser = dp.st.rxErrors;
    fillRx(rx, 67, sub0, 0);
    setRxAmsdu(rx, 67, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 68, mcast, 0);
    setRxAmsdu(rx, 68, 0, kRxDescMpduAmsduPresent, false, false);
    fillRx(rx, 69, sub2, 0);
    setRxAmsdu(rx, 69, 0, kRxDescMpduAmsduPresent, false, true);
    fillRx(rx, 70, sub1, 0);
    setRxAmsdu(rx, 70, 0, kRxDescMpduAmsduPresent, true, false);
    fillRx(rx, 71, sub2, 0);
    setRxAmsdu(rx, 71, kRxDescAmsduParserErr, kRxDescMpduAmsduPresent, false, true);
    reoEntry(dp, slot, rx.refillBus[67], 67, uint32_t(sub0.size()), kDpMsduFirst);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[68], 68, uint32_t(mcast.size()), 0);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[69], 69, uint32_t(sub2.size()), kDpMsduLast);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[70], 70, uint32_t(sub1.size()), kDpMsduFirst);
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[71], 71, uint32_t(sub2.size()), kDpMsduLast);
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 5 && got.size() == 4 && got[0].bytes == sub0 && got[1].bytes == mcast &&
          got[2].bytes == sub2 && got[3].bytes == sub1);
    CHECK(dp.st.rxErrors == errParser + 1 && dp.st.lastErrors == kRxDescAmsduErr);

    // 3. Multi-buffer continuation split across two dpPoll turns (also tainting any subsequent subframe of the same A-MSDU).
    got.clear();
    const uint32_t multiCont = dp.st.rxMulti;
    fillRx(rx, 72, sub0, 0);
    fillRx(rx, 73, sub1, 0);
    fillRx(rx, 74, sub2, 0);
    fillRx(rx, 75, sub0, 0);
    reoEntry(dp, slot, rx.refillBus[72], 72, uint32_t(sub0.size()), kDpMsduFirst | kDpMsduContinuation);
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 1 && got.empty() && dp.rxInContinuation && dp.st.rxMulti == multiCont + 1);
    reoEntry(dp, slot, rx.refillBus[73], 73, uint32_t(sub1.size()), kDpMsduFirst);  // trailing buffer of sub0
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[74], 74, uint32_t(sub2.size()), kDpMsduLast);   // tainted sub1 of same A-MSDU
    slot = (slot + 1) % dp.reo.entries;
    reoEntry(dp, slot, rx.refillBus[75], 75, uint32_t(sub0.size()), kDpMsduFirst | kDpMsduLast);  // next MPDU
    slot = (slot + 1) % dp.reo.entries;
    *dp.reo.theirs = slot * dp.reo.words;
    CHECK(dpPoll(dp, io, deliver) == 3 && !dp.rxInContinuation && !dp.rxAmsduActive && dp.st.rxMulti == multiCont + 3);
    CHECK(got.size() == 1 && got[0].bytes == sub0);

    // 4. rel3 (WBM2SW3) never delivers A-MSDU subframes (neither multi-subframe nor 1-subframe AMSDU_PRESENT).
    got.clear();
    const uint32_t multiRel = dp.st.rxMulti;
    fillRx(rx, 76, sub0, 0);
    setRxAmsdu(rx, 76, 0, kRxDescMpduAmsduPresent, true, true);
    fillRx(rx, 77, sub1, 0);
    setRxAmsdu(rx, 77, 0, 0, true, false);
    uint32_t rslot = dp.rel3.ours;
    for (uint32_t cookie : {76u, 77u}) {
      uint8_t *re = dp.rel3.va + rslot * dp.rel3.words * 4;
      put32(re, uint32_t(rx.refillBus[cookie]));
      put32(re + 4, (uint32_t(rx.refillBus[cookie] >> 32) & 0xffu) | kDpRbmSw1 << 8 | cookie << 12);
      put32(re + 8, kDpRelSrcReo);
      rslot = (rslot + 1) % dp.rel3.entries;
    }
    *dp.rel3.theirs = rslot * dp.rel3.words;
    CHECK(dpPoll(dp, io, deliver) == 2 && got.empty() && dp.st.rxMulti == multiRel + 2);

    // 5. dpTxStop clears rxInContinuation and rxAmsduActive so teardown cannot poison the next association.
    dp.rxInContinuation = true;
    dp.rxAmsduActive = true;
    dpTxStop(dp);
    CHECK(!dp.rxInContinuation && !dp.rxAmsduActive);
  }

  // ---- the transmit side (MMIO-free staging + batched doorbell + checksum offload)
  auto sendOne = [&](const uint8_t *frame, uint32_t len, uint32_t csum = 0) {
    if (!dpStageTx(dp, frame, len, csum)) return false;
    dpFlushTx(dp, io);
    return true;
  };
  CHECK(dpTclCksumBits(SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_TCP4) == (kDpTclCksumIp4 | kDpTclCksumTcp4));
  CHECK(dpTclCksumBits(SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_UDP4) == (kDpTclCksumIp4 | kDpTclCksumUdp4));
  CHECK(dpTclCksumBits(SM8750_WIFI_CSUM_TCP6 | SM8750_WIFI_CSUM_UDP6) == (kDpTclCksumTcp6 | kDpTclCksumUdp6));
  std::vector<uint8_t> out = ethFrame(kEtherTypeEapol, 121 - 14, 0x77);
  CHECK(!sendOne(out.data(), uint32_t(out.size())) && dp.st.txNotReady == 1);
  HttPeerMap peer;
  peer.hasSearch = true;
  peer.hwPeerId = 58;
  peer.astHash = 0x123;
  dpTxSetupPeer(dp, io, 1, kDpPdevSingle, &peer);
  CHECK(dp.txReady);
  CHECK(chip.regs[kDpTclBankConfig] == 0x4a04u);
  CHECK(sendOne(out.data(), uint32_t(out.size())));
  {
    const uint8_t *e = dp.tcl.va;
    CHECK(get32(e) == uint32_t(dp.tx[0].bus));
    CHECK(get32(e + 4) == ((uint32_t(dp.tx[0].bus >> 32) & 0xffu) | 5u << 8 | 0u << 12));
    CHECK(get32(e + 8) == 0);                                        // a buffer, bank 0
    CHECK(get32(e + 12) == (1u | 1u << 3 | 0u << 11) << 16);         // vdev based, vdev 1, radio 0
    CHECK(get32(e + 16) == 121);
    CHECK(get32(e + 20) == (1u | 0u << 4 | 1u << 24));               // TID overwritten (0), vdev 1
    CHECK(get32(e + 24) == (58u | 0x3u << 20));
    CHECK(get32(e + 28) == 0);
    CHECK(std::memcmp(dp.tx[0].va, out.data(), out.size()) == 0);
    CHECK(chip.regs[kDpTcl1R2] == 8);
    CHECK(dp.tx[0].busy && dp.st.txEapol == 1 && dp.st.txFrames == 1 && dp.st.txBytes == 121);
  }
  // its completion: acknowledged, the buffer free again, our tail moved
  {
    uint8_t *e = dp.txComp.va;
    put32(e, uint32_t(dp.tx[0].bus));
    put32(e + 4, (uint32_t(dp.tx[0].bus >> 32) & 0xffu) | 5u << 8 | 0u << 12);
    put32(e + 8, kDpRelSrcTqm | 0u << kDpTqmReasonShift);
    *dp.txComp.theirs = dp.txComp.words;
    CHECK(dpPoll(dp, io, deliver) == 1);
    CHECK(dp.st.txCompletions == 1 && dp.st.txAcked == 1 && !dp.tx[0].busy);
    CHECK(chip.regs[kDpWbm2Sw0R2 + 4] == 8);
  }
  // Batched staging: 3 frames staged with 0 MMIO writes, checksum bits encoded in info2, 1 doorbell on dpFlushTx.
  {
    const size_t writesBefore = chip.writes.size();
    const uint32_t slotStart = dp.tcl.ours;
    const uint32_t c0 = SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_TCP4;
    const uint32_t c1 = SM8750_WIFI_CSUM_IP4 | SM8750_WIFI_CSUM_UDP4;
    const uint32_t c2 = SM8750_WIFI_CSUM_TCP6;
    CHECK(dpStageTx(dp, ip.data(), uint32_t(ip.size()), c0));
    CHECK(dpStageTx(dp, ip.data(), uint32_t(ip.size()), c1));
    CHECK(dpStageTx(dp, ip.data(), uint32_t(ip.size()), c2));
    CHECK(chip.writes.size() == writesBefore);  // strictly zero MMIO while staging
    CHECK(get32(dp.tcl.va + ((slotStart + 0) % dp.tcl.entries) * 32 + 16) ==
          (uint32_t(ip.size()) | kDpTclCksumIp4 | kDpTclCksumTcp4));
    CHECK(get32(dp.tcl.va + ((slotStart + 1) % dp.tcl.entries) * 32 + 16) ==
          (uint32_t(ip.size()) | kDpTclCksumIp4 | kDpTclCksumUdp4));
    CHECK(get32(dp.tcl.va + ((slotStart + 2) % dp.tcl.entries) * 32 + 16) ==
          (uint32_t(ip.size()) | kDpTclCksumTcp6));
    dpFlushTx(dp, io);
    CHECK(chip.writes.size() == writesBefore + 1 && chip.writes.back().first == kDpTcl1R2 &&
          chip.writes.back().second == dp.tcl.ours * dp.tcl.words);
    // Complete all 3 so free list returns cleanly to buffer 0 for the next checks.
    uint32_t compHead = dp.txComp.ours;
    for (uint32_t slot = 0; slot < 3; ++slot) {
      const uint8_t *te = dp.tcl.va + ((slotStart + slot) % dp.tcl.entries) * 32;
      const uint32_t cookie = dpdetail::cookieOf(te);
      uint8_t *ce = dp.txComp.va + compHead * dp.txComp.words * 4;
      put32(ce, uint32_t(dp.tx[cookie].bus));
      put32(ce + 4, (uint32_t(dp.tx[cookie].bus >> 32) & 0xffu) | 5u << 8 | cookie << 12);
      put32(ce + 8, kDpRelSrcTqm);
      compHead = (compHead + 1) % dp.txComp.entries;
    }
    *dp.txComp.theirs = compHead * dp.txComp.words;
    CHECK(dpReapTx(dp, io) == 3);
    for (const DpTxBuf &b : dp.tx) CHECK(!b.busy);
  }
  // a frame not acknowledged (reason 2), one released by the firmware, one with a cookie that is not in flight
  {
    const uint32_t cookie = dp.freeTx;
    CHECK(sendOne(out.data(), uint32_t(out.size())));
    uint32_t compHead = dp.txComp.ours;
    uint8_t *e = dp.txComp.va + compHead * dp.txComp.words * 4;
    put32(e, uint32_t(dp.tx[cookie].bus));
    put32(e + 4, (uint32_t(dp.tx[cookie].bus >> 32) & 0xffu) | 5u << 8 | cookie << 12);
    put32(e + 8, kDpRelSrcTqm | 2u << kDpTqmReasonShift);
    compHead = (compHead + 1) % dp.txComp.entries;
    const uint32_t otherCookie = (cookie + 3) % kDpTxBuffers;
    e = dp.txComp.va + compHead * dp.txComp.words * 4;
    put32(e, uint32_t(dp.tx[otherCookie].bus));
    put32(e + 4, (uint32_t(dp.tx[otherCookie].bus >> 32) & 0xffu) | 5u << 8 | otherCookie << 12);
    put32(e + 8, kDpRelSrcFw);
    compHead = (compHead + 1) % dp.txComp.entries;
    *dp.txComp.theirs = compHead * dp.txComp.words;
    CHECK(dpPoll(dp, io, deliver) == 2);
    CHECK(dp.st.txNotAcked == 1 && dp.st.txFwReleased == 1 && dp.st.txBadCookie == 1);
    CHECK(dp.st.lastTxSource == kDpRelSrcFw);   // the last one seen
    CHECK(!dp.tx[cookie].busy);
  }
  // the limits: too short, too long, every buffer in flight
  CHECK(!sendOne(out.data(), 10) && dp.st.txTooLong == 1);
  {
    std::vector<uint8_t> big(kDpTxBufferBytes + 1, 0);
    CHECK(!sendOne(big.data(), uint32_t(big.size())) && dp.st.txTooLong == 2);
  }
  uint32_t sent = 0;
  while (true) {
    *dp.tcl.theirs = dp.tcl.ours * dp.tcl.words;
    if (!dpStageTx(dp, out.data(), uint32_t(out.size()))) break;
    ++sent;
  }
  dpFlushTx(dp, io);
  CHECK(sent == kDpTxBuffers && dp.st.txNoBuffer == 1);
  // dpStageTx never performs MMIO on buffer exhaustion; caller reaps with dpReapTx before staging again.
  {
    *dp.tcl.theirs = dp.tcl.ours * dp.tcl.words;
    const uint32_t compSlot = dp.txComp.ours;
    uint8_t *e = dp.txComp.va + compSlot * dp.txComp.words * 4;
    put32(e, uint32_t(dp.tx[42].bus));
    put32(e + 4, (uint32_t(dp.tx[42].bus >> 32) & 0xffu) | 5u << 8 | 42u << 12);
    put32(e + 8, kDpRelSrcTqm);
    *dp.txComp.theirs = ((compSlot + 1) % dp.txComp.entries) * dp.txComp.words;
    const size_t writesBefore = chip.writes.size();
    CHECK(!dpStageTx(dp, out.data(), uint32_t(out.size())) && chip.writes.size() == writesBefore);
    CHECK(dpReapTx(dp, io) == 1 && !dp.tx[42].busy);
    CHECK(sendOne(out.data(), uint32_t(out.size())));
    CHECK(dp.tx[42].busy && dp.freeTx == kDpTxBuffers);
  }
  // stale/duplicate completions cannot corrupt the free list; full reverse-order wrap returns all kDpTxBuffers cookies
  {
    const uint32_t badBefore = dp.st.txBadCookie;
    uint32_t head = dp.txComp.ours;
    auto pushComp = [&](uint64_t bus, uint32_t cookie) {
      uint8_t *e = dp.txComp.va + head * dp.txComp.words * 4;
      put32(e, uint32_t(bus));
      put32(e + 4, (uint32_t(bus >> 32) & 0xffu) | 5u << 8 | cookie << 12);
      put32(e + 8, kDpRelSrcTqm);
      head = (head + 1) % dp.txComp.entries;
    };
    pushComp(dp.tx[1].bus + 4096, 1);
    *dp.txComp.theirs = head * dp.txComp.words;
    CHECK(dpPoll(dp, io, deliver) == 1 && dp.st.txBadCookie == badBefore + 1 && dp.tx[1].busy);
    for (uint32_t i = kDpTxBuffers; i != 0; --i) pushComp(dp.tx[i - 1].bus, i - 1);
    *dp.txComp.theirs = head * dp.txComp.words;
    CHECK(dpPoll(dp, io, deliver) == kDpTxBuffers);
    for (const DpTxBuf &b : dp.tx) CHECK(!b.busy);
    pushComp(dp.tx[1].bus, 1);
    *dp.txComp.theirs = head * dp.txComp.words;
    CHECK(dpPoll(dp, io, deliver) == 1 && dp.st.txBadCookie == badBefore + 2 && !dp.tx[1].busy);
  }
  // the TCL ring full before the buffers run out (full ring must not pop a free cookie)
  {
    *dp.tcl.theirs = dp.tcl.ours * dp.tcl.words;   // everything so far read
    uint32_t more = 0;
    while (dpStageTx(dp, out.data(), uint32_t(out.size()))) ++more;
    dpFlushTx(dp, io);
    CHECK(more == kDpTclEntries - 1 && dp.st.txRingFull == 1);
    const uint32_t headBefore = dp.freeTx;
    CHECK(headBefore < kDpTxBuffers && !dp.tx[headBefore].busy);
    CHECK(!dpStageTx(dp, out.data(), uint32_t(out.size())));
    CHECK(dp.st.txRingFull == 2 && dp.freeTx == headBefore && !dp.tx[headBefore].busy);
    *dp.tcl.theirs = ((dp.tcl.ours + 2) % dp.tcl.entries) * dp.tcl.words;
    CHECK(sendOne(out.data(), uint32_t(out.size())) && dp.tx[headBefore].busy);
  }
  dpTxStop(dp);
  CHECK(!sendOne(out.data(), uint32_t(out.size())));

  // ---- block by block (boot 10c's reset): the trace comes before each block's first access, and the owner may stop early
  {
    Arena a2;
    uint8_t *w2 = static_cast<uint8_t *>(std::aligned_alloc(1u << 20, 32u << 20));
    arenaInit(a2, w2, 0x2000'0000ull, 32u << 20);
    Dp d2;
    CHECK(dpPlan(d2, a2, &rx));
    Chip c2;
    ChipIo io2{&c2, chipRead, chipWrite};
    std::vector<std::pair<uint32_t, size_t>> traced;   // block, accesses before it
    dpProgramBlocks(d2, io2, kMsiAddress, kDpBlockReo, [&](uint32_t block) { traced.push_back({block, c2.writes.size()}); });
    CHECK(traced.size() == 4 && traced[0].first == kDpBlockProbe && traced[3].first == kDpBlockReo);
    CHECK(traced[0].second == 0 && traced[1].second == 0);   // block 0 only reads
    CHECK(!d2.programmed && d2.blocksDone == 4);
    CHECK(written(c2, kDpTcl1R0) && written(c2, kDpWbm2Sw0R0) && written(c2, kDpReo2Sw1R0));
    CHECK(!written(c2, kDpReo2Sw0R0) && !written(c2, kDpIdleLinkR0) && !written(c2, kDpReoDestIx2));
    // each block's first write is inside the range the trace names
    for (size_t i = 1; i < traced.size(); ++i) {
      const DpBlockRange g = dpBlockRange(d2, traced[i].first);
      const uint32_t first = c2.writes[traced[i].second].first;
      CHECK(first >= g.first && first <= g.last);
    }
    Dp d3;
    CHECK(dpPlan(d3, a2, &rx));
    Chip c3;
    ChipIo io3{&c3, chipRead, chipWrite};
    uint32_t calls = 0;
    dpProgramBlocks(d3, io3, kMsiAddress, kDpBlocks - 1, [&](uint32_t) { ++calls; });
    CHECK(calls == kDpBlocks && d3.programmed && d3.blocksDone == kDpBlocks && c3.regs[kDpReoDestIx3] == 0x11111111u);
    for (uint32_t b = 0; b < kDpBlocks; ++b) CHECK(dpBlockName(b)[0] != '?');
    std::free(w2);
  }

  // ---- a window too small for the data path: dpPlan says so
  {
    Arena tiny;
    std::vector<uint8_t> small(64 * 1024);
    arenaInit(tiny, small.data(), 0x8000'0000ull, uint32_t(small.size()));
    Dp none;
    CHECK(!dpPlan(none, tiny, &rx) && !none.planned);
  }
  // ---- NAPI budget (64 entries per poll) and dpTrafficPending across full-ring bursts
  {
    arena.used = 0;
    CHECK(httPlan(rx, arena, true) && dpPlan(dp, arena, &rx));
    httFill(rx);
    dpProgram(dp, io, kMsiAddress);
    HttRing &burstRefill = rx.ring[kHttRefill];
    burstRefill.announced = true;
    uint32_t produced = 0, delivered = 0;
    for (unsigned burst : {200u, 2047u}) {
      const uint32_t postedBefore = rx.refillPosted;
      unsigned head = dp.reo.ours;
      for (unsigned i = 0; i < burst; ++i) {
        const unsigned tail = *burstRefill.tail / burstRefill.entryWords;
        CHECK(tail != burstRefill.ours && (head + 1) % dp.reo.entries != dp.reo.ours);
        const uint8_t *entry = burstRefill.va + tail * burstRefill.entryWords * 4;
        const uint32_t cookie = dpdetail::cookieOf(entry);
        put32(ip.data() + 14, produced++);
        fillRx(rx, cookie, ip, 0);
        reoEntry(dp, head, rx.refillBus[cookie], cookie, uint32_t(ip.size()));
        head = (head + 1) % dp.reo.entries;
        *burstRefill.tail = ((tail + 1) % burstRefill.entries) * burstRefill.entryWords;
      }
      *dp.reo.theirs = head * dp.reo.words;
      for (unsigned remaining = burst; remaining;) {
        const unsigned slice = remaining < kDpRxBudget ? remaining : kDpRxBudget;
        CHECK(dpTrafficPending(dp));
        const uint32_t before = rx.refillPosted;
        CHECK(dpPoll(dp, io, [&](uint32_t kind, const uint8_t *f, uint32_t length, uint32_t) {
          CHECK(kind == kDpRxEthernet && length == ip.size() && get32(f + 14) == delivered);
          ++delivered;
        }) == slice);
        CHECK(rx.refillPosted == before + slice && !rx.returnCount);
        remaining -= slice;
      }
      CHECK(!dpTrafficPending(dp) && delivered == produced && rx.refillPosted == postedBefore + burst);
    }
    // Deferred refill credit also wakes dpTrafficPending once firmware advances tail.
    *burstRefill.tail = ((burstRefill.ours + 1) % burstRefill.entries) * burstRefill.entryWords;
    CHECK(httRefillReturn(rx, 0, rx.refillBus[0]) && !dpTrafficPending(dp) && dpWaitsForRoom(dp));
    *burstRefill.tail = burstRefill.ours * burstRefill.entryWords;
    CHECK(dpTrafficPending(dp) && dpPoll(dp, io, deliver) == 0 && !dpTrafficPending(dp) && !dpWaitsForRoom(dp));
  }

  std::free(window);
  if (failures) {
    std::printf("dp_host: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("dp_host: all checks passed\n");
  return 0;
}
