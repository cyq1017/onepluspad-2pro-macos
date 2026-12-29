// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests (ASan+UBSan) for multi-role WMI/DP extensions, AWDL 802.11/SNAP/RFC1042 framing,
// QCC2072 hardware-metadata RX classification, and deterministic 16-slot peer lifecycle teardown.
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "WifiAssoc.h"
#include "WifiAwdlFrame.h"
#include "WifiDp.h"
#include "WifiWmi.h"

namespace {

using namespace sm8750wifi;

struct FakeIo {
  struct Write {
    uint32_t offset;
    uint32_t value;
  };
  std::vector<Write> writes;
  uint32_t lastRead = 0;

  static uint32_t rd(void *ctx, uint32_t) { return static_cast<FakeIo *>(ctx)->lastRead; }
  static void wr(void *ctx, uint32_t off, uint32_t val) { static_cast<FakeIo *>(ctx)->writes.push_back({off, val}); }
};

static void put16(uint8_t *p, uint16_t v)
{
  p[0] = uint8_t(v & 0xffu);
  p[1] = uint8_t((v >> 8) & 0xffu);
}

static void put32(uint8_t *p, uint32_t v)
{
  for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}

static void testWmiMgmtRxTsfAndPeerFlush()
{
  // 1. WmiMgmtRx parses words 12 (tsfDelta), 13-14 (rxTsf 64-bit), 15 (pdevId), 16 (freq).
  uint8_t buf[256] = {};
  WmiWriter w;
  wmiBegin(w, buf, sizeof buf, kWmiEvtMgmtRx);
  uint8_t *hdr = wmiStruct(w, kWmiTagMgmtRxHeader, 17);
  assert(hdr != nullptr);
  wmiPut(hdr, 0, 149);             // channel
  wmiPut(hdr, 1, 42);              // snr
  wmiPut(hdr, 2, 6000);            // rate
  wmiPut(hdr, 3, kWmiModeLegacy5); // phyMode
  wmiPut(hdr, 4, 48);              // bytes
  wmiPut(hdr, 5, 0);               // status
  wmiPut(hdr, 10, 0);              // flags
  wmiPut(hdr, 11, uint32_t(-54));  // rssi
  wmiPut(hdr, 12, 0x11223344u);    // tsf_delta
  wmiPut(hdr, 13, 0xaabbccddu);    // rx_tsf_l32
  wmiPut(hdr, 14, 0x00000012u);    // rx_tsf_u32
  wmiPut(hdr, 15, 0);              // pdev_id
  wmiPut(hdr, 16, 5745);           // chan_freq
  uint8_t *arr = wmiTlv(w, kWmiTagArrayByte, 48);
  assert(arr != nullptr);
  arr[0] = 0xd0u;  // Mgmt Action
  arr[24] = kAwdlActionCategoryVendor;
  arr[25] = 0x00u; arr[26] = 0x17u; arr[27] = 0xf2u; arr[28] = kAwdlActionType;
  arr[29] = kAwdlActionVersion;
  arr[30] = kAwdlActionSubtypePsf;
  put32(arr + 32, 0x01020304u);
  put32(arr + 36, 0x05060708u);
  const uint32_t len = wmiEnd(w);
  assert(len > 4);

  WmiMgmtRx rx;
  assert(wmiParseMgmtRx(rx, buf + 4, len - 4));
  assert(rx.channel == 149 && rx.freq == 5745 && rx.hasTsf);
  assert(rx.tsfDelta == 0x11223344u);
  assert(rx.rxTsf == 0x00000012aabbccdduLL);
  assert(rx.pdevId == 0);

  AwdlActionFrame act;
  assert(awdlParseActionFrame(rx.frame, rx.bytes, act));
  assert(act.version == kAwdlActionVersion && act.subtype == kAwdlActionSubtypePsf);
  assert(act.phyTxTime == 0x01020304u && act.targetTxTime == 0x05060708u && act.tlvLen == 8u);

  // 2. WMI_PEER_FLUSH_TIDS_CMDID encoding matches struct wmi_peer_flush_tids_cmd.
  const uint8_t peerMac[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
  uint8_t flushBuf[64] = {};
  const uint32_t flushLen = assocBuildPeerFlushTids(w, flushBuf, sizeof flushBuf, 1, peerMac, 0x0001ffffu);
  assert(flushLen > 4);
  assert(wmiGet(flushBuf, 0) == kWmiCmdPeerFlushTids);
  uint32_t sz = 0;
  const uint8_t *cmd = wmiFind(flushBuf + 4, flushLen - 4, kWmiTagPeerFlushTidsCmd, &sz);
  assert(cmd && sz == 16u);
  assert(wmiGet(cmd, 0) == 1u);
  assert(std::memcmp(cmd + 4, peerMac, 6) == 0);
  assert(wmiGet(cmd, 3) == 0x0001ffffu);

  // 3. Typed VDEV create emits STA type on vdev 1.
  uint8_t vdevBuf[128] = {};
  const uint32_t vLen = wmiBuildVdevCreateTyped(w, vdevBuf, sizeof vdevBuf, 1, kWmiVdevTypeStation,
                                                kWmiVdevSubtypeNone, peerMac, 0, 2);
  assert(vLen > 4);
  const uint8_t *vcmd = wmiFind(vdevBuf + 4, vLen - 4, kWmiTagVdevCreateCmd, &sz);
  assert(vcmd && sz == 44u && wmiGet(vcmd, 0) == 1u && wmiGet(vcmd, 1) == kWmiVdevTypeStation);
}

static void testAwdlFramingAndRxClassifier()
{
  const uint8_t selfMac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
  const uint8_t peerMac[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee};
  const uint8_t mcastMac[6] = {0x33, 0x33, 0x00, 0x00, 0x00, 0xfb};
  const uint8_t staBssid[6] = {0xde, 0xad, 0xbe, 0xef, 0x00, 0x01};

  AwdlRxFilter filter;
  filter.enabled = true;
  macCopy(filter.selfMac, selfMac);
  macCopy(filter.bssid, kAwdlDefaultBssid);

  // 1. Native-WiFi TX build & RX round-trip for 1500B MTU IPv6 payload (total 1540B <= 2048B).
  uint8_t ipv6[1500];
  for (size_t i = 0; i < sizeof ipv6; ++i) ipv6[i] = uint8_t((i * 13u + 7u) & 0xffu);
  ipv6[0] = 0x60u;
  uint8_t nwifi[kAwdlMaxNativeWifiFrameBytes] = {};
  const uint32_t nLen = awdlBuildNativeWifiData(nwifi, sizeof nwifi, peerMac, selfMac, kAwdlDefaultBssid,
                                                0x1234u, 0x86ddu, ipv6, sizeof ipv6);
  assert(nLen == 1540u);
  assert(nwifi[0] == 0x08u && nwifi[1] == 0x00u);  // Data, ToDS=0, FromDS=0
  assert(nwifi[22] == uint8_t((0x1234u << 4) & 0xffu) && nwifi[23] == uint8_t((0x1234u >> 4) & 0xffu));

  DpRxMeta meta;
  meta.addrValid = true;
  meta.toDs = false;
  meta.fromDs = false;
  meta.encrypted = false;
  meta.decap = kRxDecapNativeWifi;
  macCopy(meta.addr1, selfMac);
  macCopy(meta.addr2, peerMac);
  macCopy(meta.addr3, kAwdlDefaultBssid);

  // Swap dst/src in nwifi to simulate RX from peerMac -> selfMac.
  macCopy(nwifi + 4, selfMac);
  macCopy(nwifi + 10, peerMac);
  AwdlRxData out;
  assert(awdlClassifyRxData(meta, nwifi, nLen, filter, out));
  assert(!out.strippedRfc1042 && out.awdlSeq == 0x1234u && out.etherType == 0x86ddu);
  assert(out.payloadLen == 1500u && std::memcmp(out.payload, ipv6, 1500) == 0);
  assert(macEquals(out.dstMac, selfMac) && macEquals(out.srcMac, peerMac));

  // 1b. RXDMA-released Native-WiFi without mpdu_start addrValid still classifies via 802.11 header.
  DpRxMeta rxdmaMeta = meta;
  rxdmaMeta.addrValid = false;
  assert(awdlClassifyRxData(rxdmaMeta, nwifi, nLen, filter, out));
  assert(out.payloadLen == 1500u && macEquals(out.srcMac, peerMac));
  // Raw 802.11 decap with trailing 4-byte FCS also classifies cleanly.
  std::vector<uint8_t> rawWithFcs(nwifi, nwifi + nLen);
  rawWithFcs.insert(rawWithFcs.end(), {0xde, 0xad, 0xbe, 0xef});
  rxdmaMeta.decap = kRxDecapRaw;
  assert(awdlClassifyRxData(rxdmaMeta, rawWithFcs.data(), uint32_t(rawWithFcs.size()), filter, out));
  assert(out.payloadLen == 1500u && std::memcmp(out.payload, ipv6, 1500) == 0);

  // Raw 802.11 decap edge cases: 0-byte payload (rem == 20 with FCS) passes; truncated (rem == 19) fails;
  // QoS (+2 B), QoS+HTC (+6 B), and QoS+RFC1042+FCS pass; Null/QoS-Null/MoreFrags/Frag!=0 fail.
  {
    std::vector<uint8_t> rawZero(nwifi, nwifi + 24 + 16);
    rawZero.insert(rawZero.end(), {0x11, 0x22, 0x33, 0x44});  // 4-byte FCS, 0-byte payload
    assert(awdlClassifyRxData(rxdmaMeta, rawZero.data(), uint32_t(rawZero.size()), filter, out));
    assert(out.payloadLen == 0u);
    assert(!awdlClassifyRxData(rxdmaMeta, rawZero.data(), uint32_t(rawZero.size()) - 1u, filter, out));

    // QoS + HTC (Order bit 0x80 in FC[1]) + FCS
    std::vector<uint8_t> rawQosHtc(nwifi, nwifi + 24);
    rawQosHtc[0] = 0x88u;  // QoS Data
    rawQosHtc[1] = 0x80u;  // Order (+HTC)
    rawQosHtc.insert(rawQosHtc.end(), {0x00, 0x00, 0x01, 0x02, 0x03, 0x04});  // QoS(2) + HTC(4)
    rawQosHtc.insert(rawQosHtc.end(), nwifi + 24, nwifi + 24 + 16 + 32);
    rawQosHtc.insert(rawQosHtc.end(), {0xfe, 0xed, 0xfa, 0xce});  // FCS
    assert(awdlClassifyRxData(rxdmaMeta, rawQosHtc.data(), uint32_t(rawQosHtc.size()), filter, out));
    assert(out.payloadLen == 32u && std::memcmp(out.payload, ipv6, 32) == 0);

    // Reject Null Data (0x48), QoS-Null (0xc8), MoreFrags (FC[1] & 0x04), and FragNum != 0 (SeqCtrl & 0x0f).
    std::vector<uint8_t> badFrame(rawWithFcs);
    badFrame[0] = 0x48u;
    assert(!awdlClassifyRxData(rxdmaMeta, badFrame.data(), uint32_t(badFrame.size()), filter, out));
    badFrame[0] = 0xc8u;
    assert(!awdlClassifyRxData(rxdmaMeta, badFrame.data(), uint32_t(badFrame.size()), filter, out));
    badFrame[0] = 0x08u;
    badFrame[1] = 0x04u;  // MoreFrags
    assert(!awdlClassifyRxData(rxdmaMeta, badFrame.data(), uint32_t(badFrame.size()), filter, out));
    badFrame[1] = 0x00u;
    badFrame[22] = (badFrame[22] & 0xf0u) | 0x01u;  // FragNum = 1
    assert(!awdlClassifyRxData(rxdmaMeta, badFrame.data(), uint32_t(badFrame.size()), filter, out));
  }

  // 2. Native-WiFi RX with QCC2072 extra 8B RFC 1042 SNAP prefix on 1500B A-MSDU subframe (encLen=1516 > 1500).
  std::vector<uint8_t> nwifiExtra;
  nwifiExtra.insert(nwifiExtra.end(), nwifi, nwifi + 24);
  nwifiExtra[0] = 0x88u;  // QoS Data
  nwifiExtra.push_back(0x00u);
  nwifiExtra.push_back(0x00u);
  const uint8_t extraSnap[8] = {0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00, 0x05, 0xec};  // 0x05ec = 1516
  nwifiExtra.insert(nwifiExtra.end(), extraSnap, extraSnap + 8);
  nwifiExtra.insert(nwifiExtra.end(), nwifi + 24, nwifi + nLen);
  assert(awdlClassifyRxData(meta, nwifiExtra.data(), uint32_t(nwifiExtra.size()), filter, out));
  assert(out.strippedRfc1042 && out.payloadLen == 1500u && out.awdlSeq == 0x1234u && out.etherType == 0x86ddu);
  assert(std::memcmp(out.payload, ipv6, 1500) == 0);

  // Spoofed RFC 1042 SNAP with mismatched length (0x05eb != 1516) or <= 1500 MUST be rejected.
  nwifiExtra[26 + 7] = 0xebu;
  assert(!awdlClassifyRxData(meta, nwifiExtra.data(), uint32_t(nwifiExtra.size()), filter, out));

  // 3. kRxDecap8023 RX (N = 1280B IPv6 -> 802.3 len = 1296 <= 1500, multicast mDNS destination).
  std::vector<uint8_t> eth8023(14 + 16 + 1280, 0);
  macCopy(eth8023.data(), mcastMac);
  macCopy(eth8023.data() + 6, peerMac);
  eth8023[12] = uint8_t((1296u >> 8) & 0xffu);
  eth8023[13] = uint8_t(1296u & 0xffu);
  std::memcpy(eth8023.data() + 14, nwifi + 24, 16);
  std::memcpy(eth8023.data() + 30, ipv6, 1280);
  meta.decap = kRxDecap8023;
  macCopy(meta.addr1, mcastMac);
  assert(awdlClassifyRxData(meta, eth8023.data(), uint32_t(eth8023.size()), filter, out));
  assert(out.payloadLen == 1280u && macEquals(out.dstMac, mcastMac));

  // 4. kRxDecapEthernet RX for 1500B A-MSDU subframe where QCC2072 treats 0x05ec (1516) as DIX EtherType.
  std::vector<uint8_t> ethDix1500(14 + 16 + 1500, 0);
  macCopy(ethDix1500.data(), selfMac);
  macCopy(ethDix1500.data() + 6, peerMac);
  ethDix1500[12] = 0x05u;
  ethDix1500[13] = 0xecu;  // 1516 == rem
  std::memcpy(ethDix1500.data() + 14, nwifi + 24, 16);
  std::memcpy(ethDix1500.data() + 30, ipv6, 1500);
  meta.decap = kRxDecapEthernet;
  macCopy(meta.addr1, selfMac);
  assert(awdlClassifyRxData(meta, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));
  assert(out.payloadLen == 1500u && std::memcmp(out.payload, ipv6, 1500) == 0);

  // 5. Security invariants: STA frames (FromDS=1, ToDS=1, encrypted=1, wrong BSSID, or plain IPv4/EAPOL) NEVER match AWDL.
  DpRxMeta bad = meta;
  bad.fromDs = true;
  assert(!awdlClassifyRxData(bad, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));
  bad = meta;
  bad.toDs = true;
  assert(!awdlClassifyRxData(bad, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));
  bad = meta;
  bad.encrypted = true;
  assert(!awdlClassifyRxData(bad, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));
  bad = meta;
  macCopy(bad.addr3, staBssid);
  assert(!awdlClassifyRxData(bad, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));
  ethDix1500[12] = 0x08u; ethDix1500[13] = 0x00u;  // Plain IPv4 EtherType 0x0800 != rem
  assert(!awdlClassifyRxData(meta, ethDix1500.data(), uint32_t(ethDix1500.size()), filter, out));

  // Single-MSDU Ethernet/802.3 decap with matching outer 802.11 addr1 but foreign unicast inner Ethernet DA must be rejected.
  {
    std::vector<uint8_t> foreignDa = ethDix1500;
    foreignDa[0] = 0x02u; foreignDa[1] = 0xfeu; foreignDa[2] = 0xedu;
    foreignDa[3] = 0x00u; foreignDa[4] = 0x00u; foreignDa[5] = 0x99u;
    const uint16_t rem = uint16_t(foreignDa.size() - 14u);
    foreignDa[12] = uint8_t(rem >> 8);
    foreignDa[13] = uint8_t(rem & 0xffu);
    uint32_t delivered = 0;
    assert(!awdlForEachRxData(meta, foreignDa.data(), uint32_t(foreignDa.size()), filter,
                              [&](const AwdlRxData &) { ++delivered; }));
    assert(delivered == 0u);
    DpRxMeta m8023 = meta;
    m8023.decap = kRxDecap8023;
    assert(!awdlForEachRxData(m8023, foreignDa.data(), uint32_t(foreignDa.size()), filter,
                              [&](const AwdlRxData &) { ++delivered; }));
    assert(delivered == 0u);
  }
}

static void testAwdlRx()
{
  // A 32 MiB aligned arena (as dp_host.cpp) for dpPollEx.
  const uint32_t bytes = 32u << 20;
  uint8_t *window = static_cast<uint8_t *>(std::aligned_alloc(1u << 20, bytes));
  assert(window != nullptr);
  std::memset(window, 0, bytes);
  Arena arena;
  arenaInit(arena, window, 0x1'2340'0000ull, bytes);

  HttRx rx;
  assert(httPlan(rx, arena, true));
  httFill(rx);
  // Simulate firmware having consumed initial refill descriptors so httRefillFlush reposts returned buffers.
  rx.ring[kHttRefill].announced = true;
  *rx.ring[kHttRefill].tail = 64u * rx.ring[kHttRefill].entryWords;
  Dp dp;
  assert(dpPlan(dp, arena, &rx));
  FakeIo fake;
  ChipIo io{&fake, FakeIo::rd, FakeIo::wr};
  dpProgram(dp, io, 0x120c01000ull);
  assert(dp.programmed && !rx.errDstOwnedByDp);
  dpAwdlRx(dp, true);
  assert(rx.errDstOwnedByDp);

  // A-MSDU subframe (!first, last, !continuation) with kRxDecap8023 delivered via dpPollEx with full DpRxMeta.
  const uint32_t rxCookie = 3u;
  uint8_t *buf = rx.refillVa[rxCookie];
  std::memset(buf, 0, kRxBufferBytes);
  put16(buf + kRxDescInfo5, kRxDescLastMsdu);
  put32(buf + kRxDescInfo10, 64u);
  put32(buf + kRxDescInfo11, kRxDecap8023 << kRxDescDecapShift);
  put32(buf + kRxDescPpduTsLo, 0x12345678u);
  put32(buf + kRxDescPpduTsHi, 0x00000009u);
  put32(buf + kRxDescInfo14, kRxDescMsduDone);
  put32(buf + kRxDescMpduInfo4, kRxMpduCoreAddrValid);
  put16(buf + kRxDescPeerId, 7u);
  macCopy(buf + kRxDescMpduAddr3, kAwdlDefaultBssid);

  uint8_t *reo = dp.reo.va;
  put32(reo + 0, uint32_t(rx.refillBus[rxCookie] & 0xffffffffu));
  put32(reo + 4, uint32_t((rx.refillBus[rxCookie] >> 32) & 0xffu) | (rxCookie << 12));
  put32(reo + 16, kDpMsduLast | (64u << kDpMsduLenShift));  // !first, last, !continuation
  put32(reo + 28, 0);
  *dp.reo.theirs = dp.reo.words;

  bool got = false;
  dpPollEx(
      dp, io,
      [&](DpRxKind kind, const DpRxMeta &m, const uint8_t *, uint32_t len) {
        got = true;
        assert(kind == kDpRxOther && len == 64u);
        assert(!m.first && m.last && m.decap == kRxDecap8023 && m.peerId == 7u);
        assert(m.addrValid && !m.toDs && !m.fromDs && !m.encrypted);
        assert(macEquals(m.addr3, kAwdlDefaultBssid));
        assert(m.ppduTs == 0x0000000912345678ull);
      }, true);
  assert(got && dp.st.rxMulti == 0u);
  // httRefillFlush clears kRxDescInfo14 (kRxDescMsduDone) before reposting rxCookie.
  assert((dpdetail::get32(buf + kRxDescInfo14) & kRxDescMsduDone) == 0u);

  // WBM2SW3 RXDMA AWDL RX delivery, en0 isolation, error-bit rejection, and flush rejection.
  {
    auto pushRel = [&](uint32_t c, uint32_t info0) {
      const uint32_t slot = dp.rel3.ours;
      uint8_t *e = dp.rel3.va + slot * dp.rel3.words * 4;
      std::memset(e, 0, dp.rel3.words * 4);
      put32(e + 0, uint32_t(rx.refillBus[c] & 0xffffffffu));
      put32(e + 4, uint32_t((rx.refillBus[c] >> 32) & 0xffu) | (c << 12));
      put32(e + 8, info0);
      *dp.rel3.theirs = ((slot + 1u) % dp.rel3.entries) * dp.rel3.words;
    };
    auto prepRxBuf = [&](uint32_t c, uint32_t info13, uint16_t info5) {
      uint8_t *b = rx.refillVa[c];
      std::memset(b, 0, kRxBufferBytes);
      put16(b + kRxDescInfo5, info5);
      put32(b + kRxDescInfo10, 64u);
      put32(b + kRxDescInfo11, kRxDecapRaw << kRxDescDecapShift);
      put32(b + kRxDescInfo13, info13);
      put32(b + kRxDescInfo14, kRxDescMsduDone);
    };

    // (a) RXDMA push=0 with DECRYPT_ERR (bit 29) delivers as kDpRxOther only (never en0) without bumping relDelivered.
    const uint32_t relDelBefore = dp.st.relDelivered;
    prepRxBuf(4u, (1u << 29), kRxDescFirstMsdu | kRxDescLastMsdu);
    pushRel(4u, kDpRelSrcRxdma | (0u << 17) | (5u << 19));
    uint32_t seenOther = 0, seenEth = 0;
    dpPollEx(
        dp, io,
        [&](DpRxKind kind, const DpRxMeta &, const uint8_t *, uint32_t) {
          if (kind == kDpRxOther) ++seenOther;
          else ++seenEth;
        }, true);
    assert(seenOther == 1u && seenEth == 0u && dp.st.relDelivered == relDelBefore);
    // Refill cleared MSDU_DONE on cookie 4.
    assert((dpdetail::get32(rx.refillVa[4u] + kRxDescInfo14) & kRxDescMsduDone) == 0u);

    // (b) RXDMA push=2 (RX_FLUSH) MUST be rejected even if MSDU_DONE is set.
    prepRxBuf(5u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    pushRel(5u, kDpRelSrcRxdma | (2u << 17));
    seenOther = 0;
    dpPollEx(
        dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true);
    assert(seenOther == 0u);

    // (c) Physical/length/A-MSDU errors (FCS=31, MPDU_LEN=27, MSDU_LEN=17, OVERFLOW=16, AMSDU_ERR=12) MUST be rejected.
    const uint32_t badBits[] = {1u << 31, 1u << 27, 1u << 17, 1u << 16, 1u << 12};
    for (uint32_t i = 0; i < 5; ++i) {
      prepRxBuf(6u + i, badBits[i], kRxDescFirstMsdu | kRxDescLastMsdu);
      pushRel(6u + i, kDpRelSrcRxdma | (0u << 17));
      seenOther = 0;
      dpPollEx(
          dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true);
      assert(seenOther == 0u);
    }

    // (d) Continuation buffer (!first && !last) on WBM2SW3 MUST be rejected.
    prepRxBuf(12u, 0u, 0u);
    pushRel(12u, kDpRelSrcRxdma | (0u << 17));
    seenOther = 0;
    dpPollEx(
        dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true);
    assert(seenOther == 0u);

    // (e) Stale buffer (MSDU_DONE == 0) released by RXDMA MUST NOT be replayed.
    prepRxBuf(13u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    put32(rx.refillVa[13u] + kRxDescInfo14, 0u);
    pushRel(13u, kDpRelSrcRxdma | (0u << 17));
    seenOther = 0;
    dpPollEx(
        dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true);
    assert(seenOther == 0u);

    // (f) kHttErrDst (HTT_RXDMA_NON_MONITOR_DEST) chained hal_rx_msdu_link delivery + SW2WBM0 return + backpressure.
    assert(rx.errDstOwnedByDp);
    HttRing &errors = rx.ring[kHttErrDst];
    errors.announced = true;
    // Build a 2-link chain: link 10 -> link 11, carrying cookies 20 and 21 (AWDL Native Wi-Fi Data frames).
    auto writeLinkBuf = [&](uint32_t linkIdx, uint32_t nextIdx, bool hasNext, uint32_t msduCookie) {
      uint8_t *lk = dp.linkVa + uint64_t(linkIdx) * kDpLinkDescBytes;
      std::memset(lk, 0, kDpLinkDescBytes);
      if (hasNext) {
        const uint64_t nb = dp.linkBus + uint64_t(nextIdx) * kDpLinkDescBytes;
        put32(lk + kDpLinkNextAt + 0, uint32_t(nb));
        put32(lk + kDpLinkNextAt + 4, (uint32_t(nb >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (nextIdx << 12));
      }
      uint8_t *det = lk + kDpLinkMsduAt;
      const uint64_t mb = rx.refillBus[msduCookie];
      put32(det + 0, uint32_t(mb));
      put32(det + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (msduCookie << 12));
      put32(det + kDpLinkMsduInfoAt, kDpMsduFirst | kDpMsduLast);
    };
    prepRxBuf(20u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    prepRxBuf(21u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    writeLinkBuf(10u, 11u, true, 20u);
    writeLinkBuf(11u, 0u, false, 21u);
    {
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t b10 = dp.linkBus + 10ull * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(b10));
      put32(ent + 4, (uint32_t(b10 >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (10u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
    }
    // httTurn() must NOT discard kHttErrDst while errDstOwnedByDp is true.
    httTurn(rx);
    assert(errors.ours == 0u && rx.errorsSeen == 0u);
    // Backpressure: with only 1 SW2WBM0 slot free, a 2-link chain must NOT be partially consumed.
    dp.linkReturn.ours = dp.linkReturn.entries - 2u;
    *dp.linkReturn.theirs = 0u;
    assert(!dpTrafficPending(dp));
    seenOther = 0;
    assert(dpPollEx(
               dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true) == 0u);
    assert(seenOther == 0u && errors.ours == 0u && dp.st.excLinkReturnFull == 1u);
    // Advance SW2WBM0 tail by 2 slots -> chain drains, both frames delivered as kDpRxOther, both links returned.
    *dp.linkReturn.theirs = 2u * dp.linkReturn.words;
    assert(dpTrafficPending(dp));
    *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
    seenEth = 0;
    const uint32_t linksBefore = dp.st.excLinksReturned;
    assert(dpPollEx(
               dp, io,
               [&](DpRxKind kind, const DpRxMeta &, const uint8_t *, uint32_t) {
                 if (kind == kDpRxOther) ++seenOther;
                 else ++seenEth;
               }, true) == 1u);
    assert(seenOther == 2u && seenEth == 0u);
    assert(dp.st.errDstDelivered == 2u && dp.st.errDstLinks == 2u && dp.st.errDstBufRecycled == 2u);
    assert(dp.st.excLinksReturned == linksBefore + 2u);
    assert(errors.ours == 1u && *errors.tail == 1u * errors.entryWords);
    assert(dpdetail::get32(rx.refillVa[20u] + kRxDescInfo14) == 0u &&
           dpdetail::get32(rx.refillVa[21u] + kRxDescInfo14) == 0u);
    // Fatal RX_FLUSH (push=2) and self-loop cycle guard: never delivered, never infinite-loops, still recycles & returns.
    prepRxBuf(22u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    writeLinkBuf(12u, 12u, true, 22u);  // intentional self-loop
    {
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t b12 = dp.linkBus + 12ull * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(b12));
      put32(ent + 4, (uint32_t(b12 >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (12u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRxFlush);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
    }
    *dp.linkReturn.theirs = dp.linkReturn.ours * dp.linkReturn.words;
    *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
    seenOther = 0;
    assert(dpPollEx(
               dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, true) == 1u);
    assert(seenOther == 0u && dp.st.errDstLinks == 3u && dp.st.errDstBufRecycled == 3u);
    assert(dp.st.excLinksReturned == linksBefore + 3u);
    // allowNonEth=false (AWDL OFF): still recycles MSDU + returns link without delivering.
    prepRxBuf(23u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
    writeLinkBuf(13u, 0u, false, 23u);
    {
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t b13 = dp.linkBus + 13ull * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(b13));
      put32(ent + 4, (uint32_t(b13 >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (13u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
    }
    *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
    seenOther = 0;
    assert(dpPollEx(
               dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, false) == 1u);
    assert(seenOther == 0u && dp.st.errDstLinks == 4u && dp.st.errDstBufRecycled == 4u);
    assert(dp.st.excLinksReturned == linksBefore + 4u);
    // A group frame of the station's access point that did not decrypt comes this way too while AWDL receives: counted for
    // the stale group key (WifiSta.h staGroupFrames); another network's is not.
    std::memset(dp.bssid, 0x3c, 6);
    for (const uint8_t from : {uint8_t(0x3c), uint8_t(0x3d)}) {
      prepRxBuf(23u, 0u, kRxDescFirstMsdu | kRxDescLastMsdu);
      uint8_t *b = rx.refillVa[23u];
      put32(b + kRxDescInfo10, 80u);
      put32(b + kRxDescInfo13, kRxDescMcbc | 1u << 29);
      uint8_t *raw = b + kRxDescBytes;
      std::memset(raw, 0, 80u);
      raw[0] = 0x08;
      raw[1] = 0x42;
      std::memset(raw + 4, 0xff, 6);
      std::memset(raw + 10, from, 6);
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      put32(ent + 0, uint32_t(rx.refillBus[23u]));
      put32(ent + 4, (uint32_t(rx.refillBus[23u] >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (23u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushErrDetected | kDpRxdmaErrDecrypt << kDpEntrRxdmaErrShift);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      const uint32_t missed = dp.st.groupMissed;
      assert(dpPollEx(
                 dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++seenOther; }, false) == 1u);
      assert(dp.st.groupMissed == missed + (from == 0x3c ? 1u : 0u) && seenOther == 0u);
    }

    // Clean hardware-decrypted AP->STA Ethernet MSDU (push=ROUTING_INSTRUCTION, err=0, decap=Ethernet, 0 errors)
    // in kHttErrDst sets meta.fromErrDst=true and MUST pass fail-closed dpAllowEn0Frame(); unencrypted/spoofed/
    // non-FromDS/other-STA/!addrValid/DECRYPT_ERR frames MUST be rejected!
    const uint8_t apBssid[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01};
    const uint8_t staSelf[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
    const uint8_t otherSta[6] = {0x02, 0x99, 0x88, 0x77, 0x66, 0x55};
    auto prepEthBuf = [&](uint32_t c, uint32_t info13, uint32_t mpdu4, const uint8_t a1[6], const uint8_t a2[6],
                          uint16_t ethType) {
      uint8_t *b = rx.refillVa[c];
      std::memset(b, 0, kRxBufferBytes);
      put16(b + kRxDescInfo5, kRxDescFirstMsdu | kRxDescLastMsdu | ((mpdu4 & kRxMpduFromDs) ? kRxDescInfo5FromDs : 0u));
      put32(b + kRxDescInfo10, 64u);
      put32(b + kRxDescInfo11, kRxDecapEthernet << kRxDescDecapShift);
      put32(b + kRxDescInfo13, info13);
      put32(b + kRxDescInfo14, kRxDescMsduDone);
      put32(b + kRxDescMpduInfo4, mpdu4);
      std::memcpy(b + kRxDescMpduAddr1, a1, 6u);
      std::memcpy(b + kRxDescMpduAddr2, a2, 6u);
      b[kRxDescBytes + 12] = uint8_t(ethType >> 8);
      b[kRxDescBytes + 13] = uint8_t(ethType & 0xffu);
    };
    const uint32_t kGoodWpa2 = kRxMpduCoreAddrValid | kRxMpduFromDs | kRxMpduEncrypted;
    prepEthBuf(24u, 0u, kGoodWpa2, staSelf, apBssid, 0x0800u);                        // valid encrypted AP->STA IPv4
    prepEthBuf(25u, (1u << 29), kGoodWpa2, staSelf, apBssid, 0x0800u);                // DECRYPT_ERR -> rejected in DP
    prepEthBuf(26u, 0u, kRxMpduCoreAddrValid | kRxMpduFromDs, staSelf, apBssid, 0x0800u);  // cleartext WPA2 spoof -> REJECT!
    prepEthBuf(27u, 0u, kGoodWpa2, otherSta, apBssid, 0x0800u);                       // Monitor-Other (other STA) -> REJECT!
    prepEthBuf(28u, 0u, kRxMpduFromDs | kRxMpduEncrypted, staSelf, apBssid, 0x0800u); // !addrValid -> REJECT!
    prepEthBuf(29u, 0u, kRxMpduCoreAddrValid | kRxMpduFromDs, staSelf, apBssid, 0x888eu);  // cleartext EAPOL AP->STA -> ALLOW!
    writeLinkBuf(14u, 15u, true, 24u);
    writeLinkBuf(15u, 16u, true, 25u);
    writeLinkBuf(16u, 17u, true, 26u);
    writeLinkBuf(17u, 18u, true, 27u);
    writeLinkBuf(18u, 19u, true, 28u);
    writeLinkBuf(19u, 0u, false, 29u);
    {
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t b14 = dp.linkBus + 14ull * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(b14));
      put32(ent + 4, (uint32_t(b14 >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (14u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
    }
    *dp.linkReturn.theirs = dp.linkReturn.ours * dp.linkReturn.words;
    *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
    seenOther = 0;
    seenEth = 0;
    uint32_t seenEapol = 0, rejectedEn0 = 0;
    assert(dpPollEx(
               dp, io,
               [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *, uint32_t) {
                 assert(meta.fromErrDst);
                 if (!dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, meta.fromErrDst)) {
                   ++rejectedEn0;
                   return;
                 }
                 if (kind == kDpRxEthernet) ++seenEth;
                 else if (kind == kDpRxEapol) ++seenEapol;
                 else ++seenOther;
               }, false) == 1u);
    assert(seenEth == 1u && seenEapol == 1u && rejectedEn0 == 3u && seenOther == 0u);
    assert(dp.st.excLinksReturned == linksBefore + 10u);

    // A chain of 20 links returns every link and buffer; an empty slot ends a link's list, so what follows it is left alone.
    const uint32_t recBefore = dp.st.errDstBufRecycled;
    const uint32_t retBefore = dp.st.excLinksReturned;
    constexpr uint32_t kChainLen = 20u;
    for (uint32_t i = 0; i < kChainLen; ++i) {
      const uint32_t lid = 30u + i;
      const uint32_t bufC = 40u + i;
      prepEthBuf(bufC, 0u, kGoodWpa2, staSelf, apBssid, 0x0800u);
      uint8_t *lk = dp.linkVa + uint64_t(lid) * kDpLinkDescBytes;
      std::memset(lk, 0, kDpLinkDescBytes);
      if (i + 1u < kChainLen) {
        const uint32_t nextLid = lid + 1u;
        const uint64_t nb = dp.linkBus + uint64_t(nextLid) * kDpLinkDescBytes;
        put32(lk + kDpLinkNextAt + 0, uint32_t(nb));
        put32(lk + kDpLinkNextAt + 4, (uint32_t(nb >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (nextLid << 12));
      }
      auto putDet = [&](uint32_t slot, uint32_t c) {
        uint8_t *det = lk + kDpLinkMsduAt + slot * kDpLinkMsduBytes;
        const uint64_t mb = rx.refillBus[c];
        put32(det + 0, uint32_t(mb));
        put32(det + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (c << 12));
        put32(det + kDpLinkMsduInfoAt, kDpMsduFirst | kDpMsduLast);
      };
      putDet(0u, bufC);
      if (i == 0u) putDet(2u, 60u);   // an entry of an earlier use, whose buffer the hardware holds
    }
    {
      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t b30 = dp.linkBus + 30ull * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(b30));
      put32(ent + 4, (uint32_t(b30 >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (30u << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
    }
    *dp.linkReturn.theirs = dp.linkReturn.ours * dp.linkReturn.words;
    *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
    seenEth = 0;
    assert(dpPollEx(
               dp, io,
               [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *, uint32_t) {
                 if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, meta.fromErrDst)) ++seenEth;
               }, false) == 1u);
    assert(seenEth == kChainLen);
    assert(dp.st.errDstBufRecycled == recBefore + kChainLen);
    assert(dp.st.excLinksReturned == retBefore + kChainLen);

    // (f2) Multi-subframe en0 A-MSDU rx_mpdu_start propagation under strictEn0 (kHttErrDst + REO2SW1):
    // QCC2072 populates rx_mpdu_start only on sub0, and httRefillFlush zeroes kRxDescMpduInfo4 while leaving stale
    // addr1/2/3, fctrl, peerId, and tid on recycled buffers. Verify sub1/sub2 inherit sub0's DpMpduMeta and every
    // negative/error/cross-mode path remains fail-closed even when sub1/sub2 carry stale valid rx_mpdu_start fields.
    {
      const uint8_t srcMac[6] = {0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc};
      auto prepAmsduSub = [&](uint32_t c, bool isFirst, bool isLast, uint32_t mpdu4, const uint8_t a1[6],
                              const uint8_t a2[6], const uint8_t a3[6], uint16_t fctrl, uint16_t peerId, uint8_t tid,
                              uint8_t tag, uint16_t extraInfo5, uint32_t info13, uint32_t info7, uint16_t ethType) {
        uint8_t *b = rx.refillVa[c];
        std::memset(b, 0, kRxBufferBytes);
        uint16_t info5 = extraInfo5;
        if (isFirst) info5 |= kRxDescFirstMsdu;
        if (isLast) info5 |= kRxDescLastMsdu;
        if (mpdu4 & kRxMpduFromDs) info5 |= kRxDescInfo5FromDs;
        put16(b + kRxDescInfo5, info5);
        put32(b + kRxDescInfo7, info7);
        put32(b + kRxDescInfo10, 64u);
        put32(b + kRxDescInfo11, kRxDecapEthernet << kRxDescDecapShift);
        put32(b + kRxDescInfo13, info13);
        put32(b + kRxDescInfo14, kRxDescMsduDone);
        put16(b + kRxDescPeerId, peerId);
        put32(b + kRxDescMpduInfo2, uint32_t(tid) << kRxDescTidShift);
        put32(b + kRxDescMpduInfo4, mpdu4);
        put16(b + kRxDescMpduFctrl, fctrl);
        std::memcpy(b + kRxDescMpduAddr1, a1, 6u);
        std::memcpy(b + kRxDescMpduAddr2, a2, 6u);
        std::memcpy(b + kRxDescMpduAddr3, a3, 6u);
        b[kRxDescBytes + 0] = staSelf[0];
        b[kRxDescBytes + 12] = uint8_t(ethType >> 8);
        b[kRxDescBytes + 13] = uint8_t(ethType & 0xffu);
        b[kRxDescBytes + 14] = tag;
      };
      auto enqueueErrLink = [&](uint32_t lid, const std::vector<std::pair<uint32_t, uint32_t>> &msdus) {
        uint8_t *lk = dp.linkVa + uint64_t(lid) * kDpLinkDescBytes;
        std::memset(lk, 0, kDpLinkDescBytes);
        for (size_t s = 0; s < msdus.size(); ++s) {
          uint8_t *det = lk + kDpLinkMsduAt + s * kDpLinkMsduBytes;
          const uint32_t c = msdus[s].first;
          const uint64_t mb = rx.refillBus[c];
          put32(det + 0, uint32_t(mb));
          put32(det + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (c << 12));
          put32(det + kDpLinkMsduInfoAt, msdus[s].second);
        }
        const uint32_t head = httdetail::slotOf(errors, *errors.head);
        uint8_t *ent = errors.va + head * errors.entryWords * 4;
        std::memset(ent, 0, errors.entryWords * 4);
        const uint64_t lb = dp.linkBus + uint64_t(lid) * kDpLinkDescBytes;
        put32(ent + 0, uint32_t(lb));
        put32(ent + 4, (uint32_t(lb >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (lid << 12));
        put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
        *errors.head = ((head + 1u) % errors.entries) * errors.entryWords;
        *dp.linkReturn.theirs = dp.linkReturn.ours * dp.linkReturn.words;
        *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      };
      auto pushReo = [&](uint32_t cookie, uint32_t msduFlags) {
        const uint32_t head = dpdetail::slotOf(dp.reo, *dp.reo.theirs);
        uint8_t *e = dp.reo.va + head * dp.reo.words * 4;
        std::memset(e, 0, dp.reo.words * 4);
        const uint64_t mb = rx.refillBus[cookie];
        put32(e + 0, uint32_t(mb));
        put32(e + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (cookie << 12));
        put32(e + 16, msduFlags);
        *dp.reo.theirs = ((head + 1u) % dp.reo.entries) * dp.reo.words;
      };

      // Only sub0 has rx_mpdu_start. An orphan after LAST or in another errDst entry must not inherit it.
      AwdlRxFilter filter;
      filter.enabled = true;
      macCopy(filter.selfMac, staSelf);
      auto prepAwdlSub = [&](uint32_t c, bool first, bool last, uint8_t tag, uint16_t extraInfo5 = 0u) {
        prepAmsduSub(c, first, last, first ? kRxMpduCoreAddrValid : 0u, staSelf, srcMac, kAwdlDefaultBssid,
                     0x0088u, first ? 7u : 0u, 3u, 0u, extraInfo5, 0u, 0u, kAwdlSnapAndDataBytes + 1u);
        uint8_t *b = rx.refillVa[c];
        put32(b + kRxDescInfo11, kRxDecap8023 << kRxDescDecapShift);
        put32(b + kRxDescPpduTsLo, tag);
        uint8_t *frame = b + kRxDescBytes;
        macCopy(frame, staSelf);
        macCopy(frame + 6, srcMac);
        std::memcpy(frame + 14, kAwdlAppleSnap, sizeof(kAwdlAppleSnap));
        uint8_t *data = frame + 14 + sizeof(kAwdlAppleSnap);
        data[0] = 0x03u;
        data[1] = 0x04u;
        data[6] = 0x86u;
        data[7] = 0xddu;
        data[kAwdlDataHdrBytes] = tag;
      };
      for (bool errDst : {false, true}) {
        uint32_t delivered = 0;
        auto receive = [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t len) {
          assert(kind == kDpRxOther && meta.fromErrDst == errDst);
          awdlForEachRxData(meta, frame, len, filter, [&](const AwdlRxData &view) {
            ++delivered;
            assert(meta.peerId == 7u && meta.ppduTs == delivered);
            assert(view.payloadLen == 1u && view.payload[0] == delivered);
          });
        };
        prepAwdlSub(64u, true, false, 1u);
        prepAwdlSub(65u, false, true, 2u);
        prepAwdlSub(66u, false, true, 3u);
        if (errDst) {
          enqueueErrLink(64u, {{64u, kDpMsduFirst}, {65u, kDpMsduLast}, {66u, kDpMsduLast}});
          assert(dpPollEx(dp, io, receive, true) == 1u);
        } else {
          pushReo(64u, kDpMsduFirst);
          assert(dpPollEx(dp, io, receive, true) == 1u && delivered == 1u && !dp.rxAmsduActive);
          pushReo(65u, kDpMsduLast);
          pushReo(66u, kDpMsduLast);
          assert(dpPollEx(dp, io, receive, true) == 2u);
        }
        assert(delivered == 2u);
        if (errDst) {
          prepAwdlSub(67u, true, false, 3u);
          prepAwdlSub(68u, false, true, 4u);
          enqueueErrLink(65u, {{67u, kDpMsduFirst}});
          enqueueErrLink(66u, {{68u, kDpMsduLast}});
          assert(dpPollEx(dp, io, receive, true) == 2u && delivered == 3u);
        } else {
          prepAwdlSub(67u, true, false, 3u);
          prepAwdlSub(68u, false, false, 4u);
          prepAwdlSub(69u, false, true, 5u);
          put16(rx.refillVa[68u] + kRxDescInfo7, kRxDescAmsduParserErr);
          pushReo(67u, kDpMsduFirst);
          pushReo(68u, 0u);
          pushReo(69u, kDpMsduLast);
          assert(dpPollEx(dp, io, receive, true) == 3u && delivered == 3u);
        }

        // FromDS in sub1's msdu_end still disqualifies it despite sub0's valid AWDL header.
        prepAwdlSub(84u, true, false, 4u);
        prepAwdlSub(85u, false, true, 5u, kRxDescInfo5FromDs);
        if (errDst) {
          enqueueErrLink(67u, {{84u, kDpMsduFirst}, {85u, kDpMsduLast}});
          assert(dpPollEx(dp, io, receive, true) == 1u && delivered == 4u);
        } else {
          pushReo(84u, kDpMsduFirst);
          pushReo(85u, kDpMsduLast);
          assert(dpPollEx(dp, io, receive, true) == 2u && delivered == 4u);

          // A split MSDU interrupts the active aggregate before the next complete subframe.
          prepAwdlSub(86u, true, false, 5u);
          prepAwdlSub(87u, false, false, 6u);
          prepAwdlSub(88u, false, false, 7u);
          prepAwdlSub(89u, false, true, 8u);
          pushReo(86u, kDpMsduFirst);
          assert(dpPollEx(dp, io, receive, true) == 1u && delivered == 5u && dp.rxAwdlAmsdu.active);
          pushReo(87u, kDpMsduContinuation);
          pushReo(88u, 0u);
          pushReo(89u, kDpMsduLast);
          assert(dpPollEx(dp, io, receive, true) == 3u && delivered == 5u && !dp.rxAwdlAmsdu.active);
        }
      }

      // (f2.1) 3-subframe encrypted AP->STA A-MSDU on kHttErrDst: sub1/sub2 have mpduInfo4=0 and poisoned stale
      // addr1/2/3/fctrl/peerId/tid -> all 3 inherit sub0's DpMpduMeta and pass dpAllowEn0Frame.
      prepAmsduSub(70u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 3u, 0x11u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(71u, false, false, 0u, otherSta, otherSta, otherSta, 0xdeadu, 0x1234u, 6u, 0x22u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(72u, false, true, 0u, otherSta, otherSta, otherSta, 0xbeefu, 0x5678u, 5u, 0x33u, 0u, 0u, 0u, 0x0800u);
      enqueueErrLink(70u, {{70u, kDpMsduFirst}, {71u, 0u}, {72u, kDpMsduLast}});
      std::vector<uint8_t> gotTags;
      uint32_t rejected = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t len) {
                   assert(kind == kDpRxEthernet && meta.fromErrDst && len == 64u);
                   assert(meta.encrypted && meta.addrValid && meta.fromDs && !meta.toDs);
                   assert(macEquals(meta.addr1, staSelf) && macEquals(meta.addr2, apBssid) && macEquals(meta.addr3, srcMac));
                   assert(meta.fctrl == 0x4288u && meta.peerId == 7u && meta.tid == 3u);
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true))
                     gotTags.push_back(frame[14]);
                   else
                     ++rejected;
                 }, false) == 1u);
      assert(rejected == 0u && gotTags.size() == 3u && gotTags[0] == 0x11u && gotTags[1] == 0x22u && gotTags[2] == 0x33u);

      // (f2.2) Unencrypted or foreign-BSSID sub0 with POISONED VALID kGoodWpa2+staSelf+apBssid on sub1:
      // sub1 must inherit sub0's bad DpMpduMeta and be rejected (cannot bypass via stale buffer header).
      prepAmsduSub(73u, true, false, kRxMpduCoreAddrValid | kRxMpduFromDs, staSelf, apBssid, srcMac, 0x0288u, 7u, 0u,
                   0x41u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(74u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x42u, 0u, 0u, 0u, 0x0800u);
      enqueueErrLink(71u, {{73u, kDpMsduFirst}, {74u, kDpMsduLast}});
      gotTags.clear();
      rejected = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(!meta.encrypted);
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true))
                     gotTags.push_back(frame[14]);
                   else
                     ++rejected;
                 }, false) == 1u);
      assert(gotTags.empty() && rejected == 2u);

      prepAmsduSub(75u, true, false, kGoodWpa2, staSelf, otherSta, srcMac, 0x4288u, 9u, 0u, 0x43u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(76u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x44u, 0u, 0u, 0u, 0x0800u);
      enqueueErrLink(72u, {{75u, kDpMsduFirst}, {76u, kDpMsduLast}});
      gotTags.clear();
      rejected = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(macEquals(meta.addr2, otherSta));
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true))
                     gotTags.push_back(frame[14]);
                   else
                     ++rejected;
                 }, false) == 1u);
      assert(gotTags.empty() && rejected == 2u);

      // (f2.3) Bogus ToDS on sub1 msdu_end is rejected; RFC 1042 DA on sub0 blocks sub0 and poisoned valid sub1.
      prepAmsduSub(77u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x51u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(78u, false, true, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0x52u, kRxDescInfo5ToDs, 0u, 0u, 0x0800u);
      enqueueErrLink(73u, {{77u, kDpMsduFirst}, {78u, kDpMsduLast}});
      gotTags.clear();
      rejected = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true))
                     gotTags.push_back(frame[14]);
                   else
                     ++rejected;
                 }, false) == 1u);
      assert(gotTags.size() == 1u && gotTags[0] == 0x51u && rejected == 1u);

      prepAmsduSub(79u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x61u, 0u, 0u, 0u, 0x0800u);
      static const uint8_t kRfc1042Da[6] = {0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00};
      std::memcpy(rx.refillVa[79u] + kRxDescBytes, kRfc1042Da, 6u);
      prepAmsduSub(80u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x62u, 0u, 0u, 0u, 0x0800u);
      enqueueErrLink(74u, {{79u, kDpMsduFirst}, {80u, kDpMsduLast}});
      uint32_t calls = 0;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++calls; }, false) == 1u);
      assert(calls == 0u);

      // (f2.4) Mid-A-MSDU deliverBuffer failure on sub1 (kRxDescAmsduParserErr) on kHttErrDst drops poisoned valid sub2.
      prepAmsduSub(81u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x71u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(82u, false, false, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0x72u, 0u, 0u, kRxDescAmsduParserErr,
                   0x0800u);
      prepAmsduSub(83u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0x73u, 0u, 0u, 0u, 0x0800u);
      enqueueErrLink(75u, {{81u, kDpMsduFirst}, {82u, 0u}, {83u, kDpMsduLast}});
      gotTags.clear();
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true));
                   gotTags.push_back(frame[14]);
                 }, false) == 1u);
      assert(gotTags.size() == 1u && gotTags[0] == 0x71u);

      // (f2.5) REO2SW1 3-subframe A-MSDU split across kDpRxBudget (64) poll boundary: sub1/sub2 carry poisoned stale
      // addr1/2/3/fctrl/peerId/tid and mpduInfo4=0, yet inherit sub0's DpMpduMeta across the poll turn.
      for (uint32_t i = 0; i < kDpRxBudget - 1u; ++i) {
        prepAmsduSub(100u + i, true, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 1u, 0x01u, 0u, 0u, 0u, 0x0800u);
        pushReo(100u + i, kDpMsduFirst | kDpMsduLast);
      }
      prepAmsduSub(170u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 4u, 0xa1u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(171u, false, false, 0u, otherSta, otherSta, otherSta, 0xdeadu, 0x1111u, 2u, 0xa2u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(172u, false, true, 0u, otherSta, otherSta, otherSta, 0xbeefu, 0x2222u, 2u, 0xa3u, 0u, 0u, 0u, 0x0800u);
      pushReo(170u, kDpMsduFirst);
      pushReo(171u, 0u);
      pushReo(172u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      gotTags.clear();
      rejected = 0;
      uint32_t allowed = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(!meta.fromErrDst);
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true)) {
                     ++allowed;
                     if (frame[14] >= 0xa0u) gotTags.push_back(frame[14]);
                   } else {
                     ++rejected;
                   }
                 }, true) == kDpRxBudget);
      assert(allowed == kDpRxBudget && rejected == 0u && gotTags.size() == 1u && gotTags[0] == 0xa1u);
      assert(dp.rxAmsduActive && dp.rxAmsduMpdu.encrypted && dp.rxAmsduMpdu.addrValid);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(!meta.fromErrDst && meta.encrypted && meta.addrValid);
                   assert(macEquals(meta.addr1, staSelf) && macEquals(meta.addr2, apBssid) && macEquals(meta.addr3, srcMac));
                   assert(meta.fctrl == 0x4288u && meta.peerId == 7u && meta.tid == 4u);
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true))
                     gotTags.push_back(frame[14]);
                   else
                     ++rejected;
                 }, true) == 2u);
      assert(rejected == 0u && !dp.rxAmsduActive && !dp.rxAmsduMpdu.addrValid);
      assert(gotTags.size() == 3u && gotTags[0] == 0xa1u && gotTags[1] == 0xa2u && gotTags[2] == 0xa3u);

      // (f2.6) Mid-A-MSDU deliverBuffer failure on sub1 (kRxDescAmsduParserErr) on REO2SW1 drops poisoned valid sub2.
      prepAmsduSub(173u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xb1u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(174u, false, false, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0xb2u, 0u, 0u, kRxDescAmsduParserErr,
                   0x0800u);
      prepAmsduSub(175u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xb3u, 0u, 0u, 0u, 0x0800u);
      pushReo(173u, kDpMsduFirst);
      pushReo(174u, 0u);
      pushReo(175u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      gotTags.clear();
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t) {
                   assert(dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true));
                   gotTags.push_back(frame[14]);
                 }, true) == 3u);
      assert(gotTags.size() == 1u && gotTags[0] == 0xb1u && !dp.rxAmsduActive && !dp.rxAmsduMpdu.addrValid);

      // (f2.7) dpTxStop clears saved rxAmsduMpdu so a subsequent orphaned sub1 (even poisoned valid) is dropped.
      prepAmsduSub(176u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xc1u, 0u, 0u, 0u, 0x0800u);
      pushReo(176u, kDpMsduFirst);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) {}, true) == 1u);
      assert(dp.rxAmsduActive && dp.rxAmsduMpdu.addrValid);
      dpTxStop(dp);
      assert(!dp.rxAmsduActive && !dp.rxAmsduMpdu.addrValid);
      prepAmsduSub(177u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xc2u, 0u, 0u, 0u, 0x0800u);
      pushReo(177u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++calls; }, true) == 1u);
      assert(calls == 0u);

      // (f2.8) Cross-mode dpAwdlRx(dp, false / true) transition clears rxAmsduActive/rxAmsduMpdu so a sub0 rejected by
      // dpAllowEn0Frame at a poll boundary cannot leak sub1 into unfiltered dpPoll (and vice versa).
      prepAmsduSub(178u, true, false, kRxMpduCoreAddrValid | kRxMpduFromDs, staSelf, apBssid, srcMac, 0x0288u, 7u, 0u,
                   0xd1u, 0u, 0u, 0u, 0x0800u);
      pushReo(178u, kDpMsduFirst);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      rejected = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *, uint32_t) {
                   assert(!dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true));
                   ++rejected;
                 }, true) == 1u);
      assert(rejected == 1u && dp.rxAmsduActive);
      dpAwdlRx(dp, false);
      assert(!dp.rxAmsduActive && !dp.rxAmsduMpdu.addrValid);
      prepAmsduSub(179u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xd2u, 0u, 0u, 0u, 0x0800u);
      pushReo(179u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPoll(dp, io, [&](uint32_t, const uint8_t *, uint32_t, uint32_t) { ++calls; }) == 1u);
      assert(calls == 0u);

      // Reverse transition (dpPoll -> dpAwdlRx(true) -> dpPollEx) is equally fail-closed and restores dpAwdlRx(true).
      prepAmsduSub(180u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xd3u, 0u, 0u, 0u, 0x0800u);
      pushReo(180u, kDpMsduFirst);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPoll(dp, io, [&](uint32_t, const uint8_t *, uint32_t, uint32_t) { ++calls; }) == 1u);
      assert(calls == 1u && dp.rxAmsduActive);
      dpAwdlRx(dp, true);
      assert(!dp.rxAmsduActive && !dp.rxAmsduMpdu.addrValid);
      prepAmsduSub(181u, false, true, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xd4u, 0u, 0u, 0u, 0x0800u);
      pushReo(181u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++calls; }, true) == 1u);
      assert(calls == 0u);

      // (f2.9) An A-MSDU split over two polls of REO2SW1 keeps its later subframes when REO2SW0 or WBM2SW3 passes another
      // MPDU in between: the reorder unit sends a whole MPDU to one ring.
      auto pushReoExc = [&](uint32_t cookie, uint32_t info0) {
        const uint32_t head = dpdetail::slotOf(dp.reoExc, *dp.reoExc.theirs);
        uint8_t *e = dp.reoExc.va + head * dp.reoExc.words * 4;
        std::memset(e, 0, dp.reoExc.words * 4);
        const uint64_t mb = rx.refillBus[cookie];
        put32(e + 0, uint32_t(mb));
        put32(e + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (cookie << 12));
        put32(e + 28, info0);
        *dp.reoExc.theirs = ((head + 1u) % dp.reoExc.entries) * dp.reoExc.words;
      };
      prepAmsduSub(182u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xe1u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(183u, false, false, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0xe2u, 0u, 0u, 0u, 0x0800u);
      pushReo(182u, kDpMsduFirst);
      pushReoExc(183u, 0u);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++calls; }, true) == 2u);
      assert(calls == 1u && dp.rxAmsduActive && dp.rxAmsduMpdu.addrValid);
      prepAmsduSub(184u, false, true, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0xe3u, 0u, 0u, 0u, 0x0800u);
      pushReo(184u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *, uint32_t) {
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true)) ++calls;
                 }, true) == 1u);
      assert(calls == 1u && !dp.rxAmsduActive);

      prepAmsduSub(185u, true, false, kGoodWpa2, staSelf, apBssid, srcMac, 0x4288u, 7u, 0u, 0xe4u, 0u, 0u, 0u, 0x0800u);
      prepAmsduSub(186u, false, false, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0xe5u, 0u, 0u, 0u, 0x0800u);
      pushReo(185u, kDpMsduFirst);
      pushRel(186u, kDpRelSrcReo | (1u << 24) | (1u << 26));
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(dp, io, [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++calls; }, true) == 2u);
      assert(calls == 1u && dp.rxAmsduActive && dp.rxAmsduMpdu.addrValid);
      prepAmsduSub(187u, false, true, 0u, otherSta, otherSta, otherSta, 0u, 0u, 0u, 0xe6u, 0u, 0u, 0u, 0x0800u);
      pushReo(187u, kDpMsduLast);
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;
      calls = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *, uint32_t) {
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true)) ++calls;
                 }, true) == 1u);
      assert(calls == 1u && !dp.rxAmsduActive);
    }

    // (g) Multi-buffer kDpMsduContinuation raw A-MSDU coalescing + 1-buffer raw A-MSDU deaggregation.
    const uint8_t awdlSelf[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0x01};
    const uint8_t awdlPeer[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0x02};
    AwdlRxFilter awdlF;
    awdlF.enabled = true;
    macCopy(awdlF.selfMac, awdlSelf);
    macCopy(awdlF.bssid, kAwdlDefaultBssid);

    // Helper: build a raw 802.11 QoS A-MSDU (FC=0x0088, QoS bit 7 = 0x80) containing `subPayloads`.
    auto buildRawAmsdu = [&](const std::vector<std::vector<uint8_t>> &subPayloads, bool withRfc1042) {
      std::vector<uint8_t> mpdu(26u, 0u);
      mpdu[0] = 0x88u;  // QoS Data
      mpdu[1] = 0x00u;  // ToDS=0, FromDS=0, Protected=0
      macCopy(mpdu.data() + 4, awdlSelf);
      macCopy(mpdu.data() + 10, awdlPeer);
      macCopy(mpdu.data() + 16, kAwdlDefaultBssid);
      mpdu[24] = 0x80u;  // QoS Control: A-MSDU Present
      for (size_t si = 0; si < subPayloads.size(); ++si) {
        const auto &pl = subPayloads[si];
        const bool wrapRfc = withRfc1042 && (kAwdlSnapAndDataBytes + pl.size() > 1500u);
        const uint16_t innerLen = uint16_t(kAwdlSnapAndDataBytes + pl.size());
        const uint16_t subLen = uint16_t(innerLen + (wrapRfc ? 8u : 0u));
        const size_t start = mpdu.size();
        mpdu.resize(start + 14u + subLen, 0u);
        macCopy(mpdu.data() + start, awdlSelf);
        macCopy(mpdu.data() + start + 6, awdlPeer);
        mpdu[start + 12] = uint8_t(subLen >> 8);
        mpdu[start + 13] = uint8_t(subLen & 0xffu);
        size_t pos = start + 14u;
        if (wrapRfc) {
          std::memcpy(mpdu.data() + pos, kRfc1042SnapPrefix, 6u);
          mpdu[pos + 6] = uint8_t(innerLen >> 8);
          mpdu[pos + 7] = uint8_t(innerLen & 0xffu);
          pos += 8u;
        }
        std::memcpy(mpdu.data() + pos, kAwdlAppleSnap, sizeof(kAwdlAppleSnap));
        pos += sizeof(kAwdlAppleSnap);
        mpdu[pos + 0] = 0x03u;
        mpdu[pos + 1] = 0x04u;
        mpdu[pos + 2] = uint8_t(si + 1u);
        mpdu[pos + 3] = 0x00u;
        mpdu[pos + 6] = 0x86u;
        mpdu[pos + 7] = 0xddu;
        pos += kAwdlDataHdrBytes;
        std::memcpy(mpdu.data() + pos, pl.data(), pl.size());
        if (si + 1u < subPayloads.size()) {
          const size_t subTotal = 14u + subLen;
          const size_t pad4 = (4u - (subTotal & 3u)) & 3u;
          mpdu.resize(mpdu.size() + pad4, 0u);
        }
      }
      mpdu.resize(mpdu.size() + 4u, 0xaau);  // 4-byte raw 802.11 FCS
      return mpdu;
    };

    // (g1) 1-buffer raw A-MSDU with two small subframes (64 B + 71 B, unaligned -> exercises 4-byte pad).
    {
      std::vector<uint8_t> p1(64u, 0x11u), p2(71u, 0x22u);
      auto mpdu = buildRawAmsdu({p1, p2}, false);
      DpRxMeta m;
      m.decap = kRxDecapRaw;
      m.addrValid = false;
      std::vector<uint32_t> lens;
      assert(awdlForEachRxData(m, mpdu.data(), uint32_t(mpdu.size()), awdlF, [&](const AwdlRxData &v) {
        assert(v.fromAmsdu && v.etherType == 0x86ddu);
        lens.push_back(v.payloadLen);
      }));
      assert(lens.size() == 2u && lens[0] == 64u && lens[1] == 71u);
      // Encrypted or wrong-BSSID A-MSDU is rejected.
      mpdu[1] = 0x40u;
      assert(!awdlForEachRxData(m, mpdu.data(), uint32_t(mpdu.size()), awdlF, [&](const AwdlRxData &) {}));
    }

    // (g2) 2-buffer kDpMsduContinuation raw A-MSDU carrying TWO full-MTU 1500 B IPv6 payloads (with RFC1042 SNAP)
    //      through kHttErrDst -> coalesced cleanly, BOTH 1500 B frames extracted, never delivered to en0!
    {
      std::vector<uint8_t> p1(1500u, 0x33u), p2(1500u, 0x44u);
      p1[0] = 0x60u; p1[1499] = 0x91u;
      p2[0] = 0x60u; p2[1499] = 0x92u;
      const auto mpdu = buildRawAmsdu({p1, p2}, true);
      assert(mpdu.size() > (kRxBufferBytes - kRxDescBytes));  // > 1656 B -> must span 2 RX buffers
      const uint32_t l3Pad = 2u;
      const uint32_t firstCap = kRxBufferBytes - kRxDescBytes - l3Pad;
      const uint32_t remBytes = uint32_t(mpdu.size()) - firstCap;
      assert(remBytes > 0u && remBytes <= (kRxBufferBytes - kRxDescBytes));

      const uint32_t c0 = 60u, c1 = 61u, lid = 60u;
      uint8_t *b0 = rx.refillVa[c0], *b1 = rx.refillVa[c1];
      std::memset(b0, 0, kRxBufferBytes);
      std::memset(b1, 0, kRxBufferBytes);
      // Buffer 0 has payload at kRxDescBytes + l3Pad and msdu_done = 0 (hardware sets msdu_done only on last buffer).
      std::memcpy(b0 + kRxDescBytes + l3Pad, mpdu.data(), firstCap);
      // Buffer 1 has remaining payload at kRxDescBytes and complete msdu_end (msdu_done, totalLen, l3Pad, decap=RAW).
      // Poison b1's mpdu_start with stale encrypted FromDS en0 flags (as happens when a recycled en0 buffer is
      // reused as a continuation buffer where hardware does not rewrite mpdu_start): deliverCoalescedEx() must
      // read mpdu_start from vas[0] so stale flags on b1 never drop valid AWDL A-MSDUs, and httRefillFlush()
      // must clear kRxDescMpduInfo4 before reposting to hardware.
      std::memcpy(b1 + kRxDescBytes, mpdu.data() + firstCap, remBytes);
      put32(b1 + kRxDescMpduInfo4, kRxMpduCoreAddrValid | kRxMpduFromDs | kRxMpduEncrypted);
      put32(b1 + kRxDescInfo14, kRxDescMsduDone);
      put32(b1 + kRxDescInfo13, 1u << 29);  // DECRYPT bit tolerated for unencrypted AWDL raw frame
      put32(b1 + kRxDescInfo10, uint32_t(mpdu.size()));
      put32(b1 + kRxDescInfo11, kRxDecapRaw << kRxDescDecapShift);
      b1[kRxDescInfo5 + 0] = uint8_t((kRxDescLastMsdu | (l3Pad << kRxDescL3PadShift)) & 0xffu);
      b1[kRxDescInfo5 + 1] = uint8_t(((kRxDescLastMsdu | (l3Pad << kRxDescL3PadShift)) >> 8) & 0xffu);

      uint8_t *lk = dp.linkVa + uint64_t(lid) * kDpLinkDescBytes;
      std::memset(lk, 0, kDpLinkDescBytes);
      auto putDet = [&](uint32_t slot, uint32_t cookie, uint32_t info0) {
        uint8_t *det = lk + kDpLinkMsduAt + slot * kDpLinkMsduBytes;
        const uint64_t mb = rx.refillBus[cookie];
        put32(det + 0, uint32_t(mb));
        put32(det + 4, (uint32_t(mb >> 32) & 0xffu) | (kDpRbmSw1 << 8) | (cookie << 12));
        put32(det + kDpLinkMsduInfoAt, info0);
      };
      putDet(0u, c0, kDpMsduFirst | kDpMsduContinuation);
      putDet(1u, c1, kDpMsduLast);

      uint8_t *ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      const uint64_t lb = dp.linkBus + uint64_t(lid) * kDpLinkDescBytes;
      put32(ent + 0, uint32_t(lb));
      put32(ent + 4, (uint32_t(lb >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (lid << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
      *dp.linkReturn.theirs = dp.linkReturn.ours * dp.linkReturn.words;
      *rx.ring[kHttRefill].tail = rx.ring[kHttRefill].ours * rx.ring[kHttRefill].entryWords;

      const uint32_t coalBefore = dp.st.errDstCoalesced;
      const uint32_t recBefore2 = dp.st.errDstBufRecycled;
      const uint32_t retBefore2 = dp.st.excLinksReturned;
      std::vector<std::pair<uint32_t, uint8_t>> got;
      uint32_t en0Leaked = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind kind, const DpRxMeta &meta, const uint8_t *frame, uint32_t length) {
                   assert(kind == kDpRxOther && meta.fromErrDst);
                   if (dpAllowEn0Frame(kind, meta, true, true, apBssid, staSelf, true)) ++en0Leaked;
                   assert(awdlForEachRxData(meta, frame, length, awdlF, [&](const AwdlRxData &v) {
                     assert(v.fromAmsdu && v.strippedRfc1042 && v.etherType == 0x86ddu);
                     got.push_back({v.payloadLen, v.payload[v.payloadLen - 1u]});
                   }));
                 }, true) == 1u);
      assert(en0Leaked == 0u);
      assert(dp.st.errDstCoalesced == coalBefore + 1u);
      assert(dp.st.errDstBufRecycled == recBefore2 + 2u);
      assert(dp.st.excLinksReturned == retBefore2 + 1u);
      assert(got.size() == 2u && got[0].first == 1500u && got[0].second == 0x91u && got[1].first == 1500u &&
             got[1].second == 0x92u);
      assert(dpdetail::get32(b1 + kRxDescInfo14) == 0u && dpdetail::get32(b1 + kRxDescMpduInfo4) == 0u);

      // (g3) Malformed / truncated continuation (missing final cont=0 buffer) increments errDstCoalesceDrop
      //      and still recycles buffer + returns link descriptor without delivering anything.
      std::memset(lk, 0, kDpLinkDescBytes);
      putDet(0u, c0, kDpMsduFirst | kDpMsduContinuation);
      ent = errors.va + errors.ours * errors.entryWords * 4;
      std::memset(ent, 0, errors.entryWords * 4);
      put32(ent + 0, uint32_t(lb));
      put32(ent + 4, (uint32_t(lb >> 32) & 0xffu) | (kDpRbmIdleDescDev0 << 8) | (lid << 12));
      put32(ent + kDpEntrInfo1At, kDpEntrPushRouting);
      *errors.head = ((errors.ours + 1u) % errors.entries) * errors.entryWords;
      const uint32_t dropBefore = dp.st.errDstCoalesceDrop;
      uint32_t spurious = 0;
      assert(dpPollEx(
                 dp, io,
                 [&](DpRxKind, const DpRxMeta &, const uint8_t *, uint32_t) { ++spurious; }, true) == 1u);
      assert(spurious == 0u && dp.st.errDstCoalesceDrop == dropBefore + 1u);
      assert(dp.st.errDstBufRecycled == recBefore2 + 3u && dp.st.excLinksReturned == retBefore2 + 2u);
    }
  }
  // Verify httBuildRxSelection toggles MD/MO data bits (19,20,22,23) only when awdlRx is enabled.
  {
    uint8_t selOff[kHttRxSelectionWords * 4] = {};
    uint8_t selOn[kHttRxSelectionWords * 4] = {};
    assert(httBuildRxSelection(selOff, sizeof selOff, 0, false) == sizeof selOff);
    assert(httBuildRxSelection(selOn, sizeof selOn, 0, true) == sizeof selOn);
    const uint32_t w5Off = dpdetail::get32(selOff + 4 * 5);
    const uint32_t w5On = dpdetail::get32(selOn + 4 * 5);
    assert(w5Off == (kHttRxSelDataMcast | kHttRxSelDataUcast | kHttRxSelDataNull));
    assert(w5On == (w5Off | kHttRxSelDataAwdl));
  }
  std::free(window);
}

static void testDeterministicPeerLifecycle()
{
  WifiPeerTable t;
  const uint8_t staAp[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
  const uint8_t macA[6] = {0x02, 0xaa, 0x01, 0x02, 0x03, 0x04};

  const int staIdx = t.beginCreate(0, staAp);
  assert(staIdx == 0);
  assert(t.onPeerMap(0, staAp, 1, 0x10, 0x2, true));

  // Duplicate MAC across VDEVs rejected.
  assert(t.beginCreate(1, staAp) < 0);

  // AWDL peer create -> active -> TX in flight -> flush blocks delete until drained -> BOTH unmap + deleteResp required.
  const int awdlIdx = t.beginCreate(1, macA);
  assert(awdlIdx == 1);
  assert(!t.canSubmitTx(awdlIdx));
  assert(t.onPeerMap(1, macA, 2, 0x20, 0x3, true));
  assert(t.canSubmitTx(awdlIdx));
  t.onTxSubmit(2);
  t.onTxSubmit(2);
  assert(t.beginFlush(1, macA));
  assert(!t.canSubmitTx(awdlIdx));
  assert(!t.readyForDelete(awdlIdx));
  t.onTxComplete(2);
  assert(!t.readyForDelete(awdlIdx));
  t.onTxComplete(2);
  assert(t.readyForDelete(awdlIdx));
  assert(t.beginDelete(awdlIdx));

  // Arrival of only HTT_PEER_UNMAP2 does NOT free the slot yet.
  assert(!t.onPeerUnmap(2, macA));
  assert(t.vdevCount(1) == 1u);
  // Arrival of WMI_PEER_DELETE_RESP completes teardown and frees the slot; STA peer untouched.
  assert(t.onPeerDeleteResp(1, macA));
  assert(t.vdevCount(1) == 0u && t.vdevCount(0) == 1u);

  // Reverse arrival order (WMI_PEER_DELETE_RESP first, then HTT_PEER_UNMAP2) also frees cleanly.
  const int idx2 = t.beginCreate(1, macA);
  assert(idx2 >= 0 && t.onPeerMap(1, macA, 3, 0x21, 0x4, true));
  assert(t.beginFlush(1, macA) && t.beginDelete(idx2));
  assert(!t.onPeerDeleteResp(1, macA));
  assert(t.onPeerUnmap(3, macA));
  assert(t.vdevCount(1) == 0u && t.usedCount() == 1u);

  // Late HTT_PEER_MAP arriving while Flushing must keep TX blocked and still wait for HTT_PEER_UNMAP.
  const uint8_t macB[6] = {0x02, 0xaa, 0x05, 0x06, 0x07, 0x08};
  const int idx3 = t.beginCreate(1, macB);
  assert(idx3 >= 0 && t.beginFlush(1, macB));
  assert(t.onPeerMap(1, macB, 4, 0x22, 0x5, true));
  assert(!t.canSubmitTx(idx3));
  assert(t.beginDelete(idx3));
  assert(!t.onPeerDeleteResp(1, macB));
  assert(t.vdevCount(1) == 1u);
  assert(t.onPeerUnmap(4, macB));
  assert(t.vdevCount(1) == 0u && t.usedCount() == 1u);

  // Late HTT_PEER_MAP arriving after beginDelete() clears premature unmapSeen=true and waits for HTT_PEER_UNMAP.
  const uint8_t macC[6] = {0x02, 0xaa, 0x09, 0x0a, 0x0b, 0x0c};
  const int idx4 = t.beginCreate(1, macC);
  assert(idx4 >= 0 && t.beginFlush(1, macC) && t.beginDelete(idx4));
  assert(t.onPeerMap(1, macC, 5, 0x23, 0x6, true));
  assert(!t.canSubmitTx(idx4));
  assert(!t.onPeerDeleteResp(1, macC));
  assert(t.vdevCount(1) == 1u);
  assert(t.onPeerUnmap(5, macC));
  assert(t.vdevCount(1) == 0u && t.usedCount() == 1u);
}

}  // namespace

int main()
{
  testWmiMgmtRxTsfAndPeerFlush();
  testAwdlFramingAndRxClassifier();
  testAwdlRx();
  testDeterministicPeerLifecycle();
  std::puts("awdl_radio_host: WMI TSF/flush, AWDL SNAP/RFC1042, AWDL receive, A-MSDU, and deterministic peer lifecycle PASS");
  return 0;
}
