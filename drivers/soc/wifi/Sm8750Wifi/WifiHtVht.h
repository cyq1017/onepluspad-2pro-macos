// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Wifi level 7: HT and VHT (sm8750-wifi-phy, boot 10r). Boot 10q measured about 24 Mbit/s of TCP over the legacy
// association every level up to 10q made: the 54 Mbit/s rate's ceiling. This header decides, from the access point's elements as
// its frames carried them (WifiWmi.h ScanEntry) and from what this station can do (two chains, LDPC, short guard intervals, 20,
// 40 and 80 MHz), what the association offers and what the firmware is told about the peer: the mode, the bandwidth and its
// centre frequency, the peer's flags, its HT capabilities and rates, its VHT capabilities and rate maps, the rate-control
// capabilities. The rules are 802.11's (the capability and operation elements) and the firmware's own (the facts of its peer
// association command, read from the Ubuntu tree's behaviour: docs/drivers/wifi.md section 3); no code of that tree is here.
//
// The receive block-ack agreements these associations need are WifiBa.h's (boot 10s; 10r without them: 4.3 Mbit/s). What is
// left for later: HE, 160 MHz.
#pragma once
#include <stdint.h>
#include "WifiHw.h"
#include "WifiWmi.h"
#include "WifiAssoc.h"

namespace sm8750wifi {

// What this station offers (the association request's elements): HT with LDPC, both short guard intervals, 20/40 MHz, SM power
// save off, one receive STBC stream, MCS 0-15 (two streams), A-MPDUs up to 64 KiB; VHT with receive LDPC, the 80 MHz short guard
// interval, one receive STBC stream, MCS 0-9 on two streams, A-MPDUs up to 64 KiB.
constexpr uint16_t kOwnHtCap = kDot11HtCapLdpc | kDot11HtCap40 | kDot11HtCapSmPsDisabled | kDot11HtCapSgi20 | kDot11HtCapSgi40 |
                               (1u << kDot11HtCapRxStbcShift);
constexpr uint8_t kOwnAmpduParams = 0x03;   // the largest A-MPDU 2^(13+3)-1 bytes, no minimum spacing
constexpr uint32_t kOwnVhtCap = kDot11VhtCapRxLdpc | kDot11VhtCapSgi80 | kDot11VhtCapRxStbc1 | (3u << kDot11VhtCapAmpduShift);
constexpr uint16_t kOwnVhtMcsMap = 0xfffa;  // streams 1 and 2: MCS 0-9; 3-8: none

// Derive advertised VHT capabilities from firmware WMI_TAG_MAC_PHY_CAPABILITIES.vht_cap_info_5g (ath12k/wmi.c:528,
// ath12k/mac.c:8575), restricted to non-TXBF capabilities implemented by this station. Falls back to kOwnVhtCap when 0.
inline uint32_t ownVhtCapFromFw(uint32_t fwVhtCaps)
{
  if (!fwVhtCaps) return kOwnVhtCap;
  uint32_t cap = fwVhtCaps & (kDot11VhtCapMaxMpduMask | kDot11VhtCapRxLdpc | kDot11VhtCapSgi80 | kDot11VhtCapAmpduMask);
  if ((cap & kDot11VhtCapMaxMpduMask) == kDot11VhtCapMaxMpduMask)
    cap = (cap & ~kDot11VhtCapMaxMpduMask) | kDot11VhtCapMaxMpdu11454;  // code 3 is reserved in IEEE 802.11ac
  if (fwVhtCaps & kDot11VhtCapRxStbcMask) cap |= kDot11VhtCapRxStbc1;
  return cap;
}

enum PhyKind : uint32_t { kPhyLegacy = 0, kPhyHt = 1, kPhyVht = 2, kPhyHe = 3 };

struct PhyChoice {
  uint32_t kind = kPhyLegacy;       // what is used (the wish limited by the network and the band)
  bool qos = false, bw40 = false, bw80 = false, ht40Above = false;
  uint32_t phyMode = kWmiModeLegacy5;
  uint32_t centerFreq = 0;          // the operating width's centre (0: the channel's own)
  uint32_t peerFlags = 0, htCaps = 0, maxMpdu = 0, mpduDensity = 0, rateCaps = 0, nss = 1, vhtCaps = 0, ownVhtCap = kOwnVhtCap;
  uint8_t htRates[16] = {};
  uint32_t htRateCount = 0;
  // the VHT rate set as the firmware reads it (its "receive" is the peer's transmit: the field names are the wire's)
  uint32_t vhtRxMaxRate = 0, vhtRxMcs = 0, vhtTxMaxRate = 0, vhtTxMcs = 0;
  // HE negotiation (level 7 sm8750-wifi-phy=3)
  bool bw160 = false;
  uint32_t centerFreq2 = 0, heOpParams = 0, heMuMode = 0, heBwRxNssOverride = 0;
  uint32_t peerHeMcsCount = 0, wideNss = 0;
  HeCaps ownHe, peerHe;
  const char *why = "";             // why the wish was cut down (the log says it)
};

namespace phydetail {
inline uint16_t get16(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }
inline uint32_t get32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
// The HT minimum MPDU spacing code (0-7) in microseconds, as the firmware takes it.
inline uint32_t densityUs(uint32_t code)
{
  static const uint8_t kUs[8] = {0, 1, 1, 1, 2, 4, 8, 16};
  return kUs[code & 7];
}
// A VHT MCS map limited to this station's (the lower of the two per stream; 3 is "none").
inline uint16_t vhtLimit(uint16_t theirs, uint16_t ours)
{
  uint16_t out = 0;
  for (unsigned s = 0; s < 8; ++s) {
    const unsigned a = (theirs >> (2 * s)) & 3, b = (ours >> (2 * s)) & 3;
    const unsigned v = (a == 3 || b == 3) ? 3 : (a < b ? a : b);
    out = uint16_t(out | v << (2 * s));
  }
  return out;
}
}  // namespace phydetail

// The choice: `wish` the most wanted (kPhyLegacy, kPhyHt, kPhyVht), `chains` this radio's (1 or 2), `band5` and `freq` the
// channel's. HT needs the network's HT capability and operation elements and WMM; VHT needs 5 GHz and its VHT capability and
// operation elements as well. 40 MHz needs the network's HT operation to name a secondary channel and its HT capability to allow
// 40 MHz; 80 MHz needs a valid primary 80 MHz centre in its VHT operation (heCenters()).
inline PhyChoice phyChoose(const ScanEntry &net, uint32_t wish, uint32_t chains, bool band5, uint32_t freq,
                           uint32_t fwVhtCaps = 0)
{
  using namespace phydetail;
  PhyChoice c;
  c.ownVhtCap = ownVhtCapFromFw(fwVhtCaps);
  c.phyMode = band5 ? kWmiModeLegacy5 : kWmiModeLegacy24;
  if (wish == kPhyLegacy) return c;
  if (!net.htCapSeen || !net.htOpSeen) {
    c.why = "the network sends no HT capability or operation element";
    return c;
  }
  if (!net.wmm) {
    c.why = "the network does not speak WMM (HT needs QoS)";
    return c;
  }
  const uint32_t streams = chains >= 2 ? 2 : 1;
  // ---- HT: the network's capability masked by ours
  const uint16_t apHt = get16(net.htCap);
  const uint8_t apAmpdu = net.htCap[2];
  const uint8_t *apRx = net.htCap + 3;   // the supported MCS set: the receive bitmask first
  c.kind = kPhyHt;
  c.qos = true;
  c.htCaps = apHt & uint16_t(kOwnHtCap | kDot11HtCapSmPsMask | kDot11HtCapTxStbc | kDot11HtCapRxStbcMask);
  c.maxMpdu = (1u << (13 + (apAmpdu & 3))) - 1;
  c.mpduDensity = densityUs((apAmpdu >> 2) & 7);
  c.peerFlags = kWmiPeerFlagHt;
  c.rateCaps = kWmiRcHt;
  if (apHt & kOwnHtCap & kDot11HtCapLdpc) c.peerFlags |= kWmiPeerFlagLdpc;
  if (apHt & (kDot11HtCapSgi20 | kDot11HtCapSgi40)) c.rateCaps |= kWmiRcSgi;
  if (apHt & kDot11HtCapTxStbc) {
    c.rateCaps |= kWmiRcTxStbc;
    c.peerFlags |= kWmiPeerFlagStbc;
  }
  if (apHt & kDot11HtCapRxStbcMask) {
    c.rateCaps |= ((apHt & kDot11HtCapRxStbcMask) >> kDot11HtCapRxStbcShift) << kWmiRcRxStbcShift;
    c.peerFlags |= kWmiPeerFlagStbc;
  }
  switch (apHt & kDot11HtCapSmPsMask) {
  case kDot11HtCapSmPsStatic: c.peerFlags |= kWmiPeerFlagStaticMimoPs; break;
  case kDot11HtCapSmPsDynamic: c.peerFlags |= kWmiPeerFlagDynMimoPs; break;
  case kDot11HtCapSmPsDisabled: c.peerFlags |= kWmiPeerFlagSpatialMux; break;
  default: break;
  }
  uint32_t maxStream = 0;
  for (uint32_t i = 0; i < 8 * streams; ++i)
    if (apRx[i / 8] & (1u << (i % 8))) {
      c.htRates[c.htRateCount++] = uint8_t(i);
      maxStream = i / 8 + 1;
    }
  if (!c.htRateCount) {   // MCS 0-7 are every HT station's (the firmware refuses an HT peer without rates)
    for (uint32_t i = 0; i < 8; ++i) c.htRates[c.htRateCount++] = uint8_t(i);
    maxStream = 1;
  }
  c.nss = maxStream;
  if (apRx[1]) c.rateCaps |= kWmiRcDs;
  // 40 MHz: a secondary channel above (1) or below (3) in the HT operation, 40 MHz in the network's capability
  const uint32_t secondary = net.htOp[1] & 3;
  if ((apHt & kDot11HtCap40) && (net.htOp[1] & 0x04) && (secondary == 1 || secondary == 3)) {
    c.bw40 = true;
    c.ht40Above = secondary == 1;
    c.peerFlags |= kWmiPeerFlag40;
    c.rateCaps |= kWmiRcCw40;
    c.centerFreq = c.ht40Above ? freq + 10 : freq - 10;
  }
  c.phyMode = band5 ? (c.bw40 ? kWmiModeHt40 : kWmiModeHt20) : (c.bw40 ? kWmiModeHt40G : kWmiModeHt20G);
  if (wish < kPhyVht) return c;
  if (!band5) {
    c.why = "VHT is 5 GHz's";
    return c;
  }
  if (!net.vhtCapSeen || !net.vhtOpSeen) {
    c.why = "the network sends no VHT capability or operation element";
    return c;
  }
  // ---- VHT
  const uint32_t apVht = get32(net.vhtCap);
  const uint16_t apRxMap = get16(net.vhtCap + 4), apRxHighest = get16(net.vhtCap + 6) & 0x1fff;
  const uint16_t apTxMap = get16(net.vhtCap + 8), apTxHighest = get16(net.vhtCap + 10) & 0x1fff;
  c.kind = kPhyVht;
  c.peerFlags |= kWmiPeerFlagVht;
  c.vhtCaps = apVht;
  const uint32_t vhtAmpdu = (apVht & kDot11VhtCapAmpduMask) >> kDot11VhtCapAmpduShift;
  const uint32_t vhtMax = (1u << (13 + vhtAmpdu)) - 1;
  if (vhtMax > c.maxMpdu) c.maxMpdu = vhtMax;
  uint32_t vhtStreams = 0;
  const uint16_t rxLimited = vhtLimit(apRxMap, kOwnVhtMcsMap);
  for (unsigned s = 0; s < 8; ++s)
    if (((rxLimited >> (2 * s)) & 3) != 3) vhtStreams = s + 1;
  if (vhtStreams) c.nss = vhtStreams;
  // the wire's fields: its receive pair is the peer's transmit capability, its transmit pair the peer's receive one
  c.vhtRxMaxRate = apTxHighest;
  c.vhtRxMcs = vhtLimit(apTxMap, kOwnVhtMcsMap);
  c.vhtTxMaxRate = apRxHighest;
  c.vhtTxMcs = rxLimited;
  // 80 MHz: primary 80 MHz centre from VHT Operation (handles width=2 160 MHz encoding where seg0 is the 160 MHz centre).
  const HeCenters vc = heCenters(freq, net.vhtOp);
  if (vc.primary80) {
    c.bw80 = true;
    c.peerFlags |= kWmiPeerFlag80;
    c.centerFreq = vc.primary80;
    c.ht40Above = c.bw40 && c.ht40Above;
  }
  c.phyMode = c.bw80 ? kWmiModeVht80 : c.bw40 ? kWmiModeVht40 : kWmiModeVht20;
  return c;
}

inline const char *phyKindName(uint32_t kind)
{
  return kind == kPhyHe ? "HE" : kind == kPhyVht ? "VHT" : kind == kPhyHt ? "HT" : "legacy";
}

inline unsigned heCommonNss(uint16_t rx, uint16_t tx)
{
  unsigned n = 0;
  while (n < 8 && ((rx >> (2 * n)) & 3u) != 3u && ((tx >> (2 * n)) & 3u) != 3u) ++n;
  return n;
}

// Negotiates 5 GHz HE80/HE160 (or HE40/HE20 when narrower) on top of HT/VHT choice, falling back to VHT/HT/legacy
// when wish < kPhyHe, firmware lacks 11ax/EXT caps, regulatory forbids 11ax, or the AP does not speak HE.
inline PhyChoice phyChoose(const ScanEntry &net, uint32_t wish, uint32_t chains, bool band5, uint32_t freq,
                           const HeRadio *heRadio, bool svc11ax, const RegDomain *reg, bool allowRadar,
                           uint32_t fwVhtCaps = 0)
{
  const uint32_t vhtCaps = (heRadio && heRadio->vht5) ? heRadio->vht5 : fwVhtCaps;
  PhyChoice c = phyChoose(net, wish, chains, band5, freq, vhtCaps);
  if (wish < kPhyHe || !band5 || !svc11ax || !heRadio || !heRadio->caps.seen || !c.qos) return c;
  if (!net.he.seen || !net.heOp.seen) {
    c.why = "the network sends no HE capability or operation element";
    return c;
  }
  if (reg && reg->seen && (reg->phyBitmap & kRegPhyBitmapNo11ax)) {
    c.why = "the regulatory domain disables 11ax";
    return c;
  }
  const uint32_t primaryCh = (freq >= 5000) ? (freq - 5000) / 5 : 0;
  if (net.htPrimary && net.htPrimary != primaryCh) {
    c.why = "AP HT primary channel disagrees with BSS frequency";
    return c;
  }

  HeCenters centers = net.vhtOpSeen ? heCenters(freq, net.vhtOp) : HeCenters{};
  if (net.heOp.params & (1u << 14)) {
    const HeCenters emb = heCenters(freq, net.heOp.vht);
    if (!net.vhtOpSeen) centers = emb;
    else if (centers.primary80 != emb.primary80 || centers.wide != emb.wide) {
      c.why = "HE and VHT operation centres disagree";
      return c;
    }
  }

  const uint32_t streams = chains >= 2 ? 2 : 1;
  HeCaps own = heRadio->caps;
  own.rx[0] = wmiHeMcs(own.rx[0], streams);
  own.tx[0] = wmiHeMcs(own.tx[0], streams);
  own.rx[1] = wmiHeMcs(own.rx[1], streams);
  own.tx[1] = wmiHeMcs(own.tx[1], streams);

  HeCaps peer = net.he;
  for (unsigned i = 0; i < 2; ++i) {
    peer.rx[i] = phydetail::vhtLimit(peer.rx[i], own.tx[i]);
    peer.tx[i] = phydetail::vhtLimit(peer.tx[i], own.rx[i]);
  }
  // Verify BSS Basic HE-MCS and NSS Set in both directions (IEEE 802.11ax 27.1).
  for (unsigned i = 0; i < 8; ++i) {
    const unsigned req = (net.heOp.basic >> (2 * i)) & 3u;
    const unsigned rx = (peer.rx[0] >> (2 * i)) & 3u, tx = (peer.tx[0] >> (2 * i)) & 3u;
    if (req != 3u && (rx == 3u || tx == 3u || rx < req || tx < req)) {
      c.why = "station does not meet BSS basic HE MCS";
      return c;
    }
  }
  const uint32_t nss80 = heCommonNss(peer.rx[0], peer.tx[0]);
  if (!nss80) {
    c.why = "no common HE MCS streams";
    return c;
  }

  RegChannel regLim;
  auto regOk = [&](unsigned center, unsigned width) {
    return !reg || !reg->seen || regBondedBand(*reg, center, width, allowRadar, regLim);
  };

  // Preserve 40 MHz center from HT op before narrowing if 80/160 MHz is selected or unavailable.
  const uint32_t ht40Center = c.bw40 ? (c.ht40Above ? freq + 10 : freq - 10) : 0;
  const uint32_t wideNss = heCommonNss(peer.rx[1], peer.tx[1]);
  const bool htPairOk = !centers.primary80 || (c.bw40 && ht40Center == (freq < centers.primary80 ? centers.primary80 - 20 : centers.primary80 + 20));
  bool picked = false;
  if (centers.primary80 && htPairOk && centers.wide && wideNss &&
      (own.phy[0] & peer.phy[0] & kHePhyCap0Bw160) &&
      heRadio->covers(centers.wide, 160) && regOk(centers.wide, 160)) {
    c.bw80 = true;
    c.bw160 = true;
    c.phyMode = kWmiModeHe160;
    c.centerFreq = centers.primary80;
    c.centerFreq2 = centers.wide;
    c.peerFlags |= kWmiPeerFlagHe | kWmiPeerFlag80 | kWmiPeerFlag160Mhz;
    c.wideNss = wideNss;
    c.peerHeMcsCount = 2;
    c.heBwRxNssOverride = (1u << 31) | ((wideNss - 1u) & 7u);
    picked = true;
  } else if (centers.primary80 && htPairOk && (own.phy[0] & peer.phy[0] & kHePhyCap0Bw80) &&
             heRadio->covers(centers.primary80, 80) && regOk(centers.primary80, 80)) {
    c.bw80 = true;
    c.bw160 = false;
    c.phyMode = kWmiModeHe80;
    c.centerFreq = centers.primary80;
    c.centerFreq2 = 0;
    c.peerFlags |= kWmiPeerFlagHe | kWmiPeerFlag80;
    c.peerHeMcsCount = 1;
    picked = true;
  } else if (c.bw40 && ht40Center && heRadio->covers(ht40Center, 40) && regOk(ht40Center, 40)) {
    c.bw80 = false;
    c.bw160 = false;
    c.peerFlags = (c.peerFlags & ~kWmiPeerFlag80) | kWmiPeerFlagHe;
    c.phyMode = kWmiModeHe40;
    c.centerFreq = ht40Center;
    c.centerFreq2 = 0;
    c.peerHeMcsCount = 1;
    picked = true;
  } else if (heRadio->covers(freq, 20) && regOk(freq, 20)) {
    c.bw40 = false;
    c.bw80 = false;
    c.bw160 = false;
    c.peerFlags = (c.peerFlags & ~(kWmiPeerFlag40 | kWmiPeerFlag80)) | kWmiPeerFlagHe;
    c.phyMode = kWmiModeHe20;
    c.centerFreq = 0;
    c.centerFreq2 = 0;
    c.peerHeMcsCount = 1;
    picked = true;
  }
  if (!picked) {
    c.why = "radio or regulatory domain excludes 5 GHz HE channels";
    return c;
  }

  c.kind = kPhyHe;
  c.why = "";
  c.nss = nss80;
  // ath12k/mac.c:2714-2724: Max A-MPDU Exponent Extension scales above VHT (20+ext) or HT (16+ext).
  const uint32_t ext = (peer.mac[3] >> 3) & 3u;
  if (ext) c.maxMpdu = (1u << (((c.peerFlags & kWmiPeerFlagVht) ? 20u : 16u) + ext)) - 1u;

  peer.phy[0] &= ~kHePhyCap0Bw80p80;
  own.phy[0] &= ~kHePhyCap0Bw80p80;
  if (!c.bw160) {
    peer.phy[0] &= ~kHePhyCap0Bw160;
    own.phy[0] &= ~kHePhyCap0Bw160;
  }
  c.heOpParams = net.heOp.params & 0x00ffffffu;
  c.heMuMode = heComputeMuMode(own.phy, peer.phy);
  c.ownHe = own;
  c.peerHe = peer;
  return c;
}

struct PhyMetrics {
  uint8_t bandwidthMhz = 20;
  uint8_t nss = 1;
  uint8_t mcs = 0;
  uint16_t guardIntervalNs = 800;
  uint32_t rateMbps = 0;
};

namespace phydetail {
// IEEE 802.11n/ac/ax rate in Mbps from data subcarriers N_SD, coding scale (N_BPSC * R * 12), streams, and symbol duration in 0.1 us.
inline uint32_t ofdmRateMbps(uint32_t nsd, uint32_t mcs, uint32_t nss, uint32_t symTenthsUs)
{
  static constexpr uint8_t kScale12[12] = {6, 12, 18, 24, 36, 48, 54, 60, 72, 80, 90, 100};
  if (mcs >= 12 || !nss || !symTenthsUs) return 0;
  const uint64_t num = uint64_t(nsd) * kScale12[mcs] * nss * 10ull;
  const uint64_t den = uint64_t(symTenthsUs) * 12ull;
  return uint32_t((num + den / 2) / den);
}

inline int vhtMaxMcsForNss(uint16_t mcsMap, unsigned nss)
{
  if (!nss || nss > 8) return -1;
  const unsigned code = (mcsMap >> ((nss - 1) * 2)) & 3u;
  return code == 0 ? 7 : code == 1 ? 8 : code == 2 ? 9 : -1;
}
}  // namespace phydetail

// Computes negotiated link width, spatial streams, max MCS, guard interval, and PHY rate (Mbps)
// directly from the station's active PhyChoice and scan entry (IEEE 802.11n/ac/ax MCS tables).
inline PhyMetrics phyMetrics(const PhyChoice &c, const ScanEntry &net)
{
  PhyMetrics m;
  m.bandwidthMhz = c.bw160 ? 160 : c.bw80 ? 80 : c.bw40 ? 40 : 20;
  if (c.kind == kPhyHe) {
    m.nss = uint8_t(c.bw160 && c.wideNss ? c.wideNss : (c.nss ? c.nss : 1));
    const unsigned idx = c.bw160 ? 1u : 0u;
    const int rxM = heMaxMcsForNss(c.peerHe.rx[idx], m.nss);
    const int txM = heMaxMcsForNss(c.peerHe.tx[idx], m.nss);
    int best = (rxM >= 0 && txM >= 0) ? (rxM < txM ? rxM : txM) : (rxM >= 0 ? rxM : txM);
    if (best < 0) best = 7;
    m.mcs = uint8_t(best);
    m.guardIntervalNs = 800;
    const uint32_t nsd = c.bw160 ? 1960u : c.bw80 ? 980u : c.bw40 ? 468u : 234u;
    m.rateMbps = phydetail::ofdmRateMbps(nsd, m.mcs, m.nss, 136u);  // 12.8 us + 0.8 us GI
    return m;
  }
  if (c.kind == kPhyVht) {
    m.nss = uint8_t(c.nss ? c.nss : 1);
    const int rxM = phydetail::vhtMaxMcsForNss(uint16_t(c.vhtTxMcs), m.nss);
    const int txM = phydetail::vhtMaxMcsForNss(uint16_t(c.vhtRxMcs), m.nss);
    int best = (rxM >= 0 && txM >= 0) ? (rxM < txM ? rxM : txM) : (rxM >= 0 ? rxM : txM);
    if (best < 0) best = 7;
    if (m.bandwidthMhz == 20 && m.nss < 3 && best == 9) best = 8;  // VHT20 1/2-SS omits MCS 9
    m.mcs = uint8_t(best);
    const bool sgi = c.bw80 ? ((c.vhtCaps & kDot11VhtCapSgi80) != 0) : ((c.rateCaps & kWmiRcSgi) != 0);
    m.guardIntervalNs = sgi ? 400 : 800;
    const uint32_t nsd = c.bw80 ? 234u : c.bw40 ? 108u : 52u;
    m.rateMbps = phydetail::ofdmRateMbps(nsd, m.mcs, m.nss, sgi ? 36u : 40u);
    return m;
  }
  if (c.kind == kPhyHt) {
    m.nss = uint8_t(c.nss ? c.nss : 1);
    uint8_t top = 7;
    if (c.htRateCount) {
      top = 0;
      for (uint32_t i = 0; i < c.htRateCount; ++i)
        if (c.htRates[i] > top) top = c.htRates[i];
    }
    m.mcs = top;
    const bool sgi = (c.rateCaps & kWmiRcSgi) != 0;
    m.guardIntervalNs = sgi ? 400 : 800;
    m.rateMbps = phydetail::ofdmRateMbps(c.bw40 ? 108u : 52u, uint32_t(top % 8), m.nss, sgi ? 36u : 40u);
    return m;
  }
  m.nss = 1;
  m.mcs = 0;
  m.guardIntervalNs = 800;
  m.rateMbps = net.rateCount ? uint32_t(net.rates[net.rateCount - 1] & 0x7f) / 2u : 6u;
  return m;
}

}  // namespace sm8750wifi
