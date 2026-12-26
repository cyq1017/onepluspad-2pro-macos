// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "WifiAssoc.h"
#include "WifiDot11.h"
#include "WifiHe.h"
#include "WifiHtVht.h"
#include "WifiProfile.h"
#include "WifiSta.h"
#include "WifiWmi.h"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace sm8750wifi;

namespace {

HeRadio makeHeRadio(bool allow160 = true)
{
  HeRadio r;
  r.macRange = {5180, 5885};
  r.halRange = {5180, 5885};
  r.maxWidth = allow160 ? 3u : 2u;
  r.vht5 = 0x339b79f2u;
  r.txChains = 3u;
  r.rxChains = 3u;
  r.nssRatio = 5u;  // enable=1, ratio=WMI_NSS_RATIO_1_NSS (2)
  r.caps.mac[0] = 0x01u;
  r.caps.phy[0] = kHePhyCap0Bw80 | (allow160 ? kHePhyCap0Bw160 : 0u);
  r.caps.phy[2] = 0x40u;  // UL_MU_FULL_MU_MIMO
  r.caps.phy[4] = 0x01u;  // SU_BEAMFORMEE
  r.caps.phy[6] = 0x80u;  // PPE threshold present
  r.caps.rx[0] = r.caps.tx[0] = 0xfffau;  // 2-SS MCS 0-11
  r.caps.rx[1] = r.caps.tx[1] = 0xfffau;
  const uint32_t ppet[8] = {0x1c7u, 0x1c7u};
  r.caps.ppeBytes = uint8_t(wmiHeGenPpe(1, 0x3, ppet, r.caps.ppe, sizeof r.caps.ppe));
  r.caps.seen = true;
  return r;
}

RegDomain makeReg5g(bool allow160)
{
  RegDomain d;
  d.seen = true;
  d.alpha2[0] = 'U';
  d.alpha2[1] = 'S';
  d.maxBw5 = allow160 ? 160u : 80u;
  // Split 5150-5250 and 5250-5350 at DFS boundary like ath12k firmware regulatory rules.
  d.ruleCount = 2;
  d.rule[0] = {5150, 5250, allow160 ? 160u : 80u, 30, 0};
  d.rule[1] = {5250, 5350, allow160 ? 160u : 80u, 24, kRegRuleFlagRadar};
  return d;
}

std::vector<uint8_t> buildHeBeacon(bool he160, bool withHeOpVht = true, bool withHeCap = true, bool withHeOp = true,
                                   uint8_t bssColor = 0x2a)
{
  std::vector<uint8_t> f(kDot11HeaderBytes + kDot11BeaconFixedBytes, 0);
  f[0] = uint8_t(kDot11FcTypeManagement | kDot11SubtypeBeacon);
  const uint8_t bssid[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
  std::memcpy(&f[10], bssid, 6);
  std::memcpy(&f[16], bssid, 6);
  // Fixed beacon capability (ESS + Privacy)
  f[kDot11HeaderBytes + 10] = 0x11;

  auto addIe = [&](uint8_t id, const std::vector<uint8_t> &body) {
    f.push_back(id);
    f.push_back(uint8_t(body.size()));
    f.insert(f.end(), body.begin(), body.end());
  };

  addIe(kDot11ElementSsid, {'t', 'e', 's', 't', '-', 'h', 'e'});
  addIe(kDot11ElementRates, {0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c});

  std::vector<uint8_t> htCap(26, 0);
  htCap[0] = uint8_t(kOwnHtCap & 0xffu);
  htCap[1] = uint8_t(kOwnHtCap >> 8);
  htCap[2] = 0x17;
  htCap[3] = 0xff;
  htCap[4] = 0xff;
  addIe(kDot11ElementHtCap, htCap);

  std::vector<uint8_t> htOp(22, 0);
  htOp[0] = 36;    // primary ch 36 (5180 MHz)
  htOp[1] = 0x05;  // secondary above (5190) + 40 MHz permitted
  addIe(kDot11ElementHtOperation, htOp);

  std::vector<uint8_t> vhtCap(12, 0);
  vhtCap[4] = 0xfa;
  vhtCap[5] = 0xff;
  vhtCap[8] = 0xfa;
  vhtCap[9] = 0xff;
  addIe(kDot11ElementVhtCap, vhtCap);

  // VHT Op: 160 MHz via width=1, seg0=42 (5210), seg1=50 (5250), or 80 MHz via width=1, seg0=42, seg1=0
  addIe(kDot11ElementVhtOperation, {1, 42, uint8_t(he160 ? 50 : 0), 0xfc, 0xff});

  // WMM IE
  addIe(kDot11ElementVendor, {0x00, 0x50, 0xf2, 0x02, 0x01, 0x01, 0x80});

  if (withHeCap) {
    // HE Capabilities IE (Ext ID 35)
    std::vector<uint8_t> heCap;
    heCap.push_back(kHeExtCapId);
    const uint8_t mac[6] = {0x05, 0x08, 0x00, 0x18, 0x00, 0x00};  // AMPDU exp ext = 3 -> maxMpdu = 2^23-1
    heCap.insert(heCap.end(), mac, mac + 6);
    uint8_t phy[11] = {};
    phy[0] = uint8_t(kHePhyCap0Bw80 | (he160 ? kHePhyCap0Bw160 : 0u));
    phy[2] = 0x40u;  // UL_MU_FULL_MU_MIMO
    phy[3] = 0x80u;  // SU_BEAMFORMER
    phy[4] = 0x02u;  // MU_BEAMFORMER
    phy[6] = 0x80u;  // PPE present
    heCap.insert(heCap.end(), phy, phy + 11);
    // MCS <=80 (rx/tx = 0xfffa)
    heCap.push_back(0xfa); heCap.push_back(0xff); heCap.push_back(0xfa); heCap.push_back(0xff);
    if (he160) {
      heCap.push_back(0xfa); heCap.push_back(0xff); heCap.push_back(0xfa); heCap.push_back(0xff);
    }
    const uint32_t ppet[8] = {0x1c7u, 0x1c7u};
    uint8_t ppeBuf[25] = {};
    const uint32_t ppeLen = wmiHeGenPpe(1, 0x3, ppet, ppeBuf, sizeof ppeBuf);
    heCap.insert(heCap.end(), ppeBuf, ppeBuf + ppeLen);
    addIe(kHeExtensionId, heCap);
  }
  if (withHeOp) {
    // HE Operation IE (Ext ID 36)
    std::vector<uint8_t> heOp;
    heOp.push_back(kHeExtOpId);
    // params bits: 0x01 (default PE), 0x4000 (VHT op present in bit 14 = byte 2 bit 6), BSS color byte 4
    const uint32_t params = (withHeOpVht ? (1u << 14) : 0u) | (uint32_t(bssColor) << 24) | 0x01u;
    heOp.push_back(uint8_t(params));
    heOp.push_back(uint8_t(params >> 8));
    heOp.push_back(uint8_t(params >> 16));
    heOp.push_back(uint8_t(params >> 24));
    heOp.push_back(0xfc); heOp.push_back(0xff);  // basic MCS: 1-SS MCS 0-7
    if (withHeOpVht) {
      heOp.push_back(1);
      heOp.push_back(42);
      heOp.push_back(uint8_t(he160 ? 50 : 0));
    }
    addIe(kHeExtensionId, heOp);
  }

  return f;
}

void testScanParseAndChoice()
{
  const auto frame160 = buildHeBeacon(true);
  ScanEntry ap160;
  bool isProbe = false;
  assert(wmiParseBeacon(ap160, frame160.data(), uint32_t(frame160.size()), isProbe));
  assert(ap160.he.seen && ap160.heOp.seen);
  assert((ap160.he.phy[0] & kHePhyCap0Bw160) != 0);
  assert((ap160.heOp.params & 0x00ffffffu) == 0x004001u);
  assert(ap160.heOp.vht[1] == 42 && ap160.heOp.vht[2] == 50);

  const HeRadio radio = makeHeRadio(true);
  const RegDomain reg160 = makeReg5g(true);
  const PhyChoice c160 = phyChoose(ap160, kPhyHe, 2, true, 5180, &radio, true, &reg160, true);
  assert(c160.kind == kPhyHe);
  assert(c160.bw160 && c160.bw80);
  assert(c160.phyMode == kWmiModeHe160);
  assert(c160.centerFreq == 5210 && c160.centerFreq2 == 5250);
  assert((c160.peerFlags & (kWmiPeerFlagHe | kWmiPeerFlag160Mhz)) == (kWmiPeerFlagHe | kWmiPeerFlag160Mhz));
  assert(c160.nss == 2 && c160.wideNss == 2 && c160.peerHeMcsCount == 2);
  assert(c160.heBwRxNssOverride == 0x80000001u);
  assert(c160.maxMpdu == ((1u << 23) - 1u));
  assert(c160.heMuMode == ((1u << 4) | (1u << 5) | (1u << 0) | (1u << 2) | (1u << 6)));

  // Radar forbidden blocks UNII-2 upper half -> drops cleanly to HE80 on 5210 MHz.
  const PhyChoice c80NoRadar = phyChoose(ap160, kPhyHe, 2, true, 5180, &radio, true, &reg160, false);
  assert(c80NoRadar.kind == kPhyHe && !c80NoRadar.bw160 && c80NoRadar.bw80);
  assert(c80NoRadar.phyMode == kWmiModeHe80 && c80NoRadar.centerFreq == 5210 && c80NoRadar.centerFreq2 == 0);
  assert(c80NoRadar.peerHeMcsCount == 1);
  assert(!(c80NoRadar.ownHe.phy[0] & kHePhyCap0Bw160));

  // Regulatory disabling 11ax falls back to VHT80.
  RegDomain no11ax = reg160;
  no11ax.phyBitmap = kRegPhyBitmapNo11ax;
  const PhyChoice cVht = phyChoose(ap160, kPhyHe, 2, true, 5180, &radio, true, &no11ax, true);
  assert(cVht.kind == kPhyVht && cVht.phyMode == kWmiModeVht80);

  // Without SERVICE_READY 11ax bit -> falls back to VHT80.
  const PhyChoice cNoSvc = phyChoose(ap160, kPhyHe, 2, true, 5180, &radio, false, &reg160, true);
  assert(cNoSvc.kind == kPhyVht);

  // Embedded VHT Operation inside HE Operation (no standalone VHT Op or VHT Cap) still negotiates HE160/HE80 and clears why.
  ScanEntry embOnly = ap160;
  embOnly.vhtOpSeen = false;
  embOnly.vhtCapSeen = false;
  assert((embOnly.heOp.params & (1u << 14)) != 0);
  const PhyChoice emb160 = phyChoose(embOnly, kPhyHe, 2, true, 5180, &radio, true, &reg160, true);
  assert(emb160.kind == kPhyHe && emb160.phyMode == kWmiModeHe160 && emb160.bw80 && emb160.bw160);
  assert(emb160.centerFreq == 5210 && emb160.centerFreq2 == 5250 && emb160.why && !emb160.why[0]);
  assert(phyMetrics(emb160, embOnly).bandwidthMhz == 160);
  const PhyChoice emb80 = phyChoose(embOnly, kPhyHe, 2, true, 5180, &radio, true, &reg160, false);
  assert(emb80.kind == kPhyHe && emb80.phyMode == kWmiModeHe80 && emb80.bw80 && !emb80.bw160);
  assert(emb80.centerFreq == 5210 && emb80.centerFreq2 == 0 && emb80.why && !emb80.why[0]);
  assert(phyMetrics(emb80, embOnly).bandwidthMhz == 80);
  // vhtCapSeen=true with vhtOpSeen=false and embedded VHT Op still selects HE160 with non-null empty why and zeroed VHT fields.
  ScanEntry embWithCap = ap160;
  embWithCap.vhtOpSeen = false;
  const PhyChoice embCap160 = phyChoose(embWithCap, kPhyHe, 2, true, 5180, &radio, true, &reg160, true);
  assert(embCap160.kind == kPhyHe && embCap160.phyMode == kWmiModeHe160 && embCap160.bw80 && embCap160.bw160);
  assert(embCap160.why && !embCap160.why[0] && !(embCap160.peerFlags & kWmiPeerFlagVht) && embCap160.vhtCaps == 0);
}

void testAssocIeAndWmiBuilders()
{
  const auto frame160 = buildHeBeacon(true);
  ScanEntry ap160;
  bool isProbe = false;
  assert(wmiParseBeacon(ap160, frame160.data(), uint32_t(frame160.size()), isProbe));
  const HeRadio radio = makeHeRadio(true);
  const RegDomain reg160 = makeReg5g(true);
  const PhyChoice c = phyChoose(ap160, kPhyHe, 2, true, 5180, &radio, true, &reg160, true);

  uint8_t own[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0x01};
  uint8_t ssid[7] = {'t', 'e', 's', 't', '-', 'h', 'e'};
  AssocRequest ar;
  ar.own = own;
  ar.bssid = ap160.bssid;
  ar.ssid = ssid;
  ar.ssidLength = 7;
  ar.band5 = true;
  ar.net = &ap160;
  ar.ht = true;
  ar.vht = true;
  ar.wmm = true;
  ar.he = &c.ownHe;
  uint8_t reqBuf[512] = {};
  const uint32_t reqLen = dot11BuildAssocRequest(reqBuf, sizeof reqBuf, ar);
  assert(reqLen > kDot11HeaderBytes + 4);

  // Walk IEs in built Assoc Request to confirm HE Capabilities IE (ID 255 / Ext 35) is present and valid.
  bool foundHeIe = false;
  for (uint32_t at = kDot11HeaderBytes + 4; at + 2 <= reqLen;) {
    const uint8_t id = reqBuf[at], len = reqBuf[at + 1];
    if (id == kHeExtensionId && len > 0 && reqBuf[at + 2] == kHeExtCapId) {
      HeCaps parsed;
      assert(heParseCap(parsed, reqBuf + at + 2, len));
      assert((parsed.phy[0] & (kHePhyCap0Bw80 | kHePhyCap0Bw160)) == (kHePhyCap0Bw80 | kHePhyCap0Bw160));
      foundHeIe = true;
    }
    at += 2 + len;
  }
  assert(foundHeIe);

  // Build VDEV_START and check word 20 (he_ops), channel word 2 (centerFreq2), and ALLOW_HE flag.
  uint8_t buf[1024] = {};
  WmiWriter w;
  VdevStart vs;
  vs.vdevId = 0;
  vs.freq = 5180;
  vs.mode = c.phyMode;
  vs.centerFreq = c.centerFreq;
  vs.centerFreq2 = c.centerFreq2;
  vs.heOps = c.heOpParams;
  vs.allowHt = vs.allowVht = vs.allowHe = true;
  const uint32_t vsLen = assocBuildVdevStart(w, buf, sizeof buf, vs);
  assert(vsLen > kWmiCmdHeaderBytes);
  uint32_t sz = 0;
  const uint8_t *vcmd = wmiFind(buf + kWmiCmdHeaderBytes, vsLen - kWmiCmdHeaderBytes, kWmiTagVdevStartCmd, &sz);
  assert(vcmd && sz == kWmiVdevStartWords * 4);
  assert(wmiGet(vcmd, 20) == c.heOpParams);
  const uint8_t *vch = wmiFind(buf + kWmiCmdHeaderBytes, vsLen - kWmiCmdHeaderBytes, kWmiTagChannel, &sz);
  assert(vch && sz == kWmiChannelWords * 4);
  assert(wmiGet(vch, 1) == 5210u && wmiGet(vch, 2) == 5250u);
  assert((wmiGet(vch, 3) & kWmiChanInfoModeMask) == kWmiModeHe160);
  assert((wmiGet(vch, 3) & kWmiChanInfoAllowHe) != 0);

  // Build PEER_ASSOC and check w19..w36 plus trailing WMI_TAG_HE_RATE_SET entries.
  PeerAssoc pa;
  pa.vdevId = 0;
  pa.aid = 7;
  pa.qos = true;
  pa.phyMode = c.phyMode;
  pa.htFlags = c.peerFlags;
  pa.htRateCount = c.htRateCount;
  for (unsigned i = 0; i < c.htRateCount; ++i) pa.htRates[i] = c.htRates[i];
  pa.vht = true;
  pa.he = true;
  pa.bwRxNssOverride = c.heBwRxNssOverride;
  hePpeToWmi(c.peerHe.ppe, c.peerHe.ppeBytes, pa.ppetNssM1, pa.ppetRuMask, pa.ppet);
  pa.heCapInfo = heGet32(c.peerHe.mac);
  pa.heCapInfoExt = heGet16(c.peerHe.mac + 4);
  pa.heOps = c.heOpParams;
  pa.heCapPhy[0] = heGet32(c.peerHe.phy);
  pa.heCapPhy[1] = heGet32(c.peerHe.phy + 4);
  pa.heCapPhy[2] = uint32_t(c.peerHe.phy[8]) | uint32_t(c.peerHe.phy[9]) << 8 | uint32_t(c.peerHe.phy[10]) << 16;
  pa.heMcsCount = c.peerHeMcsCount;
  pa.heRxMcs[0] = c.peerHe.rx[0]; pa.heTxMcs[0] = c.peerHe.tx[0];
  pa.heRxMcs[1] = c.peerHe.rx[1]; pa.heTxMcs[1] = c.peerHe.tx[1];

  const uint32_t paLen = assocBuildPeerAssoc(w, buf, sizeof buf, pa);
  assert(paLen > kWmiCmdHeaderBytes);
  const uint8_t *pcmd = wmiFind(buf + kWmiCmdHeaderBytes, paLen - kWmiCmdHeaderBytes, kWmiTagPeerAssocCmd, &sz);
  assert(pcmd && sz == kWmiPeerAssocWords * 4);
  assert(wmiGet(pcmd, 14) == kWmiModeHe160);
  assert(wmiGet(pcmd, 19) == 0x80000001u);
  assert(wmiGet(pcmd, 20) == 1u && wmiGet(pcmd, 21) == 0x3u);
  assert(wmiGet(pcmd, 31) == c.heOpParams);
  assert(wmiGet(pcmd, 35) == 2u);
  assert((wmiGet(pcmd, 5) & (kWmiPeerFlagHe | kWmiPeerFlag160Mhz)) == (kWmiPeerFlagHe | kWmiPeerFlag160Mhz));

  const uint8_t *heArr = wmiFind(buf + kWmiCmdHeaderBytes, paLen - kWmiCmdHeaderBytes, kWmiTagArrayStruct, &sz);
  assert(heArr && sz == 24u);  // 2 x 12-byte WMI_TAG_HE_RATE_SET
  assert((wmiGet(heArr, 0) >> 16) == kWmiTagHeRateSet && (wmiGet(heArr, 0) & 0xffffu) == 8u);
  assert(wmiGet(heArr, 1) == c.peerHe.rx[0] && wmiGet(heArr, 2) == c.peerHe.tx[0]);
  assert((wmiGet(heArr, 3) >> 16) == kWmiTagHeRateSet && wmiGet(heArr, 4) == c.peerHe.rx[1] &&
         wmiGet(heArr, 5) == c.peerHe.tx[1]);
}

void testStaHeJoinSequence()
{
  const auto frame = buildHeBeacon(true);
  ScanListWith<4> scan;
  bool isProbe = false;
  assert(wmiParseBeacon(scan.entries[0], frame.data(), uint32_t(frame.size()), isProbe));
  scan.entries[0].capability &= uint16_t(~kDot11CapPrivacy);  // open AP for sequence test
  scan.entries[0].freq = 5180;
  scan.entries[0].rssi = -45;
  scan.count = 1;

  const HeRadio radio = makeHeRadio(true);
  const RegDomain reg = makeReg5g(true);
  uint8_t ownMac[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0x02};
  uint8_t authBuf[256] = {}, assocBuf[512] = {}, deauthBuf[256] = {};
  uint8_t reoqBuf[stadetail::kStaReoqBytes + 512] = {};

  StaOptions opt;
  opt.phy = kPhyHe;
  opt.chains = 2;
  opt.flags = kStaFlagRadarOk;  // skip params/peerMap/peerData for isolated command-sequence test
  StaEnv env;
  env.ownMac = ownMac;
  env.scan = &scan;
  env.reg = &reg;
  env.heRadio = &radio;
  env.svc11ax = true;
  env.fwVhtCaps = 0;  // heRadio->vht5 (WMI_TAG_MAC_PHY_CAPABILITIES.vht_cap_info_5g) drives ownVhtCap even when legacy word 11 is 0
  env.frame[kStaFrameAuth] = StaDma{authBuf, 0x1000, sizeof authBuf};
  env.frame[kStaFrameAssoc] = StaDma{assocBuf, 0x2000, sizeof assocBuf};
  env.frame[kStaFrameDeauth] = StaDma{deauthBuf, 0x3000, sizeof deauthBuf};
  env.reoq = StaDma{reoqBuf, 0x4000, sizeof reoqBuf};

  Sta sta;
  const uint8_t ssid[7] = {'t', 'e', 's', 't', '-', 'h', 'e'};
  staBegin(sta, opt, env, 100);
  assert(staSetProfile(sta, ssid, 7, Sm8750WifiSecOpen, nullptr));

  std::vector<uint32_t> cmds;
  uint32_t txCookie = 0, assocLen = 0;
  uint64_t t = 100;
  auto stepCmd = [&](std::vector<uint8_t> &msg) {
    const uint32_t id = wmiEventId(msg.data(), uint32_t(msg.size()));
    cmds.push_back(id);
    const uint8_t *tlvs = msg.data() + kWmiCmdHeaderBytes;
    const uint32_t left = uint32_t(msg.size() - kWmiCmdHeaderBytes);
    if (id == kWmiCmdVdevSetParam) {
      uint32_t sz = 0;
      const uint8_t *p = wmiFind(tlvs, left, kWmiTagVdevSetParamCmd, &sz);
      if (p && wmiGet(p, 1) == kWmiVdevParamSetHeMuMode) {
        // Must arrive before PEER_ASSOC.
        for (uint32_t prev : cmds) assert(prev != kWmiCmdPeerAssoc);
        assert(wmiGet(p, 2) == sta.phy.heMuMode);
      }
    } else if (id == kWmiCmdVdevStart) {
      uint8_t resp[4 + 4 + 6 * 4] = {};
      auto put32 = [](uint8_t *p, uint32_t v) {
        for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
      };
      put32(resp, kWmiEvtVdevStartResp);
      put32(resp + 4, (uint32_t(kWmiVdevStartRespWords * 4) & kWmiTlvLenMask) | (kWmiTagVdevStartRespEvent << kWmiTlvTagShift));
      staOnEvent(sta, kWmiEvtVdevStartResp, resp + 4, sizeof resp - 4, t);
    } else if (id == kWmiCmdMgmtTxSend) {
      const uint8_t *mc = nullptr;
      uint32_t msz = 0;
      mc = wmiFind(tlvs, left, kWmiTagMgmtTxSendCmd, &msz);
      assert(mc);
      txCookie = wmiGet(mc, 1);
      // Send TX completion and corresponding Auth/Assoc Response frame.
      uint8_t comp[4 + 4 * 4] = {};
      auto put32 = [](uint8_t *p, uint32_t v) {
        for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
      };
      put32(comp, (12u & kWmiTlvLenMask) | (kWmiTagMgmtTxComplEvent << kWmiTlvTagShift));
      put32(comp + 4, txCookie);
      staOnEvent(sta, kWmiEvtMgmtTxCompletion, comp, sizeof comp, t);

      std::vector<uint8_t> ans(kDot11HeaderBytes + 6, 0);
      std::memcpy(&ans[4], ownMac, 6);
      std::memcpy(&ans[10], scan.entries[0].bssid, 6);
      std::memcpy(&ans[16], scan.entries[0].bssid, 6);
      if (sta.step == kStaAuth) {
        ans[0] = uint8_t(kDot11FcTypeManagement | kDot11Auth);
        ans[kDot11HeaderBytes + 2] = 2;  // authSeq = 2
      } else {
        assocLen = wmiGet(mc, 5);
        ans[0] = uint8_t(kDot11FcTypeManagement | kDot11AssocResponse);
        ans[kDot11HeaderBytes + 4] = 5;  // AID = 5
      }
      uint8_t rxBuf[192] = {};
      const uint32_t paddedAns = (uint32_t(ans.size()) + 3u) & ~3u;
      put32(rxBuf, (48u & kWmiTlvLenMask) | (kWmiTagMgmtRxHeader << kWmiTlvTagShift));
      put32(rxBuf + 4 + 4 * 4, uint32_t(ans.size()));
      put32(rxBuf + 4 + 12 * 4, (paddedAns & kWmiTlvLenMask) | (kWmiTagArrayByte << kWmiTlvTagShift));
      std::memcpy(rxBuf + 4 + 12 * 4 + 4, ans.data(), ans.size());
      staOnEvent(sta, kWmiEvtMgmtRx, rxBuf, 4 + 12 * 4 + 4 + paddedAns, t);
    } else if (id == kWmiCmdPeerAssoc) {
      uint8_t conf[4 + 3 * 4] = {};
      auto put32 = [](uint8_t *p, uint32_t v) {
        for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
      };
      put32(conf, (12u & kWmiTlvLenMask) | (kWmiTagPeerAssocConfEvent << kWmiTlvTagShift));
      staOnEvent(sta, kWmiEvtPeerAssocConf, conf, sizeof conf, t);
    }
  };

  for (unsigned tick = 0; tick < 80 && sta.step != kStaAssociated && !staFinished(sta); ++tick) {
    t += 50;
    staRun(sta, t);
    if (sta.outLength) {
      std::vector<uint8_t> m(sta.out, sta.out + sta.outLength);
      staSent(sta, t);
      stepCmd(m);
    }
  }
  assert(sta.step == kStaAssociated);
  assert(sta.heMuSent && sta.peerAssocSent);
  const uint32_t expectedVht = ownVhtCapFromFw(0x339b79f2u);
  assert(sta.phy.ownVhtCap == expectedVht);
  // Inspect serialized wire Assoc Request in assocBuf to verify VHT Capabilities Info carries heRadio->vht5.
  assert(assocLen > kDot11HeaderBytes + 4 && assocLen <= sizeof assocBuf);
  bool foundVhtIe = false;
  for (uint32_t pos = kDot11HeaderBytes + 4; pos + 2 <= assocLen;) {
    const uint8_t ieId = assocBuf[pos], ieLen = assocBuf[pos + 1];
    assert(pos + 2 + ieLen <= assocLen);
    if (ieId == kDot11ElementVhtCap) {
      assert(ieLen == kDot11VhtCapBytes);
      const uint32_t wireVht = uint32_t(assocBuf[pos + 2]) | uint32_t(assocBuf[pos + 3]) << 8 |
                               uint32_t(assocBuf[pos + 4]) << 16 | uint32_t(assocBuf[pos + 5]) << 24;
      assert(wireVht == expectedVht);
      foundVhtIe = true;
    }
    pos += 2u + ieLen;
  }
  assert(foundVhtIe);
}

void testScanAddMergesHe()
{
  ScanListWith<4> scan;
  auto makeRx = [](const std::vector<uint8_t> &frame, int32_t signalDbm) {
    WmiMgmtRx rx;
    rx.freq = 5180;
    rx.channel = 36;
    rx.signalDbm = signalDbm;
    rx.frame = frame.data();
    rx.bytes = uint32_t(frame.size());
    return rx;
  };
  // First frame for the BSSID has only VHT elements.
  const auto vhtBeacon = buildHeBeacon(false, true, false, false);
  ScanEntry *entry = scanAdd(scan, makeRx(vhtBeacon, -55));
  assert(entry && scan.count == 1 && !entry->he.seen && !entry->heOp.seen);

  const HeRadio radio = makeHeRadio(true);
  const RegDomain reg160 = makeReg5g(true);
  assert(phyChoose(*entry, kPhyHe, 2, true, 5180, &radio, true, &reg160, true).kind == kPhyVht);

  // Subsequent probe response for the same BSSID brings HE Capabilities and HE Operation (160 MHz, BSS color 0x2a).
  auto heProbe = buildHeBeacon(true, true, true, true, 0x2a);
  heProbe[0] = uint8_t(kDot11FcTypeManagement | kDot11SubtypeProbeResponse);
  entry = scanAdd(scan, makeRx(heProbe, -50));
  assert(entry && scan.count == 1 && entry->he.seen && entry->heOp.seen);
  assert((entry->he.phy[0] & kHePhyCap0Bw160) != 0);
  assert((entry->heOp.params >> 24) == 0x2au && entry->heOp.vht[2] == 50);
  const PhyChoice upgraded = phyChoose(*entry, kPhyHe, 2, true, 5180, &radio, true, &reg160, true);
  assert(upgraded.kind == kPhyHe && upgraded.phyMode == kWmiModeHe160);

  // Later beacon updates HE Operation (new BSS color 0x15, 80 MHz VHT op) without losing HE Capabilities.
  const auto heUpdate = buildHeBeacon(false, true, false, true, 0x15);
  entry = scanAdd(scan, makeRx(heUpdate, -48));
  assert(entry && entry->he.seen && entry->heOp.seen);
  assert((entry->he.phy[0] & kHePhyCap0Bw160) != 0);
  assert((entry->heOp.params >> 24) == 0x15u && entry->heOp.vht[2] == 0);

  // If the same BSSID advertises a different non-hidden SSID without HE, stale HE elements must be cleared.
  auto renamedNoHe = buildHeBeacon(false, true, false, false);
  const size_t ssidOff = kDot11HeaderBytes + kDot11BeaconFixedBytes;
  assert(renamedNoHe[ssidOff] == kDot11ElementSsid && renamedNoHe[ssidOff + 1] == 7);
  std::memcpy(&renamedNoHe[ssidOff + 2], "renamed", 7);
  entry = scanAdd(scan, makeRx(renamedNoHe, -46));
  assert(entry && scan.count == 1 && entry->ssidLength == 7 && std::memcmp(entry->ssidRaw, "renamed", 7) == 0);
  assert(!entry->he.seen && !entry->heOp.seen);
}

}  // namespace

int main()
{
  testScanParseAndChoice();
  testScanAddMergesHe();
  testAssocIeAndWmiBuilders();
  testStaHeJoinSequence();
  return 0;
}
