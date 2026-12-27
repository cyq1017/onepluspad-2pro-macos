// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of PMF (802.11w), BIP-CMAC-128 (WifiBip.h), PSK-SHA256, protected management frames
// (WifiDot11.h / WifiSta.h), and host-software IGTK key tracking (WifiNet.h).
#include <array>
#include <cstdio>
#include <cstring>
#include <vector>
#include "WifiAssoc.h"
#include "WifiBip.h"
#include "WifiDot11.h"
#include "WifiNet.h"
#include "WifiProfile.h"
#include "WifiSae.h"
#include "WifiSta.h"
#include "WifiWmi.h"

static_assert(sizeof(sm8750_wifi_8021x_hdr) == 8, "wire hdr ABI");
static_assert(sizeof(sm8750_wifi_8021x_link) == 164, "wire link ABI");
static_assert(sizeof(sm8750_wifi_8021x_key) == 48, "wire key ABI");
static_assert(sizeof(sm8750_wifi_8021x_profile) == 108, "wire profile ABI");
static_assert(sizeof(sm8750_wifi_8021x_auth) == 126, "wire auth ABI");

using namespace sm8750wifi;

static int failures;
#define CHECK(c)                                                                       \
  do {                                                                                 \
    if (!(c)) {                                                                        \
      std::printf("pmf_sae_host: FAILED %s (line %d)\n", #c, __LINE__);                \
      ++failures;                                                                      \
    }                                                                                  \
  } while (0)

static const uint8_t kOwn[6] = {0x02, 0x50, 0x49, 0x41, 0x4e, 0x04};
static const uint8_t kAp[6] = {0x3c, 0x52, 0xa1, 0x10, 0x20, 0x30};
static const uint8_t kBcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static void testRfc4493Cmac()
{
  // RFC 4493 Section 4 test vectors (key 2b7e151628aed2a6abf7158809cf4f3c).
  const uint8_t key[16] = {0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
                           0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c};
  const uint8_t msg[64] = {
      0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
      0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
      0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11, 0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
      0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17, 0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10,
  };
  const uint8_t exp0[16] = {0xbb, 0x1d, 0x69, 0x29, 0xe9, 0x59, 0x37, 0x28,
                            0x7f, 0xa3, 0x7d, 0x12, 0x9b, 0x75, 0x67, 0x46};
  const uint8_t exp16[16] = {0x07, 0x0a, 0x16, 0xb4, 0x6b, 0x4d, 0x41, 0x44,
                             0xf7, 0x9b, 0xdd, 0x9d, 0xd0, 0x4a, 0x28, 0x7c};
  const uint8_t exp40[16] = {0xdf, 0xa6, 0x67, 0x47, 0xde, 0x9a, 0xe6, 0x30,
                             0x30, 0xca, 0x32, 0x61, 0x14, 0x97, 0xc8, 0x27};
  const uint8_t exp64[16] = {0x51, 0xf0, 0xbe, 0xbf, 0x7e, 0x3b, 0x9d, 0x92,
                             0xfc, 0x49, 0x74, 0x17, 0x79, 0x36, 0x3c, 0xfe};
  uint8_t tag[16] = {};
  bipCmac(key, msg, 0, tag);
  CHECK(std::memcmp(tag, exp0, 16) == 0);
  bipCmac(key, msg, 16, tag);
  CHECK(std::memcmp(tag, exp16, 16) == 0);
  bipCmac(key, msg, 40, tag);
  CHECK(std::memcmp(tag, exp40, 16) == 0);
  bipCmac(key, msg, 64, tag);
  CHECK(std::memcmp(tag, exp64, 16) == 0);
}

static std::vector<uint8_t> buildBipDeauth(const uint8_t igtk[16], uint8_t keyId, uint64_t ipn, uint16_t reason,
                                           uint8_t fc1 = 0)
{
  std::vector<uint8_t> f(kDot11HeaderBytes + 2 + kBipMmieBytes, 0);
  f[0] = kDot11Deauth;
  f[1] = fc1;
  std::memcpy(f.data() + 4, kBcast, 6);
  std::memcpy(f.data() + 10, kAp, 6);
  std::memcpy(f.data() + 16, kAp, 6);
  f[24] = uint8_t(reason);
  f[25] = uint8_t(reason >> 8);
  uint8_t *mmie = f.data() + 26;
  mmie[0] = 76;
  mmie[1] = 16;
  mmie[2] = keyId;
  mmie[3] = 0;
  for (unsigned i = 0; i < kBipIpnBytes; ++i) mmie[4 + i] = uint8_t(ipn >> (8 * i));
  // Compute BIP AAD || body (with zeroed MIC) using bipCmac.
  std::vector<uint8_t> buf(20 + 2 + kBipMmieBytes, 0);
  buf[0] = f[0];
  buf[1] = uint8_t(f[1] & ~0x38u);
  std::memcpy(buf.data() + 2, f.data() + 4, 18);
  std::memcpy(buf.data() + 20, f.data() + 24, 2 + kBipMmieBytes - kBipMicBytes);
  uint8_t tag[16] = {};
  bipCmac(igtk, buf.data(), uint32_t(buf.size()), tag);
  std::memcpy(mmie + 10, tag, kBipMicBytes);
  return f;
}

static std::vector<uint8_t> buildProtectedDeauth(uint64_t pn, uint16_t reason, uint8_t subtype = kDot11Deauth,
                                                 bool extIv = true, uint8_t rsvd = 0)
{
  std::vector<uint8_t> f(kDot11HeaderBytes + kCcmpHdrBytes + 2 + kCcmpMicBytes, 0);
  f[0] = subtype;
  f[1] = 0x40u;
  std::memcpy(f.data() + 4, kOwn, 6);
  std::memcpy(f.data() + 10, kAp, 6);
  std::memcpy(f.data() + 16, kAp, 6);
  dot11CcmpWriteIv(f.data() + kDot11HeaderBytes, pn);
  f[kDot11HeaderBytes + 2] = rsvd;
  if (!extIv) f[kDot11HeaderBytes + 3] &= ~kCcmpExtIv;
  f[kDot11HeaderBytes + kCcmpHdrBytes] = uint8_t(reason);
  f[kDot11HeaderBytes + kCcmpHdrBytes + 1] = uint8_t(reason >> 8);
  return f;
}

static void testBipAndMmie()
{
  const uint8_t igtk[16] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
                            0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f};
  auto f = buildBipDeauth(igtk, 4, 0x000001020304ull, 6, 0x08u);   // Retry bit set: masked in BIP AAD
  uint8_t keyId = 0;
  const uint8_t *mic = nullptr, *ipn = nullptr;
  CHECK(bipParseMmie(f.data(), uint32_t(f.size()), keyId, mic, ipn));
  CHECK(keyId == 4 && mic == f.data() + f.size() - 8 && ipn == f.data() + 30);
  CHECK(bipMicOk(igtk, f.data(), uint32_t(f.size()), mic));

  // Retry / PwrMgmt / MoreData bits are masked by IEEE 802.11-2020 §12.5.4.3.2
  f[1] = 0x38u;
  CHECK(bipMicOk(igtk, f.data(), uint32_t(f.size()), mic));
  f[1] = 0x08u;

  // Tampering reason, MIC, or A2 breaks verification
  auto bad = f;
  bad[24] ^= 1;
  CHECK(!bipMicOk(igtk, bad.data(), uint32_t(bad.size()), bad.data() + bad.size() - 8));
  bad = f;
  bad.back() ^= 0x80;
  CHECK(!bipMicOk(igtk, bad.data(), uint32_t(bad.size()), bad.data() + bad.size() - 8));
  bad = f;
  bad[10] ^= 1;
  CHECK(!bipMicOk(igtk, bad.data(), uint32_t(bad.size()), bad.data() + bad.size() - 8));

  // Bad MMIE fields
  bad = f;
  bad[26] = 75;   // wrong element ID
  CHECK(!bipParseMmie(bad.data(), uint32_t(bad.size()), keyId, mic, ipn));
  bad = f;
  bad[28] = 3;   // keyId not 4 or 5
  CHECK(!bipParseMmie(bad.data(), uint32_t(bad.size()), keyId, mic, ipn));
  bad = f;
  bad[29] = 1;   // high byte of LE16 keyId nonzero
  CHECK(!bipParseMmie(bad.data(), uint32_t(bad.size()), keyId, mic, ipn));
  CHECK(!bipParseMmie(f.data(), kBipFrameMin - 1, keyId, mic, ipn));

  // Strict 48-bit LE IPN comparison
  const uint8_t ipn1[6] = {1, 0, 0, 0, 0, 0};
  const uint8_t ipn2[6] = {2, 0, 0, 0, 0, 0};
  const uint8_t ipnHi[6] = {0, 0, 0, 0, 0, 1};
  CHECK(bipIpnNewer(ipn2, ipn1));
  CHECK(!bipIpnNewer(ipn1, ipn1));
  CHECK(!bipIpnNewer(ipn1, ipn2));
  CHECK(bipIpnNewer(ipnHi, ipn2));
}

static void testRsnMgmtCipherParse()
{
  // Omitted Group Management Cipher Suite defaults to BIP-CMAC-128 (6)
  {
    const uint8_t body[] = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                            1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0};
    ScanSecurity s;
    wmiParseRsn(s, body, sizeof body);
    CHECK(s.rsn && !s.truncated && s.mgmtCipher == kRsnMgmtCipherBipCmac128 &&
          s.rsnCaps == (kRsnCapMfpCapable | kRsnCapMfpRequired));
  }
  // Explicit BIP-CMAC-128 (00-0F-AC:6) after 1 PMKID
  {
    std::vector<uint8_t> body = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                                 1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0, 1, 0};
    body.insert(body.end(), 16, 0xaa);
    body.insert(body.end(), {0x00, 0x0f, 0xac, 6});
    ScanSecurity s;
    wmiParseRsn(s, body.data(), uint32_t(body.size()));
    CHECK(!s.truncated && s.mgmtCipher == kRsnMgmtCipherBipCmac128);
  }
  // Explicit BIP-GMAC-256 (00-0F-AC:12)
  {
    const uint8_t body[] = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                            1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0, 0, 0, 0x00, 0x0f, 0xac, 12};
    ScanSecurity s;
    wmiParseRsn(s, body, sizeof body);
    CHECK(!s.truncated && s.mgmtCipher == 12);
  }
  // Explicit 00-0F-AC:0 must map to 0xff (never alias default 6)
  {
    const uint8_t body[] = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                            1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0, 0, 0, 0x00, 0x0f, 0xac, 0};
    ScanSecurity s;
    wmiParseRsn(s, body, sizeof body);
    CHECK(!s.truncated && s.mgmtCipher == 0xff);
  }
  // Non-00-0F-AC OUI and truncated Group Mgmt Cipher Suite map to 0xff
  {
    const uint8_t body[] = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                            1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0, 0, 0, 0x00, 0x50, 0xf2, 6};
    ScanSecurity s;
    wmiParseRsn(s, body, sizeof body);
    CHECK(!s.truncated && s.mgmtCipher == 0xff);
  }
  {
    const uint8_t body[] = {1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4,
                            1, 0, 0x00, 0x0f, 0xac, 6, 0xc0, 0, 0, 0, 0x00, 0x0f};
    ScanSecurity s;
    wmiParseRsn(s, body, sizeof body);
    CHECK(s.truncated && s.mgmtCipher == 0xff);
  }
}

static void testProtectedDeauthAndPmfGate()
{
  // Unicast PMF Deauth: dot11Classify must skip 8-byte CCMP IV (PN0..PN1 != reason!) and read f[32..33]
  const auto pd = buildProtectedDeauth(0x0000112233445566ull & 0xffffffffffffull, 7, kDot11Deauth);
  Dot11Answer a = dot11Classify(pd.data(), uint32_t(pd.size()), kOwn, kAp);
  CHECK(a.kind == kDot11AnsDeauth && a.toUs && a.fromBssid && a.protectedFrame);
  CHECK(a.reason == 7 && a.pn == 0x112233445566ull);

  // Truncated (<42B) or bad CCMP IV rejected
  CHECK(dot11Classify(pd.data(), 41, kOwn, kAp).kind == kDot11AnsNone);
  const auto noExtIv = buildProtectedDeauth(1, 7, kDot11Deauth, false, 0);
  CHECK(dot11Classify(noExtIv.data(), uint32_t(noExtIv.size()), kOwn, kAp).kind == kDot11AnsNone);
  const auto badRsvd = buildProtectedDeauth(1, 7, kDot11Deauth, true, 1);
  CHECK(dot11Classify(badRsvd.data(), uint32_t(badRsvd.size()), kOwn, kAp).kind == kDot11AnsNone);

  // Protected TX Deauth builder
  uint8_t out[64] = {};
  std::memset(out, 0xee, sizeof out);
  uint64_t txPn = 0x123456789ab0ull;
  const uint32_t n = dot11BuildDeauth(out, sizeof out, kOwn, kAp, 9, kDot11ReasonLeaving, true, &txPn);
  CHECK(n == 42 && txPn == 0x123456789ab1ull);
  CHECK(out[0] == kDot11Deauth && out[1] == 0x40u);
  uint64_t readPn = 0;
  CHECK(dot11CcmpReadPn(out + 24, readPn) && readPn == 0x123456789ab1ull);
  CHECK(uint16_t(out[32] | (out[33] << 8)) == kDot11ReasonLeaving);
  for (uint32_t i = 34; i < 42; ++i) CHECK(out[i] == 0);
  CHECK(dot11BuildDeauth(out, 41, kOwn, kAp, 9, kDot11ReasonLeaving, true, &txPn) == 0);
  CHECK(dot11BuildDeauth(out, sizeof out, kOwn, kAp, 9, kDot11ReasonLeaving, true, nullptr) == 0);

  // Sta PMF gate: unicast before/after PTK, broadcast before/after IGTK, replay, and key wipe
  Sta s;
  s.rsn = true;
  s.akm = kRsnAkmPskSha256;
  s.assocAnswered = true;
  s.assocStatus = kDot11StatusSuccess;

  // Before PTK install: unprotected unicast Deauth allowed (bad password during 4-way); protected rejected
  std::vector<uint8_t> plainUni(26, 0);
  plainUni[0] = kDot11Deauth;
  std::memcpy(plainUni.data() + 4, kOwn, 6);
  std::memcpy(plainUni.data() + 10, kAp, 6);
  std::memcpy(plainUni.data() + 16, kAp, 6);
  plainUni[24] = 15;
  Dot11Answer pu = dot11Classify(plainUni.data(), uint32_t(plainUni.size()), kOwn, kAp);
  CHECK(staPmfEndAllowed(s, plainUni.data(), uint32_t(plainUni.size()), pu));
  CHECK(!staPmfEndAllowed(s, pd.data(), uint32_t(pd.size()), a));

  // Before IGTK install (while associated): unprotected broadcast Deauth MUST be dropped!
  std::vector<uint8_t> plainBc = plainUni;
  std::memcpy(plainBc.data() + 4, kBcast, 6);
  Dot11Answer pb = dot11Classify(plainBc.data(), uint32_t(plainBc.size()), kOwn, kAp);
  CHECK(!staPmfEndAllowed(s, plainBc.data(), uint32_t(plainBc.size()), pb));

  // After PTK install: unprotected unicast rejected, PN == 0 rejected, protected unicast accepted with strict PN replay
  s.pmf.txProtected = true;
  CHECK(!staPmfEndAllowed(s, plainUni.data(), uint32_t(plainUni.size()), pu));
  const auto pd0 = buildProtectedDeauth(0, 4);
  Dot11Answer a0 = dot11Classify(pd0.data(), uint32_t(pd0.size()), kOwn, kAp);
  CHECK(!staPmfEndAllowed(s, pd0.data(), uint32_t(pd0.size()), a0) && !s.pmf.rxMgmtPnSet);
  const auto pd10 = buildProtectedDeauth(10, 4);
  Dot11Answer a10 = dot11Classify(pd10.data(), uint32_t(pd10.size()), kOwn, kAp);
  CHECK(staPmfEndAllowed(s, pd10.data(), uint32_t(pd10.size()), a10));
  CHECK(!staPmfEndAllowed(s, pd10.data(), uint32_t(pd10.size()), a10));   // equal PN replay dropped
  const auto pd9 = buildProtectedDeauth(9, 4);
  Dot11Answer a9 = dot11Classify(pd9.data(), uint32_t(pd9.size()), kOwn, kAp);
  CHECK(!staPmfEndAllowed(s, pd9.data(), uint32_t(pd9.size()), a9));     // older PN dropped
  const auto pd11 = buildProtectedDeauth(11, 2, kDot11Disassoc);
  Dot11Answer a11 = dot11Classify(pd11.data(), uint32_t(pd11.size()), kOwn, kAp);
  CHECK(staPmfEndAllowed(s, pd11.data(), uint32_t(pd11.size()), a11) && a11.reason == 2);

  // After IGTK arm with rsc = 5: IPN <= 5 rejected, IPN == 6 accepted, replay == 6 rejected, wrong keyId rejected
  const uint8_t igtk[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  CHECK(staPmfArm(s, 4, igtk, 5));
  auto bc5 = buildBipDeauth(igtk, 4, 5, 6);
  CHECK(!staPmfEndAllowed(s, bc5.data(), uint32_t(bc5.size()), dot11Classify(bc5.data(), uint32_t(bc5.size()), kOwn, kAp)));
  auto bcWrongId = buildBipDeauth(igtk, 5, 6, 6);
  CHECK(!staPmfEndAllowed(s, bcWrongId.data(), uint32_t(bcWrongId.size()),
                          dot11Classify(bcWrongId.data(), uint32_t(bcWrongId.size()), kOwn, kAp)));
  auto bc6 = buildBipDeauth(igtk, 4, 6, 6);
  CHECK(staPmfEndAllowed(s, bc6.data(), uint32_t(bc6.size()), dot11Classify(bc6.data(), uint32_t(bc6.size()), kOwn, kAp)));
  CHECK(!staPmfEndAllowed(s, bc6.data(), uint32_t(bc6.size()), dot11Classify(bc6.data(), uint32_t(bc6.size()), kOwn, kAp)));

  // Reset wipes IGTK key bytes
  staPmfReset(s);
  CHECK(!s.pmf.have && !s.pmf.txProtected && !s.pmf.rxMgmtPnSet);
  for (uint8_t b : s.pmf.key) CHECK(b == 0);
}

static void testSecurityFitsPmf()
{
  auto makeNet = [](uint32_t akm, uint16_t caps, uint8_t group, uint8_t mgmt) {
    Sta s;
    s.security = 1;   // WPA2-PSK
    s.choice.net.capability = kDot11CapEss | kDot11CapPrivacy;
    s.choice.net.security.rsn = true;
    s.choice.net.security.pairwise = 1u << kRsnCipherCcmp;
    s.choice.net.security.groupCipher = group;
    s.choice.net.security.akm = akm;
    s.choice.net.security.rsnCaps = caps;
    s.choice.net.security.mgmtCipher = mgmt;
    return s;
  };
  // WPA2+PMF Required with AKM 6 -> selects AKM 6 + MFPC|MFPR
  {
    Sta s = makeNet(1u << kRsnAkmPskSha256, kRsnCapMfpCapable | kRsnCapMfpRequired, kRsnCipherCcmp,
                    kRsnMgmtCipherBipCmac128);
    CHECK(stadetail::securityFits(s) && s.akm == kRsnAkmPskSha256 && staPmfActive(s));
    CHECK(staOwnRsnCaps(s) == (kRsnCapMfpCapable | kRsnCapMfpRequired));
  }
  // WPA2+PMF Capable with both AKM 2 and AKM 6 -> prefers AKM 6 + MFPC (MFPR=0)
  {
    Sta s = makeNet((1u << kRsnAkmPsk) | (1u << kRsnAkmPskSha256), kRsnCapMfpCapable, kRsnCipherCcmp,
                    kRsnMgmtCipherBipCmac128);
    CHECK(stadetail::securityFits(s) && s.akm == kRsnAkmPskSha256 && staPmfActive(s));
    CHECK(staOwnRsnCaps(s) == kRsnCapMfpCapable);
    uint8_t rsn[64] = {};
    const uint32_t n = netRsnElement(rsn, sizeof rsn, s.groupCipher, s.pairwise, s.akm, staOwnRsnCaps(s));
    CHECK(n == 22 && rsn[19] == kRsnAkmPskSha256 && uint16_t(rsn[20] | (rsn[21] << 8)) == kRsnCapMfpCapable);
  }
  // AKM 2 only with MFPR=1 -> rejected
  {
    Sta s = makeNet(1u << kRsnAkmPsk, kRsnCapMfpCapable | kRsnCapMfpRequired, kRsnCipherCcmp, kRsnMgmtCipherBipCmac128);
    CHECK(!stadetail::securityFits(s));
  }
  // AKM 6 + MFPR=1 + unsupported Group Mgmt Cipher (BIP-GMAC-256) -> rejected
  {
    Sta s = makeNet(1u << kRsnAkmPskSha256, kRsnCapMfpCapable | kRsnCapMfpRequired, kRsnCipherCcmp, 12);
    CHECK(!stadetail::securityFits(s));
  }
  // AKM 2 + AKM 6 + MFPC=1 + unsupported Group Mgmt Cipher -> falls back to AKM 2 without PMF
  {
    Sta s = makeNet((1u << kRsnAkmPsk) | (1u << kRsnAkmPskSha256), kRsnCapMfpCapable, kRsnCipherCcmp, 12);
    CHECK(stadetail::securityFits(s) && s.akm == kRsnAkmPsk && !staPmfActive(s) && staOwnRsnCaps(s) == 0);
  }
}

static void testHostSwIgtkKeys()
{
  // Wire parsing of cipher-7 IGTK
  auto buildKeyMsg = [](const sm8750_wifi_8021x_key &k, uint32_t seq) {
    std::vector<uint8_t> m(8 + sizeof k, 0);
    const uint16_t type = SM8750_WIFI_8021X_KEY, len = uint16_t(m.size());
    std::memcpy(m.data(), &type, 2);
    std::memcpy(m.data() + 2, &len, 2);
    std::memcpy(m.data() + 4, &seq, 4);
    std::memcpy(m.data() + 8, &k, sizeof k);
    return m;
  };
  sm8750_wifi_8021x_key igtk = {};
  igtk.generation = 7;
  igtk.group = 1;
  igtk.index = 4;
  igtk.cipher = kWmiCipherCmac;
  igtk.key_len = 16;
  igtk.rsc = 0x000000000001ull;
  std::memset(igtk.key, 0x5a, 16);

  auto m = buildKeyMsg(igtk, 10);
  NetRequest r = netParseRequest(m.data(), uint32_t(m.size()));
  CHECK(r.kind == kNetReqKey && netKeysIsIgtk(r.key) && r.key.index == 4);
  netWipeRequest(r);

  igtk.index = 5;
  m = buildKeyMsg(igtk, 11);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqKey);

  // Invalid IGTK shapes rejected and wiped
  sm8750_wifi_8021x_key bad = igtk;
  bad.group = 0;
  m = buildKeyMsg(bad, 12);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqNone);
  bad = igtk;
  bad.index = 3;
  m = buildKeyMsg(bad, 13);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqNone);
  bad = igtk;
  bad.index = 6;
  m = buildKeyMsg(bad, 14);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqNone);
  bad = igtk;
  bad.key_len = 32;
  m = buildKeyMsg(bad, 15);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqNone);

  // NetKeys ordering: IGTK held until pairwiseDone, never returned by netKeysNext, never masks GTK failure
  NetKeys k;
  sm8750_wifi_8021x_key ptk = {}, gtk = {};
  ptk.cipher = kRsnCipherCcmp;
  ptk.key_len = 16;
  ptk.key[0] = 0x11;
  gtk.group = 1;
  gtk.index = 1;
  gtk.cipher = kRsnCipherCcmp;
  gtk.key_len = 16;
  gtk.key[0] = 0x22;

  CHECK(netKeysOffer(k, igtk, 3));
  CHECK(!netKeysOffer(k, igtk, 4));   // EBUSY while IGTK waiting
  CHECK(netKeysOffer(k, gtk, 2));
  CHECK(netKeysOffer(k, ptk, 1));

  uint32_t seq = 0;
  sm8750_wifi_8021x_key out = {};
  CHECK(!netKeysTakeIgtk(k, out, seq));   // held until pairwiseDone
  const sm8750_wifi_8021x_key *next = netKeysNext(k, &seq);
  CHECK(next && !next->group && seq == 1);
  netKeysSent(k, false, 100, 0, kAp);
  CHECK(netKeysMatches(k, 0, 0, kWmiKeyPairwise, kAp, true));
  CHECK(!netKeysMatches(k, 0, 0, kWmiKeyGroup, kAp, true));
  CHECK(!netKeysMatches(k, 0, 0, kWmiKeyPairwise, kAp, false));
  CHECK(!netKeysMatches(k, 1, 0, kWmiKeyPairwise, kAp, true));
  CHECK(!netKeysMatches(k, 0, 1, kWmiKeyPairwise, kAp, true));
  CHECK(!netKeysMatches(k, 0, 0, kWmiKeyPairwise, kOwn, true));
  CHECK(netKeysDone(k, true) == 1 && k.pairwiseDone);

  // Now IGTK can be installed in host software without touching firmware
  CHECK(netKeysTakeIgtk(k, out, seq) && seq == 3 && out.index == 5 && out.key[0] == 0x5a);
  for (uint8_t b : k.igtk.key) CHECK(b == 0);   // wiped on dequeue
  netKeysIgtkDone(k, true);
  CHECK(k.igtkDone && !netKeysReady(k, true));   // GTK not installed yet!

  // GTK dispatched and fails -> netKeysReady stays false, keyFailed is true (IGTK did NOT mask GTK failure!)
  next = netKeysNext(k, &seq);
  CHECK(next && next->group && next->index == 1 && seq == 2);
  netKeysSent(k, true, 200, 0, kAp);
  CHECK(netKeysMatches(k, 0, 1, kWmiKeyGroup, kAp, true));
  CHECK(!netKeysMatches(k, 0, 1, kWmiKeyPairwise, kAp, true));
  CHECK(netKeysDone(k, false) == 2 && !k.groupDone && k.keyFailed && !netKeysReady(k, true));

  // Retry GTK succeeds -> netKeysReady(k, true) becomes true
  CHECK(netKeysOffer(k, gtk, 5));
  CHECK(netKeysNext(k, &seq) && seq == 5);
  netKeysSent(k, true, 300, 0, kAp);
  // Client disconnect mid-flight orphans seq while keeping inFlight + pairwiseDone
  netKeysClientDisconnect(k);
  CHECK(k.inFlight && k.inFlightSeq == 0 && k.pairwiseDone && k.igtkDone);
  CHECK(netKeysDone(k, true) == 0 && k.groupDone && netKeysReady(k, true));

  // Non-PMF IGTK rejection wipes key and increments refused
  NetKeys k2;
  CHECK(netKeysOffer(k2, igtk, 9));
  CHECK(netKeysRejectIgtk(k2, seq) && seq == 9 && k2.refused == 1 && !k2.igtkWaiting);
  for (uint8_t b : k2.igtk.key) CHECK(b == 0);
}

static void testStaProtectedTeardown()
{
  Sta s;
  uint8_t deauthBuf[128] = {};
  s.env.ownMac = kOwn;
  s.env.frame[kStaFrameDeauth] = StaDma{deauthBuf, 0x10000000ull, sizeof deauthBuf};
  std::memcpy(s.bssid, kAp, 6);
  s.options.vdevId = 0;
  s.options.flags = kStaFlagDeauth;
  s.options.stepMs = 1000;
  s.options.paceMs = 0;
  s.rsn = true;
  s.akm = kRsnAkmPskSha256;
  s.vdevUp = true;
  s.pmf.txProtected = true;
  const uint8_t igtk[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  CHECK(staPmfArm(s, 4, igtk, 5));
  s.step = kStaTeardown;
  s.tdPhase = 0;

  staRun(s, 1000);
  CHECK(s.deauthSent && s.outLength > 0);
  CHECK(s.lastFrameCheck == kStaFrameCheckAll);   // Protected flag (0x40) passes kStaChkFlags
  CHECK(s.pmf.txMgmtPn == 1);
  CHECK(deauthBuf[0] == kDot11Deauth && deauthBuf[1] == 0x40u);
  uint64_t pn = 0;
  CHECK(dot11CcmpReadPn(deauthBuf + 24, pn) && pn == 1);
  CHECK(uint16_t(deauthBuf[32] | (deauthBuf[33] << 8)) == kDot11ReasonLeaving);

  // Completing teardown into kStaDone wipes IGTK and PMF state.
  s.outLength = 0;
  s.tdPhase = 6;
  staRun(s, 2000);
  CHECK(s.step == kStaDone && !s.pmf.have && !s.pmf.txProtected);
  for (uint8_t b : s.pmf.key) CHECK(b == 0);

  // Non-teardown fail() directly into kStaStopped also wipes IGTK and PMF state.
  Sta s2;
  s2.rsn = true;
  s2.akm = kRsnAkmPskSha256;
  CHECK(staPmfArm(s2, 4, igtk, 9));
  stadetail::fail(s2, kStaErrSecurity, 3000);
  CHECK(s2.step == kStaStopped && !s2.pmf.have);
  for (uint8_t b : s2.pmf.key) CHECK(b == 0);
}

static void testSaeProfile()
{
  const char saeText[] = "ssid=wpa3-lab\nsecurity=wpa3-sae\npsk=correct horse battery\n";
  sm8750_wifi_profile p = {};
  CHECK(sm8750_wifi_profile_parse(reinterpret_cast<const uint8_t *>(saeText), sizeof saeText - 1, &p) == nullptr);
  CHECK(p.security == Sm8750WifiSecSae && p.psk_len == 21);
  CHECK(std::strcmp(sm8750_wifi_security_name(Sm8750WifiSecSae), "WPA3-SAE") == 0);
  // 64 non-hex ASCII password is valid for SAE
  std::memset(p.psk, 'z', 64);
  p.psk_len = 64;
  CHECK(sm8750_wifi_profile_problem(&p, sizeof p) == nullptr);
  // 64-hex raw PSK is rejected for SAE (reserved for WPA2)
  std::memset(p.psk, 'a', 64);
  CHECK(sm8750_wifi_profile_problem(&p, sizeof p) != nullptr);
  // Control byte or <8 bytes rejected
  std::memset(p.psk, 'x', 10);
  p.psk_len = 10;
  p.psk[3] = 0x7f;
  CHECK(sm8750_wifi_profile_problem(&p, sizeof p) != nullptr);
  p.psk_len = 7;
  p.psk[3] = 'x';
  CHECK(sm8750_wifi_profile_problem(&p, sizeof p) != nullptr);
}

static std::vector<uint8_t> buildBeaconWithIes(const std::vector<uint8_t> &ies, uint8_t subtype = kDot11SubtypeBeacon)
{
  std::vector<uint8_t> f(kDot11HeaderBytes + kDot11BeaconFixedBytes, 0);
  f[0] = subtype;
  std::memcpy(f.data() + 4, kBcast, 6);
  std::memcpy(f.data() + 10, kAp, 6);
  std::memcpy(f.data() + 16, kAp, 6);
  f[kDot11HeaderBytes + 8] = 100;
  f[kDot11HeaderBytes + 10] = 0x11;   // ESS | Privacy
  f.insert(f.end(), ies.begin(), ies.end());
  return f;
}

static void testRsnxeParseAndMerge()
{
  const std::vector<uint8_t> baseIes = {
      0, 4, 't', 'e', 's', 't',
      3, 1, 36,
      48, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 8, 0xc0, 0,
  };
  // Valid 3-byte RSNXE with H2E bit (0x20, field len nibble 0 => 1 byte)
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 1, 0x20});
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(!e.rsnxeMalformed && e.rsnxeLength == 3 && e.rsnxe[0] == 244 && e.rsnxe[1] == 1 && e.rsnxe[2] == 0x20);
  }
  // Valid 4-byte RSNXE (field len nibble 1 => 2 bytes)
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 2, 0x21, 0x00});
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(!e.rsnxeMalformed && e.rsnxeLength == 4);
  }
  // Malformed RSNXE: length mismatch (nibble 0 != 2 bytes)
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 2, 0x20, 0x00});
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(e.rsnxeMalformed && e.rsnxeLength == 0);
  }
  // Duplicate RSNXE -> malformed
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 1, 0x20, 244, 1, 0x20});
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(e.rsnxeMalformed && e.rsnxeLength == 0);
  }
  // Truncated RSNXE (element length extends past frame end) fails closed by setting rsnxeMalformed
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 2, 0x20});   // claims 2-byte body, only 1 byte present
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(e.rsnxeMalformed && e.rsnxeLength == 0);
  }
  // Valid RSNXE followed by a truncated RSNXE clears rsnxeLength and marks rsnxeMalformed
  {
    auto ies = baseIes;
    ies.insert(ies.end(), {244, 1, 0x20, 244, 2, 0x20});
    auto f = buildBeaconWithIes(ies);
    ScanEntry e;
    bool isProbe = false;
    CHECK(wmiParseBeacon(e, f.data(), uint32_t(f.size()), isProbe));
    CHECK(e.rsnxeMalformed && e.rsnxeLength == 0);
  }
  // Merge test: beacon with RSNXE, then fresh RSN probe without RSNXE clears stale RSNXE,
  // malformed RSNXE sets rsnxeMalformed, fresh RSN beacon without RSNXE clears rsnxeMalformed, and valid restores RSNXE.
  {
    ScanListWith<4> list;
    auto iesGood = baseIes;
    iesGood.insert(iesGood.end(), {244, 1, 0x20});
    auto fGood = buildBeaconWithIes(iesGood);
    WmiMgmtRx rx;
    rx.freq = 5180;
    rx.channel = 36;
    rx.snr = 40;
    rx.frame = fGood.data();
    rx.bytes = uint32_t(fGood.size());
    ScanEntry *e = scanAdd(list, rx);
    CHECK(e && !e->rsnxeMalformed && e->rsnxeLength == 3);

    auto fNoRsnxe = buildBeaconWithIes(baseIes, kDot11SubtypeProbeResponse);
    rx.frame = fNoRsnxe.data();
    rx.bytes = uint32_t(fNoRsnxe.size());
    e = scanAdd(list, rx);
    CHECK(e && !e->rsnxeMalformed && e->rsnxeLength == 0 && e->rsnxe[0] == 0);

    auto iesBad = baseIes;
    iesBad.insert(iesBad.end(), {244, 0});
    auto fBad = buildBeaconWithIes(iesBad);
    rx.frame = fBad.data();
    rx.bytes = uint32_t(fBad.size());
    e = scanAdd(list, rx);
    CHECK(e && e->rsnxeMalformed && e->rsnxeLength == 0);

    // Clean RSN frame without RSNXE clears stale rsnxeMalformed flag
    rx.frame = fNoRsnxe.data();
    rx.bytes = uint32_t(fNoRsnxe.size());
    e = scanAdd(list, rx);
    CHECK(e && !e->rsnxeMalformed && e->rsnxeLength == 0);

    rx.frame = fGood.data();
    rx.bytes = uint32_t(fGood.size());
    e = scanAdd(list, rx);
    CHECK(e && !e->rsnxeMalformed && e->rsnxeLength == 3);
  }
}

static void testSaeWireAndRelay()
{
  // AUTH_TX parsing & wiping + AUTH_RX building + 43-byte PMKID+RSNXE netRsnElement
  auto buildAuthMsg = [](const sm8750_wifi_8021x_auth &a, uint32_t seq) {
    std::vector<uint8_t> m(8 + sizeof a, 0);
    const uint16_t type = SM8750_WIFI_8021X_AUTH_TX, len = uint16_t(m.size());
    std::memcpy(m.data(), &type, 2);
    std::memcpy(m.data() + 2, &len, 2);
    std::memcpy(m.data() + 4, &seq, 4);
    std::memcpy(m.data() + 8, &a, sizeof a);
    return m;
  };
  sm8750_wifi_8021x_auth commit = {};
  commit.generation = 12;
  commit.transaction = SM8750_WIFI_8021X_AUTH_TX_COMMIT;
  commit.payload_len = SM8750_WIFI_8021X_AUTH_COMMIT_BYTES;
  commit.status = SM8750_WIFI_SAE_H2E_STATUS;
  commit.payload[0] = 19;
  std::memset(commit.payload + 2, 0x33, 96);
  auto m = buildAuthMsg(commit, 1);
  NetRequest r = netParseRequest(m.data(), uint32_t(m.size()));
  CHECK(r.kind == kNetReqAuth && r.generation == 12 && r.auth.status == 126 && r.auth.payload_len == 98);
  netWipeRequest(r);
  for (uint8_t b : r.auth.payload) CHECK(b == 0);

  // Bad AUTH_TX status on commit (not 0 or 126) rejected and wiped
  sm8750_wifi_8021x_auth bad = commit;
  bad.status = 13;
  m = buildAuthMsg(bad, 2);
  r = netParseRequest(m.data(), uint32_t(m.size()));
  CHECK(r.kind == kNetReqNone && r.error == 22);
  for (uint8_t b : r.auth.payload) CHECK(b == 0);

  // VERIFIED / MISMATCH verdicts
  sm8750_wifi_8021x_auth verdict = {};
  verdict.generation = 12;
  verdict.transaction = SM8750_WIFI_8021X_AUTH_TX_VERIFIED;
  m = buildAuthMsg(verdict, 3);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqAuth);
  verdict.pmkid_len = 16;   // verdicts carry no PMKID
  m = buildAuthMsg(verdict, 4);
  CHECK(netParseRequest(m.data(), uint32_t(m.size())).kind == kNetReqNone);

  // netBuildAuthRx
  uint8_t rxMsg[kNetHdrBytes + sizeof(sm8750_wifi_8021x_auth)] = {};
  CHECK(netBuildAuthRx(rxMsg, sizeof rxMsg, 7, 12, SM8750_WIFI_8021X_AUTH_TX_COMMIT, 126, commit.payload, 98) == sizeof rxMsg);
  CHECK(netBuildAuthRx(rxMsg, sizeof rxMsg, 7, 12, SM8750_WIFI_8021X_AUTH_TX_COMMIT, 126, commit.payload, 34) == 0);

  // netRsnElement with PMKID + RSNXE (43 bytes) matches AssocRequest RSNE + RSNXE
  uint8_t pmkid[16];
  for (unsigned i = 0; i < 16; ++i) pmkid[i] = uint8_t(0x90 + i);
  uint8_t ownRsn[64] = {};
  const uint32_t ownLen = netRsnElement(ownRsn, sizeof ownRsn, kRsnCipherCcmp, kRsnCipherCcmp, kRsnAkmSae,
                                        kRsnCapMfpCapable | kRsnCapMfpRequired, pmkid, true);
  CHECK(ownLen == 43 && ownRsn[0] == 48 && ownRsn[1] == 38 && ownRsn[19] == kRsnAkmSae &&
        ownRsn[20] == 0xc0 && ownRsn[22] == 1 && ownRsn[23] == 0 && std::memcmp(ownRsn + 24, pmkid, 16) == 0 &&
        ownRsn[40] == 244 && ownRsn[41] == 1 && ownRsn[42] == 0x20);

  // SaeRelay H2E state machine: anti-downgrade, commit/confirm, verified, mismatch, timeout, wipe
  SaeRelay rel;
  saeRelayBegin(rel, 1000, 4000, true);
  uint8_t cPay[kSaeCommitBytes] = {};
  cPay[0] = 19;
  std::memset(cPay + 2, 0x44, 96);
  uint8_t cfPay[kSaeConfirmFrameBytes] = {};
  cfPay[0] = 1;
  std::memset(cfPay + 2, 0x55, 32);
  // H2E rejects H&P status 0 commit from client
  CHECK(saeRelayPortAuth(rel, 1, 0, cPay, sizeof cPay, nullptr, 1010, 1000) == kSaePortRefused);
  // Confirm before AP commit refused
  CHECK(saeRelayPortAuth(rel, 2, 0, cfPay, sizeof cfPay, pmkid, 1010, 1000) == kSaePortRefused);
  // Valid H2E commit (status 126)
  CHECK(saeRelayPortAuth(rel, 1, 126, cPay, sizeof cPay, nullptr, 1020, 1000) == kSaePortSend);
  CHECK(rel.state == kSaeWaitApCommit && rel.sentCommit);
  // Retry tick before deadline does nothing; after deadline retries, then fails on timeout
  CHECK(saeRelayTick(rel, 2000, 2, 1000) == kSaeTickNone);
  CHECK(saeRelayTick(rel, 2021, 2, 1000) == kSaeTickRetry && rel.tries == 2);
  // AP commit arrives (status 126)
  CHECK(saeRelayAirAuth(rel, 1, 126, cPay, sizeof cPay, 2100, 4000) && rel.state == kSaeOpen && rel.relayId == 1);
  // Client confirm with PMKID
  CHECK(saeRelayPortAuth(rel, 2, 0, cfPay, sizeof cfPay, pmkid, 2120, 1000) == kSaePortSend && rel.pmkidSet);
  // AP confirm arrives (status 0)
  CHECK(saeRelayAirAuth(rel, 2, 0, cfPay, sizeof cfPay, 2140, 4000) && rel.seenConfirm && rel.relayId == 2);
  // Supplicant sends VERIFIED
  CHECK(saeRelayPortAuth(rel, SM8750_WIFI_8021X_AUTH_TX_VERIFIED, 0, nullptr, 0, nullptr, 2150, 1000) == kSaePortVerdict);
  CHECK(saeRelayDone(rel) && rel.verified == 1);
  // Reset wipes PMKID and payload buffers
  saeRelayReset(rel);
  for (uint8_t b : rel.pmkid) CHECK(b == 0);
  for (uint8_t b : rel.lastPayload) CHECK(b == 0);
  for (uint8_t b : rel.relayPayload) CHECK(b == 0);
}

static std::vector<uint8_t> buildWmiMgmtRxEvent(const uint8_t *frame, uint32_t frameLen)
{
  const uint32_t hdrWords = 17;
  const uint32_t padded = (frameLen + 3u) & ~3u;
  std::vector<uint8_t> ev(4 + hdrWords * 4 + 4 + padded, 0);
  auto put32 = [&](size_t off, uint32_t v) {
    ev[off] = uint8_t(v);
    ev[off + 1] = uint8_t(v >> 8);
    ev[off + 2] = uint8_t(v >> 16);
    ev[off + 3] = uint8_t(v >> 24);
  };
  put32(0, (hdrWords * 4) | (uint32_t(kWmiTagMgmtRxHeader) << kWmiTlvTagShift));
  put32(4 + 4 * 4, frameLen);
  put32(4 + 4 * 5, 0);
  const size_t arrOff = 4 + hdrWords * 4;
  put32(arrOff, padded | (uint32_t(kWmiTagArrayByte) << kWmiTlvTagShift));
  std::memcpy(ev.data() + arrOff + 4, frame, frameLen);
  return ev;
}

static void testStaSaeJoinAndEdgeCases()
{
  CHECK(staAssociationGeneration(0, 0) == 1);
  CHECK(staAssociationGeneration(5, 4) == 5);
  CHECK(staAssociationGeneration(0, 5) == 6);

  // securityFits for WPA3-SAE (H2E, H&P, and fail-closed guards)
  auto makeSaeSta = [](bool mfpc, uint8_t mgmt, bool h2e, bool badRsnxe, uint8_t rsnLen) {
    Sta s;
    s.security = Sm8750WifiSecSae;
    s.choice.found = true;
    s.choice.freq = 5180;
    s.choice.channel = 36;
    s.choice.band5 = true;
    std::memcpy(s.bssid, kAp, 6);
    s.choice.net.capability = kDot11CapEss | kDot11CapPrivacy;
    s.choice.net.security.rsn = true;
    s.choice.net.security.pairwise = 1u << kRsnCipherCcmp;
    s.choice.net.security.groupCipher = kRsnCipherCcmp;
    s.choice.net.security.akm = 1u << kRsnAkmSae;
    s.choice.net.security.rsnCaps = mfpc ? (kRsnCapMfpCapable | kRsnCapMfpRequired) : 0;
    s.choice.net.security.mgmtCipher = mgmt;
    s.choice.net.rsnElementLength = rsnLen;
    s.choice.net.rsnElement[0] = kDot11ElementRsn;
    s.choice.net.rsnElement[1] = rsnLen >= 2 ? uint8_t(rsnLen - 2) : 0;
    s.choice.net.rsnxeMalformed = badRsnxe;
    if (h2e) {
      s.choice.net.rsnxe[0] = kDot11ElementRsnxe;
      s.choice.net.rsnxe[1] = 1;
      s.choice.net.rsnxe[2] = kRsnxeSaeH2e;
      s.choice.net.rsnxeLength = 3;
    }
    return s;
  };
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, true, false, 22);
    CHECK(stadetail::securityFits(s) && s.saeActive && s.saeH2e && s.akm == kRsnAkmSae && staPmfActive(s));
    CHECK(staOwnRsnCaps(s) == (kRsnCapMfpCapable | kRsnCapMfpRequired));
  }
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, false, false, 22);
    CHECK(stadetail::securityFits(s) && s.saeActive && !s.saeH2e);
  }
  {
    Sta s = makeSaeSta(false, kRsnMgmtCipherBipCmac128, true, false, 22);   // missing MFPC
    CHECK(!stadetail::securityFits(s));
  }
  {
    Sta s = makeSaeSta(true, 12, true, false, 22);   // non-BIP-CMAC-128
    CHECK(!stadetail::securityFits(s));
  }
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, true, true, 22);   // malformed RSNXE
    CHECK(!stadetail::securityFits(s));
  }
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, true, false, 63);   // 63 + 3 = 66 > 64 ap_rsn cap
    CHECK(!stadetail::securityFits(s));
  }

  // Full kStaAuth -> kStaAssoc H2E transition + AssocReq carries 40B PMKID RSNE and 3B RSNXE
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, true, false, 22);
    CHECK(stadetail::securityFits(s));
    uint8_t authBuf[256] = {}, assocBuf[512] = {};
    s.env.ownMac = kOwn;
    s.env.frame[kStaFrameAuth] = StaDma{authBuf, 0x10000000ull, sizeof authBuf};
    s.env.frame[kStaFrameAssoc] = StaDma{assocBuf, 0x10001000ull, sizeof assocBuf};
    s.options.vdevId = 0;
    s.options.frameWaitMs = 500;
    s.options.frameTries = 3;
    s.options.paceMs = 0;
    std::memcpy(s.ssid, "wpa3", 4);
    s.ssidLength = 4;
    s.profileSet = true;
    uint32_t armedCount = 0;
    s.ctx = &armedCount;
    s.report = [](void *ctx, uint32_t what, uint32_t a, uint32_t) {
      if (what == kStaRepSaeArmed && a == 1) ++(*static_cast<uint32_t *>(ctx));
    };
    s.step = kStaVdevStart;
    s.vdevStartSent = true;
    // Deliver VDEV_START_RESP(ok) -> arms SAE H2E
    uint8_t startResp[4 + 6 * 4] = {};
    const uint32_t tag = (6 * 4) | (uint32_t(kWmiTagVdevStartRespEvent) << kWmiTlvTagShift);
    std::memcpy(startResp, &tag, 4);
    CHECK(staOnEvent(s, kWmiEvtVdevStartResp, startResp, sizeof startResp, 1000));
    CHECK(s.step == kStaAuth && armedCount == 1 && s.sae.state == kSaeWaitCommit && s.sae.commitStatus == 126);

    // Client Commit
    uint8_t cPay[kSaeCommitBytes] = {};
    cPay[0] = 19;
    std::memset(cPay + 2, 0x22, 96);
    CHECK(stadetail::staSaePortAuth(s, 1, 126, cPay, sizeof cPay, nullptr, 1010) == kSaePortSend);
    CHECK(s.outLength > 0 && s.lastFrameCheck == kStaFrameCheckAll);
    staSent(s, 1010);

    // Peer Commit to SOMEONE ELSE (wrong RA) must be ignored!
    const uint8_t other[6] = {0x02, 0x99, 0x99, 0x99, 0x99, 0x99};
    uint8_t peerCommit[160] = {};
    uint32_t pcLen = dot11BuildAuthSae(peerCommit, sizeof peerCommit, kAp, other, 1, 1, 126, cPay, sizeof cPay);
    // Note dot11BuildAuthSae sets A1=bssid, A2=own, A3=bssid; rewrite A1=other, A2=kAp, A3=kAp
    std::memcpy(peerCommit + 4, other, 6);
    std::memcpy(peerCommit + 10, kAp, 6);
    std::memcpy(peerCommit + 16, kAp, 6);
    auto evOther = buildWmiMgmtRxEvent(peerCommit, pcLen);
    CHECK(!staOnEvent(s, kWmiEvtMgmtRx, evOther.data(), uint32_t(evOther.size()), 1020));
    CHECK(!s.sae.seenCommit);

    // Peer Commit to US
    std::memcpy(peerCommit + 4, kOwn, 6);
    auto evCommit = buildWmiMgmtRxEvent(peerCommit, pcLen);
    CHECK(staOnEvent(s, kWmiEvtMgmtRx, evCommit.data(), uint32_t(evCommit.size()), 1030));
    CHECK(s.sae.seenCommit && s.sae.relayId == 1);

    // Client Confirm + PMKID
    uint8_t cfPay[kSaeConfirmFrameBytes] = {};
    cfPay[0] = 1;
    std::memset(cfPay + 2, 0x77, 32);
    uint8_t pmkid[16];
    for (unsigned i = 0; i < 16; ++i) pmkid[i] = uint8_t(0x80 + i);
    CHECK(stadetail::staSaePortAuth(s, 2, 0, cfPay, sizeof cfPay, pmkid, 1040) == kSaePortSend);
    staSent(s, 1040);

    // Peer Confirm to US
    uint8_t peerConfirm[96] = {};
    uint32_t cfLen = dot11BuildAuthSae(peerConfirm, sizeof peerConfirm, kAp, kOwn, 2, 2, 0, cfPay, sizeof cfPay);
    std::memcpy(peerConfirm + 4, kOwn, 6);
    std::memcpy(peerConfirm + 10, kAp, 6);
    std::memcpy(peerConfirm + 16, kAp, 6);
    auto evConfirm = buildWmiMgmtRxEvent(peerConfirm, cfLen);
    CHECK(staOnEvent(s, kWmiEvtMgmtRx, evConfirm.data(), uint32_t(evConfirm.size()), 1050));
    CHECK(s.sae.seenConfirm && s.sae.relayId == 2);

    // Supplicant VERIFIED -> enters kStaAssoc, then staRun builds AssocReq with 40B PMKID RSNE + 3B RSNXE
    CHECK(stadetail::staSaePortAuth(s, SM8750_WIFI_8021X_AUTH_TX_VERIFIED, 0, nullptr, 0, nullptr, 1060) == kSaePortVerdict);
    CHECK(s.step == kStaAssoc && s.authAnswered && s.authStatus == 0);
    staRun(s, 1070);
    CHECK(s.outLength > 0 && s.lastFrameCheck == kStaFrameCheckAll);
    // Scan AssocReq IEs for 40-byte PMKID RSNE and 3-byte RSNXE
    bool sawRsn40 = false, sawRsnxe = false;
    uint32_t at = kDot11HeaderBytes + 4;
    while (at + 2 <= sizeof assocBuf && assocBuf[at] != 0xff) {
      const uint8_t id = assocBuf[at], len = assocBuf[at + 1];
      if (len == 0 && id == 0) break;
      if (id == kDot11ElementRsn && len == 38 && assocBuf[at + 2 + 17] == kRsnAkmSae &&
          assocBuf[at + 2 + 18] == 0xc0 && assocBuf[at + 2 + 20] == 1 &&
          std::memcmp(assocBuf + at + 2 + 22, pmkid, 16) == 0)
        sawRsn40 = true;
      if (id == kDot11ElementRsnxe && len == 1 && assocBuf[at + 2] == kRsnxeSaeH2e) sawRsnxe = true;
      at += 2 + len;
    }
    CHECK(sawRsn40 && sawRsnxe);
  }

  // Fast-fail on 0-body error SAE Auth response (status 13) without emitting 0-byte AUTH_RX,
  // and pre-assoc Deauth during SAE ends join instead of open-system retry
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, false, false, 22);
    CHECK(stadetail::securityFits(s));
    s.env.ownMac = kOwn;
    s.step = kStaAuth;
    s.peerCreated = true;
    saeRelayBegin(s.sae, 1000, 4000, false);
    uint8_t errAuth[kDot11HeaderBytes + kDot11AuthBodyBytes] = {};
    errAuth[0] = kDot11Auth;
    std::memcpy(errAuth + 4, kOwn, 6);
    std::memcpy(errAuth + 10, kAp, 6);
    std::memcpy(errAuth + 16, kAp, 6);
    errAuth[24] = kDot11AuthSae;
    errAuth[26] = 1;
    errAuth[28] = 13;   // auth algorithm not supported
    auto evErr = buildWmiMgmtRxEvent(errAuth, sizeof errAuth);
    CHECK(staOnEvent(s, kWmiEvtMgmtRx, evErr.data(), uint32_t(evErr.size()), 1050));
    CHECK(s.error == kStaErrAuthRefused && s.authStatus == 13 && s.sae.relayId == 0 && s.step == kStaTeardown);
  }
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, false, false, 22);
    CHECK(stadetail::securityFits(s));
    s.env.ownMac = kOwn;
    s.step = kStaAuth;
    s.peerCreated = true;
    s.tries = 0;
    s.options.frameTries = 3;
    saeRelayBegin(s.sae, 1000, 4000, false);
    uint8_t deauth[kDot11HeaderBytes + 2] = {};
    deauth[0] = kDot11Deauth;
    std::memcpy(deauth + 4, kOwn, 6);
    std::memcpy(deauth + 10, kAp, 6);
    std::memcpy(deauth + 16, kAp, 6);
    deauth[24] = 1;
    auto evD = buildWmiMgmtRxEvent(deauth, sizeof deauth);
    CHECK(staOnEvent(s, kWmiEvtMgmtRx, evD.data(), uint32_t(evD.size()), 1050));
    CHECK(s.disconnect == kStaDiscDeauth && s.error == kStaErrDisconnected && s.step == kStaTeardown);
    // Completing teardown wipes SAE relay secrets (PMKID, TX/RX payloads)
    std::memset(s.sae.pmkid, 0xaa, sizeof s.sae.pmkid);
    s.sae.pmkidSet = true;
    std::memset(s.sae.lastPayload, 0xbb, 16);
    s.sae.lastPayloadBytes = 16;
    s.outLength = 0;
    s.tdPhase = 6;
    staRun(s, 2000);
    CHECK(s.step == kStaStopped && !s.sae.pmkidSet && s.sae.lastPayloadBytes == 0);
    for (uint8_t b : s.sae.pmkid) CHECK(b == 0);
    for (uint8_t b : s.sae.lastPayload) CHECK(b == 0);
  }
  // Non-teardown fail() also wipes SAE relay secrets
  {
    Sta s = makeSaeSta(true, kRsnMgmtCipherBipCmac128, false, false, 22);
    std::memset(s.sae.pmkid, 0x77, sizeof s.sae.pmkid);
    s.sae.pmkidSet = true;
    stadetail::fail(s, kStaErrSecurity, 3000);
    CHECK(s.step == kStaStopped && !s.sae.pmkidSet);
    for (uint8_t b : s.sae.pmkid) CHECK(b == 0);
  }
  // Bounded FIFO SaePortAuthQueue handles back-to-back AUTH_TX(CONFIRM) + AUTH_TX(VERIFIED) without EBUSY
  {
    SaePortAuthQueue q;
    sm8750_wifi_8021x_auth confirm = {}, verified = {}, out = {};
    confirm.generation = 7;
    confirm.transaction = kDot11AuthTransactionConfirm;
    confirm.payload_len = SM8750_WIFI_8021X_AUTH_CONFIRM_BYTES;
    std::memset(confirm.payload, 0x33, confirm.payload_len);
    confirm.pmkid_len = 16;
    std::memset(confirm.pmkid, 0x44, 16);
    verified.generation = 7;
    verified.transaction = SM8750_WIFI_8021X_AUTH_TX_VERIFIED;
    CHECK(netSaeAuthOffer(q, confirm, 101));
    CHECK(netSaeAuthOffer(q, verified, 102));
    CHECK(q.count == 2);
    // Queue fills up to kSaePortAuthSlots (4) and refuses slot 5
    CHECK(netSaeAuthOffer(q, verified, 103));
    CHECK(netSaeAuthOffer(q, verified, 104));
    CHECK(!netSaeAuthOffer(q, verified, 105));
    uint32_t seq = 0;
    CHECK(netSaeAuthTake(q, out, seq) && seq == 101 && out.transaction == kDot11AuthTransactionConfirm &&
          out.pmkid_len == 16 && out.pmkid[0] == 0x44);
    for (uint8_t b : q.slots[0].auth.pmkid) CHECK(b == 0);   // wiped on pop
    for (uint8_t b : q.slots[0].auth.payload) CHECK(b == 0);
    CHECK(netSaeAuthTake(q, out, seq) && seq == 102 && out.transaction == SM8750_WIFI_8021X_AUTH_TX_VERIFIED);
    CHECK(q.count == 2);
    netSaeAuthReset(q);
    CHECK(q.count == 0 && !netSaeAuthTake(q, out, seq));
    for (const auto &slot : q.slots) {
      CHECK(slot.seq == 0 && slot.auth.generation == 0);
      for (uint8_t b : slot.auth.pmkid) CHECK(b == 0);
    }
  }
}

// An associated station with management frame protection, the owner's loop around it, and an access point that answers
// SA Query requests when it is told to.
struct SaQueryRig {
  Sta s;
  std::vector<uint8_t> window = std::vector<uint8_t>(kAssocFrameBuffers * kAssocFrameBytes, 0);
  uint64_t now = 100000, apPn = 10;
  std::vector<std::vector<uint8_t>> sent;   // every action frame that went out
  std::vector<std::array<uint32_t, 3>> reports;
  int64_t answerMs = -1;                    // the access point's answer to each request comes this much later; -1: none
  uint32_t busyTurns = 0;                   // the transport refuses the next command this often
  std::vector<std::pair<uint64_t, std::vector<uint8_t>>> air;

  explicit SaQueryRig(uint8_t akm = kRsnAkmSae)
  {
    s.env.ownMac = kOwn;
    for (unsigned i = 0; i < kAssocFrameBuffers; ++i)
      s.env.frame[i] = StaDma{window.data() + i * kAssocFrameBytes, 0x10000000ull + i * kAssocFrameBytes, kAssocFrameBytes};
    std::memcpy(s.bssid, kAp, 6);
    s.choice.found = s.rsn = s.vdevUp = s.authorized = s.assocAnswered = true;
    s.akm = akm;
    s.options.holdMs = 0;
    s.step = kStaAssociated;
    s.associatedAt = 1000;   // long ago: its step's deadline has passed
    s.ctx = this;
    s.report = [](void *ctx, uint32_t what, uint32_t a, uint32_t b) {
      static_cast<SaQueryRig *>(ctx)->reports.push_back({what, a, b});
    };
    staKeyInstalled(s, false);
  }
  void hear(const std::vector<uint8_t> &frame)
  {
    const auto ev = buildWmiMgmtRxEvent(frame.data(), uint32_t(frame.size()));
    staOnEvent(s, kWmiEvtMgmtRx, ev.data(), uint32_t(ev.size()), now);
  }
  static std::vector<uint8_t> openEnd(uint16_t reason, uint8_t subtype = kDot11Deauth)
  {
    std::vector<uint8_t> f(kDot11HeaderBytes + 2, 0);
    f[0] = subtype;
    std::memcpy(f.data() + 4, kOwn, 6);
    std::memcpy(f.data() + 10, kAp, 6);
    std::memcpy(f.data() + 16, kAp, 6);
    f[24] = uint8_t(reason);
    f[25] = uint8_t(reason >> 8);
    return f;
  }
  static std::vector<uint8_t> query(uint8_t action, uint16_t id, uint64_t pn)
  {
    std::vector<uint8_t> f(kSaQueryBytes, 0);
    CHECK(dot11BuildSaQuery(f.data(), uint32_t(f.size()), kAp, kOwn, 1, action, id, --pn) == kSaQueryBytes);
    std::memcpy(f.data() + 16, kAp, 6);
    return f;
  }
  void run(uint32_t ms)
  {
    for (const uint64_t until = now + ms; now < until; now += 2) {
      for (size_t i = 0; i < air.size();) {
        if (air[i].first > now) {
          ++i;
          continue;
        }
        const auto frame = air[i].second;
        air.erase(air.begin() + long(i));
        hear(frame);
      }
      staRun(s, now);
      if (!s.outLength) continue;
      if (busyTurns) {
        --busyTurns;
        continue;
      }
      uint32_t size = 0;
      const uint8_t *c = wmiFind(s.out + 4, s.outLength - 4, kWmiTagMgmtTxSendCmd, &size);
      if (c && s.step == kStaAssociated) {
        CHECK(s.lastFrameCheck == kStaFrameCheckAll);
        const uint8_t *f = window.data() + (wmiGet(c, 3) - 0x10000000u);
        sent.emplace_back(f, f + wmiGet(c, 5));
        if (answerMs >= 0 && f[33] == kSaQueryRequest)
          air.push_back({now + uint64_t(answerMs), query(kSaQueryResponse, uint16_t(f[34] | f[35] << 8), ++apPn)});
      }
      staSent(s, now);
    }
  }
  uint32_t count(uint32_t what, uint32_t a) const
  {
    uint32_t n = 0;
    for (const auto &r : reports) n += r[0] == what && r[1] == a;
    return n;
  }
  bool stays() const { return s.step == kStaAssociated && !s.disconnect; }
};

static void testSaQuery()
{
  // the access point's request is answered, protected, with its identifier and a packet number of its own each time
  {
    SaQueryRig r;
    r.hear(r.query(kSaQueryRequest, 0xbeef, 20));
    r.run(10);
    r.hear(r.query(kSaQueryRequest, 0xbef0, 21));
    r.run(10);
    CHECK(r.sent.size() == 2 && r.stays());
    for (uint32_t i = 0; i < r.sent.size(); ++i) {
      const auto &f = r.sent[i];
      uint64_t pn = 0;
      CHECK(f.size() == kSaQueryBytes && f[0] == kDot11Action && f[1] == 0x40u && !std::memcmp(f.data() + 4, kAp, 6));
      CHECK(dot11CcmpReadPn(f.data() + 24, pn) && pn == i + 1);
      CHECK(f[32] == kSaQueryCategory && f[33] == kSaQueryResponse && f[34] == 0xef + i && f[35] == 0xbe);
    }
    // replayed, unprotected, to somebody else, from somebody else: no answer
    r.hear(r.query(kSaQueryRequest, 1, 21));
    auto f = r.query(kSaQueryRequest, 2, 30);
    f[1] = 0;
    r.hear(f);
    f = r.query(kSaQueryRequest, 3, 31);
    f[9] ^= 1;
    r.hear(f);
    f = r.query(kSaQueryRequest, 4, 32);
    f[15] ^= 1;
    r.hear(f);
    r.run(10);
    CHECK(r.sent.size() == 2 && r.stays());
  }
  // no answer before the pairwise key is there, and none on an association without protection
  {
    SaQueryRig r;
    r.s.pmf.txProtected = false;
    r.hear(r.query(kSaQueryRequest, 1, 20));
    SaQueryRig plain(kRsnAkmPsk);
    plain.hear(plain.query(kSaQueryRequest, 1, 20));
    r.run(10);
    plain.run(10);
    CHECK(r.sent.empty() && plain.sent.empty());
  }
  // an access point that forgot us: five requests 206 ms apart, then the end as if it had ended the association, and our
  // deauthentication in case it had not
  for (const uint8_t subtype : {uint8_t(kDot11Deauth), uint8_t(kDot11Disassoc)}) {
    SaQueryRig r;
    r.hear(r.openEnd(7, subtype));
    r.run(1000);
    CHECK(r.sent.size() == kSaQueryTries && r.stays());
    for (uint32_t i = 1; i < r.sent.size(); ++i) CHECK(r.sent[i][34] == uint8_t(r.sent[0][34] + i));
    r.run(60);
    CHECK(r.s.step == kStaTeardown && r.s.disconnect == kStaDiscSaQuery && r.s.disconnectReason == 7 && r.s.deauthSent);
    CHECK(r.count(kStaRepDisconnect, kStaDiscSaQuery) == 1 && r.count(kStaRepSaQuery, kStaSaQueryUnanswered) == 1);
  }
  // a forged one: the access point still knows us and answers, late as to a station that dozes or shares the radio with AWDL
  for (const int64_t late : {3, 300, 900}) {
    SaQueryRig r;
    r.answerMs = late;
    r.hear(r.openEnd(6));
    r.run(3000);
    CHECK(r.stays() && !r.s.saQuery.active && r.count(kStaRepSaQuery, kStaSaQueryAnswered) == 1);
    const size_t asked = r.sent.size();
    // repeated within 10 s it asks nothing; after that it may again
    r.hear(r.openEnd(6));
    r.run(6000);
    CHECK(r.sent.size() == asked && r.stays());
    r.run(2000);
    r.hear(r.openEnd(6));
    r.run(3000);
    CHECK(r.sent.size() > asked && r.stays() && r.count(kStaRepPmfRefused, kStaRefusedNotKnown) == 1);
  }
  // other reasons and other refused frames ask nothing, and each kind is logged once
  {
    SaQueryRig r;
    for (int i = 0; i < 3; ++i) {
      r.hear(r.openEnd(uint16_t(1 + i)));
      r.hear(buildProtectedDeauth(0, 7));
      auto all = r.openEnd(7);
      std::memcpy(all.data() + 4, kBcast, 6);
      r.hear(all);
    }
    r.run(2000);
    CHECK(r.stays() && r.sent.empty() && r.s.pmfDropped == 9);
    for (const uint32_t why : {kStaRefusedOpen, kStaRefusedReplay, kStaRefusedGroup}) CHECK(r.count(kStaRepPmfRefused, why) == 1);
    // one that did not decrypt is logged too: a receive status with the decryption error
    auto ev = buildWmiMgmtRxEvent(buildProtectedDeauth(50, 7).data(), kDot11HeaderBytes + 18);
    ev[4 + 4 * 5] = uint8_t(kWmiRxStatusErrDecrypt);
    CHECK(!staOnEvent(r.s, kWmiEvtMgmtRx, ev.data(), uint32_t(ev.size()), r.now));
    CHECK(r.stays() && r.count(kStaRepPmfRefused, kStaRefusedUnread) == 1);
  }
  // without protection the same frame ends the association at once, as before
  {
    SaQueryRig r(kRsnAkmPsk);
    r.hear(r.openEnd(7));
    CHECK(r.s.disconnect == kStaDiscDeauth && r.s.step == kStaTeardown);
  }
  // answers that do not count: an old packet number, an identifier we did not send, an unprotected one
  for (int bad = 0; bad < 3; ++bad) {
    SaQueryRig r;
    r.hear(r.query(kSaQueryRequest, 9, 50));
    r.run(10);
    r.hear(r.openEnd(7));
    r.run(10);
    CHECK(r.sent.size() == 2);
    const uint16_t id = uint16_t(r.sent[1][34] | r.sent[1][35] << 8);
    auto f = r.query(kSaQueryResponse, uint16_t(id + (bad == 1 ? kSaQueryTries : 0)), bad == 0 ? 50 : 60);
    if (bad == 2) f[1] = 0;
    r.hear(f);
    r.run(1100);
    CHECK(r.s.disconnect == kStaDiscSaQuery);
  }
  // an answer to the last query's request does not answer the next one
  {
    SaQueryRig r;
    r.answerMs = 3;
    r.hear(r.openEnd(7));
    r.run(kSaQueryQuietMs + 10);
    const uint16_t old = uint16_t(r.sent[0][34] | r.sent[0][35] << 8);
    r.answerMs = -1;
    r.hear(r.openEnd(7));
    r.run(10);
    r.hear(r.query(kSaQueryResponse, old, 1000));
    r.run(1100);
    CHECK(r.s.disconnect == kStaDiscSaQuery);
  }
  // a scan stops the clock: nothing is asked and nothing runs out until the radio is back
  {
    SaQueryRig r;
    r.hear(r.openEnd(7));
    r.run(10);
    r.s.scanning = true;
    r.run(5000);
    CHECK(r.stays() && r.sent.size() == 1);
    r.s.scanning = false;
    r.answerMs = 3;
    r.run(300);
    CHECK(r.stays() && !r.s.saQuery.active && r.sent.size() == 2);
  }
  // a transport without credits, long after the step's own deadline, delays the frames and ends nothing
  {
    SaQueryRig r;
    r.answerMs = 150;
    r.busyTurns = 2000;
    r.hear(r.openEnd(7));
    r.run(5000);
    CHECK(r.stays() && !r.s.saQuery.active && r.sent.size() == 1);
  }
}

// `count` group frames of the access point's that do not decrypt, one every `everyMs`.
static void missGroup(SaQueryRig &r, uint32_t count, uint32_t everyMs)
{
  for (uint32_t i = 0; i < count && r.stays(); ++i) {
    r.run(everyMs);
    staGroupFrames(r.s, 0, 1, 2, r.now);
  }
}

static void testStaleGroupKey()
{
  // the group key changed without us: the end after 5 s and 16 frames, not before either, with or without frame protection
  for (const uint8_t akm : {uint8_t(kRsnAkmSae), uint8_t(kRsnAkmPsk)}) {
    SaQueryRig r(akm);
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 3, 0, 0, r.now);
    missGroup(r, 50, 100);
    CHECK(r.stays());
    missGroup(r, 1, 100);
    CHECK(r.s.disconnect == kStaDiscGroupKey && r.s.disconnectReason == kDot11ReasonGroupKeyTimeout);
    r.run(10);
    CHECK(r.s.deauthSent && r.count(kStaRepGroupMissed, 2) == 1 && r.count(kStaRepGroupLost, 51) == 1);
    SaQueryRig few(akm);
    staKeyInstalled(few.s, true);
    staGroupFrames(few.s, 3, 0, 0, few.now);
    missGroup(few, 15, 1000);
    CHECK(few.stays());
    few.run(60000);   // no frame at all, as while dozing, scanning or on AWDL's channel, says nothing
    CHECK(few.stays());
    missGroup(few, 1, 10);
    CHECK(!few.stays());
  }
  // the frames before the group key is installed, and under a key that has read nothing yet
  {
    SaQueryRig r;
    missGroup(r, 200, 100);
    CHECK(r.stays() && !r.count(kStaRepGroupMissed, 2));
    staKeyInstalled(r.s, true);
    missGroup(r, 200, 100);
    CHECK(r.stays() && !r.count(kStaRepGroupMissed, 2));
    // the first frame decrypted under the new key may arrive with old-key frames in the same turn; none of those pre-read
    // frames may poison g.others and turn off recovery for later missed rekeys
    staGroupFrames(r.s, 1, 16, 2, r.now);
    missGroup(r, 51, 100);
    CHECK(r.s.disconnect == kStaDiscGroupKey && r.count(kStaRepGroupMissed, 2) == 1);
  }
  // a key change that reaches us late: the frames missed until the new key is in do not count, and the new key is watched
  {
    SaQueryRig r;
    for (int hour = 0; hour < 24; ++hour) {
      staKeyInstalled(r.s, true);
      staGroupFrames(r.s, 1, 0, 0, r.now);
      missGroup(r, 45, 100);
      CHECK(r.stays());
    }
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 60, 100);
    CHECK(r.s.disconnect == kStaDiscGroupKey);
  }
  // forged frames beside the real ones, or another VLAN's: one read between them, in the same turn too, starts the count again
  {
    SaQueryRig r;
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 15, 1000);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 15, 1000);
    staGroupFrames(r.s, 1, 1, 2, r.now);
    CHECK(r.stays());
    // by now it is plain that this access point sends frames we never could read: they end nothing any more, nor after a
    // change of the key
    missGroup(r, 500, 100);
    CHECK(r.stays());
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 500, 100);
    CHECK(r.stays());
  }
  // one end holds the next one off for ten minutes, over the rejoin
  {
    SaQueryRig r;
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 60, 100);
    CHECK(!r.stays());
    const StaEnv env = r.s.env;
    staBegin(r.s, r.s.options, env, r.now);
    r.s.rsn = r.s.vdevUp = r.s.authorized = true;
    r.s.step = kStaAssociated;
    staKeyInstalled(r.s, true);
    staGroupFrames(r.s, 1, 0, 0, r.now);
    missGroup(r, 590, 1000);
    CHECK(r.stays());
    missGroup(r, 20, 1000);
    CHECK(r.s.disconnect == kStaDiscGroupKey);
  }
}

int main()
{
  testRfc4493Cmac();
  testBipAndMmie();
  testRsnMgmtCipherParse();
  testProtectedDeauthAndPmfGate();
  testSecurityFitsPmf();
  testHostSwIgtkKeys();
  testStaProtectedTeardown();
  testSaeProfile();
  testRsnxeParseAndMerge();
  testSaeWireAndRelay();
  testStaSaeJoinAndEdgeCases();
  testSaQuery();
  testStaleGroupKey();
  if (failures) {
    std::printf("pmf_sae_host: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("pmf_sae_host: all checks passed\n");
  return 0;
}
