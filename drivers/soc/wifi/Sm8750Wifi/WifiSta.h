// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Wifi level 7, the join: after level 6's scan, on the virtual device level 6 created, the network of the join profile is
// chosen and joined in the order this chip's own host uses (docs/drivers/wifi.md §13.3) — a portable step machine the owner
// steps with a clock, exactly as WifiLink.h's (host tests: tests/sta_host.cpp, against a firmware model). New code for this
// repository; the messages are WifiAssoc.h's, the frames WifiDot11.h's.
//
// The steps, each with its own deadline:
//   701 the join profile          <- machdep.sm8750_wifi_join (the owner hands it in: staSetProfile)
//   702 the network               -- the profile's network out of the scan list: the strongest of its access points, a 5 GHz
//                                    one first (the profile's access point when it names one)
//   703 a scan of our own         -> only when the list does not have it (at most sm8750-wifi-l7scans of them)
//   704 the station's parameters  -> 802.3 out and in, the stream count, the power-save parameters, power save off
//   705 the peer                  -> WMI_PEER_CREATE for the access point
//   706 its peer map              <- the data interface names the peer (HTT peer map)
//   707 its data set-up           -> the default routing, then one reorder queue per traffic identifier (0-16)
//   708 the device started        -> WMI_VDEV_START on the network's channel, its start response
//   709 authentication            -> Open System through WMI_MGMT_TX; its answer comes back as WMI_MGMT_RX
//   710 the association           -> the association request; its answer carries the status and the association identifier
//   711 the peer's association    -> WMI_PEER_ASSOC with its rates and (WPA2) the four-way-handshake flag; its confirmation
//   712 the station up            -> WMI_VDEV_UP with the network's address and the association identifier
//   713 authorised                -> an open network's peer is authorised at once; a WPA2 network's waits for the keys
//   714 associated                -- watched: a deauthentication, a disassociation, a kickout or a beacon miss ends it
//   715 the teardown              -> (a deauthentication of ours), the station down, the peer deleted, the device stopped
// Every command is written into the outbox (`out`), and the owner sends it and calls staSent: one command outstanding at a
// time, as on level 6. The log gets step names, status codes, counts and lengths: never the network's name, an address or a key.
// Nothing here allocates, maps or sleeps.
#pragma once
#include <stdint.h>
#include "WifiAssoc.h"
#include "WifiBip.h"
#include "WifiDot11.h"
#include "WifiHtt.h"
#include "WifiSae.h"
#include "WifiWmi.h"

namespace sm8750wifi {

enum StaStep : int {
  kStaIdle = 700, kStaProfileWait = 701, kStaChoose = 702, kStaRescan = 703, kStaParams = 704, kStaPeerCreate = 705,
  kStaPeerMap = 706, kStaPeerData = 707, kStaVdevStart = 708, kStaAuth = 709, kStaAssoc = 710, kStaPeerAssoc = 711,
  kStaVdevUp = 712, kStaAuthorize = 713, kStaAssociated = 714, kStaTeardown = 715, kStaDone = 716, kStaStopped = 717,
};

enum StaError : int {
  kStaErrNone = 0, kStaErrNoProfile = -1, kStaErrNotFound = -2, kStaErrSecurity = -3, kStaErrTimeout = -4,
  kStaErrStartRefused = -5, kStaErrAuthRefused = -6, kStaErrAssocRefused = -7, kStaErrNoAnswer = -8, kStaErrBuild = -9,
  kStaErrDisconnected = -10, kStaErrStopped = -11, kStaErrMemory = -12,
};

// sm8750-wifi-l7 (a bitmask; a decimal value is always safe to write)
constexpr uint32_t kStaFlagParams = 1u << 0;      // the station's parameters after the virtual device (704)
constexpr uint32_t kStaFlagPeerData = 1u << 1;    // the peer's default routing and reorder queues (707)
constexpr uint32_t kStaFlagPeerMap = 1u << 2;     // wait for the data interface's peer map (706)
constexpr uint32_t kStaFlagPrefer5 = 1u << 3;     // a 5 GHz access point before a 2.4 GHz one
constexpr uint32_t kStaFlagRadarOk = 1u << 4;     // a radar channel may be chosen (joined passively: the device listens first)
constexpr uint32_t kStaFlagDeauth = 1u << 5;      // the teardown says goodbye with a deauthentication of ours
constexpr uint32_t kStaFlagNativeWifi = 1u << 6;  // native Wi-Fi frames out and in instead of 802.3 (the A/B of 704's format)
constexpr uint32_t kStaFlagNoJoin = 1u << 7;      // choose and log the network, then stop: nothing is created (a dry run)
// Boot 10a (2026-11-13): these three came with its lessons.
constexpr uint32_t kStaFlagTxPower = 1u << 8;     // the radio's transmit power limits (both bands) with the parameters of 704
constexpr uint32_t kStaFlagDirected = 1u << 9;    // level 7's own scans begin with directed probes (a network that hides its name)
constexpr uint32_t kStaFlagNextAp = 1u << 10;     // an access point that does not answer or refuses: the next candidate is tried
constexpr uint32_t kStaFlagsDefault = kStaFlagParams | kStaFlagPeerData | kStaFlagPeerMap | kStaFlagPrefer5 |
                                      kStaFlagRadarOk | kStaFlagDeauth | kStaFlagTxPower | kStaFlagDirected | kStaFlagNextAp;

// Keep radar distinct for diagnostics and passive operation. A permitted radar channel competes
// on signal with other 5 GHz channels. Below minRssi5 both yield to 2.4 GHz.
enum StaClass : uint32_t { kStaClass5 = 0, kStaClassRadar = 1, kStaClass24 = 2, kStaClassWeak5 = 3 };
constexpr unsigned kStaCandidatesMax = 6;

inline const char *staClassName(uint32_t c)
{
  switch (c) {
  case kStaClass5: return "5 GHz, not radar";
  case kStaClassRadar: return "5 GHz, radar (passive)";
  case kStaClass24: return "2.4 GHz";
  default: return "5 GHz, weak";
  }
}

// The self-check of every management frame before it goes out (WifiSta.h postFrame): what the frame and its command carry,
// against what they must, as one bit each; all set is kStaFrameCheckAll. Only these booleans are logged, never an address.
enum StaFrameCheck : uint32_t {
  kStaChkAddr1 = 1u << 0,    // the receiver is the access point
  kStaChkAddr2 = 1u << 1,    // the transmitter is the virtual device's own address
  kStaChkAddr3 = 1u << 2,    // the network is the access point
  kStaChkType = 1u << 3,     // a management frame of the subtype meant
  kStaChkFlags = 1u << 4,    // no frame-control flags (not to or from DS, not protected, no retry)
  kStaChkSeq = 1u << 5,      // the sequence control carries our sequence number, fragment 0
  kStaChkVdev = 1u << 6,     // the command names our device
  kStaChkFreq = 1u << 7,     // the command's frequency is 0: the device's own (started) channel
  kStaChkTxParams = 1u << 8, // no transmit parameters
  kStaChkInline = 1u << 9,   // the inline copy is the frame's first bytes, at most 64
  kStaChkBus = 1u << 10,     // the frame's bus address is in the 32-bit window, its length the frame's
  kStaChkOwnUsable = 1u << 11,   // our address is a usable individual one
};
constexpr uint32_t kStaFrameCheckAll = 0xfffu;

// What the owner reports as it happens (the kext prints a line for each; the tests count them).
enum StaReport : uint32_t {
  kStaRepChosen = 1,       // a: the list index, b: how many access points carry the name
  kStaRepPeerMap,          // a: the peer identifier, b: the hardware peer
  kStaRepStartResp,        // a: the status, b: milliseconds after the command
  kStaRepAuthAnswer,       // a: the status, b: milliseconds after the frame
  kStaRepAssocAnswer,      // a: the status, b: the association identifier
  kStaRepTxStatus,         // a: the descriptor, b: the status
  kStaRepPeerAssocConf,    // a: 1 when confirmed, b: milliseconds
  kStaRepDisconnect,       // a: the kind (StaDisconnect), b: the reason
  kStaRepTry,              // a: the step, b: the try (1, 2, ...)
  kStaRepScanDone,         // a: the rescan's number, b: how many entries the list has now
  kStaRepTeardown,         // a: the piece (StaTeardownPiece), b: 1 answered / 0 not
  kStaRepCandidate,        // a: the candidate's number (1, 2, ...), b: its class (StaClass)
  kStaRepCandidateEnd,     // a: the candidate's number, b: what ended it (the StaError, as a positive number)
  kStaRepFrameCheck,       // a: the frame's descriptor, b: the check's bits (StaFrameCheck)
  kStaRepScanPlan,         // a: the scan's number, b: its kind (1 directed 5 GHz, 2 directed 2.4 GHz, 3 passive) | channels << 8
  kStaRepKickoutKept,      // a: the firmware's reason, b: how many in this association (options.kickoutEnds off)
  kStaRepSaeArmed,         // a: 1 if SAE H2E, 0 if H&P; b: 0
  kStaRepSaeFrame,         // a: SAE transaction (1 commit, 2 confirm), b: payload bytes
  kStaRepPmfRefused,       // a: why (StaPmfRefusal), b: the reason the frame gives, or its receive status
  kStaRepGroupMissed,      // a: the key index a group frame names that does not decrypt (the first one under this key)
  kStaRepGroupLost,        // a: the frames that did not decrypt, b: over how many milliseconds
  kStaRepSaQuery,          // a: the event (StaSaQueryEvent), b: the reason, the request's number, or sent | acknowledged << 8
};

enum StaDisconnect : uint32_t {
  kStaDiscNone = 0, kStaDiscDeauth, kStaDiscDisassoc, kStaDiscKickout, kStaDiscBeaconMiss, kStaDiscSaQuery,
  kStaDiscGroupKey
};
// A deauthentication or disassociation that management frame protection does not let end the association.
enum StaPmfRefusal : uint32_t { kStaRefusedNotKnown = 0, kStaRefusedOpen, kStaRefusedReplay, kStaRefusedGroup, kStaRefusedUnread };
enum StaSaQueryEvent : uint32_t { kStaSaQueryAsked = 0, kStaSaQueryAnswered, kStaSaQueryUnanswered, kStaSaQueryOurAnswer };
enum StaTeardownPiece : uint32_t { kStaTdDeauth = 1, kStaTdDown, kStaTdPeerDelete, kStaTdStop };

inline const char *staStepName(int step)
{
  switch (step) {
  case kStaIdle: return "idle";
  case kStaProfileWait: return "waiting for the join profile";
  case kStaChoose: return "the network";
  case kStaRescan: return "a scan of our own";
  case kStaParams: return "the station's parameters";
  case kStaPeerCreate: return "the peer";
  case kStaPeerMap: return "the peer's map";
  case kStaPeerData: return "the peer's data set-up";
  case kStaVdevStart: return "the device started";
  case kStaAuth: return "authentication";
  case kStaAssoc: return "the association";
  case kStaPeerAssoc: return "the peer's association";
  case kStaVdevUp: return "the station up";
  case kStaAuthorize: return "authorised";
  case kStaAssociated: return "associated";
  case kStaTeardown: return "the teardown";
  case kStaDone: return "done";
  default: return "stopped";
  }
}

inline const char *staErrorName(int error)
{
  switch (error) {
  case kStaErrNone: return "none";
  case kStaErrNoProfile: return "no join profile was set";
  case kStaErrNotFound: return "the profile's network is not in the scan list";
  case kStaErrSecurity: return "the network's security is not the profile's or not supported";
  case kStaErrTimeout: return "a step timed out";
  case kStaErrStartRefused: return "the firmware refused to start the device";
  case kStaErrAuthRefused: return "the access point refused the authentication";
  case kStaErrAssocRefused: return "the access point refused the association";
  case kStaErrNoAnswer: return "the access point did not answer";
  case kStaErrBuild: return "a message could not be built";
  case kStaErrDisconnected: return "the access point ended the association";
  case kStaErrStopped: return "the owner stopped the join";
  default: return "no memory for the frames or the queues";
  }
}

inline const char *staDisconnectName(uint32_t kind)
{
  switch (kind) {
  case kStaDiscDeauth: return "a deauthentication";
  case kStaDiscDisassoc: return "a disassociation";
  case kStaDiscKickout: return "the firmware's kickout";
  case kStaDiscBeaconMiss: return "a beacon miss";
  case kStaDiscSaQuery: return "no answer to our SA Query";
  case kStaDiscGroupKey: return "a group key we were not given";
  default: return "nothing";
  }
}

inline const char *staPmfRefusalName(uint32_t why)
{
  switch (why) {
  case kStaRefusedNotKnown: return "unprotected, it says the access point does not know us: the SA Query asks";
  case kStaRefusedOpen: return "unprotected";
  case kStaRefusedReplay: return "protected with an old packet number";
  case kStaRefusedGroup: return "group addressed without a valid integrity code";
  default: return "it did not decrypt";
  }
}

struct StaOptions {
  uint32_t flags = kStaFlagsDefault;
  uint32_t vdevId = 0;
  uint32_t chains = 2;                 // the radio's chains: the device's stream count (704)
  uint32_t profileWaitMs = kAssocProfileWaitMs;
  uint32_t stepMs = 3000;              // a command's answer (the start response, the peer map, the confirmation)
  uint32_t frameWaitMs = kAssocFrameWaitMs, frameTries = kAssocFrameTries;
  uint32_t holdMs = kAssocHoldMs;      // associated: how long the watch runs; 0: until the owner stops it
  uint32_t rescans = 3, scanWaitMs = kScanWaitMsDefault;
  uint32_t maxCandidates = 4;          // how many access points of the name are tried, one after another (bit 10)
  uint32_t paceMs = 20;                // between the many small commands of 704 and 707
  int32_t minRssi5 = -82;              // a 5 GHz access point weaker than this loses to a stronger 2.4 GHz one
  uint32_t phy = 0;                    // boot 10r: the most wanted (WifiHtVht.h kPhyLegacy, kPhyHt, kPhyVht)
  // 2026-11-20 (WIFI-DEAF-REJOIN.md): scanFirst: one scan of our own before the choice (a rejoin after an end that was not
  // ours: a supplicant scans after such a disconnect); kickoutEnds: the firmware's kickout ends the association (the old
  // behaviour; by default it is reported and the association kept, as ath12k's low-ack report is)
  bool scanFirst = false, kickoutEnds = false;
};

struct StaDma {
  uint8_t *va = nullptr;
  uint64_t bus = 0;
  uint32_t bytes = 0;
};

// What the owner gives the machine: the device's own address, level 6's results, the data interface's state, and window memory
// for the frames (the firmware reads a frame by DMA until its completion) and the 17 reorder queues.
struct StaEnv {
  const uint8_t *ownMac = nullptr;
  const ScanList *scan = nullptr;
  const RegDomain *reg = nullptr;
  const HeRadio *heRadio = nullptr;
  bool svc11ax = false;
  uint32_t fwVhtCaps = 0;
  const ChanList *chanList = nullptr;
  const HttRx *htt = nullptr;           // null: the data interface is not connected (no peer map to wait for)
  StaDma frame[kAssocFrameBuffers];
  StaDma reoq;                          // at least 16 x 512 + 128 bytes, 512-byte aligned
};

struct StaChoice {
  bool found = false;
  uint32_t index = 0, candidates = 0, excludedRadar = 0, excludedDomain = 0;
  uint32_t freq = 0, channel = 0;
  int32_t rssi = 0;
  bool band5 = false, passive = false, radar = false;
  int32_t powerDbm = 20;
  uint32_t cls = kStaClass5;            // StaClass
  ScanEntry net;                        // a copy: a rescan may change the list
};

constexpr uint32_t kStaOutBytes = 768;
constexpr unsigned kStaFrameAuth = 0, kStaFrameAssoc = 1, kStaFrameDeauth = 2;

struct StaPmf {
  bool have = false;
  bool rxMgmtPnSet = false;
  bool txProtected = false;
  uint8_t keyId = 0;
  uint8_t key[16] = {};
  uint8_t lastIpn[kBipIpnBytes] = {};
  uint64_t rxMgmtPn = 0;
  uint64_t txMgmtPn = 0;
};

// wpa_supplicant's sme.c: a request every 201 TU until 1000 TU have passed, and no other query within 10 s.
constexpr uint32_t kSaQueryRetryMs = 206, kSaQueryTries = 5, kSaQueryQuietMs = 10000;
constexpr uint32_t kSaQueryLogged = 4;                                          // queries logged in one association
constexpr uint32_t kSaQueryDescBase = 0x5a000000, kSaQueryDescAnswer = 1u << 16;   // completion ids: the identifier in 15:0

struct StaSaQuery {
  bool active = false, answer = false;   // ours is under way; the access point's request waits for our answer
  uint16_t answerId = 0, firstId = 0;    // our requests carry firstId, firstId + 1, ...
  uint16_t reason = 0;
  uint32_t sent = 0, acked = 0, begun = 0, answers = 0;
  uint64_t begunAt = 0, nextAt = 0;
};

// The access point's group frames under the group key installed. When it changes the key and we miss the handshake, none
// decrypts any more: the association ends after kGroupMissedFrames over kGroupMissedMs with not one read between them. An
// access point that keeps a group key for each VLAN sends us frames we never could read, between ones we do: `others` counts
// those, and as many of them mean that missed frames say nothing here. As that takes time to see, one end by this rule holds
// the next one off for kGroupHoldOffMs, so that such a network is not left again and again. The three numbers are ours, not
// measured ones.
constexpr uint32_t kGroupMissedFrames = 16, kGroupMissedMs = 5000, kGroupHoldOffMs = 600000;

struct StaGroupWatch {
  bool keyed = false, read = false, said = false;   // a key is installed; it has read a frame
  uint32_t missed = 0, others = 0;                  // since the last one read; followed by one read
  uint64_t since = 0;
};

struct Sta {
  StaOptions options;
  PhyChoice phy;                       // boot 10r: this candidate's HT/VHT (postVdevStart)
  StaEnv env;
  int step = kStaIdle, error = kStaErrNone, failedStep = 0;
  uint64_t began = 0, deadline = 0, pace = 0, sentAt = 0, stepAt = 0;
  // the profile (the name's bytes are kept only to compare them with the scan list's)
  bool profileSet = false, bssidGiven = false;
  uint8_t ssid[kSsidMax] = {}, ssidLength = 0, security = 0, bssidPref[6] = {};
  StaChoice choice;
  StaChoice cand[kStaCandidatesMax];    // every access point of the name, in the order they are tried
  uint32_t candCount = 0, candAt = 0, hiddenSeen = 0;
  int candResult[kStaCandidatesMax] = {};
  bool nextCandidate = false;           // the teardown running is between two candidates: the next one follows it
  uint8_t bssid[6] = {};
  bool rsn = false;
  bool saeActive = false, saeH2e = false;
  uint8_t groupCipher = 0, pairwise = 0, akm = 0;
  SaeRelay sae;
  // the outbox: one command waiting to be sent, and what it is
  uint8_t out[kStaOutBytes] = {};
  uint32_t outLength = 0;
  int outStep = 0;
  uint32_t commands = 0, lastCommandStep = 0;
  // the steps' progress
  uint32_t paramsSent = 0, tidsSent = 0, rescansDone = 0, scanId = 0;
  bool scanFirstDone = false;           // options.scanFirst's scan asked
  uint32_t kickouts = 0, lastKickoutReason = 0;   // kickouts kept in this association
  bool routingSent = false, scanAsked = false, scanDone = false;
  bool peerCreated = false, peerMapped = false, vdevStartSent = false, vdevStarted = false, vdevUp = false, authorized = false;
  uint32_t peerId = 0, hwPeerId = 0;
  VdevStartResp startResp;
  uint32_t tries = 0, descId = 0, lastFrameCheck = 0;
  uint16_t seq = 0;
  bool frameOut = false;                // the current frame went out (its answer is waited for)
  bool authAnswered = false, assocAnswered = false, heMuSent = false, peerAssocSent = false, peerAssocConf = false;
  uint16_t authStatus = 0, assocStatus = 0, aid = 0, assocCapability = 0;
  Dot11Answer assocAnswer;
  uint32_t authMs = 0, assocMs = 0;
  uint32_t txCompletions = 0, txAcked = 0, txLastStatus = 0;
  // the watch
  uint64_t associatedAt = 0;
  uint32_t disconnect = kStaDiscNone, disconnectReason = 0, disconnectMs = 0;
  // the teardown
  bool stopAsked = false, deauthSent = false, downSent = false, peerDeleteSent = false, peerDeleted = false, stopSent = false,
       vdevStopped = false;
  uint32_t tdPhase = 0;
  uint64_t teardownWait = 0;
  // PMF (802.11w) per-association state
  StaPmf pmf;
  uint32_t pmfDropped = 0, pmfRefusalsSaid = 0;
  StaSaQuery saQuery;
  StaGroupWatch group;
  uint64_t groupLostAt = 0;             // the last end by a stale group key; kept from join to join
  bool scanning = false;                // the owner's: a scan holds the radio off the channel
  // counters
  uint32_t events = 0, mgmtSeen = 0, mgmtOurs = 0, mgmtOthers = 0;
  void (*note)(void *ctx, int step, const char *what) = nullptr;
  void (*report)(void *ctx, uint32_t what, uint32_t a, uint32_t b) = nullptr;
  void *ctx = nullptr;
};

inline uint32_t staAssociationGeneration(uint32_t armedGeneration, uint32_t currentGeneration)
{
  return armedGeneration ? armedGeneration : currentGeneration + 1u;
}

inline void staPmfReset(Sta &s)
{
  for (volatile uint8_t *at = reinterpret_cast<volatile uint8_t *>(s.pmf.key);
       at < reinterpret_cast<volatile uint8_t *>(s.pmf.key) + sizeof s.pmf.key; ++at)
    *at = 0;
  s.pmf = StaPmf{};
}

inline bool staPmfActive(const Sta &s)
{
  return s.rsn && (s.akm == kRsnAkm8021xSha256 || s.akm == kRsnAkmPskSha256 || s.akm == kRsnAkmSae);
}

inline bool staEnterpriseActive(const Sta &s)
{
  return s.rsn && (s.akm == kRsnAkm8021x || s.akm == kRsnAkm8021xSha256);
}

inline uint16_t staOwnRsnCaps(const Sta &s)
{
  if (!staPmfActive(s)) return 0;
  uint16_t caps = kRsnCapMfpCapable;
  if (s.akm == kRsnAkmSae || (s.choice.net.security.rsnCaps & kRsnCapMfpRequired)) caps |= kRsnCapMfpRequired;
  return caps;
}

// The firmware installed a key of this association.
inline void staKeyInstalled(Sta &s, bool group)
{
  if (!group) {
    if (staPmfActive(s)) s.pmf.txProtected = true;
    return;
  }
  const uint32_t others = s.group.others;
  s.group = StaGroupWatch{};
  s.group.keyed = true;
  if (others >= kGroupMissedFrames) s.group.others = others;
}

inline bool staPmfArm(Sta &s, uint8_t keyId, const uint8_t key[16], uint64_t rsc)
{
  if (!staPmfActive(s) || !key || (keyId != 4 && keyId != 5)) return false;
  s.pmf.have = true;
  s.pmf.keyId = keyId;
  for (unsigned i = 0; i < 16; ++i) s.pmf.key[i] = key[i];
  for (unsigned i = 0; i < kBipIpnBytes; ++i) s.pmf.lastIpn[i] = uint8_t(rsc >> (8 * i));
  return true;
}

// The replay rule of the protected management frames: the packet number is newer than every accepted one.
inline bool staMgmtPnTake(StaPmf &p, uint64_t pn)
{
  if (pn == 0 || (p.rxMgmtPnSet && pn <= p.rxMgmtPn)) return false;
  p.rxMgmtPn = pn;
  p.rxMgmtPnSet = true;
  return true;
}

inline bool staPmfEndAllowed(Sta &s, const uint8_t *f, uint32_t length, const Dot11Answer &a)
{
  if (!staPmfActive(s)) return !a.protectedFrame;
  if (a.toUs) {
    if (!s.pmf.txProtected) return !a.protectedFrame;
    return a.protectedFrame && staMgmtPnTake(s.pmf, a.pn);
  }
  if (a.broadcast) {
    if (!s.assocAnswered || s.assocStatus != kDot11StatusSuccess) return !a.protectedFrame;
    if (a.protectedFrame || !s.pmf.have) return false;
    uint8_t keyId = 0;
    const uint8_t *mic = nullptr, *ipn = nullptr;
    if (!bipParseMmie(f, length, keyId, mic, ipn)) return false;
    if (keyId != s.pmf.keyId || !bipIpnNewer(ipn, s.pmf.lastIpn)) return false;
    if (!bipMicOk(s.pmf.key, f, length, mic)) return false;
    for (unsigned i = 0; i < kBipIpnBytes; ++i) s.pmf.lastIpn[i] = ipn[i];
    return true;
  }
  return false;
}

namespace stadetail {

inline bool sameMac(const uint8_t *a, const uint8_t *b)
{
  for (unsigned i = 0; i < 6; ++i)
    if (a[i] != b[i]) return false;
  return true;
}

inline void enter(Sta &s, int step, uint64_t nowMs, uint32_t waitMs)
{
  s.step = step;
  s.stepAt = nowMs;
  s.deadline = nowMs + waitMs;
  if (s.note) s.note(s.ctx, step, staStepName(step));
}

inline void say(Sta &s, uint32_t what, uint32_t a, uint32_t b)
{
  if (s.report) s.report(s.ctx, what, a, b);
}

// The teardown follows any failure after something was created; a failure before that only stops the machine.
inline void beginTeardown(Sta &s, uint64_t nowMs)
{
  s.outLength = 0;
  s.saQuery.active = s.saQuery.answer = false;
  enter(s, kStaTeardown, nowMs, s.options.stepMs * 4);
  s.teardownWait = 0;
  s.tdPhase = 0;
}

// An established association that is over, by something else than our own wish.
inline void loseAssociation(Sta &s, uint32_t kind, uint32_t reason, uint64_t nowMs)
{
  s.disconnect = kind;
  s.disconnectReason = reason;
  s.disconnectMs = s.associatedAt ? uint32_t(nowMs - s.associatedAt) : 0;
  say(s, kStaRepDisconnect, kind, reason);
  beginTeardown(s, nowMs);
}

inline int fail(Sta &s, int error, uint64_t nowMs)
{
  s.failedStep = s.step;
  s.error = error;
  if (s.peerCreated || s.vdevStartSent) {
    beginTeardown(s, nowMs);
  } else {
    staPmfReset(s);
    saeRelayReset(s.sae);
    s.outLength = 0;
    s.step = kStaStopped;
    if (s.note) s.note(s.ctx, kStaStopped, staStepName(kStaStopped));
  }
  return error;
}

// The outbox: a WMI message built in place.
template <class Build>
inline bool post(Sta &s, Build build)
{
  WmiWriter w;
  const uint32_t length = build(w, s.out, kStaOutBytes);
  if (!length) return false;
  s.outLength = length;
  s.outStep = s.step;
  return true;
}

// The band, the channel and its regulatory facts of a frequency.
// Returns false for a channel the firmware's domain does not allow (a country's law, never transmitted on).
inline bool channelFacts(const Sta &s, StaChoice &c)
{
  c.band5 = c.freq >= 4900;
  c.channel = c.band5 ? (c.freq - 5000) / 5 : (c.freq == 2484 ? 14u : (c.freq - 2407) / 5);
  c.passive = false;
  c.radar = false;
  c.powerDbm = 20;
  if (s.env.reg && s.env.reg->seen) {
    RegChannel rc;
    if (!regChannel(*s.env.reg, c.freq, rc) || !rc.allowed) return false;
    c.passive = rc.passive;
    c.radar = rc.radar;
    c.powerDbm = rc.powerDbm > 0 ? rc.powerDbm : 20;
    return true;
  }
  // no regulatory word on it: the 5 GHz radar range is treated as a radar channel, as the fallback channel list does
  c.radar = c.band5 && c.freq >= 5260 && c.freq <= 5700;
  c.passive = c.radar;
  return true;
}

// The class a candidate is tried in (StaClass): a 5 GHz one weaker than minRssi5 goes after the 2.4 GHz ones.
inline uint32_t classOf(const Sta &s, const StaChoice &c)
{
  if (!c.band5) return kStaClass24;
  if (c.rssi < s.options.minRssi5) return kStaClassWeak5;
  return c.radar ? kStaClassRadar : kStaClass5;
}

struct SecurityChoice {
  bool rsn = false, saeActive = false, saeH2e = false;
  uint8_t groupCipher = 0, pairwise = 0, akm = 0;
};
inline bool selectSecurity(uint8_t security, const ScanEntry &n, SecurityChoice &s);

struct CandidateRank {
  bool compatible, preferred;
  uint32_t band;
  int32_t rssi;
  bool radar;

  bool before(const CandidateRank &other) const
  {
    if (compatible != other.compatible) return compatible;
    if (preferred != other.preferred) return preferred;
    if (band != other.band) return band < other.band;
    if (rssi != other.rssi) return rssi > other.rssi;
    return !radar && other.radar;
  }
};

// Rank before limiting the list. Incompatible entries cannot crowd out a usable BSS, but remain
// available to report a security error when no candidate matches the profile.
inline uint32_t chooseAll(const Sta &s, StaChoice *out, uint32_t capacity, uint32_t &total, uint32_t &radar, uint32_t &hidden)
{
  total = radar = hidden = 0;
  uint32_t outside = 0;
  if (!s.env.scan || !out || !capacity) return 0;
  const ScanList &list = *s.env.scan;
  uint32_t kept = 0;
  CandidateRank keys[kStaCandidatesMax] = {};
  if (capacity > kStaCandidatesMax) capacity = kStaCandidatesMax;
  for (uint32_t i = 0; i < list.count; ++i) {
    const ScanEntry &e = list.entries[i];
    if (e.hidden) {
      ++hidden;
      continue;
    }
    if (e.ssidLength != s.ssidLength) continue;
    bool same = true;
    for (uint32_t k = 0; k < s.ssidLength && same; ++k) same = e.ssidRaw[k] == s.ssid[k];
    if (!same || !e.freq) continue;
    ++total;
    StaChoice c;
    c.found = true;
    c.index = i;
    c.freq = e.freq;
    c.rssi = e.rssi;
    c.net = e;
    if (!channelFacts(s, c)) {
      ++outside;
      continue;
    }
    if (c.radar && !(s.options.flags & kStaFlagRadarOk)) {
      ++radar;
      continue;
    }
    c.cls = classOf(s, c);
    SecurityChoice selection;
    const bool prefer5 = s.options.flags & kStaFlagPrefer5;
    const uint32_t band = !prefer5 || c.cls == kStaClassRadar ? kStaClass5 : c.cls;
    const CandidateRank key{selectSecurity(s.security, e, selection), s.bssidGiven && sameMac(e.bssid, s.bssidPref),
                            band, c.rssi, prefer5 && c.radar};
    uint32_t at = kept;
    while (at > 0 && key.before(keys[at - 1])) --at;
    if (at >= capacity) continue;
    const uint32_t last = kept < capacity ? kept : capacity - 1;
    for (uint32_t k = last; k > at; --k) {
      out[k] = out[k - 1];
      keys[k] = keys[k - 1];
    }
    out[at] = c;
    keys[at] = key;
    if (kept < capacity) ++kept;
  }
  for (uint32_t i = 0; i < kept; ++i) {
    out[i].candidates = total;
    out[i].excludedRadar = radar;
    out[i].excludedDomain = outside;
  }
  return kept;
}

// The first candidate (the tests' and the dry run's view).
inline StaChoice choose(const Sta &s)
{
  StaChoice list[kStaCandidatesMax];
  uint32_t total = 0, radar = 0, hidden = 0;
  const uint32_t n = chooseAll(s, list, kStaCandidatesMax, total, radar, hidden);
  StaChoice none;
  none.candidates = total;
  none.excludedRadar = radar;
  return n ? list[0] : none;
}

// The security the profile wants against the network's: open needs an open network; WPA2-PSK prefers
// PSK-SHA256 (AKM 6) + PMF when offered with BIP-CMAC-128 and CCMP group and otherwise falls back to
// PSK (AKM 2) when PMF is not required; WPA2-Enterprise mirrors this with 802.1X-SHA256 (AKM 5) + PMF
// and 802.1X (AKM 1), while WPA2-Enterprise-SHA256 requires AKM 5 + PMF without downgrade; WPA3-SAE
// requires AKM 8, CCMP pairwise & group, MFPC, BIP-CMAC-128, a valid RSNXE (if present), and an AP
// RSN[+RSNXE] that fits the 802.1X LINK buffer.
inline bool selectSecurity(uint8_t security, const ScanEntry &n, SecurityChoice &s)
{
  const ScanSecurity &sec = n.security;
  s.saeActive = false;
  s.saeH2e = false;
  if (security == Sm8750WifiSecOpen) {   // open
    s.rsn = false;
    s.groupCipher = s.pairwise = s.akm = 0;
    return !(n.capability & kDot11CapPrivacy) && !sec.rsn && !sec.wpa1;
  }
  if (!sec.rsn || sec.truncated) return false;
  if (!(sec.pairwise & (1u << kRsnCipherCcmp))) return false;
  if (security == Sm8750WifiSecSae) {   // WPA3-SAE
    if (!(sec.akm & (1u << kRsnAkmSae))) return false;
    if (sec.groupCipher != kRsnCipherCcmp) return false;
    if (!(sec.rsnCaps & kRsnCapMfpCapable) || sec.mgmtCipher != kRsnMgmtCipherBipCmac128) return false;
    if (n.rsnxeMalformed) return false;
    const bool h2e = n.rsnxeLength >= 3 && n.rsnxe[0] == kDot11ElementRsnxe &&
                     uint32_t(n.rsnxe[1]) + 2u == n.rsnxeLength && (n.rsnxe[2] & kRsnxeSaeH2e) != 0;
    const uint32_t apRsnTotal = uint32_t(n.rsnElementLength) + (h2e ? uint32_t(n.rsnxeLength) : 0u);
    if (!n.rsnElementLength || apRsnTotal > sizeof(sm8750_wifi_8021x_link::ap_rsn)) return false;
    s.rsn = true;
    s.saeActive = true;
    s.saeH2e = h2e;
    s.groupCipher = kRsnCipherCcmp;
    s.pairwise = kRsnCipherCcmp;
    s.akm = kRsnAkmSae;
    return true;
  }
  if (sm8750_wifi_security_is_enterprise(security)) {
    if (!n.rsnElementLength || n.rsnElementLength > sizeof(sm8750_wifi_8021x_link::ap_rsn)) return false;
    if (sec.groupCipher != kRsnCipherCcmp && sec.groupCipher != kRsnCipherTkip) return false;
    const bool canEntPmf = (sec.akm & (1u << kRsnAkm8021xSha256)) != 0 && (sec.rsnCaps & kRsnCapMfpCapable) != 0 &&
                           sec.mgmtCipher == kRsnMgmtCipherBipCmac128 && sec.groupCipher == kRsnCipherCcmp;
    if (canEntPmf) {
      s.rsn = true;
      s.groupCipher = kRsnCipherCcmp;
      s.pairwise = kRsnCipherCcmp;
      s.akm = kRsnAkm8021xSha256;
      return true;
    }
    if (security == Sm8750WifiSecWpa2EnterpriseSha256) return false;
    if (sec.rsnCaps & kRsnCapMfpRequired) return false;
    if (!(sec.akm & (1u << kRsnAkm8021x))) return false;
    s.rsn = true;
    s.groupCipher = sec.groupCipher;
    s.pairwise = kRsnCipherCcmp;
    s.akm = kRsnAkm8021x;
    return true;
  }
  if (security != Sm8750WifiSecWpa2Psk) return false;
  if (sec.groupCipher != kRsnCipherCcmp && sec.groupCipher != kRsnCipherTkip) return false;
  const bool canPmf = (sec.akm & (1u << kRsnAkmPskSha256)) != 0 && (sec.rsnCaps & kRsnCapMfpCapable) != 0 &&
                      sec.mgmtCipher == kRsnMgmtCipherBipCmac128 && sec.groupCipher == kRsnCipherCcmp;
  if (canPmf) {
    s.rsn = true;
    s.groupCipher = kRsnCipherCcmp;
    s.pairwise = kRsnCipherCcmp;
    s.akm = kRsnAkmPskSha256;
    return true;
  }
  if (sec.rsnCaps & kRsnCapMfpRequired) return false;
  if (!(sec.akm & (1u << kRsnAkmPsk))) return false;
  s.rsn = true;
  s.groupCipher = sec.groupCipher;
  s.pairwise = kRsnCipherCcmp;
  s.akm = kRsnAkmPsk;
  return true;
}

inline bool securityFits(Sta &s)
{
  SecurityChoice selected;
  const bool fits = selectSecurity(s.security, s.choice.net, selected);
  s.saeActive = selected.saeActive;
  s.saeH2e = selected.saeH2e;
  s.rsn = selected.rsn;
  s.groupCipher = selected.groupCipher;
  s.pairwise = selected.pairwise;
  s.akm = selected.akm;
  return fits;
}

// The station's parameters, in the order this chip's own host sends them after a virtual device: the transmit
// encapsulation, the receive decapsulation, the stream count, the three power-save parameters, power save off — and (bit 8)
// the radio's transmit power limits for both bands, which that host sends right after them (its value for this chip: 30
// half-dB with the SAR reason). Level 6 sent none of them before boot 10a.
inline uint32_t paramCount(const Sta &s) { return (s.options.flags & kStaFlagTxPower) ? 9u : 7u; }

inline bool postParam(Sta &s, uint32_t index)
{
  const uint32_t vdev = s.options.vdevId;
  const uint32_t format = (s.options.flags & kStaFlagNativeWifi) ? kWmiTxRxNativeWifi : kWmiTxRxEthernet;
  const uint32_t nss = s.options.chains ? s.options.chains : 1;
  return post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) -> uint32_t {
    switch (index) {
    case 0: return assocBuildVdevSetParam(w, b, c, vdev, kWmiVdevParamTxEncapType, format);
    case 1: return assocBuildVdevSetParam(w, b, c, vdev, kWmiVdevParamRxDecapType, format);
    case 2: return assocBuildVdevSetParam(w, b, c, vdev, kWmiVdevParamNss, nss);
    case 3: return assocBuildStaPsParam(w, b, c, vdev, kWmiStaPsParamRxWakePolicy, kWmiStaPsRxWakePolicyWake);
    case 4: return assocBuildStaPsParam(w, b, c, vdev, kWmiStaPsParamTxWakeThreshold, kWmiStaPsTxWakeThresholdAlways);
    case 5: return assocBuildStaPsParam(w, b, c, vdev, kWmiStaPsParamPspollCount, kWmiStaPsPspollCountNoMax);
    case 6: return assocBuildPowersaveOff(w, b, c, vdev);
    case 7: return assocBuildPdevSetParam(w, b, c, kWmiPdevParamTxPowerLimit2g, kWmiTxPowerLimitValue);
    default: return assocBuildPdevSetParam(w, b, c, kWmiPdevParamTxPowerLimit5g, kWmiTxPowerLimitValue);
    }
  });
}

// A queue descriptor's place in the owner's memory: the 16 QoS ones of 512 bytes, then the non-QoS one.
inline uint32_t reoqOffset(uint32_t tid) { return tid == kStaNonQosTid ? 16 * kReoQueueQosBytes : tid * kReoQueueQosBytes; }
constexpr uint32_t kStaReoqBytes = 16 * kReoQueueQosBytes + kReoQueueNonQosBytes;

// The frame and its command, checked against what they must carry (StaFrameCheck), from the bytes that go out: the frame in
// the window and the command in the outbox, read back as the firmware and the access point read them.
inline uint32_t frameCheck(const Sta &s, const StaDma &d, uint32_t length, uint8_t subtype, bool protectedFrame = false)
{
  uint32_t bits = 0;
  const uint8_t *f = d.va;
  if (f && length >= kDot11HeaderBytes) {
    if (sameMac(f + 4, s.bssid)) bits |= kStaChkAddr1;
    if (s.env.ownMac && sameMac(f + 10, s.env.ownMac)) bits |= kStaChkAddr2;
    if (sameMac(f + 16, s.bssid)) bits |= kStaChkAddr3;
    if ((f[0] & kDot11FcTypeMask) == kDot11FcTypeManagement && (f[0] & kDot11FcSubtypeMask) == subtype &&
        (f[0] & 0x03) == 0)
      bits |= kStaChkType;
    if (f[1] == (protectedFrame ? 0x40u : 0u)) bits |= kStaChkFlags;
    if (uint32_t(f[22] | f[23] << 8) == uint32_t(s.seq) << kStaFrameSeqShift) bits |= kStaChkSeq;
  }
  if (s.env.ownMac && wmiMacUsable(s.env.ownMac)) bits |= kStaChkOwnUsable;
  if (s.outLength > kWmiCmdHeaderBytes) {
    uint32_t size = 0;
    const uint8_t *cmd = wmiFind(s.out + kWmiCmdHeaderBytes, s.outLength - kWmiCmdHeaderBytes, kWmiTagMgmtTxSendCmd, &size);
    if (cmd && size >= kWmiMgmtTxWords * 4) {
      if (wmiGet(cmd, 0) == s.options.vdevId) bits |= kStaChkVdev;
      if (wmiGet(cmd, 2) == 0) bits |= kStaChkFreq;
      if (wmiGet(cmd, 7) == 0) bits |= kStaChkTxParams;
      const uint64_t bus = uint64_t(wmiGet(cmd, 3)) | uint64_t(wmiGet(cmd, 4)) << 32;
      if (bus == d.bus && bus && bus + length <= (1ull << 32) && wmiGet(cmd, 5) == length && length <= d.bytes)
        bits |= kStaChkBus;
      const uint32_t want = length < kWmiMgmtTxInlineMax ? length : kWmiMgmtTxInlineMax;
      uint32_t inlineSize = 0;
      const uint8_t *inl = wmiFind(s.out + kWmiCmdHeaderBytes, s.outLength - kWmiCmdHeaderBytes, kWmiTagArrayByte, &inlineSize);
      bool same = inl && wmiGet(cmd, 6) == want && inlineSize >= want && f;
      for (uint32_t i = 0; same && i < want; ++i) same = inl[i] == f[i];
      if (same) bits |= kStaChkInline;
    }
  }
  return bits;
}

inline bool postFrame(Sta &s, unsigned which, uint32_t length, uint8_t subtype, bool protectedFrame = false)
{
  const StaDma &d = s.env.frame[which];
  MgmtTx tx;
  tx.vdevId = s.options.vdevId;
  tx.descId = ++s.descId;
  tx.freq = 0;   // the device's own channel
  tx.bus = d.bus;
  tx.frame = d.va;
  tx.bytes = length;
  if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildMgmtTx(w, b, c, tx); })) return false;
  s.lastFrameCheck = frameCheck(s, d, length, subtype, protectedFrame);
  say(s, kStaRepFrameCheck, tx.descId, s.lastFrameCheck);
  return true;
}

// The association request's buffer, unused once associated, holds eight of these: the firmware may still read the last one.
inline bool postSaQuery(Sta &s, uint8_t action, uint16_t id)
{
  constexpr uint32_t slot = kAssocFrameBytes / 8;
  static_assert(slot >= kSaQueryBytes);
  const StaDma &all = s.env.frame[kStaFrameAssoc];
  const uint32_t at = ((id & 3u) | (action == kSaQueryResponse ? 4u : 0u)) * slot;
  if (!all.va || all.bytes < at + slot) return false;
  const StaDma d{all.va + at, all.bus + at, slot};
  uint64_t pn = s.pmf.txMgmtPn;
  MgmtTx tx;
  tx.vdevId = s.options.vdevId;
  tx.descId = kSaQueryDescBase | (action == kSaQueryResponse ? kSaQueryDescAnswer : 0u) | id;
  tx.freq = 0;   // the device's own channel
  tx.bus = d.bus;
  tx.frame = d.va;
  tx.bytes = dot11BuildSaQuery(d.va, d.bytes, s.env.ownMac, s.bssid, ++s.seq, action, id, pn);
  if (!tx.bytes || !post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildMgmtTx(w, b, c, tx); })) return false;
  s.pmf.txMgmtPn = pn;
  s.lastFrameCheck = frameCheck(s, d, tx.bytes, kDot11Action, true);
  return true;
}

// Once for each kind in an association: anybody can send the unprotected ones as often as they like.
inline void sayRefused(Sta &s, uint32_t why, uint32_t detail)
{
  if (s.pmfRefusalsSaid & (1u << why)) return;
  s.pmfRefusalsSaid |= 1u << why;
  say(s, kStaRepPmfRefused, why, detail);
}

inline void sayQuery(Sta &s, uint32_t event, uint32_t detail)
{
  if (s.saQuery.begun <= kSaQueryLogged) say(s, kStaRepSaQuery, event, detail);
}

// A deauthentication or disassociation was refused. An unprotected one of reason 6 or 7 is what an access point that lost our
// association sends, and what anybody else can send: the access point is asked (802.11-2020 11.13).
inline void endRefused(Sta &s, const Dot11Answer &a, uint64_t nowMs)
{
  ++s.pmfDropped;
  const bool open = a.toUs && !a.protectedFrame;
  const bool notKnown = open && (a.reason == kDot11ReasonClass2 || a.reason == kDot11ReasonClass3);
  sayRefused(s, notKnown ? kStaRefusedNotKnown : open ? kStaRefusedOpen : a.broadcast ? kStaRefusedGroup : kStaRefusedReplay,
             a.reason);
  StaSaQuery &q = s.saQuery;
  if (!notKnown || s.step != kStaAssociated || q.active || (q.begun && nowMs - q.begunAt < kSaQueryQuietMs)) return;
  q.active = true;
  q.reason = a.reason;
  q.firstId = uint16_t(q.firstId + q.sent);
  q.sent = q.acked = 0;
  ++q.begun;
  q.begunAt = q.nextAt = nowMs;
  sayQuery(s, kStaSaQueryAsked, a.reason);
}

// A protected SA Query frame of the access point's: true, whether it counts or not.
inline bool saQueryHeard(Sta &s, const uint8_t *f, uint32_t length)
{
  uint8_t action = 0;
  uint16_t id = 0;
  uint64_t pn = 0;
  if (!staPmfActive(s) || !s.pmf.txProtected || !dot11ParseSaQuery(f, length, s.env.ownMac, s.bssid, action, id, pn)) return false;
  StaSaQuery &q = s.saQuery;
  if (!staMgmtPnTake(s.pmf, pn)) {
    ++s.pmfDropped;
    return true;
  }
  if (action == kSaQueryRequest) {
    q.answer = true;
    q.answerId = id;
  } else if (q.active && uint16_t(id - q.firstId) < q.sent) {
    q.active = false;
    sayQuery(s, kStaSaQueryAnswered, uint16_t(id - q.firstId) + 1u);
  }
  return true;
}

// While associated: our answer first, then our own request. A scan stops the clock, since the answers may pass while the radio
// is on another channel; and the end counts requests, not time, so that a turn that came late asks again instead.
inline void saQueryTurn(Sta &s, uint64_t nowMs)
{
  StaSaQuery &q = s.saQuery;
  if (q.answer) {
    q.answer = false;
    if (postSaQuery(s, kSaQueryResponse, q.answerId) && ++q.answers <= kSaQueryLogged)
      say(s, kStaRepSaQuery, kStaSaQueryOurAnswer, q.answers);
    return;
  }
  if (!q.active) return;
  if (s.scanning) {
    q.nextAt = nowMs + kSaQueryRetryMs;
    return;
  }
  if (nowMs < q.nextAt) return;
  if (q.sent == kSaQueryTries) {
    say(s, kStaRepSaQuery, kStaSaQueryUnanswered, q.sent | q.acked << 8);
    loseAssociation(s, kStaDiscSaQuery, q.reason, nowMs);
    return;
  }
  postSaQuery(s, kSaQueryRequest, uint16_t(q.firstId + q.sent));
  ++q.sent;
  q.nextAt = nowMs + kSaQueryRetryMs;
}

inline bool postAuth(Sta &s)
{
  const StaDma &d = s.env.frame[kStaFrameAuth];
  const uint32_t length = dot11BuildAuth(d.va, d.bytes, s.env.ownMac, s.bssid, ++s.seq);
  return length && postFrame(s, kStaFrameAuth, length, kDot11Auth);
}

inline bool postAuthSae(Sta &s, uint32_t transaction, const uint8_t *payload, uint32_t payloadBytes)
{
  const StaDma &d = s.env.frame[kStaFrameAuth];
  const uint16_t status = transaction == kDot11AuthTransactionCommit ? s.sae.commitStatus : 0u;
  const uint32_t length = dot11BuildAuthSae(d.va, d.bytes, s.env.ownMac, s.bssid, ++s.seq, transaction, status, payload,
                                            payloadBytes);
  if (!length || !postFrame(s, kStaFrameAuth, length, kDot11Auth)) return false;
  say(s, kStaRepSaeFrame, transaction, payloadBytes);
  return true;
}

inline bool postAssoc(Sta &s)
{
  const StaDma &d = s.env.frame[kStaFrameAssoc];
  AssocRequest r;
  r.own = s.env.ownMac;
  r.bssid = s.bssid;
  r.ssid = s.ssid;
  r.ssidLength = s.ssidLength;
  r.band5 = s.choice.band5;
  r.seq = ++s.seq;
  r.net = &s.choice.net;
  r.rsn = s.rsn;
  r.groupCipher = s.groupCipher;
  r.pairwise = s.pairwise;
  r.akm = s.akm;
  r.rsnCaps = staOwnRsnCaps(s);
  if (s.saeActive && s.sae.pmkidSet) {
    for (unsigned i = 0; i < kSaePmkidBytes; ++i) r.pmkid[i] = s.sae.pmkid[i];
    r.pmkidSet = true;
  }
  r.saeH2e = s.saeActive && s.saeH2e;
  r.maxPowerDbm = int8_t(s.choice.powerDbm);
  // the supported channels of the spectrum-management pair: the 5 GHz sub-band the network is in, four channels of 20 MHz
  r.firstChannel = uint8_t(s.choice.channel >= 149 ? 149 : s.choice.channel >= 100 ? 100 : s.choice.channel >= 52 ? 52 : 36);
  r.channelCount = uint8_t(s.choice.channel >= 149 ? 5 : s.choice.channel >= 100 ? 12 : 4);
  r.ht = s.phy.kind != kPhyLegacy;
  r.vht = (s.phy.peerFlags & kWmiPeerFlagVht) != 0;
  r.vhtCap = s.phy.ownVhtCap;
  r.he = s.phy.kind == kPhyHe ? &s.phy.ownHe : nullptr;
  r.wmm = s.phy.qos;
  const uint32_t length = dot11BuildAssocRequest(d.va, d.bytes, r);
  return length && postFrame(s, kStaFrameAssoc, length, kDot11AssocRequest);
}

inline uint32_t phyMode(const Sta &s)
{
  if (s.phy.kind != kPhyLegacy) return s.phy.phyMode;   // boot 10r: HT or VHT (WifiHtVht.h)
  if (s.choice.band5) return kWmiModeLegacy5;
  for (uint32_t i = 0; i < s.choice.net.rateCount; ++i)
    if (dot11RateIsOfdm(s.choice.net.rates[i])) return kWmiModeLegacy24;
  return kWmiModeLegacy24Cck;
}

inline bool postPeerAssoc(Sta &s)
{
  PeerAssoc a;
  a.vdevId = s.options.vdevId;
  a.aid = s.aid;
  for (unsigned i = 0; i < 6; ++i) a.peer[i] = s.bssid[i];
  a.capability = s.assocCapability;
  a.listenInterval = kStaListenInterval;
  // the rates the association answer confirms, else the ones we offered
  uint8_t offered[16] = {};
  uint32_t count = 0;
  if (s.assocAnswer.rateCount) {
    for (uint32_t i = 0; i < s.assocAnswer.rateCount && count < sizeof offered; ++i)
      if (dot11RateUsable(s.assocAnswer.rates[i], s.choice.band5)) offered[count++] = s.assocAnswer.rates[i];
  }
  if (!count) count = dot11OfferRates(s.choice.net, s.choice.band5, offered, sizeof offered);
  for (uint32_t i = 0; i < count && i < sizeof a.legacyRates; ++i) a.legacyRates[i] = dot11RateForFirmware(offered[i]);
  a.legacyRateCount = count;
  a.phyMode = phyMode(s);
  a.qos = s.phy.qos;
  if (s.phy.kind != kPhyLegacy) {
    a.htFlags = s.phy.peerFlags;
    a.htCaps = s.phy.htCaps;
    a.maxMpdu = s.phy.maxMpdu;
    a.mpduDensity = s.phy.mpduDensity;
    a.rateCaps = s.phy.rateCaps;
    a.nss = s.phy.nss;
    a.vhtCaps = s.phy.vhtCaps;
    for (uint32_t i = 0; i < s.phy.htRateCount && i < sizeof a.htRates; ++i) a.htRates[i] = s.phy.htRates[i];
    a.htRateCount = s.phy.htRateCount;
    a.vht = (s.phy.peerFlags & kWmiPeerFlagVht) != 0;
    a.vhtRxMaxRate = s.phy.vhtRxMaxRate;
    a.vhtRxMcs = s.phy.vhtRxMcs;
    a.vhtTxMaxRate = s.phy.vhtTxMaxRate;
    a.vhtTxMcs = s.phy.vhtTxMcs;
    if (s.phy.kind == kPhyHe) {
      HeCaps peer = s.phy.peerHe;
      if (s.assocAnswer.he.seen) {
        peer = s.assocAnswer.he;
        for (unsigned i = 0; i < 2; ++i) {
          peer.rx[i] = phydetail::vhtLimit(peer.rx[i], s.phy.ownHe.tx[i]);
          peer.tx[i] = phydetail::vhtLimit(peer.tx[i], s.phy.ownHe.rx[i]);
        }
        peer.phy[0] &= ~kHePhyCap0Bw80p80;
        if (!s.phy.bw160) peer.phy[0] &= ~kHePhyCap0Bw160;
      }
      a.he = true;
      a.bwRxNssOverride = s.phy.heBwRxNssOverride;
      hePpeToWmi(peer.ppe, peer.ppeBytes, a.ppetNssM1, a.ppetRuMask, a.ppet);
      a.heCapInfo = heGet32(peer.mac);
      a.heCapInfoExt = heGet16(peer.mac + 4);
      a.heOps = (s.assocAnswer.heOp.seen ? s.assocAnswer.heOp.params : s.phy.heOpParams) & 0x00ffffffu;
      a.heCapPhy[0] = heGet32(peer.phy);
      a.heCapPhy[1] = heGet32(peer.phy + 4);
      a.heCapPhy[2] = uint32_t(peer.phy[8]) | uint32_t(peer.phy[9]) << 8 | uint32_t(peer.phy[10]) << 16;
      a.heMcsCount = s.phy.peerHeMcsCount;
      for (unsigned i = 0; i < a.heMcsCount && i < 2; ++i) {
        a.heRxMcs[i] = peer.rx[i];
        a.heTxMcs[i] = peer.tx[i];
      }
    }
  }
  a.needPtk4Way = s.rsn;
  a.needGtk2Way = false;
  a.pmf = staPmfActive(s);
  a.newAssoc = true;
  return post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildPeerAssoc(w, b, c, a); });
}

inline bool postVdevStart(Sta &s)
{
  // boot 10r: the candidate's HT/VHT choice, made here (its first use) and kept for the association and the peer's
  s.phy = phyChoose(s.choice.net, s.options.phy, s.options.chains, s.choice.band5, s.choice.freq,
                    s.env.heRadio, s.env.svc11ax, s.env.reg, (s.options.flags & kStaFlagRadarOk) != 0,
                    s.env.fwVhtCaps);
  VdevStart v;
  v.vdevId = s.options.vdevId;
  v.freq = s.choice.freq;
  v.mode = phyMode(s);
  v.centerFreq = s.phy.centerFreq;
  v.centerFreq2 = s.phy.centerFreq2;
  v.heOps = s.phy.heOpParams;
  v.allowHt = s.phy.kind != kPhyLegacy;
  v.allowVht = (s.phy.peerFlags & kWmiPeerFlagVht) != 0;
  v.allowHe = s.phy.kind == kPhyHe;
  v.ht40Above = s.phy.ht40Above;
  v.beaconIntervalTu = s.choice.net.beaconInterval ? s.choice.net.beaconInterval : 100;
  v.dtimPeriod = s.choice.net.dtimPeriod ? s.choice.net.dtimPeriod : 1;
  v.txStreams = s.options.chains ? s.options.chains : 1;
  v.rxStreams = v.txStreams;
  v.maxPowerDbm = s.choice.powerDbm;
  v.passive = s.choice.passive;
  v.radar = false;   // the radar flag is an access point's business; a station's channel is only passive
  v.pmf = staPmfActive(s);
  return post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildVdevStart(w, b, c, v); });
}

// The candidate at candAt, or the next one whose security fits the profile: its choice, its address, its security. False when
// none is left.
inline bool takeCandidate(Sta &s)
{
  while (s.candAt < s.candCount) {
    s.choice = s.cand[s.candAt];
    for (unsigned i = 0; i < 6; ++i) s.bssid[i] = s.choice.net.bssid[i];
    if (securityFits(s)) return true;
    s.candResult[s.candAt] = kStaErrSecurity;
    say(s, kStaRepCandidateEnd, s.candAt + 1, uint32_t(-kStaErrSecurity));
    ++s.candAt;
  }
  return false;
}

// What one candidate's join left behind, cleared for the next one (the station's parameters stay: they are the device's).
inline void resetJoin(Sta &s)
{
  s.routingSent = false;
  s.tidsSent = 0;
  s.peerCreated = s.peerMapped = s.vdevStartSent = s.vdevStarted = s.vdevUp = s.authorized = false;
  s.peerId = s.hwPeerId = 0;
  renew(s.startResp);
  s.tries = 0;
  s.frameOut = false;
  s.authAnswered = s.assocAnswered = s.heMuSent = s.peerAssocSent = s.peerAssocConf = false;
  s.authStatus = s.assocStatus = s.aid = s.assocCapability = 0;
  renew(s.assocAnswer);
  s.authMs = s.assocMs = 0;
  s.associatedAt = 0;
  s.disconnect = kStaDiscNone;
  s.disconnectReason = s.disconnectMs = 0;
  s.deauthSent = s.downSent = s.peerDeleteSent = s.peerDeleted = s.stopSent = s.vdevStopped = false;
  s.tdPhase = 0;
  s.teardownWait = 0;
  staPmfReset(s);
  saeRelayReset(s.sae);
  s.pmfDropped = s.pmfRefusalsSaid = 0;
  s.saQuery = StaSaQuery{};
  s.group = StaGroupWatch{};
}

// The next candidate after one that failed (its teardown done): the join again from its peer.
inline void advanceCandidate(Sta &s, uint64_t nowMs)
{
  s.nextCandidate = false;
  resetJoin(s);
  ++s.candAt;
  if (!takeCandidate(s)) {
    s.step = kStaStopped;   // the last candidate's error stands
    if (s.note) s.note(s.ctx, kStaStopped, staStepName(kStaStopped));
    return;
  }
  s.error = kStaErrNone;
  s.failedStep = 0;
  say(s, kStaRepCandidate, s.candAt + 1, s.choice.cls);
  enter(s, kStaPeerCreate, nowMs, s.options.stepMs);
}

// A failure of this candidate (no answer, a refusal): with bit 10 and another candidate left, its pieces are taken down and the
// next one is tried; else the join fails as before.
inline int failCandidate(Sta &s, int error, uint64_t nowMs)
{
  if (s.candAt < kStaCandidatesMax) s.candResult[s.candAt] = error;
  say(s, kStaRepCandidateEnd, s.candAt + 1, uint32_t(-error));
  if ((s.options.flags & kStaFlagNextAp) && s.candAt + 1 < s.candCount) {
    s.failedStep = s.step;
    s.error = error;
    s.nextCandidate = true;
    if (s.peerCreated || s.vdevStartSent) beginTeardown(s, nowMs);
    else advanceCandidate(s, nowMs);
    return error;
  }
  return fail(s, error, nowMs);
}

inline uint32_t staSaePortAuth(Sta &s, uint32_t transaction, uint16_t status, const uint8_t *payload,
                               uint32_t payloadBytes, const uint8_t *pmkid, uint64_t nowMs)
{
  if (!s.saeActive || s.step != kStaAuth || s.outLength) return uint32_t(kSaePortIdle);
  const SaePortDecision d = saeRelayPortAuth(s.sae, transaction, status, payload, payloadBytes, pmkid, nowMs,
                                             s.options.frameWaitMs * 2);
  if (d == kSaePortSend) {
    if (!postAuthSae(s, transaction, payload, payloadBytes)) fail(s, kStaErrBuild, nowMs);
  } else if (d == kSaePortVerdict) {
    s.authAnswered = true;
    s.authMs = uint32_t(nowMs - s.stepAt);
    if (saeRelayDone(s.sae)) {
      s.authStatus = kDot11StatusSuccess;
      say(s, kStaRepAuthAnswer, 0, s.authMs);
      s.tries = 0;
      s.frameOut = false;
      enter(s, kStaAssoc, nowMs, s.options.frameWaitMs * 2);
    } else {
      s.authStatus = 15;   // authentication challenge/confirm failure
      say(s, kStaRepAuthAnswer, s.authStatus, s.authMs);
      failCandidate(s, kStaErrAuthRefused, nowMs);
    }
  }
  return uint32_t(d);
}

// The probe requests' rates (a probe request must carry them): the 5 GHz band's eight OFDM rates; the 2.4 GHz band's four
// CCK rates and four OFDM ones, and the other four OFDM rates as extended rates (500 kb/s units, bit 7 basic).
inline constexpr uint8_t kProbeIes5[] = {kDot11ElementRates, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c};
inline constexpr uint8_t kProbeIes24[] = {kDot11ElementRates, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
                                          kDot11ElementExtRates, 4, 0x30, 0x48, 0x60, 0x6c};

// A scan's channels and probes by kind: 1, an active scan whose probes name each of `names` (`count` of them, the caller's:
// the request points at them) on the 5 GHz channels the station may transmit on; 2, the same on 2.4 GHz (a network that hides
// its name answers only a probe that names it); 3, passive over every channel. A kind with no channel of its own becomes 3.
// Returns the kind planned; the identifiers are the caller's. Level 7's own scans and the menu's scans for names
// (WifiNameScan.h) plan with it.
inline uint32_t planDirected(WmiScanRequest &req, const ChanList *chanList, uint32_t kind, const WmiScanName *names,
                             uint32_t count)
{
  for (int pass = 0; pass < 2; ++pass) {
    req.channelCount = 0;
    if (chanList && chanList->count) {
      for (uint32_t i = 0; i < chanList->count && req.channelCount < sizeof req.channels / sizeof req.channels[0]; ++i) {
        const ChanListEntry &e = chanList->entry[i];
        const bool five = e.freq >= 4900, passive = (e.info & kWmiChanInfoPassive) != 0;
        if (kind == 1 && (!five || passive)) continue;
        if (kind == 2 && (five || passive)) continue;
        req.channels[req.channelCount++] = e.freq;
      }
    } else {
      wmiScanChannels(req, true);
      if (kind != 3) {
        uint32_t keep = 0;
        for (uint32_t i = 0; i < req.channelCount; ++i) {
          const bool five = req.channels[i] >= 4900;
          if ((kind == 1) == five) req.channels[keep++] = req.channels[i];
        }
        req.channelCount = keep;
      }
    }
    if (req.channelCount || kind == 3) break;
    kind = 3;   // no channel of that kind: a passive scan instead
  }
  req.passive = kind == 3;
  if (kind != 3) {
    req.ssids = names;
    req.ssidCount = count;
    req.extraIe = kind == 1 ? kProbeIes5 : kProbeIes24;
    req.extraIeLength = kind == 1 ? uint32_t(sizeof kProbeIes5) : uint32_t(sizeof kProbeIes24);
  }
  return kind;
}

// Level 7's own scan number `n` (0, 1, ...): with bit 9 the first is kind 1 (directed, 5 GHz), the second kind 2 (directed,
// 2.4 GHz), the rest kind 3 (passive); without bit 9 all are passive. `probe` holds the profile's name for the request while
// its command is built. Returns the kind (1, 2, 3).
inline uint32_t planScan(const Sta &s, uint32_t n, WmiScanRequest &req, WmiScanName &probe)
{
  renew(req);
  req.scanId = kAssocScanId + n;
  req.requestorId = kWmiScanRequestorId;
  req.vdevId = s.options.vdevId;
  probe = WmiScanName();
  probe.length = s.ssidLength <= kSsidMax ? s.ssidLength : kSsidMax;
  for (uint32_t i = 0; i < probe.length; ++i) probe.bytes[i] = s.ssid[i];
  const uint32_t kind = (s.options.flags & kStaFlagDirected) ? (n == 0 ? 1u : n == 1 ? 2u : 3u) : 3u;
  return planDirected(req, s.env.chanList, kind, &probe, 1);
}

}  // namespace stadetail

// The machine begins: the owner's environment and options, and a deadline for the profile.
inline void staBegin(Sta &s, const StaOptions &options, const StaEnv &env, uint64_t nowMs)
{
  const auto note = s.note;
  const auto report = s.report;
  void *const ctx = s.ctx;
  // A profile handed in before the machine began (the kext hands it whenever it is set) is kept.
  const bool hadProfile = s.profileSet;
  uint8_t ssid[kSsidMax] = {}, bssid[6] = {};
  const uint8_t ssidLength = s.ssidLength, security = s.security;
  const uint64_t groupLostAt = s.groupLostAt;
  const bool bssidGiven = s.bssidGiven;
  for (unsigned i = 0; i < kSsidMax; ++i) ssid[i] = s.ssid[i];
  for (unsigned i = 0; i < 6; ++i) bssid[i] = s.bssidPref[i];
  staPmfReset(s);
  saeRelayReset(s.sae);
  renew(s);
  s.note = note;
  s.report = report;
  s.ctx = ctx;
  s.groupLostAt = groupLostAt;
  if (hadProfile) {
    s.profileSet = true;
    s.ssidLength = ssidLength;
    s.security = security;
    s.bssidGiven = bssidGiven;
    for (unsigned i = 0; i < kSsidMax; ++i) s.ssid[i] = ssid[i];
    for (unsigned i = 0; i < 6; ++i) s.bssidPref[i] = bssid[i];
  }
  for (unsigned i = 0; i < kSsidMax; ++i) ssid[i] = 0;
  s.options = options;
  s.env = env;
  s.began = nowMs;
  stadetail::enter(s, kStaProfileWait, nowMs, options.profileWaitMs);
}

// The profile: the network's name (1-32 bytes), its security (Sm8750WifiSec*) and, when given, the
// access point to prefer. The passphrase is not the kernel's business at this level (user space runs SAE and 4-way).
inline bool staSetProfile(Sta &s, const uint8_t *ssid, uint32_t ssidLength, uint8_t security, const uint8_t *bssid)
{
  if (!ssid || !ssidLength || ssidLength > kSsidMax || security > Sm8750WifiSecWpa2EnterpriseSha256) return false;
  s.ssidLength = uint8_t(ssidLength);
  for (uint32_t i = 0; i < kSsidMax; ++i) s.ssid[i] = i < ssidLength ? ssid[i] : 0;
  s.security = security;
  s.bssidGiven = bssid != nullptr;
  for (unsigned i = 0; i < 6; ++i) s.bssidPref[i] = bssid ? bssid[i] : 0;
  s.profileSet = true;
  return true;
}

// The owner sent the outbox's command.
inline void staSent(Sta &s, uint64_t nowMs)
{
  s.outLength = 0;
  s.sentAt = nowMs;
  s.pace = nowMs + s.options.paceMs;
  s.lastCommandStep = uint32_t(s.outStep);
  ++s.commands;
}

// The owner wants the join to end (a suspend, the level's deadline): the teardown runs from wherever the machine is. A
// suspend has little time: `answerWaitMs` then bounds each answer the teardown waits for.
inline void staStop(Sta &s, uint64_t nowMs, uint32_t answerWaitMs = 0)
{
  if (answerWaitMs) s.options.stepMs = answerWaitMs;
  if (s.step == kStaDone || s.step == kStaStopped) return;
  s.stopAsked = true;
  // A failed candidate may already be draining. Keep its phase, but forbid
  // advanceCandidate from starting another authentication after a user stop.
  if (s.step == kStaTeardown) return;
  if (!s.error) s.error = kStaErrStopped;
  s.failedStep = s.step;
  stadetail::fail(s, s.error, nowMs);
}

inline bool staFinished(const Sta &s) { return s.step == kStaDone || s.step == kStaStopped; }

// Apple80211 GET21: an explicit stop must not expose the previous join's
// retained success flags. Cancellation is terminal2; a new accepted profile
// generation overrides the old stop with pending0 before staBegin consumes it.
inline uint32_t staAppleAssociateResult(const Sta &s, bool newRequest = false)
{
  if (newRequest) return 0;
  if (s.stopAsked) return 2;
  if (s.nextCandidate) return 0;
  if (s.error && (s.step == kStaTeardown || staFinished(s)))
    return s.error == kStaErrTimeout || s.error == kStaErrNoAnswer ? 9u : 2u;
  if (!s.assocAnswered) return 0;
  if (s.assocStatus != kDot11StatusSuccess || s.disconnect) return 2u;
  return s.vdevUp && s.authorized ? 1u : 0u;
}

// An event of the firmware's message interface: true when it was the join's (the owner then gives it to nobody else).
// Management frames that are not the join's (beacons, other networks' frames) are left to the owner's scan list.
inline bool staOnEvent(Sta &s, uint32_t id, const uint8_t *payload, uint32_t length, uint64_t nowMs)
{
  using namespace stadetail;
  if (s.step == kStaIdle || s.step == kStaDone || s.step == kStaStopped) return false;
  ++s.events;
  switch (id) {
  case kWmiEvtVdevStartResp: {
    VdevStartResp r;
    if (!assocParseVdevStartResp(r, payload, length) || r.vdevId != s.options.vdevId) return false;
    s.startResp = r;
    if (s.step == kStaVdevStart) {
      say(s, kStaRepStartResp, r.status, uint32_t(nowMs - s.sentAt));
      if (r.status != kWmiVdevStartOk) {
        failCandidate(s, kStaErrStartRefused, nowMs);
        return true;
      }
      s.vdevStarted = true;
      s.tries = 0;
      s.frameOut = false;
      enter(s, kStaAuth, nowMs, s.options.frameWaitMs);
      if (s.saeActive) {
        saeRelayBegin(s.sae, nowMs, s.options.frameWaitMs * 8, s.saeH2e);
        say(s, kStaRepSaeArmed, s.saeH2e ? 1u : 0u, 0);
      }
    }
    return true;
  }
  case kWmiEvtMgmtTxCompletion: {
    MgmtTxComplete c;
    if (!assocParseMgmtTxComplete(c, payload, length)) return false;
    if ((c.descId & 0xfff00000u) == kSaQueryDescBase) {
      if (!(c.descId & kSaQueryDescAnswer) && c.status == kWmiMgmtTxStatusOk) ++s.saQuery.acked;
      return true;
    }
    if (!c.descId || c.descId > s.descId) return false;   // not one of ours
    ++s.txCompletions;
    if (c.status == kWmiMgmtTxStatusOk) ++s.txAcked;
    s.txLastStatus = c.status;
    say(s, kStaRepTxStatus, c.descId, c.status);
    return true;
  }
  case kWmiEvtMgmtRx: {
    WmiMgmtRx rx;
    if (!wmiParseMgmtRx(rx, payload, length)) return false;
    const Dot11Answer a = s.choice.found ? dot11Classify(rx.frame, rx.bytes, s.env.ownMac, s.bssid) : Dot11Answer{};
    if (rx.status & kWmiRxStatusBad) {
      if (!(rx.status & kWmiRxStatusErrCrc) && s.step == kStaAssociated && a.fromBssid && a.toUs &&
          (a.kind == kDot11AnsDeauth || a.kind == kDot11AnsDisassoc))
        sayRefused(s, kStaRefusedUnread, rx.status);
      return false;
    }
    ++s.mgmtSeen;
    if (!s.choice.found) return false;
    if (saQueryHeard(s, rx.frame, rx.bytes)) {
      ++s.mgmtOurs;
      return true;
    }
    if (!a.fromBssid || a.kind == kDot11AnsNone || a.kind == kDot11AnsOther) {
      ++s.mgmtOthers;
      return false;   // a beacon or someone else's: the scan list's
    }
    if (a.kind == kDot11AnsAuth && a.toUs && s.saeActive) {
      if (a.authAlg != kDot11AuthSae) {
        ++s.mgmtOthers;
        return false;
      }
      ++s.mgmtOurs;
      if (s.step != kStaAuth || s.authAnswered) return true;
      uint32_t tx = 0, payBytes = 0;
      uint16_t st = 0;
      const uint8_t *pay = nullptr;
      if (dot11ParseAuthSae(rx.frame, rx.bytes, tx, st, pay, payBytes)) {
        if (saeRelayAirAuth(s.sae, tx, st, pay, payBytes, nowMs, s.options.frameWaitMs * 8)) {
          say(s, kStaRepSaeFrame, tx, payBytes);
          if (!saeRelayStatusMatches(s.sae, tx, st)) {
            s.authAnswered = true;
            s.authStatus = st;
            s.authMs = uint32_t(nowMs - s.stepAt);
            say(s, kStaRepAuthAnswer, st, s.authMs);
            failCandidate(s, kStaErrAuthRefused, nowMs);
          }
        }
      } else if ((a.authSeq == kDot11AuthTransactionCommit || a.authSeq == kDot11AuthTransactionConfirm) &&
                 a.status != kDot11StatusSuccess && a.status != SM8750_WIFI_SAE_H2E_STATUS) {
        // Peer SAE refusal without a Group-19 Commit/Confirm payload (e.g. status 1/13/77): fail directly without 0-byte AUTH_RX.
        ++s.sae.refused;
        s.authAnswered = true;
        s.authStatus = a.status;
        s.authMs = uint32_t(nowMs - s.stepAt);
        say(s, kStaRepAuthAnswer, a.status, s.authMs);
        failCandidate(s, kStaErrAuthRefused, nowMs);
      } else {
        ++s.sae.dropped;
      }
      return true;
    }
    if (a.kind == kDot11AnsAuth && a.toUs && !s.saeActive && a.authSeq == kDot11AuthRespSeq) {
      ++s.mgmtOurs;
      if (s.step != kStaAuth || s.authAnswered) return true;
      s.authAnswered = true;
      s.authStatus = a.status;
      s.authMs = uint32_t(nowMs - s.sentAt);
      say(s, kStaRepAuthAnswer, a.status, s.authMs);
      if (a.status != kDot11StatusSuccess) {
        failCandidate(s, kStaErrAuthRefused, nowMs);
        return true;
      }
      s.tries = 0;
      s.frameOut = false;
      enter(s, kStaAssoc, nowMs, s.options.frameWaitMs * 2);
      return true;
    }
    if (a.kind == kDot11AnsAssoc && a.toUs) {
      ++s.mgmtOurs;
      if (s.step != kStaAssoc || s.assocAnswered) return true;
      s.assocAnswered = true;
      s.assocStatus = a.status;
      s.assocMs = uint32_t(nowMs - s.sentAt);
      s.assocAnswer = a;
      say(s, kStaRepAssocAnswer, a.status, a.aid);
      if (a.status != kDot11StatusSuccess) {
        failCandidate(s, kStaErrAssocRefused, nowMs);
        return true;
      }
      s.aid = a.aid;
      s.assocCapability = a.capability;
      enter(s, kStaPeerAssoc, nowMs, s.options.stepMs);
      if (s.phy.kind == kPhyHe) {
        // Set HE MU mode before WMI_PEER_ASSOC (ath12k_bss_assoc, mac.c:3728-3787, 3988-3995).
        s.heMuSent = true;
        s.peerAssocSent = false;
        const uint32_t vdev = s.options.vdevId, mu = s.phy.heMuMode;
        if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) {
              return assocBuildVdevSetParam(w, b, c, vdev, kWmiVdevParamSetHeMuMode, mu);
            }))
          fail(s, kStaErrBuild, nowMs);
      } else {
        s.peerAssocSent = true;
        if (!postPeerAssoc(s)) fail(s, kStaErrBuild, nowMs);
      }
      return true;
    }
    if ((a.kind == kDot11AnsDeauth || a.kind == kDot11AnsDisassoc) && (a.toUs || a.broadcast)) {
      if (!staPmfEndAllowed(s, rx.frame, rx.bytes, a)) {
        endRefused(s, a, nowMs);
        return true;
      }
      ++s.mgmtOurs;
      if (!s.saeActive && (s.step == kStaAuth || s.step == kStaAssoc) && s.tries < s.options.frameTries) {
        s.frameOut = false;
        s.authAnswered = false;
        s.pace = nowMs + 120;
        if (s.step == kStaAssoc) enter(s, kStaAuth, nowMs, s.options.frameWaitMs);
        return true;
      }
      if (s.disconnect) return true;
      s.disconnect = a.kind == kDot11AnsDeauth ? kStaDiscDeauth : kStaDiscDisassoc;
      s.disconnectReason = a.reason;
      s.disconnectMs = s.associatedAt ? uint32_t(nowMs - s.associatedAt) : 0;
      say(s, kStaRepDisconnect, s.disconnect, a.reason);
      if (s.step == kStaAssociated) beginTeardown(s, nowMs);
      else if (s.step != kStaTeardown) failCandidate(s, kStaErrDisconnected, nowMs);
      return true;
    }
    ++s.mgmtOthers;
    return false;
  }
  case kWmiEvtPeerAssocConf: {
    PeerAssocConf c;
    if (!assocParsePeerAssocConf(c, payload, length) || c.vdevId != s.options.vdevId) return false;
    if (s.step == kStaPeerAssoc && !s.peerAssocConf) {
      s.peerAssocConf = true;
      say(s, kStaRepPeerAssocConf, 1, uint32_t(nowMs - s.sentAt));
    }
    return true;
  }
  case kWmiEvtPeerStaKickout: {
    PeerKickout k;
    if (!assocParseKickout(k, payload, length) || !s.choice.found || !sameMac(k.peer, s.bssid)) return false;
    if (!s.disconnect && (s.step == kStaAssociated || s.step == kStaAuthorize || s.step == kStaVdevUp)) {
      if (!s.options.kickoutEnds) {   // reported, the association kept: a dead link ends by the beacon miss or a deauthentication
        ++s.kickouts;
        s.lastKickoutReason = k.reason;
        say(s, kStaRepKickoutKept, k.reason, s.kickouts);
        return true;
      }
      loseAssociation(s, kStaDiscKickout, k.reason, nowMs);
    }
    return true;
  }
  case kWmiEvtRoam: {
    RoamEvent r;
    if (!assocParseRoam(r, payload, length) || r.vdevId != s.options.vdevId) return false;
    if (r.reason == kWmiRoamReasonBeaconMiss && !s.disconnect && s.step == kStaAssociated)
      loseAssociation(s, kStaDiscBeaconMiss, r.reason, nowMs);
    return true;
  }
  case kWmiEvtVdevStopped: {
    uint32_t vdev = 0;
    if (!assocParseVdevStopped(vdev, payload, length) || vdev != s.options.vdevId) return false;
    s.vdevStopped = true;
    return true;
  }
  case kWmiEvtPeerDeleteResp: {
    uint32_t vdev = 0;
    uint8_t peer[6] = {};
    if (!assocParsePeerDeleteResp(vdev, peer, payload, length) || vdev != s.options.vdevId) return false;
    if (s.choice.found && sameMac(peer, s.bssid)) s.peerDeleted = true;
    return true;
  }
  case kWmiEvtScan: {
    WmiScanEvent ev;
    if (!wmiParseScanEvent(ev, payload, length) || !s.scanAsked || ev.scanId != s.scanId) return false;
    if (ev.type & (kWmiScanEvCompleted | kWmiScanEvDequeued | kWmiScanEvStartFailed)) s.scanDone = true;
    return true;
  }
  default:
    return false;
  }
}

// What a turn of the data path saw of the access point's group frames: how many decrypted, how many did not and the key index
// the last of those names.
inline void staGroupFrames(Sta &s, uint32_t read, uint32_t missed, uint32_t keyIndex, uint64_t nowMs)
{
  StaGroupWatch &g = s.group;
  if (s.step != kStaAssociated || !g.keyed) return;
  if (read) {
    if (g.read) g.others += g.missed + missed;
    g.missed = 0;
    g.read = true;
    return;
  }
  if (!g.read || !missed) return;
  if (!g.missed) g.since = nowMs;
  g.missed += missed;
  if (!g.said) {
    g.said = true;
    stadetail::say(s, kStaRepGroupMissed, keyIndex, 0);
  }
  if (g.others >= kGroupMissedFrames || g.missed < kGroupMissedFrames || nowMs - g.since < kGroupMissedMs ||
      (s.groupLostAt && nowMs - s.groupLostAt < kGroupHoldOffMs))
    return;
  s.groupLostAt = nowMs;
  stadetail::say(s, kStaRepGroupLost, g.missed, uint32_t(nowMs - g.since));
  stadetail::loseAssociation(s, kStaDiscGroupKey, kDot11ReasonGroupKeyTimeout, nowMs);
}

// One turn: the step's own progress, its deadline, the next command into the outbox. Returns the step.
inline int staRun(Sta &s, uint64_t nowMs)
{
  using namespace stadetail;
  if (s.step == kStaIdle || staFinished(s)) return s.step;
  if (s.outLength) {
    // a command is still waiting for the transport; only a step's deadline moves the machine meanwhile
    if (s.step == kStaAssociated) s.saQuery.nextAt = nowMs + kSaQueryRetryMs;
    else if (nowMs > s.deadline + s.options.stepMs && s.step != kStaTeardown) fail(s, kStaErrTimeout, nowMs);
    return s.step;
  }
  const bool paced = nowMs >= s.pace;
  switch (s.step) {
  case kStaProfileWait:
    if (s.profileSet) {
      enter(s, kStaChoose, nowMs, s.options.stepMs);
      break;
    }
    if (nowMs > s.deadline) fail(s, kStaErrNoProfile, nowMs);
    break;
  case kStaChoose: {
    uint32_t total = 0, radar = 0, hidden = 0;
    const uint32_t cap = s.options.maxCandidates && s.options.maxCandidates < kStaCandidatesMax ? s.options.maxCandidates
                                                                                                  : kStaCandidatesMax;
    if (s.options.scanFirst && !s.scanFirstDone) {   // a rejoin after an end that was not ours: the list is refreshed first
      s.scanFirstDone = true;
      WmiScanRequest req;
      WmiScanName probe;
      const uint32_t kind = planScan(s, 0, req, probe);
      s.scanId = req.scanId;
      s.scanAsked = true;
      s.scanDone = false;
      say(s, kStaRepScanPlan, 0, kind | req.channelCount << 8);
      enter(s, kStaRescan, nowMs, s.options.scanWaitMs);
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return wmiBuildStartScan(w, b, c, req); }))
        fail(s, kStaErrBuild, nowMs);
      break;
    }
    s.candCount = chooseAll(s, s.cand, cap, total, radar, hidden);
    s.hiddenSeen = hidden;
    s.candAt = 0;
    if (!s.candCount) {
      renew(s.choice);
      s.choice.candidates = total;
      s.choice.excludedRadar = radar;
      if (s.rescansDone < s.options.rescans) {
        WmiScanRequest req;
        WmiScanName probe;
        const uint32_t kind = planScan(s, s.rescansDone, req, probe);
        s.scanId = req.scanId;
        s.scanAsked = true;
        s.scanDone = false;
        ++s.rescansDone;
        say(s, kStaRepScanPlan, s.rescansDone, kind | req.channelCount << 8);
        enter(s, kStaRescan, nowMs, s.options.scanWaitMs);
        if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return wmiBuildStartScan(w, b, c, req); }))
          fail(s, kStaErrBuild, nowMs);
        break;
      }
      fail(s, kStaErrNotFound, nowMs);
      break;
    }
    if (!takeCandidate(s)) {
      fail(s, kStaErrSecurity, nowMs);
      break;
    }
    say(s, kStaRepChosen, s.choice.index, s.choice.candidates);
    say(s, kStaRepCandidate, s.candAt + 1, s.choice.cls);
    if (s.options.flags & kStaFlagNoJoin) {
      s.step = kStaDone;
      if (s.note) s.note(s.ctx, kStaDone, "done (sm8750-wifi-l7 bit 7: the network was chosen, nothing joined)");
      break;
    }
    if (!s.env.ownMac || !s.env.frame[kStaFrameAuth].va || !s.env.frame[kStaFrameAssoc].va ||
        s.env.frame[kStaFrameAssoc].bytes < 256 ||
        ((s.options.flags & kStaFlagPeerData) && (!s.env.reoq.va || s.env.reoq.bytes < kStaReoqBytes))) {
      fail(s, kStaErrMemory, nowMs);
      break;
    }
    if (s.options.flags & kStaFlagParams) {
      s.paramsSent = 0;
      enter(s, kStaParams, nowMs, s.options.stepMs * 2);
    } else {
      enter(s, kStaPeerCreate, nowMs, s.options.stepMs);
    }
    break;
  }
  case kStaRescan:
    if (s.scanDone || nowMs > s.deadline) {
      say(s, kStaRepScanDone, s.rescansDone, s.env.scan ? s.env.scan->count : 0);
      s.scanAsked = false;
      enter(s, kStaChoose, nowMs, s.options.stepMs);
    }
    break;
  case kStaParams:
    if (!paced) break;
    if (s.paramsSent < paramCount(s)) {
      if (!postParam(s, s.paramsSent)) fail(s, kStaErrBuild, nowMs);
      else ++s.paramsSent;
      break;
    }
    enter(s, kStaPeerCreate, nowMs, s.options.stepMs);
    break;
  case kStaPeerCreate:
    if (!paced) break;
    if (!s.peerCreated) {
      const uint32_t vdev = s.options.vdevId;
      const uint8_t *peer = s.bssid;
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildPeerCreate(w, b, c, vdev, peer); })) {
        fail(s, kStaErrBuild, nowMs);
        break;
      }
      s.peerCreated = true;   // from here the teardown deletes it
      break;
    }
    if ((s.options.flags & kStaFlagPeerMap) && s.env.htt) enter(s, kStaPeerMap, nowMs, s.options.stepMs);
    else if (s.options.flags & kStaFlagPeerData) enter(s, kStaPeerData, nowMs, s.options.stepMs * 3);
    else enter(s, kStaVdevStart, nowMs, s.options.stepMs);
    break;
  case kStaPeerMap: {
    const HttPeerMap *p = s.env.htt ? httPeerMapOf(*s.env.htt, s.options.vdevId, s.bssid) : nullptr;
    if (p || nowMs > s.deadline) {
      if (p) {
        s.peerMapped = true;
        s.peerId = p->peerId;
        s.hwPeerId = p->hwPeerId;
        say(s, kStaRepPeerMap, p->peerId, p->hwPeerId);
      } else {
        say(s, kStaRepPeerMap, 0xffffffffu, 0xffffffffu);   // not named in time: the join goes on (the log says so)
      }
      if (s.options.flags & kStaFlagPeerData) enter(s, kStaPeerData, nowMs, s.options.stepMs * 3);
      else enter(s, kStaVdevStart, nowMs, s.options.stepMs);
    }
    break;
  }
  case kStaPeerData: {
    if (!paced) break;
    const uint32_t vdev = s.options.vdevId;
    const uint8_t *peer = s.bssid;
    if (!s.routingSent) {
      const uint32_t value = kDpRxHashEnable | kDpReoDestRing << 1;
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) {
            return assocBuildPeerSetParam(w, b, c, vdev, peer, kWmiPeerParamDefaultRouting, value);
          }))
        fail(s, kStaErrBuild, nowMs);
      s.routingSent = true;
      break;
    }
    if (s.tidsSent < kStaTids) {
      const uint32_t tid = s.tidsSent;
      uint8_t *q = s.env.reoq.va + reoqOffset(tid);
      reoQueueInit(q, tid, 1, 0);
      const uint64_t bus = s.env.reoq.bus + reoqOffset(tid);
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) {
            return assocBuildReorderQueueSetup(w, b, c, vdev, peer, tid, bus, 1);
          }))
        fail(s, kStaErrBuild, nowMs);
      ++s.tidsSent;
      break;
    }
    enter(s, kStaVdevStart, nowMs, s.options.stepMs);
    break;
  }
  case kStaVdevStart:
    if (!s.vdevStartSent) {
      if (!paced) break;
      if (!postVdevStart(s)) {
        fail(s, kStaErrBuild, nowMs);
        break;
      }
      s.vdevStartSent = true;   // from here the teardown stops the device
      s.deadline = nowMs + s.options.stepMs;
      break;
    }
    if (nowMs > s.deadline) fail(s, kStaErrTimeout, nowMs);
    break;
  case kStaAuth:
    if (s.saeActive) {
      if (!paced) break;
      const SaeTick tick = saeRelayTick(s.sae, nowMs, s.options.frameTries, s.options.frameWaitMs * 2);
      if (tick == kSaeTickRetry) {
        if (!postAuthSae(s, s.sae.lastTransaction, s.sae.lastPayload, s.sae.lastPayloadBytes))
          fail(s, kStaErrBuild, nowMs);
      } else if (tick == kSaeTickFail) {
        failCandidate(s, kStaErrNoAnswer, nowMs);
      }
      break;
    }
    [[fallthrough]];
  case kStaAssoc: {
    const bool auth = s.step == kStaAuth;
    if (!s.frameOut) {
      if (!paced) break;
      if (s.tries >= s.options.frameTries) {
        failCandidate(s, kStaErrNoAnswer, nowMs);
        break;
      }
      ++s.tries;
      say(s, kStaRepTry, uint32_t(s.step), s.tries);
      if (!(auth ? postAuth(s) : postAssoc(s))) {
        fail(s, kStaErrBuild, nowMs);
        break;
      }
      s.frameOut = true;
      s.deadline = nowMs + (auth ? s.options.frameWaitMs : s.options.frameWaitMs * 2);
      break;
    }
    if (nowMs > s.deadline) s.frameOut = false;   // no answer in time: the next try
    break;
  }
  case kStaPeerAssoc:
    if (!s.peerAssocSent) {
      if (!paced) break;
      s.peerAssocSent = true;
      if (!postPeerAssoc(s)) fail(s, kStaErrBuild, nowMs);
      break;
    }
    if (s.peerAssocConf || nowMs > s.deadline) {
      if (!s.peerAssocConf) say(s, kStaRepPeerAssocConf, 0, uint32_t(nowMs - s.sentAt));
      enter(s, kStaVdevUp, nowMs, s.options.stepMs);
      const uint32_t vdev = s.options.vdevId, aid = s.aid;
      const uint8_t *bssid = s.bssid;
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildVdevUp(w, b, c, vdev, aid, bssid); }))
        fail(s, kStaErrBuild, nowMs);
    }
    break;
  case kStaVdevUp:
    // the command went out (the outbox is empty): the station is up
    s.vdevUp = true;
    s.associatedAt = nowMs;
    if (!s.rsn) {
      enter(s, kStaAuthorize, nowMs, s.options.stepMs);
      const uint32_t vdev = s.options.vdevId;
      const uint8_t *peer = s.bssid;
      if (!post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) {
            return assocBuildPeerSetParam(w, b, c, vdev, peer, kWmiPeerParamAuthorize, 1);
          }))
        fail(s, kStaErrBuild, nowMs);
      break;
    }
    enter(s, kStaAssociated, nowMs, s.options.holdMs);
    break;
  case kStaAuthorize:
    s.authorized = true;
    enter(s, kStaAssociated, nowMs, s.options.holdMs);
    break;
  case kStaAssociated:
    if (s.options.holdMs && nowMs > s.deadline) beginTeardown(s, nowMs);
    else saQueryTurn(s, nowMs);
    break;
  case kStaTeardown: {
    // In order, each piece only when what it undoes was done: our deauthentication (unless the access point ended the
    // association; one that did not answer or changed its key may still hold it) and a moment for it to leave, the station
    // down, the peer deleted (its answer waited for, bounded), the device stopped (the same). A piece the firmware does not
    // answer is reported and the teardown goes on.
    const uint32_t vdev = s.options.vdevId;
    const uint8_t *peer = s.bssid;
    if (!paced || (s.teardownWait && nowMs < s.teardownWait && !(s.tdPhase == 4 && s.peerDeleted) &&
                   !(s.tdPhase == 6 && s.vdevStopped)))
      break;
    switch (s.tdPhase) {
    case 0:
      s.tdPhase = 1;
      if (s.vdevUp && (!s.disconnect || s.disconnect == kStaDiscSaQuery || s.disconnect == kStaDiscGroupKey) &&
          (s.options.flags & kStaFlagDeauth) && s.env.frame[kStaFrameDeauth].va) {
        const StaDma &d = s.env.frame[kStaFrameDeauth];
        const bool protect = staPmfActive(s) && s.pmf.txProtected;
        uint64_t nextPn = s.pmf.txMgmtPn;
        const uint32_t length = dot11BuildDeauth(d.va, d.bytes, s.env.ownMac, s.bssid, ++s.seq, kDot11ReasonLeaving,
                                                 protect, protect ? &nextPn : nullptr);
        if (length && postFrame(s, kStaFrameDeauth, length, kDot11Deauth, protect)) {
          if (protect) s.pmf.txMgmtPn = nextPn;
          s.deauthSent = true;
          s.teardownWait = nowMs + 150;   // the frame leaves before the station goes down
          say(s, kStaRepTeardown, kStaTdDeauth, 1);
        }
      }
      break;
    case 1:
      s.tdPhase = 2;
      s.teardownWait = 0;
      if (s.vdevUp && post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildVdevDown(w, b, c, vdev); })) {
        s.downSent = true;
        say(s, kStaRepTeardown, kStaTdDown, 1);
      }
      break;
    case 2:
      s.tdPhase = 4;   // the peer's answer is waited for in phase 4
      if (s.peerCreated && post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildPeerDelete(w, b, c, vdev, peer); })) {
        s.peerDeleteSent = true;
        s.teardownWait = nowMs + s.options.stepMs;
      }
      break;
    case 4:
      if (s.peerDeleteSent) say(s, kStaRepTeardown, kStaTdPeerDelete, s.peerDeleted ? 1 : 0);
      s.teardownWait = 0;
      s.tdPhase = 6;   // the device's answer is waited for in phase 6
      if (s.vdevStartSent && post(s, [&](WmiWriter &w, uint8_t *b, uint32_t c) { return assocBuildVdevStop(w, b, c, vdev); })) {
        s.stopSent = true;
        s.teardownWait = nowMs + s.options.stepMs;
      }
      break;
    default:
      if (s.stopSent) say(s, kStaRepTeardown, kStaTdStop, s.vdevStopped ? 1 : 0);
      s.teardownWait = 0;
      if (s.nextCandidate && !s.stopAsked) {
        advanceCandidate(s, nowMs);
        break;
      }
      staPmfReset(s);
      saeRelayReset(s.sae);
      s.step = s.error ? kStaStopped : kStaDone;
      if (s.note) s.note(s.ctx, s.step, staStepName(s.step));
      break;
    }
    break;
  }
  default:
    break;
  }
  // a deadline of a step that waits for an answer (the start response and the frames have their own handling above)
  if (!staFinished(s) && s.step != kStaTeardown && s.step != kStaAssociated && s.step != kStaAuth && s.step != kStaAssoc &&
      s.step != kStaVdevStart && s.step != kStaProfileWait && s.step != kStaRescan && s.step != kStaPeerMap &&
      s.step != kStaPeerAssoc && nowMs > s.deadline + s.options.stepMs)
    fail(s, kStaErrTimeout, nowMs);
  return s.step;
}

}  // namespace sm8750wifi
