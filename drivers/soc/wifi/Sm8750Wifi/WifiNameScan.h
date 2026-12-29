// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Wifi level 7: the menu's live scans. Every SCAN_REQ or SCAN_REQ_MULTIPLE that does not ask for the held results returns at
// once and is an ask here; the radio's thread runs a scan for it and, when that scan ended and the list is published, the
// front end posts the scan's end (CARD_CAPABILITIES bit 46: airportd reads the results after it). An ask for every network is
// a passive scan of every channel, the background scan's (Sm8750Wifi.cpp bgScanTurn), or rides the scan already running; an
// ask that names networks the scan list does not name (WifiApple80211.h scanAskProbes: "Join Other Network" with a network
// that hides its name, airportd's auto-join of a saved hidden network) is the machine below, because such an access point
// answers only a probe request that carries its name. Linux sends a scan that names networks as an active scan with the names
// in the start command's name list (ath12k mac.c ath12k_mac_initiate_hw_scan: num_ssids and ssid[], the probe's elements as
// extraie; wmi.c ath12k_wmi_send_scan_start_cmd). Here the names go out as level 7's own directed scans do (WifiSta.h
// planDirected): the 5 GHz channels the station may transmit on, then the 2.4 GHz ones, each with its band's rates. The answers
// name the list's nameless entries (WifiWmi.h scanAdd), and the owner publishes the list once both scans ended. Portable: the
// owner steps it with a clock, sends what it plans and hands it the scan events. Host tests: tests/sta_host.cpp.
#pragma once
#include "WifiSta.h"

namespace sm8750wifi {

// Keep the DHCP grace from Sm8750Wifi.cpp (5b5d6019c) on every association, including rejoins.
constexpr uint32_t kBgScanAfterOpenMs = 10000;
inline bool stationMayScan(const Sta &sta, bool linkUp, uint64_t authorizedAt, uint64_t now)
{
  return linkUp && sta.step == kStaAssociated && sta.authorized && !sta.disconnect &&
         now >= authorizedAt && now - authorizedAt >= kBgScanAfterOpenMs;
}

// The radio owns the edge. Only the current reading crosses to the Apple80211 snapshot.
struct BeaconSignal {
  int32_t dbm = 0;
  bool weak = false;

  int32_t read() const { return __atomic_load_n(&dbm, __ATOMIC_RELAXED); }
  void reset()
  {
    __atomic_store_n(&dbm, 0, __ATOMIC_RELAXED);
    weak = false;
  }

  bool update(int32_t sample, bool authorized)
  {
    // Ignore empty/full signed readings (ath12k/core.h ATH12K_INVALID_RSSI_EMPTY and FULL).
    if (sample <= -128 || sample >= -1) return false;
    __atomic_store_n(&dbm, sample, __ATOMIC_RELAXED);
    if (!authorized) return false;
    const bool wasWeak = weak;
    weak = sample <= kMacRoamTriggerDbm;
    return weak && !wasWeak;
  }
};

// The ends of an ask that did not scan (the errno the front end logs): the radio may not scan now, or no scan ran.
constexpr int kLiveBusyError = 16, kLiveNoScanError = 5;   // EBUSY, EIO (Darwin)

struct NameScan {
  WmiScanName names[kScanNamesMax];   // what the probes carry (the planned request points here)
  uint32_t nameCount = 0;
  uint32_t kind = 0;      // the scan now: 1 the 5 GHz channels, 2 the 2.4 GHz ones; 0 none
  uint32_t scanId = 0;    // the running scan's identifier: kNameScanId and the next one in turn, so a late event ends nothing
  uint32_t count = 0;     // scans sent since the boot
  bool sent = false, done = false;
  uint64_t sentAt = 0;
  uint32_t ran = 0, refused = 0, late = 0;   // of this ask's scans: ended, refused at their start, out of time
};

enum NameScanStep : uint32_t { kNameScanIdle = 0, kNameScanSend, kNameScanWait, kNameScanOver };

inline bool nameScanActive(const NameScan &n) { return n.kind != 0; }

// The names to probe for: `count` of them, each `lengths[k]` bytes of `names[k]` (an empty or longer one is left out, and
// those past kScanNamesMax).
inline void nameScanBegin(NameScan &n, const uint8_t (*names)[kSsidMax], const uint8_t *lengths, uint32_t count)
{
  n.nameCount = 0;
  for (WmiScanName &k : n.names) k = WmiScanName();
  for (uint32_t k = 0; k < count && n.nameCount < kScanNamesMax; ++k) {
    if (!lengths[k] || lengths[k] > kSsidMax) continue;
    WmiScanName &to = n.names[n.nameCount++];
    to.length = lengths[k];
    for (uint32_t i = 0; i < to.length; ++i) to.bytes[i] = names[k][i];
  }
  n.kind = n.nameCount ? 1 : 0;
  n.sent = n.done = false;
  n.ran = n.refused = n.late = 0;
}

// The ask is over (both scans, or a stop): the names, the owner's environment, do not stay.
inline void nameScanEnd(NameScan &n)
{
  for (WmiScanName &k : n.names) k = WmiScanName();
  n.nameCount = 0;
  n.kind = 0;
  n.sent = n.done = false;
}

// One turn. kNameScanSend: `req` is the next scan (the owner sends it and calls nameScanSent, or calls again on the next turn
// while the transport is busy); kNameScanWait: the running scan's end is awaited, for `waitMs` at most (level 7's own scans'
// deadline); kNameScanOver: both bands are done, and the machine is idle again.
inline NameScanStep nameScanRun(NameScan &n, const ChanList *chanList, uint32_t vdevId, uint32_t waitMs, uint64_t nowMs,
                                WmiScanRequest &req)
{
  if (!n.kind) return kNameScanIdle;
  if (n.sent) {
    if (!n.done && nowMs <= n.sentAt + waitMs) return kNameScanWait;
    if (!n.done) ++n.late;
    n.sent = false;
    ++n.kind;
  }
  for (; n.kind <= 2; ++n.kind) {
    renew(req);
    if (stadetail::planDirected(req, chanList, n.kind, n.names, n.nameCount) != n.kind) continue;   // no channel of that band
    req.scanId = kNameScanId + (n.count & 1u);
    req.requestorId = kWmiScanRequestorId;
    req.vdevId = vdevId;
    return kNameScanSend;
  }
  nameScanEnd(n);
  return kNameScanOver;
}

inline void nameScanSent(NameScan &n, const WmiScanRequest &req, uint64_t nowMs)
{
  n.scanId = req.scanId;
  n.sent = true;
  n.done = false;
  n.sentAt = nowMs;
  ++n.count;
}

// The owner could not send the planned scan (the command was refused): that band counts as refused, the next one follows.
inline void nameScanNotSent(NameScan &n)
{
  ++n.refused;
  ++n.kind;
}

// A scan event: true when it is one of this machine's identifiers (taken here; only the running scan's ends it).
inline bool nameScanEvent(NameScan &n, const WmiScanEvent &ev)
{
  if (ev.scanId != kNameScanId && ev.scanId != kNameScanId + 1) return false;
  if (!n.kind || !n.sent || n.done || ev.scanId != n.scanId) return true;
  if (ev.type & kWmiScanEvStartFailed) {
    ++n.refused;
    n.done = true;
  } else if (ev.type & kWmiScanEvCompleted) {
    if (scanCompleted(ev)) ++n.ran;
    n.done = true;
  } else if (ev.type & kWmiScanEvDequeued) {
    n.done = true;   // taken off the firmware's queue without running
  }
  return true;
}

// The front end's live scans as the radio's thread takes them (the owner keeps one of these under its lock): the serial of the
// last ask, of the last one taken and of the last one ended (with how; every ask before it ended too), the names of the ask not
// taken yet, and the asks a running scan ends with it (`bgRide`: the background scan's; `scanRide`: the name scan's).
struct LiveAsks {
  uint32_t serial = 0, taken = 0, answered = 0;
  int result = 0;
  uint32_t count = 0;
  uint8_t length[kScanNamesMax] = {};
  uint8_t names[kScanNamesMax][kSsidMax] = {};
  uint32_t bgRide = 0, scanRide = 0;
};

inline void liveAsksWipe(LiveAsks &a)
{
  a.count = 0;
  for (uint32_t k = 0; k < kScanNamesMax; ++k) {
    a.length[k] = 0;
    for (uint32_t i = 0; i < kSsidMax; ++i) a.names[k][i] = 0;
  }
}

// A new ask (its names: none for every network); returns its serial. An ask not taken yet keeps its names, and this one's are
// added to them (at most kScanNamesMax): the one scan that runs for both probes for all of them.
inline uint32_t liveAskAdd(LiveAsks &a, const uint8_t (*names)[kSsidMax], const uint8_t *lengths, uint32_t count)
{
  if (a.serial == a.taken) liveAsksWipe(a);
  for (uint32_t k = 0; k < count && a.count < kScanNamesMax; ++k) {
    if (!lengths[k] || lengths[k] > kSsidMax) continue;
    bool have = false;
    for (uint32_t j = 0; j < a.count && !have; ++j) {
      have = a.length[j] == lengths[k];
      for (uint32_t i = 0; i < lengths[k] && have; ++i) have = a.names[j][i] == names[k][i];
    }
    if (have) continue;
    a.length[a.count] = lengths[k];
    for (uint32_t i = 0; i < lengths[k]; ++i) a.names[a.count][i] = names[k][i];
    ++a.count;
  }
  return ++a.serial;
}

// The asks up to `upTo` ended with `result` (an end only moves forward); `all`: every ask so far, the one not taken yet too, and
// no running scan ends any more of them. Returns the serial ended (0: nothing new).
inline uint32_t liveAskEnd(LiveAsks &a, uint32_t upTo, int result, bool all = false)
{
  if (all) {
    upTo = a.taken = a.serial;
    a.bgRide = a.scanRide = 0;
    liveAsksWipe(a);
  }
  if (int32_t(upTo - a.answered) <= 0) return 0;
  a.answered = upTo;
  a.result = result;
  return upTo;
}

enum LiveStep : uint32_t {
  kLiveIdle = 0,   // nothing to do now
  kLiveBusy,       // the radio may not scan now: every ask ended at once (EBUSY), airportd reads the list as it is
  kLiveRideScan,   // an ask for every network rides the name scan that runs
  kLiveRideBg,     // ... the background scan that runs
  kLiveArmBg,      // ... the background scan, which the owner sends now
  kLiveNames,      // the names are handed out: the owner begins the name scan for ask `serial`
};

// One turn of the radio's thread: what it does with the ask not taken yet. `mayScan`: it may take the channel now (no station,
// or one whose port has been open as long as a background scan waits); `bgSent`, `scanActive`: a background scan or the name
// scan runs. An ask with names waits for a running scan to end (its probes need a scan of their own).
inline LiveStep liveAskTake(LiveAsks &a, bool mayScan, bool bgSent, bool scanActive, uint8_t (*names)[kSsidMax],
                            uint8_t *lengths, uint32_t &count, uint32_t &serial)
{
  const bool waiting = a.serial != a.taken;
  if (!mayScan) {
    if (!waiting && !a.bgRide && !a.scanRide) return kLiveIdle;
    liveAskEnd(a, 0, kLiveBusyError, true);
    return kLiveBusy;
  }
  if (!waiting) return kLiveIdle;
  if (!a.count) {
    if (scanActive) {
      a.scanRide = a.taken = a.serial;
      return kLiveRideScan;
    }
    a.bgRide = a.taken = a.serial;
    return bgSent ? kLiveRideBg : kLiveArmBg;
  }
  if (scanActive || bgSent) return kLiveIdle;
  count = a.count;
  for (uint32_t k = 0; k < kScanNamesMax; ++k) {
    lengths[k] = a.length[k];
    for (uint32_t i = 0; i < kSsidMax; ++i) names[k][i] = a.names[k][i];
  }
  serial = a.taken = a.serial;
  liveAsksWipe(a);
  return kLiveNames;
}

// The background scan ended (`ran`: to its end), or the name scan for ask `serving` did: the asks riding it end with it.
inline uint32_t liveAskBgEnded(LiveAsks &a, bool ran)
{
  const uint32_t ride = a.bgRide;
  a.bgRide = 0;
  return ride ? liveAskEnd(a, ride, ran ? 0 : kLiveNoScanError) : 0;
}

inline uint32_t liveAskScanEnded(LiveAsks &a, uint32_t serving, bool ran)
{
  const uint32_t upTo = a.scanRide && int32_t(a.scanRide - serving) > 0 ? a.scanRide : serving;
  a.scanRide = 0;
  return liveAskEnd(a, upTo, ran ? 0 : kLiveNoScanError);
}

}  // namespace sm8750wifi
