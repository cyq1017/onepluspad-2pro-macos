// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ErhaiButtons's portable parts: SpmiObserver.h on an SPMI arbiter v7 model (APID map, owner table, observer
// channels), Buttons.h's decoding and debounce, PowerKey.h (the power key held back for Sm8750Policy, through the debounce at the
// 10 ms rate, and its reset after a wake), and HidReports.h's buttons descriptor (parsed item by item: the bits it declares are
// the bits the driver sends).
//   tests/host-tests.toml "input-buttons"
#include "Sm8750SpmiObserver.h"
#include "Buttons.h"
#include "HidReports.h"
#include "KeyCombo.h"
#include "PowerKey.h"
#include <cstdio>
#include <map>
#include <vector>

using namespace erhaibuttons;
using namespace sm8750spmi;
static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

// The arbiter: PON (PPID 0x013) twice, at APID 4 owned by EE 3 and at APID 9 owned by EE 0; GPIO6 (PPID 0x18d) at APID 200.
struct Arb {
  std::map<uint32_t, uint32_t> core, cnfg, obsv;
  std::map<uint32_t, uint8_t> regs;   // PPID << 8 | register
  std::map<uint32_t, uint32_t> apidPpid;
  uint32_t failStatus = 0;            // the status a read completes with (0: success)
  bool hang = false;                  // a read never completes
  unsigned commands = 0, delays = 0, otherWrites = 0;
  Arb()
  {
    core[0] = 0x70010000;
    core[4] = 0x80000000u | 300;      // count in bits 10:0
    place(4, 0x013, 3);
    place(9, 0x013, 0);
    place(200, 0x18d, 0);
  }
  void place(uint32_t apid, uint32_t ppid, uint32_t owner)
  {
    core[kSpmiApidMap + 4 * apid] = 1u << 31 | ppid << 8;
    cnfg[4 * apid] = owner;
    apidPpid[apid] = ppid;
  }
  static uint32_t rd(void *c, Window w, uint32_t o)
  {
    Arb &a = *static_cast<Arb *>(c);
    return (w == Window::core ? a.core : w == Window::cnfg ? a.cnfg : a.obsv)[o];
  }
  static void wr(void *c, Window w, uint32_t o, uint32_t v)
  {
    Arb &a = *static_cast<Arb *>(c);
    if (w != Window::obsv || o % kObsvStride != kObsvCmd) { ++a.otherWrites; return; }
    ++a.commands;
    const uint32_t apid = o / kObsvStride, opcode = v >> 27, reg = (v >> 4) & 0xff, count = (v & 7) + 1;
    CHECK(opcode == kOpExtReadL && count == 1);
    if (a.hang) { a.obsv[o + kObsvStatus] = 0; return; }
    a.obsv[o + kObsvStatus] = kStatusDone | a.failStatus;
    a.obsv[o + kObsvData] = a.regs[a.apidPpid[apid] << 8 | reg];
  }
  static void delay(void *c, unsigned) { ++static_cast<Arb *>(c)->delays; }
  Io io() { return {this, rd, wr, delay}; }
};

static void testSpmi()
{
  Arb m;
  const Io io = m.io();
  const Arbiter a = spmiArbiter(io);
  CHECK(a.v7 && a.count == 300 && a.version == 0x70010000);
  const Apid pon = spmiFindApid(io, a, kPonPpid), gpio = spmiFindApid(io, a, kGpioPpid), none = spmiFindApid(io, a, 0x071);
  CHECK(pon.apid == 9 && pon.owner == 0);   // EE 0's entry over EE 3's
  CHECK(gpio.apid == 200 && gpio.owner == 0);
  CHECK(none.apid < 0);

  m.regs[0x013 << 8 | kRegRtStatus] = 0xc0;
  m.regs[0x18d << 8 | kRegRtStatus] = 0x01;
  uint8_t v = 0;
  uint32_t st = 0;
  CHECK(spmiRead8(io, pon.apid, kRegRtStatus, &v, &st) == ReadResult::ok && v == 0xc0 && st == kStatusDone);
  CHECK(spmiRead8(io, gpio.apid, kRegRtStatus, &v) == ReadResult::ok && v == 0x01);
  CHECK(m.otherWrites == 0);   // the only stores are observer commands

  m.failStatus = 1u << 2;   // denied
  v = 0x5a;
  CHECK(spmiRead8(io, pon.apid, kRegRtStatus, &v, &st) == ReadResult::error && v == 0x5a && st == (kStatusDone | 4));
  m.failStatus = 0;
  m.hang = true;
  const unsigned before = m.delays;
  // 1000 polls of 1 us, then (Sm8750Spmi.h) up to 5000 us more inside the hold for the command in flight to finish
  CHECK(spmiRead8(io, pon.apid, kRegRtStatus, &v) == ReadResult::timeout && m.delays - before == 1000 + 5000);

  Arb old;
  old.core[0] = 0x50000000;   // v5: not read
  CHECK(!spmiArbiter(old.io()).v7);
}

static void testDecode()
{
  CHECK(decodeKeys(0x00, 0x01) == 0);
  CHECK(decodeKeys(0x80, 0x01) == kKeyPower);
  CHECK(decodeKeys(0x40, 0x01) == kKeyVolumeUp);     // RESIN is volume up on this board
  CHECK(decodeKeys(0x00, 0x00) == kKeyVolumeDown);   // PM8550 GPIO6, active low
  CHECK(decodeKeys(0xff, 0xfe) == kKeysAll);
  CHECK(decodeKeys(0x3f, 0xff) == 0);   // other PON bits are not keys
}

static void testDebounce()
{
  {   // a press after kDebounceMs of stable samples, a release likewise; a 20 ms bounce changes nothing
    Debounce d;
    uint64_t t = 0;
    for (; t < 100; t += kPollMs) CHECK(d.update(true, 0, t) == 0);
    CHECK(d.update(true, kKeyVolumeUp, t) == 0);
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeUp, t) == 0);
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeUp, t) == 0);
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeUp, t) == 0);   // 30 ms
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeUp, t) == kKeyVolumeUp);   // 40 ms
    t += kPollMs;
    CHECK(d.update(true, 0, t) == kKeyVolumeUp);   // a 20 ms bounce
    t += kPollMs;
    CHECK(d.update(true, 0, t) == kKeyVolumeUp);
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeUp, t) == kKeyVolumeUp);
    for (unsigned i = 0; i < 4; ++i) CHECK(d.update(true, 0, t += kPollMs) == kKeyVolumeUp);   // up for 0-30 ms
    CHECK(d.update(true, 0, t += kPollMs) == 0);   // released after 40 ms up
  }
  {   // a key down from the start is reported only after it has been up once
    Debounce d;
    uint64_t t = 1000;
    for (unsigned i = 0; i < 20; ++i, t += kPollMs) CHECK(d.update(true, kKeyPower, t) == 0);
    for (unsigned i = 0; i < 6; ++i, t += kPollMs) CHECK(d.update(true, 0, t) == 0);
    uint8_t got = 0;
    for (unsigned i = 0; i < 6; ++i, t += kPollMs) got = d.update(true, kKeyPower, t);
    CHECK(got == kKeyPower);
  }
  {   // read errors: the key stays as it was, however long they last
    Debounce d;
    uint64_t t = 0;
    for (unsigned i = 0; i < 10; ++i, t += kPollMs) d.update(true, 0, t);
    for (unsigned i = 0; i < 6; ++i, t += kPollMs) d.update(true, kKeyVolumeDown, t);
    CHECK(d.update(true, kKeyVolumeDown, t) == kKeyVolumeDown);
    t += kPollMs;
    CHECK(d.update(false, 0, t) == kKeyVolumeDown);
    t += kPollMs;
    CHECK(d.update(true, kKeyVolumeDown, t) == kKeyVolumeDown);
    for (unsigned i = 0; i < 100; ++i) CHECK(d.update(false, 0, t += kPollMs) == kKeyVolumeDown);
    uint8_t got = kKeyVolumeDown;
    for (unsigned i = 0; i < 6; ++i) got = d.update(true, 0, t += kPollMs);
    CHECK(got == 0);
    // Nor does an error count for a debounce that has begun.
    for (unsigned i = 0; i < 6; ++i) CHECK(d.update(i % 2, kKeyVolumeDown, t += kPollMs) == (i == 5 ? kKeyVolumeDown : 0));
  }
}

// The key thread's waits (nextSampleMs + Debounce) over a press of `length` ms starting at `start`: whether it was reported, when (ms
// after the press began), and the samples in the ten quiet seconds before it. With interrupts the thread wakes at both edges.
struct PressRun {
  bool reported = false, released = false;
  uint64_t reportedAfter = 0;
  unsigned quietSamples = 0;
};
static PressRun runPress(bool interrupt, uint64_t start, uint64_t length, uint8_t key = kKeyVolumeUp)
{
  Debounce d;
  PressRun r;
  const uint64_t end = start + length + 3000;
  for (uint64_t t = 0; t < end;) {
    const uint8_t down = d.update(true, t >= start && t < start + length ? key : 0, t);
    if (t >= start - 10000 && t < start) ++r.quietSamples;
    if ((down & key) && !r.reported) {
      r.reported = true;
      r.reportedAfter = t - start;
    }
    if (r.reported && !(down & key)) r.released = true;
    uint64_t next = t + nextSampleMs(d.busy(), false, interrupt);
    if (interrupt)
      for (uint64_t edge : {start, start + length})
        if (t < edge && edge < next) next = edge;
    t = next;
  }
  return r;
}

static void testWaits()
{
  // Interrupts: nothing at all while the keys are quiet, and a press is reported one debounce after it began, whatever its length
  // above that and wherever it falls.
  for (uint64_t phase = 0; phase < 40; phase += 3)
    for (uint64_t length : {45ull, 82ull, 400ull, 2000ull}) {
      const PressRun r = runPress(true, 20000 + phase, length, kKeyPower);
      CHECK(r.reported && r.released && r.quietSamples == 0);
      CHECK(r.reportedAfter <= kDebounceMs + kPollMs);
    }
  CHECK(!runPress(true, 20000, 30).reported);   // below the debounce
  // Without a working interrupt: every deliberate press still arrives.
  for (uint64_t phase = 0; phase < 40; ++phase) {
    const PressRun r = runPress(false, 20000 + phase, 100);
    CHECK(r.reported && r.released && r.reportedAfter <= kIdlePollMs + kDebounceMs + kPollMs);
  }
  // A failed read or report is tried again soon, whatever the keys say.
  CHECK(nextSampleMs(false, true, true) == kPollMs && nextSampleMs(true, false, true) == kPollMs);
  // A key held at start (never up yet) is sampled until it is released, and never reported.
  Debounce d;
  for (uint64_t t = 0; t < 2000; t += kPollMs) {
    CHECK(d.update(true, kKeyPower, t) == 0);
    CHECK(nextSampleMs(d.busy(), false, true) == kPollMs);
  }
}

// The poll loop's power-key path as ErhaiButtons.cpp runs it: raw samples every 10 ms through Debounce, PowerKey on its output, the
// report to macOS per sample, Sm8750Policy's answer. Records every report change and every question to Sm8750Policy.
struct KeyRun {
  struct Ask { uint64_t at; uint32_t heldMs; };
  std::vector<std::pair<uint64_t, uint8_t>> reports;   // (ms, report) at each change, a pulse as two entries
  std::vector<Ask> asks;
  std::vector<uint64_t> screenshots;
  Debounce d;
  KeyCombo c;
  PowerKey k;
  uint8_t sent = 0;
  bool policyThere = true, policyTakes = true, lit = true;
  uint8_t mask = kKeysAll;
  VolumeKeys volume;
  uint32_t angle = UINT32_MAX;
  uint8_t previous = 0;
  unsigned reads = 0;
  void sample(uint8_t raw, uint64_t t)
  {
    const uint8_t down = d.update(true, raw, t);
    volume.latch(down, previous, [&] { ++reads; return angle; });
    previous = down;
    const ComboStep combo = c.update(down, lit && policyThere, t);
    if (combo.screenshot) {
      k.reset();
      screenshots.push_back(t);
    }
    const bool power = combo.keys & kKeyPower;
    const bool hold = k.starts(power) && (mask & kKeyPower) && policyThere;
    uint32_t held = 0;
    const PowerStep step = k.update(power, hold, t, &held);
    const uint8_t report = k.report(volume.map(combo.keys), mask);
    if (combo.pulseNear) reports.push_back({t, sent = uint8_t(report | volume.map(kKeyNearVolume))});
    if (step == PowerStep::ask) {
      asks.push_back({t, held});
      if (!policyTakes) {
        reports.push_back({t, uint8_t(report | kKeyPower)});
        reports.push_back({t, report});
        sent = report;
      }
    }
    if (report != sent) {
      reports.push_back({t, report});
      sent = report;
    }
  }
  // raw: the power key down from `from` for `length` ms (plus `other` held throughout), sampled every 10 ms until `until`
  void press(uint64_t from, uint64_t length, uint64_t until, uint8_t other = 0, uint64_t start = 0)
  {
    for (uint64_t t = start; t < until; t += kPollMs) sample(uint8_t(other | (t >= from && t < from + length ? kKeyPower : 0)), t);
  }
};

static void testVolumeRotation()
{
  const uint8_t near = decodeKeys(0x40, 0x01), far = decodeKeys(0, 0);
  struct Position { uint32_t angle; uint8_t nearUsage, farUsage; };
  const Position positions[] = {
    {0, kKeyVolumeDown, kKeyVolumeUp}, {90, kKeyVolumeUp, kKeyVolumeDown},
    {180, kKeyVolumeUp, kKeyVolumeDown}, {270, kKeyVolumeDown, kKeyVolumeUp},
  };
  for (const auto &pos : positions) {
    for (uint8_t key : {near, far}) {
      KeyRun r;
      r.angle = pos.angle;
      const uint8_t expected = key == near ? pos.nearUsage : pos.farUsage;
      for (uint64_t t = 0; t < 500; t += kPollMs) r.sample(t >= 100 && t < 300 ? key : 0, t);
      CHECK(r.asks.empty() && r.reads == 1);
      CHECK(r.reports.size() == 2 && r.reports[0].second == expected && r.reports[1].second == 0);
    }
  }
  KeyRun r;
  r.lit = false;   // no chord to wait for
  uint64_t now = 0;
  auto hold = [&](uint8_t keys, uint32_t angle) {
    r.angle = angle;
    const uint64_t end = now + 100;
    for (; now < end; now += kPollMs) r.sample(keys, now);
    return r.sent;
  };
  CHECK(hold(0, UINT32_MAX) == 0 && r.reads == 0);
  CHECK(hold(near, UINT32_MAX) == kKeyVolumeUp);
  CHECK(hold(near, 0) == kKeyVolumeUp && r.reads == 1);
  CHECK(hold(0, 0) == 0);
  CHECK(hold(near, 0) == kKeyVolumeDown);
  CHECK(hold(near, 180) == kKeyVolumeDown && r.reports.size() == 3);
  CHECK(hold(near | far, 180) == (kKeyVolumeUp | kKeyVolumeDown));
  CHECK(hold(far, 180) == kKeyVolumeUp && r.reads == 2);
  CHECK(hold(0, 180) == 0);
  CHECK(hold(near, 0) == kKeyVolumeDown);
  const auto before = r.reports.size();
  CHECK(hold(far, 90) == kKeyVolumeDown && r.reads == 4);
  CHECK(r.reports.size() == before);  // same HID usage, no intermediate release
  CHECK(hold(0, 90) == 0);
  CHECK(hold(far, 90) == kKeyVolumeDown && r.reports.size() == before + 2);
  CHECK(hold(near, 90) == kKeyVolumeUp);
  CHECK(hold(0, 90) == 0);
  CHECK(hold(kKeyPower, 180) == 0 && r.reads == 6);
  CHECK(hold(kKeyPower | near, 0) == kKeyVolumeDown);
  CHECK(hold(near, 180) == kKeyVolumeDown && r.asks.size() == 1);
  CHECK(hold(0, 180) == 0);
  r.policyThere = false;
  CHECK(hold(near | kKeyPower, 270) == (kKeyVolumeDown | kKeyPower));
  r.d = Debounce();
  r.k.reset();
  CHECK(hold(near | kKeyPower, 180) == 0);
  CHECK(hold(0, 180) == 0);
  CHECK(hold(near, 180) == kKeyVolumeUp);
}

static void testKeyCombo()
{
  using Reports = std::vector<std::pair<uint64_t, uint8_t>>;
  constexpr uint8_t kFar = uint8_t(kKeysAll & ~kScreenshotKeys);
  constexpr uint64_t kLate = kDebounceMs + kPollMs - kDebounceMs % kPollMs;   // from an edge to its debounced sample
  struct Span { uint64_t from, to; };
  auto run = [](Span power, Span near, Span far = {0, 0}, void (*set)(KeyRun &) = nullptr) {
    KeyRun r;
    if (set) set(r);
    for (uint64_t t = 0; t < 4000; t += kPollMs)
      r.sample(uint8_t((t >= power.from && t < power.to ? kKeyPower : 0) | (t >= near.from && t < near.to ? kKeyNearVolume : 0) |
                       (t >= far.from && t < far.to ? kFar : 0)), t);
    return r;
  };
  // Either key first, up to the delay apart: one screenshot at the first release, and neither key's own work.
  for (int delta : {-150, -60, 0, 60, 150}) {
    const uint64_t near = uint64_t(1000 + delta);
    for (uint64_t release : {1240, 1300, 1360}) {
      const KeyRun r = run({1000, 1300}, {near, release});
      CHECK(r.screenshots == std::vector<uint64_t>{(release < 1300 ? release : 1300) + kLate} && r.reports.empty() && r.asks.empty());
    }
  }
  // Releasing power must not restart the near key's debounce, even when the overlap is shorter than kDebounceMs.
  for (uint64_t near : {1060, 1090, 1100, 1110}) {
    const KeyRun r = run({1000, 1120}, {near, near + 120});
    CHECK(r.screenshots == std::vector<uint64_t>{1120 + kLate} && r.asks.empty() && r.reports.empty());
  }
  KeyRun r = run({1000, 1120}, {1100, 1120});   // a 20 ms bounce leaves power alone
  CHECK(r.screenshots.empty() && r.asks.size() == 1 && r.reports.empty());
  // Further apart each key does its own work. The near one is late by the delay only when it is the first.
  r = run({1160, 1360}, {1000, 1360});
  CHECK(r.screenshots.empty() && r.asks.size() == 1);
  CHECK((r.reports == Reports{{1000 + kLate + kCombineKeyDelayMs, kKeyNearVolume}, {1360 + kLate, 0}}));
  r = run({1000, 1360}, {1160, 1360});
  CHECK(r.screenshots.empty() && r.asks.size() == 1 && (r.reports == Reports{{1160 + kLate, kKeyNearVolume}, {1360 + kLate, 0}}));
  // The near key alone, short and long, in the mapping of the screen's angle; and short before a press of power.
  for (uint32_t angle : {0u, 90u}) {
    const uint8_t usage = angle ? kKeyVolumeUp : kKeyVolumeDown;
    auto turn = angle ? +[](KeyRun &k) { k.angle = 90; } : +[](KeyRun &k) { k.angle = 0; };
    r = run({0, 0}, {1000, 1090}, {0, 0}, turn);
    CHECK((r.reports == Reports{{1090 + kLate, usage}, {1090 + kLate, 0}}));
    r = run({0, 0}, {1000, 1800}, {0, 0}, turn);
    CHECK((r.reports == Reports{{1000 + kLate + kCombineKeyDelayMs, usage}, {1800 + kLate, 0}}));
  }
  r = run({1140, 1320}, {1000, 1080});
  CHECK(r.screenshots.empty() && r.asks.size() == 1 && (r.reports == Reports{{1080 + kLate, kKeyNearVolume}, {1080 + kLate, 0}}));
  // The far key is never late, is no part of a chord, and ends one.
  r = run({0, 0}, {0, 0}, {1000, 1090});
  CHECK((r.reports == Reports{{1000 + kLate, kFar}, {1090 + kLate, 0}}));
  r = run({1000, 1220}, {0, 0}, {1020, 1220});
  CHECK(r.screenshots.empty() && r.asks.size() == 1 && r.reports.front() == (std::pair<uint64_t, uint8_t>{1020 + kLate, kFar}));
  for (Span near : {Span{1000, 1400}, Span{1030, 1400}, Span{1060, 1400}})
    for (Span far : {Span{1000, 1400}, Span{1040, 1400}, Span{1200, 1400}}) CHECK(run({1030, 1400}, near, far).screenshots.empty());
  // Held on, the chord is the power key's long press.
  r = run({1000, 3200}, {1060, 3200});
  CHECK(r.screenshots.empty() && r.asks.empty() && r.k.longPresses() == 1);
  CHECK((r.reports == Reports{{1000 + kLate + kLongPressMs, kKeyPower}, {3200 + kLate, 0}}));
  // One for each time both were up.
  r = KeyRun();
  for (uint64_t t = 0; t < 4000; t += kPollMs) {
    const bool power = (t >= 500 && t < 1500) || (t >= 2000 && t < 2250);
    const bool near = (t >= 520 && t < 750) || (t >= 950 && t < 1200) || (t >= 2020 && t < 2250);
    r.sample(uint8_t((power ? kKeyPower : 0) | (near ? kKeyNearVolume : 0)), t);
  }
  CHECK(r.screenshots.size() == 2 && r.reports.empty() && r.asks.empty());
  // In the dark the power key is the power key.
  r = run({1060, 1260}, {1000, 1260}, {0, 0}, [](KeyRun &k) { k.lit = false; });
  CHECK(r.screenshots.empty() && r.asks.size() == 1 && (r.reports == Reports{{1000 + kLate, kKeyNearVolume}, {1260 + kLate, 0}}));
  // Without Sm8750Policy both go to macOS as they are.
  r = run({1060, 1260}, {1000, 1260}, {0, 0}, [](KeyRun &k) { k.policyThere = false; });
  CHECK(r.screenshots.empty() && (r.reports == Reports{{1000 + kLate, kKeyNearVolume}, {1060 + kLate, kScreenshotKeys}, {1260 + kLate, 0}}));
  // A system sleep forgets a chord, and a key that waits for one.
  for (uint8_t keys : {kScreenshotKeys, kKeyNearVolume}) {
    r = KeyRun();
    for (uint64_t t = 0; t < 2000; t += kPollMs) {
      if (t == 1100) r.d = Debounce(), r.c.reset(), r.k.reset();
      r.sample(t >= 1000 && t < 1100 ? keys : 0, t);
    }
    CHECK(r.screenshots.empty() && r.reports.empty() && r.asks.empty());
  }
}

static void testPowerKey()
{
  {   // no Sm8750Policy: reported as it happens (as before), nobody asked
    KeyRun r;
    r.policyThere = false;
    r.press(1000, 300, 3000);
    CHECK(r.asks.empty());
    CHECK(r.reports.size() == 2 && r.reports[0].second == kKeyPower && r.reports[1].second == 0);
    CHECK(r.reports[0].first >= 1000 + kDebounceMs && r.reports[0].first <= 1000 + kDebounceMs + kPollMs);
    CHECK(r.reports[1].first >= 1300 + kDebounceMs && r.reports[1].first <= 1300 + kDebounceMs + kPollMs);
  }
  {   // Sm8750Policy takes a short press: nothing reaches macOS; asked once, on the release, with the press's length
    KeyRun r;
    r.press(1000, 300, 3000);
    CHECK(r.reports.empty());
    CHECK(r.asks.size() == 1 && r.asks[0].heldMs >= 290 && r.asks[0].heldMs <= 310);
    CHECK(r.asks[0].at >= 1300 + kDebounceMs && r.asks[0].at <= 1300 + kDebounceMs + kPollMs);
    CHECK(r.k.shortPresses() == 1 && r.k.longPresses() == 0 && !r.k.reported());
  }
  {   // Sm8750Policy does not take it (level 1, no system sleep, powerkey=0): the Power usage down and up at the release
    KeyRun r;
    r.policyTakes = false;
    r.press(1000, 200, 3000);
    CHECK(r.asks.size() == 1);
    CHECK(r.reports.size() == 2 && r.reports[0].second == kKeyPower && r.reports[1].second == 0 && r.reports[0].first == r.asks[0].at &&
          r.reports[1].first == r.asks[0].at);
  }
  {   // a long press: down at 1.5 s, up at the release; Sm8750Policy is not asked
    KeyRun r;
    r.press(1000, 2500, 5000);
    CHECK(r.asks.empty());
    CHECK(r.reports.size() == 2 && r.reports[0].second == kKeyPower && r.reports[1].second == 0);
    const uint64_t pressed = r.reports[0].first - kLongPressMs;   // the debounced press
    CHECK(pressed >= 1000 + kDebounceMs && pressed <= 1000 + kDebounceMs + kPollMs);
    CHECK(r.reports[1].first >= 3500 + kDebounceMs && r.reports[1].first <= 3500 + kDebounceMs + kPollMs);
    CHECK(r.k.longPresses() == 1 && r.k.shortPresses() == 0);
  }
  {   // the threshold: 1490 ms debounced is short; a press seen down 1500 ms after its debounced start is long
    KeyRun s;
    s.press(1000, 1490, 4000);
    CHECK(s.asks.size() == 1 && s.asks[0].heldMs == 1490 && s.reports.empty());
    KeyRun l;
    l.press(1000, 1510, 4000);
    CHECK(l.asks.empty() && l.reports.size() == 2);
  }
  {   // the other keys pass while the power key is held back; a volume key held with it stays reported
    KeyRun r;
    for (uint64_t t = 0; t < 4000; t += kPollMs)
      r.sample(uint8_t((t >= 500 && t < 3000 ? kKeyVolumeUp : 0) | (t >= 1000 && t < 1400 ? kKeyPower : 0)), t);
    CHECK(r.asks.size() == 1);
    CHECK(r.reports.size() == 2 && r.reports[0].second == kKeyVolumeUp && r.reports[1].second == 0);
  }
  {   // the power key masked out of the report: never held back, never reported, never asked
    KeyRun r;
    r.mask = kKeyVolumeUp | kKeyVolumeDown;
    r.press(1000, 300, 3000);
    CHECK(r.asks.empty() && r.reports.empty());
  }
  {   // Sm8750Policy appears during a press that started reported: it stays reported until its release
    KeyRun r;
    r.policyThere = false;
    for (uint64_t t = 0; t < 3000; t += kPollMs) {
      if (t == 1100) r.policyThere = true;
      r.sample(t >= 1000 && t < 1500 ? kKeyPower : 0, t);
    }
    CHECK(r.asks.empty() && r.reports.size() == 2);
    r.press(3500, 200, 5000, 0, 3000);   // the next press is held back
    CHECK(r.asks.size() == 1 && r.reports.size() == 2);
  }
  {   // a system sleep during a long press (reported down): after the wake the filter and the key are reset; the key read up
      // gives the release at once; a key still down after the wake is reported only after it has been up once
    KeyRun r;
    r.press(1000, 3000, 2800);   // long press reported at ~2540 ms, still down at 2800
    CHECK(r.reports.size() == 1 && r.reports[0].second == kKeyPower);
    r.d = Debounce();
    r.k.reset();
    r.press(0, 0, 3200, 0, 2800);   // after the wake: up
    CHECK(r.reports.size() == 2 && r.reports[1].second == 0 && r.reports[1].first == 2800);
    KeyRun h;
    h.press(1000, 3000, 2800);
    h.d = Debounce();
    h.k.reset();
    for (uint64_t t = 2800; t < 5000; t += kPollMs) h.sample(kKeyPower, t);   // held through the wake: not reported, not asked
    CHECK(h.asks.empty() && h.reports.size() == 2 && h.reports[1].second == 0);
    for (uint64_t t = 5000; t < 6000; t += kPollMs) h.sample(0, t);
    CHECK(h.asks.empty() && h.reports.size() == 2);
    h.press(6000, 200, 7000, 0, 6000);   // the next real press goes to Sm8750Policy
    CHECK(h.asks.size() == 1);
  }
}

// A HID 1.11 short-item walk of the buttons descriptor: the input bits in order with their (page, usage).
static void testDescriptor()
{
  struct Field { uint32_t page, usage; bool constant; };
  std::vector<Field> bits;
  std::vector<uint32_t> usages;
  uint32_t page = 0, size = 0, count = 0, depth = 0, appPage = 0, appUsage = 0;
  const uint8_t *p = kButtonsDescriptor, *end = p + sizeof kButtonsDescriptor;
  while (p < end) {
    const uint8_t prefix = *p++;
    const unsigned n = (prefix & 3) == 3 ? 4 : prefix & 3;
    CHECK(p + n <= end);
    uint32_t value = 0;
    for (unsigned i = 0; i < n; ++i) value |= uint32_t(p[i]) << (8 * i);
    p += n;
    switch (prefix & 0xfc) {
    case 0x04: page = value; break;
    case 0x74: size = value; break;
    case 0x94: count = value; break;
    case 0x08: usages.push_back(value); break;
    case 0xa0:
      if (!depth) { appPage = page; appUsage = usages.empty() ? 0 : usages[0]; CHECK(value == 1); }
      ++depth;
      usages.clear();
      break;
    case 0xc0: CHECK(depth > 0); --depth; break;
    case 0x80:
      for (uint32_t i = 0; i < size * count; ++i)
        bits.push_back({page, (value & 1) || usages.empty() ? 0 : usages[i < usages.size() ? i : usages.size() - 1], (value & 1) != 0});
      usages.clear();
      break;
    case 0x14: case 0x24: break;   // logical minimum/maximum
    default: std::printf("FAIL: unexpected item %02x\n", prefix); ++failures;
    }
  }
  CHECK(depth == 0);
  CHECK(appPage == deviceInfo(Kind::buttons).usagePage && appUsage == deviceInfo(Kind::buttons).usage);
  CHECK(bits.size() == 8 * kButtonsReportBytes);
  auto bitOf = [&](uint8_t key) { unsigned i = 0; while (!((key >> i) & 1)) ++i; return bits[i]; };
  CHECK(!bitOf(kKeyPower).constant && bitOf(kKeyPower).page == 0x0c && bitOf(kKeyPower).usage == 0x30);
  CHECK(!bitOf(kKeyVolumeUp).constant && bitOf(kKeyVolumeUp).usage == 0xe9);
  CHECK(!bitOf(kKeyVolumeDown).constant && bitOf(kKeyVolumeDown).usage == 0xea);
  for (unsigned i = 3; i < bits.size(); ++i) CHECK(bits[i].constant);
  CHECK(deviceInfo(Kind::buttons).descriptor == kButtonsDescriptor && deviceInfo(Kind::buttons).descriptorBytes == sizeof kButtonsDescriptor);
}

int main()
{
  testSpmi();
  testDecode();
  testDebounce();
  testWaits();
  testVolumeRotation();
  testKeyCombo();
  testPowerKey();
  testDescriptor();
  if (failures) {
    std::printf("buttons_host: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("buttons_host: all passed\n");
  return 0;
}
