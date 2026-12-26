// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of UsbSleep.h: what a system sleep's off and on do to Sm8750Dwc3's gadget (a soft disconnect; nothing before the
// takeover), the clock check at the wake (an
// unclocked glue is never touched again), and the QSCRATCH guard (no write while asleep or unclocked: recorded, the last value
// per register, replayed at the wake; K:7dffd78b342d's SoC reset).
//   c++ -std=c++20 -Wall -Wextra -Werror -I.. usb_sleep_host.cpp -o /tmp/usb_sleep_host && /tmp/usb_sleep_host
#include "UsbSleep.h"
#include "Sm8750UsbHw.h"
#include <cstdio>

using namespace sm8750usb;
static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static void testOffOn()
{
  {   // a soft disconnect, the thread off the core; a second off does nothing; on: reconnect
    UsbSleep s;
    const SleepOn first = s.on(true);   // the power tree's first on
    CHECK(!first.touch && s.state() == SleepState::awake && s.wakes() == 0);
    CHECK(s.off(true) && s.state() == SleepState::quiesced && !s.coreUsable() && !s.takeoverMayRun());
    CHECK(!s.off(true) && s.sleeps() == 1);
    const SleepOn on = s.on(true);
    CHECK(on.touch && on.reconnect && !on.replay && s.coreUsable() && s.wakes() == 1);
  }
  {   // asleep before the takeover finished: nothing to do; the takeover waits for the wake, then runs
    UsbSleep s;
    CHECK(!s.off(false) && s.state() == SleepState::early && !s.takeoverMayRun());
    const SleepOn on = s.on(false);   // the takeover checks the clocks itself
    CHECK(on.touch && !on.reconnect && s.takeoverMayRun());
  }
  {   // the glue unclocked at the wake: never touched again, whatever comes later
    UsbSleep s;
    s.off(true);
    const SleepOn on = s.on(false);
    CHECK(!on.touch && !on.reconnect && s.state() == SleepState::stuck && !s.coreUsable());
    CHECK(!s.off(true) && s.state() == SleepState::stuck);
    CHECK(!s.on(true).touch && s.state() == SleepState::stuck);
  }
  {   // A failed physical restore must suppress core access, but allow the next PM wake.
    UsbSleep s;
    s.off(true);
    s.on(false);
    s.restoreFailed();
    CHECK(!s.coreUsable() && !s.qscratchWrite(0x10, 1, true));
    const SleepOn next = s.on(true);
    CHECK(next.touch && next.reconnect && next.replay && s.coreUsable());
    s.restoreFailed();   // Clocks were on but PHY or controller initialization failed.
    CHECK(!s.coreUsable());
    CHECK(s.on(true).reconnect);
  }
  {   // many cycles alternate cleanly
    UsbSleep s;
    for (unsigned i = 0; i < 10; ++i) {
      CHECK(s.off(true));
      const SleepOn on = s.on(true);
      CHECK(on.touch && on.reconnect);
    }
    CHECK(s.sleeps() == 10 && s.wakes() == 10);
  }
}

static void testQscratch()
{
  using namespace sm8750hw;
  UsbSleep s;
  CHECK(s.qscratchWrite(kQsHsPhyCtrl, 0x1, true));            // awake and clocked: now
  CHECK(!s.qscratchWrite(kQsHsPhyCtrl, 0x2, false));          // awake, unclocked: recorded
  CHECK(s.recorded() == 1 && s.recordedValue(0) == 0x2);
  s.replayed();
  s.off(true);
  CHECK(!s.qscratchWrite(kQsSsPhyCtrl, 0x10, true));          // asleep: recorded even though clocked
  CHECK(!s.qscratchWrite(kQsHsPhyCtrl, 0x20, true));
  CHECK(!s.qscratchWrite(kQsSsPhyCtrl, 0x11, true));          // the last value per register, in the order first asked
  CHECK(s.recorded() == 2 && s.recordedOffset(0) == kQsSsPhyCtrl && s.recordedValue(0) == 0x11 && s.recordedOffset(1) == kQsHsPhyCtrl &&
        s.recordedValue(1) == 0x20);
  const SleepOn on = s.on(true);
  CHECK(on.touch && on.replay);
  s.replayed();
  CHECK(s.recorded() == 0 && s.qscratchWrite(kQsGeneralCfg, 0x3, true));
  // quiesced, then unclocked at the wake: recorded, never replayed
  s.off(true);
  CHECK(!s.qscratchWrite(kQsHsPhyCtrl, 0x5, true));
  const SleepOn stuck = s.on(false);
  CHECK(!stuck.replay && !stuck.touch && !s.qscratchWrite(kQsHsPhyCtrl, 0x6, true) && s.recorded() == 1);
  // more registers than kept: counted as lost
  UsbSleep m;
  m.off(true);
  for (uint32_t r = 0; r < UsbSleep::kRecorded + 2; ++r) m.qscratchWrite(0x100 + 4 * r, r, true);
  CHECK(m.recorded() == UsbSleep::kRecorded && m.lost() == 2 && m.deferred() == UsbSleep::kRecorded + 2);
}

static void testSleepRequest()
{
  UsbSleep s;
  SleepRequest r;
  // Timed-out off followed by on while still awake cancels stale off and completes waiter immediately.
  const uint32_t seq = r.requestOff();
  CHECK(seq == 1 && !r.wantAwake() && !r.canReleaseHandoff(s.state()));
  CHECK(!r.requestOn(s.state()));
  CHECK(r.done() == seq && r.wantAwake() && r.canReleaseHandoff(s.state()));
  CHECK(r.take(s.state(), nullptr) == SleepAction::none && s.state() == SleepState::awake);
  // Off consumed when thread runs before on; subsequent on wakes and restores.
  const uint32_t seq2 = r.requestOff();
  uint32_t got = 0;
  CHECK(r.take(s.state(), &got) == SleepAction::off && got == seq2);
  CHECK(s.off(true) && s.state() == SleepState::quiesced);
  r.complete(got);
  CHECK(r.done() == seq2);
  CHECK(r.requestOn(s.state()));
  CHECK(r.take(s.state(), nullptr) == SleepAction::on);
  CHECK(s.on(true).reconnect && s.state() == SleepState::awake && r.canReleaseHandoff(s.state()));
  // Off -> on -> off while quiesced cancels pending wake so hardware stays asleep.
  CHECK(r.requestOff() > 0 && r.take(SleepState::awake, nullptr) == SleepAction::off);
  CHECK(s.off(true) && s.state() == SleepState::quiesced);
  CHECK(r.requestOn(s.state()));
  r.cancelOn();
  CHECK(!r.wantAwake() && r.take(SleepState::quiesced, nullptr) == SleepAction::none);
  UsbSleep early;
  early.off(false);
  CHECK(r.requestOn(early.state()));
  r.clearPending();
  CHECK(r.take(SleepState::awake, nullptr) == SleepAction::none);
  // Stuck state cannot release hand-off and drops off action.
  UsbSleep stuck;
  stuck.off(true);
  stuck.on(false);
  CHECK(stuck.state() == SleepState::stuck && !r.canReleaseHandoff(stuck.state()));
  CHECK(r.requestOff() > 0 && r.take(stuck.state(), nullptr) == SleepAction::none);
}

int main()
{
  testOffOn();
  testQscratch();
  testSleepRequest();
  std::printf("usb_sleep_host: %s (%d failures)\n", failures ? "FAILED" : "ok", failures);
  return failures ? 1 : 0;
}
