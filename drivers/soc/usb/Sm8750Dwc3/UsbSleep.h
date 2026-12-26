// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Dwc3 across a system sleep (docs/power.md 4, Sm8750PowerContract.h): what setPowerState(off) and (on) do to the gadget, and
// the guard that keeps every QSCRATCH write (the VBUS/session override, the UTMI clock select) away from a glue that may be
// unclocked. Ubuntu's K:7dffd78b342d: a VBUS-override write that ran while the DWC3 glue's clocks were off during s2idle never
// completed and the SoC reset; the fix records the override while suspended and applies it once the glue is back. Portable
// (tests/usb_sleep_host.cpp); the USB thread carries the steps out, setPowerState waits for off.
//
//   off, the takeover done: a soft disconnect (RUN_STOP off: the Mac sees a detach; a cable plugged in while suspended is not
//     enumerated half-way), the endpoints and the address forgotten, the interrupt off; the thread stops touching the core.
//   off before the takeover finished (sm8750-usb-delay): nothing to do; the takeover waits for the wake.
//   on: the glue's clocks are read first (GCC: the GDSC on, the master and AXI branches running). Off: the core is not touched
//     again this boot (stuck; logged). On: the events drained, the device side set up again, RUN_STOP on (the Mac enumerates
//     afresh), and the QSCRATCH writes recorded while asleep applied, the last value per register, in the order first asked.
//   QSCRATCH: a write goes to the glue only while awake with the glue clocked; otherwise it is recorded.
#pragma once
#include <stdint.h>
#include "Sm8750UsbHw.h"

namespace sm8750usb {

enum class SleepState : uint8_t { awake, early, quiesced, stuck };
constexpr const char *sleepStateName(SleepState s)
{
  return s == SleepState::awake ? "awake" : s == SleepState::early ? "asleep before the takeover"
         : s == SleepState::quiesced ? "asleep, disconnected" : "stuck (the glue was unclocked at the wake)";
}

enum class SleepAction : uint8_t { none, off, on };

// Desired-state handshake between setPowerState() and the USB thread so a
// timed-out off followed by an on while still awake cancels the stale off.
class SleepRequest {
 public:
  uint32_t requestOff()
  {
    wantAwake_ = false;
    pending_ = SleepAction::off;
    return ++seq_;
  }
  bool requestOn(SleepState state)
  {
    wantAwake_ = true;
    if (state == SleepState::awake) {
      if (pending_ == SleepAction::off) complete(seq_);   // unblock any waiting kOff immediately
      pending_ = SleepAction::none;
      ++seq_;
      return false;
    }
    pending_ = SleepAction::on;
    ++seq_;
    return true;
  }
  void clearPending() { pending_ = SleepAction::none; }
  void cancelOn()
  {
    wantAwake_ = false;
    if (pending_ == SleepAction::on) pending_ = SleepAction::none;
  }
  SleepAction take(SleepState state, uint32_t *seq)
  {
    const SleepAction act = pending_;
    pending_ = SleepAction::none;
    if (seq) *seq = seq_;
    if (act == SleepAction::off && (wantAwake_ || state != SleepState::awake)) return SleepAction::none;
    if (act == SleepAction::on && (!wantAwake_ || state == SleepState::awake)) return SleepAction::none;
    return act;
  }
  void complete(uint32_t seq) { done_ = seq; }
  uint32_t done() const { return done_; }
  bool wantAwake() const { return wantAwake_; }
  bool canReleaseHandoff(SleepState state) const { return wantAwake_ && state == SleepState::awake; }

 private:
  SleepAction pending_ = SleepAction::none;
  bool wantAwake_ = true;
  uint32_t seq_ = 0, done_ = 0;
};

struct SleepOn {
  bool touch = false;       // the core may be touched again
  bool reconnect = false;   // drain, the device side again, RUN_STOP on
  bool replay = false;      // apply the QSCRATCH writes recorded while asleep
};

class UsbSleep {
 public:
  static constexpr unsigned kRecorded = 4;
  // setPowerState(off). running: the takeover is done. True: the soft disconnect is due. A second off before an on does nothing.
  bool off(bool running)
  {
    if (state_ != SleepState::awake) return false;
    ++sleeps_;
    state_ = running ? SleepState::quiesced : SleepState::early;
    return running;
  }

  // setPowerState(on). clocked: the glue's clocks read on just now. An on without an off (the power tree's first) does nothing.
  SleepOn on(bool clocked)
  {
    SleepOn o;
    if (state_ == SleepState::awake || state_ == SleepState::stuck) return o;
    ++wakes_;
    if (!clocked && state_ != SleepState::early) {
      state_ = SleepState::stuck;
      return o;
    }
    const bool quiesced = state_ == SleepState::quiesced;
    state_ = SleepState::awake;
    o.touch = true;
    o.reconnect = quiesced;
    o.replay = count_ != 0 && clocked;
    return o;
  }

  // May this QSCRATCH write go to the glue now? Only awake with the glue clocked; else it is recorded (the last value per
  // register) for on() to replay.
  bool qscratchWrite(uint32_t offset, uint32_t value, bool clocked)
  {
    if (state_ == SleepState::awake && clocked) return true;
    ++deferred_;
    for (unsigned i = 0; i < count_; ++i)
      if (offset_[i] == offset) {
        value_[i] = value;
        return false;
      }
    if (count_ < kRecorded) {
      offset_[count_] = offset;
      value_[count_] = value;
      ++count_;
    } else {
      ++lost_;
    }
    return false;
  }
  // A failed hardware restore stays quiesced. A later PM wake can restore it;
  // there is no timer retry and no permanent stuck state after a transient failure.
  void restoreFailed() { state_ = SleepState::quiesced; }
  unsigned recorded() const { return count_; }
  uint32_t recordedOffset(unsigned i) const { return i < count_ ? offset_[i] : 0; }
  uint32_t recordedValue(unsigned i) const { return i < count_ ? value_[i] : 0; }
  void replayed() { count_ = 0; }

  SleepState state() const { return state_; }
  // The USB thread may touch the core.
  bool coreUsable() const { return state_ == SleepState::awake; }
  // The takeover may start (not asleep).
  bool takeoverMayRun() const { return state_ == SleepState::awake; }
  uint32_t sleeps() const { return sleeps_; }
  uint32_t wakes() const { return wakes_; }
  uint32_t deferred() const { return deferred_; }
  uint32_t lost() const { return lost_; }

 private:
  SleepState state_ = SleepState::awake;
  uint32_t offset_[kRecorded] = {}, value_[kRecorded] = {};
  unsigned count_ = 0;
  uint32_t sleeps_ = 0, wakes_ = 0, deferred_ = 0, lost_ = 0;
};

// SM8750 USB30/PHY GCC branches in suspend order (wake reverses) per Linux drivers/clk/qcom/gcc-sm8750.c
// and clk-branch.c (clk_branch_wait): kHalt polls CLK_OFF; kSkip (phy_pipe) and kVoted disable (aggre/cfg_noc
// AXI, BRANCH_HALT_VOTED + hwcg_bit=1) wait 10 us without polling CLK_OFF == 1.
constexpr uint32_t kCbcrHwCtl = 1u << 1;
enum class HaltCheck : uint8_t { kHalt, kSkip, kVoted };
struct SleepBranch { uint32_t offset; HaltCheck halt; };
constexpr SleepBranch kSleepBranches[] = {
  {sm8750hw::kGccUsb30Master, HaltCheck::kHalt},   {sm8750hw::kGccUsb30MockUtmi, HaltCheck::kHalt},
  {sm8750hw::kGccUsb30Sleep, HaltCheck::kHalt},    {sm8750hw::kGccUsb3PhyPipe, HaltCheck::kSkip},
  {sm8750hw::kGccUsb3PhyAux, HaltCheck::kHalt},    {sm8750hw::kGccUsb3PhyComAux, HaltCheck::kHalt},
  {sm8750hw::kGccAggreUsb3Axi, HaltCheck::kVoted}, {sm8750hw::kGccCfgNocUsb3Axi, HaltCheck::kVoted},
};
constexpr unsigned kSleepBranchCount = sizeof kSleepBranches / sizeof kSleepBranches[0];
// Both GDSCs carry PWRSTS_RET_ON | RETAIN_FF_ENABLE in Linux drivers/clk/qcom/gcc-sm8750.c.
constexpr uint32_t kSleepGdscs[] = {sm8750hw::kGccUsb30Gdsc, sm8750hw::kGccUsb3PhyGdsc};
constexpr unsigned kSleepGdscCount = sizeof kSleepGdscs / sizeof kSleepGdscs[0];
// Polling bounds per Linux drivers/clk/qcom/clk-branch.c (clk_branch2_wait) and gdsc.c (gdsc_poll_status).
constexpr unsigned kSleepBranchPollUs = 1000, kSleepGdscPollUs = 10000, kSleepPollStepUs = 10;

struct SleepPowerResult {
  bool clocksOff = false, gdscCollapsed = false, rolledBack = false;
  uint8_t branchesGated = 0, gdscsCollapsed = 0;
  bool ok() const { return clocksOff && gdscCollapsed; }
};
struct SleepWakeResult {
  bool gdscOn = false, clocksOn = false, usb30WasCollapsed = false;
  uint8_t branchesEnabled = 0;
  bool ok() const { return gdscOn && clocksOn; }
};

// Bounded GCC status poll per Linux drivers/clk/qcom/clk-branch.c and drivers/clk/qcom/gdsc.c.
template <class H> bool waitSleepGcc(H &h, uint32_t off, uint32_t mask, uint32_t want, unsigned limitUs)
{
  for (unsigned t = 0; t < limitUs; t += kSleepPollStepUs) {
    if ((h.gcc(off) & mask) == want) return true;
    h.udelay(kSleepPollStepUs);
  }
  return (h.gcc(off) & mask) == want;
}

// Both USB GDSCs carry POLL_CFG_GDSCR in Linux drivers/clk/qcom/gcc-sm8750.c (gdsc.c gdsc_poll_status).
template <class H> bool gdscIsOn(H &h, uint32_t gdsc)
{
  return (h.gcc(gdsc + sm8750hw::kGdscCfgOff) & sm8750hw::kGdscPowerUpComplete) != 0;
}
template <class H> bool waitGdscState(H &h, uint32_t gdsc, bool wantOn)
{
  using namespace sm8750hw;
  return waitSleepGcc(h, gdsc + kGdscCfgOff, kGdscPowerUpComplete, wantOn ? kGdscPowerUpComplete : 0u, kSleepGdscPollUs);
}
template <class H> void uncollapseGdsc(H &h, uint32_t gdsc)
{
  using namespace sm8750hw;
  const uint32_t g = h.gcc(gdsc);
  if (gdsc == kGccUsb30Gdsc) h.gccWrite(gdsc, (g & ~(kGdscSwCollapse | kGdscWaitMask)) | kGdscWaits | kGdscRetainFf);
  else h.gccWrite(gdsc, (g & ~kGdscSwCollapse) | kGdscRetainFf);
}
template <class H> void rollbackBranches(H &h, uint32_t gatedMask)
{
  using namespace sm8750hw;
  for (unsigned j = kSleepBranchCount; j-- > 0;) {
    if (!(gatedMask & (1u << j))) continue;
    const SleepBranch &b = kSleepBranches[j];
    const uint32_t v = h.gcc(b.offset);
    h.gccWrite(b.offset, v | kCbcrClkEnable);
    if (b.halt == HaltCheck::kHalt || (b.halt == HaltCheck::kVoted && !(v & kCbcrHwCtl)))
      (void)waitSleepGcc(h, b.offset, kCbcrClkOff, 0, kSleepBranchPollUs);
    else h.udelay(kSleepPollStepUs);
  }
}

// Gate the 8 USB30/PHY GCC clocks (including aggre_usb3_prim_axi on aggre1_noc -> SN2 -> SN0),
// preserve RETAIN_FF_ENABLE without SW_COLLAPSE on both PWRSTS_RET_ON GDSCs per Linux
// drivers/clk/qcom/gcc-sm8750.c (gcc_usb30_prim_gdsc, gcc_usb3_phy_gdsc) and gdsc.c (gdsc_disable),
// and clear TCSR USB2/USB3 clkref enables after DWC3 halt.
template <class H> SleepPowerResult sleepPowerDown(H &h)
{
  using namespace sm8750hw;
  SleepPowerResult res;
  uint32_t gatedMask = 0;
  for (unsigned i = 0; i < kSleepBranchCount; ++i) {
    const SleepBranch &b = kSleepBranches[i];
    const uint32_t v = h.gcc(b.offset);
    if (v & kCbcrClkEnable) { h.gccWrite(b.offset, v & ~kCbcrClkEnable); gatedMask |= 1u << i; ++res.branchesGated; }
    if (b.halt == HaltCheck::kHalt) {
      if (!waitSleepGcc(h, b.offset, kCbcrClkOff, kCbcrClkOff, kSleepBranchPollUs)) {
        rollbackBranches(h, gatedMask); res.rolledBack = true; return res;
      }
    } else h.udelay(kSleepPollStepUs);   // clk-branch.c: BRANCH_HALT_SKIP / BRANCH_HALT_VOTED disable -> 10 us
  }
  res.clocksOff = true;
  // PWRSTS_RET_ON: hardware enters retention when CX collapses; do not set SW_COLLAPSE (Linux gdsc.c:383).
  for (unsigned i = 0; i < kSleepGdscCount; ++i) {
    const uint32_t gdsc = kSleepGdscs[i], g = h.gcc(gdsc);
    if (!(g & kGdscRetainFf)) h.gccWrite(gdsc, (g & ~kGdscSwCollapse) | kGdscRetainFf);
  }
  res.gdscCollapsed = true;
  if (const uint32_t u2 = h.tcsrUsb2(); u2 & 1u) h.tcsrUsb2Write(u2 & ~1u);
  if (const uint32_t u3 = h.tcsrUsb3(); u3 & 1u) h.tcsrUsb3Write(u3 & ~1u);
  return res;
}

// Re-enable TCSR USB2/USB3 clkrefs, un-collapse both GDSCs, and re-enable the 8 GCC clocks in reverse order.
template <class H> SleepWakeResult sleepPowerUp(H &h)
{
  using namespace sm8750hw;
  SleepWakeResult res;
  if (const uint32_t u2 = h.tcsrUsb2(); !(u2 & 1u)) h.tcsrUsb2Write(u2 | 1u);
  if (const uint32_t u3 = h.tcsrUsb3(); !(u3 & 1u)) h.tcsrUsb3Write(u3 | 1u);
  if (!gdscIsOn(h, kGccUsb3PhyGdsc) || (h.gcc(kGccUsb3PhyGdsc) & kGdscSwCollapse)) uncollapseGdsc(h, kGccUsb3PhyGdsc);
  const bool phyOn = waitGdscState(h, kGccUsb3PhyGdsc, true);
  res.usb30WasCollapsed = !gdscIsOn(h, kGccUsb30Gdsc);
  if (res.usb30WasCollapsed || (h.gcc(kGccUsb30Gdsc) & kGdscSwCollapse)) uncollapseGdsc(h, kGccUsb30Gdsc);
  res.gdscOn = phyOn && waitGdscState(h, kGccUsb30Gdsc, true);
  if (!res.gdscOn) return res;
  res.clocksOn = true;
  for (unsigned i = kSleepBranchCount; i-- > 0;) {
    const SleepBranch &b = kSleepBranches[i];
    const uint32_t v = h.gcc(b.offset);
    const bool checkOn = b.halt == HaltCheck::kHalt || (b.halt == HaltCheck::kVoted && !(v & kCbcrHwCtl));
    if (!(v & kCbcrClkEnable) || (checkOn && (v & kCbcrClkOff))) {
      h.gccWrite(b.offset, v | kCbcrClkEnable);
      ++res.branchesEnabled;
    }
    if (checkOn) { if (!waitSleepGcc(h, b.offset, kCbcrClkOff, 0, kSleepGdscPollUs)) res.clocksOn = false; }
    else h.udelay(kSleepPollStepUs);
  }
  return res;
}

}  // namespace sm8750usb
