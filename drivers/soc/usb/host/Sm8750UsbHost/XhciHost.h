// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DWC3 from its device role to host mode and back, and the xHCI's capability words and stop. Portable (host tests in
// tests/xhcihost_host.cpp against a register model of the core, the glue and the xHCI): every access goes through the Hal.
// The specification is behaviour only: Linux drivers/usb/dwc3/{core.c,drd.c,host.c,dwc3-qcom.c} and drivers/usb/host/xhci*.c
// (GPL-2.0, read, nothing copied) and the xHCI 1.2 specification's programming model; names and code are ours.
//
// The Hal (the kext's KernelHal, the tests' model):
//   uint32_t rd(uint64_t pa); void wr(uint64_t pa, uint32_t v)   32-bit MMIO; the kernel's wr is followed by a dsb
//   void delayUs(uint32_t us); void sleepMs(uint32_t ms)
//   bool glueClocked()     the USB30 GDSC and its four branch clocks (master, sleep, cfg_noc AXI, aggre AXI) re-read, all on: the
//                          gate of every QSCRATCH store (Ubuntu's K:7dffd78b342d: a VBUS-override store with the glue clocks off
//                          reset the SoC) and of the whole switch
//
// Rules this file keeps (and the tests check): nothing is stored unless glueClocked() read true first; a QSCRATCH store only right
// after glueClocked() read true again; no xHCI register is stored before GCTL.PRTCAPDIR reads host; HCRST only while halted.
#pragma once
#include <stdint.h>
#include "UsbHostHw.h"

namespace sm8750usbhost {

// ------------------------------------------------------------------------------------------------------------- helpers
// Poll pa until (value & mask) == want, every stepUs, for at most timeoutUs; *waited gets the time spent. True when it matched.
template <class Hal> bool waitBits(Hal &h, uint64_t pa, uint32_t mask, uint32_t want, uint32_t timeoutUs, uint32_t stepUs, uint32_t *waited)
{
  uint32_t t = 0;
  for (;;) {
    if ((h.rd(pa) & mask) == want) {
      if (waited) *waited = t;
      return true;
    }
    if (t >= timeoutUs) break;
    if (stepUs >= 1000) h.sleepMs(stepUs / 1000);
    else h.delayUs(stepUs);
    t += stepUs;
  }
  if (waited) *waited = t;
  return false;
}
inline bool gdscOn(uint32_t v) { return (v & sm8750hw::kGdscPwrOn) != 0; }
inline bool branchOn(uint32_t v) { return (v & sm8750hw::kCbcrClkOff) == 0; }
inline uint32_t prtcap(uint32_t gctl) { return (gctl & kGctlPrtcapMask) >> kGctlPrtcapShift; }
// The UTMI clock stands in for the PIPE clock: high speed only, no SuperSpeed PHY needed.
constexpr uint32_t kUtmiAsPipe = sm8750hw::kQsPipeUtmiClkSel | sm8750hw::kQsPipe3PhystatusSw;
inline bool utmiAsPipeBits(uint32_t general) { return (general & kUtmiAsPipe) == kUtmiAsPipe; }

// ---------------------------------------------------------------------------------------------- DWC3: device -> host -> device
inline bool needsGctlSoftReset(uint32_t gsnpsid, uint32_t gversion)
{
  const uint32_t ip = gsnpsid >> 16;
  return ip == kIpDwc3 || (ip == kIpDwc31 && gversion < kDwc31Version190a);
}
// GCTL.DSBLCLKGTNG while the core is a host: Linux's rule for DWC_usb31 2.00a (STAR 4846132, UsbHostHw.h).
inline bool needsClockGatingOff(uint32_t gsnpsid, uint32_t gversion)
{
  return gsnpsid >> 16 == kIpDwc31 && gversion == kDwc31Version200a;
}
inline bool knownIp(uint32_t gsnpsid)
{
  const uint32_t ip = gsnpsid >> 16;
  return ip == kIpDwc3 || ip == kIpDwc31 || ip == kIpDwc32;
}

struct CoreWords {
  uint32_t gctl = 0, gsts = 0, guctl1 = 0, gusb2 = 0, gusb3 = 0, gevntsiz = 0, dctl = 0, dsts = 0, qsGeneral = 0, qsHs = 0, qsSs = 0;
};
template <class Hal> CoreWords readCoreWords(Hal &h)
{
  using namespace sm8750hw;
  CoreWords w;
  w.gctl = h.rd(kDwc3 + kGctl);
  w.gsts = h.rd(kDwc3 + kGsts);
  w.guctl1 = h.rd(kDwc3 + kGuctl1);
  w.gusb2 = h.rd(kDwc3 + kGusb2PhyCfg);
  w.gusb3 = h.rd(kDwc3 + kGusb3PipeCtl);
  w.gevntsiz = h.rd(kDwc3 + kGevntSiz);
  w.dctl = h.rd(kDwc3 + kDctl);
  w.dsts = h.rd(kDwc3 + kDsts);
  w.qsGeneral = h.rd(kQscratch + kQsGeneralCfg);
  w.qsHs = h.rd(kQscratch + kQsHsPhyCtrl);
  w.qsSs = h.rd(kQscratch + kQsSsPhyCtrl);
  return w;
}
constexpr uint32_t kOverrideHs = sm8750hw::kQsUtmiOtgVbusValid | sm8750hw::kQsSwSessvldSel, kOverrideSs = sm8750hw::kQsLane0PwrPresent;

struct SwitchResult {
  bool ok = false;
  const char *why = "";
  uint32_t gsnpsid = 0, gversion = 0;
  CoreWords found, now;
  bool wasRunning = false, devHalted = false, csftrst = false, gctlReset = false, overrideCleared = false, hostMode = false, clockGatingOff = false;   // clockGatingOff: GCTL.DSBLCLKGTNG set by the switch (it was found clear)
  uint32_t haltUs = 0, csftrstUs = 0, curmodUs = 0;
  unsigned stores = 0, glueStores = 0;
};

// A QSCRATCH store behind its gate: the clocks re-read on right before it, or nothing is stored.
template <class Hal> bool glueStore(Hal &h, uint32_t off, uint32_t v, unsigned &stores, unsigned &glueStores)
{
  if (!h.glueClocked()) return false;
  h.wr(sm8750hw::kQscratch + off, v);
  ++stores;
  ++glueStores;
  return true;
}
template <class Hal> bool glueModify(Hal &h, uint32_t off, uint32_t clear, uint32_t set, unsigned &stores, unsigned &glueStores)
{
  if (!h.glueClocked()) return false;
  const uint32_t next = (h.rd(sm8750hw::kQscratch + off) & ~clear) | set;
  return glueStore(h, off, next, stores, glueStores);
}
// The core's PIPE clock: the USB 3 PHY's, or the UTMI clock in its place (dwc3-qcom's sequence: the PIPE clock off, both selects, the
// PIPE clock on, 100 us each).
template <class Hal> bool selectPipeClock(Hal &h, bool usb3, unsigned &stores, unsigned &glueStores)
{
  using namespace sm8750hw;
  if (!h.glueClocked()) return false;
  const uint64_t cfg = kQscratch + kQsGeneralCfg;
  const uint32_t selects = usb3 ? 0 : kUtmiAsPipe;
  if ((h.rd(cfg) & (kUtmiAsPipe | kQsPipeUtmiClkDis)) == selects) return true;
  if (!glueModify(h, kQsGeneralCfg, 0, kQsPipeUtmiClkDis, stores, glueStores)) return false;
  h.delayUs(100);
  if (!glueModify(h, kQsGeneralCfg, kUtmiAsPipe, selects, stores, glueStores)) return false;
  h.delayUs(100);
  if (!glueModify(h, kQsGeneralCfg, kQsPipeUtmiClkDis, 0, stores, glueStores)) return false;
  return true;
}

// Device (the firmware's, or Sm8750Dwc3's before a timed hand-off) -> host. Order: the device controller stopped and its event
// interrupt masked; the glue (VBUS/session override off: the host role; the PIPE clock, from the USB 3 PHY when it runs, before the
// soft reset, which needs it); the device-side soft reset (DCTL.CSFTRST, as Linux's core init from a non-host role); GCTL.CORESOFTRESET
// by Linux's rule; the PHY suspend bits off; PRTCAPDIR = host (with the clock gating off on DWC_usb31 2.00a) and
// RESUME_OPMODE_HS_HOST; GSTS.CURMOD read back as host.
template <class Hal> SwitchResult hostSwitch(Hal &h, bool usb3)
{
  using namespace sm8750hw;
  SwitchResult r;
  auto rd = [&](uint32_t off) { return h.rd(kDwc3 + off); };
  auto wr = [&](uint32_t off, uint32_t v) {
    h.wr(kDwc3 + off, v);
    ++r.stores;
  };
  if (!h.glueClocked()) {
    r.why = "the core is not powered/clocked: nothing written";
    return r;
  }
  r.gsnpsid = rd(kGsnpsid);
  r.gversion = rd(kGversion);
  if (!knownIp(r.gsnpsid)) {
    r.why = "GSNPSID is not a DWC_usb3x core's: nothing written";
    return r;
  }
  r.found = readCoreWords(h);
  const uint32_t mode = prtcap(r.found.gctl);
  if (mode != kPrtcapHost) {
    wr(kGevntSiz, r.found.gevntsiz | kGevntSizIntMask);
    const uint32_t dctl = r.found.dctl & ~kDctlUlstChngReqMask;
    r.wasRunning = (dctl & kDctlRunStop) != 0;
    if (r.wasRunning) {
      wr(kDctl, dctl & ~kDctlRunStop);
      r.devHalted = waitBits(h, kDwc3 + kDsts, kDstsDevCtrlHlt, kDstsDevCtrlHlt, 100000, 100, &r.haltUs);   // Linux goes on regardless
    } else {
      r.devHalted = (rd(kDsts) & kDstsDevCtrlHlt) != 0;
    }
  }
  if (mode != kPrtcapHost && !r.devHalted) {
    r.why = "device halt unconfirmed: host switch refused";
    r.now = readCoreWords(h);
    return r;
  }
  if ((r.found.qsHs & kOverrideHs) || (r.found.qsSs & kOverrideSs)) {
    if (!glueModify(h, kQsSsPhyCtrl, kOverrideSs, 0, r.stores, r.glueStores) ||
        !glueModify(h, kQsHsPhyCtrl, kOverrideHs, 0, r.stores, r.glueStores)) {
      r.why = "the glue clocks read off before a QSCRATCH store: not written (K:7dffd78b342d)";
      return r;
    }
    r.overrideCleared = true;
  }
  if (!selectPipeClock(h, usb3, r.stores, r.glueStores)) {
    r.why = "the glue clocks read off before a QSCRATCH store: not written (K:7dffd78b342d)";
    return r;
  }
  if (mode != kPrtcapHost) {
    wr(kDctl, (rd(kDctl) & ~(kDctlRunStop | kDctlUlstChngReqMask)) | kDctlCsftrst);
    r.csftrst = waitBits(h, kDwc3 + kDctl, kDctlCsftrst, 0, 250000, 1000, &r.csftrstUs);
    if (!r.csftrst) {
      r.why = "DCTL.CSFTRST did not clear within 250 ms (no PIPE clock?)";
      r.now = readCoreWords(h);
      return r;
    }
    h.sleepMs(50);   // the PHY-domain synchronisation DWC_usb31 1.80a and before need after the soft reset; harmless later
  }
  if (mode != kPrtcapHost && needsGctlSoftReset(r.gsnpsid, r.gversion)) {
    wr(kGctl, rd(kGctl) | kGctlCoreSoftReset);
    h.sleepMs(100);
    wr(kGctl, rd(kGctl) & ~kGctlCoreSoftReset);
    r.gctlReset = true;
  }
  wr(kGusb2PhyCfg, rd(kGusb2PhyCfg) & ~(kGusb2PhySusphy | kGusb2PhyEnblslpm));
  wr(kGusb3PipeCtl, rd(kGusb3PipeCtl) & ~(kGusb3PipeSusphy | kGusb3PipeUxExitPx));   // dwc3_ss_phy_setup
  const uint32_t gating = needsClockGatingOff(r.gsnpsid, r.gversion) ? kGctlDsblClkGtng : 0;
  r.clockGatingOff = gating && !(rd(kGctl) & kGctlDsblClkGtng);
  wr(kGctl, (rd(kGctl) & ~kGctlPrtcapMask) | kPrtcapHost << kGctlPrtcapShift | gating);
  wr(kGuctl1, rd(kGuctl1) | kGuctl1ResumeOpmodeHsHost);
  r.hostMode = waitBits(h, kDwc3 + kGsts, kGstsCurmodMask, 1, 10000, 100, &r.curmodUs);
  r.now = readCoreWords(h);
  if (prtcap(r.now.gctl) != kPrtcapHost) {
    r.why = "GCTL.PRTCAPDIR does not read host";
    return r;
  }
  if (!r.hostMode) {
    r.why = "GSTS.CURMOD does not read host within 10 ms";
    return r;
  }
  r.ok = true;
  return r;
}

struct BackResult {
  bool ok = false;
  const char *why = "";
  bool gctlReset = false, overrideRestored = false;
  CoreWords now;
  unsigned stores = 0, glueStores = 0;
};
// Host -> device, the xHCI halted first (xhciStop): GCTL.CORESOFTRESET by Linux's rule, PRTCAPDIR = device, the PHY and GUCTL words,
// the clock gating and the VBUS/session override as the switch found them (the glue store behind its gate). First the UTMI clock as the
// PIPE clock, Sm8750Dwc3's choice too: the USB 3 PHY may stop after this, and the core's registers read 0 without either.
// Sm8750Dwc3's takeover then resets and programs the device side itself.
template <class Hal> BackResult backToDevice(Hal &h, const SwitchResult &sw)
{
  using namespace sm8750hw;
  BackResult b;
  auto rd = [&](uint32_t off) { return h.rd(kDwc3 + off); };
  auto wr = [&](uint32_t off, uint32_t v) {
    h.wr(kDwc3 + off, v);
    ++b.stores;
  };
  if (!h.glueClocked()) {
    b.why = "the core is not powered/clocked: nothing written";
    return b;
  }
  if (!selectPipeClock(h, false, b.stores, b.glueStores)) {
    b.why = "the glue clocks read off before a QSCRATCH store: not written (K:7dffd78b342d)";
    return b;
  }
  if (needsGctlSoftReset(sw.gsnpsid, sw.gversion)) {
    wr(kGctl, rd(kGctl) | kGctlCoreSoftReset);
    h.sleepMs(100);
    wr(kGctl, rd(kGctl) & ~kGctlCoreSoftReset);
    b.gctlReset = true;
  }
  const uint32_t back = prtcap(sw.found.gctl) == kPrtcapHost ? kPrtcapDevice : prtcap(sw.found.gctl);
  wr(kGctl, (rd(kGctl) & ~kGctlPrtcapMask) | back << kGctlPrtcapShift);
  wr(kGusb2PhyCfg, sw.found.gusb2);
  wr(kGusb3PipeCtl, sw.found.gusb3);
  wr(kGuctl1, sw.found.guctl1);
  if (sw.clockGatingOff) wr(kGctl, rd(kGctl) & ~kGctlDsblClkGtng);   // as found, once the core no longer reads host
  if (sw.overrideCleared) {
    if (!glueModify(h, kQsSsPhyCtrl, 0, sw.found.qsSs & kOverrideSs, b.stores, b.glueStores) ||
        !glueModify(h, kQsHsPhyCtrl, 0, sw.found.qsHs & kOverrideHs, b.stores, b.glueStores)) {
      b.why = "the glue clocks read off before a QSCRATCH store: the override is not restored (K:7dffd78b342d)";
      return b;
    }
    b.overrideRestored = true;
  }
  b.now = readCoreWords(h);
  b.ok = prtcap(b.now.gctl) == back;
  if (!b.ok) b.why = "GCTL.PRTCAPDIR does not read the device role";
  return b;
}

// ------------------------------------------------------------------------------------------------------------------ the xHCI
struct Xhci {
  bool sane = false;
  uint32_t cap[8] = {};
  uint32_t capLength = 0, hciVersion = 0, maxPorts = 0, dbOff = 0, rtsOff = 0;
  bool ppc = false;   // port power control: a root port has power only when PORTSC.PP says so
};
// The capability words are checked before an offset in them is followed (a window full of zeroes or ones is not an xHCI).
template <class Hal> Xhci readCaps(Hal &h)
{
  Xhci x;
  for (unsigned i = 0; i < 8; ++i) x.cap[i] = h.rd(kXhci + 4 * i);
  x.capLength = x.cap[0] & 0xffu;
  x.hciVersion = x.cap[0] >> 16;
  x.maxPorts = x.cap[1] >> 24;
  x.ppc = (x.cap[4] >> 3) & 1u;
  x.dbOff = x.cap[5] & ~3u;
  x.rtsOff = x.cap[6] & ~0x1fu;
  x.sane = x.capLength >= 0x20 && !(x.capLength & 3) && x.hciVersion >= 0x0090 && x.hciVersion <= 0x0120 && x.maxPorts >= 1 &&
           x.maxPorts <= 16 && x.dbOff && x.dbOff < kXhciBytes && x.rtsOff && x.rtsOff < kXhciBytes;
  return x;
}
inline uint64_t opAt(const Xhci &x) { return kXhci + x.capLength; }
inline uint64_t portscAt(const Xhci &x, unsigned port /* 1-based */) { return opAt(x) + kOpPortBase + kOpPortStride * (port - 1); }

struct StopResult {
  bool ok = false;
  const char *why = "";
  uint32_t usbsts = 0;
};
// RS = 0, HCHalted, then HCRST: the controller forgets the rings.
template <class Hal> StopResult xhciStop(Hal &h, const Xhci &x)
{
  StopResult s;
  const uint64_t op = opAt(x);
  h.wr(op + kOpUsbCmd, h.rd(op + kOpUsbCmd) & ~(kUsbCmdRun | kUsbCmdInte));
  if (!waitBits(h, op + kOpUsbSts, kUsbStsHalted, kUsbStsHalted, 100000, 100, nullptr)) {
    s.why = "the controller does not halt within 100 ms";
    s.usbsts = h.rd(op + kOpUsbSts);
    return s;
  }
  h.wr(op + kOpUsbCmd, kUsbCmdHcrst);
  h.delayUs(1000);
  if (!waitBits(h, op + kOpUsbCmd, kUsbCmdHcrst, 0, 1000000, 1000, nullptr)) {
    s.why = "USBCMD.HCRST does not clear within 1 s";
    s.usbsts = h.rd(op + kOpUsbSts);
    return s;
  }
  s.usbsts = h.rd(op + kOpUsbSts);
  s.ok = true;
  return s;
}

}  // namespace sm8750usbhost
