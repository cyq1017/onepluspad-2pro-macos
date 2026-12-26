// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of XhciHost.h against a register model of the DWC3 core, its QSCRATCH glue, the GCC gates and the xHCI's run and reset bits:
//   - the gates: nothing stored with the core unclocked; no QSCRATCH store unless the glue clocks read on right before it (a clock
//     that drops mid-switch stops the switch before the glue store: K:7dffd78b342d); no xHCI store before PRTCAPDIR reads host;
//   - the switch order (device halted, glue, DCTL.CSFTRST, GCTL soft reset by Linux's rule, SUSPHY off, PRTCAPDIR host) and the way
//     back (PRTCAPDIR device, the PHY words and the VBUS/session override as found);
//   - the stop: HCRST only while halted; a controller that does not halt is reported.
#include "XhciHost.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace sm8750usbhost;
static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

namespace {

using namespace sm8750hw;

struct Model {
  // GCC gates
  bool gdsc = true, master = true, sleep = true, cfgNoc = true, aggre = true;
  int dropClockAfterStores = -1;   // the aggre clock goes off after this many stores (-1: never)
  // DWC3
  uint32_t gsnpsid = 0x33310000, gversion = 0x3230302a;   // DWC_usb31 2.00a: no GCTL soft reset by Linux's rule
  uint32_t gctl = kPrtcapDevice << kGctlPrtcapShift, gsts = 0, guctl1 = 0x00040000, gusb2 = kGusb2PhySusphy | kGusb2PhyEnblslpm | 0x1400,
           gusb3 = kGusb3PipeSusphy | 0x0100000, gevntsiz = 0x1000, dctl = kDctlRunStop, dsts = 0;
  int csftrstReads = 0, haltReads = 0;
  bool deviceCanHalt = true;
  bool pipeClock = true;   // false: DCTL.CSFTRST never clears (no PIPE clock)
  bool usb3Phy = false;    // it runs, and gives the PIPE clock when the UTMI clock is not in its place
  uint32_t qsGeneral = 0, qsHs = kQsUtmiOtgVbusValid | kQsSwSessvldSel | 0x10, qsSs = kQsLane0PwrPresent;
  // xHCI: running, as Apple's driver leaves it
  uint32_t cap[8] = {0x01100020, 0x02000140, 0x0, 0x0, 0x0220fe6d, 0x480, 0x440, 0x0};   // 2 ports, PPC 1
  uint32_t usbcmd = kUsbCmdRun, usbsts = 0;
  bool xhciCanHalt = true;
  int hcrstReads = 0;
  unsigned resets = 0;
  // records
  std::vector<std::string> violations;
  std::vector<std::pair<uint64_t, uint32_t>> stores;
  unsigned glueStores = 0, xhciStores = 0, offClockCoreLoads = 0, offClockStoreAttempts = 0;
  int dropClockOnQsRead = -1;
  unsigned qsReads = 0;
  uint64_t timeUs = 0;

  bool coreOn() const { return gdsc && master && cfgNoc && aggre; }
  bool glueOn() const { return coreOn() && sleep; }
  void violation(const std::string &s) { violations.push_back(s); }
  uint64_t op() const { return kXhci + (cap[0] & 0xff); }
  uint32_t gccWord(uint32_t off) const
  {
    if (off == kGccUsb30Gdsc) return gdsc ? kGdscPwrOn : 0;
    const bool on = off == kGccUsb30Master ? master : off == kGccUsb30Sleep ? sleep : off == kGccCfgNocUsb3Axi ? cfgNoc
                    : off == kGccAggreUsb3Axi ? aggre : true;
    return on ? kCbcrClkEnable : kCbcrClkOff;
  }
  uint32_t rd(uint64_t pa)
  {
    if (pa >= kGcc && pa < kGcc + 0x100000) return gccWord(uint32_t(pa - kGcc));
    if (!coreOn()) { ++offClockCoreLoads; violation("a core load with the core unclocked"); }
    if (pa == kDwc3 + kGsnpsid) return gsnpsid;
    if (pa == kDwc3 + kGversion) return gversion;
    if (pa == kDwc3 + kGctl) return gctl;
    if (pa == kDwc3 + kGsts) return gsts;
    if (pa == kDwc3 + kGuctl1) return guctl1;
    if (pa == kDwc3 + kGusb2PhyCfg) return gusb2;
    if (pa == kDwc3 + kGusb3PipeCtl) return gusb3;
    if (pa == kDwc3 + kGevntSiz) return gevntsiz;
    if (pa == kDwc3 + kDctl) {
      if ((dctl & kDctlCsftrst) && pipeClock && (usb3Phy || utmiAsPipeBits(qsGeneral)) && --csftrstReads <= 0) dctl &= ~kDctlCsftrst;
      return dctl;
    }
    if (pa == kDwc3 + kDsts) {
      if (deviceCanHalt && !(dctl & kDctlRunStop) && --haltReads <= 0) dsts |= kDstsDevCtrlHlt;
      return dsts;
    }
    if (pa == kQscratch + kQsGeneralCfg) {
      const uint32_t v = qsGeneral;
      if (int(++qsReads) == dropClockOnQsRead) aggre = false;
      return v;
    }
    if (pa == kQscratch + kQsHsPhyCtrl) {
      const uint32_t v = qsHs;
      if (int(++qsReads) == dropClockOnQsRead) aggre = false;
      return v;
    }
    if (pa == kQscratch + kQsSsPhyCtrl) {
      const uint32_t v = qsSs;
      if (int(++qsReads) == dropClockOnQsRead) aggre = false;
      return v;
    }
    if (pa >= kXhci && pa < kXhci + 0x20) return cap[(pa - kXhci) / 4];
    if (pa == op() + kOpUsbCmd) {
      if ((usbcmd & kUsbCmdHcrst) && --hcrstReads <= 0) usbcmd &= ~kUsbCmdHcrst;
      return usbcmd;
    }
    return pa == op() + kOpUsbSts ? usbsts : 0;
  }
  void wr(uint64_t pa, uint32_t v)
  {
    stores.push_back({pa, v});
    if (dropClockAfterStores >= 0 && int(stores.size()) > dropClockAfterStores) aggre = false;
    if (!coreOn()) {
      ++offClockStoreAttempts;
      violation("a store with the core unclocked");
      return;
    }
    if (pa >= kQscratch && pa < kQscratch + 0x100) {
      ++glueStores;
      if (!glueOn()) violation("a QSCRATCH store with the glue clocks off (K:7dffd78b342d)");
      if (pa == kQscratch + kQsGeneralCfg) qsGeneral = v;
      else if (pa == kQscratch + kQsHsPhyCtrl) qsHs = v;
      else if (pa == kQscratch + kQsSsPhyCtrl) qsSs = v;
      return;
    }
    if (pa == kDwc3 + kGctl) {
      gctl = v;
      gsts = (gsts & ~kGstsCurmodMask) | (prtcap(v) == kPrtcapHost ? 1u : 0u);
      return;
    }
    if (pa == kDwc3 + kGuctl1) { guctl1 = v; return; }
    if (pa == kDwc3 + kGusb2PhyCfg) { gusb2 = v; return; }
    if (pa == kDwc3 + kGusb3PipeCtl) { gusb3 = v; return; }
    if (pa == kDwc3 + kGevntSiz) { gevntsiz = v; return; }
    if (pa == kDwc3 + kDctl) {
      if (v & kDctlUlstChngReqMask) violation("DCTL stored with a link state change request");
      if ((dctl & kDctlRunStop) && !(v & kDctlRunStop)) haltReads = 2;
      if (v & kDctlCsftrst) csftrstReads = 3;
      dctl = v;
      return;
    }
    if (pa >= kXhci && pa < kXhci + 0x8000) {
      ++xhciStores;
      if (prtcap(gctl) != kPrtcapHost) violation("an xHCI store with the core not in host mode");
      if (pa != op() + kOpUsbCmd) return;
      if (v & kUsbCmdHcrst) {
        if (!(usbsts & kUsbStsHalted)) violation("HCRST while running");
        hcrstReads = 2;
        ++resets;
      }
      usbcmd = v;
      if (!(v & kUsbCmdRun) && xhciCanHalt) usbsts |= kUsbStsHalted;
      return;
    }
    violation("a store outside the core, the glue and the xHCI");
  }
};

struct TestHal {
  Model &m;
  uint32_t rd(uint64_t pa) { return m.rd(pa); }
  void wr(uint64_t pa, uint32_t v) { m.wr(pa, v); }
  void delayUs(uint32_t us) { m.timeUs += us; }
  void sleepMs(uint32_t ms) { m.timeUs += 1000ull * ms; }
  bool glueClocked()
  {
    const uint32_t g = m.rd(kGcc + kGccUsb30Gdsc);
    return (g & kGdscPwrOn) && !(m.rd(kGcc + kGccUsb30Master) & kCbcrClkOff) && !(m.rd(kGcc + kGccUsb30Sleep) & kCbcrClkOff) &&
           !(m.rd(kGcc + kGccCfgNocUsb3Axi) & kCbcrClkOff) && !(m.rd(kGcc + kGccAggreUsb3Axi) & kCbcrClkOff);
  }
};

bool clean(const Model &m)
{
  for (const std::string &v : m.violations) std::printf("  violation: %s\n", v.c_str());
  return m.violations.empty();
}

void testSwitch()
{
  // The firmware's device mode (RUN_STOP set, override on, SUSPHY set): to host.
  Model m;
  TestHal h{m};
  const SwitchResult sw = hostSwitch(h, false);
  CHECK(sw.ok);
  CHECK(sw.wasRunning && sw.devHalted && sw.csftrst && !sw.gctlReset && sw.overrideCleared && sw.hostMode);
  CHECK(prtcap(m.gctl) == kPrtcapHost && (m.gsts & 3) == 1);
  CHECK((m.gctl & kGctlDsblClkGtng) && sw.clockGatingOff && (sw.now.gctl & kGctlDsblClkGtng));   // DWC_usb31 2.00a: STAR 4846132
  CHECK(!(m.gusb2 & (kGusb2PhySusphy | kGusb2PhyEnblslpm)) && (m.gusb2 & 0x1400) && !(m.gusb3 & kGusb3PipeSusphy));
  CHECK(m.guctl1 == (0x00040000 | kGuctl1ResumeOpmodeHsHost));
  CHECK(!(m.qsHs & kOverrideHs) && (m.qsHs & 0x10) && !(m.qsSs & kOverrideSs));
  CHECK(utmiAsPipeBits(m.qsGeneral) && !(m.qsGeneral & kQsPipeUtmiClkDis));
  CHECK(m.gevntsiz & kGevntSizIntMask);
  CHECK(!(m.dctl & kDctlRunStop));
  CHECK(m.glueStores == 5 && sw.glueStores == 5);
  CHECK(m.xhciStores == 0);
  CHECK(clean(m));
  // Order: the glue before the device soft reset, PRTCAPDIR last among the core words but GUCTL.
  int glue = -1, csftrst = -1, prtcapAt = -1;
  for (size_t i = 0; i < m.stores.size(); ++i) {
    const auto &s = m.stores[i];
    if (s.first >= kQscratch && s.first < kQscratch + 0x100 && glue < 0) glue = int(i);
    if (s.first == kDwc3 + kDctl && (s.second & kDctlCsftrst)) csftrst = int(i);
    if (s.first == kDwc3 + kGctl && prtcap(s.second) == kPrtcapHost) prtcapAt = int(i);
  }
  CHECK(glue >= 0 && csftrst > glue && prtcapAt > csftrst);
  CHECK(m.stores[size_t(prtcapAt)].second & kGctlDsblClkGtng);   // the clock gating off with the host role, not after it

  // Back to device: PRTCAPDIR device, the PHY words and the override as found.
  const BackResult b = backToDevice(h, sw);
  CHECK(b.ok && b.overrideRestored && !b.gctlReset);
  CHECK(prtcap(m.gctl) == kPrtcapDevice && m.gusb2 == sw.found.gusb2 && m.gusb3 == sw.found.gusb3);
  CHECK(m.guctl1 == sw.found.guctl1 && m.guctl1 == 0x00040000);
  CHECK(!(m.gctl & kGctlDsblClkGtng) && !(b.now.gctl & kGctlDsblClkGtng));   // as found
  {   // the clock gating comes back only after PRTCAPDIR reads device
    int device = -1, gating = -1;
    for (size_t i = 0; i < m.stores.size(); ++i) {
      const auto &s = m.stores[i];
      if (s.first != kDwc3 + kGctl) continue;
      if (prtcap(s.second) == kPrtcapDevice && device < 0 && int(i) > prtcapAt) device = int(i);
      if (int(i) > prtcapAt && !(s.second & kGctlDsblClkGtng)) gating = int(i);
    }
    CHECK(device > prtcapAt && gating >= device);
  }
  CHECK((m.qsHs & kOverrideHs) == kOverrideHs && (m.qsSs & kOverrideSs));
  CHECK(clean(m));

  // Sm8750Dwc3's device mode leaves the clock gating off already: the switch keeps it, the way back leaves it off.
  Model g;
  g.gctl |= kGctlDsblClkGtng;
  TestHal hg{g};
  const SwitchResult sg = hostSwitch(hg, false);
  CHECK(sg.ok && !sg.clockGatingOff && (g.gctl & kGctlDsblClkGtng));
  CHECK(backToDevice(hg, sg).ok && prtcap(g.gctl) == kPrtcapDevice && (g.gctl & kGctlDsblClkGtng));
  CHECK(needsClockGatingOff(0x33310000, 0x3230302a) && !needsClockGatingOff(0x33310000, 0x3139302a) &&
        !needsClockGatingOff(0x5533300a, 0x3230302a) && !needsClockGatingOff(0x33320000, 0x3230302a));

  // DWC_usb31 1.80a: the GCTL soft reset by Linux's rule, there and back.
  Model o;
  o.gversion = 0x3138302a;
  TestHal ho{o};
  const SwitchResult so = hostSwitch(ho, false);
  CHECK(so.ok && so.gctlReset && o.timeUs >= 150000 && !so.clockGatingOff && !(o.gctl & kGctlDsblClkGtng));   // not 2.00a
  CHECK(backToDevice(ho, so).gctlReset);
  CHECK(needsGctlSoftReset(0x5533290a, 0) && needsGctlSoftReset(0x33310000, 0x3138302a) && !needsGctlSoftReset(0x33310000, 0x3139302a) &&
        !needsGctlSoftReset(0x33320000, 0));
  // UTMI-as-PIPE already selected: no glue store for it.
  Model u;
  u.qsGeneral = kQsPipeUtmiClkSel | kQsPipe3PhystatusSw;
  TestHal hu{u};
  CHECK(hostSwitch(hu, false).ok && u.glueStores == 2);
  // UTMI-as-PIPE already selected, but PIPE clock still disabled: selectPipeClock() must clear kQsPipeUtmiClkDis.
  Model ud;
  ud.qsGeneral = kQsPipeUtmiClkSel | kQsPipe3PhystatusSw | kQsPipeUtmiClkDis;
  TestHal hud{ud};
  unsigned st = 0, gst = 0;
  CHECK(selectPipeClock(hud, false, st, gst) && !(ud.qsGeneral & kQsPipeUtmiClkDis) && gst > 0);
  // On the USB 3 PHY: its PIPE clock before the soft reset, and the UTMI clock back before anything else, so that the PHY may stop.
  Model p;
  p.qsGeneral = kUtmiAsPipe | 4;
  p.gusb3 |= kGusb3PipeUxExitPx;
  p.usb3Phy = true;
  TestHal hp{p};
  const SwitchResult sp = hostSwitch(hp, true);
  CHECK(sp.ok && p.qsGeneral == 4 && !(p.gusb3 & (kGusb3PipeSusphy | kGusb3PipeUxExitPx)));
  const size_t forward = p.stores.size();
  CHECK(backToDevice(hp, sp).ok && p.stores[forward].first == kQscratch + kQsGeneralCfg && p.qsGeneral == (kUtmiAsPipe | 4) &&
        p.gusb3 == sp.found.gusb3);
  p.usb3Phy = false;
  CHECK(hostSwitch(hp, false).ok && clean(p));
  // The firmware left the device controller stopped: no RUN_STOP store, the soft reset still.
  Model s;
  s.dctl = 0;
  s.dsts = kDstsDevCtrlHlt;
  TestHal hs{s};
  const SwitchResult ss = hostSwitch(hs, false);
  CHECK(ss.ok && !ss.wasRunning && ss.devHalted && ss.csftrst);
  CHECK(clean(s));
}

void testGates()
{
  // The core unclocked: nothing stored, nothing of the core loaded.
  Model m;
  m.master = false;
  TestHal h{m};
  const SwitchResult sw = hostSwitch(h, false);
  CHECK(!sw.ok && m.stores.empty() && std::strstr(sw.why, "not powered") != nullptr);
  CHECK(clean(m));
  // The sleep clock off (the glue's): the whole switch refuses (the gate reads all four branches).
  Model s;
  s.sleep = false;
  TestHal hs{s};
  CHECK(!hostSwitch(hs, false).ok && s.stores.empty());
  // A clock that drops after the first stores: the switch stops before the glue store; the model sees no glue store off-clock.
  Model d;
  d.dropClockAfterStores = 2;   // GEVNTSIZ, DCTL (RUN_STOP off): then aggre off
  TestHal hd{d};
  const SwitchResult sd = hostSwitch(hd, false);
  CHECK(!sd.ok && std::strstr(sd.why, "K:7dffd78b342d") != nullptr);
  CHECK(d.glueStores == 0);
  bool offClockStore = false;
  for (const auto &v : d.violations) offClockStore |= v.find("QSCRATCH") != std::string::npos;
  CHECK(!offClockStore && d.offClockCoreLoads == 0);
  // Glue clock lost before selectPipeClock()'s initial QSCRATCH read: no load, no store, no violation.
  Model pipeOff;
  pipeOff.aggre = false;
  TestHal hpipeOff{pipeOff};
  unsigned pst = 0, pgst = 0;
  CHECK(!selectPipeClock(hpipeOff, false, pst, pgst) && pipeOff.qsReads == 0 && pst == 0 && pgst == 0 &&
        pipeOff.offClockCoreLoads == 0 && pipeOff.offClockStoreAttempts == 0 && pipeOff.violations.empty());
  // Clock drops between QSCRATCH RMW load and store inside glueModify(): pre-store gate stops the write with zero violations.
  Model mid;
  mid.qsGeneral = kUtmiAsPipe | 4;
  mid.qsSs = kOverrideSs;
  mid.dropClockOnQsRead = 4;   // 3 in readCoreWords(), 4th is glueModify()'s read of kQsSsPhyCtrl
  TestHal hmid{mid};
  const SwitchResult smid = hostSwitch(hmid, true);
  CHECK(!smid.ok && std::strstr(smid.why, "K:7dffd78b342d") != nullptr);
  CHECK(mid.qsReads == 4 && mid.glueStores == 0 && mid.offClockCoreLoads == 0 && mid.offClockStoreAttempts == 0 && mid.violations.empty());
  // Reverse override restoration with glue clock dropped during RMW: pre-store gate refuses with zero violations.
  Model rev;
  rev.qsSs = kOverrideSs;
  TestHal hrev{rev};
  const SwitchResult srev = hostSwitch(hrev, false);
  CHECK(srev.ok && srev.overrideCleared);
  rev.qsReads = 0;
  rev.glueStores = 0;
  rev.dropClockOnQsRead = 2;   // 1 in selectPipeClock(), 2nd is glueModify(kQsSsPhyCtrl)
  rev.violations.clear();
  const BackResult brev = backToDevice(hrev, srev);
  CHECK(!brev.ok && !brev.overrideRestored && std::strstr(brev.why, "K:7dffd78b342d") != nullptr);
  CHECK(rev.qsReads == 2 && rev.glueStores == 0 && rev.offClockCoreLoads == 0 && rev.offClockStoreAttempts == 0 && rev.violations.empty());
  // An unknown IP: nothing stored.
  Model i;
  i.gsnpsid = 0x12345678;
  TestHal hi{i};
  CHECK(!hostSwitch(hi, false).ok && i.stores.empty());
  // No PIPE clock: the device soft reset never clears; reported, PRTCAPDIR not touched.
  Model n;
  n.pipeClock = false;
  TestHal hn{n};
  const SwitchResult sn = hostSwitch(hn, false);
  CHECK(!sn.ok && std::strstr(sn.why, "CSFTRST") != nullptr && prtcap(n.gctl) == kPrtcapDevice && n.xhciStores == 0);
  // The back path with the clocks off: nothing.
  Model b;
  TestHal hb{b};
  const SwitchResult sb = hostSwitch(hb, false);
  b.cfgNoc = false;
  const size_t before = b.stores.size();
  CHECK(!backToDevice(hb, sb).ok && b.stores.size() == before);
}

void testStop()
{
  Model m;
  TestHal h{m};
  const SwitchResult sw = hostSwitch(h, false);
  const Xhci x = readCaps(h);
  CHECK(sw.ok && x.sane && x.maxPorts == 2 && x.ppc && portscAt(x, 2) == kXhci + 0x20 + 0x410);
  CHECK(xhciStop(h, x).ok && (m.usbsts & kUsbStsHalted) && m.resets == 1);
  CHECK(backToDevice(h, sw).ok && prtcap(m.gctl) == kPrtcapDevice);
  CHECK(clean(m));

  Model n;   // does not halt: reported, and no reset under a running controller
  n.xhciCanHalt = false;
  TestHal hn{n};
  CHECK(hostSwitch(hn, false).ok);
  CHECK(!xhciStop(hn, readCaps(hn)).ok && !n.resets && clean(n));

  Model z;
  for (uint32_t &w : z.cap) w = 0xffffffffu;
  TestHal hz{z};
  CHECK(!readCaps(hz).sane);
}

}  // namespace

int main()
{
  {
    Model m;
    m.deviceCanHalt = false;
    TestHal h{m};
    const SwitchResult sw = hostSwitch(h, false);
    CHECK(!sw.ok && !sw.devHalted && m.glueStores == 0);
    CHECK(prtcap(m.gctl) == kPrtcapDevice && m.xhciStores == 0);
  }

  testSwitch();
  testGates();
  testStop();
  if (failures) {
    std::printf("xhcihost_host: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("xhcihost_host: all passed\n");
  return 0;
}
