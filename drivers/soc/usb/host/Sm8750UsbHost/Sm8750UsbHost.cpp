// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750UsbHost: the one owner of the SM8750's USB-C port, and the port's USB host mode (the DWC3 at usb@a600000 as an xHCI), native at
// EL1. One thread follows the DSP's port notifications and connector status, sets the port's switch, runs the external display's pass
// (Sm8750UsbcPort.h), and borrows the controller from Sm8750Dwc3 while the partner is a peripheral, a hub or a dock: switched to host
// mode, our subclass of Apple's AppleUSBXHCI (Sm8750XhciHost) runs it on Sm8750UsbHostNub: usb-host0, the core's first 32 KiB,
// interrupt source 0 over SPI 133, with the SMMU stream 0x40 on Sm8750Dwc3's identity map.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <LogLine.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSNumber.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include "CmdDb.h"
#include "ComboPhy.h"
#include "HostTrace.h"
#include "NubInterrupt.h"
#include "PortNotification.h"
#include "PortRole.h"
#include "Sm8750Irq.h"
#include "Sm8750RpmhVote.h"
#include <Sm8750SpmiObserver.h>
#include "Usbss.h"
#include "UsbDomain.h"
#include "UsbHandoff.h"           // Sm8750Dwc3's side of the hand-off
#include "XhciHost.h"
#include <Sm8750PowerContract.h>
#include <Sm8750UsbcContract.h>   // ErhaiPower's connector status
#include <Sm8750UsbcPort.h>
#include <Sm8750AdspContract.h>   // and the DSP's port notifications

using namespace sm8750usbhost;
using sm8750spmi::Window;

extern "C" {
// The kernel's serialized PMIC SDAM access (the boot stages and the sleep forensics use it too).
int sm8750_sdam_read8(uint16_t ppid, uint8_t reg, uint8_t *val);
int sm8750_sdam_write8(uint16_t ppid, uint8_t reg, uint8_t val);
// The same write for the panic flow: it gives up when the SPMI lock stays taken for 2 ms (a CPU the panic stopped holds it).
int sm8750_sdam_write8_now(uint16_t ppid, uint8_t reg, uint8_t val);
}

namespace {

// One log line, through the shared splitter (LogLine.h): a line longer than the console keeps goes out in pieces.
void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void note(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  erhai_log::vlogf("Sm8750UsbHost: ", fmt, ap);
  va_end(ap);
}

uint64_t nowMs()
{
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000;
}

// Explicit ldr/str (a store's value always in a register, never the zero register: Qualcomm's trapped MMIO).
inline uint32_t rd32(uintptr_t a)
{
  uint32_t v;
  __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
  return v;
}
inline void wr32(uintptr_t a, uint32_t v) { __asm__ volatile("str %w0, [%1]" ::"r"(v), "r"(a) : "memory"); }
inline void dsb() { __asm__ volatile("dsb sy" ::: "memory"); }

// ------------------------------------------------------------------------------------------------ MMIO pages, mapped on demand
struct Page {
  uint64_t pa;
  IOMemoryMap *map;
  uintptr_t va;
};
constexpr unsigned kMaxPages = 32;
Page gPages[kMaxPages];
unsigned gPageCount;

uintptr_t pageVa(uint64_t pa)
{
  const uint64_t base = pa & ~0xfffull;
  for (unsigned i = 0; i < gPageCount; ++i)
    if (gPages[i].pa == base) return gPages[i].va;
  if (gPageCount == kMaxPages) return 0;
  IODeviceMemory *m = IODeviceMemory::withRange(base, 0x1000);
  IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  if (m) m->release();
  if (!map) return 0;
  gPages[gPageCount] = {base, map, uintptr_t(map->getVirtualAddress())};
  return gPages[gPageCount++].va;
}

uint32_t load(uint64_t pa)
{
  const uintptr_t va = pageVa(pa);
  return va ? rd32(va + uintptr_t(pa & 0xfff)) : 0xffffffffu;
}
// Each store followed by a dsb.
void store(uint64_t pa, uint32_t v)
{
  const uintptr_t va = pageVa(pa);
  if (!va) return;
  wr32(va + uintptr_t(pa & 0xfff), v);
  dsb();
}

// ------------------------------------------------------------------------------------- SPMI (the PON log of the trace, read only)
struct Region {
  IOMemoryMap *map;
  uintptr_t va;
};
Region gCore, gCnfg, gObsv;

bool mapRegion(Region &r, uint64_t pa, uint64_t bytes)
{
  if (r.va) return true;
  const uint64_t base = pa & ~0xfffull, length = ((pa + bytes + 0xfff) & ~0xfffull) - base;
  IODeviceMemory *m = IODeviceMemory::withRange(base, length);
  r.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  if (m) m->release();
  r.va = r.map ? uintptr_t(r.map->getVirtualAddress()) + uintptr_t(pa - base) : 0;
  return r.va != 0;
}
void unmapRegion(Region &r)
{
  if (r.map) r.map->release();
  r = {};
}

uintptr_t windowBase(Window w) { return w == Window::core ? gCore.va : w == Window::cnfg ? gCnfg.va : gObsv.va; }
uint32_t ioRd(void *, Window w, uint32_t offset) { return rd32(windowBase(w) + offset); }
// The observer channel's command word: the read request itself (SpmiObserver.h). No PMIC register is written.
void ioWr(void *, Window w, uint32_t offset, uint32_t value)
{
  __asm__ volatile("str %w0, [%1]" ::"r"(value), "r"(windowBase(w) + offset) : "memory");
}
void ioDelay(void *, unsigned us) { IODelay(us); }
const sm8750spmi::Io gIo = {nullptr, ioRd, ioWr, ioDelay};

// XhciHost.h's Hal.
struct KernelHal {
  uint32_t rd(uint64_t pa) { return load(pa); }
  void wr(uint64_t pa, uint32_t v) { store(pa, v); }
  void delayUs(uint32_t us) { IODelay(us); }
  void sleepMs(uint32_t ms) { IOSleep(ms); }
  // The USB30 GDSC and the four branch clocks of the core and its glue, re-read now (the QSCRATCH store gate, K:7dffd78b342d).
  bool glueClocked()
  {
    using namespace sm8750hw;
    return gdscOn(load(kGcc + kGccUsb30Gdsc)) && branchOn(load(kGcc + kGccUsb30Master)) && branchOn(load(kGcc + kGccUsb30Sleep)) &&
           branchOn(load(kGcc + kGccCfgNocUsb3Axi)) && branchOn(load(kGcc + kGccAggreUsb3Axi));
  }
  // The combo PHY's supplies, Linux's vdda-pll and vdda-phy, voted once and for good: USB's high-speed PHY and others share them.
  bool rails()
  {
    static bool on = false;
    if (!on) on = voteRail("ldog3", 1200) && voteRail("ldod2", 880);
    return on;
  }

 private:
  static bool voteRail(const char *name, uint32_t mv);
};
KernelHal gHal;
ComboPhy<KernelHal> gPhy(gHal);

bool KernelHal::voteRail(const char *name, uint32_t mv)
{
  constexpr uint64_t kCmdDb = 0x81c60000;   // AOP's command database
  constexpr uint32_t kCmdDbBytes = 0x20000;
  IODeviceMemory *memory = IODeviceMemory::withRange(kCmdDb, kCmdDbBytes);
  IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  OSSafeReleaseNULL(memory);
  uint32_t address = 0;
  const bool found = map && !sm8750_rpmh::cmdDbFind(reinterpret_cast<const uint8_t *>(map->getVirtualAddress()), kCmdDbBytes, name, &address);
  OSSafeReleaseNULL(map);
  // qcom-rpmh-regulator.c: mode (7, high power), voltage, enable.
  const sm8750_rpmh_cmd c[] = {{address + 8, 7, 1}, {address, mv, 1}, {address + 4, 1, 1}};
  return found && !sm8750_rpmh_write_batch(0, c, 3);
}

bool hostSwitchLogged(SwitchResult &sw, bool usb3)
{
  sw = hostSwitch(gHal, usb3);
  const CoreWords &f = sw.found, &n = sw.now;
  note("host switch: GSNPSID %08x GVERSION %08x; found GCTL %08x (PRTCAPDIR %u) DCTL %08x (run/stop %u, halted %u in %u us) GEVNTSIZ "
       "%08x, override %u of 3, PIPE clock from %s; DCTL.CSFTRST %s in %u us, GCTL soft reset %s",
       sw.gsnpsid, sw.gversion, f.gctl, prtcap(f.gctl), f.dctl, sw.wasRunning, sw.devHalted, sw.haltUs, f.gevntsiz,
       unsigned((f.qsHs & sm8750hw::kQsUtmiOtgVbusValid) != 0) + unsigned((f.qsHs & sm8750hw::kQsSwSessvldSel) != 0) +
           unsigned((f.qsSs & sm8750hw::kQsLane0PwrPresent) != 0),
       utmiAsPipeBits(n.qsGeneral) ? "UTMI" : "the USB 3 PHY", sw.csftrst ? "cleared" : "-", sw.csftrstUs, sw.gctlReset ? "pulsed 100 ms" : "not needed");
  note("host switch: now GCTL %08x (PRTCAPDIR %u) GSTS %08x (CURMOD %u after %u us) GUSB2PHYCFG %08x GUSB3PIPECTL %08x; "
       "QSCRATCH general %08x hs %08x ss %08x; %u stores (%u QSCRATCH, each after the clocks read on): %s",
       n.gctl, prtcap(n.gctl), n.gsts, n.gsts & 3u, sw.curmodUs, n.gusb2, n.gusb3, n.qsGeneral, n.qsHs, n.qsSs, sw.stores,
       sw.glueStores, sw.ok ? "host mode" : sw.why);
  note("host switch: as Linux's host: GCTL clock gating %s%s, GUCTL1 %08x (RESUME_OPMODE_HS_HOST %u), GUSB2PHYCFG SUSPHY %u ENBLSLPM %u",
       (n.gctl & kGctlDsblClkGtng) ? "off" : "ON", sw.clockGatingOff ? " (turned off here)" : "", n.guctl1,
       (n.guctl1 & kGuctl1ResumeOpmodeHsHost) != 0, (n.gusb2 & kGusb2PhySusphy) != 0, (n.gusb2 & kGusb2PhyEnblslpm) != 0);
  return sw.ok;
}

// The core back in the device role, for Sm8750Dwc3's takeover.
void deviceRole(const SwitchResult &sw)
{
  const BackResult b = backToDevice(gHal, sw);
  note("back: GCTL %08x GUSB2PHYCFG %08x GUSB3PIPECTL %08x GUCTL1 %08x QSCRATCH hs %08x ss %08x; GCTL soft reset %u, "
       "override restored %u; %u stores: %s",
       b.now.gctl, b.now.gusb2, b.now.gusb3, b.now.guctl1, b.now.qsHs, b.now.qsSs, b.gctlReset, b.overrideRestored,
       b.stores, b.ok ? "device role (Sm8750Dwc3's takeover programs the rest)" : b.why);
}

}  // namespace

// -------------------------------------------------------------------------------------------------------------- Sm8750UsbHostNub
// The provider the xHCI driver gets instead of a PCI device, after QcomDwc3's QcomDwc3Nub (BSD-2-Clause-Patent; facts and
// shape, written anew): the core's first 32 KiB as device memory 0, the name usb-host0, a 4-byte bus-number 0, and interrupt
// source 0 in the IOService terms an IOInterruptEventSource uses (type, register, enable, disable). The line is SPI 133, lent by
// Sm8750Dwc3 with the controller (UsbHandoff.h); enable/disable are the distributor's set-enable / clear-enable bits. After a storm
// (20000 entries in 100 ms: the line off for good), a thread calls the handler every millisecond while the source is enabled, with
// interrupts off as a primary handler would run, and is parked otherwise. The source itself (register, unregister, enable, disable,
// the deliveries in flight) is NubInterrupt.h.
class Sm8750UsbHostNub : public IOService {
  OSDeclareDefaultStructors(Sm8750UsbHostNub)

 public:
  IOReturn getInterruptType(int source, int *interruptType) override;
  IOReturn registerInterrupt(int source, OSObject *target, IOInterruptAction handler, void *refCon) override;
  IOReturn unregisterInterrupt(int source) override;
  IOReturn enableInterrupt(int source) override;
  IOReturn disableInterrupt(int source) override;
};
OSDefineMetaClassAndStructors(Sm8750UsbHostNub, IOService)

namespace {

constexpr const char *kStackGate = "Sm8750UsbHostStack";   // the IOResources gate of the stack's resource personalities
struct NubIrq {
  sm8750usbhost::NubSource<IOInterruptAction, OSObject, IOService> src;
  volatile bool polled, pollThread;
  volatile bool lent, stormed;   // lent: the line's entries come here
  sm8750irq::StormGuard storm;
  sm8750irq::Waiter pollWake;
  volatile uint64_t entries, strays, polls;
  unsigned logged;   // registrations logged (the first few of a boot)
};
NubIrq gNubIrq;

constexpr uint32_t kLineId = sm8750irq::intid(sm8750hw::kDwc3Spi);
void lineMask()
{
  if (gNubIrq.lent) (void)armcpu_spi_set_enabled(kLineId, false);
}
void lineUnmask()
{
  if (gNubIrq.lent && !gNubIrq.stormed) (void)armcpu_spi_set_enabled(kLineId, true);
}
void nubSleep(unsigned ms) { IOSleep(ms); }
// The session closed (enables are refused until appleUp opens the next one), nothing in flight, the line masked and Sm8750Dwc3's
// again. Apple's own unregisterInterrupt never closes it: its work loop registers source 0 again within the same session.
bool nubClose()
{
  NubIrq &q = gNubIrq;
  const bool idle = q.src.close(nubSleep, 1000);
  lineMask();
  q.lent = false;
  return idle;
}

// Primary interrupt context (ArmCpu's handler, before the EOI): Apple's filter runs here and disables the source until its work
// loop has run (IOFilterInterruptEventSource's disableInterruptOccurred calls disableInterrupt below).
void nubPrimary(void *)
{
  NubIrq &q = gNubIrq;
  sm8750irq::bump(q.entries);
  if (q.storm.stray(mach_absolute_time())) {
    // A line that does not stop: off at the distributor for good (on every entry, in case an enable re-enabled it while the guard
    // tripped), and the poll thread takes the source over.
    const bool first = !q.stormed;
    q.stormed = true;
    lineMask();
    if (first) {
      q.polled = true;
      q.pollWake.kick();
    }
    return;
  }
  if (!q.src.deliver()) {
    sm8750irq::bump(q.strays);
    lineMask();
  }
}
void nubPoll(void *, wait_result_t)
{
  thread_set_thread_name(current_thread(), "sm8750-usbhost-poll");
  NubIrq &q = gNubIrq;
  for (;;) {
    const uint32_t seen = q.pollWake.now();
    if (!q.polled || !q.src.live()) {   // parked until an enable (or the storm fallback) kicks it
      q.pollWake.wait(seen, 60000);
      continue;
    }
    IOSleep(1);
    const boolean_t was = ml_set_interrupts_enabled(FALSE);
    const bool ran = q.src.deliver();
    ml_set_interrupts_enabled(was);
    if (ran) sm8750irq::bump(q.polls);
  }
}
void startPollThread()
{
  NubIrq &q = gNubIrq;
  if (q.pollThread) return;
  thread_t t = nullptr;
  if (kernel_thread_start(nubPoll, nullptr, &t) == KERN_SUCCESS) {
    thread_deallocate(t);
    q.pollThread = true;
  } else {
    note("nub: no poll thread: a polled source would never be delivered");
  }
}
const char *nubPath()
{
  const NubIrq &q = gNubIrq;
  return !q.polled ? "SPI 133" : q.stormed ? "polled (SPI 133 stormed)" : "polled (no SPI 133)";
}

IOService *gDwc3;   // Sm8750Dwc3, once dwc3Find() saw it
// The line's entries come here from now on, masked until enableInterrupt.
bool takeLine()
{
  static const sm8750usb::CoreLine line = {nubPrimary, nullptr};
  return gDwc3 && gDwc3->callPlatformFunction(sm8750usb::kLineFunction, false, const_cast<sm8750usb::CoreLine *>(&line), nullptr,
                                              nullptr, nullptr) == kIOReturnSuccess;
}

}  // namespace

IOReturn Sm8750UsbHostNub::getInterruptType(int source, int *interruptType)
{
  if (source != 0 || !interruptType) return kIOReturnNoInterrupt;
  *interruptType = kIOInterruptTypeLevel;
  return kIOReturnSuccess;
}

// IOInterruptController's rule: a source starts disabled; enableInterrupt delivers. Called at every IOInterruptEventSource creation
// and every time one is added to a work loop again.
IOReturn Sm8750UsbHostNub::registerInterrupt(int source, OSObject *target, IOInterruptAction handler, void *refCon)
{
  NubIrq &q = gNubIrq;
  if (source != 0 || !handler) return kIOReturnNoInterrupt;
  if (q.src.registered()) return kIOReturnNoResources;
  if (!q.lent) {
    uint64_t window = 0;
    nanoseconds_to_absolutetime(100 * 1000 * 1000ull, &window);
    q.storm = sm8750irq::stormGuard(window, 20000);
    q.lent = true;   // an entry may come before takeLine() returns
    q.lent = takeLine();
    if (!q.lent) note("nub: SPI %u not to be had: polled every 1 ms", sm8750hw::kDwc3Spi);
  }
  lineMask();   // registered disabled: until enableInterrupt
  q.polled = !q.lent || q.stormed;
  startPollThread();
  if (!q.src.install(target, handler, refCon, this)) return kIOReturnNoResources;
  if (q.logged < 8) {
    q.logged++;
    note("nub: interrupt 0 registered (%llu, %llu unregistered) by %s: %s", (unsigned long long)q.src.registers,
         (unsigned long long)q.src.unregisters, target ? target->getMetaClass()->getClassName() : "?", nubPath());
  }
  return kIOReturnSuccess;
}

IOReturn Sm8750UsbHostNub::unregisterInterrupt(int source)
{
  NubIrq &q = gNubIrq;
  if (source != 0) return kIOReturnNoInterrupt;
  if (q.src.foreign(this)) return kIOReturnSuccess;   // an earlier session's event source, freed late
  lineMask();
  return q.src.remove(this, nubSleep, 1000) ? kIOReturnSuccess : kIOReturnBusy;
}

IOReturn Sm8750UsbHostNub::enableInterrupt(int source)
{
  NubIrq &q = gNubIrq;
  if (source != 0) return kIOReturnNoInterrupt;
  if (!q.src.enable(this)) return q.src.registered() ? kIOReturnNotReady : kIOReturnNoInterrupt;
  if (q.polled) q.pollWake.kick();
  else lineUnmask();
  return kIOReturnSuccess;
}

IOReturn Sm8750UsbHostNub::disableInterrupt(int source)
{
  NubIrq &q = gNubIrq;
  if (source != 0) return kIOReturnNoInterrupt;
  if (q.src.foreign(this)) return kIOReturnSuccess;
  q.src.disable(this);
  lineMask();
  return kIOReturnSuccess;
}

namespace {

Sm8750UsbHostNub *gNub;
IOService *gAppleXhci;   // retained once seen

// The nub, attached to the platform expert as QcomDwc3 does (the provider chain Apple's family sees above a PCI controller ends
// at the platform too). Not registered yet.
Sm8750UsbHostNub *makeNub()
{
  Sm8750UsbHostNub *nub = OSTypeAlloc(Sm8750UsbHostNub);
  IODeviceMemory *range = IODeviceMemory::withRange(kXhci, kXhciBytes);
  const OSObject *object = range;
  OSArray *ranges = range ? OSArray::withObjects(&object, 1) : nullptr;
  OSData *zero = OSData::withBytes("\0\0\0\0", 4);
  bool ok = nub && nub->init() && ranges && zero;
  if (ok) {
    nub->setDeviceMemory(ranges);
    nub->setName("usb-host0");
    nub->setProperty("bus-number", zero);
    ok = nub->attach(IOService::getPlatform());
  }
  OSSafeReleaseNULL(ranges);
  OSSafeReleaseNULL(range);
  OSSafeReleaseNULL(zero);
  if (!ok) OSSafeReleaseNULL(nub);
  return nub;
}

IOService *copyClient(IOService *nub)
{
  IOService *found = nullptr;
  if (OSIterator *it = nub->getClientIterator()) {
    while (OSObject *o = it->getNextObject())
      if ((found = OSDynamicCast(IOService, o))) {
        found->retain();
        break;
      }
    it->release();
  }
  return found;
}

// What Apple's stack enumerated: how many IOUSBHostDevice services, the last one's vendor and product (QcomDwc3's hostStats).
unsigned usbDevices(uint32_t *vidPid)
{
  unsigned count = 0;
  OSDictionary *match = IOService::serviceMatching("IOUSBHostDevice");
  OSIterator *devices = match ? IOService::getMatchingServices(match) : nullptr;
  while (OSObject *o = devices ? devices->getNextObject() : nullptr) {
    IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
    bool ours = false;
    for (IORegistryEntry *parent = e; parent; parent = parent->getParentEntry(gIOServicePlane))
      if (parent == gNub) { ours = true; break; }
    if (!ours) continue;
    ++count;
    OSNumber *vendor = e ? OSDynamicCast(OSNumber, e->getProperty("idVendor")) : nullptr;
    OSNumber *product = e ? OSDynamicCast(OSNumber, e->getProperty("idProduct")) : nullptr;
    if (vendor && product) *vidPid = vendor->unsigned32BitValue() << 16 | (product->unsigned32BitValue() & 0xffffu);
  }
  OSSafeReleaseNULL(devices);
  OSSafeReleaseNULL(match);
  return count;
}

// ---- the hand-off's trace across a reset (HostTrace.h): PMIC SDAM2, the PMIC's PON log, the next boot's report
constexpr const char *kPanicAction = "IOPlatformPanicAction", *kHaltRestartAction = "IOPlatformHaltRestartAction";
struct TraceStore {
  bool panicking = false;   // set by the panic action: from then on a write never waits on the SPMI lock past 2 ms
  void operator()(unsigned off, uint8_t v) const
  {
    if (!erhaiusb::traceSdamOffset) return;   // the board has no bytes for it
    const uint8_t reg = uint8_t(erhaiusb::traceSdamOffset + off);
    if (__atomic_load_n(&panicking, __ATOMIC_ACQUIRE)) (void)sm8750_sdam_write8_now(erhaiusb::traceSdamPpid, reg, v);
    else (void)sm8750_sdam_write8(erhaiusb::traceSdamPpid, reg, v);
  }
};
trace::Writer<TraceStore> gTrace;
uint8_t gPonPos = 0xff;   // the PON log's push position at this boot's start
thread_call_t gTraceTick;
uint64_t gTraceFastUntil;   // root ports sampled every 20 ms until a device enumerated or this time

void traceArm()
{
  uint64_t deadline = 0;
  clock_interval_to_deadline(trace::kTickMs, kMillisecondScale, &deadline);
  thread_call_enter_delayed(gTraceTick, deadline);
}
// The time byte every 500 ms while the hand-off runs, from a thread call: it keeps counting while the loan's thread is stuck.
void traceTick(thread_call_param_t, thread_call_param_t)
{
  const uint64_t now = nowMs();
  gTrace.tick(now);
  if (gTrace.shouldTick(now)) traceArm();
}
void traceBegin(int vbus)
{
  gTrace.begin(nowMs(), vbus, gPonPos);
  gTraceFastUntil = 0;
  if (gTraceTick) traceArm();
}
void traceStep(trace::Step s) { gTrace.advance(s, nowMs()); }
// The loan just ended: its steps with their times, why it ended and how it came back, in the registry, where a reader finds them after
// the return (the log has lost the loan's first lines by then).
void publishLoan(IOService *self, const char *end, const char *result)
{
  char line[3 * trace::kLineMax];
  const size_t n = trace::loanLine(line, sizeof line, gTrace);
  snprintf(line + n, sizeof line - n, "; END %s; RETURN %s", end, result);
  self->setProperty("sm8750-usbhost-last-loan", line);
}
// What Apple's driver does with the attached device, from our side: the root ports' state and the enumerated devices (reads only).
void traceSample(const Xhci &x)
{
  using namespace trace;
  const uint64_t now = nowMs();
  for (unsigned i = 1; i <= x.maxPorts && i <= 16; ++i) {
    const uint32_t v = gHal.rd(portscAt(x, i));
    if (v & kPortCcs) gTrace.advance((v & kPortPr) ? kPortReset : (v & kPortPed) ? kPortEnabled : kPortConnect, now);
  }
  uint32_t vidPid = 0;
  if ((gTrace.step & kStepMask) >= kPortEnabled && usbDevices(&vidPid)) gTrace.advance(kDevice, now);
}

// The PON log's push position now and the first bytes pushed after the previous boot's loan began, which begin with the reset that
// ended it (read only, SPMI observer).
void ponRead(trace::Previous &p, uint8_t *pushed, unsigned capacity)
{
  using namespace sm8750spmi;
  using namespace trace;
  if (!mapRegion(gCore, kSpmiCore, kSpmiCoreBytes) || !mapRegion(gCnfg, kSpmiCnfg, kSpmiCnfgBytes) ||
      !mapRegion(gObsv, kSpmiObsv, kSpmiObsvBytes))
    return;
  const Arbiter a = spmiArbiter(gIo);
  int apid[kPonMaxBlocks] = {-1, -1};
  unsigned mapped = 0;
  while (a.v7 && mapped < kPonMaxBlocks && mapped < sizeof erhaiusb::ponLogPpids / sizeof erhaiusb::ponLogPpids[0] &&
         (apid[mapped] = spmiFindApid(gIo, a, erhaiusb::ponLogPpids[mapped]).apid) >= 0)
    ++mapped;
  uint8_t header[3];
  if (!mapped || spmiReadStable(gIo, apid[0], kPonCount, header, sizeof header) != ReadResult::ok) return;
  p.ponNow = ponPosition(header, mapped);
  p.ponBlocks = header[0] + 1u;
  const unsigned size = p.ponBlocks * kPonBlockBytes;
  if (p.ponNow < 0 || !p.outstanding() || p.bytes[2] >= size) return;
  const unsigned all = ponPushed(p.bytes[2], unsigned(p.ponNow), p.ponBlocks), n = all < capacity ? all : capacity;
  for (unsigned i = 0; i < n; ++i) {
    unsigned block = 0;
    uint8_t reg = 0;
    ponAt((p.bytes[2] + i) % size, block, reg);
    if (spmiRead(gIo, apid[block], reg, &pushed[i], 1) != ReadResult::ok) return;
  }
  p.ponRecords = pushed;
  p.ponRecordBytes = n;
}

// At the start of the boot: the previous boot's trace reported (and published while it names a reset during a loan), then cleared.
void traceBoot(IOService *self)
{
  using namespace trace;
  Previous p;
  bool read = erhaiusb::traceSdamOffset != 0;
  for (unsigned i = 0; i < kBytes && read; ++i)
    read = !sm8750_sdam_read8(erhaiusb::traceSdamPpid, uint8_t(erhaiusb::traceSdamOffset + i), &p.bytes[i]);
  uint8_t pushed[kPonReportBytes];
  ponRead(p, pushed, sizeof pushed);
  gPonPos = p.ponNow < 0 ? 0xff : uint8_t(p.ponNow);
  if (!read) {
    note("trace: SDAM2 %#x..%#x does not read: no trace this boot", erhaiusb::traceSdamOffset, erhaiusb::traceSdamOffset + kBytes - 1);
    return;
  }
  char line[kLineMax + 1];
  reportLine(line, sizeof line, p);
  note("%s", line);
  if (ponLine(line, sizeof line, p)) note("%s", line);
  if (p.outstanding()) {
    char text[2 * kLineMax];
    const size_t n = describe(text, sizeof text, p);
    if (n + 2 < sizeof text) {
      text[n] = ';';
      text[n + 1] = ' ';
      describePon(text + n + 2, sizeof text - n - 2, p);
    }
    self->setProperty("sm8750-usbhost-last-reset", text);
    self->setProperty("sm8750-usbhost-last-step", p.bytes[0], 8);
  }
  for (unsigned i = 0; i < kBytes; ++i) (void)sm8750_sdam_write8(erhaiusb::traceSdamPpid, uint8_t(erhaiusb::traceSdamOffset + i), 0);
  gTraceTick = thread_call_allocate(traceTick, nullptr);
}

// The driver on the nub, in the collection and loaded at boot. Whether its class is there: a missing one must not cost the gadget.
constexpr const char *kControllerClass = "Sm8750XhciHost", *kControllerKext = "org.erhai.driver.Sm8750XhciHost";
bool controllerClassPresent()
{
  const OSReturn loaded = OSKextLoadKextWithIdentifier(kControllerKext);
  const OSSymbol *name = OSSymbol::withCString(kControllerClass);
  const bool present = name && OSMetaClass::getMetaClassWithName(name);
  OSSafeReleaseNULL(name);
  if (!present) note("%s: kext load %#x, class NOT registered", kControllerClass, loaded);
  return present;
}

// The controller as Apple's stack runs it, from our side: registers, interrupt counts, the devices it enumerated (reads only).
void appleLine(const Xhci &x, const char *when)
{
  const NubIrq &q = gNubIrq;
  uint32_t vidPid = 0;
  const unsigned devices = usbDevices(&vidPid);
  note("Apple xHCI %s: USBCMD %08x USBSTS %08x PORTSC %08x %08x; power state %d; USB devices %u (last %04x:%04x); interrupt %s: %llu "
       "entries %llu strays %llu delivered, %llu registered",
       when, load(opAt(x) + kOpUsbCmd), load(opAt(x) + kOpUsbSts), load(portscAt(x, 1)), x.maxPorts > 1 ? load(portscAt(x, 2)) : 0,
       gAppleXhci ? int(gAppleXhci->getPowerState()) : -1, devices, vidPid >> 16, vidPid & 0xffff,
       q.src.registers ? nubPath() : "not registered", (unsigned long long)q.entries, (unsigned long long)q.strays,
       (unsigned long long)q.src.delivered, (unsigned long long)q.src.registers);
}

// The host stack's resource gate, the nub, and the driver on it.
bool appleUp()
{
  gNubIrq.src.open();
  IOService::publishResource(kStackGate);
  // AppleUSBHostResources and AppleUSBHostResourcesTypeC share one match category on IOResources: one of them starts.
  IOService *resources = nullptr;
  const char *const names[2] = {"AppleUSBHostResources", "AppleUSBHostResourcesTypeC"};
  for (unsigned i = 0; i < 2 && !resources; ++i) {
    OSDictionary *match = IOService::serviceMatching(names[i]);
    resources = match ? IOService::waitForMatchingService(match, (i ? 1ull : 10ull) * kSecondScale) : nullptr;
    OSSafeReleaseNULL(match);
  }
  if (!resources) {
    note("stack: AppleUSBHostResources not up within 11 s");
    return false;
  }
  OSSafeReleaseNULL(resources);
  gNub = makeNub();
  if (!gNub) {
    note("nub: could not be made or attached");
    return false;
  }
  // sm8750.dtsi snps,usb2-lpm-disable (XHCI_HW_LPM_DISABLE): keep AppleUSBXHCI off USB 2.0 hardware LPM.
  gNub->setProperty("UsbHostControllerUSB2LPMPolicy", uint64_t(0), 32);
  gNub->registerService();
  for (unsigned i = 0; i < 100 && !gAppleXhci; ++i) {
    IOSleep(100);
    gAppleXhci = copyClient(gNub);
  }
  const char *client = gAppleXhci ? gAppleXhci->getMetaClass()->getClassName() : "none within 10 s";
  note("nub: client %s", client);
  return !strcmp(client, kControllerClass);
}

PortPins portSwitch();   // with the port, below: the two long waits of a session go on serving the firmware

volatile uint32_t gAppleStarted;
void appleStartThread(void *, wait_result_t)
{
  const bool ok = appleUp();
  __atomic_store_n(&gAppleStarted, ok ? 1u : 2u, __ATOMIC_RELEASE);
}
// appleUp() with the root ports traced meanwhile: Apple's driver resets and enumerates an attached device as soon as it runs. It is
// waited for to its own end (its two waits take 21 s at most): a start left behind would put Apple's driver on a returned controller.
bool appleUpTraced(const Xhci &x)
{
  __atomic_store_n(&gAppleStarted, 0u, __ATOMIC_RELEASE);
  thread_t t = nullptr;
  if (kernel_thread_start(appleStartThread, nullptr, &t) != KERN_SUCCESS) return false;
  thread_deallocate(t);
  while (!__atomic_load_n(&gAppleStarted, __ATOMIC_ACQUIRE)) {
    IOSleep(10);
    traceSample(x);
    portSwitch();
  }
  return __atomic_load_n(&gAppleStarted, __ATOMIC_ACQUIRE) == 1;
}

// The end of Apple's session: the nub terminated (Apple's family stops its devices and the controller), then halted and reset.
volatile uint32_t gAppleTerminated;
// How long Apple's stack gets to let its devices go; neither the gadget nor a display is served meanwhile. A choice: no stop took it.
constexpr uint32_t kAppleStopMs = 5000;
void appleTerminate(void *arg, wait_result_t)
{
  auto *nub = static_cast<Sm8750UsbHostNub *>(arg);
  const bool ok = nub->terminate(kIOServiceSynchronous);
  __atomic_store_n(&gAppleTerminated, ok ? 1u : 2u, __ATOMIC_RELEASE);
  nub->release();
}
// Whether Apple's stack let the last session's nub go; no session starts before it did.
bool appleGone()
{
  if (!gNub) return true;
  if (__atomic_load_n(&gAppleTerminated, __ATOMIC_ACQUIRE) != 1) return false;
  OSSafeReleaseNULL(gAppleXhci);
  OSSafeReleaseNULL(gNub);
  return true;
}
// Apple's driver is stopped with its interrupt still delivered (a device's slots and endpoints are torn down with commands whose
// completions are events), and the session's delivery is closed after it. The controller is halted and reset whatever Apple's stack
// answers: the port goes back to the device role in any case.
void appleDown(const Xhci &x)
{
  if (gNub) {
    __atomic_store_n(&gAppleTerminated, 0u, __ATOMIC_RELEASE);
    thread_t thread = nullptr;
    gNub->retain();
    if (kernel_thread_start(appleTerminate, gNub, &thread) == KERN_SUCCESS) {
      thread_deallocate(thread);
      const uint64_t end = nowMs() + kAppleStopMs;
      while (!__atomic_load_n(&gAppleTerminated, __ATOMIC_ACQUIRE) && nowMs() < end) {
        IOSleep(10);
        portSwitch();
      }
    } else {
      gNub->release();
    }
    note("usb-a2b Apple's stack %s", appleGone() ? "stopped" : "did NOT stop: the controller is taken from it");
  }
  if (!nubClose()) note("usb-a2b interrupt delivery drain unconfirmed");
  const StopResult st = xhciStop(gHal, x);
  note("xHCI stop: USBSTS %08x: %s", st.usbsts, st.ok ? "ok" : st.why);
}

// --------------------------------------------------------------------------------------------------------------- the port
struct Port {
  IOSimpleLock *lock;
  PortPins pins;               // under the lock, as the next three
  bool answer;                 // the firmware waits for the switches
  bool asleep, sleepPending;   // sleepPending: the power tree waits for the thread's answer
  volatile bool stale;         // the port changed since the pass began
  sm8750irq::Waiter wake;
  void (*display)(void *context, const Sm8750PortDisplay *port);
  void *displayContext;
};
Port gPort;

void portKick(bool stale)
{
  if (stale) __atomic_store_n(&gPort.stale, true, __ATOMIC_RELEASE);
  gPort.wake.kick();
}

extern "C" bool sm8750_usbc_wake_attach(void (*wake)(void *), void *ctx);
void usbcWake(void *) { portKick(false); }
// ErhaiPower's port notifications (Sm8750AdspContract.h), on its DSP thread. An interrupt alone moves no switch.
bool portEvent(void *, const uint8_t *data, uint32_t length)
{
  PortNotification n;
  if (!decodePort(data, length, n)) return false;
  IOSimpleLockLock(gPort.lock);
  const bool changed = gPort.pins.take(n);
  gPort.answer |= changed;
  IOSimpleLockUnlock(gPort.lock);
  portKick(changed);
  return changed;
}

// The port's facts, with the AUX switch set to them and the firmware answered: its port state machine stands until then.
PortPins portSwitch()
{
  using sm8750usbss::Aux;
  static bool routed;   // sbu is what the switch has
  static Aux sbu;
  IOSimpleLockLock(gPort.lock);
  const PortPins pins = gPort.pins;
  const bool answer = gPort.answer;
  gPort.answer = false;
  IOSimpleLockUnlock(gPort.lock);
  const Sm8750PortDisplay shown = pins.display(true);
  const Aux aux = !shown.lanes ? Aux::off : shown.orientation ? Aux::reverse : Aux::normal;
  if (!routed || aux != sbu) {
    const int e = routeSbu(aux);
    if (e) note("the SBU switch: error %d", e);
    routed = !e;
    sbu = aux;
  }
  if (answer) sm8750_port_done();
  return pins;
}

// Sleeps until woken or the deadline (ms since boot; 0: none), and ten minutes at most: nothing is lost by looking again.
void portWait(uint32_t seen, uint64_t deadline)
{
  constexpr uint64_t kMost = 600000;
  const uint64_t now = nowMs();
  gPort.wake.wait(seen, uint32_t(!deadline || deadline > now + kMost ? kMost : deadline > now ? deadline - now : 1));
}

// ---- Sm8750Dwc3 (UsbHandoff.h)
// The ask's answer: Sm8750Dwc3's state (kHoOff when it is not there or the switch is off on its side).
void dwc3Find()
{
  if (!gDwc3) {
    if (OSDictionary *match = IOService::serviceMatching("Sm8750Dwc3")) {
      gDwc3 = IOService::copyMatchingService(match);
      match->release();
    }
  }
}
uint32_t dwc3Ask(uint32_t ask, uint32_t waitMs)
{
  dwc3Find();
  if (!gDwc3) return sm8750usb::kHoOff;
  uint32_t state = sm8750usb::kHoOff;
  const IOReturn r = gDwc3->callPlatformFunction(sm8750usb::kHandoffFunction, false, reinterpret_cast<void *>(uintptr_t(ask)), &state,
                                                 reinterpret_cast<void *>(uintptr_t(waitMs)), nullptr);
  return r == kIOReturnSuccess ? state : uint32_t(sm8750usb::kHoOff);
}

bool sharedDomain()
{
  dwc3Find();
  sm8750usb::DomainInfo info;
  const bool ok = gDwc3 && gDwc3->callPlatformFunction(sm8750usb::kDomainFunction, false, &info, nullptr, nullptr, nullptr) == kIOReturnSuccess;
  if (!ok) note("the SMMU domain of Sm8750Dwc3 is not ready (bank %u ASID %u fault %08x)", info.bank, info.asid, info.fsr);
  return ok;
}

// ---- the live host session (the switch's "host")
struct LiveHost {
  bool active = false;
  bool usb3 = false;   // on the combo PHY's USB 3 half as well
  SwitchResult sw;
  Xhci x;
  uint64_t start = 0;
  unsigned sessions = 0;
  bool returned = true;   // the last one's controller runs the gadget again
};
LiveHost gLive;

// The core in the device role on the UTMI clock, and then nothing needs the USB 3 PHY.
void liveBack(LiveHost &h)
{
  if (h.sw.stores) deviceRole(h.sw);
  gPhy.off(kPhyUsb3);
  h.usb3 = false;
}

// Host mode now: the PHY, the switch, then Apple's xHCI on the nub. Null, or what did not work; the controller is stopped then.
// orientation: the plug's when USB 3 may have two lanes; -1 without. High speed needs no PHY of ours, so it remains when that fails.
const char *liveUp(LiveHost &h, int orientation)
{
  h.sessions++;
  h.usb3 = orientation >= 0 && gPhy.on(kPhyUsb3, false, orientation == 1);
  note("host session %u: %s%s", h.sessions, h.usb3 ? orientation ? "USB 3, reverse" : "USB 3, normal" : "high speed: ",
       h.usb3 ? "" : orientation < 0 ? "no lanes for USB 3" : gPhy.failure);
  traceStep(trace::kSwitch);
  if (!hostSwitchLogged(h.sw, h.usb3)) {
    liveBack(h);
    return "the role switch";
  }
  const char *failure = nullptr;
  h.x = readCaps(gHal);
  if (!h.x.sane) {
    failure = "the capability words are not an xHCI's";
  } else {
    traceStep(trace::kApple);
    if (!appleUpTraced(h.x)) failure = "Apple's driver did not start";
    const uint64_t op = opAt(h.x), readyEnd = nowMs() + 1000;
    while (!failure && (gHal.rd(op + kOpUsbSts) & kUsbStsHalted) && nowMs() < readyEnd) IOSleep(10);
    bool powered = true;
    for (unsigned i = 1; i <= h.x.maxPorts && !failure; ++i) powered &= !h.x.ppc || (gHal.rd(portscAt(h.x, i)) & kPortPp);
    if (!failure && (gHal.rd(op + kOpUsbSts) & kUsbStsHalted)) failure = "the controller does not run";
    if (!failure && !powered) failure = "a root port has no power";
    appleLine(h.x, failure ? "not ready" : "ready");
    if (failure) appleDown(h.x);
  }
  if (failure) {
    liveBack(h);
    return failure;
  }
  traceStep(trace::kAppleUp);
  gTraceFastUntil = nowMs() + 10000;
  h.active = true;
  h.start = nowMs();
  return nullptr;
}

void liveDown(LiveHost &h)
{
  if (!h.active) return;
  h.active = false;
  traceStep(trace::kReturn);
  note("host session %u ends after %llu s", h.sessions, (unsigned long long)((nowMs() - h.start) / 1000));
  appleLine(h.x, "at the end");
  appleDown(h.x);
  liveBack(h);
}

// The controller given back to Sm8750Dwc3. Whether the gadget runs again.
bool giveBack()
{
  gLive.returned = dwc3Ask(sm8750usb::kAskReclaim, 5000) == sm8750usb::kHoDevice;
  if (gLive.returned) gTrace.end();
  return gLive.returned;
}

// The controller borrowed from Sm8750Dwc3 and run as a host.
enum class Start : uint8_t { host, failed, busy };   // failed: not again on this connection; busy: ask again
Start hostStart(IOService *self, int vbus, int orientation)
{
  using namespace sm8750usb;
  if (!sharedDomain() || !appleGone()) return Start::busy;   // XNU ends a terminate after 15 s at most
  traceBegin(vbus);
  traceStep(trace::kRelease);
  uint32_t st = dwc3Ask(kAskRelease, 2000);
  // Not done in time: cancelled. A release the USB thread already took is waited out, and a released controller is lent (or reclaimed
  // below when the start fails), never left parked.
  if (st == kHoDevice || st == kHoReleasing) st = dwc3Ask(kAskCancel, 5000);
  if (st == kHoDevice || st == kHoStarting || st == kHoReclaiming) {
    gTrace.end();
    note("no host session yet: %s", handoffStateName(st));
    return Start::busy;
  }
  const bool lent = handoffCoreFree(true, st);
  const char *failure = lent ? nullptr : handoffStateName(st);
  if (!failure) {
    traceStep(trace::kReleased);
    failure = liveUp(gLive, orientation);
  }
  if (!failure) return Start::host;
  const char *role = giveBack() ? "device" : "no role";
  note("host session %u FAILED: %s; %s", gLive.sessions, failure, role);
  publishLoan(self, "failed", role);
  // Never lent: Sm8750Dwc3 itself had failed, which the return has just repaired.
  return !lent && gLive.returned ? Start::busy : Start::failed;
}

bool hostStop(IOService *self, const char *end)
{
  liveDown(gLive);
  const char *role = giveBack() ? "device" : "no role";
  note("host session %u: END %s, %s", gLive.sessions, end, role);
  publishLoan(self, end, role);
  return gLive.returned;
}

// The plug's side for USB 3's two lanes: 0, 1, or -1 when a display has all four or nobody knows. The firmware tells it with an
// alternate mode only; the PMIC's pin says it for any plug.
int usb3Orientation(const PortPins &pins)
{
  const uint8_t lanes = pins.displayLanes();
  if (lanes) return lanes == 4 ? -1 : pins.now.orientation;
  if (erhaiusb::orientationGpio < 0) return -1;
  return int(load(sm8750hw::kTlmm + 0x1000ull * unsigned(erhaiusb::orientationGpio) + 4) & 1);
}

// What the port's facts say, in the log and the registry when it changed.
void portLine(IOService *self, const sm8750ucsi::ConnectorStatus *s, const PortPins &pins, bool hosting)
{
  using namespace sm8750ucsi;
  static char last[240];
  if (!s && last[0]) return;   // the status is being read again after a notification: the next pass has it
  char line[sizeof last], partner[96] = "status not known", display[48] = "";
  if (s && !s->connected) strlcpy(partner, "empty", sizeof partner);
  else if (s)
    snprintf(partner, sizeof partner, "%s%s%s, %s, %s", partnerTypeName(s->partnerType), s->partnerFlags & kPartnerFlagUsb ? " (USB)" : "",
             s->partnerFlags & kPartnerFlagAltMode ? " (alt mode)" : "", s->provider ? "we source" : "we sink", powerModeName(s->powerMode));
  if (pins.now.pin) snprintf(display, sizeof display, ", DisplayPort pin %c%s", '@' + (pins.now.pin & 7), pins.hpd ? ", HPD" : "");
  snprintf(line, sizeof line, "%s; pins: %s%s%s; controller: %s", partner, muxName(pins.now.mux),
           pins.now.orientation == 0 ? ", normal" : pins.now.orientation == 1 ? ", reverse" : "", display,
           !hosting ? "device" : gLive.usb3 ? "USB 3 host" : "high-speed host");
  if (!strcmp(line, last)) return;
  strlcpy(last, line, sizeof last);
  note("port: %s", line);
  self->setProperty("sm8750-usbhost-port", line);
}

// Runs for the rest of the boot. A pass takes the facts, then sets the switch, then the display, then the USB session, whose start and
// stop take seconds: a display never waits for one that has not begun.
void portThread(IOService *self)
{
  sm8750_port_events(portEvent, nullptr);
  sm8750_usbc_wake_attach(usbcWake, nullptr);
  // Resolved while the gadget still runs: a missing class must never cost it.
  const bool hostable = controllerClassPresent();
  PortSession session;
  for (;;) {
    const uint32_t seen = gPort.wake.now();
    __atomic_store_n(&gPort.stale, false, __ATOMIC_RELEASE);
    IOSimpleLockLock(gPort.lock);
    const bool asleep = gPort.asleep, sleeping = gPort.sleepPending;
    gPort.sleepPending = false;
    IOSimpleLockUnlock(gPort.lock);

    const PortPins pins = portSwitch();
    const Sm8750PortDisplay shown = pins.display(!asleep);
    // A display on lanes a USB 3 session has, or on the other side of the plug: the session ends first, and begins again without them.
    if (gLive.usb3 && shown.awake && shown.lanes && !gPhy.fits(shown.lanes == 4, shown.orientation == 1)) {
      session.done(PortSession::Step::stop, hostStop(self, "the display's lanes"));
      session.later(nowMs());
    }
    if (const auto display = __atomic_load_n(&gPort.display, __ATOMIC_ACQUIRE)) display(gPort.displayContext, &shown);
    if (sleeping) {
      session.barred = false;   // a start that failed on the way to sleep says nothing about the connection
      self->acknowledgeSetPowerState();
    }

    if (!asleep && !sm8750_port_stale()) {
      const uint64_t now = nowMs();
      Sm8750UsbcObservation observed = {};
      sm8750_usbc_observation(&observed);
      const sm8750ucsi::ConnectorStatus read = sm8750ucsi::decodeStatus(observed.status, observed.status_bytes);
      const sm8750ucsi::ConnectorStatus *status = sm8750_usbc_observation_fresh(&observed, now) ? &read : nullptr;
      const erhaipower::UsbcPort *usbc = erhaipower::UsbcPort::find();
      const uint32_t presence = usbc ? usbc->read() : 0;
      const PortSession::Step step = hostable ? session.step(status, usbc ? &presence : nullptr, now) : PortSession::Step::none;
      if (step == PortSession::Step::start) {
        const Start started = hostStart(self, status ? int(status->provider) : -1, usb3Orientation(pins));
        if (started == Start::busy) session.later(nowMs() + 2000);
        else session.done(step, started == Start::host);
      } else if (step == PortSession::Step::stop) {
        session.done(step, hostStop(self, session.ended ? "unplug" : "role"));
      } else if (session.ended && !gLive.returned) {
        note("the controller asked back again: %s", giveBack() ? "device" : "no role");
      }
      portLine(self, status, pins, session.hosting);
    }

    // The start of an attached device, sampled for the trace.
    while (gLive.active && gPort.wake.now() == seen && nowMs() < gTraceFastUntil && (gTrace.step & trace::kStepMask) < trace::kDevice) {
      traceSample(gLive.x);
      gPort.wake.wait(seen, 20);
    }
    portWait(seen, asleep ? 0 : session.deadline());
  }
}

}  // namespace

// ------------------------------------------------------------------------------------------------------------ the service
class Sm8750UsbHost : public IOService {
  OSDeclareDefaultStructors(Sm8750UsbHost)
  static void thread(void *self, wait_result_t);
  static bool usbPublished(void *self, void *, IOService *usb, IONotifier *);

 public:
  IOService *probe(IOService *provider, SInt32 *score) override;
  bool start(IOService *provider) override;
  IOReturn setPowerState(unsigned long state, IOService *device) override;
  IOReturn callPlatformFunction(const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2, void *param3,
                                void *param4) override;
};

OSDefineMetaClassAndStructors(Sm8750UsbHost, IOService)

void sm8750_port_display(void (*pass)(void *context, const Sm8750PortDisplay *port), void *context)
{
  gPort.displayContext = context;
  __atomic_store_n(&gPort.display, pass, __ATOMIC_RELEASE);
  portKick(false);
}
void sm8750_port_kick() { portKick(false); }
bool sm8750_port_stale() { return __atomic_load_n(&gPort.stale, __ATOMIC_ACQUIRE); }
bool sm8750_port_phy(bool on, uint8_t lanes, uint8_t orientation)
{
  if (!on) gPhy.off(kPhyDisplay);
  else if (!gPhy.on(kPhyDisplay, lanes == 4, orientation == 1)) note("the display's PHY: %s", gPhy.failure);
  else return true;
  return !on;
}

// The platform's halt/restart and panic actions (IOPlatformActions.cpp; the property's number is the priority): an orderly halt or
// restart, or a panic, during a loan is marked in the trace before the reset, so the next boot tells them from a reset of its own.
// macOS runs the halt/restart actions at the shutdown's paging-off stage and again at the restart (IOPMrootDomain.cpp,
// handlePlatformHaltRestart); the panic actions only from the panic flow (IOPlatformExpert.cpp, PEHaltRestartInternal's panic
// types), and a restart that a panic began skips the halt actions, so both bits set is a panic after an orderly restart began.
IOReturn Sm8750UsbHost::callPlatformFunction(const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                            void *param3, void *param4)
{
  if (functionName && functionName->isEqualTo(kPanicAction)) {
    __atomic_store_n(&gTrace.write.panicking, true, __ATOMIC_RELEASE);
    gTrace.mark(trace::kPanicked);
    return kIOReturnSuccess;
  }
  if (functionName && functionName->isEqualTo(kHaltRestartAction)) {
    gTrace.mark(trace::kHalted);
    return kIOReturnSuccess;
  }
  return IOService::callPlatformFunction(functionName, waitForFunction, param1, param2, param3, param4);
}

IOService *Sm8750UsbHost::probe(IOService *provider, SInt32 *score)
{
  uint32_t on = 0;
  if (!PE_parse_boot_argn("sm8750-usbhost", &on, sizeof on) || !on || !OSDynamicCast(IOPlatformExpertDevice, provider)) return nullptr;
  return IOService::probe(provider, score);
}

bool Sm8750UsbHost::start(IOService *provider)
{
  if (!IOService::start(provider)) return false;
  IOSimpleLock *lock = IOSimpleLockAlloc();
  if (!lock) return false;
  gPort.lock = lock;
  setProperty(kPanicAction, 1000, 32);
  setProperty(kHaltRestartAction, 1000, 32);
  thread_t t = nullptr;
  if (kernel_thread_start(&Sm8750UsbHost::thread, this, &t) != KERN_SUCCESS) return false;
  thread_deallocate(t);
  sm8750power::join(this);
  if (OSDictionary *usb = serviceMatching("Sm8750Dwc3")) {
    addMatchingNotification(gIOPublishNotification, usb, usbPublished, this);
    usb->release();
  }
  registerService();   // installs the two actions
  return true;
}

// Sm8750Dwc3 gates the PHY's clocks when the system sleeps: a power child has acknowledged its own way down before that.
bool Sm8750UsbHost::usbPublished(void *self, void *, IOService *usb, IONotifier *)
{
  usb->addPowerChild(static_cast<Sm8750UsbHost *>(self));
  return true;
}

// The display lets go of the port's PHY before the system sleeps. The thread may be in a session's start or stop.
IOReturn Sm8750UsbHost::setPowerState(unsigned long state, IOService *)
{
  constexpr IOReturn kWorstUs = 30000000;
  const bool asleep = state == sm8750power::kOff;
  IOSimpleLockLock(gPort.lock);
  const bool changed = asleep != gPort.asleep;
  gPort.asleep = asleep;
  if (changed) gPort.sleepPending = asleep;
  IOSimpleLockUnlock(gPort.lock);
  if (changed) portKick(true);
  return changed && asleep ? kWorstUs : sm8750power::kAckNow;
}

void Sm8750UsbHost::thread(void *self, wait_result_t)
{
  thread_set_thread_name(current_thread(), "sm8750-usbhost");
  traceBoot(static_cast<Sm8750UsbHost *>(self));
  unmapRegion(gCore);
  unmapRegion(gCnfg);
  unmapRegion(gObsv);
  portThread(static_cast<Sm8750UsbHost *>(self));
}
