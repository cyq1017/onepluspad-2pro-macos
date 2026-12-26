// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Torch: the rear torch (the PM8550 flash LED module at SID 1 0xee00, both factory-wired LED pairs together). Facts and
// sources: FlashHw.h.
//   sm8750-torch=1  a read-only survey of the SPMI arbiter and the flash module, logged; the only store is the SPMI observer
//                   channel's read command.
//   sm8750-torch=2  the survey, then torch control: writes only to that peripheral, only TorchCore.h's allowlisted registers,
//                   each read back; off on the module's own fault and over-temperature bits, a requested time limit, system
//                   sleep and shutdown. Control: an IORegistry property set by root or the console user, or another driver's
//                   callPlatformFunction (Sm8750TorchClient.h).
// With sm8750-torch omitted or 0 the driver declines in probe() and maps nothing.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <LogLine.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMessage.h>
#include <libkern/libkern.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <Sm8750PowerContract.h>
#include "TorchSpmi.h"
#include <libkern/c++/OSData.h>
#include "../../common/privilege/CallerPrivilege.h"
#include "Sm8750TorchClient.h"

using namespace sm8750torch;
using sm8750spmi::Window;

extern "C" {
// Post-mortem breadcrumb (also in the console log): the last stage reached, negative when it failed there.
volatile int32_t sm8750_torch_stage = 0;
}

namespace {

struct Args {
  uint32_t level;
};
Args gArgs;

uint32_t bootArg(const char *name, uint32_t fallback)
{
  uint32_t v = fallback;
  if (!PE_parse_boot_argn(name, &v, sizeof v)) v = fallback;
  return v;
}

void readArgs()
{
  gArgs.level = bootArg("sm8750-torch", kDefaultLevel);
}

void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void note(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  erhai_log::vlogf("Sm8750Torch: ", fmt, ap);
  va_end(ap);
}

void stage(int32_t value, const char *what)
{
  sm8750_torch_stage = value;
  note("%s %d: %s", value < 0 ? "FAILED at stage" : "stage", value < 0 ? -value : value, what);
}

uint64_t nowMs()
{
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000;
}

inline uint32_t rd32(uintptr_t a)
{
  uint32_t v;
  __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
  return v;
}
inline void wr32(uintptr_t a, uint32_t v) { __asm__ volatile("str %w0, [%1]" ::"r"(v), "r"(a) : "memory"); }

// ------------------------------------------------------------------------------------------------------------ SPMI windows
struct Region {
  IOMemoryMap *map;
  uintptr_t va;
};
Region gCore, gCnfg, gObsv, gChnl;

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
// The observer channel's command word (a read request). No PMIC register is written through it.
void ioWr(void *, Window w, uint32_t offset, uint32_t value) { wr32(windowBase(w) + offset, value); }
void ioDelay(void *, unsigned us) { IODelay(us); }
const sm8750spmi::Io gIo = {nullptr, ioRd, ioWr, ioDelay};

// The flash APID's owner channel (level 2): the one page mapped, the only PMIC write path of this driver.
uint32_t chRd(void *, uint32_t offset) { return rd32(gChnl.va + offset); }
void chWr(void *, uint32_t offset, uint32_t value) { wr32(gChnl.va + offset, value); }
const ChnlIo gChnlIo = {nullptr, chRd, chWr, ioDelay};

SpmiPort gPort;
sm8750spmi::Arbiter gArbiter;
sm8750spmi::Apid gApid;
uint64_t gSpmiCore, gSpmiCnfg, gSpmiObsv;
Survey gSurvey;

// ------------------------------------------------------------------------------------------------------ the control state
struct Request {
  bool pending;
  unsigned ma, seconds;
  const char *source;
};
IOLock *gLock;
Request gReq;
Torch gTorch;          // under gLock
bool gReady;           // level 2 control is up (under gLock)
bool gPowerJoined;
char gState[128] = "starting";
unsigned gPublishedMa;   // under gLock

// ------------------------------------------------------------------------------------------------------------ the report
void reportSurvey(const Survey &s)
{
  note("flash: revision %#04x type %#04x subtype %#04x: %s%s", s.revision, s.type, s.subtype,
       !s.flash ? "NOT a flash LED module (type 0x18 expected); nothing more read" : subtypeName(s.subtype),
       s.flash && !s.fourChannel ? " (not decoded: this driver knows the four-channel layout only)" : "");
  if (!s.flash) return;
  for (unsigned row = 0; row < 256; row += 16) {
    char line[64];   // "raw xx:" and 16 bytes of " xx"
    const int prefix = snprintf(line, sizeof line, "raw %02x:", row);
    if (prefix < 0) continue;
    size_t at = size_t(prefix);
    for (unsigned i = row; i < row + 16; ++i) {
      const int wrote = s.valid[i] ? snprintf(line + at, sizeof line - at, " %02x", s.reg[i])
                                  : snprintf(line + at, sizeof line - at, " --");
      if (wrote > 0) at += size_t(wrote);
    }
    note("%s", line);
  }
  if (!s.fourChannel) return;
  const uint8_t clamp = s.reg[kRegTorchClamp] & kClampMask;
  note("flash: module %s (%02x), channels on %02x, 5 mA steps %02x, torch clamp %u (%u mA a channel), otst thresholds %u/%u",
       s.moduleEn() ? "ENABLED" : "off", s.reg[kRegModuleEn], s.chanEn(), s.reg[kRegIres] & 0x0f, clamp, (clamp + 1u) * 5u,
       s.reg[kRegThermThrsh1] & kThrshMask, s.reg[kRegThermThrsh2] & kThrshMask);
  for (unsigned ch = 0; ch < kChannels4ch; ++ch) {
    const ChannelView v = s.channel(ch);
    const unsigned ua = v.ua();
    note("flash ch%u%s: itarget %u (%u.%u mA in %s steps) strobe %02x (%s) timer %02x (%s)%s", ch,
         (kSm8750ChannelMask & (1u << ch)) ? " (erhai's lamp)" : " (not wired on erhai)", v.itarget, ua / 1000, ua % 1000 / 100,
         v.torchSteps ? "5 mA" : "12.5 mA", v.strobe, strobeName(v.strobe), v.timer,
         (v.timer & kTimerEnable) ? "safety timer on" : "safety timer off", v.on ? ", ON" : "");
  }
  const Faults f = s.faults();
  note("flash status1 %02x status2 %02x status3 %02x rt %02x: %s%s%s%s%s%s%s", s.reg[kRegStatus1], s.reg[kRegStatus2],
       s.reg[kRegStatus3], s.reg[kRegIntRtSts], f.any() ? "" : "no fault on erhai's channels", f.shortCircuit ? "SHORT " : "",
       f.open ? "OPEN " : "", f.timeout ? "TIMER-EXPIRED " : "", f.thermal ? "OVER-TEMPERATURE " : "",
       f.current ? "CURRENT-LIMIT " : "", f.voltage ? "LOW-SUPPLY" : "");
}

void summary(const Survey &s, const char *refusal, char *out, unsigned size)
{
  if (!s.flash) {
    snprintf(out, size, "no flash module at 0x1ee (APID %d, type %02x)", gApid.apid, s.type);
    return;
  }
  snprintf(out, size, "%s rev %02x %s; APID %d owner EE %u; ch0/ch1 itarget %u/%u ires %02x clamp %u; status %02x %02x %02x; %s",
           s.fourChannel ? "4ch" : "other", s.revision, s.lit() ? "LIT" : s.moduleEn() ? "module-on" : "off", gApid.apid, gApid.owner,
           s.reg[kRegItarget0] & kItargetMask, s.reg[kRegItarget0 + 1] & kItargetMask, s.reg[kRegIres] & 0x0f,
           s.reg[kRegTorchClamp] & kClampMask, s.reg[kRegStatus1], s.reg[kRegStatus2], s.reg[kRegStatus3],
           refusal ? "not writable" : "writable");
}

void logOutcome(const char *what, const Torch::Outcome &o, unsigned askedMa)
{
  const StepResult &r = o.steps;
  if (o.reason != Reason::none && o.reason != Reason::user && r.ok && !r.writes && !o.cleanedUp) {
    note("refused (%s): %s; nothing written%s", what, reasonName(o.reason), o.lit ? ", the torch stays as it was" : "");
    return;
  }
  if (o.lit && r.ok) {
    note("on: %u mA (4 x %u mA, itarget %u, clamp %u) for %s; %u writes, %u read back; status %02x %02x %02x rt %02x, enables %02x %02x",
         o.ma, o.ma / 4, itargetForMa(o.ma), clampForMa(kHardMaxMa), what, r.writes, r.readbacks, o.live.status1,
         o.live.status2, o.live.status3, o.live.rt, o.live.moduleEn, o.live.chanEn);
    if (askedMa && askedMa != o.ma)
      note("on: %u mA asked, %u mA set (the limit is %u mA%s, 5 mA steps a channel)", askedMa, o.ma, o.ceilingMa,
           o.ceilingMa < kHardMaxMa ? " after the module's over-temperature derating" : "");
    return;
  }
  note("%s (%s): %s; %u writes, %u read back%s", o.lit ? "unchanged" : "off", what, reasonName(o.reason), r.writes, r.readbacks, r.ok ? "" : "; A STEP FAILED");
  if (!r.ok && r.why)
    note("failed step: register %#04x wanted %02x read %02x: %s (refused %u)", r.failedReg, r.failedWant, r.failedGot, r.why, r.refused);
  if (o.cleanedUp) {
    const StepResult &off = o.cleanup;
    note("explicit off after failed activation: %u writes, %u read back%s", off.writes, off.readbacks,
         off.ok ? "" : "; OFF UNCONFIRMED");
    if (!off.ok)
      note("failed off step: register %#04x wanted %02x read %02x: %s", off.failedReg, off.failedWant, off.failedGot, off.why);
  }
}

void publishState(IOService *self)
{
  IOLockLock(gLock);
  self->setProperty(kPropertyState, gState);
  self->setProperty(kPropertyLit, gTorch.lit());
  self->setProperty(kPropertyMa, gTorch.ma(), 32);
  const bool changed = gTorch.ma() != gPublishedMa;
  gPublishedMa = gTorch.ma();
  IOLockUnlock(gLock);
  if (changed) self->messageClients(kIOMessageServicePropertyChange, const_cast<char *>(kPropertyMa));
}

void queueLocked(unsigned ma, unsigned seconds, const char *source)
{
  gReq.pending = true;
  gReq.ma = ma;
  gReq.seconds = seconds;
  gReq.source = source ? source : "?";
  IOLockWakeup(gLock, &gReq, false);
}

}  // namespace

// ------------------------------------------------------------------------------------------------------------ the service
class Sm8750Torch : public IOService {
  OSDeclareDefaultStructors(Sm8750Torch)
  void run();
  void serve();
  void offNow(Reason why, const char *what);
  static void thread(void *self, wait_result_t);

 public:
  using IOService::callPlatformFunction;
  IOService *probe(IOService *provider, SInt32 *score) override;
  bool start(IOService *provider) override;
  IOReturn setProperties(OSObject *properties) override;
  IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4) override;
  IOReturn setPowerState(unsigned long state, IOService *device) override;
  void systemWillShutdown(IOOptionBits specifier) override;
};

OSDefineMetaClassAndStructors(Sm8750Torch, IOService)

IOService *Sm8750Torch::probe(IOService *provider, SInt32 *score)
{
  readArgs();
  if (!gArgs.level || !OSDynamicCast(IOPlatformExpertDevice, provider)) return nullptr;
  return IOService::probe(provider, score);
}

bool Sm8750Torch::start(IOService *provider)
{
  if (!IOService::start(provider)) return false;
  IORegistryEntry *board = IORegistryEntry::fromPath("/chosen/erhai-torch", gIODTPlane);
  if (!board) return false;
  auto read = [&](const char *name, uint64_t &value) {
    auto *data = OSDynamicCast(OSData, board->getProperty(name));
    if (!data || data->getLength() != 8) return false;
    const uint8_t *b = static_cast<const uint8_t *>(data->getBytesNoCopy());
    value = 0;
    for (unsigned i = 0; i < 8; ++i) value |= uint64_t(b[i]) << (i * 8);
    return true;
  };
  uint64_t sid, base, mask, maxMa;
  bool valid = read("sid", sid) && read("base", base) && read("channel-mask", mask) &&
      read("max-milliamps", maxMa) && read("spmi-core", gSpmiCore) &&
      read("spmi-config", gSpmiCnfg) && read("spmi-observer", gSpmiObsv) &&
      read("spmi-channels", kSpmiChnls);
  board->release();
  if (!valid || sid > 15 || base > 0xffff || (base & 255) || mask != kSm8750ChannelMask || maxMa != kHardMaxMa) return false;
  kSid = uint32_t(sid); kBase = uint32_t(base); kPpid = uint16_t(sid << 8 | base >> 8);
  note("start: sm8750-torch=%u (PM8550 SID %u flash %#x, PPID %#x)", gArgs.level, kSid, kBase, kPpid);
  if (gArgs.level > 2) {
    note("sm8750-torch=%u: only levels 1 and 2 exist; running 2", gArgs.level);
    gArgs.level = 2;
  }
  if (gArgs.level == 1) note("level 1: loads only, nothing written (the SPMI observer's read command is the only store)");
  setProperty("sm8750-torch", gArgs.level, 32);
  gLock = IOLockAlloc();
  if (!gLock) {
    stage(-1, "no lock; nothing done");
    return true;
  }
  if (gArgs.level >= 2) gPowerJoined = sm8750power::join(this) == kIOReturnSuccess;
  thread_t t = nullptr;
  if (kernel_thread_start(&Sm8750Torch::thread, this, &t) != KERN_SUCCESS) {
    stage(-1, "no thread; nothing done");
    return true;
  }
  thread_deallocate(t);
  registerService();                               // erhai-torch and other drivers find it by class
  return true;
}

void Sm8750Torch::thread(void *self, wait_result_t)
{
  thread_set_thread_name(current_thread(), "sm8750-torch");
  static_cast<Sm8750Torch *>(self)->run();
}

void Sm8750Torch::run()
{
  stage(1, "SPMI: the arbiter and the flash module's APID (read only)");
  using namespace sm8750spmi;
  if (!mapRegion(gCore, gSpmiCore, kSpmiCoreBytes) || !mapRegion(gCnfg, gSpmiCnfg, kSpmiCnfgBytes) ||
      !mapRegion(gObsv, gSpmiObsv, kSpmiObsvBytes)) {
    stage(-1, "the SPMI arbiter windows do not map");
    return;
  }
  gArbiter = spmiArbiter(gIo);
  if (!gArbiter.v7) {
    note("spmi: arbiter version %#x, %u APIDs: not the v7 layout", gArbiter.version, gArbiter.count);
    stage(-1, "not the SPMI arbiter v7; nothing read");
    return;
  }
  gApid = spmiFindApid(gIo, gArbiter, kPpid);
  note("spmi: arbiter %#x, %u APIDs; flash PPID %#x: APID %d, owner EE %u%s", gArbiter.version, gArbiter.count, kPpid, gApid.apid,
       gApid.owner, gApid.apid < 0 ? " (NOT in the map)" : gApid.owner == 0 ? " (this processor: writes possible)" : " (another EE: our writes would be refused)");
  if (gApid.apid < 0) {
    stage(-1, "the flash module is not in the APID map");
    return;
  }
  gPort.io = &gIo;
  gPort.apid = gApid.apid;

  stage(2, "the flash module's registers over the observer channel (read only)");
  gSurvey = survey(portBus(gPort));
  reportSurvey(gSurvey);
  const char *refusal = writeRefusal(gSurvey, gApid.apid, gApid.owner);
  if (!refusal && gArgs.level >= 2 && !gPowerJoined) refusal = "could not register for synchronous power-off";
  char line[200];
  summary(gSurvey, refusal, line, sizeof line);
  setProperty(kPropertySurvey, line);
  note("summary: %s", line);
  {   // the SPMI lock every kext shares (Sm8750Spmi.h): this kext's transactions and waits, and every kext's
    char lockLine[360];
    sm8750spmi::format(lockLine, sizeof lockLine);
    note("%s", lockLine);
  }

  if (gArgs.level < 2) {
    stage(3, "done");
    note("done: %u observer reads (%u failed), 0 PMIC writes", gPort.reads, gPort.readFailures);
    IOLockLock(gLock);
    snprintf(gState, sizeof gState, "unavailable: read-only survey (sm8750-torch=1)");
    IOLockUnlock(gLock);
    publishState(this);
    unmapRegion(gCore);
    unmapRegion(gCnfg);
    unmapRegion(gObsv);
    return;
  }

  stage(3, "level 2: torch control (writes to the flash module only, each read back)");
  if (refusal || !mapRegion(gChnl, kSpmiChnls + uint64_t(kChnlStride) * uint32_t(gApid.apid), 0x20)) {
    note("level 2 refused: %s; the survey above is all this boot does", refusal ? refusal : "the APID's write channel does not map");
    IOLockLock(gLock);
    snprintf(gState, sizeof gState, "unavailable: %s", refusal ? refusal : "no write channel");
    IOLockUnlock(gLock);
    publishState(this);
    stage(-3, "no control");
    return;
  }
  gPort.chnl = &gChnlIo;
  IOLockLock(gLock);
  gTorch.configure(portBus(gPort));
  gReady = true;
  const Torch::Outcome o = gTorch.checkBootState(nowMs(), gSurvey);
  gTorch.describe(nowMs(), gState, sizeof gState);
  IOLockUnlock(gLock);
  note("level 2: torch control on all four channels, %u mA unless asked otherwise; writes only to PPID %#x, %u allowlisted "
       "registers", kOnMa, kPpid, unsigned(sizeof kWritable / sizeof kWritable[0]));
  if (o.reason == Reason::bootFoundOn) logOutcome("it was lit when the driver started", o, 0);
  publishState(this);
  serve();
}

// The control loop: requests as they come; while lit, a poll every second (the time limit, the guard).
void Sm8750Torch::serve()
{
  uint64_t lastLogMs = 0;
  uint8_t lastStatus[3] = {0, 0, 0};
  for (;;) {
    IOLockLock(gLock);
    if (!gReq.pending) {
      uint64_t deadline = 0;
      const bool active = gTorch.operational() && (gTorch.lit() || gTorch.needsOff());
      const uint64_t now = nowMs();
      const uint64_t due = gTorch.deadlineMs();
      const unsigned wait = gTorch.lit() && due < now + 1000 ? (due > now ? unsigned(due - now) : 1) : 1000;
      clock_interval_to_deadline(active ? wait : 60000, kMillisecondScale, &deadline);
      IOLockSleepDeadline(gLock, &gReq, deadline, THREAD_UNINT);
    }
    const bool work = gTorch.operational() && (gReq.pending || gTorch.lit() || gTorch.needsOff());
    IOLockUnlock(gLock);
    if (!work) continue;

    IOLockLock(gLock);
    const uint64_t now = nowMs();
    const Request r = gReq;
    gReq.pending = false;
    Torch::Outcome o;
    bool acted = false, polled = false;
    if (r.pending && gTorch.operational()) {
      o = gTorch.request(now, r.ma, r.seconds);
      acted = true;
    } else if (gTorch.operational() && (gTorch.lit() || gTorch.needsOff())) {
      o = gTorch.poll(now);
      polled = true;
    }
    gTorch.describe(now, gState, sizeof gState);
    char state[sizeof gState];
    strlcpy(state, gState, sizeof state);
    IOLockUnlock(gLock);

    if (acted) {
      char what[96];
      snprintf(what, sizeof what, "%s, %u mA %u s", r.source, r.ma, r.seconds);
      logOutcome(what, o, r.ma);
      lastLogMs = now;
      lastStatus[0] = o.live.status1;
      lastStatus[1] = o.live.status2;
      lastStatus[2] = o.live.status3;
    } else if (polled) {
      if (!o.lit) {
        logOutcome("guard", o, 0);
      } else if (now - lastLogMs >= 30000 || o.live.status1 != lastStatus[0] || o.live.status2 != lastStatus[1] ||
                 o.live.status3 != lastStatus[2]) {
        note("lit: %s; status %02x %02x %02x rt %02x enables %02x %02x", state, o.live.status1, o.live.status2, o.live.status3,
             o.live.rt, o.live.moduleEn, o.live.chanEn);
        lastLogMs = now;
        lastStatus[0] = o.live.status1;
        lastStatus[1] = o.live.status2;
        lastStatus[2] = o.live.status3;
      }
    }
    publishState(this);
  }
}

// Verify OFF synchronously before acknowledging the power transition.
void Sm8750Torch::offNow(Reason why, const char *what)
{
  if (!gLock) return;
  IOLockLock(gLock);
  gReq.pending = false;
  const bool act = gReady && (gTorch.lit() || gTorch.needsOff());
  const Torch::Outcome o = gTorch.quiesce(nowMs(), why);
  if (act) gTorch.describe(nowMs(), gState, sizeof gState);
  IOLockUnlock(gLock);
  if (act) {
    if (why == Reason::sleep && !o.steps.ok)
      sm8750power::cancelSystemSleep(kServiceClass, "torch OFF unconfirmed");
    logOutcome(what, o, 0);
    publishState(this);
  }
}

IOReturn Sm8750Torch::setPowerState(unsigned long state, IOService *)
{
  if (state == sm8750power::kOff) offNow(Reason::sleep, "system sleep");
  else if (state == sm8750power::kOn && gLock) {
    IOLockLock(gLock);
    gTorch.resume();
    IOLockWakeup(gLock, &gReq, false);
    IOLockUnlock(gLock);
  }
  return sm8750power::kAckNow;
}

void Sm8750Torch::systemWillShutdown(IOOptionBits specifier)
{
  offNow(Reason::shutdown, "shutdown or restart");
  IOService::systemWillShutdown(specifier);
}

// A request of root or the console user (IORegistryEntrySetCFProperties): "sm8750-torch-set" = mA (0 off) or a boolean, "sm8750-torch-seconds"
// optional. Queued for the thread; the result is in "sm8750-torch-state".
IOReturn Sm8750Torch::setProperties(OSObject *properties)
{
  OSDictionary *d = OSDynamicCast(OSDictionary, properties);
  if (!d) return kIOReturnBadArgument;
  OSObject *set = d->getObject(kPropertySet);
  if (!set) return kIOReturnUnsupported;
  if (gArgs.level < 2 || !gLock) return kIOReturnUnsupported;
  if (callerPrivilege(current_task()) == CallerPrivilege::None) return kIOReturnNotPrivileged;
  unsigned ma;
  if (OSNumber *n = OSDynamicCast(OSNumber, set)) ma = boundedRequest(n->unsigned64BitValue(), kHardMaxMa);
  else if (OSBoolean *b = OSDynamicCast(OSBoolean, set)) ma = b->isTrue() ? kOnMa : 0;
  else return kIOReturnBadArgument;
  OSObject *duration = d->getObject(kPropertySeconds);
  OSNumber *seconds = OSDynamicCast(OSNumber, duration);
  if (duration && !seconds) return kIOReturnBadArgument;
  IOLockLock(gLock);
  const bool ready = gReady && gTorch.operational();
  if (ready) queueLocked(ma, seconds ? boundedRequest(seconds->unsigned64BitValue(), UINT32_MAX) : 0, "setProperties");
  IOLockUnlock(gLock);
  return ready ? kIOReturnSuccess : kIOReturnNotReady;
}

IOReturn Sm8750Torch::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
  const bool set = name && name->isEqualTo(kFunctionSet), toggle = name && name->isEqualTo(kFunctionToggle),
             status = name && name->isEqualTo(kFunctionStatus);
  if (!set && !toggle && !status) return IOService::callPlatformFunction(name, wait, p1, p2, p3, p4);
  if (!gLock) return kIOReturnNotReady;
  if (status) {
    char *out = static_cast<char *>(p1);
    const size_t size = size_t(uintptr_t(p2));
    if (!out || !size) return kIOReturnBadArgument;
    IOLockLock(gLock);
    strlcpy(out, gState, size);
    IOLockUnlock(gLock);
    return kIOReturnSuccess;
  }
  IOLockLock(gLock);
  const bool ready = gReady && gTorch.operational();
  if (ready) {
    if (set)
      queueLocked(boundedRequest(uintptr_t(p1), kHardMaxMa), boundedRequest(uintptr_t(p2), UINT32_MAX),
                  p3 ? static_cast<const char *>(p3) : "a driver");
    else {
      const bool lit = gReq.pending ? gReq.ma != 0 : gTorch.lit();
      queueLocked(lit ? 0 : kOnMa, 0, p1 ? static_cast<const char *>(p1) : "a driver");
    }
  }
  IOLockUnlock(gLock);
  return ready ? kIOReturnSuccess : kIOReturnNotReady;
}
