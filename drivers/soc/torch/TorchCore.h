// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sm8750Torch's portable part: the SPMI write channel, the survey of the PM8550 flash module, the only writes the driver makes (an
// allowlist of that peripheral's registers, each written read-modify-write under its mask and read back), the torch on/off
// sequences, and the guard that turns it off (a requested time limit, the module's own fault and over-temperature bits, a lost
// or unreadable state). No I/O of its own: reads and writes go through a Bus the kext or the host test gives.
#ifndef SM8750_TORCH_CORE_H
#define SM8750_TORCH_CORE_H
#include <stdint.h>
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#include <string.h>
#endif
#include "FlashHw.h"
#include "Sm8750Spmi.h"   // the SPMI lock and the transactions every kext shares

namespace sm8750torch {

// ------------------------------------------------------------------------------------------------- the SPMI write channel
// The write channel of one APID: its 0x20 bytes at chnls + 0x1000 * APID (the kext maps that one page and nothing else of the
// channel window). rd/wr take an offset into the channel.
struct ChnlIo {
  void *ctx;
  uint32_t (*rd)(void *ctx, uint32_t offset);
  void (*wr)(void *ctx, uint32_t offset, uint32_t value);
  void (*delayUs)(void *ctx, unsigned us);
};

enum class WriteResult : uint8_t { ok, error, timeout };

// One register write of one byte (spmi-pmic-arb v7: the data first, then the command; status bit 0 done, bits 1-3 failure): the
// transaction is Sm8750Spmi.h's, under the SPMI lock every kext shares.
inline WriteResult spmiWriteByte(const ChnlIo &io, uint8_t reg, uint8_t value, uint32_t *status = nullptr)
{
  return WriteResult(uint8_t(sm8750spmi::write([&](uint32_t off) { return io.rd(io.ctx, off); },
                                               [&](uint32_t off, uint32_t v) { io.wr(io.ctx, off, v); },
                                               [&](unsigned us) { io.delayUs(io.ctx, us); }, reg, &value, 1, status)));
}

// ------------------------------------------------------------------------------------------------------------- the bus
// read: bytes (1..8) from reg over the observer channel; write: one byte over the owner channel (null at level 1).
struct Bus {
  void *ctx = nullptr;
  bool (*read)(void *ctx, uint8_t reg, uint8_t *value, unsigned bytes) = nullptr;
  bool (*write)(void *ctx, uint8_t reg, uint8_t value) = nullptr;
};

// ------------------------------------------------------------------------------------------------------- level 1: survey
// The byte ranges level 1 reads (8 bytes a read): the peripheral's whole 256 bytes. The first T2 boots read only the ranges the
// sources name; the rest (0x20-0x37, 0x50-0x77, 0x80-0xe7) had never been read when the torch lit no light with every named
// register correct, so the survey now covers everything the peripheral decodes (a 256-byte region; reads only).
struct Range {
  uint8_t start, bytes;
};
constexpr Range kSurveyRanges[] = {
    {0x00, 32}, {0x20, 32}, {0x40, 32}, {0x60, 32}, {0x80, 32}, {0xa0, 32}, {0xc0, 32}, {0xe0, 32},
};

struct Survey {
  bool identity = false;     // TYPE/SUBTYPE/REVISION answered
  bool flash = false;        // TYPE = 0x18
  bool fourChannel = false;  // SUBTYPE = 0x07: the layout FlashHw.h describes
  bool complete = false;     // every range answered
  uint8_t revision = 0, type = 0, subtype = 0;
  uint8_t reg[256] = {};
  bool valid[256] = {};
  unsigned reads = 0, failures = 0;

  // The four-channel decode (meaningful with fourChannel).
  bool moduleEn() const { return reg[kRegModuleEn] & kModuleEnBit; }
  uint8_t chanEn() const { return reg[kRegChanEn] & 0x0f; }
  bool lit() const { return moduleEn() && (chanEn() & kSm8750ChannelMask); }
  ChannelView channel(unsigned ch) const
  {
    ChannelView v;
    v.itarget = reg[kRegItarget0 + ch] & kItargetMask;
    v.strobe = reg[kRegStrobe0 + ch] & kStrobeMask;
    v.timer = reg[kRegTimer0 + ch];
    v.torchSteps = reg[kRegIres] & (1u << ch);
    v.on = chanEn() & (1u << ch);
    return v;
  }
  Faults faults() const { return decodeFaults(reg[kRegStatus1], reg[kRegStatus2], reg[kRegStatus3], kSm8750ChannelMask); }
};

inline Survey survey(const Bus &bus, bool stopOnFailure = false)
{
  Survey s;
  uint8_t id[8] = {};
  ++s.reads;
  if (!bus.read(bus.ctx, 0x00, id, 8)) {
    ++s.failures;
    return s;
  }
  s.identity = true;
  s.revision = id[kRegRevision];
  s.type = id[kRegType];
  s.subtype = id[kRegSubtype];
  s.flash = s.type == kTypeFlash;
  s.fourChannel = s.flash && s.subtype == kSubtype4ch;
  if (!s.flash) return s;   // not the flash module: nothing more is read
  s.complete = true;
  for (const Range &r : kSurveyRanges) {
    for (unsigned at = r.start; at < unsigned(r.start) + r.bytes; at += 8) {
      uint8_t b[8] = {};
      ++s.reads;
      if (!bus.read(bus.ctx, uint8_t(at), b, 8)) {
        ++s.failures;
        s.complete = false;
        if (stopOnFailure) return s;
        continue;
      }
      for (unsigned i = 0; i < 8; ++i) {
        s.reg[at + i] = b[i];
        s.valid[at + i] = true;
      }
    }
  }
  return s;
}

// Why level 2 must not write, or nullptr. ownerEe: the owner of the flash APID (cnfg); the arbiter drops another EE's writes.
// channels: the channels this driver drives (kSm8750ChannelMask normally; the probe may name another pair).
inline const char *writeRefusal(const Survey &s, int apid, uint32_t ownerEe, uint8_t channels = kSm8750ChannelMask)
{
  if (apid < 0) return "the flash module's PPID 0x1ee is not in the SPMI arbiter's APID map";
  if (ownerEe != 0) return "the flash APID belongs to another execution environment (owner EE is not 0): the arbiter refuses our writes";
  if (!s.identity) return "the module did not answer the identity read";
  if (!s.flash) return "TYPE is not 0x18: not a flash LED module";
  if (!s.fourChannel) return "SUBTYPE is not 0x07: not the four-channel layout this driver knows";
  if (!s.complete) return "part of the survey did not read: the state is not known";
  if (s.chanEn() & uint8_t(~channels) & 0x0f) return "a channel outside this driver's set is enabled: someone else drives this module";
  return nullptr;
}

// ----------------------------------------------------------------------------------------------- level 2: the writes
// Every register level 2 may write and the bits it may change in it. Nothing else is ever written (Controller::put refuses).
// All four sinks are wired in two pairs on this board.
struct Writable {
  uint8_t reg, mask;
};
constexpr Writable kWritable[] = {
    {kRegTimer0 + 0, 0xff},  {kRegTimer0 + 1, 0xff},  {kRegTimer0 + 2, 0xff},  {kRegTimer0 + 3, 0xff},
    {kRegItarget0 + 0, kItargetMask}, {kRegItarget0 + 1, kItargetMask}, {kRegItarget0 + 2, kItargetMask},
    {kRegItarget0 + 3, kItargetMask}, {kRegModuleEn, kModuleEnBit}, {kRegIres, 0x0f},
    {kRegStrobe0 + 0, kStrobeMask}, {kRegStrobe0 + 1, kStrobeMask}, {kRegStrobe0 + 2, kStrobeMask},
    {kRegStrobe0 + 3, kStrobeMask}, {kRegChanEn, 0x0f}, {kRegTorchClamp, kClampMask},
    {kRegThermThrsh1, kThrshMask}, {kRegThermThrsh2, kThrshMask},
};
inline bool writable(uint8_t reg, uint8_t mask)
{
  if (!mask) return false;
  for (const Writable &w : kWritable)
    if (w.reg == reg) return (mask & ~w.mask) == 0;
  return false;
}

// The faults as one word list for a log line ("none" when there is none).
inline void formatFaults(const Faults &f, char *out, unsigned size)
{
  if (!f.any()) {
    snprintf(out, size, "none");
    return;
  }
  unsigned at = 0;
  const char *parts[] = {"SHORT", "OPEN", "TIMER-EXPIRED", "OVER-TEMPERATURE", "CURRENT-LIMIT", "LOW-SUPPLY"};
  const bool have[] = {f.shortCircuit, f.open, f.timeout, f.thermal, f.current, f.voltage};
  for (unsigned i = 0; i < 6; ++i) {
    if (!have[i] || at + 1 >= size) continue;
    if (at) out[at++] = ' ';
    at += unsigned(snprintf(out + at, size - at, "%s", parts[i]));
    if (at >= size) at = size - 1;
  }
  out[size - 1] = 0;
}

constexpr unsigned kDefaultLevel = 0;
// sm8750-erhai.dts: two LED pairs, led-max-microamp 500000 each. An on without its own current lights the full rating; torch mode
// has no safety timer (Linux qcom-flash-led sets none either), so a request without a duration stays on until turned off.
constexpr unsigned kHardMaxMa = kFactoryTorchMaxMa;
constexpr unsigned kOnMa = kHardMaxMa;
// leds-qcom-flash.c: the lowest over-temperature thresholds of the four-channel module (OTST1 3 on revision 0x01, else 0; OTST2
// 0) and the total current allowed when the module reports OTST1 or OTST2 at them.
constexpr uint8_t kRevisionV0p1 = 0x01, kOtst1MinV0p1 = 3, kOtst1Min = 0, kOtst2Min = 0;
constexpr unsigned kOtst1CeilingMa = 1000, kOtst2CeilingMa = 500;
inline unsigned clampMa(unsigned ma, unsigned maxMa)
{
  if (maxMa > kHardMaxMa) maxMa = kHardMaxMa;
  if (maxMa < kTorchMinMa) maxMa = kTorchMinMa;
  return ma < kTorchMinMa ? kTorchMinMa : ma > maxMa ? maxMa : ma;
}

// Clamp at the ABI width so oversized arguments cannot wrap to OFF or to the default timeout.
constexpr unsigned boundedRequest(uint64_t value, unsigned limit)
{
  return value > limit ? limit : unsigned(value);
}

struct StepResult {
  bool ok = true;
  unsigned writes = 0, readbacks = 0, refused = 0;
  uint8_t failedReg = 0, failedWant = 0, failedGot = 0;
  const char *why = nullptr;   // the first failure
};

class Controller {
 public:
  Controller() = default;
  explicit Controller(const Bus &bus) { setBus(bus); }
  void setBus(const Bus &bus) { bus_ = bus; }

  // The survey's bytes as the last known values (a masked write whose read fails merges into these, so off() still writes).
  void seed(const Survey &s)
  {
    for (unsigned i = 0; i < 256; ++i)
      if (s.valid[i]) remember(uint8_t(i), s.reg[i]);
  }

  // A masked write: read (unless the mask is the whole byte), merge, write and compare the read-back.
  bool put(StepResult &r, uint8_t reg, uint8_t mask, uint8_t value)
  {
    return putMasked(r, reg, mask, value, false);
  }

 private:
  bool putMasked(StepResult &r, uint8_t reg, uint8_t mask, uint8_t value, bool emergencyOff)
  {
    if (!writable(reg, mask) || (value & ~mask) || !bus_.write || !authorized(reg, mask)) {
      ++r.refused;
      return fail(r, reg, value, 0, "a write outside the allowlist was refused");
    }
    uint8_t old = 0;
    if (mask != 0xff) {
      if (bus_.read(bus_.ctx, reg, &old, 1)) remember(reg, old);
      else if (emergencyOff && known_[reg]) old = cache_[reg];
      else return fail(r, reg, value, 0, "the read before a masked write failed");
    }
    const uint8_t next = uint8_t((old & ~mask) | value);
    if (!bus_.write(bus_.ctx, reg, next)) return fail(r, reg, value, 0, "the SPMI write failed (status error or timeout)");
    ++r.writes;
    remember(reg, next);
    uint8_t back = 0;
    if (!bus_.read(bus_.ctx, reg, &back, 1)) return fail(r, reg, value, 0, "the read-back failed");
    ++r.readbacks;
    remember(reg, back);
    if ((back & mask) != value) return fail(r, reg, value, uint8_t(back & mask), "the read-back differs from the value written");
    return true;
  }

 public:
  // Torch on at itarget over the channels of mask (one bit a channel, erhai's pair by default), with Linux's torch settings:
  // software strobe, 5 mA steps, no safety timer, the clamp set for maxMa. Stops at the first failure; the caller runs off().
  StepResult on(uint8_t itarget, uint8_t clamp, uint8_t mask = kSm8750ChannelMask)
  {
    StepResult r;
    if (!allowChannels(r, mask)) return r;
    if (!channelsAvailable(r, mask)) return r;
    const uint8_t maxItarget = maxItargetForMask(mask, kTorchStepUa, kHardMaxMa);
    if (clamp > maxItarget) clamp = maxItarget;
    if (itarget > clamp) itarget = clamp;
    bool ok = put(r, kRegChanEn, mask, 0) && put(r, kRegModuleEn, kModuleEnBit, 0);
    for (unsigned ch = 0; ok && ch < kChannels4ch; ++ch)
      if (mask & (1u << ch)) ok = put(r, uint8_t(kRegStrobe0 + ch), kStrobeMask, kStrobeSoftwareLevelHigh);
    ok = ok && put(r, kRegTorchClamp, kClampMask, clamp);
    for (unsigned ch = 0; ok && ch < kChannels4ch; ++ch)
      if (mask & (1u << ch)) ok = put(r, uint8_t(kRegItarget0 + ch), kItargetMask, itarget);
    ok = ok && put(r, kRegIres, mask, mask);
    for (unsigned ch = 0; ok && ch < kChannels4ch; ++ch)
      if (mask & (1u << ch)) ok = put(r, uint8_t(kRegTimer0 + ch), 0xff, 0);
    ok = ok && put(r, kRegModuleEn, kModuleEnBit, kModuleEnBit) && put(r, kRegChanEn, mask, mask);
    return r;
  }

  // Linux's derating before every on (update_allowed_flash_current, on the torch path too): with both over-temperature
  // thresholds at their lowest, STATUS2 tells how warm the module is; OTST2 allows 500 mA in all, OTST1 1000 mA. The thresholds
  // are put back whatever happened. ceilingMa is left alone when neither bit is set.
  bool thermalCeiling(uint8_t revision, unsigned &ceilingMa, StepResult &r)
  {
    uint8_t thrsh1 = 0, thrsh2 = 0, status2 = 0;
    if (!bus_.read(bus_.ctx, kRegThermThrsh1, &thrsh1, 1) || !bus_.read(bus_.ctx, kRegThermThrsh2, &thrsh2, 1))
      return fail(r, kRegThermThrsh1, 0, 0, "the thermal thresholds could not be read");
    const bool lowered = put(r, kRegThermThrsh1, kThrshMask, revision == kRevisionV0p1 ? kOtst1MinV0p1 : kOtst1Min) &&
                         put(r, kRegThermThrsh2, kThrshMask, kOtst2Min);
    const bool read = lowered && bus_.read(bus_.ctx, kRegStatus2, &status2, 1);
    const bool restored1 = put(r, kRegThermThrsh1, kThrshMask, uint8_t(thrsh1 & kThrshMask));
    const bool restored = put(r, kRegThermThrsh2, kThrshMask, uint8_t(thrsh2 & kThrshMask)) && restored1;
    if (!read) return fail(r, kRegStatus2, 0, 0, "STATUS2 could not be read at the lowest thresholds");
    if ((status2 & kSts2Otst2) && ceilingMa > kOtst2CeilingMa) ceilingMa = kOtst2CeilingMa;
    else if ((status2 & kSts2Otst1) && ceilingMa > kOtst1CeilingMa) ceilingMa = kOtst1CeilingMa;
    return restored;
  }

  // Torch off: channels, module, current to the lowest step. Every step is tried even after a failure.
  StepResult off(uint8_t mask = kSm8750ChannelMask)
  {
    StepResult r;
    if (!allowChannels(r, mask)) return r;
    putMasked(r, kRegChanEn, mask, 0, true);
    putMasked(r, kRegModuleEn, kModuleEnBit, 0, true);
    for (unsigned ch = 0; ch < kChannels4ch; ++ch)
      if (mask & (1u << ch)) putMasked(r, uint8_t(kRegItarget0 + ch), kItargetMask, 0, true);
    return r;
  }

  // The live state while on: the three status bytes, the real-time fault byte, the enables, over the observer channel.
  struct Live {
    bool ok = false;
    bool statusOk = false, rtOk = false, moduleOk = false, channelsOk = false;
    uint8_t status1 = 0, status2 = 0, status3 = 0, rt = 0, moduleEn = 0, chanEn = 0;
    bool lit(uint8_t mask) const { return (moduleEn & kModuleEnBit) && (chanEn & 0x0f) == mask; }
  };
  Live live() const
  {
    Live l;
    uint8_t st[4] = {};   // 0x06..0x09: STATUS1, STATUS2, (0x08), STATUS3
    l.statusOk = bus_.read(bus_.ctx, kRegStatus1, st, 4);
    l.rtOk = bus_.read(bus_.ctx, kRegIntRtSts, &l.rt, 1);
    l.moduleOk = bus_.read(bus_.ctx, kRegModuleEn, &l.moduleEn, 1);
    l.channelsOk = bus_.read(bus_.ctx, kRegChanEn, &l.chanEn, 1);
    l.ok = l.statusOk && l.rtOk && l.moduleOk && l.channelsOk;
    l.status1 = st[0];
    l.status2 = st[1];
    l.status3 = st[3];
    return l;
  }

 private:
  bool authorized(uint8_t reg, uint8_t mask) const
  {
    if (reg == kRegChanEn || reg == kRegIres) return (mask & ~channels_) == 0;
    constexpr uint8_t bases[] = {kRegTimer0, kRegItarget0, kRegStrobe0};
    for (const uint8_t base : bases) {
      if (reg >= base && reg < base + kChannels4ch) return channels_ & (1u << (reg - base));
    }
    return true;
  }

  bool allowChannels(StepResult &r, uint8_t mask) const
  {
    if (mask && !(mask & ~channels_)) return true;
    ++r.refused;
    return fail(r, kRegChanEn, mask, 0, "the channel mask is outside the authorized set");
  }

  bool channelsAvailable(StepResult &r, uint8_t mask)
  {
    uint8_t enabled = 0;
    if (!bus_.read(bus_.ctx, kRegChanEn, &enabled, 1))
      return fail(r, kRegChanEn, 0, 0, "the channel enables could not be read before activation");
    const uint8_t unexpected = enabled & 0x0f & ~mask;
    if (unexpected)
      return fail(r, kRegChanEn, 0, unexpected, "a channel outside the requested set is already enabled");
    return true;
  }

  static uint8_t maxItargetForMask(uint8_t mask, unsigned stepUa, unsigned maxMa)
  {
    unsigned channels = 0;
    for (unsigned ch = 0; ch < kChannels4ch; ++ch) channels += (mask >> ch) & 1u;
    // Keep the pair's per-channel ceiling even when a single channel is selected.
    if (channels < kSm8750Channels) channels = kSm8750Channels;
    return uint8_t(maxMa * 1000 / (channels * stepUa) - 1);
  }

  void remember(uint8_t reg, uint8_t value)
  {
    cache_[reg] = value;
    known_[reg] = true;
  }
  static bool fail(StepResult &r, uint8_t reg, uint8_t want, uint8_t got, const char *why)
  {
    if (r.ok) {
      r.ok = false;
      r.failedReg = reg;
      r.failedWant = want;
      r.failedGot = got;
      r.why = why;
    }
    return false;
  }
  Bus bus_;
  static constexpr uint8_t channels_ = kSm8750ChannelMask;
  uint8_t cache_[256] = {};
  bool known_[256] = {};
};

// ----------------------------------------------------------------------------------------------------------- the guard
enum class Reason : uint8_t {
  none, user, timeout, bootFoundOn, pmicThermal, pmicCurrent, pmicVoltage, shortCircuit, statusUnreadable, lostState, writeFailed,
  sleep, shutdown
};
inline const char *reasonName(Reason r)
{
  switch (r) {
    case Reason::none: return "none";
    case Reason::user: return "asked";
    case Reason::timeout: return "the time limit";
    case Reason::bootFoundOn: return "found on when the driver started";
    case Reason::pmicThermal: return "the module's over-temperature bits";
    case Reason::pmicCurrent: return "the module's current-limit bits";
    case Reason::pmicVoltage: return "the module's low-supply bit";
    case Reason::shortCircuit: return "a channel's short-circuit bit";
    case Reason::statusUnreadable: return "the status could not be read";
    case Reason::lostState: return "the module or channel enables differ from the requested state";
    case Reason::writeFailed: return "a write or its read-back failed";
    case Reason::sleep: return "system sleep";
    case Reason::shutdown: return "shutdown or restart";
  }
  return "?";
}

inline Reason supplyFault(uint8_t status2)
{
  if (status2 & kSts2Thermal) return Reason::pmicThermal;
  if (status2 & kSts2Current) return Reason::pmicCurrent;
  if (status2 & kSts2Voltage) return Reason::pmicVoltage;
  return Reason::none;
}

// The module's own protection decides: a known trip takes precedence over unreadable fields. An open channel is not a trip:
// erhai's second LED (<2 3>) reads open with the real-time fault bit set while lit under Linux, which reads only the short bits.
inline Reason judge(const Controller::Live &l, unsigned &unreadable, uint8_t mask = kSm8750ChannelMask)
{
  if (l.statusOk) {
    const Reason supply = supplyFault(l.status2);
    if (supply != Reason::none) return supply;
    const Faults f = decodeFaults(l.status1, l.status2, l.status3, mask);
    if (f.shortCircuit) return Reason::shortCircuit;
  }
  // STATUS3 timer expiry is diagnostic. Either enable read can establish lost state.
  if ((l.moduleOk && !(l.moduleEn & kModuleEnBit)) || (l.channelsOk && (l.chanEn & 0x0f) != mask))
    return Reason::lostState;
  if (!l.ok) return ++unreadable >= 2 ? Reason::statusUnreadable : Reason::none;
  unreadable = 0;
  return Reason::none;
}

// ------------------------------------------------------------------------------------------------- the torch's state
// One owner (the kext's thread, under its lock) calls these. ma 0 = off.
class Torch {
 public:
  Torch() = default;
  explicit Torch(const Bus &bus) { configure(bus); }
  void configure(const Bus &bus) { ctl_.setBus(bus); }

  struct Outcome {
    bool lit = false;           // the torch is on after this
    unsigned ma = 0;
    Reason reason = Reason::none;   // why it is off (or why an on was refused)
    StepResult steps;           // the writes of this action
    unsigned ceilingMa = kHardMaxMa;   // the thermal derating's allowance for this on
    bool cleanedUp = false;
    StepResult cleanup;         // explicit off after a failed activation
    bool sampled = false;
    Controller::Live live;      // the last sample taken before any cleanup
  };

  Outcome checkBootState(uint64_t nowMs, const Survey &s)
  {
    ctl_.seed(s);
    revision_ = s.revision;
    if (!s.moduleEn() && !s.chanEn()) return {};
    if (operational()) return turnOff(nowMs, Reason::bootFoundOn);
    // Startup may finish surveying while the power callback has control blocked.
    mask_ = kSm8750ChannelMask;
    lastReason_ = Reason::bootFoundOn;
    return {};
  }

  // On at ma (clamped) for seconds (0: until turned off), or off when ma is 0.
  Outcome request(uint64_t nowMs, unsigned ma, unsigned seconds, Reason offReason = Reason::user)
  {
    if (!ma) return turnOff(nowMs, offReason);
    Outcome o;
    Reason refused = Reason::none;
    if (powerBlock_ != Reason::none) refused = powerBlock_;
    else if (needsOff()) {
      // A stream of ON requests must not starve the OFF retry.
      o = poll(nowMs);
      refused = Reason::writeFailed;
    }
    if (refused != Reason::none) {
      o.reason = refused;
      o.lit = lit_;
      o.ma = ma_;
      return o;
    }
    StepResult derate;
    if (!ctl_.thermalCeiling(revision_, o.ceilingMa, derate)) {
      o.steps = derate;
      o.reason = Reason::writeFailed;
      o.lit = lit_;
      o.ma = ma_;
      return o;
    }
    const uint8_t itarget = itargetForMa(clampMa(ma, o.ceilingMa));
    mask_ = kSm8750ChannelMask;
    o.steps = ctl_.on(itarget, clampForMa(kHardMaxMa));
    o.steps.writes += derate.writes;
    o.steps.readbacks += derate.readbacks;
    unsigned unreadable = 0;
    Reason bad = Reason::writeFailed;
    if (o.steps.ok) {
      o.live = ctl_.live();
      o.sampled = true;
      bad = judge(o.live, unreadable);
      if (bad == Reason::none && !o.live.ok) bad = Reason::statusUnreadable;
    }
    if (bad != Reason::none) {
      o.cleanup = turnOff(nowMs, bad).steps;
      o.cleanedUp = true;
      o.reason = bad;
      return o;
    }
    lit_ = true;
    ma_ = maForItarget(itarget);
    itarget_ = itarget;
    unreadable_ = 0;
    deadlineMs_ = seconds ? nowMs + uint64_t(seconds) * 1000 : UINT64_MAX;
    o.lit = true;
    o.ma = ma_;
    return o;
  }

  // Check the time limit and the module's state.
  Outcome poll(uint64_t nowMs)
  {
    Outcome o;
    if (powerBlock_ != Reason::none || !mask_) return o;
    if (!lit_) return turnOff(nowMs, lastReason_);
    if (nowMs >= deadlineMs_) {
      o.reason = Reason::timeout;
      o.steps = turnOff(nowMs, o.reason).steps;
      return o;
    }
    o.live = ctl_.live();
    o.sampled = true;
    const Reason bad = judge(o.live, unreadable_, mask_);
    if (bad != Reason::none) {
      o.steps = turnOff(nowMs, bad).steps;
      o.reason = bad;
      return o;
    }
    o.lit = true;
    o.ma = ma_;
    return o;
  }

  Outcome turnOff(uint64_t, Reason why)
  {
    Outcome o;
    if (!mask_) mask_ = kSm8750ChannelMask;
    o.steps = ctl_.off(mask_);
    if (!o.steps.ok) {
      const StepResult first = o.steps;
      o.steps = ctl_.off(mask_);
      o.steps.writes += first.writes;
      o.steps.readbacks += first.readbacks;
    }
    if (o.steps.ok) mask_ = 0;
    lit_ = false;
    ma_ = 0;
    lastReason_ = why == Reason::user && !o.steps.ok ? Reason::writeFailed : why;
    o.reason = lastReason_;
    return o;
  }

  // Called under the same lock as the request path.
  Outcome quiesce(uint64_t nowMs, Reason why)
  {
    if (powerBlock_ != Reason::shutdown) powerBlock_ = why;
    return mask_ ? turnOff(nowMs, powerBlock_) : Outcome();
  }
  void resume() { if (powerBlock_ == Reason::sleep) powerBlock_ = Reason::none; }
  bool operational() const { return powerBlock_ == Reason::none; }
  bool needsOff() const { return mask_ && !lit_; }
  bool lit() const { return lit_; }
  unsigned ma() const { return lit_ ? ma_ : 0; }
  uint8_t itarget() const { return itarget_; }
  Reason lastReason() const { return lastReason_; }
  uint64_t deadlineMs() const { return deadlineMs_; }
  Controller &controller() { return ctl_; }

  // One line for the sm8750-torch-state property and the log.
  void describe(uint64_t nowMs, char *out, unsigned size) const
  {
    if (lit_ && deadlineMs_ != UINT64_MAX) {
      const uint64_t left = deadlineMs_ > nowMs ? (deadlineMs_ - nowMs + 999) / 1000 : 0;
      snprintf(out, size, "on %u mA (4 x %u mA, itarget %u), off in %llu s", ma_, ma_ / 4, itarget_, (unsigned long long)left);
    } else if (lit_) {
      snprintf(out, size, "on %u mA (4 x %u mA, itarget %u)", ma_, ma_ / 4, itarget_);
    } else if (needsOff()) {
      snprintf(out, size, "off unconfirmed (%s)", reasonName(lastReason_));
    } else if (lastReason_ == Reason::none) {
      snprintf(out, size, "off");
    } else {
      snprintf(out, size, "off (%s)", reasonName(lastReason_));
    }
  }

 private:
  Controller ctl_;
  bool lit_ = false;
  unsigned ma_ = 0, unreadable_ = 0;
  uint8_t itarget_ = 0, mask_ = 0, revision_ = 0;
  uint64_t deadlineMs_ = 0;
  Reason lastReason_ = Reason::none, powerBlock_ = Reason::none;
};

}  // namespace sm8750torch
#endif
