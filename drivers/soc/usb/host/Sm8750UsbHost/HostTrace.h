// SPDX-License-Identifier: BSD-2-Clause-Patent
// The host hand-off's trace across a reset. A reset while a USB device is attached leaves no panic report and no log on disk, and
// DRAM loses bits across a reset; PMIC SDAM2 keeps its bytes, which is why the boot stages and the sleep forensics live there too.
// Four bytes at [usb.host] trace_sdam_offset:
//   +0 the last hand-off step reached (Step, bits 0..5); bit 6: an orderly halt or restart began; bit 7: the kernel panicked
//   +1 tenths of a second from the loan's begin to the last write (255: 25.5 s or more). A timer rewrites it every 500 ms while the
//      hand-off runs, so an immediate reset (a panic, a firmware or PMIC reset) reads close to the step's own time and a stalled
//      CPU (the boot guard or the Gunyah watchdog resets it 10 to 32 s later) reads well past it
//   +2 the PMIC PON log's push position when the loan began (ponPosition, 0xff: not read). The PMIC pushes records for every
//      reset sequence it runs, an orderly restart and a reboot to fastboot included, and for its faults: the records after this
//      position, oldest first, begin with the reset that ended the loan; the boots before the next macOS one push more
//   +3 bits 0..1 the power direction at the begin (0 unknown, 1 sink, 2 source), bits 2..7 the loans of this boot (saturating)
// The next boot reports the bytes and clears them. A loan that ends with the controller back in device mode clears them too, byte 0
// first: step 0 is what "no loan outstanding" reads, the other three bytes describe a loan that has not come back.
// Portable: tests/host_trace.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifndef KERNEL
#include <stdio.h>
#endif

namespace sm8750usbhost {
namespace trace {

enum Step : uint8_t {
  kIdle = 0,
  kBegin = 1,         // the host role decided and the shared SMMU domain verified: the loan begins
  kRelease = 2,       // Sm8750Dwc3 asked to release: the gadget halted, the eUSB2 repeater set to host mode over SPMI
  kReleased = 3,      // the controller free
  kSwitch = 4,        // the DWC3 host switch: GDSC and clocks re-read on, glue override, soft resets, PRTCAPDIR
  kApple = 5,         // Apple's xHCI starting on the nub
  kAppleUp = 6,       // Apple's xHCI running with its root ports powered
  kPortConnect = 7,   // a root port reads a device connected (sampled from Apple's start on)
  kPortReset = 8,     // a root port in reset
  kPortEnabled = 9,   // a root port enabled after its reset
  kDevice = 10,       // a USB device enumerated
  kReturn = 11,       // the loan ending: Apple's stop, then device mode
};
constexpr uint8_t kStepMask = 0x3f, kHalted = 0x40, kPanicked = 0x80;
constexpr unsigned kBytes = 4, kTickMs = 500;
// A console line holds 254 characters (drivers/common/log/LogLine.h kMaxLine), the driver's "Sm8750UsbHost: " included: each line
// of the report stays within this, so the splitter never cuts one.
constexpr size_t kLineMax = 254 - 15;

inline const char *stepName(uint8_t step)
{
  static const char *const names[] = {
      "idle", "loan begun", "gadget release asked", "controller released", "DWC3 host switch",
      "Apple xHCI starting", "Apple xHCI running", "root port connected", "root port in reset", "root port enabled",
      "device enumerated", "loan returning",
  };
  step &= kStepMask;
  return step < sizeof names / sizeof names[0] ? names[step] : "?";
}

inline uint8_t tenths(uint64_t ms) { return ms / 100 >= 255 ? 255 : uint8_t(ms / 100); }
inline uint8_t flags(int vbus, unsigned loans)
{
  const uint8_t dir = vbus == 1 ? 2 : vbus == 0 ? 1 : 0;
  return uint8_t(dir | (loans > 63 ? 63 : loans) << 2);
}

// The writer: write(offset, value) stores one byte of the trace. One thread runs the loan (begin, advance, end); the timer calls
// tick, the panic and halt actions mark.
template <class Write> struct Writer {
  static constexpr uint32_t kNotReached = 0xffffffffu;
  Write write;
  uint8_t step = 0, loans = 0;
  uint64_t beginMs = 0;
  uint32_t reachedMs[kReturn + 1];   // this loan's first arrival at each step, ms after the begin (kept after the end)

  void begin(uint64_t now, int vbus, uint8_t ponPos)
  {
    if (loans < 255) ++loans;
    __atomic_store_n(&beginMs, now, __ATOMIC_RELEASE);
    for (uint32_t &t : reachedMs) t = kNotReached;
    write(2, ponPos);
    write(3, flags(vbus, loans));
    store(kBegin, now);
  }
  // Steps only move forward within a loan, except the return.
  void advance(Step s, uint64_t now)
  {
    const uint8_t at = __atomic_load_n(&step, __ATOMIC_ACQUIRE) & kStepMask;
    if (at == kIdle || (s <= at && s != kReturn)) return;
    store(s, now);
  }
  // The controller is back in device mode: nothing outstanding, all four bytes 0 (step 0 first).
  void end()
  {
    store(kIdle, 0);
    write(2, 0);
    write(3, 0);
  }
  uint64_t started() const { return __atomic_load_n(&beginMs, __ATOMIC_ACQUIRE); }
  bool running() const { return (__atomic_load_n(&step, __ATOMIC_ACQUIRE) & kStepMask) != kIdle; }
  bool shouldTick(uint64_t now) const
  {
    const uint8_t s = __atomic_load_n(&step, __ATOMIC_ACQUIRE) & kStepMask;
    const uint64_t b = started();
    return s != kIdle && s < kDevice && now >= b && now - b < 25500;
  }
  void tick(uint64_t now)
  {
    if (!running()) return;
    const uint64_t b = started();
    if (now >= b) write(1, tenths(now - b));
  }
  // An orderly halt or restart, or a panic, while a loan is outstanding: once.
  void mark(uint8_t bit)
  {
    const uint8_t s = __atomic_load_n(&step, __ATOMIC_ACQUIRE);
    if (!(s & kStepMask) || (s & bit)) return;
    __atomic_store_n(&step, uint8_t(s | bit), __ATOMIC_RELEASE);
    write(0, uint8_t(s | bit));
  }

 private:
  void store(uint8_t s, uint64_t now)
  {
    const uint64_t dt = s == kIdle ? 0 : now - started();
    if (s != kIdle && s <= kReturn && reachedMs[s] == kNotReached)
      reachedMs[s] = dt > 0xfffffffeu ? 0xfffffffeu : uint32_t(dt);
    const uint8_t v = s == kIdle ? 0 : uint8_t(s | (__atomic_load_n(&step, __ATOMIC_ACQUIRE) & ~kStepMask));
    __atomic_store_n(&step, v, __ATOMIC_RELEASE);
    write(0, v);
    write(1, s == kIdle ? 0 : tenths(dt));
  }
};

// The last loan's steps as one line, for the registry once it ends: the boot's log loses them (dmesg is a ring a minute of the
// loan's lines overruns, and the debug console is gone during it). "loan N: step +seconds, ..." in step order.
template <class Write> size_t loanLine(char *buf, size_t size, const Writer<Write> &w)
{
  if (!size) return 0;
  size_t n = 0;
  const auto put = [&](int c) { if (c > 0) n = n + size_t(c) < size ? n + size_t(c) : size - 1; };
  buf[0] = 0;
  put(snprintf(buf, size, "loan %u:", w.loans));
  for (unsigned s = kBegin; s <= kReturn && n + 1 < size; ++s) {
    const uint32_t t = w.reachedMs[s];
    if (t != Writer<Write>::kNotReached)
      put(snprintf(buf + n, size - n, " %u %s +%u.%u s,", s, stepName(uint8_t(s)), t / 1000, t % 1000 / 100));
  }
  if (n && buf[n - 1] == ',') buf[--n] = 0;
  return n;
}

// ---- the PMIC PON log (pmk8550 SDAM5 and SDAM6): a ring of 4-byte records over the FIFO bytes of each SDAM; SDAM5 holds the
// header (OnePlus kernel drivers/soc/qcom/pmic-pon-log.c: REG_SDAM_COUNT 0x45, REG_PUSH_PTR 0x46, REG_PUSH_SDAM_NUM 0x47,
// REG_FIFO_DATA_START 0x4b, REG_FIFO_DATA_END 0xbf).
constexpr uint8_t kPonCount = 0x45, kPonPush = 0x46, kPonPushBlock = 0x47, kPonFirst = 0x4b, kPonLast = 0xbf;
constexpr unsigned kPonBlockBytes = kPonLast - kPonFirst + 1, kPonMaxBlocks = 2, kPonRecord = 4;
constexpr unsigned kPonReportBytes = 16 * kPonRecord;   // the records the report lists: the first 16 after the loan began

// The push position from the header bytes 0x45..0x47 (block * 117 + offset, below 234), -1 when they are not a valid header.
inline int ponPosition(const uint8_t header[3], unsigned blocksMapped)
{
  const unsigned blocks = unsigned(header[0]) + 1;
  if (blocks > blocksMapped || blocks > kPonMaxBlocks || header[1] < kPonFirst || header[1] > kPonLast || header[2] >= blocks)
    return -1;
  return int(header[2] * kPonBlockBytes + header[1] - kPonFirst);
}
// Where the byte at ring position pos lives: the block and its register.
inline void ponAt(unsigned pos, unsigned &block, uint8_t &reg)
{
  block = pos / kPonBlockBytes;
  reg = uint8_t(kPonFirst + pos % kPonBlockBytes);
}
// The bytes pushed from `from` to `to` in a ring of `blocks` SDAMs (0: nothing; a full lap reads as nothing too).
inline unsigned ponPushed(unsigned from, unsigned to, unsigned blocks)
{
  const unsigned size = blocks * kPonBlockBytes;
  return size ? (to + size - from) % size : 0;
}

// The previous boot's trace: what the next boot logs (reportLine, then ponLine) and publishes (describe and describePon).
struct Previous {
  uint8_t bytes[kBytes] = {};
  int ponNow = -1;              // the PON log's position now
  unsigned ponBlocks = 0;
  const uint8_t *ponRecords = nullptr;   // the first bytes pushed after the loan began, oldest first
  unsigned ponRecordBytes = 0;

  uint8_t step() const { return bytes[0] & kStepMask; }
  bool panicked() const { return bytes[0] & kPanicked; }
  bool halted() const { return bytes[0] & kHalted; }
  // A loan that did not come back, and no orderly restart or one that panicked: the reset happened during the hand-off or the session,
  // or the restart crashed. The halt action marks the restart's start (the paging-off stage on macOS), so a panic after it keeps both.
  bool outstanding() const { return step() != kIdle && (!halted() || panicked()); }
  bool ponRead() const { return bytes[2] != 0xff && ponNow >= 0; }
};

// The step, the time, the panic and halt bits, the loan.
inline size_t describe(char *buf, size_t size, const Previous &p)
{
  if (!size) return 0;
  int w;
  if (p.step() == kIdle) {
    w = snprintf(buf, size, "no loan outstanding");
  } else {
    const uint8_t f = p.bytes[3];
    static const char *const dirs[] = {"power direction unknown", "we sink", "we source VBUS", "?"};
    w = snprintf(buf, size, "step %u (%s) at +%u.%u s%s, %s, %s, %s, loan %u of that boot", p.step(), stepName(p.step()),
                 p.bytes[1] / 10, p.bytes[1] % 10, p.bytes[1] == 255 ? " or later" : "",
                 p.panicked() ? "kernel panic" : "no kernel panic", p.halted() ? "an orderly halt or restart" : "no orderly restart",
                 dirs[f & 3], f >> 2);
  }
  return w < 0 ? 0 : size_t(w) < size ? size_t(w) : size - 1;
}

// The PON log since the loan began: the bytes pushed and the first records (nothing for an idle trace).
inline size_t describePon(char *buf, size_t size, const Previous &p)
{
  if (!size) return 0;
  buf[0] = 0;
  size_t n = 0;
  const auto put = [&](int w) { if (w > 0) n = n + size_t(w) < size ? n + size_t(w) : size - 1; };
  if (p.step() == kIdle) return 0;
  if (!p.ponRead()) {
    put(snprintf(buf, size, "PMIC PON log not read"));
    return n;
  }
  const unsigned pushed = ponPushed(p.bytes[2], unsigned(p.ponNow), p.ponBlocks);
  const unsigned listed = !p.ponRecords ? 0 : p.ponRecordBytes < pushed ? p.ponRecordBytes : pushed;
  put(snprintf(buf, size, "PMIC PON log %#x -> %#x since the loan began: %u bytes pushed%s", p.bytes[2], unsigned(p.ponNow), pushed,
               !pushed ? " (no PMIC reset or fault logged)" : listed >= kPonRecord ? ", the first:" : ""));
  for (unsigned i = 0; i + kPonRecord <= listed && n + 1 < size; i += kPonRecord)
    put(snprintf(buf + n, size - n, " %02x%02x%02x%02x", p.ponRecords[i], p.ponRecords[i + 1], p.ponRecords[i + 2],
                 p.ponRecords[i + 3]));
  return n;
}

// The two log lines, each within kLineMax: the raw bytes, the PON position and describe; then describePon (none when empty).
inline size_t reportLine(char *buf, size_t size, const Previous &p)
{
  char text[kLineMax + 1];
  describe(text, sizeof text, p);
  const int w = snprintf(buf, size, "trace: SDAM2 %02x %02x %02x %02x, PON log now %d [Sm8750UsbHostTrace] previous boot: %s",
                         p.bytes[0], p.bytes[1], p.bytes[2], p.bytes[3], p.ponNow, text);
  return w < 0 ? 0 : size_t(w) < size ? size_t(w) : size - 1;
}
inline size_t ponLine(char *buf, size_t size, const Previous &p)
{
  if (!size) return 0;
  char text[kLineMax + 1];
  buf[0] = 0;
  if (!describePon(text, sizeof text, p)) return 0;
  const int w = snprintf(buf, size, "trace: %s", text);
  return w < 0 ? 0 : size_t(w) < size ? size_t(w) : size - 1;
}

}  // namespace trace
}  // namespace sm8750usbhost
