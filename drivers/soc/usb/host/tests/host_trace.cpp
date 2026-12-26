// SPDX-License-Identifier: BSD-2-Clause-Patent
// HostTrace.h against a model of the four SDAM2 bytes: what a loan writes, what survives a reset, what the next boot reads.
#include "HostTrace.h"
#include <cassert>
#include <cstring>
using namespace sm8750usbhost::trace;

namespace {
uint8_t gSdam[kBytes];
unsigned gWrites;
struct Store {
  void operator()(unsigned off, uint8_t v) const { assert(off < kBytes); gSdam[off] = v; ++gWrites; }
};
Previous afterReset(int ponNow, unsigned blocks)
{
  Previous p;
  memcpy(p.bytes, gSdam, kBytes);
  p.ponNow = ponNow;
  p.ponBlocks = blocks;
  return p;
}
bool has(const char *line, const char *what) { return strstr(line, what) != nullptr; }
}  // namespace

int main()
{
  char line[400];
  {   // A loan reset at the root port's reset: the step, the time and no panic survive; the PMIC logged nothing.
    Writer<Store> w;
    w.advance(kSwitch, 10);   // nothing before a begin
    assert(gWrites == 0 && !w.running());
    w.begin(1000, 1, 0x5c);
    w.advance(kRelease, 1100);
    w.advance(kReleased, 1200);
    w.advance(kSwitch, 1300);
    w.advance(kApple, 1700);
    w.advance(kPortConnect, 2000);
    w.advance(kPortReset, 2300);
    w.advance(kPortConnect, 2350);   // no step back
    w.tick(2800);
    Previous p = afterReset(0x5c, 2);
    assert(p.outstanding() && p.step() == kPortReset && !p.panicked() && p.bytes[1] == 18 && p.bytes[2] == 0x5c);
    describe(line, sizeof line, p);
    assert(has(line, "step 8 (root port in reset) at +1.8 s") && has(line, "no kernel panic") && has(line, "we source VBUS") &&
           has(line, "loan 1 of that boot"));
    describePon(line, sizeof line, p);
    assert(!strcmp(line, "PMIC PON log 0x5c -> 0x5c since the loan began: 0 bytes pushed (no PMIC reset or fault logged)"));
  }
  {   // A panic during the session marks the step once; a PMIC event moved the PON log across its block boundary.
    Writer<Store> w;
    w.begin(0, 0, 0xe8);
    w.advance(kDevice, 900);
    w.mark(kPanicked);
    const unsigned writes = gWrites;
    w.mark(kPanicked);
    assert(gWrites == writes);
    const uint8_t pushed[8] = {0x01, 0x06, 0x00, 0x84, 0x01, 0x07, 0x00, 0x01};
    Previous p = afterReset(0x06, 2);
    p.ponRecords = pushed;
    p.ponRecordBytes = ponPushed(p.bytes[2], 0x06, 2);
    assert(p.ponRecordBytes == 2 * kPonBlockBytes - 0xe8 + 0x06 && p.ponRecordBytes == sizeof pushed && p.panicked() &&
           p.outstanding());
    describe(line, sizeof line, p);
    assert(has(line, "step 10 (device enumerated)") && has(line, "kernel panic,") && has(line, "we sink"));
    ponLine(line, sizeof line, p);
    assert(!strcmp(line, "trace: PMIC PON log 0xe8 -> 0x6 since the loan began: 8 bytes pushed, the first: 01060084 01070001"));
    p.ponRecordBytes = 4;   // fewer read than pushed: those listed
    describePon(line, sizeof line, p);
    assert(has(line, "8 bytes pushed, the first: 01060084") && !has(line, "01070001"));
  }
  {   // A loan that returned leaves nothing outstanding; an orderly restart during a session is not a fault.
    Writer<Store> w;
    w.begin(0, -1, 0xff);
    w.advance(kPortEnabled, 400);
    w.advance(kAppleUp, 500);   // ports sampled during Apple's start may come first
    assert(gSdam[0] == kPortEnabled);
    w.advance(kReturn, 600);
    assert(afterReset(-1, 0).step() == kReturn);
    w.end();
    assert(!w.running() && !afterReset(-1, 0).outstanding());
    const uint8_t zero[kBytes] = {};
    assert(!memcmp(gSdam, zero, kBytes));   // all four bytes: what Ubuntu reads after a loan that came back
    describe(line, sizeof line, afterReset(-1, 0));
    assert(!strcmp(line, "no loan outstanding"));
    assert(ponLine(line, sizeof line, afterReset(-1, 0)) == 0 && !line[0]);
    w.mark(kHalted);   // nothing outstanding: no write
    assert(gSdam[0] == 0);
    w.begin(0, -1, 0xff);
    w.advance(kDevice, 100);
    w.mark(kHalted);
    Previous p = afterReset(-1, 0);
    assert(p.halted() && !p.outstanding() && (p.bytes[3] >> 2) == 2);
    describe(line, sizeof line, p);
    assert(has(line, "an orderly halt or restart") && has(line, "power direction unknown"));
    describePon(line, sizeof line, p);
    assert(!strcmp(line, "PMIC PON log not read"));
    w.mark(kPanicked);   // the restart then panicked: a crash, reported like a reset during the session
    p = afterReset(-1, 0);
    assert(p.halted() && p.panicked() && p.outstanding() && gSdam[0] == (kDevice | kHalted | kPanicked));
  }
  {   // The time saturates; the heartbeat moves it while the CPU that runs the loan is stuck.
    Writer<Store> w;
    w.begin(0, 1, 0);
    w.advance(kSwitch, 100);
    for (uint64_t t = 600; t <= 40000; t += kTickMs) w.tick(t);
    assert(gSdam[0] == kSwitch && gSdam[1] == 255);
    describe(line, sizeof line, afterReset(0, 1));
    assert(has(line, "at +25.5 s or later"));
  }
  {   // The PON log header: positions, refused headers, the ring's wrap.
    const uint8_t two[3] = {1, 0x5c, 1}, one[3] = {0, 0xbf, 0}, badPush[3] = {1, 0x4a, 0}, badBlock[3] = {1, 0x50, 2},
                  tooMany[3] = {2, 0x50, 0};
    assert(ponPosition(two, 2) == int(kPonBlockBytes + 0x5c - kPonFirst));
    assert(ponPosition(two, 1) == -1 && ponPosition(one, 2) == int(kPonBlockBytes - 1));
    assert(ponPosition(badPush, 2) == -1 && ponPosition(badBlock, 2) == -1 && ponPosition(tooMany, 3) == -1);
    unsigned block = 0;
    uint8_t reg = 0;
    ponAt(kPonBlockBytes - 1, block, reg);
    assert(block == 0 && reg == kPonLast);
    ponAt(kPonBlockBytes, block, reg);
    assert(block == 1 && reg == kPonFirst);
    assert(ponPushed(10, 10, 2) == 0 && ponPushed(230, 2, 2) == 6 && ponPushed(5, 9, 0) == 0);
    assert(flags(1, 80) == (2 | 63 << 2) && tenths(99) == 0 && tenths(25499) == 254 && tenths(25500) == 255);
  }
  {   // The last loan's steps with their times survive its end, for the registry; a new loan starts them afresh.
    Writer<Store> w;
    w.begin(10000, 1, 0x20);
    w.advance(kRelease, 10100);
    w.advance(kAppleUp, 13250);
    w.advance(kAppleUp, 14000);   // the first arrival counts
    w.advance(kReturn, 70120);
    w.end();
    char loan[600];
    loanLine(loan, sizeof loan, w);
    assert(!strcmp(loan, "loan 1: 1 loan begun +0.0 s, 2 gadget release asked +0.1 s, 6 Apple xHCI running +3.2 s, "
                         "11 loan returning +60.1 s"));
    w.begin(80000, 1, 0x20);
    loanLine(loan, sizeof loan, w);
    assert(!strcmp(loan, "loan 2: 1 loan begun +0.0 s"));
  }
  {   // Every report line fits the log's 255 characters with the driver's prefix: all steps, both bits, the widest fields.
    static_assert(sizeof "Sm8750UsbHost: " - 1 + kLineMax == 254, "the log's line (LogLine.h kMaxLine)");
    uint8_t records[kPonReportBytes];
    memset(records, 0xab, sizeof records);
    const uint8_t times[] = {0, 99, 255}, flagBytes[] = {0, 0xff, 0xfb};
    size_t widest = 0;
    const auto measure = [&widest](size_t n) { widest = n > widest ? n : widest; };
    for (unsigned step = 0; step <= kReturn; ++step)
      for (unsigned bits = 0; bits < 4; ++bits)
        for (uint8_t time : times)
          for (uint8_t f : flagBytes) {
            Previous p;
            p.bytes[0] = uint8_t(step | bits << 6);
            p.bytes[1] = time;
            p.bytes[2] = 233;
            p.bytes[3] = f;
            p.ponNow = 232;
            p.ponBlocks = 2;
            p.ponRecords = records;
            p.ponRecordBytes = sizeof records;
            char out[2 * kLineMax];
            measure(reportLine(out, sizeof out, p));
            measure(ponLine(out, sizeof out, p));
            p.ponNow = 233;   // nothing pushed
            measure(ponLine(out, sizeof out, p));
          }
    assert(widest <= kLineMax);
  }
  {   // A delayed tick sampled before a loan restarted (now < beginMs) must not underflow to 255.
    memset(gSdam, 0, sizeof gSdam);
    Writer<Store> w;
    assert(!w.shouldTick(1000));
    w.begin(1000, 1, 0x10);
    w.end();
    assert(!w.shouldTick(1500));
    const unsigned writesAfterEnd = gWrites;
    w.tick(1500);
    assert(gWrites == writesAfterEnd);
    w.begin(5001, 1, 0x20);
    const unsigned writesBefore = gWrites;
    w.tick(5000);
    assert(gWrites == writesBefore && gSdam[1] == 0);
    w.tick(5001);
    assert(gWrites == writesBefore + 1 && gSdam[1] == 0);
    assert(!w.shouldTick(5000));
    assert(w.shouldTick(5001));
    assert(w.shouldTick(5001 + 25499));
    assert(!w.shouldTick(5001 + 25500));
    w.mark(kHalted);
    assert(w.shouldTick(5001));
    w.mark(kPanicked);
    assert(w.shouldTick(5001));
    w.advance(kDevice, 5200);
    assert(!w.shouldTick(5200));
    w.advance(kReturn, 5300);
    assert(!w.shouldTick(5300));
  }
  return 0;
}
