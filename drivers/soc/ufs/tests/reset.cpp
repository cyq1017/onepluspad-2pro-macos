// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for UfsReset.h: the host reset's order against a controller model, its failures, the attempts, and the wake's link
// restore falling back to the error handler.
#include "../UfsReset.h"
#include <cassert>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace {
using namespace ufs_reset;

struct Model {
  std::map<unsigned, uint32_t> reg;
  std::map<uint16_t, uint32_t> attr, peerAttr;
  std::vector<std::string> log;
  bool hceSticks = false;           // HCE never reads 0
  unsigned startupFailures = 0;     // DME_LINKSTARTUP refusals before one succeeds
  unsigned nopSilent = 0;           // NOP OUTs that go unanswered
  unsigned deviceInitPolls = 2;     // READ FLAG fDeviceInit reads 1 this often
  unsigned readFlagUs = 0;
  uint64_t clockUs = 100000;
  unsigned unitAttentions = 1;      // TEST UNIT READYs answered CHECK CONDITION
  bool linked = false, queued = false;
  unsigned failedCalls = 0;
  bool writeBooster = true;         // the device has it
  std::map<uint8_t, bool> flag;     // its flags

  uint32_t read32 (unsigned o) { return reg[o]; }
  void write32 (unsigned o, uint32_t v)
  {
    if (o == 0x34) {
      if (!v && !hceSticks) { reg[0x34] = 0; reg[0x30] = 0; linked = false; queued = false; attr.clear (); log.push_back ("hce0"); }
      if (v) { reg[0x34] = 1; reg[0x30] = 8; log.push_back ("hce1"); }
      return;
    }
    if (o == 0x20) { reg[0x20] &= ~v; return; }
    reg[o] = v;
  }
  void delayUs (unsigned) {}
  uint64_t nowUs () const { return clockUs; }
  void sleepMs (unsigned ms) { clockUs += ms * 1000; }
  bool waitRegister (unsigned o, uint32_t mask, uint32_t value, unsigned) { return (reg[o] & mask) == value; }
  bool uic (uint32_t cmd, uint32_t arg1, uint32_t arg3, uint32_t *value, uint32_t follow, const char **why)
  {
    const uint16_t id = uint16_t (arg1 >> 16);
    switch (cmd) {
      case 0x01: if (!attr.count (id)) { *why = "no attribute"; return false; } *value = attr[id]; return true;
      case 0x03: *value = peerAttr[id]; return true;
      case 0x02:
        assert (reg[0x34] == 1);
        if (id == kAttrPwrMode) { assert (linked && follow == kIsUpms); log.push_back ("pwrmode"); }
        else if (id == 0xd002) { assert (!linked); log.push_back ("pre"); }
        attr[id] = arg3;
        return true;
      case 0x04: assert (linked); peerAttr[id] = arg3; return true;
      case 0x16:
        if (startupFailures) { --startupFailures; *why = "refused"; return false; }
        for (unsigned i = 0; i < kVendors; ++i) assert (reg[kVendor[i]] == 0x100 + i);
        linked = true; reg[0x30] |= 1; log.push_back ("startup"); return true;
    }
    return false;
  }
  bool startQueue (const char **) { assert (attr[kAttrPwrMode] == 0x11); queued = true; log.push_back ("queue"); return true; }
  bool nop (uint32_t timeoutUs) { assert (queued && timeoutUs == kNopTimeoutUs); if (nopSilent) { --nopSilent; return false; } log.push_back ("nop"); return true; }
  bool query (uint8_t op, uint8_t idn, uint32_t *v)
  {
    if (op == 0x06 && idn == 1) { log.push_back ("devinit"); return true; }
    if (op == 0x05 && idn == 1) {
      clockUs += readFlagUs;
      *v = deviceInitPolls ? (--deviceInitPolls, 1U) : 0U;
      return true;
    }
    if (op == 0x03 && idn == 2) { *v = 0x11; return true; }
    if (writeBooster && idn >= 0x0e && idn <= 0x10) {
      if (op == 0x06) { assert (!flag[idn] && (idn == 0x0e || flag[0x0e])); flag[idn] = true; }
      *v = flag[idn];
      return true;
    }
    return false;
  }
  int scsi (uint8_t lun, const uint8_t *cdb, unsigned, uint32_t *status)
  {
    assert (lun == 0 && cdb[0] == 0);
    log.push_back ("tur");
    if (unitAttentions) { --unitAttentions; *status = 2; return 1; }
    *status = 0;
    return 0;
  }
  void failed (unsigned, const char *, const char *) { ++failedCalls; }
};

Model booted ()
{
  Model m;
  m.reg[0x34] = 1; m.reg[0x30] = 0xf;
  for (unsigned i = 0; i < kVendors; ++i) m.reg[kVendor[i]] = 0x100 + i;
  for (unsigned i = 0; i < kLocals; ++i) m.attr[kLocal[i].id] = 0x1000 + i;
  m.attr[kAttrTxGear] = m.attr[kAttrRxGear] = 5;
  m.attr[kAttrPwrMode] = 0x11;
  m.peerAttr[0x15a8] = 7;
  return m;
}

void testOrderAndRestore ()
{
  Model m = booted ();
  const Snapshot s = take (m);
  assert (s.taken && s.localOk == (1U << kLocals) - 1);
  for (unsigned i = 0; i < kVendors; ++i) m.reg[kVendor[i]] = 0;   // what a controller reset clears
  const char *step = "", *why = "";
  bool stopped = false;
  assert (hostReset (m, s, &step, &why, &stopped));
  assert (stopped && m.attr[kAttrAdapt] == 1 && m.attr[kAttrTxGear] == 5 && m.peerAttr[0x15a8] == 7);
  const std::vector<std::string> want = { "hce0", "hce1", "pre", "startup", "pwrmode", "queue", "nop", "devinit", "tur", "tur" };
  assert (m.log == want);
  assert (m.flag[0x0e] && m.flag[0x0f] && m.flag[0x10]);
}

void testWriteBooster ()
{
  Model m = booted ();
  m.flag[0x0e] = true;                       // the boot firmware's: not set again
  assert (enableWriteBooster (m) == 3 && m.flag[0x0f] && m.flag[0x10]);
  Model without = booted ();
  without.writeBooster = false;
  assert (enableWriteBooster (without) == 0);
}

void checkDeviceInit (unsigned setReads, unsigned readUs, bool success, uint64_t elapsedUs, uint64_t start = 0)
{
  Model m = booted ();
  const Snapshot s = take (m);
  m.deviceInitPolls = setReads;
  m.readFlagUs = readUs;
  m.clockUs = start;
  const char *step = "", *why = "";
  bool stopped = false;
  assert (hostReset (m, s, &step, &why, &stopped) == success && stopped);
  assert (m.nowUs () - start == elapsedUs);
  if (!success) assert (std::string (step) == "fDeviceInit" && std::string (why) == "fDeviceInit did not clear");
}

void testDeviceInit ()
{
  constexpr uint64_t budgetUs = kDeviceInitMs * 1000;
  // Two sleeps cross the clock wrap before the flag clears.
  checkDeviceInit (2, 0, true, 2000, UINT64_MAX - 1000);
  // The flag stays set through expiry, first at the end of a sleep, then at the end of a read.
  checkDeviceInit (kDeviceInitMs + 1, 2000, false, budgetUs);
  checkDeviceInit (kDeviceInitMs + 1, 18000, false, budgetUs);
  // 79 reads and 78 sleeps take exactly 1500 ms. One extra us per read makes the clear late.
  checkDeviceInit (78, 18000, true, budgetUs);
  checkDeviceInit (78, 18001, false, budgetUs + 79);
  // 999 reads and 998 sleeps leave 502 us, just enough for the final read without a sleep.
  checkDeviceInit (999, 502, true, budgetUs);
}

void testFailures ()
{
  {
    Model m = booted ();
    const Snapshot s = take (m);
    m.hceSticks = true;
    const char *step = "", *why = "";
    bool stopped = false;
    assert (!hostReset (m, s, &step, &why, &stopped) && !stopped);
  }
  {
    Model m = booted ();
    const Snapshot s = take (m);
    m.startupFailures = kLinkStartups - 1;
    const char *step = "", *why = "";
    bool stopped = false;
    assert (hostReset (m, s, &step, &why, &stopped));
    m.startupFailures = kLinkStartups;
    assert (!hostReset (m, s, &step, &why, &stopped) && stopped);
  }
  {
    Model m = booted ();
    const char *step = "", *why = "";
    bool stopped = false;
    assert (!hostReset (m, Snapshot {}, &step, &why, &stopped) && m.log.empty ());
  }
}

void testAttempts ()
{
  Model m = booted ();
  const Snapshot s = take (m);
  m.nopSilent = kNops;   // the first attempt's NOP OUTs all go unanswered
  const char *step = "", *why = "";
  bool stopped = false;
  unsigned attempts = 0;
  assert (resetAndRestore (m, s, &step, &why, &stopped, &attempts) && attempts == 2 && m.failedCalls == 1 && stopped);
  Model dead = booted ();
  const Snapshot d = take (dead);
  dead.hceSticks = true;
  assert (!resetAndRestore (dead, d, &step, &why, &stopped, &attempts) && attempts == kHostResets && !stopped);
}

struct LinkPort {
  bool exitWorks = true;
  unsigned recovers = 0;
  bool recoverWorks = true;
  bool linkUp () { return exitWorks; }
  bool recover () { ++recovers; return recoverWorks; }
};

void testLinkRestore ()
{
  LinkPort ok;
  assert (linkRestore (ok) && ok.recovers == 0);
  LinkPort exitFails { false };
  assert (linkRestore (exitFails) && exitFails.recovers == 1);
  LinkPort lost { false, 0, false };
  assert (!linkRestore (lost) && lost.recovers == 1);
}

}  // namespace

int main ()
{
  testOrderAndRestore ();
  testWriteBooster ();
  testDeviceInit ();
  testFailures ();
  testAttempts ();
  testLinkRestore ();
  std::printf ("ufs-reset: all tests passed\n");
  return 0;
}
