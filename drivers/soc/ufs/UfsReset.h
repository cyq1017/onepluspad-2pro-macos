// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro @ db63836a, package/NativeUfs/RootRecover.h (hostRecoverSnapshot,
// hostRecoverReset), rewritten over a port so the host tests drive it.
// The error handler's host reset (Linux ufshcd_reset_and_restore): HCE 0 -> 1, the link started and brought back to the power mode
// the boot firmware set, the device initialised again. There are no PHY tables here: the QMP PHY keeps what the boot firmware
// programmed, and the vendor registers and UniPro attributes a controller reset clears come back from a snapshot taken at bring-up.
//
// Port:
//   uint32_t read32 (unsigned); void write32 (unsigned, uint32_t); void delayUs (unsigned); void sleepMs (unsigned);
//   uint64_t nowUs ();                                      monotonic clock in host tests
//   bool waitRegister (unsigned offset, uint32_t mask, uint32_t value, unsigned ms);
//   bool uic (uint32_t command, uint32_t arg1, uint32_t arg3, uint32_t *value, uint32_t follow, const char **why);
//   bool startQueue (const char **why);                     the request list again (RootQueue.h hostStartQueue)
//   bool nop (uint32_t timeoutUs);                          NOP OUT answered
//   bool query (uint8_t opcode, uint8_t idn, uint32_t *value);
//   int scsi (uint8_t lun, const uint8_t *cdb, unsigned length, uint32_t *status);   0 GOOD, 1 another status, -1 no answer
//   void failed (unsigned attempt, const char *step, const char *why);                 one reset attempt's failure, for the log
#pragma once
#include <stdint.h>

namespace ufs_reset {

// Linux ufshcd.c: MAX_HOST_RESET_RETRIES, DME_LINKSTARTUP_RETRIES, NOP_OUT_RETRIES / NOP_OUT_TIMEOUT, FDEVICEINIT_COMPL_TIMEOUT;
// ufshcd_hba_stop's 10 ms, ufshcd_hba_execute_hce's 100 us and 1000 ms. sd.c sd_spinup_disk: 3 TEST UNIT READYs for a unit attention.
constexpr unsigned kHostResets = 5, kLinkStartups = 3, kNops = 10, kNopTimeoutUs = 50000, kDeviceInitMs = 1500;
constexpr unsigned kHceStopMs = 10, kHceStartDelayUs = 100, kHceStartMs = 1000, kUnitAttentions = 3;

constexpr uint32_t kIsUe = 1U << 2, kIsUpms = 1U << 4, kIsUhxs = 1U << 5, kIsUhes = 1U << 6, kIsUlss = 1U << 8, kIsUccs = 1U << 10;

// ufs-qcom vendor registers: SYS1CLK_1US, TX_SYMBOL_CLK_NS_US, PARAM0, CFG0, CFG1, CFG2, UNIPRO_CFG, AH8_CFG, DEBUG_SPARE_CFG (the link
// start-up mode ufs_qcom_link_startup_notify restores after a reset).
constexpr uint16_t kVendor[] = { 0xc0, 0xc4, 0xd0, 0xd8, 0xdc, 0xe0, 0xf8, 0xfc, 0x284c };
constexpr unsigned kVendors = sizeof (kVendor) / sizeof (kVendor[0]);
// Local UniPro attributes by phase: 0 before the link start-up (core clock control, 40 ns cycles, TX LCC, DL and PA clock config), 1
// after it (PA_TACTIVATE, PA_HIBERN8TIME), 2 the power mode change (gears, lanes, terminations, HS series, PA_PWRMODEUSERDATA0-5,
// DME FC0/TC0/AFC0 timeouts, PA_TXHSADAPTTYPE, PA_PWRMODE last).
struct Attr { uint16_t id; uint8_t phase; };
constexpr Attr kLocal[] = {
  { 0xd002, 0 }, { 0x9007, 0 }, { 0x155e, 0 }, { 0xa00b, 0 }, { 0x9004, 0 },
  { 0x15a8, 1 }, { 0x15a7, 1 },
  { 0x1568, 2 }, { 0x1583, 2 }, { 0x1560, 2 }, { 0x1580, 2 }, { 0x1569, 2 }, { 0x1584, 2 }, { 0x156a, 2 },
  { 0x15b0, 2 }, { 0x15b1, 2 }, { 0x15b2, 2 }, { 0x15b3, 2 }, { 0x15b4, 2 }, { 0x15b5, 2 },
  { 0xd041, 2 }, { 0xd042, 2 }, { 0xd043, 2 }, { 0x15d4, 2 }, { 0x1571, 2 } };
constexpr unsigned kLocals = sizeof (kLocal) / sizeof (kLocal[0]);
constexpr unsigned kTxGearAt = 7, kRxGearAt = 8, kPwrModeAt = kLocals - 1;
constexpr uint16_t kPeer[] = { 0x15a8, 0x15a7 };
constexpr unsigned kPeers = sizeof (kPeer) / sizeof (kPeer[0]);
constexpr uint16_t kAttrTxGear = 0x1568, kAttrRxGear = 0x1583, kAttrAdapt = 0x15d4, kAttrPwrMode = 0x1571;

// Linux ufshcd_configure_wb: fWriteBoosterEn, its flush during Hibern8 and the flush by itself. A device reset clears the flags. The
// shared buffer's index is 0; a device without WriteBooster refuses the first flag. Returns how many of the three are set.
template <class P> unsigned enableWriteBooster (P &p)
{
  constexpr uint8_t flags[] = { 0x0e, 0x10, 0x0f };
  unsigned set = 0;
  for (const uint8_t idn : flags) {
    uint32_t value = 0;
    if (!p.query (0x05, idn, &value)) break;
    if (!(value & 1) && !p.query (0x06, idn, &value)) break;
    ++set;
  }
  return set;
}

struct Snapshot {
  bool taken = false;
  uint32_t vendor[kVendors] = {};
  uint32_t local[kLocals] = {}, localOk = 0;
  uint32_t peer[kPeers] = {}, peerOk = 0;
};

template <class P> bool dmeGet (P &p, uint16_t attr, uint32_t *value, const char **why, bool peer = false)
{
  return p.uic (peer ? 0x03 : 0x01, uint32_t (attr) << 16, 0, value, 0, why);
}
template <class P> bool dmeSet (P &p, uint16_t attr, uint32_t value, const char **why, bool peer = false, uint32_t follow = 0)
{
  return p.uic (peer ? 0x04 : 0x02, uint32_t (attr) << 16, value, nullptr, follow, why);
}

// With the link active as the boot firmware left it.
template <class P> Snapshot take (P &p)
{
  Snapshot s;
  const char *why = "";
  for (unsigned i = 0; i < kVendors; ++i) s.vendor[i] = p.read32 (kVendor[i]);
  for (unsigned i = 0; i < kLocals; ++i) if (dmeGet (p, kLocal[i].id, &s.local[i], &why)) s.localOk |= 1U << i;
  for (unsigned i = 0; i < kPeers; ++i) if (dmeGet (p, kPeer[i], &s.peer[i], &why, true)) s.peerOk |= 1U << i;
  s.taken = true;
  return s;
}

// One host reset and restore. *stopped: HCE read 0, so the controller no longer moves data for any command it held.
template <class P> bool hostReset (P &p, const Snapshot &s, const char **step, const char **why, bool *stopped)
{
  *step = "snapshot";
  if (!s.taken) { *why = "no link snapshot"; return false; }
  *step = "controller stop";
  p.write32 (0x24, 0);
  p.write32 (0x18, 0);
  p.write32 (0x60, 0);
  p.write32 (0x34, 0);
  if (!p.waitRegister (0x34, 1, 0, kHceStopMs)) { *why = "HCE did not read 0"; return false; }
  *stopped = true;
  *step = "controller enable";
  p.write32 (0x34, 1);
  p.delayUs (kHceStartDelayUs);
  if (!p.waitRegister (0x34, 1, 1, kHceStartMs) || !p.waitRegister (0x30, 8, 8, kHceStartMs)) { *why = "HCE or UCRDY did not come"; return false; }
  *step = "vendor registers";
  for (unsigned i = 0; i < kVendors; ++i)
    if (p.read32 (kVendor[i]) != s.vendor[i]) p.write32 (kVendor[i], s.vendor[i]);
  *step = "attributes before the link start-up";
  for (unsigned i = 0; i < kLocals; ++i)
    if (kLocal[i].phase == 0 && (s.localOk >> i & 1) && !dmeSet (p, kLocal[i].id, s.local[i], why)) return false;
  *step = "link start-up";
  bool up = false;
  for (unsigned attempt = 0; attempt < kLinkStartups && !up; ++attempt) {
    p.write32 (0x20, p.read32 (0x20));
    up = p.uic (0x16, 0, 0, nullptr, 0, why);
  }
  if (!up) return false;
  if (!(p.read32 (0x30) & 1)) { *why = "no device present"; return false; }
  p.write32 (0x20, kIsUlss | kIsUe | kIsUhxs | kIsUhes);
  *step = "tuning";
  for (unsigned i = 0; i < kLocals; ++i)
    if (kLocal[i].phase == 1 && (s.localOk >> i & 1) && !dmeSet (p, kLocal[i].id, s.local[i], why)) return false;
  for (unsigned i = 0; i < kPeers; ++i)
    if ((s.peerOk >> i & 1) && !dmeSet (p, kPeer[i], s.peer[i], why, true)) return false;
  *step = "power mode";
  for (unsigned i = 0; i < kLocals; ++i) {
    if (kLocal[i].phase != 2 || !(s.localOk >> i & 1) || kLocal[i].id == kAttrPwrMode || kLocal[i].id == kAttrAdapt) continue;
    if (!dmeSet (p, kLocal[i].id, s.local[i], why)) return false;
  }
  if (s.localOk >> kPwrModeAt & 1) {
    // Linux ufshcd_dme_configure_adapt: PA_INITIAL_ADAPT (1) from HS-G4, PA_NO_ADAPT (3) below.
    const uint32_t gear = s.local[kTxGearAt];
    if (!dmeSet (p, kAttrAdapt, gear >= 4 ? 1U : 3U, why)) return false;
    if (!dmeSet (p, kAttrPwrMode, s.local[kPwrModeAt], why, false, kIsUpms)) return false;
    uint32_t tx = 0, rx = 0;
    if (!dmeGet (p, kAttrTxGear, &tx, why) || !dmeGet (p, kAttrRxGear, &rx, why) || tx != s.local[kTxGearAt] ||
        rx != s.local[kRxGearAt]) { *why = "the gears did not come back"; return false; }
  }
  *step = "request list";
  if (!p.startQueue (why)) return false;
  *step = "NOP OUT";
  bool nop = false;
  for (unsigned attempt = 0; attempt < kNops && !nop; ++attempt) nop = p.nop (kNopTimeoutUs);
  if (!nop) { *why = "no NOP IN"; return false; }
  *step = "fDeviceInit";
  uint32_t flag = 0;
  if (!p.query (0x06, 0x01, &flag)) { *why = "SET FLAG fDeviceInit refused"; return false; }
#ifdef KERNEL
  uint64_t budget, millisecond;
  clock_interval_to_absolutetime_interval (kDeviceInitMs, kMillisecondScale, &budget);
  clock_interval_to_absolutetime_interval (1, kMillisecondScale, &millisecond);
  const auto now = [] { return mach_absolute_time (); };
#else
  constexpr uint64_t millisecond = 1000, budget = kDeviceInitMs * millisecond;
  const auto now = [&p] { return p.nowUs (); };
#endif
  const uint64_t start = now ();
  uint64_t elapsed;
  do {
    if (!p.query (0x05, 0x01, &flag)) { *why = "READ FLAG fDeviceInit refused"; return false; }
    elapsed = now () - start;
    if (elapsed >= budget || !flag) break;
    if (budget - elapsed >= millisecond) p.sleepMs (1);
  } while (now () - start < budget);
  if (flag || elapsed > budget) { *why = "fDeviceInit did not clear"; return false; }
  *step = "device power mode";
  uint32_t power = 0;
  if (!p.query (0x03, 0x02, &power)) { *why = "bCurrentPowerMode refused"; return false; }
  if ((power & 0xff) != 0x11) {
    const uint8_t ssu[6] = { 0x1b, 0, 0, 0, 0x10, 0 };
    uint32_t status = 0;
    if (p.scsi (0xd0, ssu, 6, &status)) { *why = "START STOP UNIT failed"; return false; }
  }
  *step = "unit attention";
  int tur = -1;
  for (unsigned attempt = 0; attempt < kUnitAttentions && tur; ++attempt) {
    const uint8_t cdb[6] = {};
    uint32_t status = 0;
    tur = p.scsi (0, cdb, 6, &status);
    if (tur < 0) break;
  }
  if (tur) { *why = "LUN 0 not ready"; return false; }
  enableWriteBooster (p);
  return true;
}

// Linux reset_and_restore's attempts. The last failure's step and reason stay in *step / *why.
template <class P> bool resetAndRestore (P &p, const Snapshot &s, const char **step, const char **why, bool *stopped, unsigned *attempts)
{
  *stopped = false;
  for (*attempts = 1;; ++*attempts) {
    *step = ""; *why = "";
    bool stop = false;
    const bool ok = hostReset (p, s, step, why, &stop);
    *stopped = *stopped || stop;
    if (ok) return true;
    p.failed (*attempts, *step, *why);
    if (*attempts == kHostResets) return false;
  }
}

// A wake or an aborted suspend: the link out of Hibern8 once; a failed exit is fatal for the link (Linux ufshcd_is_saved_err_fatal:
// UFSHCD_UIC_HIBERN8_MASK), so the error handler resets it. Port: bool linkUp (); bool recover ().
template <class P> bool linkRestore (P &p)
{
  return p.linkUp () || p.recover ();
}

}  // namespace ufs_reset
