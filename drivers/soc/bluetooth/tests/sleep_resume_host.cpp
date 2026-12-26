// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for system sleep/wake Bluetooth behavior:
//   - Sm8750BtTtyState.h: blocking write waits across pending bring-up (boot < 0) instead of
//     failing with EAGAIN, select(FWRITE) reports not-ready while boot < 0, and parked sleep
//     (boot == 0) keeps select(FREAD) and blocking read waiting without EIO.
//   - BtBringup.h sleepMode / uartSuspend / uartResume: keeps BT_EN high, shared rails held,
//     TLMM default pins, buffered RX bytes, and ErhaiBtHciShim state across sleep while parking
//     QUP2 SE6 and recovering cleanly even from full CX collapse without HCI_Reset/fw reload.
#include "BtBringup.h"
#include "ErhaiBtHciShim.h"
#include "QcaSim.h"
#include "Sm8750BtTtyState.h"
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

using namespace sm8750bt;
using namespace sm8750bt::sim;

static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

struct SleepBoard {
  uint64_t us = 0;
  std::map<uint32_t, uint32_t> gcc;
  bool stuckBranch = false, rcgPending = false;
  std::map<uint32_t, uint32_t> tlmm;
  std::map<uint32_t, uint32_t> se;
  uint32_t fwRevision = 0x0206, qupVersion = 0x40000000, hwParam = 0x20300000;
  bool mActive = false, sActive = false;
  uint32_t txRemaining = 0, mIrq = 0, sIrq = 0;
  std::deque<uint32_t> txFifo;
  std::deque<uint8_t> rxFifo, chipTx;
  static constexpr size_t kRxBytes = 64;
  Sim chip;
  bool powered = false, railsOn = false;
  uint64_t poweredAt = 0, ctsBusyUntilUs = 0;
  unsigned unclocked = 0, railsGets = 0, railsPuts = 0;
  uint8_t bten[0x50] = {};
  std::vector<std::pair<uint8_t, uint8_t>> pmicWrites;
  std::vector<std::string> writeOrder;

  SleepBoard()
  {
    stock(chip);
    bten[0x04] = kPgTypeGpio;
    bten[0x05] = 0x11;
    bten[0x40] = kPgModeOutput;
    bten[0x41] = kPgVin1;
    bten[0x42] = kPgPullNone;
    bten[0x45] = 0x01;
    bten[0x46] = kPgEnabled;
    gcc[kGccS6Rcg + kRcgCfg] = 1;
  }

  bool voted(uint32_t bit) const
  {
    auto it = gcc.find(kGccQup2Vote);
    return it != gcc.end() && (it->second & bit);
  }
  bool clocked() const
  {
    for (const Branch &b : kBranches)
      if (!voted(b.vote) || stuckBranch) return false;
    return true;
  }
  bool pinIsEngine(unsigned gpio) const
  {
    auto it = tlmm.find(gpio * kTlmmStride);
    return it != tlmm.end() && ((it->second >> 2) & 0xfu) == 1;
  }
  bool loopback() const
  {
    auto it = se.find(kUartLoopback);
    return it != se.end() && (it->second & kLoopRxTx);
  }
  uint32_t reg(uint32_t off) const
  {
    auto it = se.find(off);
    return it == se.end() ? 0 : it->second;
  }
  uint32_t g(uint32_t off) const
  {
    auto it = gcc.find(off);
    return it == gcc.end() ? 0 : it->second;
  }
  uint32_t sourceHz() const
  {
    const uint32_t r = kGccS6Rcg;
    if (g(r + kRcgDfsCmd) & 1) {
      const unsigned l = reg(kClkSel) & 7u;
      return rcgRate(g(r + kRcgDfsPerf + 4 * l), g(r + kRcgDfsM + 4 * l), g(r + kRcgDfsN + 4 * l));
    }
    return rcgRate(g(r + kRcgCfg), g(r + kRcgM), g(r + kRcgN));
  }
  uint32_t hostBaud() const
  {
    const SerClk k = decodeSerClk(reg(kSerMClkCfg));
    return k.enabled && k.divider ? sourceHz() / k.divider / 16 : 0;
  }
  bool chipReady() const { return powered && us >= poweredAt + 50000; }
  bool rfrReady() const
  {
    const uint32_t m = reg(kUartManualRfr);
    if (m & kRfrManual) return !(m & kRfrNotReady);
    return rxFifo.size() + 8 <= kRxBytes;
  }
  bool ctsOk() const
  {
    if (reg(kUartTxTransCfg) & kUartCtsMask) return true;
    if (loopback()) return rfrReady();
    return chipReady() && pinIsEngine(24) && us >= ctsBusyUntilUs;
  }
  void power()
  {
    const bool on = railsOn && (bten[0x46] & kPgEnabled) && (bten[0x40] & 3u) == kPgModeOutput && (bten[0x44] & kPgOutLevel);
    if (on && !powered) poweredAt = us;
    if (!on && powered) {
      Sim fresh;
      fresh.files = chip.files;
      fresh.expect[0] = chip.expect[0];
      fresh.expect[1] = chip.expect[1];
      std::memcpy(fresh.address, chip.nvmDefault, 6);
      std::memcpy(fresh.nvmDefault, chip.nvmDefault, 6);
      chip = fresh;
      chipTx.clear();
    }
    powered = on;
  }
  void wireOut(uint8_t b)
  {
    if (loopback()) {
      rxFifo.push_back(b);
      return;
    }
    if (!pinIsEngine(26) || !chipReady() || hostBaud() != chip.chipBaud) return;
    chip.flow = !(reg(kUartTxTransCfg) & kUartCtsMask);
    chip.rxByte(b);
  }
  void tick()
  {
    power();
    while (mActive && !txFifo.empty() && ctsOk()) {
      const uint32_t w = txFifo.front();
      txFifo.pop_front();
      const unsigned n = txRemaining < 4 ? txRemaining : 4;
      for (unsigned i = 0; i < n; ++i) wireOut(uint8_t(w >> (8 * i)));
      txRemaining -= n;
      if (!txRemaining) {
        mActive = false;
        mIrq |= kMCmdDone;
      }
    }
    if (!sActive || !pinIsEngine(27) || loopback()) return;
    for (;;) {
      if (chipTx.empty()) {
        if (chip.events.empty()) break;
        auto e = chip.events.front();
        chip.events.pop_front();
        if (e.first != hostBaud()) continue;
        chipTx.insert(chipTx.end(), e.second.begin(), e.second.end());
        chipTx.push_front(kH4Event);
      }
      if (!rfrReady()) break;
      rxFifo.push_back(chipTx.front());
      chipTx.pop_front();
    }
  }
  uint32_t read(unsigned win, uint32_t off)
  {
    tick();
    if (win == kWinGcc) {
      for (const Branch &b : kBranches)
        if (off == b.cbcr) return clocked() || (voted(b.vote) && !stuckBranch) ? (b.hwcg ? kCbcrClkOff | kCbcrHwCtl : 0u) : kCbcrClkOff;
      if (off == kGccS6Rcg) {
        const uint32_t v = g(off) | (rcgPending ? kRcgCmdUpdate : 0u);
        rcgPending = false;
        return v;
      }
      return g(off);
    }
    if (win == kWinTlmm) {
      auto it = tlmm.find(off);
      return it == tlmm.end() ? 0 : it->second;
    }
    if (!clocked()) {
      ++unclocked;
      return 0xffffffffu;
    }
    if (win == kWinQup) return off == kQupHwVersion ? qupVersion : 0;
    switch (off) {
    case kFwRevision: return fwRevision;
    case kHwParam0:
    case kHwParam1: return hwParam;
    case kGeniStatus: return (mActive ? kMCmdActive : 0u) | (sActive ? kSCmdActive : 0u);
    case kMIrqStatus: return mIrq;
    case kSIrqStatus: return sIrq | (rxFifo.empty() ? 0u : kSRxFifoLast);
    case kTxFifoStatus: return uint32_t(txFifo.size());
    case kRxFifoStatus: {
      const size_t n = rxFifo.size();
      return uint32_t((n + 3) / 4) | (n % 4 ? kRxLast | uint32_t(n % 4) << kRxLastValidShift : 0u);
    }
    case kRxFifo: {
      uint32_t w = 0;
      for (unsigned i = 0; i < 4 && !rxFifo.empty(); ++i) {
        w |= uint32_t(rxFifo.front()) << (8 * i);
        rxFifo.pop_front();
      }
      return w;
    }
    case kGeniIos: return (powered && pinIsEngine(27) ? kIosRx : 0u) | (ctsOk() ? 0u : kIosCts);
    case kMCmdCtrl:
    case kSCmdCtrl: return 0;
    default: return reg(off);
    }
  }
  void write(unsigned win, uint32_t off, uint32_t v, const char *what)
  {
    writeOrder.push_back(what);
    if (win == kWinGcc) {
      if (off == kGccS6Rcg) {
        if (v & kRcgCmdUpdate) rcgPending = true;
        gcc[off] = v & ~kRcgCmdUpdate;
      } else {
        gcc[off] = v;
      }
      tick();
      return;
    }
    if (win == kWinTlmm) {
      tlmm[off] = v;
      tick();
      return;
    }
    if (!clocked()) {
      ++unclocked;
      return;
    }
    if (win == kWinQup) return;
    switch (off) {
    case kMCmd0:
      if ((v >> kOpcodeShift) == kUartStartTx) {
        mActive = true;
        txRemaining = reg(kUartTxTransLen);
      }
      break;
    case kTxFifo:
      if (mActive) txFifo.push_back(v);
      break;
    case kSCmd0:
      if ((v >> kOpcodeShift) == kUartStartRead) sActive = true;
      break;
    case kMCmdCtrl:
      if (v & (kCmdCancel | kCmdAbort)) {
        mActive = false;
        txFifo.clear();
        mIrq |= (v & kCmdCancel) ? kIrqCmdCancel : kIrqCmdAbort;
      }
      break;
    case kSCmdCtrl:
      if (v & (kCmdCancel | kCmdAbort)) {
        sActive = false;
        sIrq |= (v & kCmdCancel) ? kIrqCmdCancel : kIrqCmdAbort;
      }
      break;
    case kMIrqClear: mIrq &= ~v; break;
    case kSIrqClear: sIrq &= ~v; break;
    default: se[off] = v; break;
    }
    tick();
  }
};

static Hw hwFor(SleepBoard &b)
{
  Hw hw;
  hw.ctx = &b;
  hw.read = [](void *c, unsigned w, uint32_t off) { return static_cast<SleepBoard *>(c)->read(w, off); };
  hw.write = [](void *c, unsigned w, uint32_t off, uint32_t v, const char *what) { static_cast<SleepBoard *>(c)->write(w, off, v, what); };
  hw.udelay = [](void *c, unsigned us) {
    static_cast<SleepBoard *>(c)->us += us;
    static_cast<SleepBoard *>(c)->tick();
  };
  hw.msleep = [](void *c, unsigned ms) {
    static_cast<SleepBoard *>(c)->us += uint64_t(ms) * 1000;
    static_cast<SleepBoard *>(c)->tick();
  };
  hw.nowUs = [](void *c) { return static_cast<SleepBoard *>(c)->us; };
  hw.voteLock = [](void *, int) { return 0; };
  hw.pmuLock = [](void *, int) { return 0; };
  hw.railsGet = [](void *c) {
    SleepBoard *b = static_cast<SleepBoard *>(c);
    ++b->railsGets;
    b->railsOn = true;
    b->tick();
    return 0;
  };
  hw.railsPut = [](void *c, bool release) {
    SleepBoard *b = static_cast<SleepBoard *>(c);
    ++b->railsPuts;
    if (release) b->railsOn = false;
    b->tick();
    return 0u;
  };
  hw.btEnInfo = [](void *, BtEnInfo *out) {
    *out = {77, 0, kPgTypeGpio, 0x11};
    return 0;
  };
  hw.pmicRead = [](void *c, uint8_t reg, uint8_t *v, unsigned n) {
    SleepBoard *b = static_cast<SleepBoard *>(c);
    std::memcpy(v, b->bten + reg, n);
    return 0;
  };
  hw.pmicWrite = [](void *c, uint8_t reg, uint8_t v) {
    SleepBoard *b = static_cast<SleepBoard *>(c);
    b->pmicWrites.push_back({reg, v});
    b->bten[reg] = v;
    b->tick();
    return 0;
  };
  return hw;
}

static FwIo fwFor(SleepBoard &b)
{
  FwIo f;
  f.ctx = &b;
  f.size = [](void *c, const char *name, uint32_t *bytes) {
    auto &files = static_cast<SleepBoard *>(c)->chip.files;
    auto it = files.find(name);
    if (it == files.end()) return -4;
    *bytes = uint32_t(it->second.size());
    return 0;
  };
  f.read = [](void *c, const char *name, uint32_t off, uint8_t *to, uint32_t n) {
    auto &files = static_cast<SleepBoard *>(c)->chip.files;
    auto it = files.find(name);
    if (it == files.end() || size_t(off) + n > it->second.size()) return -5;
    std::memcpy(to, it->second.data() + off, n);
    return 0;
  };
  return f;
}

static const uint8_t kAddr[6] = {0x02, 0x00, 0x00, 0x5e, 0x10, 0x01};
static Bringup gB;
static uint8_t gNvm[kNvmMaxBytes];
static uint8_t gStream[4096];

static Options level4Options()
{
  Options o;
  o.level = 4;
  o.setup.address = kAddr;
  return o;
}

static void testTtyBlockingWriteAndSelect()
{
  int err = -1;
  // Blocking write while bring-up is pending (boot = -1) must WAIT instead of failing with EAGAIN.
  CHECK(sm8750_bt_tty_write_step(true, false, -1, false, 16, 0, 4096, &err) == SM8750_BT_TTY_BLOCK && err == 0);
  CHECK(sm8750_bt_tty_write_step(true, false, -1, true, 16, 0, 4096, &err) == SM8750_BT_TTY_ERR && err == EAGAIN);
  // select(FWRITE) must NOT report writable while boot = -1, preventing bluetoothd from issuing a failing write.
  CHECK(!sm8750_bt_tty_select_ready(true, false, -1, true, 0, 0, 4096));
  CHECK(!sm8750_bt_tty_select_ready(true, false, -1, false, 0, 0, 4096));

  // Ready state (boot == 0): FWRITE ready when FIFO has space, blocks when full; FREAD waits quietly across sleep.
  CHECK(sm8750_bt_tty_write_step(true, false, 0, false, 16, 0, 4096, &err) == SM8750_BT_TTY_READY && err == 0);
  CHECK(sm8750_bt_tty_select_ready(true, false, 0, true, 0, 0, 4096));
  CHECK(!sm8750_bt_tty_select_ready(true, false, 0, true, 0, 4096, 4096));
  CHECK(sm8750_bt_tty_write_step(true, false, 0, false, 16, 4090, 4096, &err) == SM8750_BT_TTY_BLOCK);
  CHECK(sm8750_bt_tty_read_step(true, false, 0, false, 0, &err) == SM8750_BT_TTY_BLOCK && err == 0);
  CHECK(!sm8750_bt_tty_select_ready(true, false, 0, false, 0, 0, 4096));
  CHECK(sm8750_bt_tty_read_step(true, false, 0, false, 3, &err) == SM8750_BT_TTY_READY && err == 0);
  CHECK(sm8750_bt_tty_select_ready(true, false, 0, false, 3, 0, 4096));

  // Down / closed errors.
  CHECK(sm8750_bt_tty_io_status(true, false, ENETDOWN) == EIO);
  CHECK(sm8750_bt_tty_read_step(true, false, ENETDOWN, false, 0, &err) == SM8750_BT_TTY_ERR && err == EIO);
  CHECK(sm8750_bt_tty_write_step(true, false, ENETDOWN, false, 4, 0, 4096, &err) == SM8750_BT_TTY_ERR && err == EIO);
  CHECK(sm8750_bt_tty_select_ready(true, false, ENETDOWN, false, 0, 0, 4096));
  CHECK(sm8750_bt_tty_select_ready(true, false, ENETDOWN, true, 0, 0, 4096));
  CHECK(sm8750_bt_tty_io_status(false, false, 0) == ENXIO);
  CHECK(sm8750_bt_tty_io_status(true, true, 0) == ENXIO);
}

static void testSleepModeSelection()
{
  CHECK(sleepMode(true, true, true, true, 3200000) == SleepMode::kParkUart);
  CHECK(sleepMode(false, true, true, true, 3200000) == SleepMode::kQuiesce);
  CHECK(sleepMode(true, false, true, true, 3200000) == SleepMode::kQuiesce);
  CHECK(sleepMode(true, true, false, true, 3200000) == SleepMode::kQuiesce);
  CHECK(sleepMode(true, true, true, false, 3200000) == SleepMode::kQuiesce);
  CHECK(sleepMode(true, true, true, true, 0) == SleepMode::kQuiesce);
}

static void testUartSuspendResumePreservesControllerAndState()
{
  SleepBoard b;
  const Hw hw = hwFor(b);
  const Options o = level4Options();
  gB = Bringup{};
  CHECK(bringUp(gB, hw, o, fwFor(b), gNvm, sizeof gNvm) == kBtOk && gB.up);
  CHECK(b.powered && gB.port.baud == 3200000);

  // Attach runtime raw stream and populate shim controller state (as after bluetoothd init + LE connect).
  gB.port.raw = gStream;
  gB.port.rawCap = sizeof gStream;
  gB.port.rawHave = 0;
  ErhaiBtHciShim shim;
  shim.resetController();
  const uint8_t leFeatCmd[] = {0x01, 0x03, 0x20, 0x00};
  (void)leFeatCmd;
  const uint8_t leFeatReply[] = {0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00, 0xff, 0x09, 0, 0, 0, 0x65, 0, 0};
  const uint8_t leConnEv[] = {0x04, 0x3e, 0x13, 0x01, 0x00, 0x01, 0x00, 0, 0, 1, 2, 3, 4, 5, 6, 0x18, 0, 0, 0, 0x2a, 0, 0};
  size_t fwd = shim.forwardRealRx(leFeatReply, sizeof leFeatReply, [](const uint8_t *, size_t n) { return n; });
  CHECK(fwd == sizeof leFeatReply && shim.hasLeFeatures);
  fwd = shim.forwardRealRx(leConnEv, sizeof leConnEv, [](const uint8_t *, size_t n) { return n; });
  CHECK(fwd == sizeof leConnEv && shim.isLeHandle(0x0001));
  const uint8_t setRand[6] = {1, 2, 3, 4, 5, 0xc0};
  uint8_t randCopy[6];
  std::memcpy(randCopy, setRand, 6);
  shim.sanitizeStandardCmd(0x2005u, randCopy, 6u);
  CHECK(shim.hasRandomAddress);

  // Buffer 3 RX bytes in SE6 FIFO before suspend.
  b.rxFifo.push_back(0x04);
  b.rxFifo.push_back(0x0e);
  b.rxFifo.push_back(0x04);
  const size_t pmicBefore = b.pmicWrites.size();
  const unsigned resetsBefore = b.chip.resets;
  const unsigned railsPutsBefore = b.railsPuts;
  b.writeOrder.clear();

  CHECK(uartSuspend(gB, hw) == kBtOk);
  // Idempotent second suspend must do nothing and touch no unclocked SE6.
  CHECK(uartSuspend(gB, hw) == kBtOk);
  CHECK(b.unclocked == 0);
  CHECK(!gB.uart.clocked && !gB.uart.engineUp && gB.uart.added == 0);
  CHECK(b.g(kGccQup2Vote) == 0);
  CHECK(b.powered && gB.power.high && gB.power.railsHeld);
  CHECK(b.pmicWrites.size() == pmicBefore);
  CHECK(b.railsPuts == railsPutsBefore);
  CHECK(gB.up && gB.port.baud == 3200000);
  CHECK(gB.port.rawHave == 3 && gStream[0] == 0x04 && gStream[1] == 0x0e && gStream[2] == 0x04);
  for (unsigned i = kPinCts; i <= kPinRx; ++i)
    CHECK(pinAsDt(kPins[i], decodePin(b.tlmm[kPins[i].gpio * kTlmmStride], 0)));
  // Verify RFR was held not-ready before RX cancel.
  size_t rfrIdx = SIZE_MAX, rxCancelIdx = SIZE_MAX;
  for (size_t i = 0; i < b.writeOrder.size(); ++i) {
    if (b.writeOrder[i] == "RFR held not ready" && rfrIdx == SIZE_MAX) rfrIdx = i;
    if (b.writeOrder[i] == "secondary sequencer: cancel" && rxCancelIdx == SIZE_MAX) rxCancelIdx = i;
  }
  CHECK(rfrIdx < rxCancelIdx && rxCancelIdx != SIZE_MAX);

  // Simulate full CX collapse during sleep: wipe SE6 registers, reset RCG to 19.2 MHz, and disturb one pin.
  b.se.clear();
  b.gcc[kGccS6Rcg + kRcgCfg] = 1;
  b.gcc[kGccS6Rcg + kRcgM] = 0;
  b.gcc[kGccS6Rcg + kRcgN] = 0;
  b.tlmm[kPins[kPinTx].gpio * kTlmmStride] = pinConfig(-1, 0, kUartDriveMa, false);
  b.writeOrder.clear();

  CHECK(uartResume(gB, hw, o) == kBtOk);
  CHECK(b.unclocked == 0);
  CHECK(gB.uart.clocked && gB.uart.engineUp);
  CHECK(b.hostBaud() == 3200000);
  CHECK(!b.loopback());
  CHECK(b.sActive);
  CHECK(b.reg(kUartManualRfr) == 0);
  CHECK(b.pmicWrites.size() == pmicBefore);
  CHECK(b.chip.resets == resetsBefore);
  CHECK(b.powered && gB.power.high && gB.power.railsHeld);
  CHECK(gB.port.rawHave == 3);
  CHECK(shim.hasLeFeatures && shim.hasRandomAddress && shim.isLeHandle(0x0001));
  for (unsigned i = kPinCts; i <= kPinRx; ++i)
    CHECK(pinAsDt(kPins[i], decodePin(b.tlmm[kPins[i].gpio * kTlmmStride], 0)));
  // RFR must be released AFTER START_READ.
  size_t startRxIdx = SIZE_MAX, rfrClearIdx = SIZE_MAX;
  for (size_t i = 0; i < b.writeOrder.size(); ++i) {
    if (b.writeOrder[i] == "secondary sequencer: START_READ") startRxIdx = i;
    if (b.writeOrder[i] == "RFR by the engine") rfrClearIdx = i;
  }
  CHECK(startRxIdx < rfrClearIdx && rfrClearIdx != SIZE_MAX);

  // Send an HCI Read Local Version command at 3.2 Mbps right after wake; controller must reply cleanly.
  uint8_t cmd[4];
  const size_t cmdLen = cmdPlain(cmd, sizeof cmd, kOpReadLocalVersion);
  CHECK(cmdLen == 4 && portSend(gB.port, cmd, cmdLen, 500) == kBtOk);
  CHECK(b.chip.junk == 0);
  (void)portPoll(gB.port);
  CHECK(gB.port.rawHave > 3);
  // 3 pre-sleep bytes + [0x04, 0x0e, 0x0c, 0x01, 0x01, 0x10, 0x00, ...]
  CHECK(gStream[3] == kH4Event && gStream[4] == kEvCommandComplete && gStream[6] == 0x01 && gStream[7] == 0x01 && gStream[8] == 0x10);

  // Branch failure during uartResume must withdraw votes cleanly and report kBtBranch.
  CHECK(uartSuspend(gB, hw) == kBtOk);
  b.stuckBranch = true;
  CHECK(uartResume(gB, hw, o) == kBtBranch);
  CHECK(!gB.uart.clocked && gB.uart.added == 0 && b.g(kGccQup2Vote) == 0);
  b.stuckBranch = false;

  // safeOff after uartSuspend must power off cleanly with zero unclocked SE6 accesses.
  safeOff(gB, hw, o);
  CHECK(b.unclocked == 0 && !b.powered && !gB.up && !b.railsOn);

  // DFS-enabled resume at 3.2 Mbps.
  SleepBoard dfsBoard;
  const uint32_t r = kGccS6Rcg;
  dfsBoard.gcc[r + kRcgDfsCmd] = 1;
  dfsBoard.gcc[r + kRcgDfsPerf + 0] = (6u << 8) | (2u << 12) | 1u;
  dfsBoard.gcc[r + kRcgDfsM + 0] = 384;
  dfsBoard.gcc[r + kRcgDfsN + 0] = ~(15625u - 384u) & 0xffffu;
  dfsBoard.gcc[r + kRcgDfsPerf + 3 * 4] = (6u << 8) | (2u << 12) | 1u;
  dfsBoard.gcc[r + kRcgDfsM + 3 * 4] = 64;
  dfsBoard.gcc[r + kRcgDfsN + 3 * 4] = ~(375u - 64u) & 0xffffu;
  Bringup db;
  const Hw dhw = hwFor(dfsBoard);
  CHECK(bringUp(db, dhw, o, fwFor(dfsBoard), gNvm, sizeof gNvm) == kBtOk);
  CHECK(uartSuspend(db, dhw) == kBtOk);
  dfsBoard.se.clear();
  CHECK(uartResume(db, dhw, o) == kBtOk);
  CHECK(dfsBoard.hostBaud() == 3200000 && dfsBoard.unclocked == 0);
  CHECK(portSend(db.port, cmd, cmdLen, 500) == kBtOk && dfsBoard.chip.junk == 0);
}

static void testUartSuspendDrainsTxWhenCancelled()
{
  SleepBoard b;
  const Hw hw = hwFor(b);
  const Options o = level4Options();
  gB = Bringup{};
  CHECK(bringUp(gB, hw, o, fwFor(b), gNvm, sizeof gNvm) == kBtOk && gB.up);
  CHECK(b.powered && gB.port.baud == 3200000);

  gB.port.raw = gStream;
  gB.port.rawCap = sizeof gStream;
  gB.port.rawHave = 0;

  // Hold CTS busy briefly (50 us << 100 ms drain window) and stage an in-flight HCI command.
  uint8_t cmd[4];
  const size_t cmdLen = cmdPlain(cmd, sizeof cmd, kOpReadLocalVersion);
  CHECK(cmdLen == 4);
  b.ctsBusyUntilUs = b.us + 50;
  b.write(kWinSe, kUartTxTransLen, uint32_t(cmdLen), "TX length");
  b.write(kWinSe, kMCmd0, kUartStartTx << kOpcodeShift, "main sequencer: START_TX");
  b.write(kWinSe, kTxFifo, packWord(cmd, cmdLen), "TX FIFO");
  CHECK(b.mActive && !b.txFifo.empty());

  // Simulate Sm8750Bluetooth::setPowerState(kOff), which sets gAbort=true (hw.cancelled)
  // before calling uartSuspend().
  Hw cancelHw = hw;
  cancelHw.cancelled = [](void *) { return true; };
  gB.port.hw = &cancelHw;

  // Default portDrain() must keep honoring cancellation for bring-up callers.
  CHECK(portDrain(gB.port, 100) == kBtCancelled);

  // uartSuspend() must drain in-flight TX instead of cancelling it mid-frame while BT_EN stays high.
  b.writeOrder.clear();
  const unsigned cancelsBefore = gB.port.cancels;
  CHECK(uartSuspend(gB, cancelHw) == kBtOk);
  CHECK(b.us >= b.ctsBusyUntilUs);
  CHECK(!b.mActive && b.txFifo.empty());
  bool txCancelled = false;
  for (const std::string &w : b.writeOrder)
    if (w == "main sequencer: cancel") txCancelled = true;
  CHECK(!txCancelled);
  // Only the secondary (RX) sequencer should be cancelled during uartSuspend.
  CHECK(gB.port.cancels == cancelsBefore + 1);
  CHECK(b.chip.junk == 0);

  // After resume, the controller must reply cleanly to the command drained before sleep.
  CHECK(uartResume(gB, hw, o) == kBtOk);
  (void)portPoll(gB.port);
  CHECK(gB.port.rawHave >= 7);
  CHECK(gStream[0] == kH4Event && gStream[1] == kEvCommandComplete && gStream[2] == 0x0c &&
        gStream[3] == 0x01 && gStream[4] == 0x01 && gStream[5] == 0x10 && gStream[6] == 0x00);

  // CTS stuck beyond the 100 ms drain window still terminates promptly and cancels TX.
  gB.port.rawHave = 0;
  b.ctsBusyUntilUs = b.us + 200000;
  b.write(kWinSe, kUartTxTransLen, uint32_t(cmdLen), "TX length");
  b.write(kWinSe, kMCmd0, kUartStartTx << kOpcodeShift, "main sequencer: START_TX");
  b.write(kWinSe, kTxFifo, packWord(cmd, cmdLen), "TX FIFO");
  CHECK(b.mActive && !b.txFifo.empty());
  b.writeOrder.clear();
  const uint64_t t0 = b.us;
  CHECK(uartSuspend(gB, cancelHw) == kBtOk);
  CHECK(b.us >= t0 + 100000 && b.us < t0 + 101000);
  bool stuckTxCancelled = false;
  for (const std::string &w : b.writeOrder)
    if (w == "main sequencer: cancel") stuckTxCancelled = true;
  CHECK(stuckTxCancelled && !b.mActive);

  safeOff(gB, hw, o);
  gB.port.hw = nullptr;
  gB.port.raw = nullptr;
}

int main()
{
  testTtyBlockingWriteAndSelect();
  testSleepModeSelection();
  testUartSuspendResumePreservesControllerAndState();
  testUartSuspendDrainsTxWhenCancelled();
  if (failures) {
    std::printf("sleep_resume_host: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("sleep_resume_host: all tests passed\n");
  return 0;
}
