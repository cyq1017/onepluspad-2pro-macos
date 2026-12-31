// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of Sm8750Camera's portable parts against a board model:
//   - the clock controllers and CAMSS with their gates (a load or store to CAMCC without GCC's camera AHB, to the MCLK controller
//     without its AHB, to CCI0 or a CSID/TFE without TITAN_TOP and their clocks, to QUP2 SE1 without its clocks: a "stall", a
//     failure); branches, RCGs, the TITAN_TOP GDSC, the MCLK PLL; TLMM with open-drain bus lines whose pull-ups need the sensor's
//     vddio; PMIC LDOs over a SPMI observer and RPMh VRM votes; cmd-db; the SMMU's groups;
//   - CCI0 executing its queues against the rear sensor, and a bit-level I2C slave per bus (16-bit register pointer) that answers only
//     when its sensor is powered, clocked and out of reset long enough;
//   - level 1: loads only, the gates respected, what is reported; level 2 per sensor and bus: the chip ID, the drivers' order and
//     waits, every rail at its exact voltage in HPM, and after power-down every register and rail exactly as found; failures at each
//     step (a missing sensor, a wrong ID, a rail at another voltage, a failed vote, a GDSC that stays off, a stuck bus, a stop step),
//     each powered down cleanly; the refusals (nothing stored); the allowlist; the CCI's packing, errors and recovery;
//   - the sensor tables' header (generated from data/camera by the build) against data/camera/MANIFEST's counts.
//   c++ -std=c++20 -Wall -Wextra -Werror -I.. -I../../ErhaiKeyboard -I<gen> camera_host.cpp -o /tmp/camera_host && /tmp/camera_host
#include "CameraPower.h"
#include "CameraSurvey.h"
#include "CameraStream.h"
#include "CameraIsp.h"
#include "Sm8750CameraABI.h"
#include "CameraTables.h"
#include "CameraReset.h"
#include "CameraLease.h"
#include "isp_frame.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace sm8750camera;
using erhaicamera::Supply;
constexpr const Sensor &kRear = *sensorAt(kSm8750CameraRear), &kFront = *sensorAt(kSm8750CameraFront);
constexpr unsigned railOf(const Sensor &s, Supply w) { return s.supply[unsigned(w)]; }
constexpr unsigned kRailRearVddio = railOf(kRear, Supply::dovdd), kRailRearVddd = railOf(kRear, Supply::dvdd),
                   kRailRearAfvdd = railOf(kRear, Supply::avdd), kRailRearLens = kRear.lens.rail;
constexpr unsigned kRailFrontVddio = railOf(kFront, Supply::dovdd), kRailFrontDvdd = railOf(kFront, Supply::dvdd),
                   kRailFrontAvdd = railOf(kFront, Supply::avdd);
static int failures;
#define CHECK(c)                                                                 \
  do {                                                                           \
    if (!(c)) {                                                                  \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                   \
      ++failures;                                                                \
    }                                                                            \
  } while (0)

// --------------------------------------------------------------------------------------------------------- the I2C slave
struct Slave {
  uint8_t address = 0x10;
  std::map<uint16_t, uint8_t> reg;
  uint16_t pointer = 0;
  bool sdaLow = false, sclLow = false, masterSda = true, masterScl = true, lastSda = true, lastScl = true;
  enum { idle, addr, ackAddr, wr, ackWr, rd, rdAck, ignore } st = idle;
  int bits = 0, wbytes = 0;
  uint8_t shift = 0, byte = 0;
  bool reading = false, masterAck = false, present = true;
  unsigned writes = 0, starts = 0, acks = 0;
  std::function<bool()> ready;
  bool sda() const { return masterSda && !sdaLow; }
  bool scl() const { return masterScl && !sclLow; }
  void load()
  {
    byte = reg.count(pointer) ? reg[pointer] : 0;
    ++pointer;
    sdaLow = !(byte & 0x80);
  }
  void rising()
  {
    if (st == addr || st == wr) {
      shift = uint8_t(shift << 1 | (sda() ? 1 : 0));
      ++bits;
    } else if (st == rdAck) {
      masterAck = !sda();
    }
  }
  void falling()
  {
    switch (st) {
    case addr:
      if (bits == 8) {
        if ((shift >> 1) == address && present && ready && ready()) {
          st = ackAddr;
          reading = shift & 1;
          sdaLow = true;
          ++acks;
        } else {
          st = ignore;
        }
      }
      break;
    case ackAddr:
      sdaLow = false;
      if (reading) {
        st = rd;
        bits = 0;
        load();
      } else {
        st = wr;
        bits = 0;
        shift = 0;
        wbytes = 0;
      }
      break;
    case wr:
      if (bits == 8) {
        if (wbytes == 0) pointer = uint16_t(shift << 8);
        else if (wbytes == 1) pointer = uint16_t(pointer | shift);
        else {
          reg[pointer++] = shift;
          ++writes;
        }
        ++wbytes;
        st = ackWr;
        sdaLow = true;
      }
      break;
    case ackWr:
      sdaLow = false;
      st = wr;
      bits = 0;
      shift = 0;
      break;
    case rd:
      if (++bits < 8) sdaLow = !((byte >> (7 - bits)) & 1);
      else {
        sdaLow = false;
        st = rdAck;
      }
      break;
    case rdAck:
      if (masterAck) {
        st = rd;
        bits = 0;
        load();
      } else {
        st = ignore;
        sdaLow = false;
      }
      break;
    default: break;
    }
  }
  void update()
  {
    const bool s = sda(), c = scl();
    if (c && lastScl && lastSda && !s) {
      st = addr;
      bits = 0;
      shift = 0;
      ++starts;
    } else if (c && lastScl && !lastSda && s) {
      st = idle;
    } else if (c && !lastScl) {
      rising();
    } else if (!c && lastScl) {
      falling();
    }
    lastSda = sda();
    lastScl = scl();
  }
};

// ---------------------------------------------------------------------------------------------------------- the board
struct PmicLdo {
  uint8_t sid, page, subtype = 0x31;
  uint16_t mv = 1800;
  uint8_t mode = 0x05, en = 0;
  int apid;
};

// CAMCC's: what the survey reads, level 3's others and the sensors' CSIPHYs.
static std::vector<uint32_t> camcc(bool rcgs) {
  std::vector<uint32_t> v;
  if (rcgs) for (const Reg &c : kCcRcgs) v.push_back(c.off);
  else {
    for (const Reg &b : kCcBranches) v.push_back(b.off);
    v.insert(v.end(), {kCcCamnocNrtAxi, kCcCamnocRtIfeLite, kCcQdssDebugXo});
  }
  for (const Sensor &s : kSensors) {
    if (rcgs) v.push_back(csiTimerRcg(s.phy));
    else v.insert(v.end(), {csiTimerBranch(s.phy), csiphyBranch(s.phy)});
  }
  return v;
}

struct Board {
  const std::vector<uint32_t> ccBranches = camcc(false), ccRcgs = camcc(true);
  std::map<uint64_t, uint32_t> r;   // every register's value
  std::vector<std::string> violations;
  uint64_t now = 0;
  unsigned loads = 0, stores = 0, quietStores = 0, cciStarts = 0;
  // injections
  bool titanStuck = false, rearAbsent = false, frontAbsent = false, sdaStuck = false, pllNoLock = false;
  bool requireMxc = false, mxcVoted = false;   // CAMCC stalls without MXC (the tablet's case is unknown: the strict model)
  uint16_t rearId = 0xc658, frontId = 0xd154;
  int vrmFail = -1, wrongMv = -1;
  uint16_t wrongMvValue = 0;
  bool rearReleased = false, smmuHeld = false;
  std::map<unsigned,uint8_t> resetRegs;
  bool noCmdDb[kRailCount] = {};
  // PMIC
  std::vector<PmicLdo> ldo;
  // timing
  int64_t at[32];
  enum { tRearVddd, tRearVdda, tRearVddio, tRearAfvdd, tRearMclk, tRearReset, tFrontVddio, tFrontDvdd, tFrontAvdd, tFrontMclk,
         tFrontReset, tRearResetLow, tRearMclkOff, tRearVdddOff, tRearVddaOff, tFrontResetLow, tFrontMclkOff, tFrontRailOff };
  Slave rearSlave, frontSlave;
  // The focus motor: it answers with its supply up, and drops what is written while it still moves (lensMoveUs).
  struct Lens {
    std::map<uint8_t, uint8_t> reg;
    std::vector<unsigned> positions;
    uint64_t movedAt = 0, railAt = 0;
    unsigned dropped = 0, rested = ~0u;   // rested: the position when the supply went
    bool absent = false, onLiveBus = false;   // onLiveBus: its supply came up after the controller's reset
  } lens;
  static constexpr uint64_t lensMoveUs = 10710;   // 3/4 of 14.28 ms
  bool lensWrite(const std::vector<uint8_t> &bytes)
  {
    if (lens.absent || !railOn(kRailRearLens) || !railOn(kRailRearVddio) || now < lens.railAt + 10000) return false;
    if (!lens.positions.empty() && now < lens.movedAt + lensMoveUs) {
      ++lens.dropped;
      return true;
    }
    for (unsigned i = 1; i < bytes.size(); ++i) lens.reg[uint8_t(bytes[0] + i - 1)] = bytes[i];
    if (bytes[0] == 3 && bytes.size() == 3) {
      lens.positions.push_back(unsigned(bytes[1]) << 8 | bytes[2]);
      lens.movedAt = now;
    }
    return true;
  }
  const uint8_t eeprom[6] = {0x34, 0x02, 0x68, 0x01, 0xc8, 0x01};   // at 0x40; made up
  uint16_t eepromPointer = 0;
  // CCI
  std::vector<uint32_t> queue[2];
  std::vector<uint32_t> readFifo;
  bool cciReset = false;
  unsigned railVotes = 0;
  std::vector<std::string> vrmLog;
  // Level 3: CAMCC PLL0, the CAMSS blocks, the SMMU, the frame buffer, the frames.
  bool pll0NoLock = false, csidResetStuck = false, sensorMute = false, framePadded = false, dmaFail = false;
  bool wmStopStuck = false, cbTlbSyncStuck = false;
  unsigned extraLines = 0;   // a frame longer than the mode by this many lines (an overflow)
  // Live alternating-target injections and checks: extraLinesAtFrame makes only that written frame (1: the first) longer by
  // extraLines; controlFailAfter fails that exposure write (0x3e00, counted from 1, tables and configuration included);
  // strictWmOff (live cases only) records disabling the write master with an address still queued; aupWhilePending counts an
  // AUP with one queued.
  unsigned extraLinesAtFrame = 0, controlFailAfter = 0, exposureWrites = 0, aupWhilePending = 0;
  bool strictWmOff = false;
  std::function<void(unsigned frame, bool before)> frameHook;   // around each written frame (frame: 1 the first)
  std::function<void(uint32_t addr)> aupHook;                   // on every AUP with the latched WM image address (>> 8)
  bool mm1On = false;
  // The tablet's rules (tabletC1/tabletC3): an MCLK RCG on the XO has a root and its branch runs only while GCC's camera XO branch
  // is enabled; a BUF_DONE set at once at stream-on, before any frame (a stale bit).
  bool mclkNeedsCameraXo = false, mclkNeedsTitan = false, staleBufDoneAtStart = false, staleSeen = false, bufDoneAtRdiStart = false;
  unsigned smmuStores = 0;
  // The order of the power-down's events (the teardown check): "wm off", "rdi stop", "smmu sync", "camnoc off", "hf axi off",
  // "mm1 off", "titan off", "mxc off".
  std::vector<std::string> events;
  long lastEvent(const char *what) const
  {
    for (size_t i = events.size(); i-- > 0;)
      if (events[i] == what) return long(i);
    return -1;
  }
  uint64_t memPa = 0x880003000ull, tablePa = 0x8f0007000ull;   // non-2MiB-aligned bases to exercise 4 KiB L3 pages
  std::vector<uint8_t> mem;
  std::vector<uint64_t> memPagePas;
  std::map<uint64_t, uint32_t> paToPageIdx;
  std::vector<uint64_t> tableMem;
  std::vector<uint64_t> tablePagePas;
  std::map<uint64_t, uint32_t> tablePaToIdx;
  std::vector<uint32_t> aupFifo;   // the write master's latched addresses (address >> 8)
  bool rupPending = false;
  uint64_t nextFrameAt = 0;
  unsigned framesWritten = 0, framesDropped = 0, smmuFaults = 0, allocs = 0, frees = 0, cleans = 0, invalidates = 0;
  unsigned tlbContextSyncs = 0, tlbGlobalSyncs = 0;
  bool tableCleaned = false;
  uint64_t dmaOrderSeq = 0, tableCleanSeq = 0, ttbr0WriteSeq = 0, sctlrEnableSeq = 0;
  uint64_t liveAllocatedBytes = 0, peakAllocatedBytes = 0;
  unsigned mclkPllConfigWrites = 0, mclkPllResetClears = 0, camPll0ConfigWrites = 0, camPll0ResetClears = 0;
  unsigned rgb[8][4];              // the colour bars: each band's value per Bayer position (10 bits)
  // The scene: 0 the flat grey 300 + position (exposure and gain ignored); else a lit scene whose value above the black level (64)
  // is scene * exposure * gain / 1x / 1000 (at most 1023), with the controls a frame late (they apply at the next frame).
  uint64_t scene[2] = {0, 0};      // rear, front
  uint64_t sceneEg[2] = {0, 0};    // exposure x gain / 1x as latched for the frame being written
  unsigned sceneEgSet[2] = {0, 0};
  bool sceneBlack = false;         // no light at all: the black level whatever the controls
  uint64_t controlsEg(bool rear) const
  {
    const Slave &s = rear ? rearSlave : frontSlave;
    auto at = [&](uint16_t a) -> uint64_t { return s.reg.count(a) ? s.reg.at(a) : 0; };
    const auto code=at(rear ? 0x3e09 : 0x3e08);
    unsigned stage=code==0 ? 0 : code==8 ? 1 : code==9 ? 2 : code==11 ? 3 : 4;
    return ((at(0x3e00)<<16|at(0x3e01)<<8|at(0x3e02))>>5) * (at(0x3e07)<<3<<stage)/1024;

  }

  Board()
  {
    for (unsigned b = 0; b < 8; ++b)
      for (unsigned p = 0; p < 4; ++p) rgb[b][p] = 64 + 100 * b + 20 * p;
    for (auto &x : at) x = -1;
    // GCC: the AHB/XO branches on (their reset state), the AXI ones off.
    for (uint32_t o : {kGccCameraAhb, kGccCameraXo, kGccMclkAhb}) r[kGcc + o] = 0x1;
    for (uint32_t o : {kGccCameraHfAxi, kGccCameraSfAxi, kGccQmipNrt, kGccQmipRt, kGccQmipCmd}) r[kGcc + o] = 0x80000000u;
    r[kGcc + kGccQup2Vote] = 0;
    for (uint32_t o : {kGccQup2MAhb, kGccQup2SAhb, kGccQup2Core, kGccQup2Core2x, kGccQup2S1}) r[kGcc + o] = 0x80000000u;
    r[kGcc + kGccQup2S1Rcg] = 0x80000000u;
    // CAMCC: everything off, TITAN_TOP collapsed with other wait values.
    for (const Reg &g : kCcGdscs) {
      r[kCamCc + g.off] = 0x00222001;
      r[kCamCc + g.off + 4] = kGdscCfgDownDone;
    }
    for (uint32_t b : ccBranches) r[kCamCc + b] = 0x80000000u;
    for (uint32_t c : ccRcgs) {
      r[kCamCc + c] = 0x80000000u;
      r[kCamCc + c + 4] = 0;
    }
    r[kCamCc + kCcSlowAhbRcg + 4] = 0x0000020f;   // found on a PLL source: level 2 must switch it to the XO and back
    for (unsigned n = 0; n < kMclkCount; ++n) {
      r[kMclkCc + mclkRcg(n)] = 0x80000000u;
      for (uint32_t o : {kRcgCfg, kRcgM, kRcgN, kRcgD}) r[kMclkCc + mclkRcg(n) + o] = 0;
      r[kMclkCc + mclkBranch(n)] = 0x80000000u;
    }
    for (uint32_t o = 0; o <= 0x30; o += 4) r[kMclkCc + kMclkPll + o] = 0;
    r[kCamCc + kCcCci0Rcg + kRcgM] = r[kCamCc + kCcCci0Rcg + kRcgN] = r[kCamCc + kCcCci0Rcg + kRcgD] = 0;
    r[kMclkCc + kMclkSleep] = 0x1;
    // TLMM: the DT's sleep states (reset/enable output low with pull-down, MCLK pins in their function with pull-down), the buses
    // as GPIO inputs; egpio present on the pins that have it, owned by another processor on one of them.
    auto pin = [&](unsigned gpio, uint32_t cfg, uint32_t io) {
      r[tlmmCfg(gpio)] = cfg;
      r[tlmmIo(gpio)] = io;
    };
    pin(6, 0x201 | kTlmmEgpioPresent | kTlmmEgpioEnable, 0);
    pin(7, 0x201 | kTlmmEgpioPresent, 0);
    pin(175, 0x201 | kTlmmEgpioPresent | kTlmmEgpioEnable, 0);
    pin(176, 0x201 | kTlmmEgpioPresent | kTlmmEgpioEnable, 0);
    pin(90, 1u << 2 | 1u << 6 | 1, 0);
    pin(93, 1u << 2 | 1, 0);
    pin(115, 0x1, 0);
    pin(116, 0x1, 0);
    pin(4, 1u << 6 | kTlmmEgpioPresent | kTlmmEgpioEnable, 0);
    pin(5, 1u << 6 | kTlmmEgpioPresent | kTlmmEgpioEnable, 0);
    // CCI0
    r[kCci0 + kCciHwVersion] = 0x20000000;
    // SMMU: 64 groups (stage 1 supported), 83 banks, NUMPAGENDXB 6 (128 global pages, then the banks); 40-bit output, 4 KiB tables
    r[kSmmu + 0x20] = 64 | 1u << 30;
    r[kSmmu + 0x24] = 6u << 28 | 83;   // the tablet's (Sm8750Video's survey: 128 pages, 83 banks)
    r[kSmmu + 0x28] = 2u << 4 | 1u << 12;
    r[kSmmu] = 0x002d0406;             // c1's SCR0 (USFCFG set: an unmatched stream faults)
    // PLL0 off
    for (uint32_t o = 0; o <= 0x30; o += 4) r[kCamCc + kCcPll0 + o] = 0;
    // PMIC: the camera LDOs off. L1I and L3I at the SM8550 page (0x40 + n - 1), the rest at 0xc0 + n.
    int apid = 100;
    for (unsigned i = 0; i < kRailCount; ++i) {
      const Rail &t = kRails[i];
      PmicLdo l{t.sid, t.sid == 8 ? ldoPageAlt(t.ldo) : ldoPage(t.ldo), 0x31, 1800, 0x05, 0, apid++};
      l.mv = 1504;
      ldo.push_back(l);
    }
    rearSlave.address=0x36;
    rearSlave.reg[0x3107] = 0xc6;
    rearSlave.reg[0x3108] = 0x58;
    frontSlave.reg[0x3107] = 0xd1;
    frontSlave.reg[0x3108] = 0x54;
    rearSlave.ready = [this] { return sensorReady(true); };
    frontSlave.ready = [this] { return sensorReady(false); };
  }

  // ------------------------------------------------------------------------------------------- derived state and gates
  uint32_t v(uint64_t pa) const
  {
    auto it = r.find(pa);
    return it == r.end() ? 0 : it->second;
  }
  bool running(uint64_t cbcr) const { return !(v(cbcr) & kCbcrClkOff); }
  bool titan() const { return v(kCamCc + kGdscTitanTop) & kGdscPwrOn; }
  bool railOn(unsigned i) const { return ldo[i].en & 0x80; }
  bool pinHigh(unsigned gpio) const
  {
    const uint32_t c = v(tlmmCfg(gpio)), io = v(tlmmIo(gpio));
    return pinFunction(c) == 0 && (c & kTlmmOe) && (io & kTlmmOut);
  }
  bool mclkRunning(unsigned n) const { return running(kMclkCc + mclkBranch(n)); }
  bool sensorReady(bool rear) const
  {
    if (rear) {
      if (rearAbsent) return false;
      return railOn(kRailRearVddd) && railOn(kRailRearVddio) && railOn(kRailRearAfvdd) && mclkRunning(1) && rearReleased && at[tRearReset] >= 0 &&
             int64_t(now) >= at[tRearReset] + 12000;
    }
    if (frontAbsent) return false;
    return railOn(kRailFrontVddio) && railOn(kRailFrontDvdd) && railOn(kRailFrontAvdd) && mclkRunning(4) && pinHigh(7) && at[tFrontReset] >= 0 &&
           int64_t(now) >= at[tFrontReset] + 12000;
  }
  bool inRange(uint64_t pa, uint64_t base, uint64_t bytes) const { return pa >= base && pa < base + bytes; }
  bool camssRange(uint64_t pa) const
  {
    for (const Block &b : kBlocks)
      if (inRange(pa, b.pa, 0x1000)) return true;
    return inRange(pa, kCci0, kCci0Bytes) || inRange(pa, kTfeLite0, kTfeLiteBytes) || inRange(pa, csiphyBase(4), kCsiphyBytes) ||
           inRange(pa, csiphyBase(5), kCsiphyBytes);
  }
  // Whether an access to pa would complete on the real bus: every block's register access with its block's clocks, its power
  // domain and the votes under them held.
  const char *gate(uint64_t pa) const
  {
    if (inRange(pa, kCamCc, kCamCcBytes) && !gccClockOn(v(kGcc + kGccCameraAhb))) return "CAMCC without GCC's camera AHB";
    if (inRange(pa, kCamCc, kCamCcBytes) && requireMxc && !mxcVoted) return "CAMCC without MXC";
    if (camssRange(pa) && requireMxc && !mxcVoted) return "a CAMSS block without CAMCC's domains (MXC)";
    if (inRange(pa, kMclkCc, kMclkCcBytes) && !gccClockOn(v(kGcc + kGccMclkAhb))) return "the MCLK controller without its AHB";
    const bool camAhb = gccClockOn(v(kGcc + kGccCameraAhb)) && titan() && running(kCamCc + kCcCamTopAhb);
    if (inRange(pa, kCci0, kCci0Bytes) && !(camAhb && running(kCamCc + kCcCci0))) return "CCI0 unpowered or unclocked";
    for (const Block &b : kBlocks)
      if (inRange(pa, b.pa, 0x1000) && !(camAhb && running(kCamCc + b.branch))) return "a CAMSS block unpowered or unclocked";
    if (inRange(pa, kTfeLite0, kTfeLiteBytes) && !(camAhb && running(kCamCc + kCcIfeLite) && running(kCamCc + kCcIfeLiteAhb)))
      return "TFE-lite0 unpowered or unclocked";
    if (inRange(pa, kCsidLite0, 0x1000) && !running(kCamCc + kCcIfeLiteCphyRx)) return "CSID-lite0 without its PHY RX clock";
    for (unsigned n : {4u, 5u})
      if (inRange(pa, csiphyBase(n), kCsiphyBytes) && !(camAhb && running(kCamCc + csiphyBranch(n)) && running(kCamCc + csiTimerBranch(n))))
        return "a CSIPHY unpowered or unclocked";
    if (inRange(pa, kQup2Se1, 0x4000)) return "QUP2 SE1 (never clocked in this model)";
    return nullptr;
  }

  // ------------------------------------------------------------------------------------------------- loads and stores
  uint32_t rd(uint64_t pa)
  {
    ++loads;
    if (const char *g = gate(pa)) {
      violations.push_back(std::string("load stalled: ") + g);
      return 0xffffffffu;
    }
    if (inRange(pa, kTlmm, 0x200000) && (pa & 0xfff) == 4) return ioValue(pa);
    if (pa == kCci0 + cciReadData(kCciMaster)) {
      if (readFifo.empty()) return 0;
      const uint32_t w = readFifo.front();
      readFifo.erase(readFifo.begin());
      r[kCci0 + cciReadLevel(kCciMaster)] = uint32_t(readFifo.size());
      return w;
    }
    if (cbTlbSyncStuck && inRange(pa, kSmmu, kSmmuBytes)) {
      const uint32_t off = uint32_t(pa - kSmmu);
      const unsigned pages = 1u << (((v(kSmmu + 0x24) >> 28) & 7u) + 1);
      if (off >= pages * 4096u && (off & 0xfffu) == iova::kCbTlbStatus) return 1u;
    }
    return v(pa);
  }
  uint32_t ioValue(uint64_t pa)
  {
    const unsigned gpio = unsigned((pa - kTlmm) / kTlmmStride);
    uint32_t io = v(pa) & kTlmmOut;
    bool level = false;
    if (gpio == 4 || gpio == 5 || gpio == 115 || gpio == 116) {
      level = line(gpio);
    } else {
      const uint32_t c = v(tlmmCfg(gpio));
      level = (c & kTlmmOe) && (v(pa) & kTlmmOut);
    }
    return io | (level ? kTlmmIn : 0);
  }
  bool ourLow(unsigned gpio) const
  {
    const uint32_t c = v(tlmmCfg(gpio));
    return pinFunction(c) == 0 && (c & kTlmmOe) && !(v(tlmmIo(gpio)) & kTlmmOut);
  }
  bool pulled(unsigned gpio) const
  {
    const bool front = gpio == 4 || gpio == 5;
    const bool supply = front ? railOn(kRailFrontVddio) : railOn(kRailRearVddio);
    return supply && (v(tlmmCfg(gpio)) & kTlmmPullMask) == 3;
  }
  bool line(unsigned gpio)
  {
    Slave &s = (gpio == 4 || gpio == 5) ? frontSlave : rearSlave;
    const bool sda = gpio == 4 || gpio == 115;
    if (sda && sdaStuck) return false;
    return pulled(gpio) && !ourLow(gpio) && !(sda ? s.sdaLow : s.sclLow);
  }
  void syncSlave(bool front)
  {
    Slave &s = front ? frontSlave : rearSlave;
    const unsigned sda = front ? 4 : 115, scl = front ? 5 : 116;
    if (pinFunction(v(tlmmCfg(sda))) != 0) return;   // CCI owns the rear pins
    s.masterSda = pulled(sda) && !ourLow(sda) && !(sdaStuck && front);
    s.masterScl = pulled(scl) && !ourLow(scl);
    s.update();
  }
  // Our window is live: the camera stream's group valid and translating through a bank with translation on and our table.
  bool windowLive() const
  {
    const unsigned groups = v(kSmmu + 0x20) & 0xffu, pages = 1u << (((v(kSmmu + 0x24) >> 28) & 7u) + 1);
    for (unsigned i = 0; i < groups; ++i) {
      const uint32_t smr = v(kSmmu + 0x800 + 4 * i);
      if (!(smr & 0x80000000u) || (smr & 0x7fffu) != kCamStream) continue;
      const uint32_t s2cr = v(kSmmu + 0xc00 + 4 * i);
      const uint64_t cb = kSmmu + uint64_t(pages + (s2cr & 0xffu)) * 4096;
      const uint64_t ttbr = uint64_t(v(cb + 0x20)) | uint64_t(v(cb + 0x24) & 0xffffu) << 32;
      return ((s2cr >> 16) & 3u) == 0 && (v(cb) & 1u) && ttbr == tablePa;
    }
    return false;
  }
  bool wmEnabled() const { return v(kTfeLite0 + kWm0 + kWmCfg) & kWmEnable; }
  bool cameraNocUp() const
  {
    return mm1On && (v(kGcc + kGccCameraHfAxi) & kCbcrEnable) && running(kCamCc + kCcCamnocRtAxi);
  }
  // The apps SMMU as the hypervisor presents it (c1: IDR0 0x4c017e7f, stage 1 only): a store of a configuration it does not have
  // aborts (c3rp/c3r: the free group's S2CR 0x0300006e written back, "Unhandled implementation specific error"); the TLB
  // maintenance of the camera's stream needs the camera NoC (the camera TBU: inferred, the conservative rule).
  void smmuStore(uint32_t off, uint32_t value)
  {
    ++smmuStores;
    const uint32_t idr0 = v(kSmmu + 0x20), idr1 = v(kSmmu + 0x24);
    const unsigned banks = idr1 & 0xffu, pages = 1u << (((idr1 >> 28) & 7u) + 1);
    char why[160] = {};
    if (off >= 0xc00 && off < 0xc00 + 4 * 128) {
      const uint32_t type = (value >> 16) & 3u;
      if (type == 3 || (type == 0 && (value & 0xffu) >= banks))
        std::snprintf(why, sizeof why, "SMMU abort: S2CR %u := %08x (bank %u of %u)", (off - 0xc00) / 4, value, value & 0xffu, banks);
    } else if (off >= 0x1000 && off < 0x1000 + 4 * 128) {
      const uint32_t type = (value >> 16) & 3u;
      if (type == 1 ? !(idr0 & (1u << 30)) : !(idr0 & (1u << 29)))
        std::snprintf(why, sizeof why, "SMMU abort: CBAR %u := %08x (a context type this SMMU lacks)", (off - 0x1000) / 4, value);
    } else if (off == 0x68 || off == 0x70 || (off >= pages * 4096 && ((off & 0xfff) == 0x618 || (off & 0xfff) == 0x7f0))) {
      if (!cameraNocUp()) std::snprintf(why, sizeof why, "SMMU TLB maintenance (%#x) without the camera NoC voted and clocked", off);
      if (off == 0x70) {
        ++tlbGlobalSyncs;
        events.push_back("smmu sync");
      } else if (off >= pages * 4096 && (off & 0xfff) == 0x7f0) {
        ++tlbContextSyncs;
      }
    } else if (off >= pages * 4096 && !tableMem.empty()) {
      if ((off & 0xfff) == iova::kCbTtbr0Lo && value != 0) {
        if (!tableCleaned) std::snprintf(why, sizeof why, "SMMU TTBR0 written before page tables cacheClean");
        ttbr0WriteSeq = ++dmaOrderSeq;
      } else if ((off & 0xfff) == iova::kCbSctlr && (value & iova::kSctlrM)) {
        if (!tableCleaned) std::snprintf(why, sizeof why, "SMMU SCTLR.M enabled before page tables cacheClean");
        sctlrEnableSeq = ++dmaOrderSeq;
      }
    }
    if (why[0]) {
      violations.push_back(why);
      return;
    }
    r[kSmmu + off] = value;
  }
  void wr(uint64_t pa, uint32_t value)
  {
    ++stores;
    if (const char *g = gate(pa)) {
      violations.push_back(std::string("store stalled: ") + g);
      return;
    }
    if (inRange(pa, kSmmu, kSmmuBytes) && !smmuHeld) violations.push_back("SMMU write without lock");
    if (inRange(pa, kSmmu, kSmmuBytes)) return smmuStore(uint32_t(pa - kSmmu), value);
    if (wmStopStuck && pa == kTfeLite0 + kWm0 + kWmCfg && !(value & kWmEnable)) return;
    if (pa == kTfeLite0 + kWm0 + kWmCfg && !(value & kWmEnable) && wmEnabled()) {
      events.push_back("wm off");
      if (strictWmOff && !aupFifo.empty()) violations.push_back("WM disabled with a queued address");
    }
    if (pa == kCsidLite0 + kCsidRdiCtrl && !(value & 1u) && (v(pa) & 1u)) events.push_back("rdi stop");
    if (pa == kCsidLite0 + kCsidRstCmd) events.push_back("csid reset");
    for (unsigned n : {4u, 5u}) {
      if (pa != csiphyBase(n) + kCsiphyTableCommon + 5 * 4 || value || !v(pa)) continue;
      events.push_back("phy off");
      const auto &regs = (n == 4 ? rearSlave : frontSlave).reg;
      const auto stream = regs.find(0x0100);
      if (stream != regs.end() && (stream->second & 1) && sensorReady(n == 4))
        violations.push_back("PHY disabled before sensor stream-off or sensor reset");
    }
    if ((pa == kGcc + kGccCameraHfAxi || pa == kCamCc + kCcCamnocRtAxi) && !(value & kCbcrEnable) && (v(pa) & kCbcrEnable)) {
      events.push_back(pa == kGcc + kGccCameraHfAxi ? "hf axi off" : "camnoc off");
      if (wmEnabled()) violations.push_back("the camera NoC's clock off while the write master is enabled");
      if (windowLive()) violations.push_back("the camera NoC's clock off while the SMMU window is live");
    }
    if (inRange(pa, kTlmm, 0x200000)) {
      const unsigned gpio = unsigned((pa - kTlmm) / kTlmmStride);
      if ((pa & 0xfff) == 4) value &= kTlmmOut;
      const bool wasHigh[2] = {rearReleased, pinHigh(7)};
      const bool mclkWas[2] = {mclkRunning(1), mclkRunning(4)};
      (void)mclkWas;
      r[pa] = value;
      if ((gpio == 4 || gpio == 5 || gpio == 115 || gpio == 116) && pinFunction(v(tlmmCfg(gpio))) == 0 && (v(tlmmCfg(gpio)) & kTlmmOe) &&
          (v(tlmmIo(gpio)) & kTlmmOut))
        violations.push_back("an I2C line driven high");
      if (gpio == 175 && railOn(kRailRearAfvdd) && at[tRearVdda] < 0) at[tRearVdda] = int64_t(now);
      if (gpio == 175 && !railOn(kRailRearAfvdd) && at[tRearVdda] >= 0 && at[tRearVddaOff] < 0) at[tRearVddaOff] = int64_t(now);
      if (gpio == 176 && railOn(kRailFrontAvdd) && at[tFrontAvdd] < 0) at[tFrontAvdd] = int64_t(now);
      if (gpio == 6 && rearReleased && !wasHigh[0]) at[tRearReset] = int64_t(now);
      if (gpio == 6 && !rearReleased && wasHigh[0]) at[tRearResetLow] = int64_t(now);
      if (gpio == 7 && pinHigh(7) && !wasHigh[1]) at[tFrontReset] = int64_t(now);
      if (gpio == 7 && !pinHigh(7) && wasHigh[1]) at[tFrontResetLow] = int64_t(now);
      if (gpio == 4 || gpio == 5) syncSlave(true);
      if (gpio == 115 || gpio == 116) syncSlave(false);
      return;
    }
    if (inRange(pa, kCci0, kCci0Bytes)) return cciWrite(uint32_t(pa - kCci0), value);
    if (inRange(pa, kCsidLite0, kCsidLiteBytes)) return csidWrite(uint32_t(pa - kCsidLite0), value);
    if (pa == kCamCc + kCcPll0 || pa == kCamCc + kCcPll0 + kPllOpmode) {
      if (pa == kCamCc + kCcPll0 && (v(pa) & kPllResetN) && !(value & kPllResetN)) ++camPll0ResetClears;
      r[pa] = value;
      const uint64_t p = kCamCc + kCcPll0;
      const uint32_t mode = v(p), op = v(p + kPllOpmode);
      const bool lock = (mode & kPllResetN) && (op & 1u) && v(p + kTaycanL) == kPll0LVal && v(p + kTaycanConfigCtl) == kPll0ConfigCtl &&
                        mxcVoted && !pll0NoLock;
      r[p] = (mode & ~kPllLockDet) | (lock ? kPllLockDet : 0);
      return;
    }
    if (pa >= kCamCc + kCcPll0 + kTaycanL && pa <= kCamCc + kCcPll0 + kTaycanConfigCtlU1) {
      const uint64_t p = kCamCc + kCcPll0;
      const bool dividerOrConfig = pa != p + kTaycanUserCtl ||
                                   (value & ~kPllOutputs) != (v(pa) & ~kPllOutputs) ||
                                   (!(v(pa) & kPllOutputs) && !(value & kPllOutputs));
      if (dividerOrConfig) {
        ++camPll0ConfigWrites;
        // Taycan ELU config registers must not be rewritten while RESET_N is deasserted (high).
        if (v(p) & kPllResetN)
          violations.push_back("CAMCC PLL0 config register rewritten while RESET_N is deasserted (high)");
      }
    }
    // CBCRs, GDSCs, RCGs, the PLL: by address.
    const uint64_t g = kCamCc + kGdscTitanTop;
    if (pa == g) {
      const bool wasOn = titan();
      r[pa] = value;
      const bool on = !(value & kGdscCollapse) && running(kCamCc + kCcGdscClk) && !titanStuck;
      if (on) {
        r[pa] |= kGdscPwrOn;
        r[pa + 4] = kGdscCfgUpDone;
      } else {
        if (wasOn) {
          events.push_back("titan off");
          if (wmEnabled()) violations.push_back("TITAN_TOP collapsed with the write master enabled");
          if (windowLive()) violations.push_back("TITAN_TOP collapsed while the SMMU window is live");
          resetCamss();   // collapsed: CSID, TFE and CSIPHY registers lose their state
        }
        r[pa] &= ~kGdscPwrOn;
        r[pa + 4] = (value & kGdscCollapse) ? kGdscCfgDownDone : 0;
        if (!(value & kGdscCollapse)) {
          // stays off: the branches under it stop
        }
      }
      return;
    }
    if (isCbcr(pa)) {
      const bool mclk1 = pa == kMclkCc + mclkBranch(1), mclk4 = pa == kMclkCc + mclkBranch(4);
      const bool was = running(pa);
      // A hardware-gated branch (HW_CTL) reads CLK_OFF set while idle, enabled or not (the tablet's GCC AHB branches).
      r[pa] = (value & ~kCbcrClkOff) | (branchCanRun(pa, value) && !(value & kCbcrHwCtl) ? 0 : kCbcrClkOff);
      if (mclk1 && running(pa) && !was) at[tRearMclk] = int64_t(now);
      if (mclk1 && !running(pa) && was) at[tRearMclkOff] = int64_t(now);
      if (mclk4 && running(pa) && !was) at[tFrontMclk] = int64_t(now);
      if (mclk4 && !running(pa) && was) at[tFrontMclkOff] = int64_t(now);
      return;
    }
    if (isRcgCmd(pa)) {
      // The update completes at once, if the configured source runs (a CAMCC PLL0 output: only with PLL0 locked, outputs on).
      const unsigned src = rcgSource(v(pa + kRcgCfg));
      bool camcc = false;   // level 3's sources only (level 2's found-on-a-PLL slow AHB keeps its old model)
      for (const L3Rcg &l : kL3Rcgs) camcc = camcc || pa == kCamCc + (l.off ? l.off : csiTimerRcg(kRear.phy)) || pa == kCamCc + csiTimerRcg(kFront.phy);
      uint32_t x = (value & kRcgUpdate) && camcc && src >= 1 && src <= 3 && !pll0Running() ? value : value & ~kRcgUpdate;
      if ((value & kRcgRootEn) && !(inRange(pa, kMclkCc, kMclkCcBytes) && src == 0 && !mclkXo())) x &= ~kRcgRootOff;
      else x |= kRcgRootOff;
      r[pa] = x;
      return;
    }
    if (pa == kMclkCc + kMclkPll || pa == kMclkCc + kMclkPll + 4) {
      if (pa == kMclkCc + kMclkPll && (v(pa) & 4u) && !(value & 4u)) ++mclkPllResetClears;
      r[pa] = value;
      const uint32_t mode = v(kMclkCc + kMclkPll), op = v(kMclkCc + kMclkPll + 4);
      const bool lock = (mode & 4u) && (op & 1u) && v(kMclkCc + kMclkPll + kPllRivianL) == 0x32 &&
                        v(kMclkCc + kMclkPll + 0x1c) == 0x12000000 && !pllNoLock && mclkXo();
      r[kMclkCc + kMclkPll] = (mode & ~kPllLockDet) | (lock ? kPllLockDet : 0);
      return;
    }
    if (pa >= kMclkCc + kMclkPll + 0x10 && pa <= kMclkCc + kMclkPll + 0x28 && pa != kMclkCc + kMclkPll + kPllRivianUserCtl) {
      ++mclkPllConfigWrites;
      // Rivian ELU config registers (L_VAL / USER_CTL_U / CONFIG_CTL*) must not be rewritten while RESET_N is deasserted (high).
      if (v(kMclkCc + kMclkPll) & 4u)
        violations.push_back("MCLK PLL0 config register rewritten while RESET_N is deasserted (high)");
    }
    r[pa] = value;
  }
  bool isCbcr(uint64_t pa) const
  {
    for (uint32_t o : {kGccCameraAhb, kGccCameraXo, kGccMclkAhb, kGccCameraHfAxi})
      if (pa == kGcc + o) return true;
    for (uint32_t b : ccBranches)
      if (pa == kCamCc + b) return true;
    for (unsigned n = 0; n < kMclkCount; ++n)
      if (pa == kMclkCc + mclkBranch(n)) return true;
    return false;
  }
  bool isRcgCmd(uint64_t pa) const
  {
    for (uint32_t c : ccRcgs)
      if (pa == kCamCc + c) return true;
    for (unsigned n = 0; n < kMclkCount; ++n)
      if (pa == kMclkCc + mclkRcg(n)) return true;
    return false;
  }
  bool branchCanRun(uint64_t pa, uint32_t value) const
  {
    if (!(value & kCbcrEnable)) return false;
    // A branch under TITAN_TOP runs only with it powered; the MCLK branch at 24 MHz only with the PLL locked.
    if (pa == kCamCc + kCcCamTopAhb || pa == kCamCc + kCcCci0) return titan();
    if ((pa == kMclkCc + mclkBranch(1) || pa == kMclkCc + mclkBranch(4)) &&
        rcgSource(v(kMclkCc + mclkRcg(pa == kMclkCc + mclkBranch(1) ? 1 : 4) + 4)) == 3)
      return v(kMclkCc + kMclkPll) & kPllLockDet;
    for (unsigned n = 0; n < kMclkCount; ++n)   // an MCLK from the XO (and the MCLK PLL's reference): GCC's camera XO (the tablet's)
      if (pa == kMclkCc + mclkBranch(n) && !mclkXo()) return false;
    // Level 3's branches: under TITAN_TOP, and only with their source running (a PLL0 output needs PLL0).
    if (inRange(pa, kCamCc, kCamCcBytes))
      if (const uint32_t rcg = rcgOfBranch(uint32_t(pa - kCamCc))) {
        if (!titan()) return false;
        const unsigned src = rcgSource(v(kCamCc + rcg + kRcgCfg));
        return src == 0 || (src <= 3 && pll0Running());
      }
    return true;
  }
  static uint32_t rcgOfBranch(uint32_t off)
  {
    switch (off) {
    case csiphyBranch(kRear.phy): case csiphyBranch(kFront.phy): case kCcIfeLiteCphyRx: case kCcCsidCsiphyRx: return kCcCphyRxRcg;
    case csiTimerBranch(kRear.phy): return csiTimerRcg(kRear.phy);
    case csiTimerBranch(kFront.phy): return csiTimerRcg(kFront.phy);
    case kCcCamnocRtAxi: case kCcCamnocNrtAxi: return kCcCamnocRtAxiRcg;
    case kCcIfeLite: case kCcCamnocRtIfeLite: return kCcIfeLiteRcg;
    case kCcIfeLiteCsid: return kCcIfeLiteCsidRcg;
    case kCcIfeLiteAhb: return kCcSlowAhbRcg;
    case kCcCamTopFastAhb: return kCcFastAhbRcg;
    case kCcQdssDebugXo: return kCcXoRcg;
    default: return 0;
    }
  }
  // An MCLK runs from the XO only with GCC's camera XO (mclkNeedsCameraXo) and TITAN_TOP up (mclkNeedsTitan).
  bool mclkXo() const
  {
    return (!mclkNeedsCameraXo || (v(kGcc + kGccCameraXo) & kCbcrEnable)) && (!mclkNeedsTitan || titan());
  }
  bool pll0Running() const
  {
    const uint64_t p = kCamCc + kCcPll0;
    return (v(p) & kPllLockDet) && (v(p) & kPllOutctrl) && (v(p + kPllOpmode) & 1u) && (v(p + kTaycanUserCtl) & kPllOutputs) == kPllOutputs;
  }

  // ------------------------------------------------------------------------------------------------- level 3's CAMSS
  void resetCamss()
  {
    for (auto it = r.begin(); it != r.end();) {
      const uint64_t pa = it->first;
      const bool camss = inRange(pa, kCsidLite0, kCsidLiteBytes) || inRange(pa, kTfeLite0, kTfeLiteBytes) ||
                         inRange(pa, csiphyBase(4), kCsiphyBytes) || inRange(pa, csiphyBase(5), kCsiphyBytes);
      it = camss ? r.erase(it) : std::next(it);
    }
    aupFifo.clear();
    rupPending = false;
    nextFrameAt = 0;
  }
  void csidWrite(uint32_t off, uint32_t value)
  {
    const uint64_t c = kCsidLite0;
    switch (off) {
    case kCsidRstCmd:
      if (!csidResetStuck) r[c + kCsidTopStatus] |= kCsidRstDone;
      aupFifo.clear();
      return;
    case kCsidTopClear: r[c + kCsidTopStatus] &= ~value; return;
    case kCsidBufClear: r[c + kCsidBufStatus] &= ~value; return;
    case kCsidRxClear: r[c + kCsidRxStatus] &= ~value; return;
    case kCsidRdiClear: r[c + kCsidRdiStatus] &= ~value; return;
    case kCsidIrqCmd: return;
    case kCsidRdiCtrl:   // (an injection: a BUF_DONE left set when RDI0 starts, before any frame)
      if ((value & 1u) && bufDoneAtRdiStart) r[c + kCsidBufStatus] |= kCsidBufRdi0;
      r[c + off] = value;
      return;
    case kCsidRupAup:
      // Each write with the AUP bit latches the write master's address; the RUP bit takes effect at the next frame's start.
      if (value & kCsidAupRdi0) {
        const uint32_t addr = v(kTfeLite0 + kWm0 + kWmImageAddr);
        if (aupHook) aupHook(addr);
        if (!aupFifo.empty()) ++aupWhilePending;
        aupFifo.push_back(addr);
      }
      if (aupFifo.size() > 4) aupFifo.erase(aupFifo.begin());
      if (value & kCsidRupRdi0) rupPending = true;
      r[c + off] = value;
      return;
    default: r[c + off] = value; return;
    }
  }
  unsigned phyOf() const
  {
    const uint32_t cfg = v(kCsidLite0 + kCsidRxCfg0);
    return (cfg >> 20) ? (cfg >> 20) - 1 : 99;
  }
  bool phyReady(unsigned n) const
  {
    const uint64_t b = csiphyBase(n), cm = b + kCsiphyTableCommon;
    if (v(cm + 4 * 5) != 0xd5 || v(cm + 4 * 6) != 1 || v(cm + 4 * 7) != 2) return false;
    const uint8_t settle = csiphySettle((n == kRear.phy ? kRear : kFront).chip->linkHz, 400000000);
    for (const CsiphyLaneReg &e : kCsiphyLaneRegs) {
      if (e.kind == 7) continue;
      if (v(b + e.offset) != (e.kind == 2 ? settle : e.value)) {
        // a register written twice (0x094: 0x00, then 0x07) holds its last value: only the last entry per offset counts
        bool later = false;
        for (const CsiphyLaneReg *q = &e + 1; q < kCsiphyLaneRegs + sizeof kCsiphyLaneRegs / sizeof kCsiphyLaneRegs[0]; ++q)
          later = later || (q->offset == e.offset && q->kind != 7);
        if (!later) return false;
      }
    }
    return true;
  }
  bool streamReady() const
  {
    const unsigned n = phyOf();
    if (n != 4 && n != 5) return false;
    const bool rear = n == 4;
    const Slave &s = rear ? rearSlave : frontSlave;
    auto it = s.reg.find(0x0100);
    const bool sensorOn = it != s.reg.end() && (it->second & 1) && !sensorMute && sensorReady(rear) &&
                          (!rear || rcgSource(v(kMclkCc + mclkRcg(1) + kRcgCfg)) == 3);   // the rear streams only at 24 MHz
    const uint64_t c = kCsidLite0;
    const bool csid = v(c + kCsidRxCfg0) == csidRxCfg0(4, n) && (v(c + kCsidRdiCfg0) & kRdiCfg0Enable) && v(c + kCsidRdiCtrl) == 1 &&
                      running(kCamCc + kCcIfeLiteCsid) && running(kCamCc + kCcIfeLiteCphyRx);
    const bool wm = v(kTfeLite0 + kWm0 + kWmCfg) == (kWmEnable | kWmFrameMode) && running(kCamCc + kCcIfeLite) &&
                    running(kCamCc + kCcCamnocRtAxi) && (v(kGcc + kGccCameraHfAxi) & kCbcrEnable) && mm1On;
    return titan() && sensorOn && phyReady(n) && csid && wm;
  }
  // The SMMU for stream 0x1c00: 3-level L1->L2->L3 4 KiB page walk over non-contiguous table pages; 0 when the write faults.
  const uint64_t *smmuTablePage(uint64_t pa) const
  {
    auto it = tablePaToIdx.find(pa);
    if (it == tablePaToIdx.end()) return nullptr;
    const size_t base = size_t(it->second) * 512u;
    if (base + 512u > tableMem.size()) return nullptr;
    return tableMem.data() + base;
  }
  uint64_t smmuTranslate(uint64_t bus) const
  {
    const unsigned groups = v(kSmmu + 0x20) & 0xffu, pages = 1u << (((v(kSmmu + 0x24) >> 28) & 7u) + 1);
    for (unsigned i = 0; i < groups; ++i) {
      const uint32_t smr = v(kSmmu + 0x800 + 4 * i);
      if (!(smr & 0x80000000u) || ((smr ^ kCamStream) & 0x7fffu & ~((smr >> 16) & 0x7fffu))) continue;
      const uint32_t s2cr = v(kSmmu + 0xc00 + 4 * i), type = (s2cr >> 16) & 3u;
      if (type == 1) return bus;
      if (type != 0) return 0;
      const unsigned b = s2cr & 0xffu;
      const uint64_t cb = kSmmu + uint64_t(pages + b) * 4096;
      if (!(v(cb) & 1u)) return (v(kSmmu + 0x1800 + 4 * b) & 1u) ? bus : bus & 0xffffffffull;
      if (bus >> 32) return 0;
      const uint64_t ttbr = uint64_t(v(cb + 0x20)) | uint64_t(v(cb + 0x24) & 0xffffu) << 32;
      const uint64_t *l1 = smmuTablePage(ttbr);
      if (!l1) return 0;
      const uint64_t d1 = l1[(bus >> 30) & 3u];
      if ((d1 & 3u) != 3u) return 0;
      const uint64_t *l2 = smmuTablePage(d1 & iova::kOutMask);
      if (!l2) return 0;
      const uint64_t d2 = l2[(bus >> 21) & 511u];
      if ((d2 & 3u) == 1u) {
        if (!(d2 & iova::kAf)) return 0;
        return (d2 & iova::kOutMask & ~0x1fffffull) | (bus & 0x1fffffull);
      }
      if ((d2 & 3u) != 3u) return 0;
      const uint64_t *l3 = smmuTablePage(d2 & iova::kOutMask);
      if (!l3) return 0;
      const uint64_t d3 = l3[(bus >> 12) & 511u];
      if ((d3 & 3u) != 3u || !(d3 & iova::kAf)) return 0;
      return (d3 & iova::kOutMask) | (bus & 0xfffu);
    }
    return 0;   // unmatched: USFCFG faults it
  }
  uint64_t cachedPage = ~0ull;   // one 4 KiB page's translation (a frame's writes walk the pages in order)
  uint32_t cachedPageIdx = ~0u;
  bool cachedMapped = false;
  void dmaWrite(uint64_t bus, uint8_t byte)
  {
    if ((bus >> 12) != cachedPage) {
      cachedPage = bus >> 12;
      const uint64_t pa = smmuTranslate(cachedPage << 12);
      auto it = pa ? paToPageIdx.find(pa & ~0xfffull) : paToPageIdx.end();
      if (it != paToPageIdx.end()) {
        cachedPageIdx = it->second;
        cachedMapped = true;
      } else {
        cachedPageIdx = ~0u;
        cachedMapped = false;
        if (pa) violations.push_back("a write master store outside the frame buffer");
      }
    }
    if (!cachedMapped) {
      ++smmuFaults;
      return;
    }
    mem[size_t(cachedPageIdx) * 4096u + size_t(bus & 0xfffu)] = byte;
  }
  unsigned interrupts = 0;
  // An edge-triggered line: a status set while another is uncleared raises nothing.
  void raise(uint32_t top)
  {
    const uint64_t c = kCsidLite0;
    const bool high = v(c + kCsidTopStatus) & v(c + kCsidTopMask);
    r[c + kCsidTopStatus] |= top;
    if (!high && (top & v(c + kCsidTopMask))) ++interrupts;
  }
  // One frame: the colour bars (the rear's test pattern) or a flat grey scene, RAW10 MIPI-packed, the lines unpadded (or padded to
  // 16 bytes with framePadded), written through the SMMU at the latched address; SOF/EOF, BUF_DONE, RUP_DONE.
  void produceFrame()
  {
    const uint64_t c = kCsidLite0;
    const bool rear = phyOf() == 4;
    const auto &sensor = rear ? rearSlave.reg : frontSlave.reg;
    const unsigned width = unsigned(sensor.at(0x3208))<<8 | sensor.at(0x3209);
    const unsigned frame = framesWritten + 1;
    unsigned height = (unsigned(sensor.at(0x320a))<<8 | sensor.at(0x320b));
    if (!extraLinesAtFrame || frame == extraLinesAtFrame) height += extraLines;
    r[c + kCsidRdiStatus] |= kRdiInputSof | kRdiCamifSof;
    if (v(c + kCsidRdiMask) & kRdiInputSof) raise(kCsidTopRdi0);
    if (rupPending) {
      r[c + kCsidRdiStatus] |= kRdiRupDone;
      rupPending = false;
    }
    cachedPage = ~0ull;   // the SMMU may have changed since the last frame
    if (aupFifo.empty()) {
      ++framesDropped;
      r[c + kCsidRdiStatus] |= 1u << 18;
      return;
    }
    const uint64_t base = uint64_t(aupFifo.front()) << 8;
    aupFifo.erase(aupFifo.begin());
    if (frameHook) frameHook(frame, true);
    const uint32_t bpl = raw10Bytes(width), stride = framePadded ? (bpl + 15u) & ~15u : bpl;
    const bool bars = rear && rearSlave.reg.count(0x0601) && rearSlave.reg.at(0x0601) == 2;
    const unsigned si = rear ? 0 : 1;
    const uint64_t eg = sceneEgSet[si] ? sceneEg[si] : controlsEg(rear);   // the controls of the frame before
    sceneEg[si] = controlsEg(rear);
    sceneEgSet[si] = 1;
    const uint64_t lit = scene[si] * eg / 1000;
    const unsigned sceneValue = sceneBlack ? 64 : scene[si] ? unsigned(64 + (lit > 959 ? 959 : lit)) : 300;
    for (unsigned y = 0; y < height; ++y)
      for (unsigned x = 0; x < width; x += 4) {
        uint8_t g[5] = {};
        for (unsigned k = 0; k < 4; ++k) {
          const unsigned px = x + k, pos = (y & 1u) * 2 + (px & 1u);
          const unsigned val = bars ? rgb[px * 8 / width][pos] : (sceneValue + pos > 1023 ? 1023 : sceneValue + pos);
          g[k] = uint8_t(val >> 2);
          g[4] |= uint8_t((val & 3u) << (2 * k));
        }
        for (unsigned k = 0; k < 5; ++k) dmaWrite(base + uint64_t(y) * stride + x / 4 * 5 + k, g[k]);
      }
    r[c + kCsidRdiStatus] |= kRdiInputEof | kRdiCamifEof;
    r[c + kCsidBufStatus] |= kCsidBufRdi0;
    raise(kCsidTopBufDone);
    ++framesWritten;
    if (frameHook) frameHook(frame, false);
  }
  void tick()
  {
    if (!streamReady()) {
      nextFrameAt = 0;
      return;
    }
    if (staleBufDoneAtStart && !staleSeen) {   // a BUF_DONE at once, no frame behind it
      staleSeen = true;
      r[kCsidLite0 + kCsidBufStatus] |= kCsidBufRdi0;
      raise(kCsidTopBufDone);
    }
    if (!nextFrameAt) nextFrameAt = now + 33333;
    while (now >= nextFrameAt) {
      produceFrame();
      nextFrameAt += 33333;
    }
  }

  // --------------------------------------------------------------------------------------------------------------- CCI
  void cciWrite(uint32_t off, uint32_t value)
  {
    const unsigned m = kCciMaster;
    if (off == kCciResetCmd) {
      cciReset = true;
      queue[0].clear();
      queue[1].clear();
      r[kCci0 + kCciIrqStatus] |= kCciRstDone;
      r[kCci0 + cciCurCount(m, 0)] = r[kCci0 + cciCurCount(m, 1)] = 0;
      return;
    }
    if (off == kCciHaltReq) {
      r[kCci0 + kCciIrqStatus] |= cciHaltAck(m);
      return;
    }
    if (off == kCciIrqClear) {
      r[kCci0 + kCciIrqStatus] &= ~value;
      return;
    }
    for (unsigned q = 0; q < 2; ++q)
      if (off == cciLoad(m, q)) {
        queue[q].push_back(value);
        r[kCci0 + cciCurCount(m, q)] = uint32_t(queue[q].size());
        return;
      }
    if (off == kCciQueueStart) {
      ++cciStarts;
      for (unsigned q = 0; q < 2; ++q)
        if (value & (1u << (2 * m + q))) runQueue(q);
      return;
    }
    r[kCci0 + off] = value;
  }
  void runQueue(unsigned q)
  {
    const unsigned m = kCciMaster;
    if (v(kCci0 + cciExecCount(m, q)) != queue[q].size()) violations.push_back("CCI queue started without EXEC_WORD_CNT");
    uint8_t address = 0;
    uint32_t status = 0;
    bool error = false;
    std::vector<uint8_t> bytes;
    const bool cciPinsPulled = (v(tlmmCfg(115)) & kTlmmPullMask) == 3 && (v(tlmmCfg(116)) & kTlmmPullMask) == 3;
    for (size_t i = 0; i < queue[q].size() && !error; ++i) {
      const uint32_t w = queue[q][i], cmd = w & 0xf;
      if (cmd == kCciSetParam) {
        address = uint8_t((w >> 4) & 0x7f);
      } else if (cmd == kCciWrite) {
        const unsigned count = (w >> 4) & 0xf;
        bytes.clear();
        for (unsigned b = 1; b <= count; ++b) {
          const size_t word = i + b / 4;
          bytes.push_back(uint8_t(queue[q][word] >> (8 * (b % 4))));
        }
        i += (count + 1 + 3) / 4 - 1;
        if (address == kRear.lens.address && lensWrite(bytes)) continue;
        if (address == kRear.lens.eeprom && sensorReady(true)) {
          if (bytes.size() != 2) violations.push_back("a write to the module's EEPROM");
          eepromPointer = uint16_t(bytes[0] << 8 | bytes[1]);
          continue;
        }
        const bool exposure = count >= 2 && uint16_t(bytes[0] << 8 | bytes[1]) == 0x3e00;
        if (exposure) ++exposureWrites;
        if (!cciPinsPulled || address != rearSlave.address || !sensorReady(true) ||
            (exposure && controlFailAfter && exposureWrites == controlFailAfter)) {
          error = true;
          status |= cciNack(m, q) | (1u << 13);
          break;
        }
        if (count >= 2) rearSlave.pointer = uint16_t(bytes[0] << 8 | bytes[1]);
        for (unsigned b = 2; b < count; ++b) rearSlave.reg[rearSlave.pointer++] = bytes[b];
      } else if (cmd == kCciRead) {
        const unsigned count = (w >> 4) & 0xf;
        const bool stored = address == kRear.lens.eeprom;
        if (!cciPinsPulled || (address != rearSlave.address && !stored) || !sensorReady(true)) {
          error = true;
          status |= cciNack(m, q) | (1u << 13);
          break;
        }
        std::vector<uint8_t> data = {uint8_t(address << 1 | 1)};
        for (unsigned b = 0; stored && b < count; ++b) data.push_back(eeprom[(eepromPointer - 0x40 + b) % sizeof eeprom]);
        for (unsigned b = 0; !stored && b < count; ++b) {
          const uint16_t p = rearSlave.pointer++;
          uint8_t val = rearSlave.reg.count(p) ? rearSlave.reg[p] : 0;
          if (p == 0x3107) val = uint8_t(rearId >> 8);
          if (p == 0x3108) val = uint8_t(rearId);
          data.push_back(val);
        }
        readFifo.clear();
        for (size_t b = 0; b < data.size(); b += 4) {
          uint32_t word = 0;
          for (size_t k = 0; k < 4 && b + k < data.size(); ++k) word |= uint32_t(data[b + k]) << (8 * k);
          readFifo.push_back(word);
        }
        if (count % 4 == 3) readFifo.push_back(0);   // the controller's count / 4 + 1 words
        r[kCci0 + cciReadLevel(m)] = uint32_t(readFifo.size());
        status |= cciRdDone(m);
      } else if (cmd == kCciReport) {
        status |= cciQReport(m, q);
      }
    }
    queue[q].clear();
    r[kCci0 + cciCurCount(m, q)] = 0;
    r[kCci0 + kCciIrqStatus] |= status;
  }

  // ------------------------------------------------------------------------------------------------------------- PMIC
  int apidOf(uint16_t ppid) const
  {
    for (const PmicLdo &l : ldo)
      if (uint16_t(l.sid << 8 | l.page) == ppid) return l.apid;
    return -1;
  }
  PmicLdo *byApid(int apid)
  {
    for (PmicLdo &l : ldo)
      if (l.apid == apid) return &l;
    return nullptr;
  }
  int pmicRead(int apid, uint8_t reg, uint8_t *value, unsigned n)
  {
    PmicLdo *l = byApid(apid);
    if (!l) return -5;
    for (unsigned i = 0; i < n; ++i) {
      const uint8_t a = uint8_t(reg + i);
      value[i] = a == kPmicType ? kPmicTypeLdo : a == kPmicSubtype ? l->subtype : a == kPmicStatus1 ? ((l->en & 0x80) ? kPmicReady : 0)
               : a == kPmicVset ? uint8_t(l->mv) : a == kPmicVset + 1 ? uint8_t(l->mv >> 8) : a == kPmicMode ? l->mode
               : a == kPmicEnCtl ? l->en : 0;
    }
    return 0;
  }
  int vrm(unsigned rail, const VrmCmd *cmds, unsigned n)
  {
    ++railVotes;
    if (int(rail) == vrmFail) return -60;
    if (sharedRail(rail)) for (unsigned i=0;i<n;++i)
      if (cmds[i].reg==kVrmEnable && !cmds[i].value) violations.push_back("shared rail disabled");
    PmicLdo &l = ldo[rail];
    char line[96];
    std::string s = kRails[rail].name;
    for (unsigned i = 0; i < n; ++i) {
      std::snprintf(line, sizeof line, " %u=%u", cmds[i].reg, cmds[i].value);
      s += line;
      if (cmds[i].reg == kVrmVoltage) l.mv = (int(rail) == wrongMv) ? wrongMvValue : uint16_t(cmds[i].value);
      if (cmds[i].reg == kVrmMode) l.mode = cmds[i].value == kVrmModeHpm ? 0x07 : 0x05;
      if (cmds[i].reg == kVrmEnable) {
        const bool was = l.en & 0x80;
        l.en = cmds[i].value ? 0x80 : 0;
        if (!was && cmds[i].value) {
          if (rail == kRailRearLens) {
            lens.railAt = now;
            lens.onLiveBus = cciReset;
          }
          if (rail == kRailRearVddd) at[tRearVddd] = int64_t(now);
          if (rail == kRailRearVddio) at[tRearVddio] = int64_t(now);
          if (rail == kRailRearAfvdd) at[tRearAfvdd] = int64_t(now);
          if (rail == kRailFrontVddio) at[tFrontVddio] = int64_t(now);
          if (rail == kRailFrontDvdd) at[tFrontDvdd] = int64_t(now);
        }
        if (was && !cmds[i].value) {
          if (rail == kRailRearLens) lens.rested = lens.positions.empty() ? 0 : lens.positions.back();
          if (rail == kRailRearVddd) at[tRearVdddOff] = int64_t(now);
          if (rail == kRailFrontVddio || rail == kRailFrontDvdd) at[tFrontRailOff] = int64_t(now);
        }
      }
    }
    vrmLog.push_back(s);
    return 0;
  }
  // The snapshot level 2 must leave unchanged: GCC/CAMCC/MCLKCC/TLMM registers and the rails' enables and modes. CCI0's own
  // registers are left as the reset made them (not compared); the PLL's lock bit is derived.
  std::map<uint64_t, uint32_t> snapshot() const
  {
    std::map<uint64_t, uint32_t> s;
    for (auto &[pa, val] : r)
      if (!inRange(pa, kCci0, kCci0Bytes)) s[pa] = val;
    // The rails' enables (a withdrawn vote leaves the mode and set point votes, as Sm8750WcnRails.h does: compared apart).
    for (unsigned i = 0; i < ldo.size(); ++i) s[0xf000000000ull + i] = uint32_t(ldo[i].en) << 8;
    return s;
  }
};

// ---------------------------------------------------------------------------------------------------------- the ops
struct TestOps {
  struct SmmuGuard {
    Board &b; bool held=true;
    explicit SmmuGuard(TestOps &o): b(o.b) { CHECK(!b.smmuHeld); b.smmuHeld=true; }
    ~SmmuGuard() { b.smmuHeld=false; }
  };
  bool pmicReset(unsigned ppid, bool high) {
    CHECK(ppid==0x88c);
    bool ok=erhaicamera::pmicReset(high,
      [&](uint8_t reg,uint8_t &value) { value=b.resetRegs[reg]; return true; },
      [&](uint8_t reg,uint8_t value) { b.resetRegs[reg]=value; return true; });
    b.rearReleased=ok && high;
    b.at[high ? Board::tRearReset : Board::tRearResetLow]=b.now;
    return ok;
  }

  explicit TestOps(Board &board) : b(board) {}
  Board &b;
  std::vector<std::string> notes;
  std::vector<int> steps;
  unsigned gccLocks = 0, gccUnlocks = 0;
  uint32_t rd(uint64_t pa) { return b.rd(pa); }
  void wr(uint64_t pa, uint32_t v, const char *) { b.wr(pa, v); }
  void wrQuiet(uint64_t pa, uint32_t v)
  {
    ++b.quietStores;
    b.wr(pa, v);
  }
  void udelay(unsigned us)
  {
    b.now += us;
    b.syncSlave(true);
    b.syncSlave(false);
    b.tick();
  }
  uint32_t interrupts() { return b.interrupts; }
  void awaitInterrupt(uint32_t seen, uint32_t ms)
  {
    for (unsigned us = 0; us < ms * 1000 && b.interrupts == seen; us += 100) udelay(100);
  }
  // Level 3's additions.
  std::vector<bool> mmBusCalls;
  bool mmBusFail = false;
  int mmBus(bool on)
  {
    mmBusCalls.push_back(on);
    if (mmBusFail) return -5;
    if (!on && b.mm1On) {   // the camera NoC's vote withdrawn: nothing may still use it
      b.events.push_back("mm1 off");
      if (b.wmEnabled()) b.violations.push_back("MM1 withdrawn with the write master enabled");
      if (b.windowLive()) b.violations.push_back("MM1 withdrawn while the SMMU window is live");
    }
    b.mm1On = on;
    return 0;
  }
  bool dmaAlloc(uint64_t bytes, bool tables, Dma &d)
  {
    renew(d);
    if (b.dmaFail) return false;
    if (!bytes || (bytes & (kIovaPageBytes - 1))) return false;
    const uint32_t pageCount = uint32_t(bytes / kIovaPageBytes);
    const unsigned tablePages = tables ? iova::tablePagesForRange(kIovaWindowBase, uint32_t(bytes)) : 0;
    if (tables && (!tablePages || tablePages > iova::kMaxTablePages)) return false;
    b.mem.assign(bytes, 0x5a);
    b.memPagePas.resize(pageCount);
    b.paToPageIdx.clear();
    // Deliberately scatter 4 KiB pages out-of-order with non-contiguous gaps across physical RAM.
    for (uint32_t i = 0; i < pageCount; ++i) {
      const uint64_t pa = b.memPa ? (b.memPa + uint64_t((pageCount - 1u - i) * 3u + (i & 1u)) * kIovaPageBytes) : 0;
      b.memPagePas[i] = pa;
      if (pa) b.paToPageIdx[pa] = i;
    }
    d.pa = b.memPagePas[0];
    d.bytes = bytes;
    d.cpu = b.mem.data();
    d.pagePas = b.memPagePas.data();
    d.pageCount = pageCount;
    d.cookie = &b;
    if (tables) {
      b.tableMem.assign(size_t(tablePages) * 512u, 0x1234567812345678ull);   // poisoned: builder must zero all L1/L2/L3 pages
      b.tablePagePas.resize(tablePages);
      b.tablePaToIdx.clear();
      for (unsigned i = 0; i < tablePages; ++i) {
        // Non-contiguous table pages with 3-page strides; page 0 keeps b.tablePa for windowLive().
        const uint64_t tpa = b.tablePa + uint64_t(i) * 3u * kIovaPageBytes;
        b.tablePagePas[i] = tpa;
        b.tablePaToIdx[tpa] = i;
        d.tablePagePa[i] = tpa;
      }
      d.tablePa = b.tablePagePas[0];
      d.tables = b.tableMem.data();
      d.tablePages = tablePages;
      d.tableBytes = uint64_t(tablePages) * kIovaPageBytes;
      d.tableCookie = &b;
      b.tableCleaned = false;
      b.tableCleanSeq = b.ttbr0WriteSeq = b.sctlrEnableSeq = 0;
    }
    b.cachedPage = ~0ull;
    b.cachedPageIdx = ~0u;
    b.cachedMapped = false;
    ++b.allocs;
    b.liveAllocatedBytes += d.bytes + d.tableBytes;
    if (b.liveAllocatedBytes > b.peakAllocatedBytes) b.peakAllocatedBytes = b.liveAllocatedBytes;
    return true;
  }
  void dmaFree(Dma &d)
  {
    const uint64_t freed = d.bytes + d.tableBytes;
    CHECK(b.liveAllocatedBytes >= freed);
    b.liveAllocatedBytes -= freed;
    b.cachedPage = ~0ull;
    b.cachedPageIdx = ~0u;
    b.cachedMapped = false;
    b.paToPageIdx.clear();
    b.tablePaToIdx.clear();
    ++b.frees;
    renew(d);
  }
  void cacheClean(const void *p, uint64_t n)
  {
    ++b.cleans;
    if (!b.tableMem.empty() && p == b.tableMem.data() && n >= b.tableMem.size() * sizeof(uint64_t)) {
      b.tableCleaned = true;
      if (!b.tableCleanSeq) b.tableCleanSeq = ++b.dmaOrderSeq;
    }
  }
  std::function<void(const void *, uint64_t)> invalidateHook;
  void cacheInvalidate(const void *p, uint64_t n)
  {
    ++b.invalidates;
    if (invalidateHook) invalidateHook(p, n);
  }
  // level 5's copy of the last frame (the kernel's Ops keeps it for the user client)
  std::vector<uint8_t> kept;
  void frameReady(const uint8_t *buf, const StreamResult &r) { kept.assign(buf, buf + uint64_t(r.stats.stride) * r.height); }
  unsigned liveFrames = 0, liveSkips = 0, liveLimit = 0;
  unsigned cancelDelayUs = 0;
  int cancelStep = 0;
  uint64_t cancelAtUs = 0;
  uint64_t liveSequence = 0, liveSOF = 0;
  // Live alternating-target checks: liveFrameDelayUs advances the clock (frames due meanwhile are produced) inside the
  // liveFrameDelayAt-th liveFrame (0: every one); muteAfter silences the sensor after that many liveFrames.
  unsigned liveFrameDelayUs = 0, liveFrameDelayAt = 0, muteAfter = 0;
  bool allowMissing = false, contiguous = false;
  uint64_t missingSum = 0;
  const uint8_t *lastRaw = nullptr, *firstRaw = nullptr;
  bool liveCancelled()
  {
    return (liveLimit && liveFrames >= liveLimit) || (cancelAtUs && b.now >= cancelAtUs) ||
           (cancelStep && !steps.empty() && steps.back() >= cancelStep);
  }
  // The client's lens requests: lensAt[n] is asked for once frame n is out.
  std::map<unsigned, unsigned> lensAt;
  std::vector<bool> lensReady;
  std::vector<uint8_t> lensStored;
  bool lensWanted(unsigned &position)
  {
    const auto it = lensAt.find(liveFrames);
    if (it == lensAt.end()) return false;
    position = it->second;
    lensAt.erase(it);
    return true;
  }
  template <class Lens>
  void lensChanged(const Lens &lens)
  {
    CHECK(lens.position() == (lens.moves() && lens.ready() ? b.lens.positions.back() : 0));
    lensReady.push_back(lens.ready());
    lensStored.assign(lens.stored(), lens.stored() + 6);
  }
  uint64_t hostTicks() { return b.now; }
  void livePaced(uint64_t missing)
  {
    liveSkips += 1 + missing;
    missingSum += missing;
  }
  // DMA target checks: one target leaves nothing queued while the CPU reads; two queue only the other target and alternate
  // frames by pairLayout's `second`.
  void checkTargets(const uint8_t *raw, const StreamResult &result, uint64_t seq, uint64_t missing)
  {
    if (result.liveTargets != 2) {
      CHECK(b.aupFifo.empty());
      return;
    }
    PairLayout pair;
    CHECK(pairLayout(result.width, result.height, pair));
    const uint8_t *a = b.mem.data();
    CHECK(raw == a || raw == a + pair.second);
    const uint64_t other = kIovaWindowBase + (raw == a ? pair.second : 0);
    CHECK(b.aupFifo.size() == 1 && b.aupFifo.front() == uint32_t(other >> 8));
    if (lastRaw && seq == liveSequence + 1 && !missing)   // consecutive frames come from alternate targets
      CHECK(raw != lastRaw && uint64_t(raw > lastRaw ? raw - lastRaw : lastRaw - raw) == pair.second);
  }
  void liveFrame(const uint8_t *raw, const StreamResult &result, uint64_t seq, uint64_t sof, uint64_t missing)
  {
    CHECK(seq > liveSequence && sof > liveSOF);
    if (contiguous && liveSequence) CHECK(seq == liveSequence + 1);
    if (!allowMissing) CHECK(missing == 0);
    checkTargets(raw, result, seq, missing);
    missingSum += missing;
    if (!firstRaw) firstRaw = raw;
    lastRaw = raw;
    liveSequence = seq;
    liveSOF = sof;
    LiveSlotState state[3]={slotWriting,slotFree,slotFree}; Sm8750CameraLiveFrame frames[3]={};
    // Model the UserClient's private CPU copy; clients never map the DMA target.
    std::vector<uint8_t> payload(raw,raw+result.frameBytes);
    frames[0]=describeLiveFrame(*result.which,0,result.width,result.height,result.frameBytes,result.exposure,result.gain,seq,sof,missing,
        uprightTurn(*result.which,0));
    state[0]=slotReady;
    const unsigned slot=leaseOldest(state,frames); CHECK(slot==0);
    const auto &f=frames[slot];
    CHECK(f.bytes==payload.size() && f.stride*f.height==f.bytes && f.bayer==kSm8750CameraBGGR && f.black==64 && f.turn==2);
    CHECK(f.sensor==result.which->position && f.lineNs==(f.sensor==kSm8750CameraRear ? 10416u : 13333u));
    uint32_t pixels[4];
    sm8750Raw10Group(payload.data(),pixels);
    CHECK(pixels[0]>f.black);
    CHECK(releaseLease(state,frames,{kSm8750CameraLiveVersion,slot,seq}));
    ++liveFrames;
    if (liveFrameDelayUs && (!liveFrameDelayAt || liveFrames == liveFrameDelayAt)) udelay(liveFrameDelayUs);
    if (muteAfter && liveFrames == muteAfter) b.sensorMute = true;
  }
  uint64_t nowUs() { return b.now; }
  void msleep(unsigned ms) { udelay(ms * 1000); }
  int vrm(unsigned rail, const VrmCmd *cmds, unsigned n) { return b.vrm(rail, cmds, n); }
  int pmic(unsigned rail, RailState &r)
  {
    r = RailState();
    r.found = true;
    r.apid = b.ldo[rail].apid;
    uint8_t st = 0, vs[2]={}, me[2]={};
    b.pmicRead(r.apid, kPmicStatus1, &st, 1);
    b.pmicRead(r.apid, kPmicVset, vs, 2);
    b.pmicRead(r.apid, kPmicMode, me, 2);
    r.status = st;
    r.mv = uint16_t(vs[0] | vs[1] << 8);
    r.mode = me[0];
    r.en = me[1];
    r.read = true;
    return 0;
  }
  bool gccLock(bool take)
  {
    (take ? gccLocks : gccUnlocks)++;
    return true;
  }
  // Step 202's survey (the kernel logs its controller lines).
  std::vector<Survey> surveys;
  void surveyed(const Survey &s) { surveys.push_back(s); }
  // The shared votes as the board sees them: CAMCC (and so every CAMSS block) is readable only with MXC voted (Board::mxc).
  std::vector<bool> mmCalls;
  bool mmFail = false;
  int mmRails(bool on)
  {
    mmCalls.push_back(on);
    if (mmFail) return -5;
    if (!on && b.mxcVoted) {   // CAMCC's domains withdrawn: TITAN_TOP and every CAMCC branch must be off by now
      b.events.push_back("mxc off");
      if (b.titan()) b.violations.push_back("CAMCC's domains withdrawn with TITAN_TOP on");
    }
    b.mxcVoted = on;
    return 0;
  }
  std::vector<std::string> log;   // the steps and notes in their order
  std::function<void(int)> stepHook;
  void step(int n, const char *)
  {
    steps.push_back(n);
    log.push_back("step " + std::to_string(n));
    if (n == kStepL3Stream && cancelDelayUs) cancelAtUs = b.now + cancelDelayUs;
    if (stepHook) stepHook(n);
  }
  void note(const char *fmt, ...)
  {
    char line[400];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    notes.push_back(line);
    log.push_back(line);
    // The console cuts a line at 255 characters with its "Sm8750Camera: " prefix (c3r): every line must fit.
    if (std::strlen(line) + 13 > 254) b.violations.push_back(std::string("a log line too long for the console: ") + line);
  }
  long logIndex(const char *prefix) const
  {
    for (size_t i = 0; i < log.size(); ++i)
      if (!log[i].compare(0, std::strlen(prefix), prefix)) return long(i);
    return -1;
  }
};

static uint32_t bRd(void *c, uint64_t pa) { return static_cast<Board *>(c)->rd(pa); }
static int bApid(void *c, uint16_t ppid, int *apid, uint32_t *owner)
{
  *apid = static_cast<Board *>(c)->apidOf(ppid);
  *owner = 0;
  return *apid < 0 ? -19 : 0;
}
static int bPmicRead(void *c, int apid, uint8_t reg, uint8_t *v, unsigned n) { return static_cast<Board *>(c)->pmicRead(apid, reg, v, n); }
static int bCmdDb(void *c, const char *name, uint32_t *address)
{
  Board *b = static_cast<Board *>(c);
  for (unsigned i = 0; i < kRailCount; ++i)
    if (!std::strcmp(kRails[i].name, name)) {
      if (b->noCmdDb[i]) return -2;
      *address = 0x30000u + 0x100u * i;
      return 0;
    }
  return -2;
}

struct Rig {
  Board b;
  TestOps ops{b};
  Loader loader{&b, bRd};
  Pmic pmic{&b, bApid, bPmicRead, bCmdDb};
  SurveyOptions so;
  Survey survey() { return sm8750camera::survey(loader, pmic, so); }
  SensorResult run(const Sensor &w, const PowerOptions &po)
  {
    Survey s = survey();
    Session<TestOps> session(ops, po);
    return session.run(w, loader, pmic, so, s);
  }
};

static void verify(const Board &b) {
  for (const auto &v:b.violations) std::printf("violation: %s\n",v.c_str());
  CHECK(b.violations.empty());
  CHECK(!b.smmuHeld);
}
static void testBoard() {
  CHECK(kSensorCount==2 && kRear.address==0x36 && kRear.chip->id==0xc658 && kRear.phy==4 && kRear.lens.address);
  CHECK(kFront.address==0x10 && kFront.chip->id==0xd154 && kFront.phy==5 && !kFront.lens.address);
  CHECK(!sensorAt(0) && !sensorAt(3));
  CHECK(csiphyBase(4)==0xadb1000 && csiphyBase(5)==0xadb3000);
  CHECK(csiTimerRcg(4)==0x10084 && csiTimerBranch(5)==0x100bc && csiphyBranch(5)==0x100c0);
  Rig r; auto before=r.b.stores; auto survey=r.survey();
  CHECK(r.b.stores==before && survey.mclk.read); verify(r.b);
}
static bool sensorRailsOff(const Board &b) {
  for (unsigned i=0;i<kRailCount;++i) if (!kRails[i].phy && b.railOn(i)) return false;
  return true;
}
static bool phyRailsOn(const Board &b, const Sensor &s) { return b.railOn(s.phyRails[0]) && b.railOn(s.phyRails[1]); }
static void testSensors() {
  for (const Sensor &sensor:kSensors) for (bool cci:{true,false}) for (unsigned mclkHz:{24000000u,unsigned(kXoHz)}) {
    if (cci && !sensor.cci) continue;   // CCI0's pins are the rear's
    Sensor which=sensor; which.cci=cci;
    erhaicamera::SensorChip chip=*sensor.chip; chip.mclkHz=mclkHz; which.chip=&chip;
    Rig r; auto res=r.run(which,PowerOptions{});
    if (!res.idOk) printf("L2 sensor=%u failure=%s step=%d id=%x\n",which.position,failureName(res.failure),res.failedStep,res.id);
    CHECK(res.idOk && res.cleanOff && res.mclkHz==mclkHz && res.sensorWrites==0);
    CHECK((r.b.mclkPllConfigWrites==0)==(mclkHz==kXoHz));   // the crystal's own rate needs no PLL
    CHECK(!r.b.rearReleased && !r.b.pinHigh(7) && sensorRailsOff(r.b) && phyRailsOn(r.b,which));
    verify(r.b);
  }
  for (unsigned failedRail:{kRailRearVddd,kRailRearVddio,kRailRearAfvdd,unsigned(kRear.phyRails[0]),unsigned(kRear.phyRails[1])}) {
    Rig r; r.b.vrmFail=int(failedRail); auto res=r.run(kRear,PowerOptions{});
    CHECK(!res.idOk && !r.b.rearReleased && sensorRailsOff(r.b));
    verify(r.b);
  }
  for(int stop: {211,212,213,214,215,216}) {
    Rig r; PowerOptions po; po.stopAt=stop;
    auto result=r.run(kRear,po);
    CHECK(result.failure==Failure::stopped && result.failedStep==-stop && result.cleanOff);
    CHECK(!r.b.rearReleased && sensorRailsOff(r.b)); verify(r.b);
  }
  Rig bad; bad.b.rearId=0x1234; CHECK(!bad.run(kRear,PowerOptions{}).idOk); verify(bad.b);
}
// The picture is upright whichever edge of the device is up: a quarter turn of the device clockwise, as its user sees it, turns the
// rear sensor's scene the other way and the front sensor's with it.
static void testTurns() {
  for (unsigned edge=0;edge<4;++edge) {
    CHECK(uprightTurn(kRear,edge)==(2+edge)%4 && uprightTurn(kFront,edge)==(6-edge)%4);
    Sensor phone=kFront; phone.mount=3;
    CHECK(uprightTurn(phone,edge)==(7-edge)%4);
  }
}
static void testStream(bool front, bool live) {
  Rig r; Survey survey=r.survey(); PowerOptions po; Session<TestOps> session(r.ops,po);
  StreamOptions opt; opt.ae=false; opt.frames=2; opt.live=live;
  if (live) r.ops.liveLimit=4;
  r.ops.stepHook=[&](int step) { if(step==kStepL3Stream) CHECK(r.b.phyOf()==(front ? 5u:4u)); };
  Stream<TestOps> stream(r.ops,session,opt);
  const auto &res=stream.run(front ? kFront:kRear,r.loader,r.pmic,r.so,survey);
  if (!res.ok) { printf("L3 front=%u live=%u failedStep=%d\n",front,live,res.failedStep); for(auto &s:r.ops.notes) puts(s.c_str()); }
  CHECK(res.ok && res.cleanOff && res.bufferFreed && r.b.frees==1);
  CHECK(r.b.smmuStores>0 && !r.b.windowLive());
  CHECK(!r.b.rearReleased && !r.b.pinHigh(7));
  CHECK(phyRailsOn(r.b,front ? kFront:kRear));
  const auto &reg=front ? r.b.frontSlave.reg:r.b.rearSlave.reg;
  CHECK(reg.at(0x3221)==0 && reg.at(0x0100)==0);
  CHECK(reg.at(front ? 0x3e08:0x3e09)==0 && reg.at(0x3e07)==128);
  if(live) CHECK(r.ops.liveFrames==4);
  else if (!r.ops.kept.empty()) {
    const uint32_t ow=(res.width/2u)&~1u, oh=(res.height/2u)&~1u;
    std::vector<uint16_t> lin(size_t(res.width)*res.height);
    std::vector<uint8_t> bgra(size_t(ow)*oh*4u);
    ErhaiIspAwbState awb{};
    CHECK(renderPlain(r.ops.kept.data(), r.ops.kept.size(), res.width, res.height, res.stats.stride,
                      res.which->chip->bayer, 2u, lin.data(), lin.size(), &awb, 1.0f, nullptr, 0, bgra.data(),
                      size_t(ow)*4u, nullptr, 0, ow, oh)==0);
    const uint8_t *mid=bgra.data()+((size_t)(oh/2u)*ow+(ow/2u))*4u;
    CHECK(mid[3]==255 && mid[0]>0);
    // Warm-preserving AWB (+3.5% R, -3.5% B) amplified by CCM keeps neutral mid-gray within +-24 counts.
    CHECK(abs(int(mid[0])-int(mid[1]))<24 && abs(int(mid[1])-int(mid[2]))<24);
  } else CHECK(false);
  verify(r.b);
}
static void testFailures() {
  for (unsigned which=0;which<4;++which) {
    Rig r; Survey survey=r.survey(); PowerOptions po; Session<TestOps> session(r.ops,po);
    StreamOptions opt; opt.ae=false; opt.timeoutMs=100; opt.firstFrameMs=100;
    if(which==0) r.b.sensorMute=true;
    if(which==1) r.b.dmaFail=true;
    if(which==2) r.b.memPa=0;
    if(which==3) r.b.csidResetStuck=true;
    Stream<TestOps> stream(r.ops,session,opt);
    const auto &res=stream.run(kRear,r.loader,r.pmic,r.so,survey);
    CHECK(!res.ok && res.failedStep && !r.b.rearReleased);
    CHECK(!r.b.railOn(kRailRearVddd) && !r.b.railOn(kRailRearVddio) && !r.b.railOn(kRailRearAfvdd));
    CHECK(phyRailsOn(r.b,kRear));
    CHECK(!r.b.windowLive() && r.b.allocs==r.b.frees);
    verify(r.b);
  }
  std::map<unsigned,uint8_t> regs;
  CHECK(!erhaicamera::pmicReset(true,[&](uint8_t,uint8_t &v){v=0xff;return true;},
                                   [&](uint8_t r,uint8_t v){regs[r]=v;return true;}));
}
static void testClient() {
  LiveSlotState states[3]={slotReady,slotReady,slotReady}; Sm8750CameraLiveFrame frames[3]={};
  frames[0].sequence=10; frames[1].sequence=12; frames[2].sequence=11;
  CHECK(leaseOldest(states,frames)==0); CHECK(leaseOldest(states,frames)==2);
  CHECK(!releaseLease(states,frames,{kSm8750CameraLiveVersion,0,9})); CHECK(states[0]==slotHeld);
  CHECK(releaseLease(states,frames,{kSm8750CameraLiveVersion,0,10})); CHECK(!releaseLease(states,frames,{kSm8750CameraLiveVersion,0,10}));
  CHECK(leaseOldest(states,frames)==1); CHECK(leaseOldest(states,frames)==3);
  CHECK(!releaseLease(states,frames,{kSm8750CameraLiveVersion-1,1,12})); CHECK(!releaseLease(states,frames,{kSm8750CameraLiveVersion,3,12}));
  CHECK(releaseLease(states,frames,{kSm8750CameraLiveVersion,2,11})); CHECK(releaseLease(states,frames,{kSm8750CameraLiveVersion,1,12}));
  for (auto state:states) CHECK(state==slotFree);
}
// --------------------------------------------------------------------------------------- alternating live DMA targets
static void testPairLayout() {
  struct { unsigned w, h; uint32_t payload, second, arena, guardA, tailRoom; } want[] = {
      {2104, 1560, 4118400, 4382720, 10u << 20, 264320, 1984640}, {1632, 1224, 2506752, 2768896, 6u << 20, 262144, 1015808}};
  for (const auto &m : want) {
    PairLayout p;
    CHECK(pairLayout(m.w, m.h, p));
    CHECK(p.payload == m.payload && p.second == m.second && p.arena == m.arena);
    CHECK(p.second - p.payload == m.guardA && p.arena - p.second - p.payload == m.tailRoom);
    CHECK(p.second % 4096 == 0 && p.second >= p.payload + (256u << 10) && p.arena % (2u << 20) == 0);
    CHECK(p.second + p.payload + (256u << 10) <= p.arena && p.arena <= kMaxCameraArenaBytes);
  }
  PairLayout full;
  CHECK(!pairLayout(4160, 3120, full) && !pairLayout(3264, 2448, full));
}

// A mode too large for two targets: the front sensor's, with a larger window.
static const erhaicamera::SensorChip kLargeChip = [] {
  erhaicamera::SensorChip c = erhaicamera::SC820CS;
  c.width = 3264;
  c.height = 2448;
  c.configure = [](const erhaicamera::RegisterBus &bus) {
    return erhaicamera::SC820CS.configure(bus) && bus.write(0x3208, 2, 3264) && bus.write(0x320a, 2, 2448);
  };
  return c;
}();

// One live run with its own rig (strict write-master rule enabled), configured before run().
struct LiveRun {
  Rig r;
  Survey survey;
  PowerOptions po;
  StreamOptions opt;
  std::unique_ptr<Session<TestOps>> session;
  std::unique_ptr<Stream<TestOps>> stream;
  bool front;
  Sensor sensor;
  explicit LiveRun(bool f) : front(f), sensor(f ? kFront : kRear)
  {
    survey = r.survey();
    opt.ae = false;
    opt.live = true;
    r.b.strictWmOff = true;
    r.ops.liveLimit = 8;
  }
  const StreamResult &run()
  {
    session = std::make_unique<Session<TestOps>>(r.ops, po);
    stream = std::make_unique<Stream<TestOps>>(r.ops, *session, opt);
    return stream->run(sensor, r.loader, r.pmic, r.so, survey);
  }
  bool quarantined() const { return r.ops.logIndex("dma quarantine") >= 0; }
};
// verify(), the queued-address rule excepted (a quarantine fences the write master with its target still queued).
static void verifyFenced(Board &b) {
  b.violations.erase(std::remove(b.violations.begin(), b.violations.end(), std::string("WM disabled with a queued address")),
                     b.violations.end());
  verify(b);
}
static void dumpOnFailure(const LiveRun &l, const StreamResult &res, const char *name) {
  if (res.ok) return;
  printf("%s front=%u failedStep=%d failure=%s why=%s\n", name, l.front, res.failedStep, streamFailureName(res.failure),
         res.why ? res.why : "-");
}

static void testLiveTargets() {
  for (bool front : {false, true}) {   // T4: alternating targets and exact drain before WM stop
    LiveRun l(front);
    l.r.ops.contiguous = true;
    PairLayout pair;
    CHECK(pairLayout(front ? 1632 : 2104, front ? 1224 : 1560, pair));
    unsigned aupChecked = 0;
    l.r.b.aupHook = [&](uint32_t addr) {
      const uint64_t off = (uint64_t(addr) << 8) - kIovaWindowBase;
      CHECK(off == ((aupChecked & 1u) ? pair.second : 0u));
      ++aupChecked;
    };
    const auto &res = l.run();
    dumpOnFailure(l, res, "T4");
    CHECK(res.ok && res.cleanOff && res.bufferFreed && l.r.b.frees == 1 && res.liveTargets == 2);
    CHECK(l.r.ops.liveFrames == 8 && l.r.ops.liveSkips == 0 && l.r.ops.missingSum == 0);
    CHECK(l.r.b.framesDropped == 0 && l.r.b.aupWhilePending == 0 && res.liveDrained == 1);
    CHECK(aupChecked == 9);
    CHECK(res.passes <= 3 * (res.bufDone + res.liveDrained) + 3);   // the thread sleeps between a frame's interrupts
    verify(l.r.b);
  }
  {   // T6a: two targets absorb a single 40 ms liveFrame delay without dropping the next sensor frame
    LiveRun l(false);
    l.r.ops.liveFrameDelayUs = 40000;
    l.r.ops.liveFrameDelayAt = 4;
    l.r.ops.contiguous = true;
    const auto &res = l.run();
    CHECK(res.ok && res.liveTargets == 2 && l.r.ops.liveFrames == 8);
    CHECK(l.r.b.framesDropped == 0 && l.r.ops.missingSum == 0);
    verify(l.r.b);
  }
  {   // T6b: a single target drops a sensor frame under the same 40 ms delay
    LiveRun l(true);
    l.sensor.chip = &kLargeChip;
    l.r.ops.liveLimit = 3;
    l.r.ops.liveFrameDelayUs = 40000;
    l.r.ops.liveFrameDelayAt = 2;
    l.r.ops.allowMissing = true;
    const auto &res = l.run();
    CHECK(res.ok && res.liveTargets == 1 && l.r.ops.liveFrames == 3);
    CHECK(l.r.b.framesDropped == 1 && l.r.ops.missingSum == 1);
    verify(l.r.b);
  }
  {   // T6c: every liveFrame takes 40 ms: frames are lost, counted at most once each, and nothing fails
    LiveRun l(false);
    l.r.ops.liveFrameDelayUs = 40000;
    l.r.ops.allowMissing = true;
    const auto &res = l.run();
    CHECK(res.ok && l.r.b.framesDropped > 0 && l.r.ops.missingSum <= l.r.b.framesDropped);
    verify(l.r.b);
  }
  for (unsigned frame : {4u, 3u}) {   // T8a (target_[1] overflows), T8b (target_[0]: its guard keeps B's payload)
    LiveRun l(false);
    l.r.b.framePadded = true;   // the tablet's rear: two more padded lines run past the payload
    l.r.b.extraLines = 2;
    l.r.b.extraLinesAtFrame = frame;
    PairLayout pair;
    CHECK(pairLayout(2104, 1560, pair));
    std::vector<uint8_t> before;
    bool bIntact = true;
    l.r.b.frameHook = [&](unsigned k, bool start) {
      if (k != frame) return;
      const auto *bp = l.r.b.mem.data() + pair.second;
      if (start) before.assign(bp, bp + pair.payload);
      else bIntact = std::equal(before.begin(), before.end(), bp);
    };
    const auto &res = l.run();
    CHECK(!res.ok && res.failure == StreamFailure::guard && l.quarantined() && !res.bufferFreed);
    const long fenceIdx = l.r.ops.logIndex("dma fence ");
    CHECK(fenceIdx >= 0);
    CHECK(l.r.ops.log[size_t(fenceIdx)].find(frame == 4 ? " target=1 " : " target=0 ") != std::string::npos);
    if (frame == 3) CHECK(bIntact && !before.empty());
    verifyFenced(l.r.b);
  }
  {   // T9: cancelled mid-stream
    LiveRun l(false);
    l.r.ops.liveLimit = 0;
    l.r.ops.cancelDelayUs = 150000;
    const auto &res = l.run();
    CHECK(res.ok && res.cleanOff && res.bufferFreed && res.liveDrained <= 1 && l.r.ops.liveFrames <= res.bufDone);
    CHECK(l.r.ops.liveFrames > 0);
    verify(l.r.b);
  }
  for (bool front : {false, true}) {   // T12: the exposure loop reads only the CPU's target
    LiveRun l(front);
    l.opt.ae = true;
    l.r.ops.liveLimit = 14;
    PairLayout pair;
    CHECK(pairLayout(front ? 1632 : 2104, front ? 1224 : 1560, pair));
    unsigned overlaps = 0, frameInvalidates = 0, partialPayloadInvalidates = 0;
    l.r.ops.invalidateHook = [&](const void *p, uint64_t n) {
      if (!l.r.b.mem.empty()) {
        const uintptr_t base = reinterpret_cast<uintptr_t>(l.r.b.mem.data());
        const uintptr_t a = reinterpret_cast<uintptr_t>(p);
        const uintptr_t end = a + uintptr_t(n);
        const bool hit0 = a < base + pair.payload && base < end;
        const bool hit1 = a < base + pair.second + pair.payload && base + pair.second < end;
        if (hit0 || hit1) {
          if ((a == base || a == base + pair.second) && n == pair.payload) ++frameInvalidates;
          else ++partialPayloadInvalidates;
        }
      }
      if (l.r.b.aupFifo.empty() || l.r.b.mem.empty()) return;
      const uintptr_t q = reinterpret_cast<uintptr_t>(l.r.b.mem.data()) + ((uint64_t(l.r.b.aupFifo.front()) << 8) - kIovaWindowBase);
      const uintptr_t a = reinterpret_cast<uintptr_t>(p);
      if (a < q + pair.payload && q < a + uintptr_t(n)) ++overlaps;
    };
    const auto &res = l.run();
    dumpOnFailure(l, res, "T12");
    CHECK(res.ok && overlaps == 0 && partialPayloadInvalidates == 0 && frameInvalidates == l.r.ops.liveFrames &&
          res.aeCount > 0 && res.aeWrites > 0 && l.r.ops.missingSum == 0);
    verify(l.r.b);
  }
  {   // T12b: non-live exposureLoop() invalidates the whole frame once per AE sample (rear padded != bpl exercises aeStride())
    Rig r;
    Survey survey = r.survey();
    PowerOptions po;
    Session<TestOps> session(r.ops, po);
    StreamOptions opt;
    opt.ae = true;
    opt.frames = 1;
    unsigned wholeFrameInvalidates = 0, partialInvalidates = 0;
    uint32_t frameBytes = 0;
    r.ops.stepHook = [&](int step) {
      if (step == kStepL3Memory) {
        FrameLayout layout;
        CHECK(frameLayout(2104, 1560, layout));
        frameBytes = layout.payload;
      }
    };
    r.ops.invalidateHook = [&](const void *p, uint64_t n) {
      if (!frameBytes) return;
      if (p == r.b.mem.data() && n == frameBytes) ++wholeFrameInvalidates;
      else if (n < frameBytes) ++partialInvalidates;
    };
    Stream<TestOps> stream(r.ops, session, opt);
    const auto &res = stream.run(kRear, r.loader, r.pmic, r.so, survey);
    CHECK(res.ok && res.aeCount > 0 && wholeFrameInvalidates == res.aeCount && partialInvalidates == 0);
    verify(r.b);
  }
  {   // T13: the bounded probe with two targets
    LiveRun l(true);
    l.r.ops.liveLimit = 0;
    l.opt.liveProbeFrames = 10;
    const auto &res = l.run();
    CHECK(res.ok && res.bufferFreed && res.bufDone == 10 && res.liveDrained == 1 && l.r.ops.liveFrames == 0);
    verify(l.r.b);
  }
  {   // T14a: a failed exposure write drains the armed target, then stops normally
    LiveRun l(false);
    l.opt.ae = true;
    l.r.ops.stepHook = [&](int step) {   // the first exposure write of the stream's loop (the tables write 0x3e00 too)
      if (step == kStepL3Stream) l.r.b.controlFailAfter = l.r.b.exposureWrites + 1;
    };
    const auto &res = l.run();
    CHECK(!res.ok && res.failure == StreamFailure::table && res.liveDrained == 1);
    CHECK(!l.quarantined() && res.cleanOff && res.bufferFreed);
    verify(l.r.b);
  }
  {   // T14b: the bounded run's deadline passes while waiting: quarantined, as with one target
    LiveRun l(true);
    l.r.ops.liveLimit = 0;
    l.opt.liveProbeFrames = 30;
    l.opt.timeoutMs = 260;
    const auto &res = l.run();
    CHECK(!res.ok && res.failure == StreamFailure::frameTimeout && l.quarantined() && !res.bufferFreed);
    verifyFenced(l.r.b);
  }
  {   // T14c: the sensor stops mid-stream
    LiveRun l(false);
    l.r.ops.muteAfter = 5;
    const auto &res = l.run();
    CHECK(!res.ok && res.failure == StreamFailure::frameTimeout && l.quarantined() && !res.bufferFreed);
    verifyFenced(l.r.b);
  }
  {   // T14d: after leaving the live loop with an armed target, no BUF_DONE within frameMs (200 ms) quarantines and keeps DMA
    LiveRun l(false);
    l.r.ops.liveLimit = 5;
    l.r.ops.muteAfter = 5;
    const auto &res = l.run();
    CHECK(!res.ok && res.failure == StreamFailure::frameTimeout && l.quarantined() && !res.bufferFreed && l.r.b.frees == 0);
    CHECK(l.r.ops.liveFrames == 5 && res.bufDone == 5 && res.liveDrained == 0);
    verifyFenced(l.r.b);
  }
  {   // T15: a stale BUF_DONE at stream-on (inside opt.staleUs = 1000 us)
    LiveRun l(false);
    l.r.b.staleBufDoneAtStart = true;
    l.r.ops.contiguous = true;
    l.r.ops.liveLimit = 4;
    const auto &res = l.run();
    CHECK(res.ok && res.staleBufDone >= 1 && l.r.ops.firstRaw == l.r.b.mem.data() && l.r.ops.missingSum == 0);
    verify(l.r.b);
  }
}
static void testLens() {
  {   // powered with the module, before the bus; never moved without a request
    LiveRun l(false);
    CHECK(l.run().ok && l.r.b.lens.rested == 0 && !l.r.b.lens.onLiveBus);
    CHECK((l.r.ops.lensReady == std::vector<bool>{true}) && !l.r.b.railOn(kRailRearLens));
    CHECK(l.r.ops.lensStored == std::vector<uint8_t>(l.r.b.eeprom, l.r.b.eeprom + 6));
    verify(l.r.b);
  }
  {   // requests while streaming: no frame lost, let down to rest before the supply goes
    LiveRun l(false);
    l.r.ops.lensAt = {{1, 400}, {2, 400}, {3, 860}};
    l.r.ops.contiguous = true;
    const auto &res = l.run();
    auto &m = l.r.b.lens;
    CHECK(res.ok && res.cleanOff && l.r.ops.liveFrames == 8 && l.r.b.framesDropped == 0 && l.r.ops.missingSum == 0);
    CHECK(m.reg[0xed] == 0xab && m.reg[6] == 0x84 && m.reg[7] == 1 && m.reg[8] == 0x6f);
    CHECK((m.positions == std::vector<unsigned>{400, 860, 430, 215, 107}) && m.dropped == 0 && m.rested == 107);
    CHECK((l.r.ops.lensReady == std::vector<bool>{true, true, true}) && !l.r.b.railOn(kRailRearLens));
    verify(l.r.b);
  }
  for (int fault : {0, 1, 2}) {   // no motor, no supply, no answer mid-stream: the video goes on and the power-down stays clean
    LiveRun l(false);
    l.r.b.lens.absent = fault == 0;
    if (fault == 1) l.r.b.vrmFail = kRailRearLens;
    l.r.ops.lensAt = {{1, 400}, {3, 500}, {5, 600}};
    if (fault == 2) l.r.b.frameHook = [&](unsigned frame, bool) { l.r.b.lens.absent = frame >= 4; };
    const auto &res = l.run();
    CHECK(res.ok && res.cleanOff && l.r.ops.liveFrames == 8 && l.r.b.framesDropped == 0);
    CHECK(l.r.ops.lensReady.front() == (fault == 2) && !l.r.ops.lensReady.back());
    CHECK(!l.r.b.railOn(kRailRearLens));
    verify(l.r.b);
  }
  {   // the front camera has none
    LiveRun l(true);
    l.r.ops.lensAt = {{1, 400}};
    CHECK(l.run().ok && l.r.ops.lensReady.empty() && l.r.b.lens.reg.empty());
    verify(l.r.b);
  }
}

static void testPllStandbyReopen() {
  Rig r;
  PowerOptions po;
  // 1) Cold open zeroes non-zero USER_CTL_U / CONFIG_CTL_U2, configures Rivian ELU, and parks it in standby on close.
  r.b.r[kMclkCc + kMclkPll + 0x18] = 0x12345678u;
  r.b.r[kMclkCc + kMclkPll + 0x28] = 0x87654321u;
  const auto res1 = r.run(kFront, po);
  CHECK(res1.idOk && res1.cleanOff && res1.mclkHz == 24000000);
  CHECK((r.b.v(kMclkCc + kMclkPll) & 7u) == 6u && (r.b.v(kMclkCc + kMclkPll) & kPllLockDet) == 0);
  CHECK(r.b.v(kMclkCc + kMclkPll + 4) == 0 && r.b.v(kMclkCc + kMclkPll + kPllRivianL) == 0x32);
  CHECK(r.b.v(kMclkCc + kMclkPll + 0x18) == 0 && r.b.v(kMclkCc + kMclkPll + 0x28) == 0);
  CHECK(r.b.mclkPllConfigWrites == 6 && r.b.mclkPllResetClears == 0);
  verify(r.b);

  // 2) Reopen from standby must reuse existing config with zero config writes and zero RESET_N clears.
  r.b.mclkPllConfigWrites = 0;
  r.b.mclkPllResetClears = 0;
  const auto res2 = r.run(kFront, po);
  CHECK(res2.idOk && res2.cleanOff && res2.mclkHz == 24000000);
  CHECK(r.b.mclkPllConfigWrites == 0 && r.b.mclkPllResetClears == 0);
  verify(r.b);

  // 3) Foreign state with RESET_N high and wrong L_VAL must assert reset (RESET_N=0) before reconfiguring.
  r.b.r[kMclkCc + kMclkPll] = 6u;
  r.b.r[kMclkCc + kMclkPll + 4] = 0u;
  r.b.r[kMclkCc + kMclkPll + kPllRivianL] = 0x20u;
  r.b.mclkPllConfigWrites = 0;
  r.b.mclkPllResetClears = 0;
  const auto res3 = r.run(kFront, po);
  CHECK(res3.idOk && res3.cleanOff && r.b.v(kMclkCc + kMclkPll + kPllRivianL) == 0x32);
  CHECK(r.b.mclkPllResetClears == 1 && r.b.mclkPllConfigWrites == 6);
  verify(r.b);

  // 4) Sibling CAMCC PLL0 (Taycan ELU): cold stream, standby reopen (zero config/reset writes), and foreign L_VAL recovery.
  Rig sr;
  auto runStream = [&]() {
    Survey s = sr.survey();
    Session<TestOps> session(sr.ops, po);
    StreamOptions so;
    so.ae = false;
    so.frames = 1;
    Stream<TestOps> st(sr.ops, session, so);
    return st.run(kFront, sr.loader, sr.pmic, sr.so, s);
  };
  const auto s1 = runStream();
  CHECK(s1.ok && s1.cleanOff && sr.b.camPll0ConfigWrites == 7 && sr.b.camPll0ResetClears == 0);
  CHECK((sr.b.v(kCamCc + kCcPll0) & (kPllResetN | kPllOutctrl | kPllLockDet)) == kPllResetN);
  verify(sr.b);

  sr.b.mclkPllConfigWrites = sr.b.mclkPllResetClears = 0;
  sr.b.camPll0ConfigWrites = sr.b.camPll0ResetClears = 0;
  const auto s2 = runStream();
  CHECK(s2.ok && s2.cleanOff && sr.b.mclkPllConfigWrites == 0 && sr.b.mclkPllResetClears == 0);
  CHECK(sr.b.camPll0ConfigWrites == 0 && sr.b.camPll0ResetClears == 0);
  verify(sr.b);

  sr.b.r[kCamCc + kCcPll0 + kTaycanL] = 0x20u;
  sr.b.camPll0ConfigWrites = sr.b.camPll0ResetClears = 0;
  const auto s3 = runStream();
  CHECK(s3.ok && s3.cleanOff && sr.b.v(kCamCc + kCcPll0 + kTaycanL) == kPll0LVal);
  CHECK(sr.b.camPll0ResetClears == 1 && sr.b.camPll0ConfigWrites == 7);
  verify(sr.b);
}
static void testAntiBanding() {
  CHECK(validAntiBandingHz(0) && validAntiBandingHz(50) && validAntiBandingHz(60));
  CHECK(!validAntiBandingHz(45) && !validAntiBandingHz(100) && !validAntiBandingHz(~0u));
  // Shared CameraIsp.h primitives reused by userland camera extension.
  {
    const uint8_t grp[5] = {0x12, 0x34, 0x56, 0x78, 0xe4}; // lo bits: 0, 1, 2, 3
    uint32_t out[4] = {};
    sm8750Raw10Group(grp, out);
    CHECK(out[0] == ((0x12u << 2) | 0u) && out[1] == ((0x34u << 2) | 1u) &&
          out[2] == ((0x56u << 2) | 2u) && out[3] == ((0x78u << 2) | 3u));
    CHECK(sm8750SrgbOetf(-1.f) == 0.f && sm8750SrgbOetf(0.f) == 0.f && sm8750SrgbOetf(2.f) == 1.f);
    CHECK(sm8750SrgbOetf(0.5f) > 0.72f && sm8750SrgbOetf(0.5f) < 0.75f);
  }
  // Off-nominal drifted frame period (31.884 ms) vs nominal 30 fps (33.333 ms).
  CHECK(aeBandLines(2500, 31884, 50) == 784);
  CHECK(aeBandLines(2500, 31884, 60) == 653);
  CHECK(aeBandLines(2500, 33333, 50) == 750);
  CHECK(aeBandLines(2500, 33333, 60) == 625);
  CHECK(aeBandLines(3200, 33333, 50) == 960);
  CHECK(aeBandLines(3200, 33333, 60) == 800);
  CHECK(aeBandLines(2500, 31884, 0) == 0);
  CHECK(aeBandLines(2500, 31884, 55) == 0);

  uint32_t e = 0, g = 0;
  // In bright light only the rear sensor must shorten five lines to four and make up the difference in gain.
  CHECK(aeSplit(erhaicamera::SC1300CS, 3194, 5318, e, g, 960) && e == 4 && g == 1330);
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 5318, e, g, 784) && e == 5 && g == 1064);
  // Bright outdoor scene well below one 10 ms half-period stays continuous.
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 300ull * 1024, e, g, 784) && e == 300 && g == 1024);
  // Just below one half-period (>= 5/6) snaps up to one full half-period at minimum gain.
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 700ull * 1024, e, g, 784) && e == 784 && g == 1024);
  // Between 1x and 2x snaps down to 1x and compensates in analogue gain.
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 1100ull * 1024, e, g, 784) && e == 784 && g >= 1430 && g <= 1445);
  // Between 2x and 3x snaps down to 2x and compensates in analogue gain.
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 1900ull * 1024, e, g, 784) && e == 1568 && g >= 1235 && g <= 1250);
  // High EV stays on 3x half-period and raises gain.
  CHECK(aeSplit(erhaicamera::SC820CS, 2352, 2352ull * 4096, e, g, 784) && e == 2352 && g == 4096);
  // Band larger than eMax falls back cleanly without aborting.
  CHECK(aeSplit(erhaicamera::SC820CS, 500, 300ull * 1024, e, g, 784) && e == 300 && g == 1024);

  // Live AE latches the measured frame period (quick at >=6 frames, refined at >=30) for 50 Hz and 60 Hz.
  for (unsigned hz : {50u, 60u}) {
    for (bool front : {false, true}) {
      LiveRun l(front);
      l.opt.ae = true;
      l.opt.antiBandingHz = hz;
      l.r.b.scene[front ? 1 : 0] = 160;
      l.r.ops.liveLimit = 36;
      const auto &res = l.run();
      dumpOnFailure(l, res, "AntiBanding");
      const uint32_t expectedBand = front ? (hz == 50u ? 750u : 625u) : (hz == 50u ? 960u : 800u);
      CHECK(res.ok && res.cleanOff && res.exposure >= expectedBand && (res.exposure % expectedBand) == 0);
      if (!front) CHECK((res.exposure & 1u) == 0);
      CHECK(l.r.ops.logIndex("live: anti-banding stage=2") >= 0);
      verify(l.r.b);
    }
  }
}

static void testSmmuL3ScatterGatherAndLifecycle() {
  // 1) Direct L3 4 KiB scatter-gather window tests across 6 MiB, 10 MiB and 16 MiB arenas.
  for (uint32_t mib : {6u, 10u, 16u}) {
    const uint32_t bytes = mib << 20;
    const uint32_t pageCount = bytes / kIovaPageBytes;
    const unsigned needTables = iova::tablePagesForRange(kIovaWindowBase, bytes);
    CHECK(needTables == 2u + (mib / 2u));

    std::vector<uint64_t> tables(size_t(needTables) * 512u, 0xdeadbeefdeadbeefull);
    std::vector<uint64_t> tablePas(needTables);
    for (unsigned i = 0; i < needTables; ++i)
      tablePas[i] = 0x8c0005000ull + uint64_t(needTables - 1u - i) * 7u * kIovaPageBytes;

    std::vector<uint64_t> pagePas(pageCount);
    for (uint32_t i = 0; i < pageCount; ++i)
      pagePas[i] = 0x910003000ull + uint64_t(pageCount - 1u - i) * 5u * kIovaPageBytes;

    iova::Window w;
    CHECK(iova::buildPageWindow(w, tables.data(), tablePas.data(), needTables, pagePas.data(), pageCount,
                                kIovaWindowBase, 1ull << 40));
    CHECK(w.tablePa == tablePas[0] && w.tablePages == needTables && w.bytes == bytes && w.pages == pageCount);

    // Every mapped 4 KiB page and sub-page offset translates to its scattered physical address.
    for (uint32_t i = 0; i < pageCount; ++i) {
      const uint64_t iova = uint64_t(kIovaWindowBase) + uint64_t(i) * kIovaPageBytes;
      CHECK(iova::translate(w, iova) == pagePas[i]);
      if (i == 0 || i == 511 || i == 512 || i + 1 == pageCount) {
        CHECK(iova::translate(w, iova + 0x123u) == pagePas[i] + 0x123u);
        CHECK(iova::translate(w, iova + 0xfffu) == pagePas[i] + 0xfffu);
      }
    }
    // Outside the window (before base, past end, other L1 slots, >32-bit) must fault (0).
    CHECK(iova::translate(w, 0) == 0);
    CHECK(iova::translate(w, kIovaWindowBase - kIovaPageBytes) == 0);
    CHECK(iova::translate(w, kIovaWindowBase - 1u) == 0);
    CHECK(iova::translate(w, uint64_t(kIovaWindowBase) + bytes) == 0);
    CHECK(iova::translate(w, 0x40000000ull) == 0);
    CHECK(iova::translate(w, 0x100000000ull) == 0);
  }

  // Validation error rejection: unaligned PA, zero PA, out-of-paLimit, insufficient table pages, unaligned base.
  {
    std::vector<uint64_t> tables(3 * 512, 0);
    uint64_t tablePas[3] = {0x800001000ull, 0x800005000ull, 0x800009000ull};
    uint64_t pagePas[2] = {0x810002000ull, 0x810008000ull};
    iova::Window bad;
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 2, pagePas, 2, kIovaWindowBase, 1ull << 40));
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 3, pagePas, 2, kIovaWindowBase + 0x100u, 1ull << 40));
    pagePas[1] = 0x810008001ull;
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 3, pagePas, 2, kIovaWindowBase, 1ull << 40));
    pagePas[1] = 1ull << 40;
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 3, pagePas, 2, kIovaWindowBase, 1ull << 40));
    pagePas[1] = 0;
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 3, pagePas, 2, kIovaWindowBase, 1ull << 40));
    pagePas[1] = 0x810008000ull;
    tablePas[2] = 1ull << 40;
    CHECK(!iova::buildPageWindow(bad, tables.data(), tablePas, 3, pagePas, 2, kIovaWindowBase, 1ull << 40));
  }

  // The largest mode's arena takes every table page; a frame beyond it is refused before dmaAlloc.
  {
    FrameLayout maxOk, overMax;
    CHECK(frameLayout(4160, 3120, maxOk) && maxOk.arena == kMaxCameraArenaBytes);
    CHECK(iova::tablePagesForRange(kIovaWindowBase, maxOk.arena) == iova::kMaxTablePages);
    CHECK(!frameLayout(4160, 3220, overMax));
  }

  // 2) Zero boot-time wired DMA allocation + repeated on-demand open/close lifecycle without leaks.
  {
    Rig r;
    // Before any capture session starts, zero bytes of DMA or page-table RAM are wired.
    CHECK(r.b.allocs == 0 && r.b.frees == 0 && r.b.liveAllocatedBytes == 0 && r.b.peakAllocatedBytes == 0);

    const Sensor *const seq[4] = {&kFront, &kRear, &kFront, &kRear};
    const uint64_t wantArena[4] = {6u << 20, 10u << 20, 6u << 20, 10u << 20};
    for (unsigned i = 0; i < 4; ++i) {
      const unsigned prevCtxSyncs = r.b.tlbContextSyncs;
      const unsigned prevGlobalSyncs = r.b.tlbGlobalSyncs;
      Survey survey = r.survey();
      PowerOptions po;
      StreamOptions opt;
      opt.ae = false;
      opt.live = true;
      r.ops.liveFrames = 0;
      r.ops.liveLimit = 4;
      r.ops.liveSequence = 0;
      r.ops.liveSOF = 0;
      r.ops.lastRaw = r.ops.firstRaw = nullptr;
      r.b.strictWmOff = true;
      Session<TestOps> session(r.ops, po);
      Stream<TestOps> stream(r.ops, session, opt);
      const auto &res = stream.run(*seq[i], r.loader, r.pmic, r.so, survey);
      CHECK(res.ok && res.cleanOff && res.bufferFreed);
      CHECK(res.failure == StreamFailure::none && !(res.fault.fsr & iova::kFsrFaults));
      CHECK(res.bytes == wantArena[i] && r.ops.liveFrames == 4);
      // Page tables MUST be cache-cleaned strictly before TTBR0 and SCTLR.M are programmed.
      CHECK(r.b.tableCleanSeq > 0 && r.b.tableCleanSeq < r.b.ttbr0WriteSeq && r.b.ttbr0WriteSeq < r.b.sctlrEnableSeq);
      // Both apply() and releaseRoute() perform context + global TLB invalidation and sync.
      CHECK(r.b.tlbContextSyncs >= prevCtxSyncs + 2);
      CHECK(r.b.tlbGlobalSyncs >= prevGlobalSyncs + 2);
      // After close: zero live DMA bytes, route torn down, table PA map cleared.
      CHECK(!r.b.windowLive() && r.b.liveAllocatedBytes == 0 && r.b.allocs == i + 1 && r.b.frees == i + 1);
      CHECK(r.b.tablePaToIdx.empty());
      verify(r.b);
    }
    // Peak on-demand allocation stayed at 10 MiB (+ 28 KiB L3 tables), never the old 16 MiB boot reserve.
    CHECK(r.b.peakAllocatedBytes < (11u << 20));
  }

  // 3) releaseRoute() "context TLB sync timeout" error path: direct check + Stream::down() quarantine.
  {
    Rig r;
    RoutePlan plan = planRoute(kSmmuBytes, [&](uint32_t off) { return r.b.rd(kSmmu + off); });
    CHECK(plan.route == Route::window);
    unsigned spins = 0;
    const Release rel = releaseRoute(
        plan,
        [&](uint32_t off) -> uint32_t {
          return off == plan.window.cb + iova::kCbTlbStatus ? 1u : r.b.rd(kSmmu + off);
        },
        [&](uint32_t, uint32_t) {},
        [&]() { return ++spins > 4; });
    CHECK(rel.error != nullptr && std::strcmp(rel.error, "context TLB sync timeout") == 0);

    // End-to-end Stream teardown: context TLB sync timeout during down() must fail releaseRoute
    // and keep DMA/table memory quarantined (never freed while TLB sync is unconfirmed).
    Rig sr;
    Survey survey = sr.survey();
    PowerOptions po;
    StreamOptions opt;
    opt.ae = false;
    opt.frames = 1;
    sr.ops.stepHook = [&](int step) {
      if (step == kStepL3Down) sr.b.cbTlbSyncStuck = true;
    };
    Session<TestOps> session(sr.ops, po);
    Stream<TestOps> stream(sr.ops, session, opt);
    const auto &res = stream.run(kFront, sr.loader, sr.pmic, sr.so, survey);
    CHECK(res.release.error != nullptr && std::strcmp(res.release.error, "context TLB sync timeout") == 0);
    CHECK(!res.cleanOff && !res.bufferFreed && res.offWarnings >= 1 && sr.b.allocs == 1 && sr.b.frees == 0);
    verify(sr.b);
  }
}

static void testCciWaitPastErrors() {
  struct FakeCci {
    uint32_t irq = 0;
    unsigned polls = 0;
    bool delayAck = false;
    bool sawResetBeforeHalt = false;
    uint32_t pendingAck = 0;
    unsigned ackAfter = 0;
    bool clearedRstDone = false;
    std::vector<uint32_t> writes;
    static uint32_t rd(void *c, uint32_t off) {
      auto *f = static_cast<FakeCci *>(c);
      if (off == kCciHwVersion) return 0x10020000u;
      if (off == kCciIrqStatus) {
        ++f->polls;
        if (f->pendingAck && f->polls >= f->ackAfter) {
          f->irq |= f->pendingAck;
          f->pendingAck = 0;
        }
        return f->irq;
      }
      return 0;
    }
    static void wr(void *c, uint32_t off, uint32_t v, const char *) {
      auto *f = static_cast<FakeCci *>(c);
      f->writes.push_back(off);
      if (off == kCciIrqClear) {
        if ((v & kCciRstDone) && (f->irq & kCciRstDone)) f->clearedRstDone = true;
        f->irq &= ~v;
      } else if (off == kCciHaltReq) {
        if (f->delayAck) {
          f->irq = cciErrors(kCciMaster);
          f->pendingAck = cciHaltAck(kCciMaster);
          f->ackAfter = f->polls + 2;
        } else {
          f->irq |= cciHaltAck(kCciMaster);
        }
      } else if (off == kCciResetCmd) {
        if (v == kCciResetM1 && f->delayAck && f->pendingAck == cciHaltAck(kCciMaster))
          f->sawResetBeforeHalt = true;
        if (f->delayAck) {
          f->irq = cciErrors(kCciMaster);
          f->pendingAck = kCciRstDone;
          f->ackAfter = f->polls + 2;
        } else {
          f->irq |= kCciRstDone;
        }
      }
    }
    static void udelay(void *, unsigned) {}
  };
  FakeCci f;
  f.delayAck = true;
  CciMaster cci(CciIo{&f, FakeCci::rd, FakeCci::wr, FakeCci::udelay});
  CciTiming t{};
  CHECK(cci.init(t) == CciResult::ok);
  CHECK(f.clearedRstDone);
  // Queue NACK triggers recover() on a fresh state with error bits arriving before halt ack and reset done.
  FakeCci fr;
  fr.delayAck = true;
  CciMaster rc(CciIo{&fr, FakeCci::rd, FakeCci::wr, FakeCci::udelay});
  rc.ready = true;
  uint8_t val[3] = {0x00, 0x01, 0x5a};
  fr.irq = cciNack(kCciMaster, 0);
  CHECK(rc.write(0x36, val, 3) == CciResult::nack);
  CHECK(!fr.sawResetBeforeHalt);
  CHECK(fr.clearedRstDone);
}

static void testCciResetTimeoutReinitialises() {
  struct FakeCci {
    uint32_t irq = 0;
    bool dropM1Reset = true;
    unsigned fullResets = 0, irqMaskWrites = 0, timingWrites = 0;
    bool sawM1Reset = false;
    uint32_t lastScl = 0;
    static uint32_t rd(void *c, uint32_t off) {
      auto *f = static_cast<FakeCci *>(c);
      if (off == kCciHwVersion) return 0x10020000u;
      if (off == kCciIrqStatus) return f->irq;
      return 0;
    }
    static void wr(void *c, uint32_t off, uint32_t v, const char *) {
      auto *f = static_cast<FakeCci *>(c);
      if (off == kCciIrqMask) {
        ++f->irqMaskWrites;
      } else if (off == cciSclCtl(kCciMaster)) {
        ++f->timingWrites;
        f->lastScl = v;
      } else if (off == kCciIrqClear) {
        f->irq &= ~v;
      } else if (off == kCciHaltReq) {
        f->irq |= cciHaltAck(kCciMaster);
      } else if (off == kCciResetCmd) {
        if (v == kCciResetM1) {
          f->sawM1Reset = true;
          if (!f->dropM1Reset) f->irq |= kCciRstDone;
        } else if (v == kCciResetAll) {
          ++f->fullResets;
          f->irq |= kCciRstDone;
        }
      } else if (off == kCciQueueStart) {
        f->irq |= cciQReport(kCciMaster, 0);
      }
    }
    static void udelay(void *, unsigned) {}
  };
  FakeCci f;
  CciMaster cci(CciIo{&f, FakeCci::rd, FakeCci::wr, FakeCci::udelay});
  CciTiming t{};
  t.thigh = 0x12;
  t.tlow = 0x34;
  CHECK(cci.init(t) == CciResult::ok);
  CHECK(f.fullResets == 1 && f.irqMaskWrites == 1 && f.timingWrites == 1);
  // Force a queue NACK followed by a timed-out master-1 reset: recover() must re-run init(timing_) and keep ready=true.
  f.irq = cciNack(kCciMaster, 0);
  uint8_t val[3] = {0x00, 0x01, 0x5a};
  CHECK(cci.write(0x36, val, 3) == CciResult::nack);
  CHECK(f.sawM1Reset);
  CHECK(f.fullResets == 2 && f.irqMaskWrites == 2 && f.timingWrites == 2);
  CHECK(f.lastScl == ((uint32_t(t.thigh) << 16) | t.tlow));
  CHECK(cci.ready);
  // Subsequent transfer succeeds without reopening CCI.
  f.irq = 0;
  CHECK(cci.write(0x36, val, 3) == CciResult::ok);
}

static void testRearEvenExposureCeiling() {
  LiveRun l(false);
  l.opt.ae = true;
  l.opt.antiBandingHz = 0;
  l.r.b.scene[0] = 1;
  l.r.ops.liveLimit = 36;
  const auto &res = l.run();
  dumpOnFailure(l, res, "RearEvenExposureCeiling");
  CHECK(res.ok && res.cleanOff && res.exposure == 3194 && res.gain == 16384);
  const unsigned settledWrites = l.r.b.exposureWrites;
  // Re-run with a longer capture: once settled at even ceiling 3194 and max gain 16384, no more exposure writes happen.
  LiveRun longer(false);
  longer.opt.ae = true;
  longer.opt.antiBandingHz = 0;
  longer.r.b.scene[0] = 1;
  longer.r.ops.liveLimit = 72;
  const auto &resLong = longer.run();
  dumpOnFailure(longer, resLong, "RearEvenExposureCeilingLong");
  CHECK(resLong.ok && resLong.cleanOff && resLong.exposure == 3194 && resLong.gain == 16384);
  CHECK(longer.r.b.exposureWrites == settledWrites);
}

int main() {
  testBoard(); testSensors(); testTurns(); testClient(); testFailures();
  testStream(false,false); testStream(true,false); testStream(false,true); testStream(true,true);
  testPairLayout(); testLiveTargets(); testLens();
  testPllStandbyReopen();
  testAntiBanding();
  testRearEvenExposureCeiling();
  testSmmuL3ScatterGatherAndLifecycle();
  testCciWaitPastErrors();
  testCciResetTimeoutReinitialises();
  printf("camera_host: %s (%d failures)\n",failures ? "FAILED":"L1-L4, failure cleanup, UserClient leases, L3 SMMU and alternating live targets passed",failures);
  return failures ? 1:0;
}
