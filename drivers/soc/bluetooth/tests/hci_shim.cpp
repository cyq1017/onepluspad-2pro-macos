// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ErhaiBtHciShim.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <new>
#include <vector>

namespace {

using sm8750bt::ErhaiBtHciShim;

struct Fifo {
  std::vector<uint8_t> bytes;
  size_t pos = 0;

  void push(const uint8_t *p, size_t n) { bytes.insert(bytes.end(), p, p + n); }
  void push(std::initializer_list<uint8_t> il) { bytes.insert(bytes.end(), il.begin(), il.end()); }

  uint32_t take(uint8_t *out, uint32_t max)
  {
    const size_t avail = bytes.size() - pos;
    const size_t n = avail < max ? avail : max;
    if (n) {
      std::memcpy(out, bytes.data() + pos, n);
      pos += n;
    }
    return uint32_t(n);
  }
};

static void drainAllTx(ErhaiBtHciShim &shim, Fifo &txIn, std::vector<std::vector<uint8_t>> &forwarded,
                       std::vector<uint8_t> &shimRx)
{
  for (;;) {
    const int action = shim.pullFrame([&](uint8_t *dst, uint32_t max) { return txIn.take(dst, max); });
    if (action == 0) break;
    if (action == 2) {
      shim.drainRx([&](const uint8_t *p, size_t n) {
        shimRx.insert(shimRx.end(), p, p + n);
        return n;
      });
      continue;
    }
    assert(action == 1);
    forwarded.emplace_back(shim.txBuf, shim.txBuf + shim.txHave);
    shim.consumeForwarded();
  }
}

static void testVscAndRxFramerAcrossSessions()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  Fifo txIn;
  txIn.push({0x01, 0x03, 0x0c, 0x00});              // HCI_Reset -> forwarded
  txIn.push({0x01, 0x79, 0xfc, 0x00});              // Broadcom verbose config -> 0xb8 (BCM_4388C2)
  txIn.push({0x01, 0x5a, 0x0c, 0x00});              // Read_Default_Erroneous_Data_Reporting -> 0x00 (disabled)
  txIn.push({0x01, 0x5b, 0x0c, 0x01, 0x01});        // Write_Default_Erroneous_Data_Reporting -> 0x00
  txIn.push({0x01, 0x5a, 0xfc, 0x00});              // Broadcom extended config -> 0xb8 (BCM_4388C2)
  txIn.push({0x01, 0x01, 0xfc, 0x06, 1, 2, 3, 4, 5, 6});  // Broadcom Write_BD_ADDR -> 0x00
  txIn.push({0x01, 0x1a, 0xfc, 0x06, 6, 5, 4, 3, 2, 1});  // SRS Write_BD_ADDR -> 0x00
  txIn.push({0x01, 0xd0, 0xfd, 0x02, 0x01, 0x17});        // SRS ReadVerboseConfigVersionInfo -> 0x79b8 (0xb8/SRS_7932) rev 1
  txIn.push({0x01, 0xd0, 0xfd, 0x04, 0x02, 0x99, 0xaa, 0xbb});  // Other SRS 0xfdd0 -> 0x01 echoing [sub1, sub2]
  txIn.push({0x01, 0xd0, 0xfd, 0x01, 0x05});              // Short SRS 0xfdd0 (<2 B) -> 0x01, padded
  txIn.push({0x01, 0x2e, 0xfc, 0x00});              // Broadcom Download_Minidriver -> 0x01 Unknown Command
  txIn.push({0x01, 0x01, 0x10, 0x00});              // Read_Local_Version_Information -> forwarded

  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);

  assert(toCtrl.size() == 2);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x03, 0x0c, 0x00}));
  assert((toCtrl[1] == std::vector<uint8_t>{0x01, 0x01, 0x10, 0x00}));
  assert(shim.vscCount == 10);

  const std::vector<uint8_t> expectedVsc = {
      0x04, 0x0e, 0x0a, 0x01, 0x79, 0xfc, 0x00, 0xb8, 0x01, 0x00, 0x01, 0x01, 0x00,
      0x04, 0x0e, 0x05, 0x01, 0x5a, 0x0c, 0x00, 0x00,
      0x04, 0x0e, 0x04, 0x01, 0x5b, 0x0c, 0x00,
      0x04, 0x0e, 0x0c, 0x01, 0x5a, 0xfc, 0x00, 0xb8, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x04, 0x0e, 0x04, 0x01, 0x01, 0xfc, 0x00,
      0x04, 0x0e, 0x04, 0x01, 0x1a, 0xfc, 0x00,
      0x04, 0x0e, 0x09, 0x01, 0xd0, 0xfd, 0x00, 0x01, 0x17, 0xb8, 0x79, 0x01,
      0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x01, 0x02, 0x99,
      0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x01, 0x05, 0x00,
      0x04, 0x0e, 0x06, 0x01, 0x2e, 0xfc, 0x01, 0x00, 0x00,
  };
  assert(toHost == expectedVsc);

  // Read_Local_Version_Information (0x1001) passes WCN7860's real 0x7fab LMP_Subversion unchanged.
  const uint8_t wcnVersionReply[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x01, 0x10, 0x00,
      0x0e, 0x00, 0x00, 0x0e, 0x1d, 0x00, 0xab, 0x7f,
  };
  std::vector<uint8_t> verOut;
  shim.forwardRealRx(wcnVersionReply, sizeof(wcnVersionReply), [&](const uint8_t *p, size_t n) {
    verOut.insert(verOut.end(), p, p + n);
    return n;
  });
  assert(verOut.size() == sizeof(wcnVersionReply));
  assert(std::memcmp(verOut.data(), wcnVersionReply, sizeof(wcnVersionReply)) == 0);

  // Read_Local_Supported_Commands (0x1002) split across resetSession() (BlueTool close -> bluetoothd open),
  // followed by an ACL packet embedding a look-alike 0x1002 Command Complete that must stay untouched.
  std::vector<uint8_t> rxStream(71, 0x00);
  rxStream[0] = 0x04;
  rxStream[1] = 0x0e;
  rxStream[2] = 0x44;
  rxStream[3] = 0x01;
  rxStream[4] = 0x02;
  rxStream[5] = 0x10;
  rxStream[6] = 0x00;
  rxStream[25] = 0x83;
  std::vector<uint8_t> fakeAcl(5 + 71, 0x00);
  fakeAcl[0] = 0x02;
  fakeAcl[1] = 0x40;
  fakeAcl[2] = 0x20;
  fakeAcl[3] = 71;
  std::memcpy(fakeAcl.data() + 5, rxStream.data(), 71);
  rxStream.insert(rxStream.end(), fakeAcl.begin(), fakeAcl.end());

  std::vector<uint8_t> out;
  shim.forwardRealRx(rxStream.data(), 5, [&](const uint8_t *p, size_t n) {
    out.insert(out.end(), p, p + n);
    return n;
  });
  shim.resetSession();  // Must NOT reset rxFramer mid-packet.
  for (size_t i = 5; i < rxStream.size(); ++i) {
    shim.forwardRealRx(rxStream.data() + i, 1, [&](const uint8_t *p, size_t n) {
      out.insert(out.end(), p, p + n);
      return n;
    });
  }
  assert(out.size() == rxStream.size());
  assert(out[25] == 0x8fu);
  assert(std::memcmp(out.data() + 71, fakeAcl.data(), fakeAcl.size()) == 0);
}

static void testLeOwnAddressSanitization()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  Fifo txIn;
  txIn.push({0x01, 0x0b, 0x20, 0x07, 0x01, 0x10, 0x00, 0x10, 0x00, 0x01, 0x00});  // 0x200b oat[5] 1 -> 0
  txIn.push({0x01, 0x0c, 0x20, 0x02, 0x02, 0x03});                                // 0x200c clamp -> 1, 1
  txIn.push({0x01, 0x41, 0x20, 0x03, 0x03, 0x00, 0x01});                          // 0x2041 oat[0] 3 -> 2

  std::vector<uint8_t> adv2006 = {0x01, 0x06, 0x20, 0x0f};
  adv2006.resize(4 + 15, 0x00);
  adv2006[4 + 5] = 0x01;
  txIn.push(adv2006.data(), adv2006.size());                                      // 0x2006 oat[5] 1 -> 0

  std::vector<uint8_t> conn200d = {0x01, 0x0d, 0x20, 0x19};
  conn200d.resize(4 + 25, 0x00);
  conn200d[4 + 12] = 0x03;
  txIn.push(conn200d.data(), conn200d.size());                                    // 0x200d oat[12] 3 -> 2

  std::vector<uint8_t> extConn2043 = {0x01, 0x43, 0x20, 0x0a};
  extConn2043.resize(4 + 10, 0x00);
  extConn2043[4 + 1] = 0x01;
  txIn.push(extConn2043.data(), extConn2043.size());                              // 0x2043 oat[1] 1 -> 0

  // 0x2036 (hci_cp_le_set_ext_adv_params): own_addr_type is params[10]; tx_power (params[19]) must NOT be modified.
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toHost.empty());
  assert(toCtrl.size() == 6);
  assert(toCtrl[0][4 + 5] == 0x00);
  assert(toCtrl[1][4 + 0] == 0x01 && toCtrl[1][4 + 1] == 0x01);
  assert(toCtrl[2][4 + 0] == 0x02);
  assert(toCtrl[3][4 + 5] == 0x00);
  assert(toCtrl[4][4 + 12] == 0x02);
  assert(toCtrl[5][4 + 1] == 0x00);
  toCtrl.clear();

  // Pre-set 0x2035 before set creation is cached locally with synthetic CC, then replayed after 0x2036 succeeds.
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x02, 0xc1, 0x11, 0x22, 0x33, 0x44, 0xc5});
  std::vector<uint8_t> extAdvSet2 = {0x01, 0x36, 0x20, 0x19};
  extAdvSet2.resize(4 + 25, 0x00);
  extAdvSet2[4 + 0] = 0x02;
  extAdvSet2[4 + 10] = 0x01;  // own_addr_type = random
  extAdvSet2[4 + 19] = 0x03;  // tx_power = +3 dBm (odd bit 0 must stay untouched!)
  txIn.push(extAdvSet2.data(), extAdvSet2.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x04, 0x01, 0x35, 0x20, 0x00}));
  assert(toCtrl.size() == 1);
  assert(toCtrl[0][4 + 10] == 0x01 && toCtrl[0][4 + 19] == 0x03);
  toHost.clear();
  toCtrl.clear();

  // Complete 0x2036 and replayed 0x2035.
  const uint8_t cc2036Ok[8] = {0x04, 0x0e, 0x05, 0x01, 0x36, 0x20, 0x00, 0x05};
  const uint8_t cc2035Ok[7] = {0x04, 0x0e, 0x04, 0x02, 0x35, 0x20, 0x00};
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [](const uint8_t *, size_t n) { return n; }) == 8u);
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x35, 0x20, 0x07, 0x02, 0xc1, 0x11, 0x22, 0x33, 0x44, 0xc5}));
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2035Ok, sizeof(cc2035Ok), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 7u);
  assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x05, 0x02, 0x36, 0x20, 0x00, 0x05}));
  toHost.clear();

  std::vector<uint8_t> extAdvSet1 = extAdvSet2;
  extAdvSet1[4 + 0] = 0x01;   // set 1 has no random address yet
  txIn.push(extAdvSet1.data(), extAdvSet1.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1);
  assert(toCtrl[0][4 + 10] == 0x00 && toCtrl[0][4 + 19] == 0x03);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 8u);
  assert(toHost.size() == 8u);
  toHost.clear();

  // Remove set 2 (0x203c) and confirm Command Complete status=0x00: set 2 now strips
  // params[10] 1 -> 0 while keeping params[19] == 0x03.
  txIn.push({0x01, 0x3c, 0x20, 0x01, 0x02});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1);
  toCtrl.clear();
  const uint8_t cc203cOk[7] = {0x04, 0x0e, 0x04, 0x01, 0x3c, 0x20, 0x00};
  assert(shim.forwardRealRx(cc203cOk, sizeof(cc203cOk), [](const uint8_t *, size_t n) { return n; }) == 7u);
  txIn.push(extAdvSet2.data(), extAdvSet2.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1);
  assert(toCtrl[0][4 + 10] == 0x00 && toCtrl[0][4 + 19] == 0x03);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [](const uint8_t *, size_t n) { return n; }) == 8u);

  // Global random address (0x2005) enables random oat; HCI_Reset (0x0c03) clears it.
  txIn.push({0x01, 0x05, 0x20, 0x06, 0xd0, 0x01, 0x02, 0x03, 0x04, 0xd5});
  txIn.push({0x01, 0x0b, 0x20, 0x07, 0x01, 0x10, 0x00, 0x10, 0x00, 0x01, 0x00});
  txIn.push({0x01, 0x03, 0x0c, 0x00});
  txIn.push({0x01, 0x0b, 0x20, 0x07, 0x01, 0x10, 0x00, 0x10, 0x00, 0x01, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toHost.empty());
  assert(toCtrl.size() == 4);
  assert(toCtrl[1][4 + 5] == 0x01);
  assert(toCtrl[3][4 + 5] == 0x00);
}

static void testLeRandomAddressCompletion()
{
  ErhaiBtHciShim shim;
  Fifo in;
  std::vector<std::vector<uint8_t>> tx;
  std::vector<uint8_t> rx;
  auto setRandom = [&](uint8_t low) {
    in.push({1, 0x05, 0x20, 6, low, 1, 2, 3, 4, 0xd5});
    drainAllTx(shim, in, tx, rx);
  };
  auto reply = [&](const std::vector<uint8_t> &event) {
    rx.clear();
    assert(shim.forwardRealRx(event.data(), event.size(), [&](const uint8_t *p, size_t n) {
      rx.insert(rx.end(), p, p + n);
      return n;
    }) == event.size());
    assert(rx == event);
  };
  auto scanAddressType = [&] {
    tx.clear();
    in.push({1, 0x0b, 0x20, 7, 1, 0x10, 0, 0x10, 0, 1, 0});
    drainAllTx(shim, in, tx, rx);
    assert(tx.size() == 1 && tx[0].size() == 11 && tx[0][1] == 0x0b);
    return tx[0][4 + 5];
  };
  const std::vector<uint8_t> rejected = {4, 0x0e, 4, 1, 0x05, 0x20, 0x0c};
  const std::vector<uint8_t> ok = {4, 0x0e, 4, 1, 0x05, 0x20, 0};
  const std::vector<uint8_t> csError = {4, 0x0f, 4, 0x0c, 1, 0x05, 0x20};

  setRandom(1);
  reply(rejected);
  assert(scanAddressType() == 0);

  // Each rejection retires only one of the two outstanding commands.
  setRandom(2);
  setRandom(3);
  reply(rejected);
  assert(scanAddressType() == 1);
  reply(csError);
  assert(scanAddressType() == 0);

  setRandom(4);
  reply({4, 0x0f, 4, 0, 1, 0x05, 0x20});
  assert(!shim.confirmedRandomAddress && shim.pendingRandomAddrCount == 1u);
  shim.resetSession();  // A forwarded command can complete after the client closes.
  reply(ok);
  assert(shim.confirmedRandomAddress && shim.pendingRandomAddrCount == 0u);
  assert(scanAddressType() == 1);
  setRandom(5);
  reply(rejected);
  assert(scanAddressType() == 1);  // A failed rotation keeps the confirmed address.

  setRandom(6);
  assert(shim.confirmedRandomAddress && shim.pendingRandomAddrCount == 1u);
  in.push({1, 0x03, 0x0c, 0});
  drainAllTx(shim, in, tx, rx);
  assert(!shim.confirmedRandomAddress && shim.pendingRandomAddrCount == 0u && !shim.hasRandomAddress);
  reply(ok);  // Late completion of the pre-Reset command.
  assert(!shim.confirmedRandomAddress && shim.pendingRandomAddrCount == 0u && !shim.hasRandomAddress);
  assert(scanAddressType() == 0);

  // A cancelled UART send leaves the frame staged until close.
  in.push({1, 0x05, 0x20, 6, 7, 1, 2, 3, 4, 0xd5});
  assert(shim.pullFrame([&](uint8_t *dst, uint32_t n) { return in.take(dst, n); }) == 1);
  assert(!shim.hasRandomAddress && shim.pendingRandomAddrCount == 0u);
  shim.resetSession();
  assert(scanAddressType() == 0);

  // The scan translator has taken the entire rejection, but the TTY accepted only one byte.
  setRandom(8);
  in.push({1, 0x29, 0xfe, 9, 0x43, 2, 1, 0, 1, 0, 0, 0, 0});
  drainAllTx(shim, in, tx, rx);
  assert(shim.forwardRealRx(csError.data(), csError.size(), [](const uint8_t *, size_t) { return 1; }) == csError.size());
  assert(shim.scanFlushPos == 1u && shim.scanFlushLen == csError.size());
  shim.resetSession();
  assert(shim.pendingRandomAddrCount == 0u && shim.rxFramer.pos == 0u);
  assert(scanAddressType() == 0);

  // A burst larger than an 8-bit counter must keep the last command pending.
  for (unsigned i = 0; i < 256u; ++i) setRandom(uint8_t(i));
  for (unsigned i = 0; i < 255u; ++i) reply(rejected);
  assert(scanAddressType() == 1);
  reply(rejected);
  assert(scanAddressType() == 0);
}

static void testOversizedUnknownDropAndA2dpReassembly()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // 1. Unknown H4 indicator bytes (0x00, 0x04, 0xff) must be dropped, never forwarded.
  Fifo txIn;
  txIn.push({0x00, 0x04, 0xff, 0x01, 0x03, 0x0c, 0x00});
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x03, 0x0c, 0x00}));
  assert(toHost.empty());

  // 2. Oversized 4000-byte ISO packet (0x05) embedding fake HCI_Reset and fake 0xfc79 commands in its payload,
  // followed by an oversized 3000-byte ACL packet (0x02), followed by a real 1029-byte A2DP ACL packet.
  std::vector<uint8_t> bigIso(5 + 4000, 0xaa);
  bigIso[0] = 0x05;
  bigIso[1] = 0x10;
  bigIso[2] = 0x00;
  bigIso[3] = 0xa0;
  bigIso[4] = 0x0f;  // 4000 bytes LE
  const uint8_t embeddedCmds[] = {0x01, 0x03, 0x0c, 0x00, 0x01, 0x79, 0xfc, 0x00};
  std::memcpy(bigIso.data() + 17, embeddedCmds, sizeof(embeddedCmds));

  std::vector<uint8_t> bigAcl(5 + 3000, 0x55);
  bigAcl[0] = 0x02;
  bigAcl[1] = 0x0b;
  bigAcl[2] = 0x20;
  bigAcl[3] = 0xb8;
  bigAcl[4] = 0x0b;  // 3000 bytes LE
  std::memcpy(bigAcl.data() + 9, embeddedCmds, sizeof(embeddedCmds));

  std::vector<uint8_t> a2dp(5 + 1024);
  a2dp[0] = 0x02;
  a2dp[1] = 0x0b;
  a2dp[2] = 0x20;
  a2dp[3] = 0x00;
  a2dp[4] = 0x04;  // 1024 bytes LE
  for (size_t i = 0; i < 1024; ++i) a2dp[5 + i] = uint8_t((i * 37u + 11u) & 0xffu);

  std::vector<uint8_t> stream;
  stream.insert(stream.end(), bigIso.begin(), bigIso.end());
  stream.insert(stream.end(), bigAcl.begin(), bigAcl.end());
  stream.insert(stream.end(), a2dp.begin(), a2dp.end());

  toCtrl.clear();
  for (size_t off = 0; off < stream.size();) {
    const size_t step = (stream.size() - off) < 23 ? (stream.size() - off) : 23;
    txIn.push(stream.data() + off, step);
    off += step;
    drainAllTx(shim, txIn, toCtrl, toHost);
  }
  assert(toHost.empty());
  assert(shim.vscCount == 0);
  assert(toCtrl.size() == 1);
  assert(toCtrl[0] == a2dp);

  // 3. Partial write before client close is discarded cleanly by resetSession().
  txIn.push({0x01, 0x03});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(shim.txPending());
  shim.resetSession();
  assert(!shim.txPending());
  txIn.push({0x01, 0x03, 0x0c, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2);
  assert((toCtrl[1] == std::vector<uint8_t>{0x01, 0x03, 0x0c, 0x00}));
}

static void testHfpScoVscRoutingAndFraming()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // 1. Unimplemented Apple/Broadcom VSCs captured on device must stay Unknown HCI Command (0x01),
  // never blindly ACKed as 0x00 (PatchRAM 0xfc2e/0xfc4c/0xfc4e, HW filters 0xfce9/0xfd47, etc.).
  struct LiveVsc { uint16_t op; uint8_t plen; };
  const LiveVsc liveUnknowns[] = {
      {0xfc2eu, 0}, {0xfc4cu, 36}, {0xfc4eu, 4}, {0xff5eu, 4},
      {0xfd3cu, 8}, {0xfce9u, 14}, {0xfce2u, 8}, {0xfd47u, 3},
  };
  Fifo txIn;
  for (const auto &v : liveUnknowns) {
    std::vector<uint8_t> cmd(4 + v.plen, 0x11);
    cmd[0] = 0x01;
    cmd[1] = uint8_t(v.op & 0xffu);
    cmd[2] = uint8_t(v.op >> 8);
    cmd[3] = v.plen;
    txIn.push(cmd.data(), cmd.size());
  }
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.empty());
  assert(toHost.size() == 8u * 9u);
  for (size_t i = 0; i < 8u; ++i) {
    const uint8_t *ev = toHost.data() + i * 9u;
    assert(ev[0] == 0x04 && ev[1] == 0x0e && ev[2] == 0x06 && ev[3] == 0x01);
    assert(ev[4] == uint8_t(liveUnknowns[i].op & 0xffu) && ev[5] == uint8_t(liveUnknowns[i].op >> 8));
    assert(ev[6] == 0x01u);  // Unknown HCI Command
    assert(ev[7] == (liveUnknowns[i].plen ? 0x11u : 0u) && ev[8] == ev[7]);
  }

  // 2. Documented Broadcom SCO/WBS VSCs (0xfc1c/0xfc1e/0xfc7e): valid lengths return 0x00, bad lengths return 0x12.
  toHost.clear();
  txIn.push({0x01, 0x1c, 0xfc, 0x05, 0x01, 0x02, 0x00, 0x00, 0x00});  // valid Write_SCO_PCM_INT_Param
  txIn.push({0x01, 0x1c, 0xfc, 0x03, 0x01, 0x02, 0x00});              // bad len -> 0x12
  txIn.push({0x01, 0x1e, 0xfc, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00});  // valid Write_PCM_Data_Format
  txIn.push({0x01, 0x1e, 0xfc, 0x04, 0x00, 0x00, 0x00, 0x00});        // bad len -> 0x12
  txIn.push({0x01, 0x7e, 0xfc, 0x03, 0x01, 0x02, 0x00});              // valid Enable_WBS (mSBC on)
  txIn.push({0x01, 0x7e, 0xfc, 0x00});                                // bad len -> 0x12
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.empty() && toHost.size() == 6u * 7u);
  const uint8_t expSt[6] = {0x00, 0x12, 0x00, 0x12, 0x00, 0x12};
  for (size_t i = 0; i < 6u; ++i) assert(toHost[i * 7u + 6u] == expSt[i]);

  // 3. Read_Buffer_Size (0x1005) RX learns SCO MTU (60 B); H4 0x03 TX drops empty/oversized frames cleanly,
  // forwards valid 60 B eSCO frames intact, and RX 0x03 passes through RxFramer without corruption.
  const uint8_t bufSizeEv[14] = {
      0x04, 0x0e, 0x0b, 0x01, 0x05, 0x10, 0x00,
      0xfd, 0x03,  // ACL len = 1021
      60u,         // SCO MTU = 60 bytes
      0x08, 0x00,  // ACL pkts = 8
      0x08, 0x00,  // SCO pkts = 8
  };
  std::vector<uint8_t> rxOut;
  shim.forwardRealRx(bufSizeEv, sizeof(bufSizeEv), [&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert(shim.scoMtu == 60u && rxOut.size() == sizeof(bufSizeEv));

  std::vector<uint8_t> scoEmpty = {0x03, 0x01, 0x00, 0x00};
  std::vector<uint8_t> scoTooBig(4 + 61, 0xee);
  scoTooBig[0] = 0x03; scoTooBig[1] = 0x01; scoTooBig[2] = 0x00; scoTooBig[3] = 61;
  std::vector<uint8_t> scoValid(4 + 60, 0x5a);
  scoValid[0] = 0x03; scoValid[1] = 0x01; scoValid[2] = 0x00; scoValid[3] = 60;
  toCtrl.clear();
  txIn.push(scoEmpty.data(), scoEmpty.size());
  txIn.push(scoTooBig.data(), scoTooBig.size());
  txIn.push(scoValid.data(), scoValid.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0] == scoValid);

  // RX H4 SCO 0x03 frame passes cleanly byte-by-byte through RxFramer.
  rxOut.clear();
  for (uint8_t b : scoValid) {
    shim.forwardRealRx(&b, 1, [&](const uint8_t *p, size_t n) { rxOut.push_back(*p); return n; });
  }
  assert(rxOut == scoValid);

  // HCI_Reset clears learned scoMtu.
  txIn.push({0x01, 0x03, 0x0c, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(shim.scoMtu == 0u);
}

// The 0x0428 and 0x0429 macOS sends for a headset's voice link, as the controller gets them, and the answers.
static void testVoiceLinkCommands()
{
  ErhaiBtHciShim shim;
  shim.resetController();
  Fifo txIn;
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  const auto setup = [](uint8_t handle, uint8_t voice) {
    return std::vector<uint8_t>{0x01, 0x28, 0x04, 0x11, handle, 0x00, 0x40, 0x1f, 0, 0, 0x40, 0x1f, 0, 0,
                                0x0d, 0x00, voice, 0x00, 0x02, 0x88, 0x03};
  };
  // hci_cp_enhanced_setup_sync_conn: AIR and HOST coding, the host's bandwidth.
  const auto enhanced = [](uint8_t handle, uint8_t air, uint8_t host, uint16_t bandwidth) {
    const uint8_t lo = uint8_t(bandwidth & 0xff), hi = uint8_t(bandwidth >> 8);
    return std::vector<uint8_t>{0x01, 0x3d, 0x04, 0x3b, handle, 0x00,
                                0x40, 0x1f, 0, 0, 0x40, 0x1f, 0, 0,          // 8000 B/s on the air, both ways
                                air, 0, 0, 0, 0, air, 0, 0, 0, 0,
                                60, 0, 60, 0,
                                lo, hi, 0, 0, lo, hi, 0, 0,
                                host, 0, 0, 0, 0, host, 0, 0, 0, 0,
                                16, 0, 16, 0,
                                2, 2, 0, 0,
                                0, 0, 0, 0,                                  // HCI data path, no transport unit
                                0x0d, 0x00, 0x88, 0x03, 0x02};
  };
  const auto send = [&](const std::vector<uint8_t> &cmd) {
    toCtrl.clear();
    toHost.clear();
    txIn.push(cmd.data(), cmd.size());
    drainAllTx(shim, txIn, toCtrl, toHost);
    return toCtrl.size() == 1u ? toCtrl[0] : std::vector<uint8_t>{};
  };
  const auto wbs = [&](uint8_t enable, uint8_t handle) {
    assert(send({0x01, 0xd0, 0xfd, 0x05, 0x07, 0x04, enable, handle, 0x00}).empty() && toCtrl.empty());
    assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x00, 0x07, 0x04}));
  };

  // CVSD, or transparent for 0x0063, until macOS enables wide-band speech on the link; then mSBC there and only there.
  assert(send(setup(0x03, 0x60)) == enhanced(0x03, 0x02, 0x04, 16000));
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x03, 0x03, 8000));
  wbs(1, 0x03);
  assert(send(setup(0x03, 0x60)) == enhanced(0x03, 0x05, 0x04, 32000));
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x05, 0x04, 32000));
  assert(send(setup(0x04, 0x60)) == enhanced(0x04, 0x02, 0x04, 16000));
  assert(send(setup(0x04, 0x63)) == enhanced(0x04, 0x03, 0x03, 8000));
  wbs(0, 0x04);
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x05, 0x04, 32000));
  // The same through the Broadcom command, which bluetoothd uses once it has read the chip's version.
  assert(send({0x01, 0x02, 0xfd, 0x05, 0x00, 0x02, 0x00, 0x03, 0x00}).empty() && toCtrl.empty());
  assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x04, 0x01, 0x02, 0xfd, 0x00}));
  assert(send(setup(0x03, 0x60)) == enhanced(0x03, 0x02, 0x04, 16000));
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x03, 0x03, 8000));
  assert(send({0x01, 0x02, 0xfd, 0x05, 0x01, 0x02, 0x00, 0x03, 0x00}).empty() && toCtrl.empty());
  assert(send(setup(0x03, 0x60)) == enhanced(0x03, 0x05, 0x04, 32000));
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x05, 0x04, 32000));
  // A-law on the air has no enhanced equivalent here; a malformed command is the controller's to refuse.
  assert(send(setup(0x03, 0x62)) == setup(0x03, 0x62));
  assert((send({0x01, 0x28, 0x04, 0x02, 0x03, 0x00}) == std::vector<uint8_t>{0x01, 0x28, 0x04, 0x02, 0x03, 0x00}));

  // The headset opens the link: the same fields after its address instead of the handle.
  // It names no handle, and macOS accepts mSBC with air coding 0: 0x0063 is a codec of the host.
  const auto makeAccept = [](std::vector<uint8_t> cmd) {
    const std::vector<uint8_t> address = {0x16, 0x15, 0x14, 0x13, 0x12, 0x11};
    ++cmd[1];
    cmd[3] = uint8_t(cmd[3] + 4u);
    cmd.erase(cmd.begin() + 4, cmd.begin() + 6);
    cmd.insert(cmd.begin() + 4, address.begin(), address.end());
    return cmd;
  };
  assert(send(makeAccept(setup(0x03, 0x60))) == makeAccept(enhanced(0x03, 0x05, 0x04, 32000)));
  assert(send(makeAccept(setup(0x03, 0x63))) == makeAccept(enhanced(0x03, 0x03, 0x03, 8000)));

  // The Command Status comes back under the host's opcode, whole or byte by byte; another opcode's stays.
  const std::vector<std::vector<uint8_t>> controller = {{0x04, 0x0f, 0x04, 0x00, 0x01, 0x3d, 0x04},
                                                        {0x04, 0x0f, 0x04, 0x12, 0x01, 0x3e, 0x04},
                                                        {0x04, 0x0f, 0x04, 0x01, 0x01, 0x3d, 0x20},
                                                        {0x04, 0x0e, 0x04, 0x01, 0x3d, 0x04, 0x00}};
  std::vector<uint8_t> stream, expected;
  for (const auto &ev : controller) stream.insert(stream.end(), ev.begin(), ev.end());
  expected = stream;
  expected[5] = 0x28;
  expected[12] = 0x29;
  for (size_t step : {stream.size(), size_t(1)}) {
    std::vector<uint8_t> out, held;   // held: what the shim left in the receive buffer
    for (size_t at = 0; at < stream.size(); at += step) {
      held.insert(held.end(), stream.begin() + long(at), stream.begin() + long(at + step));
      const size_t took = shim.forwardRealRx(held.data(), held.size(), [&](const uint8_t *p, size_t n) {
        out.insert(out.end(), p, p + n);
        return n;
      });
      held.erase(held.begin(), held.begin() + long(took));
      assert(held.size() <= 1u);
    }
    assert(out == expected && held.empty());
  }

  // The link ends: its handle, given to another headset, starts without mSBC again.
  const uint8_t gone[7] = {0x04, 0x05, 0x04, 0x00, 0x03, 0x00, 0x13};
  shim.forwardRealRx(gone, sizeof(gone), [](const uint8_t *, size_t n) { return n; });
  assert(send(setup(0x03, 0x60)) == enhanced(0x03, 0x02, 0x04, 16000));
  assert(send(setup(0x03, 0x63)) == enhanced(0x03, 0x03, 0x03, 8000));
}

static void testLeAclPacketBoundarySanitization()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // 1. Register LE handle 0x0040 via LE Connection Complete (0x3e/0x01) delivered 1 byte at a time
  //    with backpressure (deliver returns 0 first, then 1) to ensure trial pass never corrupts tracking.
  const uint8_t leConnEv[] = {
      0x04, 0x3e, 0x13, 0x01, 0x00, 0x40, 0x00, 0x00,
      0x00, 1, 2, 3, 4, 5, 6, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  std::vector<uint8_t> rxOut;
  size_t off = 0;
  bool stallOnce = true;
  while (off < sizeof(leConnEv)) {
    const size_t took = shim.forwardRealRx(leConnEv + off, sizeof(leConnEv) - off, [&](const uint8_t *p, size_t n) {
      if (stallOnce) {
        stallOnce = false;
        return size_t(0);
      }
      const size_t take = n > 0 ? 1u : 0u;
      rxOut.insert(rxOut.end(), p, p + take);
      return take;
    });
    off += took;
  }
  assert(rxOut.size() == sizeof(leConnEv));
  assert(shim.isLeHandle(0x0040u));

  // Also register LE handle 0x0142 via LE Enhanced Connection Complete v1 (0x3e/0x0a)
  // and verify failed LE Connection Complete (status 0x02) does NOT register handle 0x0099.
  const uint8_t leEnhConnEv[] = {
      0x04, 0x3e, 0x1f, 0x0a, 0x00, 0x42, 0x01, 0x00,
      0x00, 1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  const uint8_t leFailEv[] = {
      0x04, 0x3e, 0x13, 0x01, 0x02, 0x99, 0x00, 0x00,
      0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  };
  const uint8_t brConnEv[] = {
      0x04, 0x03, 0x0b, 0x00, 0x0c, 0x00, 1, 2, 3, 4, 5, 6, 0x01, 0x00,
  };
  auto feedRx = [&](const uint8_t *ev, size_t len) {
    shim.forwardRealRx(ev, len, [&](const uint8_t *, size_t n) { return n; });
  };
  feedRx(leEnhConnEv, sizeof(leEnhConnEv));
  feedRx(leFailEv, sizeof(leFailEv));
  feedRx(brConnEv, sizeof(brConnEv));
  assert(shim.isLeHandle(0x0142u));
  assert(!shim.isLeHandle(0x0099u));
  assert(!shim.isLeHandle(0x000cu));

  // 2. ATT Exchange MTU Request (MTU 185 and MTU 293) on LE handles with PB=0b10 (0x20) must be rewritten to PB=0b00 (0x00).
  //    Continuation PB=0b01 (0x10) on LE and PB=0b10 on Classic BR/EDR 0x000c must stay untouched.
  Fifo txIn;
  txIn.push({0x02, 0x40, 0x20, 0x07, 0x00, 0x03, 0x00, 0x04, 0x00, 0x02, 0xb9, 0x00});  // LE 0x0040 PB=0b10 -> 0b00
  txIn.push({0x02, 0x42, 0x21, 0x07, 0x00, 0x03, 0x00, 0x04, 0x00, 0x02, 0x25, 0x01});  // LE 0x0142 PB=0b10 -> 0b00
  txIn.push({0x02, 0x40, 0x10, 0x02, 0x00, 0xaa, 0xbb});                                // LE 0x0040 PB=0b01 kept
  txIn.push({0x02, 0x0c, 0x20, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00});                    // BR/EDR 0x000c PB=0b10 kept

  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 4u && toHost.empty());
  assert(shim.leAclPbFixed == 2u);
  assert(toCtrl[0][2] == 0x00u);
  assert(toCtrl[1][2] == 0x01u);
  assert(toCtrl[2][2] == 0x10u);
  assert(toCtrl[3][2] == 0x20u);

  // 3. Full 2064-byte ACL RX frame (2069 wire bytes == kMaxRxFrameBytes) stays framed, while an oversized
  //    RX 0x02 glitch resets rxFramer instead of swallowing subsequent LE Connection Complete (0x3e/0x29).
  std::vector<uint8_t> maxAcl(5u + ErhaiBtHciShim::kTxBufBytes, 0x77u);
  maxAcl[0] = 0x02u;
  maxAcl[1] = 0x40u;
  maxAcl[2] = 0x20u;
  maxAcl[3] = uint8_t(ErhaiBtHciShim::kTxBufBytes & 0xffu);
  maxAcl[4] = uint8_t(ErhaiBtHciShim::kTxBufBytes >> 8);
  feedRx(maxAcl.data(), maxAcl.size());
  assert(shim.rxFramer.pos == 0u);

  const uint8_t badAcl[] = {0x02, 0x40, 0x20, 0xff, 0xff};
  const uint8_t leEnhV2Ev[] = {
      0x04, 0x3e, 0x1f, 0x29, 0x00, 0x55, 0x00, 0x00,
      0x00, 1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  feedRx(badAcl, sizeof(badAcl));
  feedRx(leEnhV2Ev, sizeof(leEnhV2Ev));
  assert(shim.isLeHandle(0x0055u));

  // Synchronous_Connection_Complete (0x2c) clears an LE handle if the numeric handle ID is reused by eSCO.
  const uint8_t syncConnEv[] = {
      0x04, 0x2c, 0x11, 0x00, 0x55, 0x00, 1, 2, 3, 4, 5, 6, 0x02, 0x01, 0x00, 0x3c, 0x00, 0x3c, 0x00, 0x00,
  };
  feedRx(syncConnEv, sizeof(syncConnEv));
  assert(!shim.isLeHandle(0x0055u));

  // 4. Disconnection Complete (0x05) removes LE handle 0x0040; HCI_Reset (0x0c03) clears remaining handles.
  const uint8_t discEv[] = {0x04, 0x05, 0x04, 0x00, 0x40, 0x00, 0x16};
  feedRx(discEv, sizeof(discEv));
  assert(!shim.isLeHandle(0x0040u));
  assert(shim.isLeHandle(0x0142u));
  txIn.push({0x02, 0x40, 0x20, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00});  // disconnected handle untouched
  txIn.push({0x01, 0x03, 0x0c, 0x00});                                // HCI_Reset clears all LE handles
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 6u);
  assert(toCtrl[4][2] == 0x20u);
  assert(shim.leHandleCount == 0u);
}

static void testConnectionSubratingIsNotOffered()
{
  ErhaiBtHciShim shim;
  shim.resetController();
  const uint8_t features[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
  };
  std::vector<uint8_t> host;
  shim.forwardRealRx(features, sizeof(features), [&](const uint8_t *p, size_t n) { host.insert(host.end(), p, p + n); return n; });
  std::vector<uint8_t> want(features, features + sizeof(features));
  want[11] = 0xdf;
  assert(host == want);
}

static void testLeEventMaskAndLinkReadySynthesis()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // 1. WCN7860 0x2003 features: DLE (feat0 & 0x20), 2M PHY (feat1 & 0x01), leFeatures[5] = 0x65 (PAwR bits 43..44 = 0).
  const uint8_t wcnLeFeatEv[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
      0x3f, 0x01, 0x00, 0x00, 0x00, 0x65, 0x00, 0x00,
  };
  shim.forwardRealRx(wcnLeFeatEv, sizeof(wcnLeFeatEv), [](const uint8_t *, size_t n) { return n; });
  assert(shim.hasLeFeatures && shim.leFeatures[5] == 0x65u);

  // macOS bluetoothd LE_Set_Event_Mask with bit 40 (params[5] & 0x01 = 0x01): bit 40 stripped, ready bits 0x40/0x08 added.
  Fifo txIn;
  txIn.push({0x01, 0x01, 0x20, 0x08, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00});
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0][4 + 5] & 0x01u) == 0u);
  assert((toCtrl[0][4 + 0] & 0x40u) != 0u);
  assert((toCtrl[0][4 + 1] & 0x08u) != 0u);
  assert(shim.leMaskPatched == 1u);

  // Controller with PAwR support (leFeatures[5] = 0x6d, bit 43 set) keeps bit 40 intact.
  const uint8_t pawrLeFeatEv[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
      0x3f, 0x01, 0x00, 0x00, 0x00, 0x6d, 0x00, 0x00,
  };
  shim.forwardRealRx(pawrLeFeatEv, sizeof(pawrLeFeatEv), [](const uint8_t *, size_t n) { return n; });
  txIn.push({0x01, 0x01, 0x20, 0x08, 0x5f, 0x08, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u && (toCtrl[1][4 + 5] & 0x01u) == 0x01u);

  // HCI_Reset clears learned local LE features; restore WCN7860 0x2003 features afterward.
  txIn.push({0x01, 0x03, 0x0c, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(!shim.hasLeFeatures);
  shim.forwardRealRx(wcnLeFeatEv, sizeof(wcnLeFeatEv), [](const uint8_t *, size_t n) { return n; });

  // 2. Passive BLE 5.0 peer (0x3e/0x04 with feat0=0x20, feat1=0x01) followed back-to-back by 0x02 ACL RX:
  //    forwardRealRx must break at the 0x3e/0x04 boundary so synthetic 0x3e/0x07 & 0x3e/0x0c drain FIRST.
  const uint8_t conn40[] = {
      0x04, 0x3e, 0x13, 0x01, 0x00, 0x40, 0x00, 0x00,
      0x00, 1, 2, 3, 4, 5, 6, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  shim.forwardRealRx(conn40, sizeof(conn40), [](const uint8_t *, size_t n) { return n; });

  std::vector<uint8_t> combined = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x40, 0x00,
      0x20, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // remote DLE + 2M PHY
      0x02, 0x40, 0x20, 0x07, 0x00, 0x03, 0x00, 0x04, 0x00, 0x02, 0x17, 0x00,
  };
  std::vector<uint8_t> streamOut;
  size_t off = 0;
  auto pushOut = [&](const uint8_t *p, size_t n) {
    streamOut.insert(streamOut.end(), p, p + n);
    return n;
  };
  off += shim.forwardRealRx(combined.data() + off, combined.size() - off, pushOut);
  assert(off == 15u);              // stopped cleanly right after 0x3e/0x04
  assert(shim.rxAvailable() == 23u);  // 14 B (0x3e/0x07) + 9 B (0x3e/0x0c) queued
  shim.drainRx(pushOut);
  assert(shim.rxAvailable() == 0u);
  off += shim.forwardRealRx(combined.data() + off, combined.size() - off, pushOut);
  assert(off == combined.size());
  // Order in streamOut: [0..15) 0x3e/0x04, [15..29) 0x3e/0x07, [29..38) 0x3e/0x0c, [38..50) 0x02 ACL RX.
  assert(streamOut.size() == 15u + 14u + 9u + 12u);
  assert(streamOut[15] == 0x04u && streamOut[16] == 0x3eu && streamOut[18] == 0x07u);
  assert(streamOut[29] == 0x04u && streamOut[30] == 0x3eu && streamOut[32] == 0x0cu);
  assert(streamOut[38] == 0x02u);

  // No duplicates when a second 0x3e/0x04 arrives for 0x0040, or when controller already sent 0x3e/0x07+0x0c before 0x3e/0x04.
  const uint8_t remFeat40[] = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x40, 0x00, 0x20, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  };
  shim.forwardRealRx(remFeat40, sizeof(remFeat40), pushOut);
  assert(shim.rxAvailable() == 0u);

  const uint8_t conn41[] = {
      0x04, 0x3e, 0x13, 0x01, 0x00, 0x41, 0x00, 0x00,
      0x00, 3, 2, 3, 4, 5, 6, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  const uint8_t realLen41[14] = {0x04, 0x3e, 0x0b, 0x07, 0x41, 0x00, 0xfb, 0x00, 0x48, 0x08, 0xfb, 0x00, 0x48, 0x08};
  const uint8_t realPhy41[9] = {0x04, 0x3e, 0x06, 0x0c, 0x00, 0x41, 0x00, 0x02, 0x02};
  const uint8_t remFeat41[] = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x41, 0x00, 0x20, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  };
  shim.forwardRealRx(conn41, sizeof(conn41), pushOut);
  shim.forwardRealRx(realLen41, sizeof(realLen41), pushOut);
  shim.forwardRealRx(realPhy41, sizeof(realPhy41), pushOut);
  shim.forwardRealRx(remFeat41, sizeof(remFeat41), pushOut);
  assert(shim.rxAvailable() == 0u);

  // BLE 4.0 peer (remote feat0=0x01, feat1=0x00) produces zero synthesized ready events.
  const uint8_t conn42[] = {
      0x04, 0x3e, 0x13, 0x01, 0x00, 0x42, 0x00, 0x00,
      0x00, 2, 2, 3, 4, 5, 6, 0x18, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00,
  };
  const uint8_t ble40Combined[] = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x42, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x02, 0x42, 0x20, 0x02, 0x00, 0xaa, 0xbb,
  };
  shim.forwardRealRx(conn42, sizeof(conn42), pushOut);
  size_t off42 = shim.forwardRealRx(ble40Combined, sizeof(ble40Combined), pushOut);
  assert(off42 == sizeof(ble40Combined) && shim.rxAvailable() == 0u);

  // VSC queued while a real RX frame is mid-flight stops forwardRealRx at the frame boundary.
  const uint8_t part1[] = {0x04, 0x0e, 0x04, 0x01};
  const uint8_t restAndNext[] = {0x03, 0x0c, 0x00, 0x04, 0x0f, 0x04, 0x00, 0x01, 0x01, 0x04};
  const uint8_t vscEv[] = {0x04, 0x0e, 0x04, 0x01, 0x01, 0xfc, 0x00};
  streamOut.clear();
  assert(shim.forwardRealRx(part1, sizeof(part1), pushOut) == sizeof(part1));
  assert(shim.rxFramer.pos == sizeof(part1));
  assert(shim.enqueueRx(vscEv, sizeof(vscEv)));
  const size_t stoppedAt = shim.forwardRealRx(restAndNext, sizeof(restAndNext), pushOut);
  assert(stoppedAt == 3u && shim.rxFramer.pos == 0u);
  shim.drainRx(pushOut);
  assert(shim.rxAvailable() == 0u);
  assert(shim.forwardRealRx(restAndNext + stoppedAt, sizeof(restAndNext) - stoppedAt, pushOut) ==
         sizeof(restAndNext) - stoppedAt);
  assert(streamOut.size() == 7u + sizeof(vscEv) + 7u);
  assert(streamOut[7] == 0x04u && streamOut[11] == 0x01u && streamOut[12] == 0xfcu);
}

static void testPlacementNewAndPassiveBle50()
{
  // Poison raw storage with 0xa5 before placement ::new to verify value-initialization clears
  // every member (including cumulative counters untouched by resetController()) without relying
  // on pre-zeroed memory, then verify passive BLE 5.0 0x3e/0x07 (DLE-only) and 0x3e/0x0c (2M PHY).
  alignas(ErhaiBtHciShim) uint8_t storage[sizeof(ErhaiBtHciShim)];
  std::memset(storage, 0xa5, sizeof(storage));
  ErhaiBtHciShim *shim = ::new (static_cast<void *>(storage)) ErhaiBtHciShim();

  assert(!shim->txPending() && shim->rxAvailable() == 0u);
  assert(shim->rxFramer.pos == 0u && shim->rxFramer.total == 0u);
  assert(!shim->sawLeMaskThisFrame && !shim->hasRandomAddress && !shim->hasLeFeatures);
  assert(shim->scoMtu == 0u && shim->advSetRandomMask == 0u && shim->leHandleCount == 0u);
  assert(shim->leMaskCount == 0u && shim->leMaskPatched == 0u && shim->vscCount == 0u && shim->leAclPbFixed == 0u);
  shim->resetController();

  const uint8_t wcnLeFeatEv[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
      0x3f, 0x01, 0x00, 0x00, 0x00, 0x65, 0x00, 0x00,
  };
  shim->forwardRealRx(wcnLeFeatEv, sizeof(wcnLeFeatEv), [](const uint8_t *, size_t n) { return n; });

  // Passive BLE 5.0 peer with DLE=1, 2M PHY=0 (e.g. BLE HID keyboard): emits only 0x3e/0x07 (14 B).
  const uint8_t enhConn02[] = {
      0x04, 0x3e, 0x1f, 0x0a, 0x00, 0x02, 0x00, 0x00,
      0x00, 1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0c, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00,
  };
  const uint8_t remFeat02[] = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x02, 0x00,
      0x7d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  };
  const std::vector<uint8_t> expDle02 = {
      0x04, 0x3e, 0x0b, 0x07, 0x02, 0x00, 0x1b, 0x00, 0x48, 0x01, 0x1b, 0x00, 0x48, 0x01,
  };
  std::vector<uint8_t> out;
  auto pushOut = [&](const uint8_t *p, size_t n) {
    out.insert(out.end(), p, p + n);
    return n;
  };
  shim->forwardRealRx(enhConn02, sizeof(enhConn02), pushOut);
  assert(shim->isLeHandle(0x0002u));
  out.clear();
  assert(shim->forwardRealRx(remFeat02, sizeof(remFeat02), pushOut) == sizeof(remFeat02));
  assert(shim->rxAvailable() == expDle02.size());
  shim->drainRx(pushOut);
  assert(out.size() == sizeof(remFeat02) + expDle02.size());
  assert(std::vector<uint8_t>(out.begin() + sizeof(remFeat02), out.end()) == expDle02);

  // Passive BLE 5.0 peer with DLE=1 and 2M PHY=1: emits both 0x3e/0x07 (14 B) and 0x3e/0x0c (9 B).
  const uint8_t enhConn03[] = {
      0x04, 0x3e, 0x1f, 0x0a, 0x00, 0x03, 0x00, 0x00,
      0x00, 2, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0c, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00,
  };
  const uint8_t remFeat03[] = {
      0x04, 0x3e, 0x0c, 0x04, 0x00, 0x03, 0x00,
      0x7d, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  };
  const std::vector<uint8_t> expDle03 = {
      0x04, 0x3e, 0x0b, 0x07, 0x03, 0x00, 0x1b, 0x00, 0x48, 0x01, 0x1b, 0x00, 0x48, 0x01,
  };
  const std::vector<uint8_t> expPhy03 = {
      0x04, 0x3e, 0x06, 0x0c, 0x00, 0x03, 0x00, 0x01, 0x01,
  };
  shim->forwardRealRx(enhConn03, sizeof(enhConn03), pushOut);
  assert(shim->isLeHandle(0x0003u));
  out.clear();
  assert(shim->forwardRealRx(remFeat03, sizeof(remFeat03), pushOut) == sizeof(remFeat03));
  assert(shim->rxAvailable() == expDle03.size() + expPhy03.size());
  shim->drainRx(pushOut);
  assert(out.size() == sizeof(remFeat03) + expDle03.size() + expPhy03.size());
  assert(std::vector<uint8_t>(out.begin() + sizeof(remFeat03),
                              out.begin() + sizeof(remFeat03) + expDle03.size()) == expDle03);
  assert(std::vector<uint8_t>(out.begin() + sizeof(remFeat03) + expDle03.size(), out.end()) == expPhy03);

  shim->~ErhaiBtHciShim();
}

static void testDirectScanCompletion()
{
  ErhaiBtHciShim shim;
  Fifo in;
  std::vector<std::vector<uint8_t>> tx;
  std::vector<uint8_t> rx;
  auto send = [&] {
    tx.clear();
    drainAllTx(shim, in, tx, rx);
  };
  auto reply = [&](std::vector<uint8_t> event) {
    rx.clear();
    for (auto b : event)
      assert(shim.forwardRealRx(&b, 1, [&](const uint8_t *p, size_t n) {
        rx.insert(rx.end(), p, p + n);
        return n;
      }) == 1);
    assert(rx == event);
  };
  const std::initializer_list<uint8_t> start = {1, 0x42, 0x20, 6, 1, 0, 0, 0, 0, 0};
  const std::initializer_list<uint8_t> stop = {1, 0x42, 0x20, 6, 0, 0, 0, 0, 0, 0};
  const std::vector<uint8_t> ok = {4, 0x0e, 4, 1, 0x42, 0x20, 0};
  for (bool extended : {false, true}) {
    shim.resetController();
    const uint8_t op = extended ? 0x42 : 0x0c;
    for (bool on : {true, false}) {
      for (uint8_t status : {0x0c, 0}) {
        if (extended) in.push(on ? start : stop);
        else in.push({1, op, 0x20, 2, uint8_t(on), 0});
        send();
        assert(tx.size() == 1 && shim.leScanActive != on);
        reply({4, 0x0e, 4, 1, 0x01, 0x0c, 0});
        assert(shim.leScanActive != on);
        reply({4, 0x0e, 4, 1, op, 0x20, status});
        assert(shim.leScanActive == (status ? !on : on));
      }
    }
  }

  // An unrelated frame can pass. The second scan and then SRS must use the preceding result.
  in.push(start);
  in.push({1, 1, 0x10, 0});
  in.push(stop);
  in.push({1, 0xd0, 0xfd, 11, 4, 1, 1, 0, 1, 1, 0, 0x60, 0, 0x30, 0});
  send();
  assert(tx.size() == 2 && tx[1][1] == 1 && !shim.hasTxWork(true));  // sleeps until the answer
  reply(ok);
  assert(shim.hasTxWork(true));
  send();
  assert(tx.size() == 1 && tx[0] == std::vector<uint8_t>(stop));
  reply({4, 0x0e, 4, 1, 0x42, 0x20, 0x0c});
  send();
  assert(tx.size() == 1 && tx[0] == std::vector<uint8_t>(stop));

  // A sent command survives close; an unsent one does not.
  shim.resetController();
  in.push(start);
  send();
  shim.resetSession();
  reply(ok);
  assert(shim.leScanActive);
  in.push(stop);
  assert(shim.pullFrame([&](uint8_t *dst, uint32_t n) { return in.take(dst, n); }) == 1);
  shim.resetSession();
  reply(ok);
  assert(shim.leScanActive);

  // A rejected scan can be held behind the advertising reply filter as the client closes.
  in.push(stop);
  std::vector<uint8_t> adv = {1, 0x36, 0x20, 25};
  adv.resize(4 + 25);
  in.push(adv.data(), adv.size());
  send();
  assert(tx.size() == 2);
  const uint8_t reject[] = {4, 0x0f, 4, 0x0c, 1, 0x42, 0x20};
  assert(shim.forwardRealRx(reject, sizeof(reject), [](const uint8_t *, size_t) { return 1; }) == sizeof(reject));
  shim.resetSession();
  in.push(stop);
  send();
  assert(tx.size() == 1 && shim.leScanActive);
  reply(ok);
  in.push(start);
  send();
  assert(tx.size() == 1);
  shim.resetController();
  reply(ok);
  assert(!shim.leScanActive);
}

static void testSrsAtomicScanTranslation()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // Teach WCN7860 local LE features (including Extended Advertising bit 12 = feat[1] & 0x10).
  const uint8_t wcnFeat[15] = {
      0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
      0xff, 0xf9, 0x01, 0xff, 0xbe, 0x65, 0x00, 0x00,
  };
  shim.forwardRealRx(wcnFeat, sizeof(wcnFeat), [](const uint8_t *, size_t n) { return n; });

  // 1. 0x2001 LE_Set_Event_Mask with Advertising Report (bit 1) auto-enables Extended Adv Report (bit 12).
  Fifo txIn;
  txIn.push({0x01, 0x01, 0x20, 0x08, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00});
  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0][4 + 1] & 0x10u) == 0x10u);  // bit 12 enabled for 0x3e/0x0d
  assert((toCtrl[0][4 + 5] & 0x01u) == 0x00u);  // bit 40 stripped
  toCtrl.clear();

  // 2. Cold start SRS _SRS_LESetScanEnable (enable=1, fdup=1, passive=0, oat=1 [random, stripped since no rand addr],
  //    fpol=0, interval=0x01e0 (300ms), window=0x0030 (30ms)), followed by a queued HCI_NOP (held until scan finishes).
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x01, 0x01, 0x00, 0x01, 0x00, 0xe0, 0x01, 0x30, 0x00});
  txIn.push({0x01, 0x01, 0x10, 0x00});  // queued host command must wait while scanTrans != Idle
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  // Step 1: 0x2041 LE_Set_Extended_Scan_Parameters (oat stripped 1 -> 0, LE 1M PHY = 0x01)
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x41, 0x20, 0x08, 0x00, 0x00, 0x01, 0x00, 0xe0, 0x01, 0x30, 0x00}));
  assert(shim.txPending());
  toCtrl.clear();
  assert(txIn.pos < txIn.bytes.size() && !shim.hasTxWork(true));

  // Feed an interleaved unrelated Command Complete (0x0c01), an Extended Adv Report (0x3e/0x0d),
  // an ACL packet, AND the 0x2041 Command Complete — split 1 byte at a time with 1-byte deliver backpressure!
  const std::vector<uint8_t> rxBurst = {
      0x04, 0x0e, 0x04, 0x01, 0x01, 0x0c, 0x00,                          // unrelated CC (must pass through)
      0x04, 0x3e, 0x05, 0x0d, 0x01, 0x13, 0x00, 0x00,                    // ExtAdvReport (must pass through)
      0x02, 0x40, 0x20, 0x02, 0x00, 0xaa, 0xbb,                          // ACL RX (must pass through)
      0x04, 0x0e, 0x04, 0x01, 0x41, 0x20, 0x00,                          // 0x2041 CC (must be suppressed!)
  };
  std::vector<uint8_t> rxOut;
  size_t pos = 0;
  while (pos < rxBurst.size()) {
    const size_t took = shim.forwardRealRx(rxBurst.data() + pos, 1, [&](const uint8_t *p, size_t n) -> size_t {
      if (n == 0) return 0;
      rxOut.push_back(p[0]);
      return 1;  // 1-byte short write stress test
    });
    pos += took;
    // If flushScanHeld paused on short write, call again with remaining bytes
    if (took == 0) {
      (void)shim.forwardRealRx(rxBurst.data() + pos, rxBurst.size() - pos, [&](const uint8_t *p, size_t n) -> size_t {
        if (n == 0) return 0;
        rxOut.push_back(p[0]);
        return 1;
      });
    }
  }
  assert(rxOut.size() == 7u + 8u + 7u);  // all 3 unrelated packets intact, 0x2041 CC suppressed
  assert(std::memcmp(rxOut.data(), rxBurst.data(), rxOut.size()) == 0);
  assert(shim.rxAvailable() == 0u);  // not done yet; 0x2042 staged
  assert(txIn.pos < txIn.bytes.size() && shim.hasTxWork());

  // Step 2: pullFrame emits staged 0x2042 (enable=1, fdup=1), STILL holding queued 0x1001!
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00}));
  toCtrl.clear();
  assert(txIn.pos < txIn.bytes.size() && !shim.hasTxWork(true));

  // Feed 0x2042 Command Complete followed back-to-back by another ExtAdvReport
  const uint8_t cc2042AndAdv[] = {
      0x04, 0x0e, 0x04, 0x01, 0x42, 0x20, 0x00,
      0x04, 0x3e, 0x03, 0x0d, 0x01, 0x55,
  };
  rxOut.clear();
  const size_t c1 = shim.forwardRealRx(cc2042AndAdv, sizeof(cc2042AndAdv), [&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert(c1 == 7u);
  assert(rxOut.empty());
  assert(shim.leScanActive);
  assert(shim.rxAvailable() == 9u);
  shim.drainRx([&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x00, 0x04, 0x01}));
  assert(txIn.pos < txIn.bytes.size() && shim.hasTxWork(true));
  // Trailing ExtAdvReport passes cleanly afterward
  rxOut.clear();
  assert(shim.forwardRealRx(cc2042AndAdv + c1, sizeof(cc2042AndAdv) - c1, [&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  }) == 6u);
  assert(rxOut.size() == 6u && rxOut[3] == 0x0du);

  // Queued host 0x1001 now flows immediately!
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && (toCtrl[0] == std::vector<uint8_t>{0x01, 0x01, 0x10, 0x00}));
  toCtrl.clear();

  // 3. Dynamic reconfigure while leScanActive == true -> 3-step: 0x2042(0) -> 0x2041 -> 0x2042(1).
  txIn.push({0x01, 0x05, 0x20, 0x06, 0x11, 0x22, 0x33, 0x44, 0x55, 0xc6});  // set random addr
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x60, 0x00, 0x30, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u);
  assert((toCtrl[1] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));
  toCtrl.clear();

  const uint8_t cc2042Ok[7] = {0x04, 0x0e, 0x04, 0x01, 0x42, 0x20, 0x00};
  assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x41, 0x20, 0x08, 0x01, 0x00, 0x01, 0x01, 0x60, 0x00, 0x30, 0x00}));
  toCtrl.clear();

  // Simulate 0x2041 error (0x12) -> immediately aborts and returns SRS reply with status 0x12.
  const uint8_t cc2041Err[7] = {0x04, 0x0e, 0x04, 0x01, 0x41, 0x20, 0x12};
  assert(shim.forwardRealRx(cc2041Err, sizeof(cc2041Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x12, 0x04, 0x01}));
  assert(!shim.leScanActive && !shim.txPending());

  // 3b. Reconfigure while active when intermediate 0x2042(0) fails (0x0c) -> abort, keep leScanActive, do not stage 0x2041.
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x60, 0x00, 0x30, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  const uint8_t cc2041OkReconf[7] = {0x04, 0x0e, 0x04, 0x01, 0x41, 0x20, 0x00};
  assert(shim.forwardRealRx(cc2041OkReconf, sizeof(cc2041OkReconf), [](const uint8_t *, size_t n) { return n; }) == 7u);
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(shim.leScanActive);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) { rxOut.insert(rxOut.end(), p, p + n); return n; });
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x60, 0x00, 0x30, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0][1] == 0x42u);
  toCtrl.clear();
  const uint8_t cc2042Err[7] = {0x04, 0x0e, 0x04, 0x01, 0x42, 0x20, 0x0c};
  assert(shim.forwardRealRx(cc2042Err, sizeof(cc2042Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.empty());
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) { rxOut.insert(rxOut.end(), p, p + n); return n; });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x0c, 0x04, 0x01}));
  assert(shim.leScanActive && !shim.txPending());

  // 3c. Rejected standalone disable (enable=0) keeps leScanActive true.
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2042Err, sizeof(cc2042Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) { rxOut.insert(rxOut.end(), p, p + n); return n; });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x0c, 0x04, 0x01}));
  assert(shim.leScanActive && !shim.txPending());

  // 4. Stop scan (enable=0) -> single 0x2042(0) -> SRS reply status 0x00.
  txIn.push({0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));
  assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x00, 0x04, 0x01}));
  assert(!shim.leScanActive && !shim.txPending());

  // 5. SRS _SRS_LESetScanEnableWithParametersMultiCore (0xfdd0 sub 0x04 0x39, 38 B start + 32 B stop).
  toCtrl.clear();
  std::vector<uint8_t> mcStart(4 + 38, 0x00);
  mcStart[0] = 0x01u; mcStart[1] = 0xd0u; mcStart[2] = 0xfdu; mcStart[3] = 38u;
  mcStart[4 + 0] = 0x04u; mcStart[4 + 1] = 0x39u; mcStart[4 + 2] = 0x02u;
  mcStart[4 + 3] = 0x01u;   // filter_dup = 1
  mcStart[4 + 9] = 0x01u;   // core 0 enabled
  mcStart[4 + 13] = 0x02u;  // priority = 2
  mcStart[4 + 16] = 0x01u;  // own_addr_type = 1 (random addr set above)
  mcStart[4 + 17] = 0x00u;  // filter_policy = 0
  mcStart[4 + 18] = 0x01u;  // scanning_phys = 1M
  mcStart[4 + 20] = 0x01u;  // scan_type = active
  mcStart[4 + 21] = 0xe0u; mcStart[4 + 22] = 0x01u;  // interval = 0x01e0 (300ms)
  mcStart[4 + 23] = 0x30u; mcStart[4 + 24] = 0x00u;  // window = 0x0030 (30ms)
  txIn.push(mcStart.data(), mcStart.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x41, 0x20, 0x08, 0x01, 0x00, 0x01, 0x01, 0xe0, 0x01, 0x30, 0x00}));
  toCtrl.clear();

  const uint8_t cc2041Ok[7] = {0x04, 0x0e, 0x04, 0x01, 0x41, 0x20, 0x00};
  assert(shim.forwardRealRx(cc2041Ok, sizeof(cc2041Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00}));
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x00, 0x04, 0x39}));
  assert(shim.leScanActive && !shim.txPending());

  // MultiCore stop (32 B, core0_en=0) -> single 0x2042(0) -> reply echoing 04 39.
  std::vector<uint8_t> mcStop(4 + 32, 0x00);
  mcStop[0] = 0x01u; mcStop[1] = 0xd0u; mcStop[2] = 0xfdu; mcStop[3] = 32u;
  mcStop[4 + 0] = 0x04u; mcStop[4 + 1] = 0x39u; mcStop[4 + 2] = 0x02u;
  txIn.push(mcStop.data(), mcStop.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));
  assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
  rxOut.clear();
  shim.drainRx([&](const uint8_t *p, size_t n) {
    rxOut.insert(rxOut.end(), p, p + n);
    return n;
  });
  assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x06, 0x01, 0xd0, 0xfd, 0x00, 0x04, 0x39}));
  assert(!shim.leScanActive && !shim.txPending());

  // 6. _BCM_OlympicLESetScanEnable (0xfe29) -> one 0x2042, which leaves the parameters as 0x2041 set them -> its own reply.
  for (const bool on : {true, false}) {
    toCtrl.clear();
    txIn.push({0x01, 0x29, 0xfe, 0x09, uint8_t(on ? 0x43 : 0x00), 0x02, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00});
    drainAllTx(shim, txIn, toCtrl, toHost);
    assert(toCtrl.size() == 1u);
    assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x42, 0x20, 0x06, on, on, 0x00, 0x00, 0x00, 0x00}));
    assert(shim.forwardRealRx(cc2042Ok, sizeof(cc2042Ok), [](const uint8_t *, size_t n) { return n; }) == 7u);
    rxOut.clear();
    shim.drainRx([&](const uint8_t *p, size_t n) {
      rxOut.insert(rxOut.end(), p, p + n);
      return n;
    });
    assert((rxOut == std::vector<uint8_t>{0x04, 0x0e, 0x04, 0x01, 0x29, 0xfe, 0x00}));
    assert(shim.leScanActive == on && !shim.txPending());
  }
}

static void testExtAdvSetRandDeferredReplay()
{
  ErhaiBtHciShim shim;
  shim.resetController();

  // Exact Apple bluetoothd boot sequence: pre-program random addresses for handles 0, 7, 2, 5
  // via 0x2035 BEFORE any 0x207f (v2) creates the advertising sets, then create handle 2 with
  // 0x207f (27 B, own_addr_type=0x01), followed by queued 0x2037 and 0x2039.
  Fifo txIn;
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x00, 0xc2, 0x11, 0x22, 0x33, 0x44, 0x01});
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x02, 0xc2, 0x11, 0x22, 0x33, 0x44, 0x02});
  std::vector<uint8_t> v2Set2 = {0x01, 0x7f, 0x20, 0x1b};
  v2Set2.resize(4 + 27, 0x00);
  v2Set2[4 + 0] = 0x02;   // handle 2
  v2Set2[4 + 10] = 0x01;  // own_addr_type = random
  txIn.push(v2Set2.data(), v2Set2.size());
  txIn.push({0x01, 0x39, 0x20, 0x06, 0x01, 0x01, 0x02, 0x00, 0x00, 0x00});  // queued 0x2039 must wait!

  std::vector<std::vector<uint8_t>> toCtrl;
  std::vector<uint8_t> toHost;
  drainAllTx(shim, txIn, toCtrl, toHost);
  // Both 0x2035 pre-sets answered locally; only 0x207f forwarded; 0x2039 held while advRandTrans != Idle.
  assert(toHost.size() == 14u);
  assert(toCtrl.size() == 1u && toCtrl[0] == v2Set2);
  assert(shim.txPending());
  toHost.clear();
  toCtrl.clear();
  assert(txIn.pos < txIn.bytes.size() && !shim.hasTxWork(true));

  // Interleaved ExtAdvReport + 0x207f Command Complete (Selected_Tx_Power=0x04), 1 byte at a time
  // with 1-byte backpressure.
  const std::vector<uint8_t> rx1 = {
      0x04, 0x3e, 0x04, 0x0d, 0x01, 0x13, 0x00,        // interleaved ExtAdvReport
      0x04, 0x0e, 0x05, 0x01, 0x7f, 0x20, 0x00, 0x04,  // 0x207f CC (held!)
  };
  for (size_t pos = 0; pos < rx1.size();) {
    const size_t took = shim.forwardRealRx(rx1.data() + pos, 1, [&](const uint8_t *p, size_t n) -> size_t {
      if (!n) return 0;
      toHost.push_back(p[0]);
      return 1;
    });
    pos += took;
    if (!took) {
      (void)shim.forwardRealRx(rx1.data() + pos, rx1.size() - pos, [&](const uint8_t *p, size_t n) -> size_t {
        if (!n) return 0;
        toHost.push_back(p[0]);
        return 1;
      });
    }
  }
  assert(toHost.size() == 7u && toHost[1] == 0x3eu);
  assert(shim.hasReadyWork());  // synthetic 0x2035 is staged and MUST keep BT worker awake!
  assert(shim.advRandReplayed == 1u);
  toHost.clear();

  // Next TX drain emits replayed 0x2035 for handle 2 (still holding queued 0x2039!).
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  assert((toCtrl[0] == std::vector<uint8_t>{0x01, 0x35, 0x20, 0x07, 0x02, 0xc2, 0x11, 0x22, 0x33, 0x44, 0x02}));
  toCtrl.clear();
  assert(txIn.pos < txIn.bytes.size() && !shim.hasTxWork(true));

  // Controller completes 0x2035 (ncmd=3) -> shim releases original 0x207f reply with ncmd=3 and tx_power=0x04.
  const uint8_t cc2035[7] = {0x04, 0x0e, 0x04, 0x03, 0x35, 0x20, 0x00};
  assert(shim.forwardRealRx(cc2035, sizeof(cc2035), [&](const uint8_t *p, size_t n) -> size_t {
    if (!n) return 0;
    toHost.push_back(p[0]);
    return 1;  // backpressure flushAdvRandHeld
  }) == 7u);
  assert(shim.hasReadyWork());
  while (shim.hasReadyWork()) {
    (void)shim.drainHeldRx([&](const uint8_t *p, size_t n) -> size_t {
      if (!n) return 0;
      toHost.push_back(p[0]);
      return 1;
    });
  }
  assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x05, 0x03, 0x7f, 0x20, 0x00, 0x04}));
  toHost.clear();
  assert(txIn.pos < txIn.bytes.size() && shim.hasTxWork(true));

  // Queued 0x2039 now flows cleanly, and subsequent 0x2035 rotation on created handle 2 forwards directly!
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x5f});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toHost.empty());
  assert(toCtrl.size() == 2u);
  assert(toCtrl[0][1] == 0x39u && toCtrl[0][2] == 0x20u);
  assert((toCtrl[1] == std::vector<uint8_t>{0x01, 0x35, 0x20, 0x07, 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x5f}));
  toCtrl.clear();

  // Error path 1: 8-byte 0x207f error CC (status 0x12) -> no replay, error flushed directly to host.
  std::vector<uint8_t> v2Set0 = v2Set2;
  v2Set0[4 + 0] = 0x00;
  txIn.push(v2Set0.data(), v2Set0.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  toCtrl.clear();
  const uint8_t cc207fErr[8] = {0x04, 0x0e, 0x05, 0x01, 0x7f, 0x20, 0x12, 0x00};
  assert(shim.forwardRealRx(cc207fErr, sizeof(cc207fErr), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 8u);
  assert((toHost == std::vector<uint8_t>(cc207fErr, cc207fErr + 8)));
  assert(shim.advRandReplayed == 1u);
  assert(!shim.txPending());
  toHost.clear();

  // Error path 2: 7-byte Unknown HCI Command CC (plen=4, status=0x01) for 0x207f must not deadlock TX.
  txIn.push(v2Set0.data(), v2Set0.size());
  txIn.push({0x01, 0x03, 0x0c, 0x00});  // queued HCI_Reset must unblock after 7-byte error CC
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0] == v2Set0);
  toCtrl.clear();
  const uint8_t cc207fShortErr[7] = {0x04, 0x0e, 0x04, 0x01, 0x7f, 0x20, 0x01};
  assert(shim.forwardRealRx(cc207fShortErr, sizeof(cc207fShortErr), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 7u);
  assert((toHost == std::vector<uint8_t>(cc207fShortErr, cc207fShortErr + 7)));
  assert(!shim.txPending());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && (toCtrl[0] == std::vector<uint8_t>{0x01, 0x03, 0x0c, 0x00}));
  toCtrl.clear();
  toHost.clear();

  // Error path 3: failed replayed 0x2035 CC must propagate error status in 0x2036 CC and not set applied mask.
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x03, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66});
  std::vector<uint8_t> v1Set3(4 + 25, 0x00);
  v1Set3[0] = 0x01; v1Set3[1] = 0x36; v1Set3[2] = 0x20; v1Set3[3] = 25;
  v1Set3[4 + 0] = 0x03; v1Set3[4 + 10] = 0x01;
  txIn.push(v1Set3.data(), v1Set3.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0] == v1Set3);
  toCtrl.clear();
  toHost.clear();
  const uint8_t cc2036Ok[8] = {0x04, 0x0e, 0x05, 0x01, 0x36, 0x20, 0x00, 0x02};
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 8u);
  assert(toHost.empty() && shim.hasTxWork());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0][1] == 0x35u && toCtrl[0][4] == 0x03u);
  toCtrl.clear();
  const uint8_t cc2035Fail[7] = {0x04, 0x0e, 0x04, 0x02, 0x35, 0x20, 0x12};
  assert(shim.forwardRealRx(cc2035Fail, sizeof(cc2035Fail), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 7u);
  assert((toHost == std::vector<uint8_t>{0x04, 0x0e, 0x05, 0x02, 0x36, 0x20, 0x12, 0x02}));
  assert((shim.advSetRandAppliedMask & (1u << 3)) == 0u);
  toHost.clear();

  // Failed 0x203c (0x0c Command Disallowed) keeps set 3 created; succeeded 0x203c clears it.
  txIn.push({0x01, 0x3c, 0x20, 0x01, 0x03});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  toCtrl.clear();
  const uint8_t cc203cFail[7] = {0x04, 0x0e, 0x04, 0x01, 0x3c, 0x20, 0x0c};
  assert(shim.forwardRealRx(cc203cFail, sizeof(cc203cFail), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert((shim.advSetCreatedMask & (1u << 3)) != 0u);
  txIn.push({0x01, 0x3c, 0x20, 0x01, 0x03});
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  const uint8_t cc203cOk[7] = {0x04, 0x0e, 0x04, 0x01, 0x3c, 0x20, 0x00};
  assert(shim.forwardRealRx(cc203cOk, sizeof(cc203cOk), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert((shim.advSetCreatedMask & (1u << 3)) == 0u);

  // Spec-compliant 0x2036 with only 0x2005 (no prior 0x2035 for handle 4) must not trigger unsolicited replay.
  txIn.push({0x01, 0x05, 0x20, 0x06, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xc0});
  std::vector<uint8_t> v1Set4 = v1Set3;
  v1Set4[4 + 0] = 0x04;
  txIn.push(v1Set4.data(), v1Set4.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u);
  toCtrl.clear();
  const uint64_t replaysBefore = shim.advRandReplayed;
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == 8u);
  assert(shim.advRandReplayed == replaysBefore);
  assert(toHost.size() == 8u && !shim.txPending());
  toHost.clear();

  // resetSession() mid-hold must advance rxFramer so the remainder of the interrupted packet stays framed.
  txIn.push(v1Set4.data(), v1Set4.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  // Feed first 4 bytes of an 8-byte CC into advRandHold, then close session (resetSession).
  assert(shim.forwardRealRx(cc2036Ok, 4u, [](const uint8_t *, size_t n) { return n; }) == 4u);
  shim.resetSession();
  assert(shim.rxFramer.pos == 4u && shim.rxFramer.total == 8u);
  // Remaining 4 bytes of interrupted CC + fresh valid 7-byte CC must stay framed cleanly.
  uint8_t tailAndNext[11] = {
      cc2036Ok[4], cc2036Ok[5], cc2036Ok[6], cc2036Ok[7],
      0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00,
  };
  assert(shim.forwardRealRx(tailAndNext, sizeof(tailAndNext), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == sizeof(tailAndNext));
  assert(shim.rxFramer.pos == 0u);
  toHost.clear();

  // Command Status (0x04 0x0f) for awaited AdvRandTrans (0x2036) or ScanTrans (0x2041) must clear
  // transaction state instead of wedging TX, and failed 0x2035 on a created set must not mutate masks.
  std::vector<uint8_t> v1Set5 = v1Set3;
  v1Set5[4 + 0] = 0x05;
  txIn.push(v1Set5.data(), v1Set5.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && shim.txPending());
  toCtrl.clear();
  const uint8_t cs2036Err[7] = {0x04, 0x0f, 0x04, 0x01, 0x01, 0x36, 0x20};
  assert(shim.forwardRealRx(cs2036Err, sizeof(cs2036Err), [&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  }) == sizeof(cs2036Err));
  assert(!shim.txPending() && toHost.size() == sizeof(cs2036Err));
  toHost.clear();

  // Created set 5: failed 0x2035 must not set advSetRandomMask / advSetRandCachedMask / advSetRandAppliedMask.
  txIn.push(v1Set5.data(), v1Set5.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [](const uint8_t *, size_t n) { return n; }) == 8u);
  assert((shim.advSetCreatedMask & (1u << 5)) != 0u);
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x05, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xc5});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u);
  toCtrl.clear();
  const uint8_t cc2035Err[7] = {0x04, 0x0e, 0x04, 0x01, 0x35, 0x20, 0x12};
  assert(shim.forwardRealRx(cc2035Err, sizeof(cc2035Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert((shim.advSetRandomMask & (uint64_t(1) << 5)) == 0u);
  assert((shim.advSetRandCachedMask & (1u << 5)) == 0u);
  assert((shim.advSetRandAppliedMask & (1u << 5)) == 0u);

  // Command Status (0x04 0x0f) for awaited ScanTrans (0x2041) must complete SRS scan with error status.
  const uint8_t srsScan[15] = {0x01, 0xd0, 0xfd, 0x0b, 0x04, 0x01, 0x01, 0x01, 0x01, 0x00,
                               0x00, 0x20, 0x00, 0x10, 0x00};
  txIn.push(srsScan, sizeof(srsScan));
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 1u && toCtrl[0][1] == 0x41u && toCtrl[0][2] == 0x20u);
  toCtrl.clear();
  const uint8_t cs2041Err[7] = {0x04, 0x0f, 0x04, 0x0c, 0x01, 0x41, 0x20};
  assert(shim.forwardRealRx(cs2041Err, sizeof(cs2041Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(!shim.txPending());
  shim.drainRx([&](const uint8_t *p, size_t n) {
    toHost.insert(toHost.end(), p, p + n);
    return n;
  });
  assert(toHost.size() == 9u && toHost[4] == 0xd0u && toHost[5] == 0xfdu && toHost[6] == 0x0cu);
  toHost.clear();

  // Pipelined 0x2035 / 0x203c on created sets (FIFO order) and Command Status (0x0f) rejection.
  std::vector<uint8_t> v1Set6 = v1Set3;
  v1Set6[4 + 0] = 0x06;
  txIn.push(v1Set6.data(), v1Set6.size());
  drainAllTx(shim, txIn, toCtrl, toHost);
  toCtrl.clear();
  assert(shim.forwardRealRx(cc2036Ok, sizeof(cc2036Ok), [](const uint8_t *, size_t n) { return n; }) == 8u);
  assert((shim.advSetCreatedMask & (1u << 5)) != 0u && (shim.advSetCreatedMask & (1u << 6)) != 0u);

  // Pipeline two 0x2035 commands (set 5 then set 6); first succeeds, second fails with Command Status 0x0f.
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x05, 0xc2, 0x00, 0x00, 0x00, 0x05, 0x55});
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x06, 0xc2, 0x00, 0x00, 0x00, 0x06, 0x66});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u);
  toCtrl.clear();
  const uint8_t cc2035Ok2[7] = {0x04, 0x0e, 0x04, 0x02, 0x35, 0x20, 0x00};
  const uint8_t cs2035Err[7] = {0x04, 0x0f, 0x04, 0x12, 0x02, 0x35, 0x20};
  assert(shim.forwardRealRx(cc2035Ok2, sizeof(cc2035Ok2), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(shim.forwardRealRx(cs2035Err, sizeof(cs2035Err), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert((shim.advSetRandAppliedMask & (1u << 5)) != 0u && shim.advSetRandAddr[5][5] == 0x55u);
  assert((shim.advSetRandAppliedMask & (1u << 6)) == 0u && (shim.advSetRandCachedMask & (1u << 6)) == 0u);
  assert(shim.pendingSetRandCount == 0u);

  // Pipelined out-of-range 0x2035(h=20) + created 0x2035(h=5): h=20 pushes a sentinel slot without
  // mutating advSetRandomMask, so its 0x42 CC pops only the sentinel and h=5 commits cleanly on status=0.
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x14, 0xc2, 0xaa, 0xbb, 0xcc, 0xdd, 0xee});
  txIn.push({0x01, 0x35, 0x20, 0x07, 0x05, 0xc2, 0x00, 0x00, 0x00, 0x05, 0x77});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u && shim.pendingSetRandCount == 2u);
  assert((shim.advSetRandomMask & (uint64_t(1) << 20)) == 0u);
  toCtrl.clear();
  const uint8_t cc2035Unknown[7] = {0x04, 0x0e, 0x04, 0x01, 0x35, 0x20, 0x42};
  assert(shim.forwardRealRx(cc2035Unknown, sizeof(cc2035Unknown), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(shim.pendingSetRandCount == 1u && (shim.advSetRandomMask & (uint64_t(1) << 20)) == 0u);
  assert(shim.forwardRealRx(cc2035Ok2, sizeof(cc2035Ok2), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(shim.pendingSetRandCount == 0u && shim.advSetRandAddr[5][5] == 0x77u);
  assert((shim.advSetRandAppliedMask & (1u << 5)) != 0u);

  // Pipeline two 0x203c removals (set 5 then set 6); first fails via Command Status 0x0f, second succeeds via CC.
  txIn.push({0x01, 0x3c, 0x20, 0x01, 0x05});
  txIn.push({0x01, 0x3c, 0x20, 0x01, 0x06});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(toCtrl.size() == 2u);
  toCtrl.clear();
  const uint8_t cs203cErr[7] = {0x04, 0x0f, 0x04, 0x0c, 0x02, 0x3c, 0x20};
  assert(shim.forwardRealRx(cs203cErr, sizeof(cs203cErr), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert(shim.forwardRealRx(cc203cOk, sizeof(cc203cOk), [](const uint8_t *, size_t n) { return n; }) == 7u);
  assert((shim.advSetCreatedMask & (1u << 5)) != 0u);
  assert((shim.advSetCreatedMask & (1u << 6)) == 0u);
  assert(shim.pendingRemoveCount == 0u);

  // resetSession() preserves controller-side leScanActive (only HCI Reset 0x0c03 clears it).
  shim.leScanActive = true;
  shim.resetSession();
  assert(shim.leScanActive);
  txIn.push({0x01, 0x03, 0x0c, 0x00});
  drainAllTx(shim, txIn, toCtrl, toHost);
  assert(!shim.leScanActive);
  toCtrl.clear();
}

}  // namespace

int main()
{
  testVscAndRxFramerAcrossSessions();
  testLeOwnAddressSanitization();
  testLeRandomAddressCompletion();
  testOversizedUnknownDropAndA2dpReassembly();
  testHfpScoVscRoutingAndFraming();
  testVoiceLinkCommands();
  testLeAclPacketBoundarySanitization();
  testConnectionSubratingIsNotOffered();
  testLeEventMaskAndLinkReadySynthesis();
  testPlacementNewAndPassiveBle50();
  testDirectScanCompletion();
  testSrsAtomicScanTranslation();
  testExtAdvSetRandDeferredReplay();
  std::puts("hci_shim: Broadcom VSCs, SRS atomic scan translation, deferred ExtAdv rand-addr replay, continuous RX framer, LE address/mask/PB sanitization, ready events, HFP/SCO routing, oversized drop and A2DP MTU PASS");
  return 0;
}
