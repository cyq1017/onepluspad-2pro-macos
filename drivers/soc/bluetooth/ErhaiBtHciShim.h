// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/breezeczz/UniXNU-caihong commit 53670d214535f8a69907c4aef3f140197b7024f6
// (package/PadBluetoothHciShim.inc).
// Copyright (c) 2026 breezeczz and yzddmr6.
//
// Kernel H4 compatibility shim between stock unmodified macOS 27.3 BlueTool / bluetoothd
// (transport-encoding = 3, POSIX UART /dev/cu.BLTH) and the Qualcomm WCN7860 controller:
//   - Complete H4 TX frame reassembly up to 2064 bytes so partial client writes on close
//     never reach WCN7860, full-MTU A2DP L2CAP/ACL frames stay intact, and unknown H4
//     indicators or oversized frames are drained and dropped without losing frame sync.
//   - Local Command Complete replies for Broadcom/Apple/SRS vendor commands (OGF 0x3f:
//     0xfc79/0xfc5a identify BCM4388C2 0xb8, 0xfdd0 sub (0x01, 0x17) returns 0x79b8 (matching BCM4388C2 0xb8 / SRS_7932),
//     0xfc01/0xfc1a acknowledge BD_ADDR, 0xfc1c/0xfc1e/0xfc7e/0xfd02 acknowledge Broadcom SCO/PCM/WBS
//     setup so HFP proceeds to standard HCI SCO, 0xfdd0 sub 0x04 and 0xfe29 become standard scan
//     commands, remaining 0xfc00..0xffff return Unknown HCI Command 0x01 and the first two
//     parameters) and Default Erroneous Data Reporting
//     (0x0c5a -> 0x00 disabled, 0x0c5b -> 0x00 success).
//   - Standard HCI sanitization: strips random Own_Address_Type bit 0 when no random address
//     has been programmed yet (Bluetooth Core Spec Vol 4 Part E 7.8.10/7.8.53/7.8.64; Linux
//     include/net/bluetooth/hci.h) and clamps LE_Set_Scan_Enable booleans.
//   - Voice links: Setup/Accept_Synchronous_Connection (0x0428/0x0429) become the enhanced commands
//     (0x043d/0x043e), which name the codec and the HCI data path (enhanceScoCmd).
//   - Continuous H4 RX stream framer across client sessions: sets Read_Local_Supported_Commands
//     (0x1002) byte 18 bits 2..3 (Linux net/bluetooth/hci_sync.c commands[18] & 0x0c) for
//     0x0c5a/0x0c5b, learns Read_Buffer_Size (0x1005) SCO MTU and LE_Read_Local_Supported_Features
//     (0x2003) capability bits, filters unsupported LE_Set_Event_Mask (0x2001) bits such as BT 5.4
//     PAwR bit 40, tracks active LE handles to normalize LE ACL TX PB=0b10 -> 0b00, and completes
//     passive BLE 5.0 0x3e/0x07 & 0x3e/0x0c link-ready events after 0x3e/0x04.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace sm8750bt {

struct ErhaiBtHciShim {
  static constexpr size_t kTxBufBytes = 2064;
  static constexpr size_t kRxBufBytes = 1024;
  // H4 wire frame bound: 1-byte H4 indicator + 4-byte ACL/ISO header + 2064-byte payload (1 + H4Decoder::kMax).
  static constexpr size_t kMaxRxFrameBytes = 5u + kTxBufBytes;
  static constexpr size_t kMaxLeHandles = 32;
  // macOS 27.3 bluetoothd Broadcom/SRS vendor parser accepts 0xb8 (BCM_4388C2) in 0xfc79/0xfc5a/0xfdd0 replies.
  static constexpr uint8_t kBcm4388C2ChipId = 0xb8;

  uint8_t txBuf[kTxBufBytes] = {};
  size_t txHave = 0;
  size_t txNeed = 0;
  size_t txDiscard = 0;
  bool txReady = false;

  uint8_t rxBuf[kRxBufBytes] = {};
  size_t rxHead = 0;
  size_t rxLen = 0;

  struct RxFramer {
    uint8_t hdr[7] = {};
    uint8_t leMeta[16] = {};
    size_t pos = 0;
    size_t total = 0;
    bool patchCmdMask = false;
    bool watchBufSize = false;
    bool watchLeFeat = false;
    bool watchLeMeta = false;
    bool stopAfterFrame = false;
  } rxFramer;

  bool sawLeMaskThisFrame = false;
  bool hasRandomAddress = false;
  bool confirmedRandomAddress = false;
  uint16_t pendingRandomAddrCount = 0;  // QBT_TTY_FIFO_BYTES can hold more than 255 ten-byte commands.
  bool hasLeFeatures = false;
  uint8_t leFeatures[8] = {};
  uint8_t scoMtu = 0;
  static constexpr uint16_t kNoHandle = 0xffffu;
  uint16_t wbsHandle = kNoHandle;   // the ACL link whose voice link is to carry mSBC
  // WCN7860 BTFW.GANGES.2.0.0-00343 HCI_LE_Read_Number_of_Supported_Advertising_Sets (0x203b) reports <= 16 sets.
  static constexpr size_t kMaxAdvSets = 16;
  uint64_t advSetRandomMask = 0;
  uint8_t advSetRandAddr[kMaxAdvSets][6] = {};
  uint16_t advSetCreatedMask = 0;
  uint16_t advSetRandCachedMask = 0;
  uint16_t advSetRandAppliedMask = 0;
  // Bounded 1:1 in-flight command FIFOs sized to kMaxAdvSets (16) so every advertising set can pipeline one command.
  static constexpr size_t kPendingAdvQueueCap = kMaxAdvSets;
  struct PendingSetRand {
    uint8_t handle = 0xffu;
    uint8_t addr[6] = {};
  };
  PendingSetRand pendingSetRandQ[kPendingAdvQueueCap] = {};
  uint8_t pendingSetRandHead = 0;
  uint8_t pendingSetRandCount = 0;
  uint8_t pendingRemoveQ[kPendingAdvQueueCap] = {};
  uint8_t pendingRemoveHead = 0;
  uint8_t pendingRemoveCount = 0;
  enum class AdvRandTrans : uint8_t { Idle = 0, WaitParams, WaitSetRand };
  AdvRandTrans advRandTrans = AdvRandTrans::Idle;
  bool advRandNeedReplay = false;
  uint16_t advRandOp = 0;
  uint8_t advRandHandle = 0;
  uint8_t advRandHold[8] = {};
  size_t advRandHoldLen = 0;
  uint8_t advRandReply[8] = {};
  uint8_t advRandFlush[8] = {};
  size_t advRandFlushPos = 0;
  size_t advRandFlushLen = 0;
  uint64_t advRandReplayed = 0;
  uint16_t leHandles[kMaxLeHandles] = {};
  uint8_t leHandleReadySeen[kMaxLeHandles] = {};
  uint8_t leHandleCount = 0;
  uint64_t leMaskCount = 0;
  uint64_t leMaskPatched = 0;
  uint64_t lastLeMaskFrom = 0;
  uint64_t lastLeMaskTo = 0;
  uint64_t vscCount = 0;
  uint64_t leAclPbFixed = 0;
  uint64_t leReadySynth = 0;

  // Sequenced translation for SRS _SRS_LESetScanEnable (0xfdd0 sub 0x04 0x01) into standard
  // BT 5.0 Extended Scan commands (0x2041 + 0x2042) so WCN7860 never sees legacy scan commands
  // after Extended Advertising is active and respects Num_HCI_Command_Packets == 1.
  enum class ScanTrans : uint8_t { Idle = 0, WaitDisable, WaitParams, WaitFinalEnable };
  ScanTrans scanTrans = ScanTrans::Idle;
  bool leScanActive = false;
  uint16_t pendingScanOpcode = 0;  // a standard scan command on the wire, not a translated one
  bool scanHeld = false;           // the next scan command waits in txBuf for that one's answer
  bool pendingScanEnable = false;
  uint16_t scanReplyOpcode = 0xfdd0u;
  uint8_t scanReplySub2 = 0x01u;
  uint8_t scanTargetEnable = 0;
  uint8_t scanTargetFilterDup = 0;
  uint8_t scanParamsCmd[12] = {};
  uint8_t synthTxBuf[16] = {};
  size_t synthTxLen = 0;
  uint8_t scanHold[7] = {};
  size_t scanHoldLen = 0;
  uint8_t scanFlush[7] = {};
  size_t scanFlushPos = 0;
  size_t scanFlushLen = 0;
  uint64_t scanTranslated = 0;

  // Discards client-scoped TX partial state and queued synthetic replies on /dev/cu.BLTH close
  // while keeping rxFramer synchronized with the controller's continuous UART byte stream.
  void resetSession()
  {
    // Advance rxFramer across any controller bytes already pulled from gStream into hold/flush buffers
    // so H4 packet boundaries stay aligned across the next client session. Either flush buffer can
    // contain a complete Command Status rejecting a forwarded command.
    for (size_t i = advRandFlushPos; i < advRandFlushLen; ++i) (void)filterRxByte(rxFramer, advRandFlush[i], this);
    for (size_t i = 0; i < advRandHoldLen; ++i) (void)filterRxByte(rxFramer, advRandHold[i]);
    for (size_t i = scanFlushPos; i < scanFlushLen; ++i) (void)filterRxByte(rxFramer, scanFlush[i], this);
    for (size_t i = 0; i < scanHoldLen; ++i) (void)filterRxByte(rxFramer, scanHold[i]);
    txHave = 0;
    txNeed = 0;
    txDiscard = 0;
    txReady = false;
    rxHead = 0;
    rxLen = 0;
    scanTrans = ScanTrans::Idle;
    synthTxLen = 0;
    scanHoldLen = 0;
    scanFlushPos = 0;
    scanFlushLen = 0;
    advRandTrans = AdvRandTrans::Idle;
    advRandNeedReplay = false;
    advRandHoldLen = 0;
    advRandFlushPos = 0;
    advRandFlushLen = 0;
    pendingSetRandHead = 0;
    pendingSetRandCount = 0;
    pendingRemoveHead = 0;
    pendingRemoveCount = 0;
  }

  void resetControllerState()
  {
    hasRandomAddress = false;
    confirmedRandomAddress = false;
    pendingRandomAddrCount = 0;
    hasLeFeatures = false;
    for (size_t i = 0; i < sizeof(leFeatures); ++i) leFeatures[i] = 0;
    scoMtu = 0;
    wbsHandle = kNoHandle;
    advSetRandomMask = 0;
    advSetCreatedMask = 0;
    advSetRandCachedMask = 0;
    advSetRandAppliedMask = 0;
    pendingSetRandHead = 0;
    pendingSetRandCount = 0;
    pendingRemoveHead = 0;
    pendingRemoveCount = 0;
    for (size_t h = 0; h < kMaxAdvSets; ++h)
      for (size_t i = 0; i < 6; ++i) advSetRandAddr[h][i] = 0;
    advRandTrans = AdvRandTrans::Idle;
    advRandNeedReplay = false;
    advRandHoldLen = 0;
    advRandFlushPos = 0;
    advRandFlushLen = 0;
    leHandleCount = 0;
    scanTrans = ScanTrans::Idle;
    leScanActive = false;
    pendingScanOpcode = 0;
    synthTxLen = 0;
    scanHoldLen = 0;
    scanFlushPos = 0;
    scanFlushLen = 0;
  }

  void resetController()
  {
    resetSession();
    rxFramer = RxFramer{};
    resetControllerState();
  }

  int findLeHandle(uint16_t handle) const
  {
    handle &= 0x0fffu;
    for (uint8_t i = 0; i < leHandleCount; ++i)
      if (leHandles[i] == handle) return int(i);
    return -1;
  }

  void addLeHandle(uint16_t handle)
  {
    handle &= 0x0fffu;
    const int idx = findLeHandle(handle);
    if (idx >= 0) {
      leHandleReadySeen[idx] = 0;
      return;
    }
    if (leHandleCount < kMaxLeHandles) {
      leHandles[leHandleCount] = handle;
      leHandleReadySeen[leHandleCount] = 0;
      ++leHandleCount;
    }
  }

  void markLeReadySeen(uint16_t handle, uint8_t bit)
  {
    const int idx = findLeHandle(handle);
    if (idx >= 0) leHandleReadySeen[idx] |= bit;
  }

  void removeLeHandle(uint16_t handle)
  {
    const int idx = findLeHandle(handle);
    if (idx >= 0) {
      --leHandleCount;
      leHandles[idx] = leHandles[leHandleCount];
      leHandleReadySeen[idx] = leHandleReadySeen[leHandleCount];
    }
  }

  bool isLeHandle(uint16_t handle) const { return findLeHandle(handle) >= 0; }

  bool waitingForController() const
  {
    return scanTrans != ScanTrans::Idle || advRandTrans != AdvRandTrans::Idle || (scanHeld && pendingScanOpcode);
  }
  bool txPending() const
  {
    return txReady || txHave != 0 || txDiscard != 0 || synthTxLen != 0 || waitingForController();
  }
  bool hasTxWork(bool hostQueued = false) const
  {
    return txReady || synthTxLen != 0 || (hostQueued && !waitingForController());
  }
  bool hasDrainableRx() const
  {
    return scanFlushLen != 0 || advRandFlushLen != 0 || (rxLen != 0 && rxFramer.pos == 0);
  }
  bool hasReadyWork() const { return hasTxWork() || hasDrainableRx(); }
  size_t rxAvailable() const { return rxLen; }

  static void stripRandomOwnAddr(uint8_t &oat, bool haveRand)
  {
    if (!haveRand && (oat == 0x01u || oat == 0x03u)) oat = uint8_t(oat & ~0x01u);
  }

  // bluetoothd of macOS 27.3 has no enhanced synchronous command. It expects a controller that codes the air side
  // itself - CVSD, or mSBC once 0xfdd0 07 04 or 0xfd02 enabled it for the link - and exchanges 16-bit linear PCM over
  // HCI. It sets an mSBC link up with Voice_Setting 0x0063, transparent on the air, which on other links means a codec of
  // the host (AAC-ELD, LC3), and accepts one with air coding 0. A legacy command cannot ask WCN7860 for that: it names
  // neither mSBC nor the data path. Rewrites the one in txBuf, with the values of Linux net/bluetooth/hci_conn.c
  // hci_enhanced_setup_sync; Data_Path 0 is HCI, whose Transport_Unit_Size is 0 (Core Spec Vol 4 Part E 7.1.45, 7.1.46).
  void enhanceScoCmd(uint16_t opcode)
  {
    const bool accept = opcode == 0x0429u;
    const size_t link = accept ? 6u : 2u;   // BD_ADDR or Connection_Handle, before the fields both commands share
    if ((opcode != 0x0428u && !accept) || txBuf[3] != link + 15u) return;
    uint8_t legacy[21];
    for (size_t i = 0; i < link + 15u; ++i) legacy[i] = txBuf[4u + i];
    const uint8_t *f = legacy + link;       // bandwidths (8), Max_Latency (2), Voice_Setting (2), effort, Packet_Type (2)
    const uint16_t handle = uint16_t(legacy[0] | (legacy[1] & 0x0fu) << 8);

    struct Coding { uint8_t air, host; uint16_t hostBytesPerSecond; };
    Coding coding;
    switch (f[10] & 0x03u) {                // Air_Coding_Format
    case 0x00u:
      if (accept ? wbsHandle != kNoHandle : wbsHandle == handle) coding = {0x05u, 0x04u, 32000u};
      else coding = {0x02u, 0x04u, 16000u};
      break;
    case 0x03u:
      if (!accept && wbsHandle == handle) coding = {0x05u, 0x04u, 32000u};
      else coding = {0x03u, 0x03u, 8000u};
      break;
    default:    return;                     // u-law and A-law air coding: no enhanced equivalent in hci_conn.c
    }

    const size_t plen = link + 57u;
    for (size_t i = 0; i < plen; ++i) txBuf[4u + i] = 0u;
    txBuf[1] = accept ? 0x3eu : 0x3du;
    txBuf[3] = uint8_t(plen);
    for (size_t i = 0; i < link; ++i) txBuf[4u + i] = legacy[i];
    uint8_t *e = txBuf + 4u + link;
    for (size_t i = 0; i < 8u; ++i) e[i] = f[i];
    e[8] = e[13] = coding.air;              // Transmit/Receive_Coding_Format
    e[18] = e[20] = 60u;                    // Transmit/Receive_Codec_Frame_Size
    e[22] = e[26] = uint8_t(coding.hostBytesPerSecond & 0xffu);
    e[23] = e[27] = uint8_t(coding.hostBytesPerSecond >> 8);   // Input/Output_Bandwidth
    e[30] = e[35] = coding.host;            // Input/Output_Coding_Format
    e[40] = e[42] = 16u;                    // Input/Output_Coded_Data_Size
    e[44] = e[45] = 2u;                     // Input/Output_PCM_Data_Format: two's complement
    e[52] = f[8];
    e[53] = f[9];                           // Max_Latency
    e[54] = f[13];
    e[55] = f[14];                          // Packet_Type
    e[56] = f[12];                          // Retransmission_Effort
    txHave = txNeed = 4u + plen;
  }

  // The host knows the commands enhanceScoCmd replaced by their own opcodes: their Command Status gets it back. The low
  // byte of the opcode comes first, so it can be changed only once the high one has arrived.
  static bool enhancedScoLow(const RxFramer &f, uint8_t b)
  {
    return f.hdr[0] == 0x04u && f.hdr[1] == 0x0fu && f.pos == 5u && (b == 0x3du || b == 0x3eu);
  }

  // Offsets from Linux erhai-v0.12.2 include/net/bluetooth/hci.h:
  //   0x2006 hci_cp_le_set_adv_param.own_address_type (5, len 15)
  //   0x200b hci_cp_le_set_scan_param.own_address_type (5, len 7)
  //   0x200c hci_cp_le_set_scan_enable.{enable,filter_dup} (0..1, len 2)
  //   0x200d hci_cp_le_create_conn.own_address_type (12, len 25)
  //   0x2035 hci_cp_le_set_adv_set_rand_addr.handle (0, len 7)
  //   0x2036 hci_cp_le_set_ext_adv_params.own_addr_type (10, len 25)
  //   0x203c hci_cp_le_remove_adv_set.handle (0, len 1)
  //   0x2041 hci_cp_le_set_ext_scan_params.own_addr_type (0, len >= 3)
  //   0x2043 hci_cp_le_ext_create_conn.own_addr_type (1, len >= 10)
  void sanitizeStandardCmd(uint16_t opcode, uint8_t *params, uint8_t plen)
  {
    if (opcode == 0x0c03u) {
      resetControllerState();
    } else if (opcode == 0x2005u && plen == 6u) {
      // A pipelined scan can use the address before the controller replies.
      if (pendingRandomAddrCount < UINT16_MAX) ++pendingRandomAddrCount;
      hasRandomAddress = true;
    } else if (opcode == 0x2035u && plen == 7u) {
      // Every forwarded 0x2035 (already-created set or out-of-range handle >= kMaxAdvSets)
      // consumes one controller Command Complete / Command Status event; enqueue 1:1 into
      // pendingSetRandQ (using sentinel handle 0xffu when out of range) so pipelined commands
      // stay synchronized without mutating advSetRandomMask before Command Complete.
      const uint8_t h = params[0];
      const bool created = h < kMaxAdvSets && (advSetCreatedMask & uint16_t(1u << h)) != 0u;
      if (pendingSetRandCount < kPendingAdvQueueCap) {
        PendingSetRand &slot = pendingSetRandQ[(pendingSetRandHead + pendingSetRandCount) % kPendingAdvQueueCap];
        slot.handle = created ? h : 0xffu;
        for (size_t i = 0; i < 6u; ++i) slot.addr[i] = params[1u + i];
        ++pendingSetRandCount;
      }
    } else if (opcode == 0x203cu && plen == 1u) {
      if (pendingRemoveCount < kPendingAdvQueueCap) {
        pendingRemoveQ[(pendingRemoveHead + pendingRemoveCount) % kPendingAdvQueueCap] = params[0];
        ++pendingRemoveCount;
      }
    } else if (opcode == 0x203du && plen == 0u) {
      // Masks are cleared upon Command Complete status == 0x00 in RxFramer.
    } else if (opcode == 0x2001u && plen == 8u) {
      uint64_t from = 0;
      for (size_t i = 0; i < 8u; ++i) from |= uint64_t(params[i]) << (8u * i);
      // Clear bit 40 (LE Enhanced Connection Complete [v2], BT 5.4 PAwR) unless 0x2003
      // reported PAwR advertiser/scanner support (leFeatures[5] bits 3..4 = 0x18).
      // On WCN7860 BTFW.GANGES.2.0.0-00343 (leFeatures[5] = 0x65), setting bit 40 makes the
      // controller silently emit zero Controller->Host LE ACL RX frames over UART.
      if (!hasLeFeatures || (leFeatures[5] & 0x18u) == 0u) {
        params[5] = uint8_t(params[5] & ~0x01u);
      }
      if ((params[0] & 0x01u) != 0u) {
        // Keep LE Connection Update Complete (bit 2, 0x04) enabled: bluetoothd's sleep mask (0x61a7b)
        // clears bit 2 and is not restored on wake after BD_VSC_SET_VS_EVENT_MASK fails, leaving
        // post-sleep LE HID reconnects stuck in "Controller connection update pending" at 30 ms.
        params[0] = uint8_t(params[0] | 0x04u);
        if (!hasLeFeatures || (leFeatures[0] & 0x20u) != 0u) params[0] = uint8_t(params[0] | 0x40u);
        if (!hasLeFeatures || (leFeatures[1] & 0x09u) != 0u) params[1] = uint8_t(params[1] | 0x08u);
      }
      // Ensure bit 12 (LE Extended Advertising Report, 0x3e/0x0d) is enabled whenever the host
      // enables LE advertising reports on an Extended-Advertising-capable controller.
      if ((params[0] & 0x02u) != 0u && hasLeFeatures && (leFeatures[1] & 0x10u) != 0u) {
        params[1] = uint8_t(params[1] | 0x10u);
      }
      uint64_t to = 0;
      for (size_t i = 0; i < 8u; ++i) to |= uint64_t(params[i]) << (8u * i);
      ++leMaskCount;
      if (to != from) ++leMaskPatched;
      lastLeMaskFrom = from;
      lastLeMaskTo = to;
      sawLeMaskThisFrame = true;
    } else if (opcode == 0x2006u && plen == 15u) {
      stripRandomOwnAddr(params[5], hasRandomAddress);
    } else if (opcode == 0x200bu && plen == 7u) {
      stripRandomOwnAddr(params[5], hasRandomAddress);
    } else if (opcode == 0x200cu && plen == 2u) {
      if (params[0] > 1u) params[0] = 1u;
      if (params[1] > 1u) params[1] = 1u;
    } else if (opcode == 0x200du && plen == 25u) {
      stripRandomOwnAddr(params[12], hasRandomAddress);
    } else if ((opcode == 0x2036u && plen == 25u) || (opcode == 0x207fu && plen == 27u)) {
      const bool setHasRand =
          (params[0] < 64u && ((advSetRandomMask & (uint64_t(1) << params[0])) != 0)) ||
          (params[0] < kMaxAdvSets && ((advSetRandCachedMask & uint16_t(1u << params[0])) != 0));
      stripRandomOwnAddr(params[10], hasRandomAddress || setHasRand);
      if (params[0] < kMaxAdvSets) {
        const uint8_t h = params[0];
        const bool wantRand = (params[10] == 0x01u || params[10] == 0x03u);
        advRandOp = opcode;
        advRandHandle = h;
        // Only replay 0x2035 when the host explicitly set a per-set random address before creating handle h.
        advRandNeedReplay = wantRand && ((advSetRandAppliedMask & uint16_t(1u << h)) == 0u) &&
                            ((advSetRandCachedMask & uint16_t(1u << h)) != 0u);
        advRandHoldLen = 0;
        advRandTrans = AdvRandTrans::WaitParams;
      }
    } else if (opcode == 0x2041u && plen >= 3u) {
      stripRandomOwnAddr(params[0], hasRandomAddress);
    } else if (opcode == 0x2042u && plen == 6u) {
      if (params[0] > 1u) params[0] = 1u;
      if (params[1] > 2u) params[1] = 1u;
    } else if (opcode == 0x2043u && plen >= 10u) {
      stripRandomOwnAddr(params[1], hasRandomAddress);
    }
  }

  void onSetRandomAddressComplete(uint8_t status)
  {
    if (pendingRandomAddrCount == 0u) return;
    --pendingRandomAddrCount;
    if (status == 0x00u) confirmedRandomAddress = true;
    hasRandomAddress = confirmedRandomAddress || pendingRandomAddrCount > 0u;
  }

  void onLeRemoteFeatures(const uint8_t *m)
  {
    if (m[1] != 0x00u) return;
    const uint16_t handle = uint16_t(m[2]) | (uint16_t(m[3] & 0x0fu) << 8);
    const int idx = findLeHandle(handle);
    if (idx < 0) return;
    const uint8_t lo = uint8_t(handle & 0xffu);
    const uint8_t hi = uint8_t((handle >> 8) & 0x0fu);
    // bluetoothd ReadRemoteUsedFeaturesCB parks LE links indefinitely in
    // LE_READY_WAIT_FOR_LENGTH / LE_READY_WAIT_FOR_PHY when remote features set DLE (feat0 & 0x20)
    // or 2M PHY (feat1 & 0x01) without 0x3e/0x07 or 0x3e/0x0c (#123 passive peers).
    if ((m[4] & 0x20u) != 0u && (!hasLeFeatures || (leFeatures[0] & 0x20u) != 0u) &&
        (leHandleReadySeen[idx] & 0x01u) == 0u) {
      const uint8_t lenEv[14] = {
          0x04u, 0x3eu, 0x0bu, 0x07u, lo, hi,
          0x1bu, 0x00u, 0x48u, 0x01u,  // MaxTxOctets = 27, MaxTxTime = 0x0148 (328 us)
          0x1bu, 0x00u, 0x48u, 0x01u,  // MaxRxOctets = 27, MaxRxTime = 0x0148 (328 us)
      };
      if (enqueueRx(lenEv, sizeof(lenEv))) {
        leHandleReadySeen[idx] |= 0x01u;
        ++leReadySynth;
      }
    }
    if ((m[5] & 0x01u) != 0u && (!hasLeFeatures || (leFeatures[1] & 0x09u) != 0u) &&
        (leHandleReadySeen[idx] & 0x02u) == 0u) {
      const uint8_t phyEv[9] = {
          0x04u, 0x3eu, 0x06u, 0x0cu, 0x00u, lo, hi,
          0x01u, 0x01u,  // TX_PHY = 1M, RX_PHY = 1M
      };
      if (enqueueRx(phyEv, sizeof(phyEv))) {
        leHandleReadySeen[idx] |= 0x02u;
        ++leReadySynth;
      }
    }
  }

  // Tracks active LE handles, local LE features (0x2003), SCO MTU (0x1005), and LE link-ready events
  // across trial/commit passes (state mutates only when self != nullptr; trial sets stopAfterFrame at 0x3e/0x04).
  // When a corrupt ACL/ISO RX header exceeds kMaxRxFrameBytes, immediately reset RxFramer rather than
  // swallowing up to 65 KiB so subsequent connection/disconnection events stay framed.
  // NEXT is the byte after B, -1 while it has not arrived.
  static uint8_t filterRxByte(RxFramer &f, uint8_t b, ErhaiBtHciShim *self = nullptr, int next = -1)
  {
    if (f.pos == 0) {
      f.hdr[0] = b;
      f.patchCmdMask = false;
      f.watchBufSize = false;
      f.watchLeFeat = false;
      f.watchLeMeta = false;
      f.stopAfterFrame = false;
      switch (b) {
      case 0x04u: f.pos = 1; f.total = 3; break;
      case 0x03u: f.pos = 1; f.total = 4; break;
      case 0x02u:
      case 0x05u: f.pos = 1; f.total = 5; break;
      default:    f.pos = 0; f.total = 0; break;
      }
      return b;
    }
    if (f.pos < sizeof(f.hdr)) f.hdr[f.pos] = b;
    if (f.hdr[0] == 0x04u && f.pos == 2) {
      f.total = 3u + size_t(b);
    } else if (f.hdr[0] == 0x03u && f.pos == 3) {
      f.total = 4u + size_t(b);
    } else if (f.hdr[0] == 0x02u && f.pos == 4) {
      f.total = 5u + (size_t(f.hdr[3]) | (size_t(b) << 8));
      if (f.total > kMaxRxFrameBytes) {
        f.pos = 0;
        f.total = 0;
        return b;
      }
    } else if (f.hdr[0] == 0x05u && f.pos == 4) {
      f.total = 5u + ((size_t(f.hdr[3]) | (size_t(b) << 8)) & 0x3fffu);
      if (f.total > kMaxRxFrameBytes) {
        f.pos = 0;
        f.total = 0;
        return b;
      }
    } else if (enhancedScoLow(f, b) && next == 0x04) {
      b = b == 0x3du ? 0x28u : 0x29u;
    } else if (f.hdr[0] == 0x04u && f.pos == 5 && self && f.total >= 6u && f.hdr[3] == 0x00u) {
      if (f.hdr[1] == 0x05u || f.hdr[1] == 0x03u || f.hdr[1] == 0x2cu) {
        const uint16_t handle = uint16_t(f.hdr[4]) | (uint16_t(b & 0x0fu) << 8);
        self->removeLeHandle(handle);
        if (f.hdr[1] == 0x05u && handle == self->wbsHandle) self->wbsHandle = kNoHandle;
      }
    } else if (f.hdr[0] == 0x04u && f.pos == 6) {
      if (self && f.hdr[1] == 0x0eu && f.total >= 7u) {
        const uint16_t ccOp = uint16_t(f.hdr[4]) | (uint16_t(f.hdr[5]) << 8);
        if (self->pendingScanOpcode && ccOp == self->pendingScanOpcode) {
          if (b == 0x00u) self->leScanActive = self->pendingScanEnable;
          self->pendingScanOpcode = 0;
        } else if (ccOp == 0x2005u) {
          self->onSetRandomAddressComplete(b);
        } else if (ccOp == 0x2035u) {
          if (self->pendingSetRandCount > 0u) {
            const PendingSetRand slot = self->pendingSetRandQ[self->pendingSetRandHead];
            self->pendingSetRandHead = uint8_t((self->pendingSetRandHead + 1u) % kPendingAdvQueueCap);
            --self->pendingSetRandCount;
            if (b == 0x00u && slot.handle < kMaxAdvSets) {
              const uint8_t h = slot.handle;
              self->advSetRandomMask |= (uint64_t(1) << h);
              for (size_t i = 0; i < 6u; ++i) self->advSetRandAddr[h][i] = slot.addr[i];
              self->advSetRandCachedMask |= uint16_t(1u << h);
              self->advSetRandAppliedMask |= uint16_t(1u << h);
            }
          }
        } else if (ccOp == 0x203cu) {
          if (self->pendingRemoveCount > 0u) {
            const uint8_t h = self->pendingRemoveQ[self->pendingRemoveHead];
            self->pendingRemoveHead = uint8_t((self->pendingRemoveHead + 1u) % kPendingAdvQueueCap);
            --self->pendingRemoveCount;
            if (b == 0x00u) {
              if (h < 64u) self->advSetRandomMask &= ~(uint64_t(1) << h);
              if (h < kMaxAdvSets) {
                self->advSetCreatedMask &= ~uint16_t(1u << h);
                self->advSetRandCachedMask &= ~uint16_t(1u << h);
                self->advSetRandAppliedMask &= ~uint16_t(1u << h);
              }
            }
          }
        } else if (ccOp == 0x203du && b == 0x00u) {
          self->advSetRandomMask = 0;
          self->advSetCreatedMask = 0;
          self->advSetRandCachedMask = 0;
          self->advSetRandAppliedMask = 0;
        }
      } else if (self && f.hdr[1] == 0x0fu && f.total >= 7u) {
        const uint16_t csOp = uint16_t(f.hdr[5]) | (uint16_t(b) << 8);
        if (self->pendingScanOpcode && csOp == self->pendingScanOpcode && f.hdr[3] != 0u)
          self->pendingScanOpcode = 0;
        else if (csOp == 0x2005u && f.hdr[3] != 0u)
          self->onSetRandomAddressComplete(f.hdr[3]);
        else if (csOp == 0x2035u && self->pendingSetRandCount > 0u) {
          self->pendingSetRandHead = uint8_t((self->pendingSetRandHead + 1u) % kPendingAdvQueueCap);
          --self->pendingSetRandCount;
        } else if (csOp == 0x203cu && self->pendingRemoveCount > 0u) {
          self->pendingRemoveHead = uint8_t((self->pendingRemoveHead + 1u) % kPendingAdvQueueCap);
          --self->pendingRemoveCount;
        }
      }
      if (f.hdr[1] == 0x0eu && f.hdr[2] == 0x44u && f.hdr[4] == 0x02u && f.hdr[5] == 0x10u && b == 0x00u)
        f.patchCmdMask = true;
      else if (f.hdr[1] == 0x0eu && f.hdr[2] == 0x0bu && f.hdr[4] == 0x05u && f.hdr[5] == 0x10u && b == 0x00u)
        f.watchBufSize = true;
      else if (f.hdr[1] == 0x0eu && f.hdr[2] == 0x0cu && f.hdr[4] == 0x03u && f.hdr[5] == 0x20u && b == 0x00u)
        f.watchLeFeat = true;
      else if (self && f.hdr[1] == 0x3eu && f.total >= 7u && f.hdr[4] == 0x00u &&
               (f.hdr[3] == 0x01u || f.hdr[3] == 0x0au || f.hdr[3] == 0x29u)) {
        const uint16_t handle = uint16_t(f.hdr[5]) | (uint16_t(b & 0x0fu) << 8);
        self->addLeHandle(handle);
      }
    } else if (f.patchCmdMask && f.pos == 25) {
      b = uint8_t(b | 0x0cu);
    } else if (f.watchLeFeat && f.pos == 11) {
      // Connection Subrating (LE feature 37): a peripheral that changes its connection parameters while a subrate factor is in
      // use is lost a supervision timeout later, over and over. Without the feature bluetoothd keeps the plain interval.
      b = uint8_t(b & ~0x20u);
    } else if (f.watchBufSize && f.pos == 9 && self) {
      self->scoMtu = b;
    }

    if (f.hdr[0] == 0x04u && f.hdr[1] == 0x3eu && f.pos >= 3u) {
      if (f.pos == 3u && (b == 0x04u || b == 0x07u || b == 0x0cu)) {
        f.watchLeMeta = true;
        f.leMeta[0] = b;
      } else if (f.watchLeMeta && (f.pos - 3u) < sizeof(f.leMeta)) {
        f.leMeta[f.pos - 3u] = b;
      }
    } else if (f.watchLeFeat && f.pos >= 7u && f.pos < 15u) {
      f.leMeta[f.pos - 7u] = b;
    }

    ++f.pos;
    if (f.pos >= f.total) {
      if (f.watchLeFeat && self && f.total == 15u) {
        for (size_t i = 0; i < 8u; ++i) self->leFeatures[i] = f.leMeta[i];
        self->hasLeFeatures = true;
      } else if (f.watchLeMeta) {
        if (f.leMeta[0] == 0x04u && f.total == 15u) {
          f.stopAfterFrame = true;
          if (self) self->onLeRemoteFeatures(f.leMeta);
        } else if (f.leMeta[0] == 0x07u && f.total == 14u) {
          if (self) {
            const uint16_t handle = uint16_t(f.leMeta[1]) | (uint16_t(f.leMeta[2] & 0x0fu) << 8);
            self->markLeReadySeen(handle, 0x01u);
          }
        } else if (f.leMeta[0] == 0x0cu && f.total == 9u && f.leMeta[1] == 0x00u) {
          if (self) {
            const uint16_t handle = uint16_t(f.leMeta[2]) | (uint16_t(f.leMeta[3] & 0x0fu) << 8);
            self->markLeReadySeen(handle, 0x02u);
          }
        }
      }
      f.pos = 0;
      f.total = 0;
      f.patchCmdMask = false;
      f.watchBufSize = false;
      f.watchLeFeat = false;
      f.watchLeMeta = false;
    }
    return b;
  }

  static void buildExtScanEnable(uint8_t out[10], uint8_t enable, uint8_t filterDup)
  {
    out[0] = 0x01u;
    out[1] = 0x42u;
    out[2] = 0x20u;
    out[3] = 0x06u;
    out[4] = enable ? 0x01u : 0x00u;
    out[5] = enable ? (filterDup > 2u ? 1u : filterDup) : 0x00u;
    out[6] = 0x00u;
    out[7] = 0x00u;
    out[8] = 0x00u;
    out[9] = 0x00u;
  }

  uint16_t expectedScanOpcode() const
  {
    return scanTrans == ScanTrans::WaitParams ? 0x2041u : 0x2042u;
  }

  void stageSynthTx(const uint8_t *cmd, size_t len)
  {
    for (size_t i = 0; i < len; ++i) synthTxBuf[i] = cmd[i];
    synthTxLen = len;
  }

  void completeScanReply(uint8_t ncmd, uint8_t status)
  {
    const bool srs = scanReplyOpcode == 0xfdd0u;
    const uint8_t ev[9] = {0x04u, 0x0eu, uint8_t(srs ? 0x06u : 0x04u), ncmd, uint8_t(scanReplyOpcode & 0xffu),
                           uint8_t(scanReplyOpcode >> 8), status, 0x04u, scanReplySub2};
    (void)enqueueRx(ev, srs ? 9u : 7u);
    scanTrans = ScanTrans::Idle;
  }

  void onScanTransComplete(uint8_t ncmd, uint8_t status)
  {
    if (scanTrans == ScanTrans::WaitDisable) {
      if (status != 0x00u) {
        completeScanReply(ncmd, status);
        return;
      }
      leScanActive = false;
      scanTrans = ScanTrans::WaitParams;
      stageSynthTx(scanParamsCmd, sizeof(scanParamsCmd));
    } else if (scanTrans == ScanTrans::WaitParams) {
      if (status != 0x00u) {
        leScanActive = false;
        completeScanReply(ncmd, status);
      } else {
        uint8_t enCmd[10];
        buildExtScanEnable(enCmd, 1u, scanTargetFilterDup);
        scanTrans = ScanTrans::WaitFinalEnable;
        stageSynthTx(enCmd, sizeof(enCmd));
      }
    } else if (scanTrans == ScanTrans::WaitFinalEnable) {
      if (status == 0x00u) leScanActive = (scanTargetEnable != 0u);
      completeScanReply(ncmd, status);
    }
  }

  void sendFinalScanEnable(uint8_t enable, uint8_t filterDup)
  {
    buildExtScanEnable(txBuf, enable, filterDup);
    txHave = 10u;
    txNeed = 10u;
    txReady = true;
    scanTrans = ScanTrans::WaitFinalEnable;
  }

  // _BCM_OlympicLESetScanEnable (0xfe29), which bluetoothd uses from the second power-on of one process on, when it has read the
  // chip: enable and its cores, 1 legacy or 2 extended, filter duplicates. The interval and window are zero, as it has set the
  // parameters with 0x2041 before.
  void startBcmScanTranslation(const uint8_t *params)
  {
    scanReplyOpcode = 0xfe29u;
    scanTargetEnable = params[0] ? 1u : 0u;
    ++scanTranslated;
    ++vscCount;
    sendFinalScanEnable(scanTargetEnable, params[2]);
  }

  // Translates SRS _SRS_LESetScanEnable (0xfdd0 sub 0x04 0x01, plen=11) and
  // _SRS_LESetScanEnableWithParametersMultiCore (0xfdd0 sub 0x04 0x39, plen>=20)
  // into standard BT 5.0 Extended Scan commands (0x2041 + 0x2042).
  void startSrsScanTranslation(uint8_t sub2, uint8_t enable, uint8_t filterDup, uint8_t scanType,
                               uint8_t oat, uint8_t filterPolicy, uint16_t interval, uint16_t window)
  {
    enable = enable ? 1u : 0u;
    filterDup = filterDup > 2u ? 1u : filterDup;
    scanType = scanType ? 1u : 0u;
    stripRandomOwnAddr(oat, hasRandomAddress);
    filterPolicy = uint8_t(filterPolicy & 0x03u);
    // BT Core Spec Vol 4 Part E 7.8.64: minimum LE Extended Scan interval/window is 0x0004 (2.5 ms);
    // fall back to 0x0010 (10 ms) when the SRS VSC leaves either field below spec minimum.
    if (interval < 0x0004u) interval = 0x0010u;
    if (window < 0x0004u) window = 0x0010u;
    if (window > interval) window = interval;

    scanReplyOpcode = 0xfdd0u;
    scanReplySub2 = sub2;
    scanTargetEnable = enable;
    scanTargetFilterDup = filterDup;
    ++scanTranslated;
    ++vscCount;

    if (!enable) {
      sendFinalScanEnable(0u, 0u);
      return;
    }

    scanParamsCmd[0] = 0x01u;
    scanParamsCmd[1] = 0x41u;
    scanParamsCmd[2] = 0x20u;
    scanParamsCmd[3] = 0x08u;
    scanParamsCmd[4] = oat;
    scanParamsCmd[5] = filterPolicy;
    scanParamsCmd[6] = 0x01u;  // LE 1M PHY
    scanParamsCmd[7] = scanType;
    scanParamsCmd[8] = uint8_t(interval & 0xffu);
    scanParamsCmd[9] = uint8_t((interval >> 8) & 0xffu);
    scanParamsCmd[10] = uint8_t(window & 0xffu);
    scanParamsCmd[11] = uint8_t((window >> 8) & 0xffu);

    if (leScanActive) {
      buildExtScanEnable(txBuf, 0u, 0u);
      txHave = 10u;
      txNeed = 10u;
      txReady = true;
      scanTrans = ScanTrans::WaitDisable;
    } else {
      for (size_t i = 0; i < sizeof(scanParamsCmd); ++i) txBuf[i] = scanParamsCmd[i];
      txHave = sizeof(scanParamsCmd);
      txNeed = sizeof(scanParamsCmd);
      txReady = true;
      scanTrans = ScanTrans::WaitParams;
    }
  }

  // LE Set (Extended) Scan Parameters and Enable: Bluetooth Core Vol 4 Part E 7.8.10, 7.8.11, 7.8.64, 7.8.65.
  static bool scanCommand(uint16_t opcode)
  {
    return opcode == 0x200bu || opcode == 0x200cu || opcode == 0x2041u || opcode == 0x2042u;
  }

  // The Enable ones, 7.8.11 and 7.8.65.
  static bool directScan(uint16_t opcode, uint8_t plen)
  {
    return (opcode == 0x200cu && plen == 2u) || (opcode == 0x2042u && plen == 6u);
  }

  void translateSrsScan(const uint8_t *params, uint8_t plen)
  {
    if (params[1] == 0x01u) {
      const uint16_t interval = uint16_t(params[7]) | (uint16_t(params[8]) << 8);
      const uint16_t window = uint16_t(params[9]) | (uint16_t(params[10]) << 8);
      startSrsScanTranslation(0x01u, params[2], params[3], params[4], params[5], params[6], interval, window);
    } else {
      // MultiCore wire layout: [0..1]=04 39, [3]=dup_filter, [9]=core0_en, [13]=priority,
      // [16]=own_addr_type, [17]=filter_policy, [18]=scanning_phys, [19]=0,
      // [20]=scan_type, [21..22]=interval, [23..24]=window, [25]=flags (when scanning_phys != 0).
      const bool core0On = (params[9] != 0u) && (params[18] != 0u) && (plen >= 26u);
      if (!core0On) {
        startSrsScanTranslation(0x39u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
      } else {
        const uint16_t interval = uint16_t(params[21]) | (uint16_t(params[22]) << 8);
        const uint16_t window = uint16_t(params[23]) | (uint16_t(params[24]) << 8);
        startSrsScanTranslation(0x39u, 1u, params[3], params[20], params[16], params[17], interval, window);
      }
    }
  }

  template <class Deliver>
  bool flushScanHeld(Deliver &&deliver)
  {
    while (scanFlushPos < scanFlushLen) {
      uint8_t tmp[7];
      const size_t rem = scanFlushLen - scanFlushPos;
      RxFramer trial = rxFramer;
      trial.stopAfterFrame = false;
      for (size_t i = 0; i < rem; ++i) {
        const uint8_t *q = scanFlush + scanFlushPos + i;
        tmp[i] = filterRxByte(trial, q[0], nullptr, i + 1u < rem ? q[1] : -1);
      }
      const size_t took = deliver(tmp, rem);
      for (size_t i = 0; i < took; ++i)
        (void)filterRxByte(rxFramer, scanFlush[scanFlushPos + i], this);
      scanFlushPos += took;
      if (took < rem) return false;
    }
    scanFlushPos = 0;
    scanFlushLen = 0;
    return true;
  }

  template <class Deliver>
  bool flushAdvRandHeld(Deliver &&deliver)
  {
    while (advRandFlushPos < advRandFlushLen) {
      uint8_t tmp[8];
      const size_t rem = advRandFlushLen - advRandFlushPos;
      RxFramer trial = rxFramer;
      trial.stopAfterFrame = false;
      for (size_t i = 0; i < rem; ++i) {
        const uint8_t *q = advRandFlush + advRandFlushPos + i;
        tmp[i] = filterRxByte(trial, q[0], nullptr, i + 1u < rem ? q[1] : -1);
      }
      const size_t took = deliver(tmp, rem);
      for (size_t i = 0; i < took; ++i)
        (void)filterRxByte(rxFramer, advRandFlush[advRandFlushPos + i], this);
      advRandFlushPos += took;
      if (took < rem) return false;
    }
    advRandFlushPos = 0;
    advRandFlushLen = 0;
    return true;
  }

  template <class Deliver>
  bool drainHeldRx(Deliver &&deliver)
  {
    if (scanFlushPos < scanFlushLen && !flushScanHeld(deliver)) return false;
    if (advRandFlushPos < advRandFlushLen && !flushAdvRandHeld(deliver)) return false;
    return true;
  }

  template <class Deliver>
  size_t forwardRealRx(const uint8_t *p, size_t n, Deliver &&deliver)
  {
    if (!drainHeldRx(deliver)) return 0;
    size_t totalAccepted = 0;
    while (totalAccepted < n) {
      if (!drainHeldRx(deliver)) break;
      if (rxLen != 0 && rxFramer.pos == 0 && scanHoldLen == 0 && advRandHoldLen == 0) break;

      if (advRandTrans != AdvRandTrans::Idle && rxFramer.pos == 0 &&
          (advRandHoldLen > 0 || p[totalAccepted] == 0x04u)) {
        const uint8_t b = p[totalAccepted++];
        advRandHold[advRandHoldLen++] = b;
        const bool isWaitParams = (advRandTrans == AdvRandTrans::WaitParams);
        const uint16_t expectOp = isWaitParams ? advRandOp : 0x2035u;
        const bool isCmdStatus = (advRandHoldLen >= 2u && advRandHold[1] == 0x0fu);
        bool mismatch = false;
        if (advRandHoldLen == 2u && advRandHold[1] != 0x0eu && advRandHold[1] != 0x0fu) {
          mismatch = true;
        } else if (advRandHoldLen == 3u) {
          // 0x2036/0x207f return 5-byte CC (status + tx_power) on supported commands, or a 4-byte
          // error CC / Command Status (0x0f, plen=4) on unsupported/rejected commands.
          const bool plenOk = isCmdStatus
                                  ? (advRandHold[2] == 0x04u)
                                  : (isWaitParams ? (advRandHold[2] == 0x04u || advRandHold[2] == 0x05u)
                                                  : (advRandHold[2] == 0x04u));
          if (!plenOk) mismatch = true;
        } else if (!isCmdStatus && advRandHoldLen == 6u) {
          const uint16_t ccOp = uint16_t(advRandHold[4]) | (uint16_t(advRandHold[5]) << 8);
          if (ccOp != expectOp) mismatch = true;
        } else if (isCmdStatus && advRandHoldLen == 7u) {
          const uint16_t csOp = uint16_t(advRandHold[5]) | (uint16_t(advRandHold[6]) << 8);
          if (csOp != expectOp) mismatch = true;
        }
        const size_t expectLen = (advRandHoldLen >= 3u) ? (3u + size_t(advRandHold[2])) : 8u;
        if (mismatch) {
          for (size_t i = 0; i < advRandHoldLen; ++i) advRandFlush[i] = advRandHold[i];
          advRandFlushPos = 0;
          advRandFlushLen = advRandHoldLen;
          advRandHoldLen = 0;
          if (!flushAdvRandHeld(deliver)) break;
        } else if (advRandHoldLen >= 7u && advRandHoldLen == expectLen) {
          if (isCmdStatus) {
            if (isWaitParams) {
              // Firmware rejected 0x2036/0x207f via Command Status: forward verbatim and clear transaction.
              for (size_t i = 0; i < advRandHoldLen; ++i) advRandFlush[i] = advRandHold[i];
              advRandFlushPos = 0;
              advRandFlushLen = advRandHoldLen;
              advRandHoldLen = 0;
              advRandTrans = AdvRandTrans::Idle;
              if (!flushAdvRandHeld(deliver)) break;
            } else {
              // Firmware answered synthetic 0x2035 with Command Status: propagate non-zero status into held 0x2036 CC.
              const uint8_t status = advRandHold[3];
              const uint8_t ncmd = advRandHold[4];
              advRandReply[3] = ncmd;
              advRandReply[6] = status ? status : 0x01u;
              for (size_t i = 0; i < 8u; ++i) advRandFlush[i] = advRandReply[i];
              advRandFlushPos = 0;
              advRandFlushLen = 8u;
              advRandHoldLen = 0;
              advRandTrans = AdvRandTrans::Idle;
              if (!flushAdvRandHeld(deliver)) break;
            }
          } else if (isWaitParams) {
            const uint8_t status = advRandHold[6];
            if (expectLen == 8u && status == 0x00u && advRandHandle < kMaxAdvSets) {
              advSetCreatedMask |= uint16_t(1u << advRandHandle);
              if (advRandNeedReplay && ((advSetRandCachedMask & uint16_t(1u << advRandHandle)) != 0u)) {
                for (size_t i = 0; i < 8u; ++i) advRandReply[i] = advRandHold[i];
                const uint8_t *addr = advSetRandAddr[advRandHandle];
                uint8_t cmd[11] = {0x01u, 0x35u, 0x20u, 0x07u, advRandHandle,
                                   addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]};
                advRandHoldLen = 0;
                advRandTrans = AdvRandTrans::WaitSetRand;
                ++advRandReplayed;
                stageSynthTx(cmd, sizeof(cmd));
                continue;
              }
            }
            for (size_t i = 0; i < advRandHoldLen; ++i) advRandFlush[i] = advRandHold[i];
            advRandFlushPos = 0;
            advRandFlushLen = advRandHoldLen;
            advRandHoldLen = 0;
            advRandTrans = AdvRandTrans::Idle;
            if (!flushAdvRandHeld(deliver)) break;
          } else {
            const uint8_t ncmd = advRandHold[3];
            const uint8_t status = advRandHold[6];
            if (status == 0x00u && advRandHandle < kMaxAdvSets) {
              advSetRandAppliedMask |= uint16_t(1u << advRandHandle);
            } else if (status != 0x00u) {
              advRandReply[6] = status;
            }
            advRandReply[3] = ncmd;
            for (size_t i = 0; i < 8u; ++i) advRandFlush[i] = advRandReply[i];
            advRandFlushPos = 0;
            advRandFlushLen = 8u;
            advRandHoldLen = 0;
            advRandTrans = AdvRandTrans::Idle;
            if (!flushAdvRandHeld(deliver)) break;
          }
        }
        continue;
      }

      if (scanTrans != ScanTrans::Idle && rxFramer.pos == 0 &&
          (scanHoldLen > 0 || p[totalAccepted] == 0x04u)) {
        const uint8_t b = p[totalAccepted++];
        scanHold[scanHoldLen++] = b;
        const bool isCmdStatus = (scanHoldLen >= 2u && scanHold[1] == 0x0fu);
        bool mismatch = false;
        if (scanHoldLen == 2u && scanHold[1] != 0x0eu && scanHold[1] != 0x0fu) {
          mismatch = true;
        } else if (scanHoldLen == 3u && scanHold[2] != 0x04u) {
          mismatch = true;
        } else if (!isCmdStatus && scanHoldLen == 6u) {
          const uint16_t ccOp = uint16_t(scanHold[4]) | (uint16_t(scanHold[5]) << 8);
          if (ccOp != expectedScanOpcode()) mismatch = true;
        } else if (isCmdStatus && scanHoldLen == 7u) {
          const uint16_t csOp = uint16_t(scanHold[5]) | (uint16_t(scanHold[6]) << 8);
          if (csOp != expectedScanOpcode()) mismatch = true;
        }
        if (mismatch) {
          for (size_t i = 0; i < scanHoldLen; ++i) scanFlush[i] = scanHold[i];
          scanFlushPos = 0;
          scanFlushLen = scanHoldLen;
          scanHoldLen = 0;
          if (!flushScanHeld(deliver)) break;
        } else if (scanHoldLen == 7u) {
          const uint8_t ncmd = isCmdStatus ? scanHold[4] : scanHold[3];
          const uint8_t status = isCmdStatus ? (scanHold[3] ? scanHold[3] : 0x01u) : scanHold[6];
          scanHoldLen = 0;
          onScanTransComplete(ncmd, status);
        }
        continue;
      }

      uint8_t tmp[256];
      const size_t rem = n - totalAccepted;
      const size_t limit = rem < sizeof(tmp) ? rem : sizeof(tmp);
      size_t chunk = limit;
      RxFramer trial = rxFramer;
      trial.stopAfterFrame = false;
      for (size_t i = 0; i < limit; ++i) {
        const uint8_t *q = p + totalAccepted + i;
        const int next = i + 1u < rem ? q[1] : -1;
        if (next < 0 && enhancedScoLow(trial, q[0])) {
          chunk = i;
          break;
        }
        tmp[i] = filterRxByte(trial, q[0], nullptr, next);
        if (trial.stopAfterFrame || (rxLen != 0 && trial.pos == 0) ||
            (scanTrans != ScanTrans::Idle && trial.pos == 0) ||
            (advRandTrans != AdvRandTrans::Idle && trial.pos == 0)) {
          chunk = i + 1u;
          break;
        }
      }
      if (chunk == 0) break;
      const size_t took = deliver(tmp, chunk);
      for (size_t i = 0; i < took; ++i)
        (void)filterRxByte(rxFramer, p[totalAccepted + i], this);
      totalAccepted += took;
      if (took < chunk) break;
    }
    return totalAccepted;
  }

  bool enqueueRx(const uint8_t *data, size_t len)
  {
    if (len > kRxBufBytes - rxLen) return false;
    for (size_t i = 0; i < len; ++i)
      rxBuf[(rxHead + rxLen + i) % kRxBufBytes] = data[i];
    rxLen += len;
    return true;
  }

  template <class Deliver>
  size_t drainRx(Deliver &&deliver)
  {
    size_t drained = 0;
    while (rxLen) {
      const size_t contig = kRxBufBytes - rxHead;
      const size_t chunk = rxLen < contig ? rxLen : contig;
      const size_t took = deliver(rxBuf + rxHead, chunk);
      if (!took) break;
      rxHead = (rxHead + took) % kRxBufBytes;
      rxLen -= took;
      drained += took;
    }
    return drained;
  }

  // mSBC on this link's next voice link; enhanceScoCmd asks for it.
  void setWideBand(bool on, const uint8_t *le16)
  {
    const uint16_t handle = uint16_t(le16[0] | (le16[1] & 0x0fu) << 8);
    if (on) wbsHandle = handle;
    else if (wbsHandle == handle) wbsHandle = kNoHandle;
  }

  // Unknown HCI Command, then the command's first two parameters: _SRS_SubOpcodeChecker and
  // _BCM_ByteStreamEventParser drop a reply without them, and the command then waits 15 s for its timeout.
  static void unknownVsc(const uint8_t *params, uint8_t plen, uint8_t *ev, size_t &evLen)
  {
    ev[2] = 6u;
    ev[6] = 0x01u;
    ev[7] = plen > 0u ? params[0] : 0u;
    ev[8] = plen > 1u ? params[1] : 0u;
    evLen = 9u;
  }

  bool handleVsc(uint16_t opcode, const uint8_t *params, uint8_t plen)
  {
    uint8_t ev[16] = {};
    size_t evLen = 0;
    ev[0] = 0x04u;
    ev[1] = 0x0eu;
    ev[3] = 0x01u;
    ev[4] = uint8_t(opcode & 0xffu);
    ev[5] = uint8_t((opcode >> 8) & 0xffu);
    ev[6] = 0x00u;

    switch (opcode) {
    case 0x0c5au:
      ev[2] = 5u;
      ev[7] = 0x00u;  // Erroneous Data Reporting disabled on WCN7860
      evLen = 8u;
      break;
    case 0x0c5bu:
    case 0xfc01u:
    case 0xfc1au:  // SRS Write_BD_ADDR (_SRS_WriteBDAddr, 6 B)
      ev[2] = 4u;
      evLen = 7u;
      break;
    case 0xfc1cu:  // Broadcom Write_SCO_PCM_INT_Param (Linux drivers/bluetooth/btbcm.c, 5 B)
    case 0xfc1eu:  // Broadcom Write_PCM_Data_Format_Param (CYW43xx / Android libbt-vendor, 5 B)
      ev[2] = 4u;
      if (plen != 5u) ev[6] = 0x12u;  // Invalid HCI Command Parameters
      evLen = 7u;
      break;
    case 0xfc7eu:  // Broadcom Enable_WBS (CYW43xx / Android libbt-vendor, 1..3 B)
      ev[2] = 4u;
      if (plen < 1u || plen > 3u) ev[6] = 0x12u;
      evLen = 7u;
      break;
    case 0xfc79u:
      ev[2] = 10u;
      ev[7] = kBcm4388C2ChipId;
      ev[8] = 0x01u;
      ev[9] = 0x00u;
      ev[10] = 0x01u;
      ev[11] = 0x01u;
      ev[12] = 0x00u;
      evLen = 13u;
      break;
    case 0xfc5au:
      ev[2] = 12u;
      ev[7] = kBcm4388C2ChipId;
      ev[8] = 0x01u;
      evLen = 15u;
      break;
    case 0xfd02u:  // _BCM_WriteWBSEnable of a chipset after the eighth: enable, codec (2 B), connection handle
      if (plen != 5u) {
        unknownVsc(params, plen, ev, evLen);
        break;
      }
      setWideBand(params[0] != 0u, params + 3);
      ev[2] = 4u;
      evLen = 7u;
      break;
    case 0xfdd0u:  // SRS multiplexed VSC: _SRS_SubOpcodeChecker requires echoing [sub1, sub2] after status.
      if (plen >= 2u && params[0] == 0x01u && params[1] == 0x17u) {
        // _SRS_ReadVerboseConfigVersionInfo: ev[9] = kBcm4388C2ChipId (0xb8) satisfies the
        // Broadcom callback (w1 -> chipset 0x18 BCM_4388C2 when customization falls back on UART)
        // while w3 = 0x79b8 satisfies the SRS callback (keeps SRS_7932 0x1389).
        ev[2] = 9u;
        ev[7] = 0x01u;
        ev[8] = 0x17u;
        ev[9] = kBcm4388C2ChipId;
        ev[10] = 0x79u;
        ev[11] = 0x01u;
        evLen = 12u;
      } else if (plen == 5u && params[0] == 0x07u && params[1] == 0x04u) {
        setWideBand(params[2] != 0u, params + 3);   // _SRS_WriteWBSEnable: enable, connection handle
        ev[2] = 6u;
        ev[7] = 0x07u;
        ev[8] = 0x04u;
        evLen = 9u;
      } else {
        unknownVsc(params, plen, ev, evLen);
      }
      break;
    default:
      unknownVsc(params, plen, ev, evLen);
      break;
    }
    if (!enqueueRx(ev, evLen)) return false;
    ++vscCount;
    return true;
  }

  static size_t headerSize(uint8_t type)
  {
    switch (type) {
    case 0x01u:
    case 0x03u: return 4u;
    case 0x02u:
    case 0x05u: return 5u;
    default:    return 0u;
    }
  }

  static size_t frameTotal(const uint8_t *hdr)
  {
    switch (hdr[0]) {
    case 0x01u:
    case 0x03u: return 4u + size_t(hdr[3]);
    case 0x02u: return 5u + (size_t(hdr[3]) | (size_t(hdr[4]) << 8));
    case 0x05u: return 5u + ((size_t(hdr[3]) | (size_t(hdr[4]) << 8)) & 0x3fffu);
    default:    return 0u;
    }
  }

  // Pulls bytes from the host TX FIFO into one complete H4 frame:
  //   0 = FIFO empty or incomplete frame (or oversized payload still draining),
  //   1 = forward txBuf[0..txHave) to WCN7860,
  //   2 = intercepted VSC / Erroneous Data Reporting command (reply queued in rxBuf).
  template <class Take>
  int pullFrame(Take &&take)
  {
    if (txReady) return 1;
    if (synthTxLen > 0) {
      for (size_t i = 0; i < synthTxLen; ++i) txBuf[i] = synthTxBuf[i];
      txHave = synthTxLen;
      txNeed = synthTxLen;
      synthTxLen = 0;
      txReady = true;
      return 1;
    }
    if (waitingForController()) return 0;
    scanHeld = false;
    for (;;) {
      while (txDiscard > 0) {
        const uint32_t want = txDiscard < kTxBufBytes ? uint32_t(txDiscard) : uint32_t(kTxBufBytes);
        const size_t got = take(txBuf, want);
        txDiscard -= got;
        if (got < want) return 0;
      }
      if (txHave == 0) {
        uint8_t type = 0;
        if (!take(&type, 1u)) return 0;
        const size_t hdr = headerSize(type);
        if (!hdr) continue;  // Drop unknown H4 indicator instead of forwarding to WCN7860.
        txBuf[0] = type;
        txHave = 1;
        txNeed = hdr;
      }
      const size_t hdr = headerSize(txBuf[0]);
      if (txHave < hdr) {
        const size_t got = take(txBuf + txHave, uint32_t(hdr - txHave));
        txHave += got;
        if (txHave < hdr) return 0;
        txNeed = frameTotal(txBuf);
        if (!txNeed || txNeed > kTxBufBytes) {
          txDiscard = txNeed > txHave ? (txNeed - txHave) : 0;
          txHave = 0;
          txNeed = 0;
          continue;  // Drain and drop oversized frame completely so payload never desyncs framing.
        }
      }
      if (txHave < txNeed) {
        const size_t got = take(txBuf + txHave, uint32_t(txNeed - txHave));
        txHave += got;
        if (txHave < txNeed) return 0;
      }
      sawLeMaskThisFrame = false;
      if (txBuf[0] == 0x01u && txNeed >= 4u) {
        const uint16_t opcode = uint16_t(txBuf[1]) | (uint16_t(txBuf[2]) << 8);
        const bool srsScan = opcode == 0xfdd0u && ((txBuf[3] == 11u && txBuf[5] == 0x01u) ||
                                                 (txBuf[3] >= 20u && txBuf[5] == 0x39u)) && txBuf[4] == 0x04u;
        const bool bcmScan = opcode == 0xfe29u && txBuf[3] == 9u;
        // Leave the next scan in txBuf: its translation needs the result, and both may use 0x2042.
        if (pendingScanOpcode && (srsScan || bcmScan || directScan(opcode, txBuf[3]))) {
          scanHeld = true;
          return 0;
        }
        if (srsScan) {
          translateSrsScan(txBuf + 4, txBuf[3]);
          return 1;
        }
        if (bcmScan) {
          startBcmScanTranslation(txBuf + 4);
          return 1;
        }
        if ((opcode >> 10) == 0x3fu || opcode == 0x0c5au || opcode == 0x0c5bu) {
          if (handleVsc(opcode, txBuf + 4, txBuf[3])) {
            txHave = 0;
            txNeed = 0;
            return 2;
          }
          return 0;
        }
        if (opcode == 0x2035u && txBuf[3] == 7u && txBuf[4] < kMaxAdvSets &&
            (advSetCreatedMask & uint16_t(1u << txBuf[4])) == 0u) {
          // Apple bluetoothd pre-programs per-set random addresses (0x2035) before creating
          // the advertising set with 0x2036/0x207f. WCN7860 follows BT Core Spec §7.8.52
          // strictly and rejects 0x2035 with 0x42 (Unknown Advertising Identifier) until the
          // set exists, causing subsequent 0x2039 Enable to fail with 0x12. Cache the address
          // locally and replay 0x2035 automatically after 0x2036/0x207f creates the set.
          const uint8_t h = txBuf[4];
          const uint8_t ev[7] = {0x04u, 0x0eu, 0x04u, 0x01u, 0x35u, 0x20u, 0x00u};
          if (!enqueueRx(ev, sizeof(ev))) return 0;
          advSetRandomMask |= (uint64_t(1) << h);
          for (size_t i = 0; i < 6u; ++i) advSetRandAddr[h][i] = txBuf[5u + i];
          advSetRandCachedMask |= uint16_t(1u << h);
          advSetRandAppliedMask &= ~uint16_t(1u << h);
          txHave = 0;
          txNeed = 0;
          return 2;
        }
        // Defer LE Set Random Address until the UART accepts it. Close can discard a staged frame.
        if (opcode != 0x2005u) sanitizeStandardCmd(opcode, txBuf + 4, txBuf[3]);
        enhanceScoCmd(opcode);
      } else if (txBuf[0] == 0x02u && txNeed >= 5u) {
        // Bluetooth Core Spec Vol 4 Part E 5.4.2: Host-to-Controller ACL on an LE-U logical link
        // allows only PB = 0b00 (start non-auto-flushable) and 0b01 (continuation), never PB = 0b10.
        const uint16_t handle = uint16_t(txBuf[1]) | (uint16_t(txBuf[2] & 0x0fu) << 8);
        if (isLeHandle(handle) && (txBuf[2] & 0x30u) == 0x20u) {
          txBuf[2] = uint8_t(txBuf[2] & ~0x30u);
          ++leAclPbFixed;
        }
      } else if (txBuf[0] == 0x03u && (txBuf[3] == 0u || (scoMtu != 0u && txBuf[3] > scoMtu))) {
        txHave = 0;
        txNeed = 0;
        continue;
      }
      txReady = true;
      return 1;
    }
  }

  void consumeForwarded()
  {
    if (scanTrans == ScanTrans::Idle && txBuf[0] == 0x01u) {
      const uint16_t opcode = uint16_t(txBuf[1]) | (uint16_t(txBuf[2]) << 8);
      if (directScan(opcode, txBuf[3])) {
        pendingScanOpcode = opcode;
        pendingScanEnable = txBuf[4] != 0u;
      } else if (opcode == 0x2005u) {
        sanitizeStandardCmd(opcode, txBuf + 4, txBuf[3]);
      }
    }
    txHave = 0;
    txNeed = 0;
    txReady = false;
  }
};

}  // namespace sm8750bt
