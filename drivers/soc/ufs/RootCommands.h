// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro @ 2438556c77c90c22c7b76e57eb8b40c44b35f1af, package/NativeUfs/RootCommands.h
// leozhang, 2026-11-18: video: dispose output surface references without stopping the task client
// Shared production command path. Included inside the root transport namespace.
// The host harness replaces only MMIO, DMA synchronization, clock and lock primitives.
// One command slot (RootTransportLayout.h): its request list entry, command descriptor and data area.
struct UfsSlot {
  unsigned index;
  uint32_t entry, bit;     // request list entry and its doorbell bit
  uint8_t *utrd, *ucd, *data;
  uint64_t ucdPhys, dataPhys;
};
// The geometry of every slot, set once at bring-up (hostSlotGeometry).
static UfsSlot gSlotGeom[kSlots];
static int8_t gEntrySlot[32] = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
                                 -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };
// Doorbell bits of polled commands rung and not yet seen complete (bring-up and the error handler's own commands).
static volatile uint32_t gPolledOutstanding = 0;

static void hostSlotGeometry (unsigned index, uint8_t *utrd, uint32_t entry, uint8_t *ucd, uint64_t ucdPhys, uint8_t *data,
                              uint64_t dataPhys)
{
  UfsSlot &slot = gSlotGeom[index];
  slot.index = index; slot.entry = entry; slot.bit = 1U << entry;
  slot.utrd = utrd; slot.ucd = ucd; slot.data = data; slot.ucdPhys = ucdPhys; slot.dataPhys = dataPhys;
  gEntrySlot[entry] = static_cast<int8_t> (index);
}

// Slots 0..count-1 of region A with the request list at its offset 0 (entry 2s).
static void hostSlotGeometryRegionA (unsigned count)
{
  for (unsigned e = 0; e < 32; ++e) gEntrySlot[e] = -1;
  for (unsigned s = 0; s < count && s < kRegionSlots; ++s)
    hostSlotGeometry (s, gHost.virt + ufsSlotUtrdOffset (s), ufsSlotEntry (s), gHost.virt + ufsSlotUcdOffset (s),
                      gHost.phys + ufsSlotUcdOffset (s), gHost.virt + ufsSlotDataOffset (s), gHost.phys + ufsSlotDataOffset (s));
}

static UfsSlot ufsSlot (unsigned index) { return gSlotGeom[index]; }
static bool hostSlotClear (const UfsSlot &slot);

// Polled completion port: the bring-up (before the interrupt is attached) and the error handler's own commands.
struct HardwareTransferPort {
  const UfsSlot &slot;
  uint64_t deadline;
  uint32_t doorbell () { return (read32 (gHost.hc, 0x58) & slot.bit) ? 1U : 0U; }
  uint32_t interrupt () { return read32 (gHost.hc, 0x20); }
  uint32_t completedOcs () {
    ufsDmaRmb ();
    return *reinterpret_cast<volatile uint32_t *> (slot.utrd + 8) & 0xff;
  }
  bool expired () { return mach_absolute_time () >= deadline; }
  void delay () { IODelay (2); }
};

static void putBe32 (uint8_t *at, uint32_t value)
{
  at[0] = static_cast<uint8_t> (value >> 24);
  at[1] = static_cast<uint8_t> (value >> 16);
  at[2] = static_cast<uint8_t> (value >> 8);
  at[3] = static_cast<uint8_t> (value);
}

static uint32_t loadBe32 (const uint8_t *at)
{
  return (uint32_t (at[0]) << 24) | (uint32_t (at[1]) << 16) | (uint32_t (at[2]) << 8) | at[3];
}

// Issue the UPIU already placed in the slot's command descriptor through its request list entry. `direction` is
// the UTRD data direction (0 none, 1 from host, 2 to host). Direction 1 is reachable only through hostWrite4k, which
// confines it to the persistent store window and the macos_nvram partition. Returns the overall command status
// (0 = completed) in *ocs. Commands of different slots run concurrently:
// each touches only its own entry, descriptor and data area, and rings only its own doorbell bit (writing 0 bits has no effect).
// hostSubmit's halves: hostIssue rings the doorbell (*deadline: when the command times out); hostAwait polls for its completion.
// One caller may have commands of several slots outstanding between them.
// Zero copy (Linux ufshcd and Apple's storage drivers DMA straight into the request's pages): a physical region description table
// built from the caller's buffer (hostBuildPrds) instead of the slot's data area. Up to kMaxPrds entries of up to 256 KiB each, at most
// kXferMax per command. SM8750 ufs_mem_hc is dma-coherent (sm8750.dtsi), so DMA ordering uses ufsDmaWmb() / ufsDmaRmb() only.
struct UfsPrd { uint64_t addr; uint32_t bytes; };
static constexpr unsigned kMaxPrds = (kUcdStride - kPrdtOffset) / 16;
static constexpr uint32_t kXferMax = 1U << 20, kPrdMax = 256U << 10;
static bool gZeroCopy = true;

struct PartitionRange {
  uint64_t first, last;
  bool fits (uint64_t blocks) const {
    return first && blocks && blocks <= last - first + 1;
  }
  bool contains (uint64_t lba, uint32_t blocks) const {
    return first && blocks && lba >= first && lba <= last && blocks - 1 <= last - lba;
  }
};

// Published only after the complete LUN 0 GPT has been validated and its macos partition found.
static PartitionRange gAllowedData;
// The macos_nvram partition (the boot guard counters), found with it; zero without one.
static PartitionRange gAllowedNvram;
static uint64_t gStoreRegionFirst, gStoreRegionBlocks;
// The first window block UNMAP may touch (the store's page area; native_ufs_store_unmap_open), 0 while unmap is off.
static uint64_t gStoreUnmapFloor;
static unsigned storeMode ();

static IOReturn hostPrepareTransfer (const UfsSlot &slot, uint32_t direction, uint32_t dataBytes, uint32_t timeoutUs, uint64_t *deadline,
                                     uint32_t *ocs, const UfsPrd *prd = nullptr, unsigned prds = 0)
{
  *ocs = 15;
  // Check the final UPIU before filling the transfer descriptor or ringing the doorbell. WRITE(10) and UNMAP are the only commands
  // that change the medium: UNMAP only inside the open store window, WRITE(10) there or inside macos_nvram.
  if (direction == 1 || (slot.ucd[0] == 1 && (slot.ucd[16] == 0x2a || slot.ucd[16] == 0x42))) {
#if NATIVE_UFS_DATA_WRITES
    const uint8_t *cdb = slot.ucd + 16;
    if (slot.ucd[0] != 1 || slot.ucd[1] != 0x20 || slot.ucd[2] != 0 || direction != 1)
      return kIOReturnNotWritable;
    if (cdb[0] == 0x42) {
      if (storeMode () != 2) return kIOReturnNotWritable;
      // UNMAP (RootUnmap.h): its blocks are named in the parameter list, which is sent from the slot's data area (never a caller's
      // pages: what is checked here is what the controller sends), and they must lie in the window's page area.
      uint64_t lba = 0;
      uint32_t blocks = 0;
      if (prds || !gStoreUnmapFloor ||
          !ufsUnmapAllowed (cdb, slot.data, dataBytes, gStoreRegionFirst + gStoreUnmapFloor, gStoreRegionFirst + gStoreRegionBlocks,
                            &lba, &blocks) ||
          !gAllowedData.contains (lba, blocks)) return kIOReturnNotWritable;
    } else {
      const uint64_t lba = (uint32_t (cdb[2]) << 24) | (uint32_t (cdb[3]) << 16) |
                           (uint32_t (cdb[4]) << 8) | cdb[5];
      const uint32_t blocks = (uint32_t (cdb[7]) << 8) | cdb[8];
      const bool store = storeMode () == 2 && gAllowedData.contains (lba, blocks) && lba >= gStoreRegionFirst &&
                         lba - gStoreRegionFirst < gStoreRegionBlocks &&
                         blocks <= gStoreRegionBlocks - (lba - gStoreRegionFirst);
      if (cdb[0] != 0x2a || dataBytes != blocks * 4096U || (!store && !gAllowedNvram.contains (lba, blocks)))
        return kIOReturnNotWritable;
    }
#else
    return kIOReturnNotWritable;
#endif
  }
  if (prds > kMaxPrds || (prds && (!prd || !dataBytes)))
    return kIOReturnBadArgument;
  if (!timeoutUs || dataBytes > (prds ? kXferMax : kDataMax) || (dataBytes & 3) ||
      (dataBytes ? (direction != 1 && direction != 2) : direction != 0)) return kIOReturnBadArgument;
  if (!hostSlotClear (slot)) return kIOReturnNotReady;
  gRootDiagnostic.command++;
  gRootDiagnostic.type = slot.ucd[0];
  gRootDiagnostic.lun = slot.ucd[2];
  gRootDiagnostic.opcode = slot.ucd[gRootDiagnostic.type == 1 ? 16 : 12];
  gRootDiagnostic.scsi = 0xffff;
  gRootDiagnostic.response = 0;
  gRootDiagnostic.protocol = 0;
  gRootDiagnostic.residual = 0;
  gRootDiagnostic.sense = 0;
  uint8_t *utrd = slot.utrd;
  uint64_t ucdPhys = slot.ucdPhys;
  uint32_t *words = reinterpret_cast<uint32_t *> (utrd);
  for (unsigned index = 0; index < 8; index++) {
    words[index] = 0;
  }
  // I (bit 24): the completion sets IS.UTRCS and raises the interrupt (UFSHCI UTRD dword 0; Linux ufshcd UTP_REQ_DESC_INT_CMD).
  words[0] = 0x10000000U | (direction << 25) | (hostInterruptMode () ? 1U << 24 : 0U);
  words[2] = 0x0fU;
  words[4] = static_cast<uint32_t> (ucdPhys);
  words[5] = static_cast<uint32_t> (ucdPhys >> 32);
  words[6] = (512U >> 2) | ((kRspOffset >> 2) << 16);
  const unsigned entries = dataBytes ? (prds ? prds : 1U) : 0U;
  words[7] = entries | ((kPrdtOffset >> 2) << 16);
  if (dataBytes) {
    uint32_t *table = reinterpret_cast<uint32_t *> (slot.ucd + kPrdtOffset);
    uint64_t sum = 0;
    for (unsigned i = 0; i < entries; ++i) {
      const uint64_t address = prds ? prd[i].addr : slot.dataPhys;
      const uint32_t bytes = prds ? prd[i].bytes : dataBytes;
      if (!bytes || bytes > kPrdMax || (bytes & 3) || (address & 3)) return kIOReturnBadArgument;
      table[4 * i] = static_cast<uint32_t> (address);
      table[4 * i + 1] = static_cast<uint32_t> (address >> 32);
      table[4 * i + 2] = 0;
      table[4 * i + 3] = bytes - 1;
      sum += bytes;
    }
    if (sum != dataBytes) return kIOReturnBadArgument;
  }
  ufsDmaWmb ();
  clock_interval_to_deadline (timeoutUs, kMicrosecondScale, deadline);
  return kIOReturnSuccess;
}

static IOReturn hostIssueAsyncDirect (const UfsSlot &slot, uint32_t direction, uint32_t dataBytes, uint32_t timeoutUs, uint64_t *deadline,
                                      uint32_t *ocs, const UfsPrd *prd = nullptr, unsigned prds = 0)
{
  IOReturn prep = hostPrepareTransfer (slot, direction, dataBytes, timeoutUs, deadline, ocs, prd, prds);
  if (prep != kIOReturnSuccess) return prep;
  if (!hostAsyncSubmitDirect (slot, *deadline)) return recordTransport (kIOReturnNotReady, *ocs);
  return kIOReturnSuccess;
}

static IOReturn hostIssueAsync (const UfsSlot &slot, uint32_t direction, uint32_t dataBytes, uint32_t timeoutUs, uint64_t *deadline,
                                uint32_t *ocs, UfsAsyncCallback cb, void *ctx, const UfsPrd *prd = nullptr, unsigned prds = 0)
{
  IOReturn prep = hostPrepareTransfer (slot, direction, dataBytes, timeoutUs, deadline, ocs, prd, prds);
  if (prep != kIOReturnSuccess) return prep;
  if (!hostAsyncSubmit (slot, *deadline, cb, ctx)) return recordTransport (kIOReturnNotReady, *ocs);
  return kIOReturnSuccess;
}

static IOReturn hostIssue (const UfsSlot &slot, uint32_t direction, uint32_t dataBytes, uint32_t timeoutUs, uint64_t *deadline,
                           uint32_t *ocs, const UfsPrd *prd = nullptr, unsigned prds = 0)
{
  IOReturn prep = hostPrepareTransfer (slot, direction, dataBytes, timeoutUs, deadline, ocs, prd, prds);
  if (prep != kIOReturnSuccess) return prep;
  hostWrite (0x20, 1);  // acknowledge completion only; preserve error evidence
  __atomic_or_fetch (&gPolledOutstanding, slot.bit, __ATOMIC_RELEASE);
  hostWrite (0x58, slot.bit);
  return kIOReturnSuccess;
}

static IOReturn hostCompleteTransfer (const UfsSlot &slot, int asyncStatus, uint32_t ocsVal, bool isLive,
                                      uint32_t *ocs, bool *live = nullptr)
{
  *ocs = ocsVal;
  if (isLive) {
    // The controller may still own this command's pages. Interrupt mode gets here only once a recovery failed; a polled command
    // other than the error handler's has no recovery behind it.
    if (live) *live = true;
    if (!hostRecoverOwner ()) {
      gHost.down = true;
      gHost.ready = false;
    }
    const IOReturn err = asyncStatus == kUfsAsyncTimeout ? kIOReturnTimeout : kIOReturnIOError;
    return recordTransport (err, *ocs);
  }
  ufsDmaRmb ();
  gRootDiagnostic.response = loadBe32 (slot.ucd + kRspOffset);
  return recordTransport ((asyncStatus == kUfsAsyncOk && *ocs == 0) ? kIOReturnSuccess : kIOReturnIOError, *ocs);
}

// *live (when given): set when this command was rung and did not complete (a timeout or a transfer error): the controller may still
// own its data pages. The only such case; a refusal before the doorbell or a completed command with a bad response leaves it false.
static IOReturn hostAwait (const UfsSlot &slot, uint64_t deadline, uint32_t *ocs, bool *live = nullptr)
{
  HardwareTransferPort port = { slot, deadline };
  UfsTransferPoll state;
  UfsTransferEnd end = pollUfsTransfer (port, state, hostFatalStatusMask ());
  if (end == UfsTransferEnd::Completed) __atomic_and_fetch (&gPolledOutstanding, ~slot.bit, __ATOMIC_RELEASE);
  gRootDiagnostic.polls = state.polls;
  gRootDiagnostic.dbSeen = state.doorbellSeen;
  gRootDiagnostic.isSeen = state.interruptSeen;
  const int asyncStatus = end == UfsTransferEnd::Completed ? kUfsAsyncOk
                        : end == UfsTransferEnd::Timeout ? kUfsAsyncTimeout : kUfsAsyncFatal;
  return hostCompleteTransfer (slot, asyncStatus, state.ocs, end != UfsTransferEnd::Completed, ocs, live);
}

static IOReturn hostSubmit (const UfsSlot &slot, uint32_t direction, uint32_t dataBytes, uint32_t timeoutUs, uint32_t *ocs,
                            const UfsPrd *prd = nullptr, unsigned prds = 0, bool *live = nullptr)
{
  uint64_t deadline = 0;
  if (hostInterruptMode ()) {
    hostCpuQosBegin ();
    IOReturn result = hostIssueAsyncDirect (slot, direction, dataBytes, timeoutUs, &deadline, ocs, prd, prds);
    if (result != kIOReturnSuccess) {
      hostCpuQosEnd ();
      return result;
    }
    int waitStatus = kUfsAsyncIoError;
    uint32_t waitOcs = kUfsOcsInvalid;
    bool waitLive = false;
    hostAsyncWaitDirect (slot.index, &waitStatus, &waitOcs, &waitLive);
    hostCpuQosEnd ();
    return hostCompleteTransfer (slot, waitStatus, waitOcs, waitLive, ocs, live);
  }
  IOReturn result = hostIssue (slot, direction, dataBytes, timeoutUs, &deadline, ocs, prd, prds);
  return result != kIOReturnSuccess ? result : hostAwait (slot, deadline, ocs, live);
}

// A register state none of our commands explains: this free slot's doorbell still set, or a fatal status the interrupt has not taken.
// The error handler resets the controller first (an interrupt-mode caller); the error handler's own command, the bring-up and the
// polled mode fail the command instead. While a recovery runs another thread's slot is not checked: its command is held until the
// reset is done.
static bool hostSlotClear (const UfsSlot &slot)
{
  for (bool recovered = false;; recovered = true) {
    if (gHost.down || hostAsyncDown ()) return false;
    if (hostAsyncRecovering () && !hostRecoverOwner ()) return true;
    const bool busy = read32 (gHost.hc, 0x58) & slot.bit, fatal = read32 (gHost.hc, 0x20) & hostFatalStatusMask ();
    if (!busy && !fatal) return true;
    recordTransport (busy ? kIOReturnBusy : kIOReturnIOError, 15);
    if (recovered || !hostInterruptMode () || !hostRecoverFault ("a free slot's doorbell or a fatal status before a command")) return false;
  }
}

static bool hostClearUcd (const UfsSlot &slot)
{
  if (!hostSlotClear (slot)) return false;
  uint32_t *words = reinterpret_cast<uint32_t *> (slot.ucd);
  for (unsigned index = 0; index < (kPrdtOffset + 16) / 4; index++) {
    words[index] = 0;
  }
  return true;
}

// A response that does not match its command fails that command (Linux: DID_ERROR, sent again by the SCSI midlayer); the controller
// finished it, so nothing else is affected.
static IOReturn hostProtocolError (uint32_t reason)
{
  gRootDiagnostic.protocol = reason;
  return recordTransport (kIOReturnIOError, gRootDiagnostic.ocs);
}

// Validate a completed response before interpreting zero-filled status bytes.
// Protocol codes: 1 type, 2 task tag, 3 LUN, 4 length/EHS, 5 query echo,
// 6 short/overrun transfer, 7 nonzero NOP result.
static IOReturn hostResponseHeader (const UfsSlot &slot, uint8_t type, uint8_t lun, uint8_t tag)
{
  const uint8_t *rsp = slot.ucd + kRspOffset;
  if (rsp[0] != type) return hostProtocolError (1);
  if (rsp[3] != tag) return hostProtocolError (2);
  if (rsp[2] != lun) return hostProtocolError (3);
  unsigned length = (unsigned (rsp[10]) << 8) | rsp[11];
  if (rsp[8] || length > 512 - 32) return hostProtocolError (4);
  return kIOReturnSuccess;
}

// Bring-up commands (NOP, query, the wake-up SCSI commands) run on slot 0 before any other command can start; the error handler's on
// its own slot (hostRecoverySlot).
static IOReturn hostNopOn (const UfsSlot &slot, uint32_t timeoutUs)
{
  if (!hostClearUcd (slot)) return kIOReturnNotReady;
  slot.ucd[3] = 1;
  uint32_t ocs = 15;
  IOReturn result = hostSubmit (slot, 0, 0, timeoutUs, &ocs);
  if (result != kIOReturnSuccess) return result;
  result = hostResponseHeader (slot, 0x20, 0, 1);
  if (result != kIOReturnSuccess) return result;
  const uint8_t *rsp = slot.ucd + kRspOffset;
  if (rsp[10] || rsp[11]) return hostProtocolError (4);
  if (rsp[6] || rsp[7]) return hostProtocolError (7);
  return kIOReturnSuccess;
}
static IOReturn hostNop (void) { return hostNopOn (ufsSlot (0), 200000); }

// Run a SCSI command. direction 0: no data, 1: host -> device from the DMA data area (already filled by the caller), 2: device
// -> host into the DMA data area. Callers other than hostWrite4k never pass direction 1.
// The task tag is the slot's request list entry, unique among the commands in flight. hostScsiIssue builds and rings the command,
// hostScsiAwait waits for it and checks its response; hostScsiDir runs both.
static IOReturn hostScsiPrepare (const UfsSlot &slot, uint8_t lun, const uint8_t *cdb, unsigned cdbLength, unsigned direction,
                                 uint32_t dataBytes, unsigned prds, uint32_t *scsiStatus)
{
  *scsiStatus = 0xffff;
  if (!cdb || !cdbLength || cdbLength > 16 || dataBytes > (prds ? kXferMax : kDataMax) || direction > 2 ||
      (dataBytes & 3) || (dataBytes ? !direction : direction)) return kIOReturnBadArgument;
  if (!hostClearUcd (slot)) return kIOReturnNotReady;
  uint8_t *ucd = slot.ucd;
  const uint8_t tag = static_cast<uint8_t> (slot.entry);
  ucd[0] = 0x01;                      // COMMAND UPIU
  ucd[1] = direction == 2 ? 0x40 : direction == 1 ? 0x20 : 0x00;   // R: data in, W: data out
  ucd[2] = lun;
  ucd[3] = tag;
  putBe32 (ucd + 12, dataBytes);
  for (unsigned index = 0; index < cdbLength; index++) {
    ucd[16 + index] = cdb[index];
  }
  return kIOReturnSuccess;
}

static IOReturn hostScsiCheckResponse (const UfsSlot &slot, uint8_t lun, uint32_t dataBytes, uint32_t *scsiStatus,
                                       uint32_t *got = nullptr)
{
  *scsiStatus = 0xffff;
  const uint8_t tag = static_cast<uint8_t> (slot.entry);
  IOReturn status = hostResponseHeader (slot, 0x21, lun, tag);
  if (status != kIOReturnSuccess) return status;
  const uint8_t *rsp = slot.ucd + kRspOffset;
  *scsiStatus = (uint32_t (rsp[6]) << 8) | rsp[7];
  gRootDiagnostic.scsi = *scsiStatus;
  gRootDiagnostic.residual = loadBe32 (rsp + 12);
  unsigned length = (unsigned (rsp[10]) << 8) | rsp[11];
  if (length) {
    unsigned senseLength = (unsigned (rsp[32]) << 8) | rsp[33];
    if (length < 2 || senseLength > length - 2) return hostProtocolError (4);
    const uint8_t *sense = rsp + 34;
    if (senseLength >= 14 && ((sense[0] & 0x7f) == 0x70 || (sense[0] & 0x7f) == 0x71))
      gRootDiagnostic.sense = (uint32_t (sense[2] & 15) << 16) | (uint32_t (sense[12]) << 8) | sense[13];
    else if (senseLength >= 4 && ((sense[0] & 0x7f) == 0x72 || (sense[0] & 0x7f) == 0x73))
      gRootDiagnostic.sense = (uint32_t (sense[1] & 15) << 16) | (uint32_t (sense[2]) << 8) | sense[3];
  }
  // Response UPIU flags: bit 6 O (overflow), bit 5 U (underflow); the residual counts the bytes not transferred.
  const uint32_t residual = gRootDiagnostic.residual;
  const bool shortAnswer = got && (rsp[1] & 0x60) == 0x20 && residual && residual <= dataBytes;
  if (!*scsiStatus && ((rsp[1] & 0x60) || residual) && !shortAnswer) return hostProtocolError (6);
  if (got) *got = shortAnswer ? dataBytes - residual : dataBytes;
  IOReturn result = *scsiStatus == 0 ? kIOReturnSuccess : kIOReturnNotReady;
  gRootDiagnostic.result = static_cast<uint32_t> (result);
  return result;
}

static IOReturn hostScsiDir (const UfsSlot &slot, uint8_t lun, const uint8_t *cdb, unsigned cdbLength, unsigned direction,
                             uint32_t dataBytes, uint32_t timeoutUs, uint32_t *scsiStatus,
                             const UfsPrd *prd = nullptr, unsigned prds = 0,
                             bool *live = nullptr, uint32_t *got = nullptr)
{
  IOReturn status = hostScsiPrepare (slot, lun, cdb, cdbLength, direction, dataBytes, prds, scsiStatus);
  if (status != kIOReturnSuccess) return status;
  uint32_t ocs = 0xf;
  status = hostSubmit (slot, direction ? direction : 0U, dataBytes, timeoutUs, &ocs, prd, prds, live);
  if (status != kIOReturnSuccess) return status;
  return hostScsiCheckResponse (slot, lun, dataBytes, scsiStatus, got);
}

// The original read-only entry point: data, when present, always flows device -> host.
static IOReturn hostScsi (uint8_t lun, const uint8_t *cdb, unsigned cdbLength, bool toHost, uint32_t dataBytes,
                          uint32_t timeoutUs, uint32_t *scsiStatus)
{
  if (dataBytes && !toHost) { *scsiStatus = 0xffff; return kIOReturnBadArgument; }
  return hostScsiDir (ufsSlot (0), lun, cdb, cdbLength, dataBytes ? 2U : 0U, dataBytes, timeoutUs, scsiStatus);
}

// Query request: 0x03 READ ATTRIBUTE, 0x05 READ FLAG, 0x06 SET FLAG. Returns the value field.
static IOReturn hostQueryOn (const UfsSlot &slot, uint8_t opcode, uint8_t idn, uint32_t *value)
{
  if (!value || (opcode != 3 && opcode != 5 && opcode != 6)) return kIOReturnBadArgument;
  if (!hostClearUcd (slot)) return kIOReturnNotReady;
  uint8_t *ucd = slot.ucd;
  ucd[0] = 0x16;                      // QUERY REQUEST
  ucd[3] = 1;
  ucd[5] = opcode == 6 ? 0x81 : 0x01; // standard write / read request (header dword 1, byte 1)
  ucd[12] = opcode;
  ucd[13] = idn;
  uint32_t ocs = 0xf;
  IOReturn status = hostSubmit (slot, 0, 0, 200000, &ocs);
  if (status != kIOReturnSuccess) {
    return status;
  }
  status = hostResponseHeader (slot, 0x36, 0, 1);
  if (status != kIOReturnSuccess) return status;
  const uint8_t *rsp = ucd + kRspOffset;
  if (rsp[10] || rsp[11]) return hostProtocolError (4);
  if (rsp[12] != opcode || rsp[13] != idn || rsp[14] || rsp[15]) return hostProtocolError (5);
  if (rsp[6] != 0) {
    gRootDiagnostic.result = static_cast<uint32_t> (kIOReturnError);
    return kIOReturnError;
  }
  *value = loadBe32 (rsp + 20);
  return kIOReturnSuccess;
}
static IOReturn hostQueryRead (uint8_t opcode, uint8_t idn, uint32_t *value) { return hostQueryOn (ufsSlot (0), opcode, idn, value); }

// ---- Command slots ------------------------------------------------------------------------------------------------
// UfsSlotPool manages the 31 normal data slots (0..30) and reserves slot 31 for the error handler's own commands.
static UfsSlotPool gSlotPool;
static IOLock *gSlotLock = nullptr;
// With the pool empty, takers queue in arrival order and a freed slot goes straight to the oldest of them (no thread can be passed over).
struct UfsSlotWaiter { UfsSlotWaiter *next; int slot; };
static UfsSlotWaiter *gSlotWaitHead = nullptr, *gSlotWaitTail = nullptr;
// Queue hold for system sleep (RootPower.h, native-ufs-suspend=1; under gSlotLock).
static bool gHostHeld = false;
static uint64_t gHoldWaits = 0;

static void hostSlotsInit (unsigned count, IOLock *lock)
{
  gSlotPool.init (count);
  gSlotLock = lock;
}

// Returns the slot to use; *pooled says whether it must be given back.
static UfsSlot hostSlotTake (bool *pooled)
{
  *pooled = false;
  IOLockLock (gSlotLock);
  while (gHostHeld) {
    ++gHoldWaits;
    IOLockSleep (gSlotLock, &gHostHeld, THREAD_UNINT);
  }
  unsigned index;
  const int got = gSlotPool.tryAlloc (false);
  if (got >= 0) {
    index = static_cast<unsigned> (got);
  } else {
    ++gSlotPool.waits;
    UfsSlotWaiter waiter = { nullptr, -1 };
    if (gSlotWaitTail) gSlotWaitTail->next = &waiter; else gSlotWaitHead = &waiter;
    gSlotWaitTail = &waiter;
    while (waiter.slot < 0) IOLockSleep (gSlotLock, &waiter, THREAD_UNINT);
    index = static_cast<unsigned> (waiter.slot);
    if (++gSlotPool.busy > gSlotPool.peak) gSlotPool.peak = gSlotPool.busy;
  }
  IOLockUnlock (gSlotLock);
  *pooled = true;
  return ufsSlot (index);
}

static void hostSlotGive (const UfsSlot &slot, bool pooled)
{
  if (!pooled) return;
  IOLockLock (gSlotLock);
  if (UfsSlotWaiter *waiter = gSlotWaitHead) {
    if (gSlotPool.busy) --gSlotPool.busy;
    gSlotWaitHead = waiter->next;
    if (!gSlotWaitHead) gSlotWaitTail = nullptr;
    waiter->slot = static_cast<int> (slot.index);
    IOLockWakeup (gSlotLock, waiter, true);
  } else {
    gSlotPool.free (slot.index);
  }
  IOLockUnlock (gSlotLock);
}

// The error handler's own slot: the reserved one, or slot 0 when there is only one (the handler saves and restores it).
static UfsSlot hostRecoverySlot (void) { return ufsSlot (gSlotPool.count > 1 ? gSlotPool.recoverySlot : 0); }

// A command the error handler's reset took back, before its second ring: only the OCS and the response are reset; the UPIU, the
// PRDT and the data are as they were sent.
static void hostPrepareRequeue (unsigned index)
{
  const UfsSlot &slot = gSlotGeom[index];
  reinterpret_cast<volatile uint32_t *> (slot.utrd)[2] = 0x0fU;
  memset (slot.ucd + kRspOffset, 0, kPrdtOffset - kRspOffset);
  ufsDmaWmb ();
}

// Atomic non-blocking batch take of `wanted` normal slots; returns false if held, waiters exist, or < wanted free.
static bool hostSlotTryTakeBatch (unsigned wanted, unsigned *outSlots)
{
  if (!wanted) return false;
  IOLockLock (gSlotLock);
  const bool ok = !gHostHeld && !gSlotWaitHead && gSlotPool.tryAllocBatch (wanted, outSlots, false);
  IOLockUnlock (gSlotLock);
  return ok;
}

// Per-slot PRDT storage (allocated once at start off kernel stack and out of kext __DATA;
// 256 PRDs = 4 KiB per slot, owned exclusively while slot is held).
static UfsPrd (*gSlotPrds)[kMaxPrds] = nullptr;

// After a command that did not succeed (UfsAsyncQueue.h ufsRetryVerdict): true when it is sent again, after the queue delay for a BUSY.
static bool hostRetry (IOReturn status, uint32_t scsi, bool live, unsigned *errors, uint64_t t0)
{
  const UfsRetry verdict = ufsRetryVerdict (status == kIOReturnNotReady && (scsi == 0x08 || scsi == 0x28),
                                            status == kIOReturnIOError, live, *errors, hostMicros (mach_absolute_time () - t0));
  if (verdict == UfsRetry::Busy) IOSleep (kUfsQueueDelayMs);
  if (verdict == UfsRetry::Again) ++*errors;
  return verdict != UfsRetry::Final;
}

// The PRDT of a buffer for zero copy: its pages' DMA addresses (hostDmaAddress, supplied by the port; 0 = not reachable), adjacent
// pages merged. 0 when the buffer does not qualify (not page aligned, a partial page, longer than kXferMax, an unreachable page, more
// than kMaxPrds entries): the caller then uses the slot's data area.
static unsigned hostBuildPrds (const void *buffer, uint64_t bytes, UfsPrd *prd)
{
  if (!gZeroCopy || (reinterpret_cast<uintptr_t> (buffer) & 4095) || !bytes || (bytes & 4095) || bytes > kXferMax) return 0;
  unsigned count = 0;
  for (uint64_t at = 0; at < bytes; at += 4096) {
    const uint64_t address = hostDmaAddress (static_cast<const uint8_t *> (buffer) + at);
    if (!address || (address & 4095)) return 0;
    if (count && prd[count - 1].addr + prd[count - 1].bytes == address && prd[count - 1].bytes + 4096 <= kPrdMax) {
      prd[count - 1].bytes += 4096;
    } else {
      if (count == kMaxPrds) return 0;
      prd[count].addr = address; prd[count].bytes = 4096; ++count;
    }
  }
  return count;
}

// Read `blocks` 4096-byte blocks of LUN `lun` starting at `lba` into dst: one command of up to kXferMax straight into dst when it
// qualifies for zero copy, else commands of up to kDataMax through the slot's data area.
static IOReturn hostRead4k (uint8_t lun, uint64_t lba, uint32_t blocks, void *dst, bool *liveOut = nullptr)
{
  if (liveOut) *liveOut = false;
  if (!gHost.ready || !dst || !ufsRangeFitsRead10 (lba, blocks)) {
    return kIOReturnBadArgument;
  }
  if (blocks > kXferMax / 4096) {
    const uint32_t step = kXferMax / 4096;
    for (uint32_t done = 0; done < blocks; done += step) {
      const uint32_t chunk = blocks - done > step ? step : blocks - done;
      bool chunkLive = false;
      IOReturn status = hostRead4k (lun, lba + done, chunk, static_cast<uint8_t *> (dst) + uint64_t (done) * 4096, &chunkLive);
      if (chunkLive && liveOut) *liveOut = true;
      if (status != kIOReturnSuccess) return status;
    }
    return kIOReturnSuccess;
  }
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  UfsPrd *prd = gSlotPrds[slot.index];
  const unsigned prds = hostBuildPrds (dst, uint64_t (blocks) * 4096, prd);
  if (!prds && blocks > kDataMax / 4096) {
    hostSlotGive (slot, pooled);
    const uint32_t step = kDataMax / 4096;
    for (uint32_t done = 0; done < blocks; done += step) {
      const uint32_t chunk = blocks - done > step ? step : blocks - done;
      bool chunkLive = false;
      IOReturn status = hostRead4k (lun, lba + done, chunk, static_cast<uint8_t *> (dst) + uint64_t (done) * 4096, &chunkLive);
      if (chunkLive && liveOut) *liveOut = true;
      if (status != kIOReturnSuccess) return status;
    }
    return kIOReturnSuccess;
  }
  gRootDiagnostic.lba = lba;
  uint8_t cdb[10] = { 0x28, 0, uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                      0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
  uint32_t scsi = 0;
  IOReturn status;
  bool live = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, lun, cdb, 10, 2, blocks * 4096U, kUfsScsiTimeoutUs, &scsi, prds ? prd : nullptr, prds, &live);
    if (!hostRetry (status, scsi, live, &errors, t0)) break;
  }
  if (live && prds && liveOut) *liveOut = true;
  if (status == kIOReturnSuccess && !prds) {
    memcpy (dst, slot.data, blocks * 4096U);
  }
  hostSlotGive (slot, pooled);
  return status;
}

// UniXNU-piano, native-ufs-direct=1: a window read DMAs straight into the client's pages. hostPrdsFromSegments builds the PRDT of
// `bytes` at `offset` of a client buffer from its physical segments (segments(at, &length): the address of byte `at` and how many bytes
// follow contiguously; 0: none). It qualifies only when every segment starts on a page and every piece is whole 4 KiB pages,
// every address is below `limit` (the stream's reach) and the table fits kMaxPrds entries of at most kPrdMax; 0 otherwise
// (the caller then reads through its bounce). Adjacent segments merge.
// When `prd` is nullptr, validates without storing entries (zero stack usage).
template <class Segments>
static unsigned hostPrdsFromSegments (Segments &segments, uint64_t offset, uint64_t bytes, UfsPrd *prd, uint64_t limit)
{
  if (!bytes || (bytes & 4095) || bytes > kXferMax) return 0;
  unsigned count = 0;
  uint64_t prevAddr = 0;
  uint32_t prevBytes = 0;
  for (uint64_t at = 0; at < bytes;) {
    uint64_t length = 0;
    const uint64_t address = segments (offset + at, &length);
    if (!address || (address & 4095) || length < 4096) return 0;
    if (length > bytes - at) length = bytes - at;
    if ((length & 4095) || address >= limit || limit - address < length) return 0;
    for (uint64_t done = 0; done < length;) {
      const uint64_t piece = length - done;
      if (count && prevAddr + prevBytes == address + done && prevBytes < kPrdMax) {
        const uint64_t room = kPrdMax - prevBytes, take = piece < room ? piece : room;
        prevBytes += static_cast<uint32_t> (take);
        if (prd) prd[count - 1].bytes = prevBytes;
        done += take;
      } else {
        if (count == kMaxPrds) return 0;
        const uint64_t take = piece < kPrdMax ? piece : kPrdMax;
        prevAddr = address + done;
        prevBytes = static_cast<uint32_t> (take);
        if (prd) {
          prd[count].addr = prevAddr;
          prd[count].bytes = prevBytes;
        }
        ++count;
        done += take;
      }
    }
    at += length;
  }
  return count;
}

// READ(10) of `blocks` 4096-byte blocks straight into physical segments described by `segments` at `baseOffset`.
// Uses per-slot PRDT storage (zero stack array) and coherent DMA barriers.
template <class Segments>
static IOReturn hostReadSegments (uint8_t lun, uint64_t lba, uint32_t blocks, Segments &segments, uint64_t baseOffset,
                                  uint64_t limit, bool *live = nullptr)
{
  if (live) *live = false;
  if (!gHost.ready || !ufsRangeFitsRead10 (lba, blocks) || blocks > kXferMax / 4096)
    return kIOReturnBadArgument;
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  UfsPrd *prd = gSlotPrds[slot.index];
  const unsigned prds = hostPrdsFromSegments (segments, baseOffset, uint64_t (blocks) * 4096, prd, limit);
  if (!prds) {
    hostSlotGive (slot, pooled);
    return kIOReturnIOError;
  }
  gRootDiagnostic.lba = lba;
  uint8_t cdb[10] = { 0x28, 0, uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                      0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
  uint32_t scsi = 0;
  IOReturn status;
  bool cmdLive = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, lun, cdb, 10, 2, blocks * 4096U, kUfsScsiTimeoutUs, &scsi, prd, prds, &cmdLive);
    if (!hostRetry (status, scsi, cmdLive, &errors, t0)) break;
  }
  if (live) *live = cmdLive;
  hostSlotGive (slot, pooled);
  return status;
}

// ---- Persistent store and log windows ------------------------------------------------------------------------------
// WRITE(10) of `blocks` 4096-byte blocks from src to lba on LUN 0; the range must lie inside one open window.
static IOReturn hostWrite4k (uint8_t lun, uint64_t lba, uint32_t blocks, const void *src, bool fua = true, bool *liveOut = nullptr)
{
  if (liveOut) *liveOut = false;
#if !NATIVE_UFS_DATA_WRITES
  (void) lun; (void) lba; (void) blocks; (void) src; (void) fua;
  return kIOReturnNotWritable;
#else
  if (!gHost.ready || !src || !ufsRangeFitsRead10 (lba, blocks) || blocks > kXferMax / 4096 || lun != 0 ||
      (!gAllowedData.contains (lba, blocks) && !gAllowedNvram.contains (lba, blocks))) {
    return kIOReturnBadArgument;
  }
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  UfsPrd *prd = gSlotPrds[slot.index];
  const unsigned prds = hostBuildPrds (src, uint64_t (blocks) * 4096, prd);
  if (!prds && blocks > kDataMax / 4096) {
    hostSlotGive (slot, pooled);
    for (uint32_t done = 0; done < blocks; done += kDataMax / 4096) {
      const uint32_t chunk = blocks - done > kDataMax / 4096 ? kDataMax / 4096 : blocks - done;
      bool chunkLive = false;
      IOReturn status = hostWrite4k (lun, lba + done, chunk, static_cast<const uint8_t *> (src) + uint64_t (done) * 4096, fua, &chunkLive);
      if (chunkLive && liveOut) *liveOut = true;
      if (status != kIOReturnSuccess) return status;
    }
    return kIOReturnSuccess;
  }
  gRootDiagnostic.lba = lba;
  if (!prds) memcpy (slot.data, src, blocks * 4096U);
  uint8_t cdb[10] = { 0x2a, uint8_t (fua ? 0x08 : 0), uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                      0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
  uint32_t scsi = 0;
  IOReturn status;
  bool live = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, 0, cdb, 10, 1, blocks * 4096U, kUfsScsiTimeoutUs, &scsi, prds ? prd : nullptr, prds, &live);
    if (!hostRetry (status, scsi, live, &errors, t0)) break;
  }
  if (live && prds && liveOut) *liveOut = true;
  hostSlotGive (slot, pooled);
  return status;
#endif
}

// SYNCHRONIZE CACHE(10) for LUN 0 on `slot` (based on lenzhang/UniXNU-xiaomipad8pro 223b22cc).
static IOReturn hostSyncOn (const UfsSlot &slot, uint32_t timeoutUs = kUfsScsiTimeoutUs)
{
  uint8_t cdb[10] = { 0x35 };
  uint32_t scsi = 0;
  IOReturn status;
  bool live = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, 0, cdb, 10, 0, 0, timeoutUs, &scsi, nullptr, 0, &live);
    if (!hostRetry (status, scsi, live, &errors, t0)) break;
  }
  return status;
}

static IOReturn hostSyncCache (void)
{
  if (!gHost.ready || gHost.down || hostAsyncDown ()) return kIOReturnNotReady;
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  const IOReturn status = hostSyncOn (slot);
  hostSlotGive (slot, pooled);
  return status;
}

// Non-blocking asynchronous READ(10)/WRITE(10) on LUN 0: submitter rings the doorbell and
// returns immediately; completion callback runs on a deferred delivery thread and frees the slot.
// Zero per-command heap allocation: public callback and accounting state live directly in gAsyncStoreReqs[slot].
using UfsStorePublicCb = void (*) (void *ctx, int ok, bool live);

struct UfsAsyncStoreReq {
  UfsSlot slot;
  bool pooled = false;
  bool write = false;
  bool fua = false;
  bool physPages = false;
  uint32_t dataBytes = 0;
  unsigned prds = 0;
  void *buffer = nullptr;
  uint8_t cdb[10] = {};
  unsigned errors = 0;
  uint64_t storeT0 = 0;
  UfsStorePublicCb cb = nullptr;
  void *ctx = nullptr;
};
static UfsAsyncStoreReq gAsyncStoreReqs[kSlots];

static void hostStoreAsyncComplete (void *rawCtx, int asyncStatus, uint32_t ocsVal, bool isLive);

static void hostStoreAsyncFinish (UfsAsyncStoreReq *req, IOReturn status, bool live)
{
  if (status == kIOReturnSuccess && !req->write && !req->physPages && !req->prds) {
    memcpy (req->buffer, req->slot.data, req->dataBytes);
  }
  hostAccountStoreOp (req->write, req->storeT0);
  hostCpuQosEnd ();
  UfsStorePublicCb cb = req->cb;
  void *ctx = req->ctx;
  const UfsSlot slot = req->slot;
  const bool pooled = req->pooled;
  hostSlotGive (slot, pooled);
  if (cb) cb (ctx, status == kIOReturnSuccess ? 1 : 0, live);
}

// The same command again on its slot (its PRDT rebuilt for a caller's buffer).
static bool hostStoreAsyncReissue (UfsAsyncStoreReq *req)
{
  const uint32_t dir = req->write ? 1U : 2U;
  uint32_t scsi = 0xffff, ocs = 15;
  UfsPrd *prd = gSlotPrds[req->slot.index];
  unsigned prds = req->prds;
  if (!req->physPages && prds) prds = hostBuildPrds (req->buffer, req->dataBytes, prd);
  if ((req->prds && !prds) || hostScsiPrepare (req->slot, 0, req->cdb, 10, dir, req->dataBytes, prds, &scsi) != kIOReturnSuccess)
    return false;
  uint64_t deadline = 0;
  return hostIssueAsync (req->slot, dir, req->dataBytes, kUfsScsiTimeoutUs, &deadline, &ocs, hostStoreAsyncComplete, req,
                         prds ? prd : nullptr, prds) == kIOReturnSuccess;
}

// A BUSY's queue delay has passed (hostRequeueLater).
static void hostStoreAsyncRetry (UfsAsyncStoreReq *req)
{
  if (!hostStoreAsyncReissue (req)) hostStoreAsyncFinish (req, kIOReturnIOError, false);
}

static void hostStoreAsyncComplete (void *rawCtx, int asyncStatus, uint32_t ocsVal, bool isLive)
{
  auto *req = static_cast<UfsAsyncStoreReq *> (rawCtx);
  uint32_t ocs = 15;
  bool live = false;
  IOReturn status = hostCompleteTransfer (req->slot, asyncStatus, ocsVal, isLive, &ocs, &live);
  uint32_t scsi = 0xffff;
  if (status == kIOReturnSuccess) {
    status = hostScsiCheckResponse (req->slot, 0, req->dataBytes, &scsi);
  }
  if (status != kIOReturnSuccess) {
    // Not in the delivery thread: a BUSY waits for its queue delay on the slot's own thread call.
    switch (ufsRetryVerdict (status == kIOReturnNotReady && (scsi == 0x08 || scsi == 0x28), status == kIOReturnIOError, live,
                             req->errors, hostMicros (mach_absolute_time () - req->storeT0))) {
      case UfsRetry::Busy: hostRequeueLater (req->slot.index); return;
      case UfsRetry::Again:
        ++req->errors;
        if (hostStoreAsyncReissue (req)) return;
        status = kIOReturnIOError;
        break;
      case UfsRetry::Final: break;
    }
  }
  hostStoreAsyncFinish (req, status, live);
}

static IOReturn hostStoreSubmitAsync (bool write, bool fua, uint64_t lba, uint32_t blocks, void *buf,
                                      UfsStorePublicCb cb, void *ctx)
{
  if (!gHost.ready || gHost.down || hostAsyncDown ()) return kIOReturnNotReady;
  if (!cb || !buf || !ufsRangeFitsRead10 (lba, blocks) || blocks > kXferMax / 4096) return kIOReturnBadArgument;
  if (write) {
#if !NATIVE_UFS_DATA_WRITES
    return kIOReturnNotWritable;
#else
    if (!gAllowedData.contains (lba, blocks)) return kIOReturnNotWritable;
#endif
  }
  const uint32_t dataBytes = blocks * 4096U;
  if (!hostInterruptMode ()) {
    const uint64_t t0 = mach_absolute_time ();
    bool live = false;
    IOReturn status = write ? hostWrite4k (0, lba, blocks, buf, fua, &live) : hostRead4k (0, lba, blocks, buf, &live);
    hostAccountStoreOp (write, t0);
    cb (ctx, status == kIOReturnSuccess ? 1 : 0, live);
    return kIOReturnSuccess;
  }
  bool pooled = false;
  const UfsSlot slot = hostSlotTake (&pooled);
  UfsPrd *prd = gSlotPrds[slot.index];
  const unsigned prds = hostBuildPrds (buf, dataBytes, prd);
  // Single-command async requires zero-copy PRDs beyond kDataMax; report Unsupported so
  // callers fall back to the chunked synchronous path instead of flagging a store error.
  if (!prds && dataBytes > kDataMax) {
    hostSlotGive (slot, pooled);
    return kIOReturnUnsupported;
  }
  UfsAsyncStoreReq &req = gAsyncStoreReqs[slot.index];
  req.slot = slot;
  req.pooled = pooled;
  req.write = write;
  req.fua = fua;
  req.physPages = false;
  req.dataBytes = dataBytes;
  req.prds = prds;
  req.buffer = buf;
  req.errors = 0;
  req.storeT0 = mach_absolute_time ();
  req.cb = cb;
  req.ctx = ctx;
  req.cdb[0] = write ? 0x2a : 0x28;
  req.cdb[1] = (write && fua) ? 0x08 : 0x00;
  req.cdb[2] = static_cast<uint8_t> (lba >> 24);
  req.cdb[3] = static_cast<uint8_t> (lba >> 16);
  req.cdb[4] = static_cast<uint8_t> (lba >> 8);
  req.cdb[5] = static_cast<uint8_t> (lba);
  req.cdb[6] = 0;
  req.cdb[7] = static_cast<uint8_t> (blocks >> 8);
  req.cdb[8] = static_cast<uint8_t> (blocks);
  req.cdb[9] = 0;
  gRootDiagnostic.lba = lba;
  if (write && !prds) memcpy (slot.data, buf, dataBytes);
  uint32_t scsi = 0xffff, ocs = 15;
  uint64_t deadline = 0;
  hostCpuQosBegin ();
  IOReturn status = hostScsiPrepare (slot, 0, req.cdb, 10, write ? 1U : 2U, dataBytes, prds, &scsi);
  if (status == kIOReturnSuccess) {
    status = hostIssueAsync (slot, write ? 1U : 2U, dataBytes, kUfsScsiTimeoutUs, &deadline, &ocs,
                             hostStoreAsyncComplete, &req, prds ? prd : nullptr, prds);
  }
  if (status != kIOReturnSuccess) {
    hostCpuQosEnd ();
    hostSlotGive (slot, pooled);
    return status;
  }
  return kIOReturnSuccess;
}

// Atomic all-or-nothing non-blocking zero-copy batch submission directly into client physical pages.
// Splits `totalBlocks` uniformly into commands of up to kXferMax (1 MiB, up to 256 PRDs each).
// Returns:
//   -1 : refused before any doorbell (slots busy, segments unaligned/unreachable, > kMaxBatchCmds); caller falls back cleanly
//    0 : transport/bounds error before any doorbell
//   >0 : number of sub-commands submitted (each will invoke `cb` once)
static constexpr unsigned kMaxBatchCmds = 8;
template <class Segments>
static int hostStoreSubmitPagesBatchAsync (bool write, bool fua, uint64_t baseLba, uint32_t totalBlocks,
                                           Segments &segments, uint64_t baseOffset,
                                           UfsStorePublicCb cb, void *ctx)
{
  if (!gHost.ready || gHost.down || hostAsyncDown ()) return 0;
  if (!cb || !ufsRangeFitsRead10 (baseLba, totalBlocks)) return 0;
  if (write) {
#if !NATIVE_UFS_DATA_WRITES
    return 0;
#else
    if (!gAllowedData.contains (baseLba, totalBlocks)) return 0;
#endif
  }
  if (!hostInterruptMode () || !gDmaLimit) return -1;
  const uint32_t maxBlocks = kXferMax / 4096;
  const unsigned numCmds = (totalBlocks + maxBlocks - 1U) / maxBlocks;
  if (numCmds > kMaxBatchCmds) return -1;

  unsigned slotIdx[kMaxBatchCmds];
  if (!hostSlotTryTakeBatch (numCmds, slotIdx)) return -1;

  unsigned prdCounts[kMaxBatchCmds];
  uint32_t chunkBlocks[kMaxBatchCmds];
  uint32_t doneBlocks = 0;
  for (unsigned c = 0; c < numCmds; ++c) {
    const uint32_t n = (totalBlocks - doneBlocks) > maxBlocks ? maxBlocks : (totalBlocks - doneBlocks);
    chunkBlocks[c] = n;
    prdCounts[c] = hostPrdsFromSegments (segments, baseOffset + uint64_t (doneBlocks) * 4096,
                                         uint64_t (n) * 4096, gSlotPrds[slotIdx[c]], gDmaLimit);
    if (!prdCounts[c]) {
      for (unsigned j = 0; j < numCmds; ++j) hostSlotGive (ufsSlot (slotIdx[j]), true);
      return -1;
    }
    doneBlocks += n;
  }

  int submitted = 0;
  doneBlocks = 0;
  const uint32_t dir = write ? 1U : 2U;
  for (unsigned c = 0; c < numCmds; ++c) {
    const UfsSlot slot = ufsSlot (slotIdx[c]);
    const uint32_t n = chunkBlocks[c];
    const uint32_t dataBytes = n * 4096U;
    const uint64_t lba = baseLba + doneBlocks;
    UfsPrd *prd = gSlotPrds[slot.index];

    UfsAsyncStoreReq &req = gAsyncStoreReqs[slot.index];
    req.slot = slot;
    req.pooled = true;
    req.write = write;
    req.fua = fua;
    req.physPages = true;
    req.dataBytes = dataBytes;
    req.prds = prdCounts[c];
    req.buffer = nullptr;
    req.errors = 0;
    req.storeT0 = mach_absolute_time ();
    req.cb = cb;
    req.ctx = ctx;
    req.cdb[0] = write ? 0x2a : 0x28;
    req.cdb[1] = (write && fua) ? 0x08 : 0x00;
    req.cdb[2] = static_cast<uint8_t> (lba >> 24);
    req.cdb[3] = static_cast<uint8_t> (lba >> 16);
    req.cdb[4] = static_cast<uint8_t> (lba >> 8);
    req.cdb[5] = static_cast<uint8_t> (lba);
    req.cdb[6] = 0;
    req.cdb[7] = static_cast<uint8_t> (n >> 8);
    req.cdb[8] = static_cast<uint8_t> (n);
    req.cdb[9] = 0;
    gRootDiagnostic.lba = lba;

    uint32_t scsi = 0xffff, ocs = 15;
    uint64_t deadline = 0;
    hostCpuQosBegin ();
    IOReturn status = hostScsiPrepare (slot, 0, req.cdb, 10, dir, dataBytes, prdCounts[c], &scsi);
    if (status == kIOReturnSuccess) {
      status = hostIssueAsync (slot, dir, dataBytes, kUfsScsiTimeoutUs, &deadline, &ocs,
                               hostStoreAsyncComplete, &req, prd, prdCounts[c]);
    }
    if (status != kIOReturnSuccess) {
      hostCpuQosEnd ();
      for (unsigned j = c; j < numCmds; ++j) hostSlotGive (ufsSlot (slotIdx[j]), true);
      return submitted;
    }
    ++submitted;
    doneBlocks += n;
  }
  return submitted;
}

// UNMAP (RootUnmap.h) of `blocks` blocks at `lba` on LUN 0, one descriptor; hostIssue confines it to the store window's page area.
// The timeout is Linux's for UNMAP (sd.c sd_setup_unmap_cmnd: SD_TIMEOUT, 30 s): a large unmap may take the device a while, and a
// command that times out stops the controller for every LUN (hostAwait).
static constexpr uint32_t kUnmapTimeoutUs = 30000000;
static IOReturn hostUnmap4k (uint64_t lba, uint32_t blocks, uint32_t *scsi)
{
  *scsi = 0xffff;
#if !NATIVE_UFS_DATA_WRITES
  (void) lba; (void) blocks;
  return kIOReturnNotWritable;
#else
  if (!gHost.ready || !blocks) return kIOReturnBadArgument;
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  gRootDiagnostic.lba = lba;
  uint8_t cdb[10];
  ufsUnmapCommand (cdb, slot.data, lba, blocks);
  IOReturn status;
  bool live = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, 0, cdb, 10, 1, kUfsUnmapListBytes, kUnmapTimeoutUs, scsi, nullptr, 0, &live);
    if (!hostRetry (status, *scsi, live, &errors, t0)) break;
  }
  hostSlotGive (slot, pooled);
  return status;
#endif
}

#if NATIVE_UFS_DATA_WRITES   // only native_ufs_store_unmap_open's probe uses it
// A command that reads at most `bytes` (a multiple of 4, at most kDataMax) into dst on a pooled slot, taking a short answer:
// *got the bytes received. For the run-time probes (READ CAPACITY(16), INQUIRY); BUSY is retried as for reads.
static IOReturn hostScsiReadShort (uint8_t lun, const uint8_t *cdb, unsigned cdbLength, uint32_t bytes, void *dst, uint32_t *got,
                                   uint32_t *scsi)
{
  *got = 0;
  *scsi = 0xffff;
  if (!gHost.ready || !dst || !bytes || bytes > kDataMax || (bytes & 3)) return kIOReturnBadArgument;
  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  IOReturn status;
  bool live = false;
  unsigned errors = 0;
  for (const uint64_t t0 = mach_absolute_time ();;) {
    status = hostScsiDir (slot, lun, cdb, cdbLength, 2, bytes, 1000000, scsi, nullptr, 0, &live, got);
    if (!hostRetry (status, *scsi, live, &errors, t0)) break;
  }
  if (status == kIOReturnSuccess) memcpy (dst, slot.data, *got);
  else *got = 0;
  hostSlotGive (slot, pooled);
  return status;
}
#endif
