/* SPDX-License-Identifier: MIT */
/* The A830 orchestrator (ARCHITECTURE 3.4, IMPLEMENTATION_PLAN M0-M13): S0..S10 on the device object g830, every failure
 * recorded as stage, step, reason, IOReturn and the register touched, no retry but the GMU cold boot of S5, nothing published
 * unless every stage before S9 succeeded. It also binds the operations the power state machine (A830PowerState) and the
 * recovery (A830Recovery) run later: the same stage bodies, re-entered without the once-per-boot parts. */
#include "Adreno830Start.h"
#include "Adreno830Status.h"
#include "A830Regs.h"
#include "A830CxGate.h"
#include "A830Votes.h"
#include "A830Smmu.h"
#include "A830GmuFirmware.h"
#include "A830Gmu.h"
#include "A830Hfi.h"
#include "A830Clock.h"
#include "A830Cp.h"
#include "A830Zap.h"
#include "A830Irq.h"
#include "A830Fence.h"
#include "A830SelfTest.h"
#include "A830PowerState.h"
#include "A830Recovery.h"
#include "A830Dcvs.h"
#include <stdarg.h>
#include <Adreno830OppMax.h>
#include "A830Idle.h"
#include "A830Suspend.h"
#include "Sm8750BandwidthVotes.h"
#include "A830Trace.h"
#include "GpuUserClient.h"
#include "NativeAdrenoFirmware.h"
#include "NativeAdrenoGmuContext.h"
#include "NativeAdrenoGmuMemory.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoKernelTime.h"
#include "NativeAdrenoRing.h"
#include "Sm8750AossQmp.h"
#include "Sm8750Tsens.h"
#include <string.h>
#ifdef ADRENO830_HOST_TEST
#include <new>
#endif

#ifndef ADRENO830_HOST_TEST
#include <IOKit/IOLib.h>
#include <LogLine.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>
#endif

/* The board's console lines for a hang verdict; none without the board (the host tests). */
extern "C" __attribute__((weak)) void adreno830_board_hang_snapshot(const A830HangSnapshot *) {}
/* The idle policy's board hooks (A830Idle.h): mode 0 and no line without the board (the host tests). */
extern "C" __attribute__((weak)) void adreno830_board_idle(A830IdleConfig *) {}
extern "C" __attribute__((weak)) void adreno830_board_idle_event(const A830IdleEvent *) {}
static A830IdleConfig gIdle;   /* sm8750-gpu-idle and its knobs (the board's), filled by bindPower */
/* The kernel-wide secure-call lock (UniXNU-piano package/include/Sm8750ScmLock.h): the board takes (1) and gives (0) one hold; a
 * no-op without the board (the host tests). Held around every yielding SCM request and once around the ZAP's PAS sequence. */
extern "C" __attribute__((weak)) void adreno830_board_scm_hold(int) {}

/* An A830Irq window the bring-up trace forwards to (A830Trace.h): the window as bound, and its id for the lines. */
struct A830TraceMmio {A830Mmio raw;unsigned window;};

/* ===== The device object (ARCHITECTURE 2.3) ======================================================================== */
struct Adreno830Device {
    const Adreno830Board *board;
    Adreno830Mmio win[A830WinCount];
    Adreno830Failure failure;
    uint64_t started_us;
    bool started,running;
    /* S0 */
    Sm8750RpmhResources rpmh;
    Sm8750SocInfo soc;
    uint32_t speed_bin;                 /* A830VotesNoFuse when the fuse read failed */
    Sm8750GpuLevelTable levels;
    A830VoteTables votes;
    Adreno830OppMax oppMax;
    A830GmuBlocks gmu_blocks;
    /* S1/S2 */
    Sm8750RpmhIo cmd_db_io,drv2_io;
    Sm8750RpmhHost host;
    Sm8750GpuPowerIo power_io;
    Sm8750GpuPowerTrace power;
    Sm8750AossQmpIo qmp_msgram,qmp_ipcc;
    Sm8750AossQmp qmp;
    bool acd_ready,acd_running;         /* P3: the AOP was told ACD is on (QMP val 1) / the GMU acknowledged the ACD table */
    Sm8750ScmOps scm_ops;
    Sm8750Scm scm;
    void *scm_mutex;
    /* S3 */
    A830SmmuMmio smmu_mmio;
    ArmSmmu4KIo smmu_io;
    ArmSmmu4KIo smmu_raw;               /* pagani-gpu-trace: the io A830SmmuBindMmio bound, which smmu_io forwards to */
    A830Smmu smmu;
    void *smmu_fault_call;
    uint32_t fault_lines;               /* the bottom half's: A830SmmuFaultLine this boot */
    bool smmu_claimed;
    NativeAdrenoGmuMemory gmu_memory;
    NativeAdrenoGmuContext gmu_context;
    NativeAdrenoGpuContext gpu_context;
    NativeAdrenoGpuBuffer buffers[GpuBufferCount];
    NativeAdrenoGmuContextReport gmu_report,gpu_report;
    /* S4/S5 */
    A830GmuMmio gmu_mmio;
    A830GmuIo gmu_io;
    A830GmuIo gmu_raw;                  /* pagani-gpu-trace: the io A830GmuBindMmio bound, which gmu_io forwards to */
    A830GmuOs gmu_os;
    A830GmuIrqOps gmu_irq_ops;
    A830GmuHooks gmu_hooks;
    A830GmuGxVoter gx_voter;
    A830CxMisc cx_timer;
    A830Gmu gmu;
    A830HfiIo hfi_io;
    A830Hfi hfi;
    void *hfi_mutex;
    bool gmu_bound,hfi_initialized,floor_done;
    uint8_t level,bus;                  /* the M9 vote of S5 */
    /* S6/S7 */
    A830Rings rings;
    A830CpIo cp_io;
    A830CpSmmu cp_smmu;
    A830Cp cp;
    void *mmio_mutex;
    A830Zap zap;
    /* S8 */
    A830Irq irq;
    A830TraceMmio irq_windows[3];       /* pagani-gpu-trace: the GPU, GMU and CX_MISC windows A830Irq gets, as bound */
    A830Fence fence;
    GpuMemory probe;                    /* the self-test's page */
    GpuRange probe_range;
    A830SelfTestReport selftest;
    /* S9 */
    GpuDevice gpu;
    uint64_t budget_bytes;
    bool published;
    /* S10 */
    A830PowerIo power_win;
    A830PowerEnv power_env;
    A830PowerOps power_ops;
    A830RecoveryOps recovery_ops;
    A830PowerState power_state;
    A830Recovery recovery;
    A830Dcvs dcvs;
    Sm8750TsensIo tsens_io;
    void *power_mutex;
    char power_event;
    bool power_bound;
};

/* The AOSS QMP channel's owner word, one message at a time across the kexts that write its msgram (0 free, else the holder's tag);
 * the other kexts import this copy (Sm8750Gpu is their library). A holder keeps it for one send, which the AOP answers or the sender
 * gives up on within its own timeouts (Linux qcom_aoss qmp_send: HZ), so a taker waits for it without a deadline of its own and
 * never writes the msgram without it. Whoever gives it back wakes the word (thread_wakeup on its address). */
extern "C" {__attribute__((weak)) volatile uint32_t sm8750_aoss_qmp_owner;}
namespace {
const Adreno830Os &os();
void qmpTake()
{
    for(;;) {
        uint32_t expected=0;
        if(__atomic_compare_exchange_n(&sm8750_aoss_qmp_owner,&expected,uint32_t(Sm8750RpmhLockOwnerGpu),false,__ATOMIC_ACQUIRE,
                                       __ATOMIC_RELAXED))return;
        os().wait_until(const_cast<uint32_t *>(&sm8750_aoss_qmp_owner),
                        [](void *) {return __atomic_load_n(&sm8750_aoss_qmp_owner,__ATOMIC_ACQUIRE)==0;},nullptr,0);
    }
}
void qmpGive()
{
    __atomic_store_n(&sm8750_aoss_qmp_owner,0u,__ATOMIC_RELEASE);
    os().wake(const_cast<uint32_t *>(&sm8750_aoss_qmp_owner));
}
}
namespace {
Adreno830Device g830;
/* The cmd-db snapshot: 128 KiB, static storage (never a stack object: XNU kernel stacks are 16 KiB, ARCHITECTURE 4.1.1). */
#if !defined(ADRENO830_HOST_TEST)
/* UniXNU-piano (k27 native kext): a one-time heap allocation instead (Sm8750Rpmh.h allows either). The k27 kernel collection places a
 * native kext's __DATA in the gaps of the collection's __DATA, and the largest one is about 166 KiB: the snapshot would not fit with the
 * rest of the driver. adreno830_start allocates it before S0; it is never freed. */
Sm8750CmdDb *cmdDbHeap;
#define cmdDbSnapshot (*cmdDbHeap)
#else
Sm8750CmdDb cmdDbSnapshot;
#endif

/* ===== Kernel services ============================================================================================== */
#ifndef ADRENO830_HOST_TEST

uint64_t kNowUs()
{
    uint64_t ns=0;
    absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
    return ns/1000;
}
void kDelayUs(uint32_t us) {IODelay(us);}
void kSleepUs(uint32_t us)
{
    if(us>=1000)IOSleep(us/1000);
    if(us%1000)IODelay(us%1000);
}
struct KernelMap {volatile void *va;IOMemoryMap *map;};
KernelMap kernelMaps[48];
volatile void *kMap(uint64_t phys,uint64_t bytes,uint32_t mode)
{
    IODeviceMemory *memory=IODeviceMemory::withRange(phys,bytes);
    if(!memory)return nullptr;
    IOMemoryMap *map=memory->map(kIOMapAnywhere|(mode==Adreno830MapWriteCombined?kIOMapWriteCombineCache:kIOMapInhibitCache));
    memory->release();
    if(!map)return nullptr;
    volatile void *va=reinterpret_cast<volatile void *>(map->getVirtualAddress());
    for(auto &slot:kernelMaps)
        if(!slot.map) {slot={va,map};return va;}
    map->release();   /* more windows than slots: refuse rather than lose track of a mapping */
    return nullptr;
}
void kUnmap(volatile void *va,uint64_t)
{
    for(auto &slot:kernelMaps)
        if(slot.map && slot.va==va) {slot.map->release();slot={};return;}
}
void *kMutexAlloc() {return IOLockAlloc();}
void kMutexLock(void *mutex) {IOLockLock(static_cast<IOLock *>(mutex));}
void kMutexUnlock(void *mutex) {IOLockUnlock(static_cast<IOLock *>(mutex));}
void kWait(const void *event,uint32_t timeout_us)
{
    if(assert_wait_timeout(event_t(const_cast<void *>(event)),THREAD_UNINT,timeout_us,NSEC_PER_USEC)==THREAD_WAITING)
        thread_block(THREAD_CONTINUE_NULL);
}
void kWake(const void *event) {thread_wakeup(event_t(const_cast<void *>(event)));}
void kWaitUntil(const void *event,bool (*ready)(void *),void *argument,uint64_t deadline_us)
{
    uint64_t deadline=0;
    if(deadline_us)nanoseconds_to_absolutetime(deadline_us*1000,&deadline);
    if(assert_wait_deadline(event_t(const_cast<void *>(event)),THREAD_UNINT,deadline)!=THREAD_WAITING)return;
    if(ready(argument)) {clear_wait(current_thread(),THREAD_AWAKENED);return;}
    thread_block(THREAD_CONTINUE_NULL);
}
struct KernelBody {void (*body)(void *);void *argument;};
KernelBody kernelBodies[4];
void kThreadEntry(void *parameter,wait_result_t)
{
    KernelBody *slot=static_cast<KernelBody *>(parameter);
    slot->body(slot->argument);
}
IOReturn kThreadStart(void (*body)(void *),void *argument)
{
    for(auto &slot:kernelBodies)
        if(!slot.body) {
            slot={body,argument};
            thread_t thread=nullptr;
            if(kernel_thread_start(kThreadEntry,&slot,&thread)!=KERN_SUCCESS) {slot={};return kIOReturnNoResources;}
            thread_deallocate(thread);
            return kIOReturnSuccess;
        }
    return kIOReturnNoResources;
}
KernelBody kernelCalls[8];
void kCallEntry(thread_call_param_t param0,thread_call_param_t)
{
    KernelBody *slot=static_cast<KernelBody *>(param0);
    slot->body(slot->argument);
}
void *kCallAllocate(void (*function)(void *),void *argument)
{
    for(auto &slot:kernelCalls)
        if(!slot.body) {
            slot={function,argument};
            thread_call_t call=thread_call_allocate_with_options(kCallEntry,&slot,THREAD_CALL_PRIORITY_KERNEL_HIGH,
                                                                 THREAD_CALL_OPTIONS_ONCE);
            if(!call)slot={};
            return call;
        }
    return nullptr;
}
void kCallEnter(void *call) {if(call)thread_call_enter(static_cast<thread_call_t>(call));}
uintptr_t kIrqDisable() {return uintptr_t(ml_set_interrupts_enabled(FALSE));}
void kIrqRestore(uintptr_t state) {ml_set_interrupts_enabled(boolean_t(state));}

const Adreno830Os kernelOs={kNowUs,kDelayUs,kSleepUs,kMap,kUnmap,Sm8750ScmSmcInstruction,kMutexAlloc,kMutexLock,kMutexUnlock,
    kWait,kWake,kWaitUntil,kThreadStart,kCallAllocate,kCallEnter,armcpu_spi_attach,armcpu_spi_disable,armcpu_spi_enable,armcpu_spi_count,
    NativeAdrenoKernelTime::counter,kIrqDisable,kIrqRestore};
const Adreno830Os *osTable=&kernelOs;
#else
const Adreno830Os *osTable=nullptr;
#endif
const Adreno830Os &os() {return *osTable;}

/* ===== Small helpers ================================================================================================ */
uint64_t nowUs() {return osTable && osTable->now_us?osTable->now_us():0;}

/* ===== Bring-up register trace (pagani-gpu-trace, A830Trace.h, ARCHITECTURE 8.7) ====================================
 * Every table the orchestrator binds for the modules ends in rd/wr below, in the SMMU, GMU and A830Irq windows it wraps
 * when the trace may run, or in the SMC it wraps: while a scope is open (adreno830_start, a power or recovery operation)
 * each access gets its line before it is made. Outside a scope an access costs one relaxed load more; with the trace off
 * for the boot (pagani-gpu-trace=0, or no ramoops log) the SMMU, GMU, A830Irq and SMC tables are bound as before. */
const char *const traceNames[A830WinCount+1]={"GPU","RSCC","DBGC","CXM","GMU","GMUAO","GPUCC","GCC","SMMU","CMDDB","SMEM",
    "ZAP","QFP","DRV2","AOSS","IPCC","TSNS","SCM"};
static_assert(A830WinCount==17 && A830WinTsensTm==16,"one line name per window, in Adreno830WindowId order");
constexpr unsigned TraceScm=A830WinCount;
/* Memory-like inputs of S0 (cmd-db and SMEM copied word by word, qfprom read once) and the ZAP region get no lines. */
constexpr uint32_t TraceQuietWindows=1u<<A830WinCmdDb|1u<<A830WinSmem|1u<<A830WinQfprom|1u<<A830WinZap;
constexpr int TraceStatusStep=-1;   /* a line carries adreno830_status.step */
A830Trace tracer;
bool traceAllowed;          /* adreno830_start: pagani-gpu-trace 1 or 2 and BootProgress's ramoops log runs */
uint32_t traceDepth;        /* open scopes (the bring-up, power and recovery operations): lines only while non-zero */
uint32_t traceLockWord;     /* serialises the tracer (thread context only, interrupts off while held) */
uint32_t traceQuiet;        /* non-zero: a timing-critical window, its accesses get no line (a note says so) */
uint32_t traceDrops;        /* lines lost to the lock */
uint64_t traceOpened;       /* nowUs() when adreno830_start opened the trace */

bool traceLive() {return __atomic_load_n(&traceDepth,__ATOMIC_RELAXED)!=0;}
/* Lines come from thread context only (the GMU, SMMU and GPU top halves and the SCM wait-queue interrupt use the same
 * tables) and never from a quiet window. */
bool traceHere()
{
#ifndef ADRENO830_HOST_TEST
    if(ml_at_interrupt_context())return false;
#endif
    return !__atomic_load_n(&traceQuiet,__ATOMIC_RELAXED);
}
void traceSink(const char *line) {boot_progress_trace(line);}
/* UniXNU-piano: the board's synchronous trace (sm8750-gpu-trace=3, board/Sm8750Gpu.cpp) prints the lines the sink took here, after the
 * tracer's lock is given back (interrupts as the caller had them) and before the access is made. Weak no-op without a board. */
extern "C" __attribute__((weak)) void boot_progress_trace_sync(void) {}
/* The tracer's lock: interrupts off on this CPU (the holder is never preempted), a bounded spin, the line dropped after. */
class TraceLock {
    uintptr_t irq_;
    bool held_;
public:
    TraceLock():irq_(osTable && osTable->irq_disable?osTable->irq_disable():0),held_(false)
    {
        for(uint32_t spin=0;spin<(1u<<20);++spin)
            if(!__atomic_exchange_n(&traceLockWord,1u,__ATOMIC_ACQUIRE)) {held_=true;return;}
        __atomic_fetch_add(&traceDrops,1u,__ATOMIC_RELAXED);
    }
    ~TraceLock()
    {
        if(held_)__atomic_store_n(&traceLockWord,0u,__ATOMIC_RELEASE);
        if(osTable && osTable->irq_restore)osTable->irq_restore(irq_);
    }
    TraceLock(const TraceLock &)=delete;
    TraceLock &operator=(const TraceLock &)=delete;
    bool held() const {return held_;}
};
/* An access of block (a window id, or TraceScm) about to be made: its line, unless counted in a run. The token goes to
 * traceValue once a read or an SMC returned. step: the status step, or the power-up step of Sm8750GpuPowerOn/Off. */
A830TraceToken traceAccess(unsigned block,char op,uint64_t address,uint64_t value,int step=TraceStatusStep,uint64_t arg2=0,
                           uint64_t arg3=0)
{
    if((block<A830WinCount && (TraceQuietWindows>>block&1u)) || !traceHere())return {};   /* cmd-db: 32768 reads in S0 */
    A830TraceToken token={};
    {
        TraceLock lock;
        if(!lock.held())return {};
        const uint8_t stage=adreno830_status.stage;
        const uint16_t now=step<0?adreno830_status.step:uint16_t(step);
        token=tracer.access(stage,now,uint8_t(block),op,address,value,arg2,arg3);
    }
    if(token.logged)boot_progress_trace_sync();   /* UniXNU-piano: the access's line on the console before the access */
    return token;
}
void traceValue(const A830TraceToken &token,uint64_t value,uint64_t result1=0,uint64_t result2=0)
{
    if(!token.op)return;
    TraceLock lock;
    if(lock.held())tracer.value(token,value,result1,result2);
}
/* g<S>.<step> note <text>[ <v1>[ <v2>]]. */
void traceNote(const char *text,unsigned values=0,uint64_t v1=0,uint64_t v2=0)
{
    if(!traceLive() || !traceHere())return;
    TraceLock lock;
    if(lock.held())tracer.note(adreno830_status.stage,adreno830_status.step,text,values,v1,v2);
}
/* g3.<step> note gpu aperture <state> x0=<x0>: the CP_SMMU_APERTURE outcome (A830Smmu::apertureState: 0 not run, 1 granted, 2
 * refused) and the x0 the SMC returned (hex, as every trace value), once per boot at the end of S3 (M14 P0). */
void traceAperture(uint32_t state,int64_t x0)
{
    char text[40]="gpu aperture ";
    unsigned n=13;
    text[n++]=char('0'+(state<9?state:9));
    for(const char *p=" x0=";*p;)text[n++]=*p++;
    char digits[16];
    unsigned count=0;
    uint64_t value=uint64_t(x0);
    do {digits[count++]="0123456789abcdef"[value&15];value>>=4;} while(value);
    while(count)text[n++]=digits[--count];
    text[n]=0;
    traceNote(text);
}
void traceStageBegin(uint8_t stage)
{
    if(!traceLive() || !traceHere())return;
    const uint64_t now=nowUs();
    TraceLock lock;
    if(lock.held())tracer.stageBegin(stage,adreno830_stage_name(stage),now);
}
void traceStageEnd(uint8_t stage,IOReturn result,const Adreno830Failure &failure,uint64_t elapsed_us,bool stopped)
{
    if(!traceLive() || !traceHere())return;
    TraceLock lock;
    if(!lock.held())return;
    const uint8_t outcome=result!=kIOReturnSuccess?A830TraceFail:stopped?A830TraceStop:A830TraceOk;
    tracer.stageEnd(stage,adreno830_stage_name(stage),outcome,uint32_t(result),failure.step,failure.reason,failure.reg,
                    failure.value,elapsed_us);
}
/* adreno830_start: the trace runs for this boot when the board asks for it (pagani-gpu-trace 1, or 2 for a line per
 * access) and BootProgress's ramoops log runs; the bring-up is the first scope. */
void traceOpen(const Adreno830Board *board)
{
    const bool known=board && board->magic==Adreno830BoardMagic && board->version==Adreno830BoardVersion;
    const uint32_t level=known?board->knobs.trace:0;
    traceAllowed=(level==1 || level==2) && boot_progress_trace_enabled()!=0;
    if(!traceAllowed)return;
    traceOpened=nowUs();
    {
        TraceLock lock;
        tracer.begin(traceSink,traceNames,A830WinCount+1,level==2);
        if(lock.held())tracer.opened(0,board->knobs.stop,traceOpened);
    }
    __atomic_fetch_add(&traceDepth,1u,__ATOMIC_ACQ_REL);
}
void traceClose(IOReturn result)
{
    if(!traceAllowed)return;
    const uint64_t now=nowUs();
    {
        TraceLock lock;
        if(lock.held())tracer.closed(uint32_t(result),now-traceOpened,__atomic_load_n(&traceDrops,__ATOMIC_RELAXED));
    }
    __atomic_fetch_sub(&traceDepth,1u,__ATOMIC_ACQ_REL);
}
/* A scope of its own after the bring-up ("g op <name> begin/end"): open returns its start time; every open is closed once. */
uint64_t traceOpOpen(const char *name)
{
    __atomic_fetch_add(&traceDepth,1u,__ATOMIC_ACQ_REL);
    const uint64_t begin=nowUs();
    if(traceHere()) {
        TraceLock lock;
        if(lock.held())tracer.operation(name,true,0,0);
    }
    return begin;
}
void traceOpClose(const char *name,uint64_t begin,IOReturn result)
{
    const uint64_t now=nowUs();
    if(traceHere()) {
        TraceLock lock;
        if(lock.held())tracer.operation(name,false,uint32_t(result),now-begin);
    }
    __atomic_fetch_sub(&traceDepth,1u,__ATOMIC_ACQ_REL);
}
/* A power or recovery operation re-running a stage body (A830PowerOps, A830RecoveryOps). */
class TraceScope {
    const char *name_;
    uint64_t begin_;
    bool open_;
public:
    explicit TraceScope(const char *name):name_(name),begin_(0),open_(traceAllowed)
    {
        if(open_)begin_=traceOpOpen(name_);
    }
    TraceScope(const TraceScope &)=delete;
    TraceScope &operator=(const TraceScope &)=delete;
    IOReturn end(IOReturn result)
    {
        if(open_) {open_=false;traceOpClose(name_,begin_,result);}
        return result;
    }
    ~TraceScope() {end(kIOReturnSuccess);}
};
/* A whole recovery (A830Recovery, under the power mutex): from its gate going to Recovering to Open or Lost, so its own
 * accesses between the operations (the hang capture, RBBM_INT_0_MASK, the GBIF halt) get lines too. */
bool traceRecovering;
uint64_t traceRecoveryBegin;
void traceRecoveryGate(uint8_t gate)
{
    if(!traceAllowed)return;
    if(gate==A830GateRecovering) {
        if(!traceRecovering) {traceRecovering=true;traceRecoveryBegin=traceOpOpen("recovery");}
    } else if(traceRecovering) {
        traceRecovering=false;
        traceOpClose("recovery",traceRecoveryBegin,gate==A830GateOpen?kIOReturnSuccess:A830ReturnNotResponding);
    }
}
/* A timing-critical window (the CX timer seed measures its own writes with interrupts off): a note, no lines inside, a
 * note with what it returned. */
class TraceQuiet {
public:
    explicit TraceQuiet(const char *what)
    {
        traceNote(what);
        __atomic_fetch_add(&traceQuiet,1u,__ATOMIC_ACQ_REL);
    }
    TraceQuiet(const TraceQuiet &)=delete;
    TraceQuiet &operator=(const TraceQuiet &)=delete;
    ~TraceQuiet() {__atomic_fetch_sub(&traceQuiet,1u,__ATOMIC_ACQ_REL);}
};

/* The board windows, 32-bit (Device-nGnRE; a write is completed with dsb sy). step: see traceAccess. */
uint32_t rd(unsigned id,uint32_t offset,int step=TraceStatusStep)
{
    const Adreno830Mmio *window=&g830.win[id];
    if(!traceLive())return adreno830_read32(window,offset);
    const A830TraceToken token=traceAccess(id,A830TraceRead,window->phys+offset,0,step);
    const uint32_t value=adreno830_read32(window,offset);
    traceValue(token,value);
    return value;
}
void wr(unsigned id,uint32_t offset,uint32_t value,int step=TraceStatusStep)
{
    const Adreno830Mmio *window=&g830.win[id];
    if(traceLive())traceAccess(id,A830TraceWrite,window->phys+offset,value,step);
    adreno830_write32(window,offset,value);
}
bool mapped(unsigned id) {return g830.win[id].base!=nullptr;}

/* The SMMU io (A830Smmu, its VM table io, the orchestrator's own reads) over the one A830SmmuBindMmio bound. */
int smmuTraceRead32(void *,size_t offset,uint32_t *value)
{
    const ArmSmmu4KIo &raw=g830.smmu_raw;
    if(!traceLive())return raw.read32(raw.cookie,offset,value);
    const A830TraceToken token=traceAccess(A830WinSmmu,A830TraceRead,g830.win[A830WinSmmu].phys+offset,0);
    const int failed=raw.read32(raw.cookie,offset,value);
    traceValue(token,failed || !value?0xffffffffull:*value);
    return failed;
}
int smmuTraceRead64(void *,size_t offset,uint64_t *value)
{
    const ArmSmmu4KIo &raw=g830.smmu_raw;
    if(!traceLive())return raw.read64(raw.cookie,offset,value);
    const A830TraceToken token=traceAccess(A830WinSmmu,A830TraceRead64,g830.win[A830WinSmmu].phys+offset,0);
    const int failed=raw.read64(raw.cookie,offset,value);
    traceValue(token,failed || !value?~0ull:*value);
    return failed;
}
int smmuTraceWrite32(void *,size_t offset,uint32_t value)
{
    const ArmSmmu4KIo &raw=g830.smmu_raw;
    if(traceLive())traceAccess(A830WinSmmu,A830TraceWrite,g830.win[A830WinSmmu].phys+offset,value);
    return raw.write32(raw.cookie,offset,value);
}
int smmuTraceWrite64(void *,size_t offset,uint64_t value)
{
    const ArmSmmu4KIo &raw=g830.smmu_raw;
    if(traceLive())traceAccess(A830WinSmmu,A830TraceWrite64,g830.win[A830WinSmmu].phys+offset,value);
    return raw.write64(raw.cookie,offset,value);
}
void traceBindSmmu(Adreno830Device *d)
{
    if(!traceAllowed)return;
    d->smmu_raw=d->smmu_io;
    ArmSmmu4KIo &io=d->smmu_io;
    io.read32=io.read32?smmuTraceRead32:nullptr;
    io.read64=io.read64?smmuTraceRead64:nullptr;
    io.write32=io.write32?smmuTraceWrite32:nullptr;
    io.write64=io.write64?smmuTraceWrite64:nullptr;
}
/* The GMU io (A830Gmu, A830GmuFirmware, the CX timer and AHB timeouts) over the one A830GmuBindMmio bound. */
unsigned gmuTraceWindow(unsigned window)
{
    switch(window) {
    case A830GmuWindowGmuAo: return A830WinGmuAo;
    case A830GmuWindowRscc: return A830WinRscc;
    case A830GmuWindowGpu: return A830WinGpu;
    case A830GmuWindowCxMisc: return A830WinCxMisc;
    default: return A830WinGmu;
    }
}
int gmuTraceRead(void *,unsigned window,uint32_t offset,uint32_t *value)
{
    const A830GmuIo &raw=g830.gmu_raw;
    if(!traceLive())return raw.read32(raw.cookie,window,offset,value);
    const unsigned id=gmuTraceWindow(window);
    const A830TraceToken token=traceAccess(id,A830TraceRead,g830.win[id].phys+offset,0);
    const int failed=raw.read32(raw.cookie,window,offset,value);
    traceValue(token,failed || !value?0xffffffffull:*value);
    return failed;
}
int gmuTraceWrite(void *,unsigned window,uint32_t offset,uint32_t value)
{
    const A830GmuIo &raw=g830.gmu_raw;
    if(traceLive()) {
        const unsigned id=gmuTraceWindow(window);
        traceAccess(id,A830TraceWrite,g830.win[id].phys+offset,value);
    }
    return raw.write32(raw.cookie,window,offset,value);
}
void traceBindGmu(Adreno830Device *d)
{
    if(!traceAllowed)return;
    d->gmu_raw=d->gmu_io;
    d->gmu_io.read32=d->gmu_io.read32?gmuTraceRead:nullptr;
    d->gmu_io.write32=d->gmu_io.write32?gmuTraceWrite:nullptr;
}
/* A830Irq's windows (a830MmioDirect). Its top halves run in interrupt context and get no lines (traceHere). */
uint32_t irqTraceRead(void *cookie,uint32_t offset)
{
    const A830TraceMmio &m=*static_cast<const A830TraceMmio *>(cookie);
    if(!traceLive())return m.raw.read32(m.raw.cookie,offset);
    const A830TraceToken token=traceAccess(m.window,A830TraceRead,g830.win[m.window].phys+offset,0);
    const uint32_t value=m.raw.read32(m.raw.cookie,offset);
    traceValue(token,value);
    return value;
}
void irqTraceWrite(void *cookie,uint32_t offset,uint32_t value)
{
    const A830TraceMmio &m=*static_cast<const A830TraceMmio *>(cookie);
    if(traceLive())traceAccess(m.window,A830TraceWrite,g830.win[m.window].phys+offset,value);
    m.raw.write32(m.raw.cookie,offset,value);
}
A830Mmio traceIrqWindow(unsigned slot,unsigned window,const A830Mmio &raw)
{
    if(!traceAllowed || !raw.valid() || slot>=3)return raw;
    g830.irq_windows[slot]={raw,window};
    return {&g830.irq_windows[slot],irqTraceRead,irqTraceWrite};
}
/* The SMC instruction (Sm8750ScmOps, also A830Zap's and the SMMU aperture's calls): x0..x3 before, x0..x2 after. */
int scmTraceSmc(void *cookie,uint64_t regs[8])
{
    if(!traceLive())return osTable->smc(cookie,regs);
    const A830TraceToken token=traceAccess(TraceScm,A830TraceCall,regs[0],regs[1],TraceStatusStep,regs[2],regs[3]);
    const int failed=osTable->smc(cookie,regs);
    traceValue(token,regs[0],regs[1],regs[2]);
    return failed;
}
#ifdef ADRENO830_HOST_TEST
/* Host tests: the next adreno830_start begins without a trace. */
void traceReset()
{
    tracer=A830Trace{};
    traceAllowed=false;traceDepth=0;traceLockWord=0;traceQuiet=0;traceDrops=0;traceOpened=0;
    traceRecovering=false;traceRecoveryBegin=0;
}
#endif

IOReturn refuse(Adreno830Failure *failure,uint16_t step,uint16_t reason,uint64_t reg,uint64_t value,uint64_t expect=0,
                IOReturn result=kIOReturnBadArgument)
{
    failure->step=step;failure->reason=reason;failure->ior=result;failure->reg=reg;failure->value=value;failure->expect=expect;
    return result;
}

/* A board window mapped once (Device-nGnRE) and kept for the boot. */
IOReturn mapWindow(unsigned id,const Adreno830Window &window,Adreno830Failure *failure,uint16_t step)
{
    if(mapped(id))return kIOReturnSuccess;
    if(!window.phys || !window.bytes)return refuse(failure,step,A830ReasonArgument,window.phys,window.bytes);
    volatile void *va=os().map?os().map(window.phys,window.bytes,Adreno830MapDevice):nullptr;
    if(!va)return refuse(failure,step,A830ReasonNoMemory,window.phys,window.bytes,0,kIOReturnNoMemory);
    g830.win[id]={static_cast<volatile uint8_t *>(va),window.phys,window.bytes};
    return kIOReturnSuccess;
}

/* GPU-space dword offsets (A830Regs.h) to a window: GX/GBIF through the GPU window, GMUCX/GMUAO through the GMU window,
 * CX_MISC through its own (ARCHITECTURE 0.3). */
bool gpuDword(uint32_t dword,unsigned *id,uint32_t *offset)
{
    const uint64_t byte=4ull*dword;
    const uint64_t gmu=A830_GMU_WIN_DELTA,cx=A830_CX_MISC_WIN_DELTA;
    if(byte>=cx && byte<cx+A830_CX_MISC_BYTES && mapped(A830WinCxMisc)) {*id=A830WinCxMisc;*offset=uint32_t(byte-cx);return true;}
    if(byte>=gmu && byte<gmu+A830_GMU_BYTES && mapped(A830WinGmu)) {*id=A830WinGmu;*offset=uint32_t(byte-gmu);return true;}
    if(byte<A830_GPU_BYTES && mapped(A830WinGpu)) {*id=A830WinGpu;*offset=uint32_t(byte);return true;}
    return false;
}
bool readDword(uint32_t dword,uint32_t *value)
{
    unsigned id=0;uint32_t offset=0;
    if(!gpuDword(dword,&id,&offset))return false;
    *value=rd(id,offset);
    return true;
}
bool writeDword(uint32_t dword,uint32_t value)
{
    unsigned id=0;uint32_t offset=0;
    if(!gpuDword(dword,&id,&offset))return false;
    wr(id,offset,value);
    return true;
}
uint32_t dwordOr(uint32_t dword,uint32_t fallback) {uint32_t v=fallback;readDword(dword,&v);return v;}

/* ===== IO bindings for the modules ================================================================================== */
/* cmd-db and DRV-2 (Sm8750RpmhIo), AOSS QMP (same shape): the context is the window id. */
uint32_t rpmhRead(void *context,uint32_t offset) {return rd(unsigned(uintptr_t(context)),offset);}
void rpmhWrite(void *context,uint32_t offset,uint32_t value) {wr(unsigned(uintptr_t(context)),offset,value);}
void rpmhDelay(void *,unsigned us) {os().delay_us(us);}
void qmpDelay(void *,unsigned us) {os().sleep_us(us);}
/* SMEM and qfprom (Sm8750SocInfoIo): bounds-checked aligned reads. */
int socRead(void *cookie,uint32_t offset,uint32_t *value)
{
    const Adreno830Mmio &w=g830.win[unsigned(uintptr_t(cookie))];
    if(!w.base || (offset&3) || uint64_t(offset)+4>w.bytes)return 1;
    *value=adreno830_read32(&w,offset);
    return 0;
}
/* GCC and GPU_CC (Sm8750GpuPowerIo). The trace lines carry the power-up step (Sm8750GpuPowerTrace, the S1 failure step). */
int powerRead(void *,unsigned block,uint32_t offset,uint32_t *value)
{
    const unsigned id=block==Sm8750GpuGcc?A830WinGcc:A830WinGpuCc;
    if(!mapped(id) || uint64_t(offset)+4>g830.win[id].bytes)return 1;
    *value=rd(id,offset,int(g830.power.step&0xffff));
    return 0;
}
int powerWrite(void *,unsigned block,uint32_t offset,uint32_t value)
{
    const unsigned id=block==Sm8750GpuGcc?A830WinGcc:A830WinGpuCc;
    if(!mapped(id) || uint64_t(offset)+4>g830.win[id].bytes)return 1;
    wr(id,offset,value,int(g830.power.step&0xffff));
    return 0;
}
int powerDelay(void *,unsigned us) {os().delay_us(us);return 0;}
uint32_t tsensRead(void *,uint32_t offset) {return mapped(A830WinTsensTm) && offset+4<=g830.win[A830WinTsensTm].bytes?rd(A830WinTsensTm,offset):0;}
/* SCM (Sm8750ScmOps) from the kernel services. */
uint64_t scmNow(void *) {return nowUs();}
void scmSleep(void *,uint32_t us) {os().sleep_us(us);}
/* UniXNU-piano: after the driver's own SCM mutex, the kernel-wide secure-call lock (other kexts call the secure world too). */
void scmLock(void *) {os().mutex_lock(g830.scm_mutex);adreno830_board_scm_hold(1);}
void scmUnlock(void *) {adreno830_board_scm_hold(0);os().mutex_unlock(g830.scm_mutex);}
void scmWait(void *,const void *event,uint32_t timeout_us) {os().wait(event,timeout_us);}
void scmWake(void *,const void *event) {os().wake(event);}
/* GPU registers by dword (NativeAdrenoRingIo, A830CpIo, NativeAdrenoTimeIo). */
int dwordWrite(void *,uint32_t reg,uint32_t value) {return writeDword(reg,value)?0:1;}
int dwordRead(void *,uint32_t reg,uint32_t *value) {return readDword(reg,value)?0:1;}
int dwordBarrier(void *) {__asm__ volatile("dsb sy" ::: "memory");return 0;}
int ahbFenceStatus(void *,int clear,uint32_t *status)
{
    if(!readDword(A8XX_GMUAO_AHB_FENCE_STATUS,status))return 1;
    if(clear && *status)writeDword(A8XX_GMUAO_AHB_FENCE_STATUS_CLR,A830_AHB_FENCE_STATUS_CLR_VALUE);
    return 0;
}
void ringDelay(void *,uint32_t us) {os().delay_us(us);}
void cpSleep(void *,uint32_t us) {os().sleep_us(us);}
void cpDelay(void *,uint32_t us) {os().delay_us(us);}
uint64_t cpNow(void *) {return nowUs();}
void mmioLock(void *) {os().mutex_lock(g830.mmio_mutex);}
void mmioUnlock(void *) {os().mutex_unlock(g830.mmio_mutex);}
/* HFI (A830HfiIo): GMU dwords, the HFI mutex (ARCHITECTURE 2.3), the fatal bits the GMU top halves saw. */
uint32_t hfiRead(void *,uint32_t dword) {uint32_t v=0;readDword(dword,&v);return v;}
void hfiWrite(void *,uint32_t dword,uint32_t value) {writeDword(dword,value);}
void hfiSleep(void *,uint32_t us) {os().sleep_us(us);}
uint64_t hfiNow(void *) {return nowUs();}
void hfiLock(void *) {os().mutex_lock(g830.hfi_mutex);}
void hfiUnlock(void *) {os().mutex_unlock(g830.hfi_mutex);}
bool hfiFaulted(void *) {return g830.gmu.fatalSeen();}
/* GMU services (A830GmuOs) and interrupt plumbing (A830GmuIrqOps). */
uint64_t gmuNow(void *) {return nowUs();}
void gmuSleep(void *,uint32_t us) {os().sleep_us(us);}
void gmuDelay(void *,uint32_t us) {os().delay_us(us);}
uint64_t gmuCounter(void *) {return os().counter?os().counter():0;}
uintptr_t gmuIrqDisable(void *) {return os().irq_disable?os().irq_disable():0;}
void gmuIrqRestore(void *,uintptr_t state) {if(os().irq_restore)os().irq_restore(state);}
void gmuWorkEntry(void *argument) {static_cast<A830Gmu *>(argument)->gmuWork();}
void *gmuWorkAllocate(A830Gmu *gmu) {return os().call_allocate?os().call_allocate(gmuWorkEntry,gmu):nullptr;}
void gmuWorkKick(void *work) {if(os().call_enter)os().call_enter(work);}
IOReturn spiAttach(uint32_t intid,bool edge,void (*handler)(void *),void *context,uint32_t *readback,uint64_t *router)
{
    return os().spi_attach?os().spi_attach(intid,edge,handler,context,readback,router):kIOReturnUnsupported;
}
IOReturn spiDisable(uint32_t intid) {return os().spi_disable?os().spi_disable(intid):kIOReturnUnsupported;}
IOReturn spiEnable(uint32_t intid) {return os().spi_enable?os().spi_enable(intid):kIOReturnUnsupported;}
/* GMU hooks: the HFI queues, the HFI mutex, the debug queue, global faults, the temporary GX vote of the force-off. */
int hookResetQueues(void *) {return g830.hfi.resetQueues()==kIOReturnSuccess?0:1;}
int hookDrainDebug(void *) {return g830.hfi.drainDebug()==kIOReturnSuccess?0:1;}
void hookGmuFault(void *,uint16_t reason,uint32_t info,uint32_t ao);
/* SMMU platform (A830SmmuPlatform). */
uint64_t smmuNow(void *) {return nowUs();}
void smmuDelay(void *,uint32_t us) {os().delay_us(us);}
void smmuFaultNotify(void *) {if(g830.smmu_fault_call && os().call_enter)os().call_enter(g830.smmu_fault_call);}
int smmuAperture(void *,uint32_t bank,int64_t *x0)
{
    Sm8750SmcResult result={};
    const Sm8750ScmStatus status=Sm8750ScmSetGpuSmmuAperture(&g830.scm,bank,&result);
    if(x0)*x0=result.x0;
    return status==Sm8750ScmOk?0:int(status);
}
/* The jobs in flight at a context fault, for its top half (M14 P0): the completed and the last fence of the ring the CP runs (0 and 0
 * before S4 bound them: nothing in flight). */
void smmuFences(void *,uint32_t *completed,uint32_t *issued)
{
    const NativeAdrenoRing &ring=g830.rings[g830.rings.current()];
    *completed=ring.attached()?ring.completed():0;
    *issued=ring.lastSubmitted();
}
/* The SMMU fault bottom half (ARCHITECTURE 4.12.3). The first faults of a boot get a line with the syndrome: FSYNR0/1 say read or write and
 * which GPU client, the SID which stream. */
void smmuFaultSink(void *,const A830SmmuFault &fault)
{
    if(fault.cb==g830.board->cb_gpu)g830.gpu.faulted(fault.far);
    if(g830.fault_lines>=A830SmmuFaultLines)return;
    ++g830.fault_lines;
    char line[A830SmmuFaultLineBytes];
    A830SmmuFaultLine(line,fault);
    boot_progress_gpu_event(line+4);   /* "gpu fault cb0 ...": the event line brings its own "gpu " */
}
void smmuFaultWork(void *) {g830.smmu.drainFaults(smmuFaultSink,nullptr);adreno830_status_publish();}
/* The SMMU's own register window for the few reads the orchestrator makes itself (LPAC route, CB fault state). */
uint32_t smmuRead(uint32_t offset)
{
    uint32_t v=0;
    if(g830.smmu_io.read32)g830.smmu_io.read32(g830.smmu_io.cookie,offset,&v);
    return v;
}
void smmuWrite(uint32_t offset,uint32_t value) {if(g830.smmu_io.write32)g830.smmu_io.write32(g830.smmu_io.cookie,offset,value);}
/* A context bank's 64-bit FAR, low word first (one deterministic order for the trace). */
uint64_t smmuFar(uint64_t bank)
{
    const uint64_t low=smmuRead(uint32_t(bank+A830_SMMU_CB_FAR));
    return low|uint64_t(smmuRead(uint32_t(bank+A830_SMMU_CB_FAR_HI)))<<32;
}
/* A830CpSmmu: the LPAC gate of S6 reads the LPAC slot's S2CR (functional bits only), and the sticky record. */
IOReturn cpLpacRoute(void *,uint32_t *readback)
{
    const A830SmmuStream lpac=g830.smmu.lpacStream();
    const uint32_t s2cr=smmuRead(A830_SMMU_GR0_S2CR(lpac.slot));
    if(readback)*readback=s2cr;
    return (s2cr&0x030303FFu)==(0x300u|lpac.cb)?kIOReturnSuccess:kIOReturnNotReady;
}
void cpRecordSticky(void *) {g830.smmu.poll();}
/* A830PowerIo: the four windows the power state machine and the recovery touch. */
unsigned powerWindow(uint8_t window)
{
    switch(window) {
    case A830PowerWinGpu: return A830WinGpu;
    case A830PowerWinGmu: return A830WinGmu;
    case A830PowerWinRscc: return A830WinRscc;
    default: return A830WinCxMisc;
    }
}
uint32_t powerWinRead(void *,uint8_t window,uint32_t offset)
{
    const unsigned id=powerWindow(window);
    return mapped(id) && uint64_t(offset)+4<=g830.win[id].bytes?rd(id,offset):0;
}
void powerWinWrite(void *,uint8_t window,uint32_t offset,uint32_t value)
{
    const unsigned id=powerWindow(window);
    if(mapped(id) && uint64_t(offset)+4<=g830.win[id].bytes)wr(id,offset,value);
}
void powerWinBarrier(void *) {__asm__ volatile("dsb sy" ::: "memory");}
/* A830PowerEnv from the kernel services. */
uint64_t envNowNs(void *) {return nowUs()*1000;}
void envSleepUs(void *,uint32_t us) {os().sleep_us(us);}
void envDelayUs(void *,uint32_t us) {os().delay_us(us);}
void envLock(void *) {os().mutex_lock(g830.power_mutex);}
void envUnlock(void *) {os().mutex_unlock(g830.power_mutex);}
void envWait(void *,uint64_t deadline_ns)
{
    const uint64_t now=nowUs()*1000;
    const uint64_t us=deadline_ns>now?(deadline_ns-now+999)/1000:1;
    os().wait(&g830.power_event,uint32_t(us>4000000000ull?4000000000ull:us));
}
void envWake(void *) {os().wake(&g830.power_event);}
void envWaitEvent(void *,const void *event,bool (*ready)(void *),void *argument,uint64_t deadline_ns)
{
    os().wait_until(event,ready,argument,deadline_ns/1000);
}
void envWakeEvent(void *,const void *event) {os().wake(event);}
IOReturn envStartThread(void *,void (*body)(void *),void *argument)
{
    return os().thread_start?os().thread_start(body,argument):kIOReturnUnsupported;
}

/* ===== Board validation (S0, no hardware) =========================================================================== */
bool windowOk(const Adreno830Window &window)
{
    /* Page-aligned base, nonzero length, no wrap, below the 40-bit physical limit of SM8750. */
    return window.phys && window.bytes && !(window.phys&0xfff) && window.phys+window.bytes>window.phys &&
           window.phys+window.bytes<=(1ULL<<40);
}
bool spi(uint32_t intid) {return intid>=32 && intid<1020;}
uint64_t pinnedPrefix(const uint8_t sha256[32])
{
    uint64_t prefix=0;
    for(unsigned i=0;i<8;++i)prefix=prefix<<8|sha256[i];
    return prefix;
}

/* The structure is what this driver was built for, and every input a later stage dereferences or programs is plausible. */
IOReturn validateBoard(const Adreno830Board *board,Adreno830Failure *failure)
{
    if(!board)return refuse(failure,A830S0StepBoard,A830ReasonArgument,0,0,Adreno830BoardMagic);
    if(board->magic!=Adreno830BoardMagic)
        return refuse(failure,A830S0StepBoard,A830ReasonArgument,0,board->magic,Adreno830BoardMagic);
    if(board->version!=Adreno830BoardVersion)
        return refuse(failure,A830S0StepBoard,A830ReasonArgument,1,board->version,Adreno830BoardVersion);
    for(unsigned i=0;i<sizeof Adreno830BoardWindows/sizeof Adreno830BoardWindows[0];++i) {
        const Adreno830Window &window=board->*Adreno830BoardWindows[i];
        if(!windowOk(window))return refuse(failure,uint16_t(A830S0StepWindow+i),A830ReasonArgument,window.phys,window.bytes);
    }
    for(unsigned i=0;i<sizeof Adreno830BoardOptionalWindows/sizeof Adreno830BoardOptionalWindows[0];++i) {
        const Adreno830Window &window=board->*Adreno830BoardOptionalWindows[i];
        if((window.phys || window.bytes) && !windowOk(window))
            return refuse(failure,uint16_t(A830S0StepOptionalWindow+i),A830ReasonArgument,window.phys,window.bytes);
    }
    if(!board->chip_id)return refuse(failure,A830S0StepIdentity,A830ReasonArgument,0,board->chip_id);
    if(!board->soc_id)return refuse(failure,A830S0StepIdentity,A830ReasonArgument,1,board->soc_id);
    const uint32_t irqs[Adreno830BoardIrqCount]={board->irq_gpu,board->irq_cx_host,board->irq_hfi,board->irq_gmu,
        board->irq_smmu_global,board->irq_smmu_cb[0],board->irq_smmu_cb[1],board->irq_smmu_cb[2],board->irq_smmu_cb[3],
        board->irq_scm_waitq};
    for(unsigned i=0;i<Adreno830BoardIrqCount;++i)
        if(!(i == Adreno830BoardIrqCount - 1 && irqs[i] == 0) && !spi(irqs[i]))return refuse(failure,uint16_t(A830S0StepIrq+i),A830ReasonArgument,i,irqs[i]);
    /* Three distinct streams on three distinct stream-match slots; the GPU and GMU contexts on different banks. */
    const bool streams=board->sid_gpu!=board->sid_lpac && board->sid_gpu!=board->sid_gmu && board->sid_lpac!=board->sid_gmu &&
        board->slot_gpu!=board->slot_lpac && board->slot_gpu!=board->slot_gmu && board->slot_lpac!=board->slot_gmu &&
        board->slot_gpu<128 && board->slot_lpac<128 && board->slot_gmu<128 &&
        board->cb_gpu!=board->cb_gmu && board->cb_gpu<128 && board->cb_gmu<128;
    if(!streams)
        return refuse(failure,A830S0StepStreams,A830ReasonArgument,
            board->sid_gpu|uint64_t(board->sid_lpac)<<16|uint64_t(board->sid_gmu)<<32,
            board->slot_gpu|uint64_t(board->slot_lpac)<<8|uint64_t(board->slot_gmu)<<16,
            board->cb_gpu|uint64_t(board->cb_gmu)<<8);
    if(!board->smmu_actlr)return refuse(failure,A830S0StepActlr,A830ReasonArgument,0,board->smmu_actlr);
    /* The power-level bins: each one present has a table of 1..Adreno830LevelMax levels, its SKUs fit, its initial level
     * (DT index) is inside it; the common count fits every bin; the DDR table has 1..16 levels. */
    unsigned bins=0,shortest=Adreno830LevelMax;
    for(unsigned i=0;i<Adreno830BinCount;++i) {
        if(!board->level_count[i] && !board->levels[i])continue;
        if(!board->levels[i] || !board->level_count[i] || board->level_count[i]>Adreno830LevelMax ||
           board->initial_level[i]>=board->level_count[i] || board->bin_sku_count[i]>Adreno830BinSkus)
            return refuse(failure,A830S0StepLevels,A830ReasonArgument,i,board->level_count[i],Adreno830LevelMax);
        ++bins;
        if(board->level_count[i]<shortest)shortest=board->level_count[i];
    }
    if(!bins || !board->common_level_count || board->common_level_count>shortest)
        return refuse(failure,A830S0StepLevels,A830ReasonArgument,0xff,board->common_level_count,shortest);
    if(!board->ddr_kbps || !board->ddr_levels || board->ddr_levels>A830VotesMaxDdr)
        return refuse(failure,A830S0StepLevels,A830ReasonArgument,0xfe,board->ddr_levels,A830VotesMaxDdr);
    const Adreno830Board::Adreno830Knobs &knobs=board->knobs;
    const uint32_t ddrTop=board->ddr_levels-1u;   /* highest DDR level of the bus table */
    const struct {Adreno830Knob knob;uint32_t value,limit;} knobLimits[]={
        {Adreno830KnobStatus,knobs.status,2},{Adreno830KnobAsync,knobs.async,1},{Adreno830KnobRails,knobs.rails,1},
        {Adreno830KnobDdrBoot,knobs.ddr_boot,ddrTop},{Adreno830KnobDdrFloor,knobs.ddr_floor,ddrTop},
        {Adreno830KnobDcvs,knobs.dcvs,1},
        {Adreno830KnobSpeedbin,knobs.speedbin,1},{Adreno830KnobAcd,knobs.acd,1},{Adreno830KnobDiag,knobs.diag,1},
        {Adreno830KnobQmp,knobs.qmp,1},
        {Adreno830KnobSlumber,knobs.slumber,2},{Adreno830KnobIfpc,knobs.ifpc,1},{Adreno830KnobAhbTimeout,knobs.ahbto,1},
        {Adreno830KnobHfi,knobs.hfi,3},   /* bit0: Linux dependency vote, bit1: START after OOB; nothing else exists */
        {Adreno830KnobTrace,knobs.trace,2},   /* 0 off, 1 runs counted, 2 a line per access (A830Trace.h) */
        {Adreno830KnobIrq,knobs.irq,1},
        {Adreno830KnobStop,knobs.stop==Adreno830StopNever?0:knobs.stop,A830SDcvs}};
    for(const auto &limit:knobLimits)
        if(limit.value>limit.limit)return refuse(failure,A830S0StepKnobs,A830ReasonArgument,limit.knob,limit.value,limit.limit);
    /* pagani-gpu-hwsched is reserved until the GMU hardware scheduler exists: RB is the only submission mode built, so any
     * other value is refused with its own reason instead of being ignored (kernel-sequences section 14 row 1). */
    if(knobs.hwsched)
        return refuse(failure,A830S0StepKnobs,A830ReasonUnsupported,Adreno830KnobHwsched,knobs.hwsched,0,kIOReturnUnsupported);
    /* The floor is what the host keeps of its boot DDR vote after the first GX_BW_PERF_VOTE answer (ARCHITECTURE 4.3.3):
     * never more than the boot level. */
    if(knobs.ddr_floor>knobs.ddr_boot)
        return refuse(failure,A830S0StepKnobs,A830ReasonArgument,Adreno830KnobDdrFloor,knobs.ddr_floor,knobs.ddr_boot);
    /* pagani-gpu-perf indexes the level table: 1..Adreno830LevelMax (0 is off); S0 narrows it to the selected table. */
    if(knobs.perf<1 || knobs.perf>Adreno830LevelMax)
        return refuse(failure,A830S0StepKnobs,A830ReasonArgument,Adreno830KnobPerf,knobs.perf,Adreno830LevelMax);
    if(!knobs.actlr)return refuse(failure,A830S0StepKnobs,A830ReasonArgument,Adreno830KnobActlr,knobs.actlr,1);
    /* Each embedded image must be the pinned one: a missing image (the weak zero-length default) or a different build of
     * the firmware stops here, before any of it reaches the GMU or the CP. */
    for(unsigned i=0;i<sizeof Adreno830BoardFirmware/sizeof Adreno830BoardFirmware[0];++i) {
        const Adreno830Firmware &image=board->*Adreno830BoardFirmware[i];
        NativeAdrenoFirmwareRules rules={image.length,{}};
        memcpy(rules.sha256,image.sha256,sizeof rules.sha256);
        NativeAdrenoFirmwareView view;
        const IOReturn result=NativeAdrenoFirmware::validate(image.bytes,image.length,&rules,&view);
        if(result!=kIOReturnSuccess) {
            adreno830_status.aux[0]|=A830S0FirmwareChecked;
            return refuse(failure,uint16_t(A830S0StepFirmware+i),A830ReasonFirmware,i,image.length,
                          pinnedPrefix(image.sha256),result);
        }
    }
    adreno830_status.aux[0]|=A830S0FirmwareChecked|A830S0FirmwareOk;
    return kIOReturnSuccess;
}

/* ===== S0: board inputs ============================================================================================== */
IOReturn stageInputs(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    IOReturn r=validateBoard(b,f);
    if(r!=kIOReturnSuccess)return r;
    Adreno830Status &s=adreno830_status;
    /* The performance knobs the RUN row will show. */
    s.knobs_set=1;
    adreno830_status_knobs(b->knobs.irq);
    /* cmd-db (4.1.1): aligned 32-bit copy into the static snapshot, then only the snapshot is parsed. */
    adreno830_status_step(A830S0StepCmdDb);
    if((r=mapWindow(A830WinCmdDb,b->cmd_db,f,A830S0StepMap))!=kIOReturnSuccess)return r;
    d->cmd_db_io={reinterpret_cast<void *>(uintptr_t(A830WinCmdDb)),rpmhRead,rpmhWrite,rpmhDelay};
    int rc=Sm8750CmdDbCopy(&d->cmd_db_io,&cmdDbSnapshot);
    if(rc==Sm8750RpmhOk)rc=Sm8750RpmhResourcesParse(&cmdDbSnapshot,&d->rpmh);
    if(rc!=Sm8750RpmhOk)
        return refuse(f,A830S0StepCmdDb,A830ReasonCmdDb,b->cmd_db.phys,uint64_t(int64_t(rc)),d->rpmh.failed,kIOReturnNotReady);
    s.aux[0]|=A830Votes::statusAux(d->rpmh,s.aux);
    /* SMEM socinfo (4.1.2): only the two readable ranges are ever touched. */
    adreno830_status_step(A830S0StepSocInfo);
    if((r=mapWindow(A830WinSmem,b->smem,f,A830S0StepMap+1))!=kIOReturnSuccess)return r;
    const Sm8750SocInfoIo smem={reinterpret_cast<void *>(uintptr_t(A830WinSmem)),socRead};
    const Sm8750SocInfoStatus soc=Sm8750SocInfoRead(&smem,&d->soc);
    if(soc!=Sm8750SocInfoOk)
        return refuse(f,A830S0StepSocInfo,A830ReasonSocInfo,b->smem.phys+d->soc.last_offset,soc,0,kIOReturnNotReady);
    s.soc_id=d->soc.id;s.aux[0]|=A830S0SocId;
    if(!(d->soc.flags&Sm8750SocInfoFlagNoFeature)) {s.feature_code=d->soc.feature_code;s.aux[0]|=A830S0FeatureCode;}
    if(d->soc.id!=b->soc_id)return refuse(f,A830S0StepSocId,A830ReasonSocInfo,b->smem.phys,d->soc.id,b->soc_id,kIOReturnUnsupported);
    /* Speed-bin fuse (4.1.3): read and recorded; a failed read leaves the common table (no bin can match). */
    d->speed_bin=A830VotesNoFuse;
    if(mapWindow(A830WinQfprom,b->qfprom,f,A830S0StepMap+2)==kIOReturnSuccess) {
        const Sm8750SocInfoIo qfprom={reinterpret_cast<void *>(uintptr_t(A830WinQfprom)),socRead};
        uint32_t bin=0;
        if(Sm8750SpeedBinRead(&qfprom,b->qfprom_speedbin_offset,0,b->speedbin_bits,&bin)==Sm8750SocInfoOk) {
            d->speed_bin=bin;s.speed_bin=bin;s.aux[0]|=A830S0SpeedBin;
        }
    }
    *f={};
    /* The level table (4.1.4): the common levels, plus the matched bin's faster ones with pagani-gpu-speedbin=1. */
    adreno830_status_step(A830S0StepLevelTable);
    Sm8750GpuBin bins[Adreno830BinCount]={};
    const unsigned count=A830Votes::boardBins(*b,bins);
    const Sm8750SocInfoStatus selected=Sm8750GpuLevelsSelect(bins,count,d->speed_bin,d->soc.soc_code,int(b->knobs.speedbin),
                                                             &d->levels);
    if(selected!=Sm8750SocInfoOk || !d->levels.count || d->levels.count<b->common_level_count)
        return refuse(f,A830S0StepLevelTable,A830ReasonArgument,count,selected,b->common_level_count);
    if(b->knobs.perf>d->levels.count)
        return refuse(f,A830S0StepLevelTable,A830ReasonArgument,Adreno830KnobPerf,b->knobs.perf,d->levels.count);
    /* The GX/CX/dependency votes, the GMU bandwidth table and the ACD table over the whole selected table, kept for every
     * later GMU boot (4.7.7). */
    adreno830_status_step(A830S0StepVotes);
    const uint32_t options=(b->knobs.hfi&1u)?uint32_t(A830VotesLinuxDependency):0u;
    if((r=A830Votes::build(d->rpmh,*b,d->levels,options,&d->votes))!=kIOReturnSuccess)
        return refuse(f,A830S0StepVotes,A830ReasonCmdDb,d->votes.error_resource,
                      uint64_t(d->votes.error_step)<<16|(d->votes.error_value&0xffff),0,r);
    if(!A830Votes::levelAtOrAbove(d->votes,b->knobs.dcvs_min_mhz))
        return refuse(f,A830S0StepLevelTable,A830ReasonArgument,Adreno830KnobDcvsMin,b->knobs.dcvs_min_mhz,0);
    /* gen80000_gmu.bin blocks (4.7.1): the PREALLOC requests size the GMU memory of S3. */
    adreno830_status_step(A830S0StepGmuImage);
    if((r=A830GmuFirmware::parse(b->gmu_fw.bytes,size_t(b->gmu_fw.length),&d->gmu_blocks))!=kIOReturnSuccess)
        return refuse(f,A830S0StepGmuImage,A830ReasonFirmware,0,r,0,r);
    d->oppMax.publish(d->votes);
    return kIOReturnSuccess;
}

/* ===== S1: power ===================================================================================================== */
void bindGmuServices(Adreno830Device *d);
void keepPowerUpWords();
void recordTcs(const Sm8750RpmhResult &result)
{
    uint64_t &w=adreno830_status.aux[5];
    w=(w&(A830S1Power|A830S1Scm))|A830S1Tcs|
      A830StatusTcs(result.tcs>15?0xf:result.tcs,result.status,result.command[0],result.command[1],result.command[2]);
}
uint16_t powerReason(Sm8750GpuPowerStatus status)
{
    switch(status) {
    case Sm8750GpuPowerTimeout: return A830ReasonTimeout;
    case Sm8750GpuPowerUnexpectedState: return A830ReasonUnexpectedState;
    case Sm8750GpuPowerIoError: return A830ReasonReadback;
    default: return A830ReasonArgument;
    }
}
void recordPower(bool cm3Valid,uint32_t cm3)
{
    const Sm8750GpuPowerTrace &t=g830.power;
    const uint32_t step=t.step>Sm8750GpuStepBranches?uint32_t(Sm8750GpuStepBranches):t.step;
    const uint32_t pll=mapped(A830WinGpuCc)?rd(A830WinGpuCc,SM8750_GPUCC_PLL0_MODE):0;
    Adreno830Status &s=adreno830_status;
    s.aux[0]=(step&0xff)|uint64_t(t.block&0xff)<<8|(cm3Valid?1ull<<16:0)|uint64_t(cm3&1)<<17|uint64_t(t.offset)<<32;
    s.aux[1]=t.value|uint64_t(pll)<<32;
    s.aux[5]|=A830S1Power;
}
IOReturn mapPowerWindows(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    const struct {unsigned id;const Adreno830Window *window;} windows[]={
        {A830WinGpu,&b->gpu},{A830WinRscc,&b->rscc},{A830WinCxDbgc,&b->cx_dbgc},{A830WinCxMisc,&b->cx_misc},
        {A830WinGmu,&b->gmu},{A830WinGmuAo,&b->gmu_ao},{A830WinGpuCc,&b->gpucc},{A830WinGcc,&b->gcc},{A830WinSmmu,&b->smmu},
        {A830WinRscDrv2,&b->rsc_drv2}};
    for(const auto &w:windows) {
        const IOReturn r=mapWindow(w.id,*w.window,f,uint16_t(A830S1StepMap+w.id));
        if(r!=kIOReturnSuccess)return r;
    }
    /* Optional windows of later stages: absent or unmappable ones leave their feature off (TSENS cap). */
    Adreno830Failure ignored={};
    if(b->tsens_tm.phys)mapWindow(A830WinTsensTm,b->tsens_tm,&ignored,0);
    return kIOReturnSuccess;
}
IOReturn stagePower(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    Adreno830Status &s=adreno830_status;
    /* Optional first step (4.17 P3 row): tell the AOP the GPU ACD state before the first GMU boot, as KGSL does. With
     * pagani-gpu-qmp=1 the message is val 0 (ACD off); pagani-gpu-acd=1 sends val 1 and enables ACD (HFI M3 in S5) only
     * once the AOP took it. The result is recorded; it never fails the stage. */
    d->acd_ready=false;
    if((b->knobs.qmp || b->knobs.acd) && b->aoss_msgram.phys && b->ipcc.phys) {
        adreno830_status_step(A830S1StepQmp);
        Adreno830Failure ignored={};
        if(mapWindow(A830WinAossMsgram,b->aoss_msgram,&ignored,0)==kIOReturnSuccess &&
           mapWindow(A830WinIpcc,b->ipcc,&ignored,0)==kIOReturnSuccess) {
            d->qmp_msgram={reinterpret_cast<void *>(uintptr_t(A830WinAossMsgram)),rpmhRead,rpmhWrite,qmpDelay};
            d->qmp_ipcc={reinterpret_cast<void *>(uintptr_t(A830WinIpcc)),rpmhRead,rpmhWrite,qmpDelay};
            Sm8750AossQmpInit(&d->qmp,&d->qmp_msgram,uint32_t(b->aoss_msgram.bytes),&d->qmp_ipcc);
            qmpTake();
            const int rc=Sm8750AossQmpSendAcdState(&d->qmp,b->knobs.acd?1:0);
            qmpGive();
            s.qmp=uint8_t(Sm8750AossQmpStatusCode(rc));
            d->acd_ready=b->knobs.acd && rc==Sm8750AossQmpOk;
        } else s.qmp=A830QmpRefused;
    }
    IOReturn r=mapPowerWindows(d,f);
    if(r!=kIOReturnSuccess)return r;
    /* The host mx/cx votes (4.3.3), mx first when raising: the table top (pagani-gpu-rails=1, measured) or LOW_SVS. */
    adreno830_status_step(A830S1StepRails);
    d->drv2_io={reinterpret_cast<void *>(uintptr_t(A830WinRscDrv2)),rpmhRead,rpmhWrite,rpmhDelay};
    Sm8750RpmhHostInit(&d->host,&d->drv2_io,&d->rpmh);
    int rc=Sm8750RpmhHostRails(&d->host,int(b->knobs.rails));
    recordTcs(d->host.last);
    if(rc!=Sm8750RpmhOk)
        return refuse(f,A830S1StepRails,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),d->host.last.tcs,
                      rc==Sm8750RpmhTimeout?kIOReturnTimeout:kIOReturnIOError);
    /* The CX GDSC's other supplies, gfx.lvl and gmxc.lvl at their enable levels, before its first power-up as before every later
     * one (A830PowerOps::gxSupply); S5 takes them back once the GMU votes its own. */
    rc=Sm8750RpmhHostGx(&d->host,1);
    recordTcs(d->host.last);
    if(rc!=Sm8750RpmhOk)
        return refuse(f,A830S1StepRails,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),d->host.last.tcs,
                      rc==Sm8750RpmhTimeout?kIOReturnTimeout:kIOReturnIOError);
    /* GCC/GPU_CC power-up (4.2.1). */
    d->power_io={nullptr,powerRead,powerWrite,powerDelay};
    d->power={};
    const Sm8750GpuPowerStatus power=Sm8750GpuPowerOn(&d->power_io,&d->power);
    if(power!=Sm8750GpuPowerOk) {
        recordPower(false,0);
        const uint64_t base=d->power.block==Sm8750GpuGcc?b->gcc.phys:b->gpucc.phys;
        return refuse(f,uint16_t(d->power.step),powerReason(power),base+d->power.offset,d->power.value,0,
                      power==Sm8750GpuPowerTimeout?kIOReturnTimeout:kIOReturnIOError);
    }
    /* CX_MISC AHB timeouts (ARCHITECTURE 4.4.2, KGSL gen8_enable_ahb_timeout_detection) with pagani-gpu-ahbto=1: 0x1B12 (2^19 HUB
     * cycles, about 2.6 ms, under the 3.4 ms NOC limit). A wake after CX collapsed writes them again (A830PowerState). */
    if(b->knobs.ahbto) {
        adreno830_status_step(A830S1StepAhbTimeout);
        bindGmuServices(d);
        if((r=a830CxAhbTimeout(d->cx_timer))!=kIOReturnSuccess)
            return refuse(f,A830S1StepAhbTimeout,A830ReasonReadback,0,0,A830_CX_AHB_CNTL_VALUE,r);
    }
    /* CM3_SYSRESET: recorded only (expected 1; B1 writes it anyway, 4.2.1 step 10). */
    adreno830_status_step(A830S1StepCm3);
    recordPower(true,dwordOr(A8XX_GMUCX_CM3_SYSRESET,0));
    keepPowerUpWords();
    return kIOReturnSuccess;
}

/* ===== S2: secure CX ================================================================================================= */
IOReturn stageSecureCx(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    Adreno830Status &s=adreno830_status;
    if(!d->scm_mutex)d->scm_mutex=os().mutex_alloc?os().mutex_alloc():nullptr;
    /* Every SMC of the boot (this stage, the ZAP of S7, the SMMU aperture) goes through this table; the trace wraps it. */
    d->scm_ops={nullptr,traceAllowed && os().smc?scmTraceSmc:os().smc,scmNow,scmSleep,d->scm_mutex?scmLock:nullptr,
                d->scm_mutex?scmUnlock:nullptr,scmWait,scmWake};
    Sm8750ScmInit(&d->scm,&d->scm_ops);
    /* The TZ wait-queue interrupt before the first SMC (4.12.2, optional: without it GET_WQ_CTX is polled every 1 ms). */
    adreno830_status_step(A830S2StepWaitq);
    uint32_t queues=0,intid=0;
    Sm8750SmcResult info={};
    if(Sm8750ScmWaitqInfo(&d->scm,&queues,&intid,&info)!=Sm8750ScmOk || intid<32 || intid>=1020)intid=b->irq_scm_waitq;
    uint32_t readback=0;uint64_t router=0;
    const IOReturn attached=spi(intid) ? spiAttach(intid,true,Sm8750ScmWaitqIrq,&d->scm,&readback,&router) : kIOReturnUnsupported;
    if(attached==kIOReturnSuccess && (readback&A830IrqReadbackMask)==A830IrqReadbackEdge)Sm8750ScmSetIrqAttached(&d->scm,1);
    else adreno830_status_irq_off(A830IrqOffScmWaitq);
    adreno830_status_step(A830S2StepProbe);
    uint32_t available=0;
    Sm8750ScmProbeGpu(&d->scm,&available);   /* recorded in scm.available */
    /* GPU_INIT_REGS(ALWAYS_EN | TSENSE_EN), once per boot (4.4.1): x0 0 or -4; x1 is not looked at. */
    adreno830_status_step(A830S2StepInitRegs);
    Sm8750SmcResult init={};
    const Sm8750ScmStatus scm=Sm8750ScmGpuInitRegs(&d->scm,A830_SCM_GPU_INIT_REQ,&init);
    s.aux[2]=uint64_t(init.x0);s.aux[3]=uint32_t(init.x1)|uint64_t(init.calls)<<32;s.aux[5]|=A830S1Scm;
    if(scm!=Sm8750ScmOk)
        return refuse(f,A830S2StepInitRegs,A830ReasonSmc,SM8750_SCM_GPU_INIT_REGS,uint64_t(init.x0),init.x1,
                      scm==Sm8750ScmTimeout?kIOReturnTimeout:kIOReturnIOError);
    /* Host CN0 (keepalive 0x60000001) and the DDR boot vote (pagani-gpu-ddr, level 11 measured), ACV BIT(0) (4.3.3). */
    adreno830_status_step(A830S2StepCn0);
    int rc=Sm8750RpmhHostCn0(&d->host);
    recordTcs(d->host.last);
    if(rc!=Sm8750RpmhOk)
        return refuse(f,A830S2StepCn0,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),d->host.last.tcs,kIOReturnIOError);
    adreno830_status_step(A830S2StepDdr);
    const uint32_t kbps=adreno830_ddr_kbps(b->knobs.ddr_boot);
    rc=Sm8750RpmhHostDdr(&d->host,0,kbps);
    recordTcs(d->host.last);
    if(rc!=Sm8750RpmhOk)
        return refuse(f,A830S2StepDdr,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),kbps,kIOReturnIOError);
    /* The software fuses, recorded only (a non-zero value also shows TZ ran INIT_REGS, 4.4.2). TCM_RET_CNTL read only. */
    adreno830_status_step(A830S2StepFuse);
    const uint32_t fuse=dwordOr(A8XX_CX_MISC_SW_FUSE_VALUE,0);   /* in this order (the trace shows it) */
    s.aux[4]=fuse|uint64_t(dwordOr(A8XX_CX_MISC_SW_FUSE_FREQ_LIMIT_STATUS,0))<<32;
    (void)dwordOr(A8XX_CX_MISC_TCM_RET_CNTL,0);
    return kIOReturnSuccess;
}

/* ===== S3: SMMU ====================================================================================================== */
IOReturn smmuFailure(Adreno830Failure *f,IOReturn r)
{
    const A830SmmuFailure &sf=g830.smmu.failure();
    return refuse(f,sf.step,sf.reason?sf.reason:A830ReasonSmmuRoute,sf.reg,sf.value,sf.expect,r);
}
IOReturn gmuMap(GpuSpace *space) {return g830.gmu_memory.mapInto(space);}
/* A context bring-up failure: the programmer's own step (the 4.5.4 register steps) when the programmer failed, else the
 * context step under A830S3StepContext. */
IOReturn contextFailure(Adreno830Failure *f,const NativeAdrenoGmuContextReport &report,uint16_t bank,IOReturn r,
                        uint32_t programStep,uint32_t attachStep)
{
    if(report.step==programStep || report.step==attachStep) {
        const A830SmmuFailure &sf=g830.smmu.failure();
        if(sf.step)return smmuFailure(f,r);
    }
    const uint16_t reason=r==kIOReturnNoMemory || r==kIOReturnNoResources?A830ReasonNoMemory:A830ReasonSmmuRoute;
    return refuse(f,uint16_t(bank+A830S3StepContext),reason,report.step,uint64_t(uint32_t(r)),report.program.step,r);
}
IOReturn stageSmmu(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    Adreno830Status &s=adreno830_status;
    d->smmu_mmio={d->win[A830WinSmmu].base,size_t(d->win[A830WinSmmu].bytes)};
    IOReturn r=A830SmmuBindMmio(&d->smmu_mmio,&d->smmu_io);
    if(r!=kIOReturnSuccess)return refuse(f,A830S3StepIds,A830ReasonArgument,b->smmu.phys,b->smmu.bytes,0,r);
    traceBindSmmu(d);   /* A830Smmu copies the io in init: every SMMU access of the boot is traced from here on */
    if(!d->smmu_fault_call && os().call_allocate)d->smmu_fault_call=os().call_allocate(smmuFaultWork,nullptr);
    A830SmmuConfig config={};
    config.io=&d->smmu_io;config.phys=b->smmu.phys;
    config.platform={nullptr,smmuNow,smmuDelay,spiAttach,spiDisable,spiEnable,smmuFaultNotify,smmuAperture,smmuFences};
    config.actlr=b->knobs.actlr;config.cb_gpu=b->cb_gpu;config.cb_gmu=b->cb_gmu;
    config.slot_gpu=b->slot_gpu;config.slot_lpac=b->slot_lpac;config.slot_gmu=b->slot_gmu;
    config.sid_gpu=b->sid_gpu;config.sid_lpac=b->sid_lpac;config.sid_gmu=b->sid_gmu;
    for(unsigned i=0;i<4;++i)config.irq_cb[i]=b->irq_smmu_cb[i];
    config.irq_global=b->irq_smmu_global;config.status=&adreno830_status;
    if((r=d->smmu.init(config))!=kIOReturnSuccess)return refuse(f,A830S3StepIds,A830ReasonArgument,b->smmu.phys,r,0,r);
    /* 4.5.3: the read-only survey (IDs, CLIENTPD, no valid route to CB0/CB2 or SMR covering our SIDs, the slot choice). */
    adreno830_status_step(A830S3StepIds);
    A830SmmuSurvey survey={};
    r=d->smmu.survey(&survey);
    d->smmu.fillStatus(&s);
    s.smmu_slots=survey.slot_gpu|uint32_t(survey.slot_lpac)<<8|uint32_t(survey.slot_gmu)<<16;
    if(r!=kIOReturnSuccess)return smmuFailure(f,r);
    /* Steps 3 and 4: sACR CACHE_LOCK and sGFSR, written back and only recorded. */
    adreno830_status_step(A830S3StepAcr);
    d->smmu.releaseCacheLock();
    adreno830_status_step(A830S3StepGfsr);
    d->smmu.clearGlobalFault();
    /* Both banks reset (SCTLR 0, FSR cleared) before their fault interrupts are attached (4.5.4). */
    adreno830_status_step(A830S3StepBankReset+A830S3Cb2);
    if((r=d->smmu.resetBank(b->cb_gmu))!=kIOReturnSuccess)return smmuFailure(f,r);
    adreno830_status_step(A830S3StepBankReset+A830S3Cb0);
    if((r=d->smmu.resetBank(b->cb_gpu))!=kIOReturnSuccess)return smmuFailure(f,r);
    adreno830_status_step(A830S3StepIrqs);
    d->smmu.attachIrqs();   /* 710/712, optional: failures are in irq_off and the banks are polled */
    d->smmu_claimed=true;
    const unsigned oas=NativeAdrenoSmmuOutputBits(d->smmu.programmer()->id2);
    /* The GMU context (CB2, slot 1, SID 5, ASID 3) with every region of the firmware's PREALLOC plan mapped: the GMU fetches
     * its code from DDR through it (4.7.1-4.7.2). */
    adreno830_status_step(A830S3StepContext+A830S3Cb2);
    NativeAdrenoGmuPlan plan={};
    if((r=A830GmuFirmware::plan(d->gmu_blocks,NativeAdrenoGmuPageBytes,&plan))!=kIOReturnSuccess)
        return refuse(f,A830S3StepContext+A830S3Cb2,A830ReasonFirmware,0,r,0,r);
    if((r=d->gmu_memory.allocate(plan,oas))!=kIOReturnSuccess)
        return refuse(f,A830S3StepContext+A830S3Cb2,A830ReasonNoMemory,plan.count,r,plan.cache_bytes,r);
    const NativeAdrenoGmuContextConfig gmu={d->smmu.programmer(),b->cb_gmu,unsigned(b->cb_gmu)+1u,survey.slot_gmu,b->sid_gmu,gmuMap};
    if((r=d->gmu_context.bringUp(gmu,&d->gmu_report))!=kIOReturnSuccess)
        return contextFailure(f,d->gmu_report,A830S3Cb2,r,NativeAdrenoGmuContext::Program,NativeAdrenoGmuContext::Attach);
    /* The GPU context (CB0, slot 0, SID 0, ASID 1): the TTBR1 guard, the LPAC stream (SID 1
     * on slot 3, before CP_SQE_CNTL = 1, 4.5.5) and the kernel buffers of 4.6.2. */
    adreno830_status_step(A830S3StepContext+A830S3Cb0);
    NativeAdrenoGpuContextConfig gpu={};
    gpu.programmer=d->smmu.programmer();gpu.bank=b->cb_gpu;gpu.asid=unsigned(b->cb_gpu)+1u;
    gpu.slot=survey.slot_gpu;gpu.lpac_slot=survey.slot_lpac;gpu.sid=b->sid_gpu;gpu.lpac_sid=b->sid_lpac;
    if((r=d->gpu_context.bringUp(gpu,&d->gpu_report))!=kIOReturnSuccess) {
        const uint16_t bank=d->gpu_report.step==NativeAdrenoGpuContext::Lpac?A830S3Lpac:A830S3Cb0;
        return contextFailure(f,d->gpu_report,bank,r,NativeAdrenoGpuContext::Program,NativeAdrenoGpuContext::Lpac);
    }
    if((r=d->gpu_context.buffers(d->buffers))!=kIOReturnSuccess)
        return refuse(f,A830S3StepContext+A830S3Cb0,A830ReasonNoMemory,NativeAdrenoGpuContext::Ready,r,0,r);
    /* 4.5.6: CP_SMMU_APERTURE for CB0, recorded only: on the S3 page (" AP<state>"), in one note per boot ("gpu aperture <state>
     * x0=<x0>"). */
    adreno830_status_step(A830S3StepAperture);
    d->smmu.grantAperture(b->cb_gpu);
    d->smmu.fillStatus(&s);
    int64_t x0=0;
    const uint32_t aperture=d->smmu.apertureState(&x0);
    traceAperture(aperture,x0);
    return kIOReturnSuccess;
}

/* ===== S4: firmware memory =========================================================================================== */
void bindGmuServices(Adreno830Device *d)
{
    d->gmu_mmio={};
    const unsigned ids[A830GmuWindows]={A830WinGmu,A830WinGmuAo,A830WinRscc,A830WinGpu,A830WinCxMisc};
    for(unsigned i=0;i<A830GmuWindows;++i) {d->gmu_mmio.base[i]=d->win[ids[i]].base;d->gmu_mmio.bytes[i]=uint32_t(d->win[ids[i]].bytes);}
    A830GmuBindMmio(&d->gmu_mmio,&d->gmu_io);
    traceBindGmu(d);
    d->gmu_os={nullptr,gmuNow,gmuSleep,gmuDelay,gmuCounter,gmuIrqDisable,gmuIrqRestore};
    d->gmu_irq_ops={spiAttach,spiDisable,spiEnable,gmuWorkAllocate,gmuWorkKick};
    d->cx_timer.io=&d->gmu_io;d->cx_timer.os=&d->gmu_os;
}
IOReturn stageFirmware(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    Adreno830Status &s=adreno830_status;
    bindGmuServices(d);
    /* 4.4.2: the CX always-on counter seeded from the CPU counter, before the GMU firmware is loaded; once per boot (a830CxTimerSeed
     * is a no-op once seeded, so a recovery with CX up never reseeds it). */
    adreno830_status_step(A830S4StepTimer);
    IOReturn r;
    {   /* the seed times its own AO_COUNTER writes with interrupts off: no lines inside */
        TraceQuiet quiet("cx timer seed: AO_COUNTER 3d9e200/204 writes not logged");
        r=a830CxTimerSeed(d->cx_timer);
    }
    traceNote("cx timer seed",2,uint32_t(r),d->cx_timer.seeds);
    if(r!=kIOReturnSuccess)return refuse(f,A830S4StepTimer,A830ReasonUnexpectedState,A830_CX_MISC_PHYS+0x200,r,0,r);
    s.aux[0]=d->cx_timer.seed;s.aux[1]=d->cx_timer.skew;
    /* The DDR blocks of the GMU image into the regions CB2 maps; the log and HFI regions zeroed (the persistent one only at
     * allocation). The TCM blocks follow at B4 of every cold boot. */
    adreno830_status_step(A830S4StepGmuFirmware);
    if((r=A830GmuFirmware::load(d->gmu_blocks,d->gmu_io,d->gmu_memory,A830GmuLoadDdr))!=kIOReturnSuccess) {
        return refuse(f,A830S4StepGmuFirmware,r==kIOReturnBadArgument?A830ReasonFirmware:r==kIOReturnNotReady?A830ReasonNoMemory:
                      A830ReasonReadback,0,r,0,r);
    }
    d->gmu_memory.clear(1u<<NativeAdrenoGmuRegionLog|1u<<NativeAdrenoGmuRegionHfi);
    uint32_t tcm=0;
    for(uint32_t i=d->gmu_blocks.metadata;i<d->gmu_blocks.count;++i)
        if(d->gmu_blocks.block[i].target!=A830GmuTargetDdr)tcm+=d->gmu_blocks.block[i].size;
    s.aux[2]=d->gmu_blocks.count|uint64_t(d->gmu_memory.layout().cache_bytes)<<32;s.aux[4]=tcm;
    /* SQE and AQE without their first dword into the GPU buffers at 0x100000 / 0x180000 (4.9). */
    size_t sqe=0,aqe=0;
    adreno830_status_step(A830S4StepSqe);
    const NativeAdrenoGpuBuffer &sqeBuffer=d->buffers[GpuBufferSqe],&aqeBuffer=d->buffers[GpuBufferAqe];
    if((r=A830Cp::stageMicrocode(b->sqe_fw.bytes,b->sqe_fw.length,const_cast<void *>(sqeBuffer.cpu),size_t(sqeBuffer.bytes),&sqe))
       !=kIOReturnSuccess)
        return refuse(f,A830S4StepSqe,A830ReasonFirmware,sqeBuffer.iova,b->sqe_fw.length,sqeBuffer.bytes,r);
    adreno830_status_step(A830S4StepAqe);
    if((r=A830Cp::stageMicrocode(b->aqe_fw.bytes,b->aqe_fw.length,const_cast<void *>(aqeBuffer.cpu),size_t(aqeBuffer.bytes),&aqe))
       !=kIOReturnSuccess)
        return refuse(f,A830S4StepAqe,A830ReasonFirmware,aqeBuffer.iova,b->aqe_fw.length,aqeBuffer.bytes,r);
    s.aux[3]=sqe|uint64_t(aqe)<<32;
    /* The rings with what a switch needs, and a zero power-up list page (filled after the ZAP, 4.11 step 10). */
    adreno830_status_step(A830S4StepBuffers);
    const NativeAdrenoRingIo ring={nullptr,dwordWrite,dwordRead,dwordBarrier,nullptr,ahbFenceStatus,ringDelay,nullptr,nullptr};
    const NativeAdrenoGpuBuffer &pwrup=d->buffers[GpuBufferPwrup];
    if(!d->rings[A830Rings::High].attached() && (r=d->rings.attach(ring,d->buffers,d->gpu_context.ttbr0()))!=kIOReturnSuccess)
        return refuse(f,A830S4StepBuffers,A830ReasonArgument,GpuRingIova,r,0,r);
    memset(const_cast<void *>(pwrup.cpu),0,size_t(pwrup.bytes));
    __asm__ volatile("dsb sy" ::: "memory");
    return kIOReturnSuccess;
}

/* ===== S5: GMU and HFI =============================================================================================== */
uint8_t busOfLevel(uint8_t level)
{
    const A830VoteTables &v=g830.votes;
    return level>=1 && level<=v.levels?v.level[level-1].bus:2;
}
/* The S5 page (Adreno830Status.h); the AO status is the sticky word the page shows. */
void recordGmu()
{
    Adreno830Status &s=adreno830_status;
    const A830GmuReport &r=g830.gmu.report();
    const A830Hfi &h=g830.hfi;
    auto u16=[](uint32_t v) {return uint64_t(v<0xffffu?v:0xffffu);};
    s.aux[0]=r.core|uint64_t(r.hfi)<<32;
    s.aux[1]=r.init_result|u16(r.init_us/1000)<<32;
    s.aux[2]=h.status(A830HfiM1Perf)|uint64_t(h.status(A830HfiM2Bw))<<16|uint64_t(h.status(A830HfiM6CoreFwStart))<<32|
             uint64_t(h.status(A830HfiM8Start))<<48;
    s.aux[3]=h.status(A830HfiM9Vote)|uint64_t(h.status(A830HfiM5Ifpc))<<16|uint64_t(r.oob_us)<<32;
    s.aux[4]=r.gx_pwrclk|uint64_t(r.rpmh_state)<<32;
    s.aux[5]=uint64_t(r.info_last)<<32;
    adreno830_status_sticky(A830StickyGmuAo,r.ao_last);
}
IOReturn gmuFailure(Adreno830Failure *f,IOReturn r)
{
    const A830GmuFailure &gf=g830.gmu.failure();
    return refuse(f,gf.step,gf.reason?gf.reason:A830ReasonTimeout,gf.reg,gf.value,gf.expect,r);
}
IOReturn hfiFailure(Adreno830Failure *f,IOReturn r)
{
    const A830HfiFailure &hf=g830.hfi.failure();
    return refuse(f,hf.step,hf.reason?hf.reason:A830ReasonHfiStatus,hf.hdr,hf.value,hf.expect,hf.ior?hf.ior:r);
}
IOReturn bindGmu(Adreno830Device *d,Adreno830Failure *f)
{
    if(d->gmu_bound)return kIOReturnSuccess;
    const Adreno830Board *b=d->board;
    if(!d->hfi_mutex)d->hfi_mutex=os().mutex_alloc?os().mutex_alloc():nullptr;
    if(!d->hfi_mutex)return refuse(f,A830S5StepBind,A830ReasonNoMemory,0,0,0,kIOReturnNoMemory);
    d->hfi_io={nullptr,hfiRead,hfiWrite,hfiSleep,hfiNow,hfiLock,hfiUnlock,hfiFaulted};
    d->hfi.setIo(d->hfi_io);
    d->gx_voter={};d->gx_voter.drv2=&d->drv2_io;d->gx_voter.res=&d->rpmh;
    d->gmu_hooks={nullptr,hookResetQueues,hfiLock,hfiUnlock,hookDrainDebug,hookGmuFault,A830GmuGxVote,&d->gx_voter};
    A830GmuConfig config={};
    A830GmuDefaultConfig(&config);
    config.diag=b->knobs.diag;config.hfi_irq=b->irq_hfi;config.gmu_irq=b->irq_gmu;
    const IOReturn r=d->gmu.bind(d->gmu_io,d->gmu_os,config,&d->gmu_blocks,&d->gmu_memory,&d->gmu_hooks);
    if(r!=kIOReturnSuccess)return refuse(f,A830S5StepBind,A830ReasonArgument,0,r,0,r);
    d->gmu_bound=true;
    return kIOReturnSuccess;
}
IOReturn hfiInit(Adreno830Device *d,A830HfiLayout layout,Adreno830Failure *f)
{
    GpuMemory *shared=d->gmu_memory.hfi();
    const IOReturn r=shared && shared->mapping()?
        d->hfi.init(static_cast<volatile uint32_t *>(shared->mapping()),NativeAdrenoGmuHfiIova,layout):kIOReturnNotReady;
    if(r!=kIOReturnSuccess)return refuse(f,A830S5StepHfiInit,A830ReasonArgument,NativeAdrenoGmuHfiIova,r,0,r);
    d->hfi_initialized=true;
    return kIOReturnSuccess;
}
/* One GMU start after the firmware DDR blocks are in place: B1-B8, the HFI start messages (M9 = level/bus), the host DDR
 * floor once per boot, OOB_GPU and the GX power confirmation, the GMU-side counters. *fatal (when not null) says a retry
 * cannot help: a host resource request (reason 22) or the GX confirmation (no GX register may be touched, 4.7.8). */
IOReturn gmuStartOnce(Adreno830Device *d,uint8_t level,uint8_t bus,bool ifpc,Adreno830Failure *f,bool *fatal)
{
    const Adreno830Board *b=d->board;
    if(fatal)*fatal=false;
    uint32_t init=0;
    IOReturn r=d->gmu.coldBoot(&init);
    if(r!=kIOReturnSuccess)return gmuFailure(f,r);
    /* 336/337 after B8 (4.12.2, optional: a failure is in irq_off and the fatal bits are polled). */
    if(!d->gmu.interruptsWired() && !d->gmu.interruptsOff()) {
        adreno830_status_step(A830S5StepIrqs);
        d->gmu.attachInterrupts(d->gmu_irq_ops);
    }
    A830HfiStartOptions options={};
    options.flags=A830HfiStartDefault|((b->knobs.hfi&2u)?A830HfiStartDeferStart:0u)|(ifpc?A830HfiStartIfpc:0u)|
                  (d->acd_ready && d->votes.acd_levels?A830HfiStartAcd:0u);
    options.level=level;options.bus=bus;options.ifpc_hysteresis=0x1680;options.hfi_version=d->gmu.report().hfi;
    adreno830_status_step(A830S5StepM1);
    if((r=d->hfi.start(d->votes,options))!=kIOReturnSuccess) {
        if(fatal)*fatal=d->hfi.failure().reason==A830ReasonGmuHostResource;
        return hfiFailure(f,r);
    }
    d->acd_running=(options.flags&A830HfiStartAcd)!=0;
#ifndef ADRENO830_HOST_TEST
    /* The ACD outcome once per boot (the first GMU start): what the AOSS answered to the QMP message (S1), whether the table has ACD
     * levels and whether the GMU took the table (FEATURE_CTRL ACD + ACD_TBL acknowledged). Without it the DCVS ceiling is the fastest
     * level without an ACD value (A830Dcvs::setAcd). */
    if(!d->floor_done)
        IOLog("Sm8750Gpu: gpu acd: qmp %s (pagani-gpu-acd=%u), table %u ACD levels (mask %#x), GMU %s\n",
              adreno830_status.qmp==A830QmpDone?"accepted":adreno830_status.qmp==A830QmpTimeout?"TIMED OUT":
              adreno830_status.qmp==A830QmpRefused?"REFUSED":"not sent",unsigned(b->knobs.acd),unsigned(d->votes.acd_levels),
              unsigned(d->votes.acd_mask),d->acd_running?"took the ACD table: ACD on":d->acd_ready?"not asked (no ACD level)":"ACD off");
#endif
    /* After the first GX_BW_PERF_VOTE answer: the host DDR floor (default = the boot level: nothing is sent), then the
     * software fuse once more (4.3.3, 4.7.6). */
    if(!d->floor_done) {
        adreno830_status_step(A830S5StepDdrFloor);
        if(b->knobs.ddr_floor<b->knobs.ddr_boot) {
            const int rc=Sm8750RpmhHostDdr(&d->host,0,adreno830_ddr_kbps(b->knobs.ddr_floor));
            if(rc!=Sm8750RpmhOk) {
                if(fatal)*fatal=true;
                return refuse(f,A830S5StepDdrFloor,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),
                              adreno830_ddr_kbps(b->knobs.ddr_floor),kIOReturnIOError);
            }
        }
        (void)dwordOr(A8XX_CX_MISC_SW_FUSE_VALUE,0);
        d->floor_done=true;
    }
    adreno830_status_step(A830S5StepOob);
    uint32_t ack=0;
    if((r=d->gmu.oobSet(&ack))!=kIOReturnSuccess)return gmuFailure(f,r);
    if(b->knobs.hfi&2u) {   /* KGSL non-hwsched order: START after the OOB (pagani-gpu-hfi bit1) */
        adreno830_status_step(A830S5StepM1+7);
        if((r=d->hfi.sendStart())!=kIOReturnSuccess)return hfiFailure(f,r);
    }
    adreno830_status_step(A830S5StepGx);
    if((r=d->gmu.waitGxOn(A830_T_GX_ON_US))!=kIOReturnSuccess) {
        if(fatal)*fatal=true;
        return gmuFailure(f,r);
    }
    adreno830_status_step(A830S5StepCounters);
    if((r=d->gmu.writeCounters())!=kIOReturnSuccess) {
        if(fatal)*fatal=true;
        return gmuFailure(f,r);
    }
    return kIOReturnSuccess;
}
/* The AOP's ACD state again (val 0 once the GMU refused the ACD table). */
int resendAcdState(Adreno830Device *d,int value)
{
    if(!mapped(A830WinAossMsgram) || !mapped(A830WinIpcc))return -1;
    qmpTake();
    const int rc=Sm8750AossQmpSendAcdState(&d->qmp,value);
    qmpGive();
    return rc;
}
IOReturn stageGmu(Adreno830Device *d,Adreno830Failure *f)
{
    Adreno830Status &s=adreno830_status;
    IOReturn r=bindGmu(d,f);
    if(r!=kIOReturnSuccess)return r;
    /* The HFI queues are built while the GMU is held in reset (4.7.5). */
    adreno830_status_step(A830S5StepHfiInit);
    A830HfiLayout layout=A830HfiLayoutLinux;
    if((r=hfiInit(d,layout,f))!=kIOReturnSuccess)return r;
    /* The level of the first GX_BW_PERF_VOTE (HFI M9): the board's initial level; the DCVS starts from it. */
    d->level=d->votes.initial?d->votes.initial:2;
    d->bus=busOfLevel(d->level);
    /* B1-B8, M1..M9, OOB, GX: at most three cold boots with a forced power-off between them (4.7.3); the last failure keeps
     * its state for the diagnosis. */
    for(uint16_t attempt=1;;++attempt) {
        s.attempts=attempt;
        bool fatal=false;
        *f={};
        r=gmuStartOnce(d,d->level,d->bus,false,f,&fatal);
        recordGmu();
        if(r==kIOReturnSuccess) {
            /* The GMU's RSC votes gfx and gmxc itself now: S1's APPS votes go (A830PowerOps::gxSupply). */
            const int rc=Sm8750RpmhHostGx(&d->host,0);
            recordTcs(d->host.last);
            if(rc!=Sm8750RpmhOk)
                return refuse(f,A830S5StepGxSupply,A830ReasonRpmh,d->host.last.step,uint64_t(int64_t(rc)),d->host.last.tcs,
                              kIOReturnIOError);
            return kIOReturnSuccess;
        }
        /* The GMU refused the ACD feature or table (HFI M3): ACD is a hardware precondition of the levels that carry it, not of the
         * GPU, so the next start goes without it and the DCVS runs below the first ACD level (A830Dcvs::setAcd). */
        if(!fatal && d->acd_ready && d->hfi.failure().step==A830S5StepM1+2) {
            d->acd_ready=false;
            const int rc=resendAcdState(d,0);
#ifndef ADRENO830_HOST_TEST
            IOLog("Sm8750Gpu: gpu acd: the GMU refused the ACD table (value %#x): AOP told val 0 (rc %d), the next start runs without ACD\n",
                  unsigned(d->hfi.failure().value),rc);
#endif
        }
        if(fatal || attempt>=3)return r;
        /* Not one acknowledgement with the Linux queue layout: the KGSL layout on the next attempt (4.7.5). */
        const bool kgsl=layout==A830HfiLayoutLinux && f->step>=A830S5StepM1 && f->step<=A830S5StepM9 && !d->hfi.firstAckSeen();
        d->gmu.forceOff();
        d->hfi.stop();
        if(kgsl) {
            layout=A830HfiLayoutKgsl;
            Adreno830Failure ignored={};
            hfiInit(d,layout,&ignored);
        }
    }
}

/* ===== S6: command processor ========================================================================================= */
IOReturn cpFailure(Adreno830Failure *f,IOReturn r)
{
    const A830CpFailure &cf=g830.cp.failure();
    return refuse(f,cf.step,cf.reason?cf.reason:A830ReasonCpFault,cf.reg,cf.value,cf.expect,r);
}
IOReturn bindCp(Adreno830Device *d,Adreno830Failure *f)
{
    if(d->cp.attached())return kIOReturnSuccess;
    if(!d->mmio_mutex)d->mmio_mutex=os().mutex_alloc?os().mutex_alloc():nullptr;
    d->cp_io={nullptr,dwordWrite,dwordRead,dwordBarrier,cpSleep,cpDelay,cpNow,d->mmio_mutex?mmioLock:nullptr,
              d->mmio_mutex?mmioUnlock:nullptr};
    d->cp_smmu={nullptr,cpLpacRoute,cpRecordSticky};
    const IOReturn r=d->cp.attach(&d->cp_io,&d->rings[A830Rings::High],&d->cp_smmu);
    if(r!=kIOReturnSuccess)return refuse(f,A830S6StepAttach,A830ReasonArgument,0,r,0,r);
    return kIOReturnSuccess;
}
/* hw_init, microcode bases, ring, SQE start and CP_ME_INIT (4.8, 4.9): the idle criterion within 2 s. */
IOReturn cpStartOnce(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    A830HwInitConfig config=A830HwInitDefaults();
    config.ubwc_mode=b->ubwc_mode;config.highest_bank_bit=b->highest_bank_bit;config.min_access_length=b->min_access_length;
    config.gmem_base=A830_GMEM_BASE;config.uche_trap_base=A830_UCHE_TRAP_ADDR;
    IOReturn r=d->cp.hwInit(config);
    if(r!=kIOReturnSuccess)return cpFailure(f,r);
    if((r=d->cp.loadMicrocode(GpuSqeIova,GpuAqeIova))!=kIOReturnSuccess)return cpFailure(f,r);
    d->rings.restart();
    const NativeAdrenoGpuBuffer &ring=d->buffers[GpuBufferRing],&memptrs=d->buffers[GpuBufferMemptrs];
    if((r=d->cp.startRing(ring.iova,ring.bytes,memptrs.iova))!=kIOReturnSuccess)return cpFailure(f,r);
    uint32_t fence=0;
    if((r=d->cp.startCp(GpuPwrupIova,&fence))!=kIOReturnSuccess) {
        d->cp.dumpStall(&adreno830_status);
        return cpFailure(f,r);
    }
    return kIOReturnSuccess;
}
IOReturn stageCp(Adreno830Device *d,Adreno830Failure *f)
{
    IOReturn r=bindCp(d,f);
    if(r!=kIOReturnSuccess)return r;
    adreno830_status_step(A830CpStepClearHalt);
    if((r=cpStartOnce(d,f))!=kIOReturnSuccess)return r;
    d->cp.dumpStall(&adreno830_status);   /* the S6 page: RPTR/WPTR, RBBM, SQE PCs (record) */
    return kIOReturnSuccess;
}

/* ===== S7: ZAP and secure exit ======================================================================================= */
IOReturn stageZap(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    adreno830_status_step(A830S7StepZapInit);
#ifndef ADRENO830_HOST_TEST
    const A830ZapMemoryOps *memory=A830ZapKernelMemory();
#else
    const A830ZapMemoryOps *memory=nullptr;
#endif
    IOReturn r=d->zap.init(&d->scm,memory);
    if(r!=kIOReturnSuccess)return refuse(f,A830S7StepZapInit,A830ReasonArgument,0,r,0,r);
    /* 4.11 steps 1-7: MDT checks, metadata, PAS_INIT_IMAGE, MEM_SETUP, segment copy, AUTH_AND_RESET; once per boot. */
    adreno830_status_step(A830ZapStepParse);
    adreno830_board_scm_hold(1);   /* UniXNU-piano: PAS 13's init_image .. auth_and_reset, one secure-call critical section */
    r=d->zap.load(b->zap_fw.bytes,size_t(b->zap_fw.length),b->zap.phys,b->zap.bytes);
    adreno830_board_scm_hold(0);
    d->zap.noteStatus();
    if(r!=kIOReturnSuccess) {
        A830ZapFailure zf={};
        d->zap.failure(&zf);
        return refuse(f,zf.step,zf.reason?zf.reason:A830ReasonSmc,zf.reg,zf.value,zf.expect,r);
    }
    /* Steps 8-11: CP_SET_SECURE_MODE 0 and idle, RB_GC_GMEM_PROTECT, the power-up list (first time), HWCG. */
    adreno830_status_step(A830ZapStepSecureMode);
    if((r=d->cp.finishSecure(const_cast<void *>(d->buffers[GpuBufferPwrup].cpu),A830_T_CP_IDLE_US))!=kIOReturnSuccess) {
        d->cp.dumpStall(&adreno830_status);
        return cpFailure(f,r);
    }
    /* Step 12: OOB_GPU cleared (IFPC off: GX stays powered, 4.7.8). */
    adreno830_status_step(A830ZapStepOobClear);
    d->gmu.oobClear();
    d->zap.noteStatus();
    return kIOReturnSuccess;
}

/* ===== S8: interrupts, fences, coherence ============================================================================= */
uint8_t faultCause(uint8_t kind)
{
    switch(kind) {
    case A830IrqFaultHang: return A830FaultHang;
    case A830IrqFaultCpHwError: return A830FaultCpHwError;
    case A830IrqFaultWatchdog: return A830FaultWatchdog;
    case A830IrqFaultGmu: return A830FaultGmu;
    case A830FaultWptr: return A830FaultWptrFence;
    case A830IrqFaultSelfTest: return A830FaultSelfTest;
    default: return A830FaultHfi;
    }
}
void irqDeviceLost(void *,const A830FaultReport *report)
{
    g830.recovery.report(faultCause(report->kind),report->detail);
}
void hookGmuFault(void *,uint16_t reason,uint32_t info,uint32_t ao)
{
    const uint8_t cause=(ao&1u) && reason!=A830ReasonF2hError?A830FaultGmuWatchdog:A830FaultGmu;
    g830.recovery.report(cause,uint64_t(info)|uint64_t(ao)<<32);
}
void irqRetire(void *,uint32_t) {g830.gpu.retired();}
void irqSmmuSnapshot(void *,uint32_t *fsr,uint64_t *far)
{
    const uint64_t cb=g830.smmu.contextOffset(g830.board->cb_gpu);
    *fsr=smmuRead(uint32_t(cb+A830_SMMU_CB_FSR));
    *far=smmuFar(cb);
}
void irqErrorNoted(void *,uint32_t) {}
/* The self-test's view of the GPU address space (V4 and V9, 4.14.2): one cacheable probe page at a time, mapped at a fixed
 * kernel address below the GMEM window. */
enum : uint64_t {ProbeIova=0x00310000};
IOReturn probeAllocate(void *,A830SelfTestPage *page)
{
    const IOReturn r=g830.probe.allocate(GpuPageSize,g830.gpu_context.outputBits(),true);
    page->cpu=static_cast<volatile uint32_t *>(g830.probe.mapping());
    return r;
}
void probeRelease(void *,A830SelfTestPage *) {g830.probe.release();}
IOReturn probeMap(void *,A830SelfTestPage *page,unsigned mode)
{
    GpuSpace &space=g830.gpu_context.space();
    IOReturn r=space.reserveAt(&g830.probe_range,ProbeIova,GpuPageSize);
    if(r!=kIOReturnSuccess)return r;
    const unsigned permissions=ArmSmmu4KRead|(mode==A830SelfTestMapCoherentRw?unsigned(ArmSmmu4KWrite):0u);
    r=space.map(&g830.probe_range,g830.probe,{permissions,mode!=A830SelfTestMapUncached});
    if(r!=kIOReturnSuccess)space.release(&g830.probe_range);
    page->iova=ProbeIova;
    return r;
}
void probeUnmap(void *,A830SelfTestPage *) {g830.gpu_context.space().release(&g830.probe_range);}
void probeMaintain(void *,A830SelfTestPage *page,unsigned op)
{
    GpuCacheMaintain(const_cast<uint32_t *>(page->cpu),GpuPageSize,op==A830SelfTestClean?GpuCacheClean:
        op==A830SelfTestInvalidate?GpuCacheInvalidate:GpuCacheCleanInvalidate);
}
uint32_t probeFaults(void *,uint64_t *far)
{
    const uint64_t cb=g830.smmu.contextOffset(g830.board->cb_gpu);
    const uint32_t fsr=smmuRead(uint32_t(cb+A830_SMMU_CB_FSR))&A830_SMMU_FSR_FAULT_MASK;
    if(fsr) {
        if(far)*far=smmuFar(cb);
        smmuWrite(uint32_t(cb+A830_SMMU_CB_FSR),fsr);
        adreno830_status_sticky(A830StickyCb0Fsr,fsr);
    }
    return fsr;
}
IOReturn ringSubmit(void *ring,const uint32_t *words,size_t count,uint32_t *fence)
{
    return static_cast<NativeAdrenoRing *>(ring)->submit(words,count,fence);
}
void bindPower(Adreno830Device *d);
/* A830Fence::signal (interrupt context): the rings move on, whoever waits for a job wakes, and so does a suspend that waits for the work
 * in flight. */
void fenceSignalled(void *context)
{
    auto *d=static_cast<Adreno830Device *>(context);
    d->gpu.completed();
    d->power_state.noteRetired();
}
IOReturn stageFence(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    adreno830_status_step(A830S8StepStart);
    A830IrqConfig irq={};
    irq.gpu=traceIrqWindow(0,A830WinGpu,a830MmioDirect(d->win[A830WinGpu].base));
    irq.gmu=traceIrqWindow(1,A830WinGmu,a830MmioDirect(d->win[A830WinGmu].base));
    irq.cx_misc=traceIrqWindow(2,A830WinCxMisc,a830MmioDirect(d->win[A830WinCxMisc].base));
    irq.platform=nullptr;irq.fence=&d->fence;
    irq.hooks={nullptr,d->mmio_mutex?mmioLock:nullptr,d->mmio_mutex?mmioUnlock:nullptr,irqRetire,irqDeviceLost,irqSmmuSnapshot,
               irqErrorNoted};
    IOReturn r=d->irq.start(irq);
    if(r!=kIOReturnSuccess)return refuse(f,A830S8StepStart,A830ReasonNoMemory,0,r,0,r);
    const A830FenceConfig fence={static_cast<volatile uint32_t *>(const_cast<void *>(d->buffers[GpuBufferMemptrs].cpu)),&d->irq,
                                 fenceSignalled,d};
    if((r=d->fence.start(fence))!=kIOReturnSuccess)return refuse(f,A830S8StepStart,A830ReasonNoMemory,1,r,0,r);
    bindPower(d);
    /* 332 (the only hard interrupt dependency), CP_MEM_WRITE with an IRQ fence, the counters, the coherence probes (4.14.2). */
    A830SelfTestEnv env={};
    env.irq=&d->irq;env.fence=&d->fence;env.ring=&d->rings[A830Rings::High];env.submit=ringSubmit;
    env.scratch=static_cast<volatile uint32_t *>(const_cast<void *>(d->buffers[GpuBufferScratch].cpu));
    env.scratch_iova=GpuScratchIova;
    env.vm={nullptr,probeAllocate,probeRelease,probeMap,probeUnmap,probeMaintain,probeFaults};
    A830SelfTest test(env);
    A830SelfTestFailure failure={};
    r=test.run(b->irq_gpu,&d->selftest,&failure);
    if(r!=kIOReturnSuccess)
        return refuse(f,failure.step,failure.reason?failure.reason:A830ReasonIrqWiring,failure.reg,failure.value,failure.expect,r);
    /* 112 (GPU_CC frequency-limit events), optional. */
    adreno830_status_step(A830S8StepCxHost);
    d->irq.attachCxHost(b->irq_cx_host);
    return kIOReturnSuccess;
}

/* ===== S9: the service =============================================================================================== */
IOReturn gpuAcquire(void *) {return g830.power_state.acquire();}
void gpuRelease(void *) {g830.power_state.release();}
bool gpuReady(void *) {return g830.power_state.phase()==A830PowerActive && !g830.power_state.suspended();}
void gpuPlaced(void *)
{
    adreno830_status_add64(&adreno830_status.submits,1);
    adreno830_dcvs_submit();
}
bool gpuPolled(void *) {return g830.fence.polling();}
void gpuRingFailed(void *)
{
    g830.recovery.report(A830FaultWptrFence,g830.rings[A830Rings::High].wptrStats().failures+g830.rings[A830Rings::Low].wptrStats().failures);
}
bool gpuAwake(void *) {return g830.power_state.accessBegin(false);}
void gpuAwakeEnd(void *) {g830.power_state.accessEnd(false);}
bool gpuStill(void *) {return g830.power_state.waitStill();}
/* After every start of the CP, with the rings idle and nobody else on them: a wake or a recovery that is not over, or S9 before a program can
 * open the device. */
IOReturn pairClocks(A830ClockPair *pair)
{
    constexpr size_t at=GpuPageSize-sizeof(uint64_t);      /* past what the self-test used */
    auto *slot=reinterpret_cast<volatile uint64_t *>(static_cast<volatile uint8_t *>(const_cast<void *>(g830.buffers[GpuBufferScratch].cpu))+at);
    return a830PairClocks(g830.rings[A830Rings::High],slot,GpuScratchIova+at,a830NsToAbs(10000000),a830Now,pair);
}
IOReturn stageMetal(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    adreno830_status_step(A830S9StepPublish);
    GpuInfo info{};
    info.chip_id=b->chip_id;info.flags=GpuInfoCached;
    info.gmem_base=A830_GMEM_BASE;info.gmem_bytes=A830_GMEM_BYTES;info.uche_trap_base=A830_UCHE_TRAP_ADDR;
    info.highest_bank_bit=b->highest_bank_bit;info.ubwc_swizzle=A830_UBWC_SWIZZLE;info.ubwc_version=b->ubwc_mode;
    info.macrotile_mode=A830_UBWC_MACROTILE_MODE;
    info.max_bo_bytes=GpuMemoryMaxBytes;info.budget_bytes=d->budget_bytes=uint64_t(b->memory_mib)<<20;
    d->gpu_context.space().setPower({nullptr,gpuAwake,gpuAwakeEnd,gpuStill});
    GpuDeviceConfig config{};
    config.rings=&d->rings;config.space=&d->gpu_context.space();config.info=info;config.output_bits=d->gpu_context.outputBits();
    config.render_reserve=uint64_t(b->render_reserve_mib)<<20;
    config.services={nullptr,gpuAcquire,gpuRelease,gpuReady,gpuPlaced,gpuPolled,gpuRingFailed,boot_progress_gpu_event,
                     nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr};
    A830ClockPair clocks{};
    IOReturn r=pairClocks(&clocks);
    if(r!=kIOReturnSuccess)return refuse(f,A830S8StepTimer,A830ReasonTimeout,A8XX_CP_ALWAYS_ON_COUNTER,r,0,r);
    if((r=GpuPublish(&d->gpu,config))!=kIOReturnSuccess)return refuse(f,A830S9StepPublish,A830ReasonPublish,0,r,0,r);
    d->gpu.setClock(clocks.gpu,clocks.cpu);
    d->published=true;   /* the service owns the address space and the rings from here on */
    return kIOReturnSuccess;
}

/* ===== S10: DCVS (and the power/recovery bindings, from S8 on) ======================================================= */
/* What the first power-up after a CX power-off found (A830Suspend.h A830CxWakeReading): GPU_CC's kept words against the
 * ones read after the last power-up, the power-up's own failure, and CX_MISC TCM_RET_CNTL. Only that first power-up
 * records, so a recovery's later attempt does not overwrite the wake's reading before the wake's line is printed. */
static_assert(unsigned(A830CxKeptWords)==unsigned(Sm8750GpuKeptWords),"A830CxWakeReading holds Sm8750GpuPowerReadKept's words");
static_assert(sizeof A830CxWakeReading::gdscUp==Sm8750GpuGdscWords*sizeof(uint32_t),"A830CxWakeReading holds the GDSC's words");
uint32_t gKeptAfterPowerUp[Sm8750GpuKeptWords],gGdscAfterPowerUp[Sm8750GpuGdscWords],gGdscAfterPowerOff[Sm8750GpuGdscWords];
Sm8750GpuPowerDiag gDiagAfterPowerUp;
/* The last Sm8750RpmhHostGx(on) of opGxSupply, for the reading of the power-up that follows it. */
struct {uint8_t gfx,gmxc;int16_t rc;bool sent;} gGxLast;
uint8_t aonOff(const Sm8750GpuPowerDiag &d)
{
    uint8_t bits=0;
    for(unsigned i=0;i<Sm8750GpuDiagAon;++i)bits|=uint8_t((d.aon[i]>>31)<<i);
    return bits;
}
A830CxClocks cxClocks(const Sm8750GpuPowerDiag &d)
{
    A830CxClocks c{};
    c.aonOff=aonOff(d);
    for(unsigned i=0;i<Sm8750GpuDiagAon;++i)c.aonEn|=uint8_t((d.aon[i]&1u)<<i);
    c.ahbOff=uint8_t(d.gcc_ahb>>31);c.ahbEn=uint8_t(d.gcc_ahb&1u);
    c.gpll0Vote=uint8_t(d.gcc_vote>>15&1u);c.gpll0DivVote=uint8_t(d.gcc_vote>>16&1u);c.gpll0Lock=uint8_t(d.gpll0_mode>>31);
    c.valid=true;
    return c;
}
/* The clocks as a wake finds them, before its gxSupply and power-up (only the first power-up after a power-off reads them). */
A830CxClocks gClocksPre;
bool gKeptValid,gCxWakeArmed;
A830CxWakeReading gCxWake;
void keepPowerUpWords()
{
    gKeptValid=Sm8750GpuPowerReadKept(&g830.power_io,gKeptAfterPowerUp)==Sm8750GpuPowerOk;
    (void)Sm8750GpuPowerReadGdsc(&g830.power_io,gGdscAfterPowerUp);
    (void)Sm8750GpuPowerReadDiag(&g830.power_io,&gDiagAfterPowerUp);
}

/* A830PowerOps (ARCHITECTURE 4.17 P1, 4.13.4): the stage bodies again, without their once-per-boot parts. The ones that
 * re-run a stage body open a trace scope ("g op <name>", A830Trace.h): their accesses get lines as the bring-up's did. The
 * OOB, interrupt-line and counter operations (P2 calls them around GX accesses) do not. */
IOReturn opCxPowerOn(void *)
{
    TraceScope scope("cxPowerOn");
    const bool first=gCxWakeArmed;
    if(first) {
        const A830CxWakeReading last=gCxWake;
        A830CxWakeCarry(last,&gCxWake);
        for(unsigned i=0;i<Sm8750GpuGdscWords;++i) {
            gCxWake.gdscUp[i]=gGdscAfterPowerUp[i];
            gCxWake.gdscOff[i]=gGdscAfterPowerOff[i];
        }
        for(unsigned i=0;i<Sm8750GpuDiagCfg;++i)gCxWake.cfgUp[i]=gDiagAfterPowerUp.cfg[i];
        gCxWake.aonOffUp=aonOff(gDiagAfterPowerUp);gCxWake.ahbOffUp=gDiagAfterPowerUp.gcc_ahb>>31;
        gCxWake.gfxHlvl=gGxLast.gfx;gCxWake.gmxcHlvl=gGxLast.gmxc;gCxWake.gxRpmh=gGxLast.rc;gCxWake.gxSent=gGxLast.sent;
        gCxWake.clocksPre=gClocksPre;gClocksPre=A830CxClocks{};
        (void)Sm8750GpuPowerReadGdsc(&g830.power_io,gCxWake.gdscFound);
        gCxWake.rsccFound=rd(A830WinRscc,A830_RSCC_REG_BYTE(A8XX_RSCC_RSC_STATUS0_DRV0));
        if(gKeptValid && Sm8750GpuPowerReadKept(&g830.power_io,gCxWake.found)==Sm8750GpuPowerOk) {
            gCxWake.compared=Sm8750GpuKeptWords;
            for(unsigned i=0;i<Sm8750GpuKeptWords;++i) {
                gCxWake.kept[i]=gKeptAfterPowerUp[i];
                if(gCxWake.found[i]!=gKeptAfterPowerUp[i])gCxWake.lost|=1u<<i;
            }
        }
    }
    g830.power={};
    const Sm8750GpuPowerStatus power=Sm8750GpuPowerOn(&g830.power_io,&g830.power);
    if(power!=Sm8750GpuPowerOk) {
        if(first) {
            gCxWake.powerStatus=uint8_t(power);gCxWake.powerStep=uint8_t(g830.power.step);gCxWake.powerBlock=uint8_t(g830.power.block);
            gCxWake.powerOffset=g830.power.offset;gCxWake.powerValue=g830.power.value;
            (void)Sm8750GpuPowerReadGdsc(&g830.power_io,gCxWake.gdscFail);
            Sm8750GpuPowerDiag diag{};
            (void)Sm8750GpuPowerReadDiag(&g830.power_io,&diag);
            for(unsigned i=0;i<Sm8750GpuDiagCfg;++i)gCxWake.cfgFail[i]=diag.cfg[i];
            gCxWake.aonOffFail=aonOff(diag);gCxWake.ahbOffFail=diag.gcc_ahb>>31;
            gCxWakeArmed=false;
        }
        return scope.end(kIOReturnIOError);
    }
    keepPowerUpWords();
    return scope.end(kIOReturnSuccess);
}
/* A830PowerOps::gxSupply: the APPS gfx/gmxc votes around the CX GDSC (Sm8750RpmhHostGx); the send waits for both to complete. */
IOReturn opGxSupply(void *,bool on)
{
    if(on && gCxWakeArmed) {
        Sm8750GpuPowerDiag diag{};
        gClocksPre=Sm8750GpuPowerReadDiag(&g830.power_io,&diag)==Sm8750GpuPowerOk?cxClocks(diag):A830CxClocks{};
    }
    const int rc=Sm8750RpmhHostGx(&g830.host,on?1:0);
    recordTcs(g830.host.last);
    if(on)gGxLast={uint8_t(g830.host.gfx_hlvl),uint8_t(g830.host.gmxc_hlvl),int16_t(rc),true};
    return rc==Sm8750RpmhOk?kIOReturnSuccess:kIOReturnIOError;
}
/* A830PowerOps::cxLostFound, right after opCxPowerOn: CX_MISC is clocked again, so TCM_RET_CNTL can be read. */
bool opCxLostFound(void *)
{
    const uint32_t tcm=dwordOr(A8XX_CX_MISC_TCM_RET_CNTL,UINT32_MAX);
    const bool lost=tcm!=1 || (gCxWakeArmed && gCxWake.lost);
    if(gCxWakeArmed) {gCxWake.tcmRet=tcm;gCxWake.coldFound=lost;gCxWakeArmed=false;}
    return lost;
}
IOReturn opCxPowerOff(void *,uint32_t *warnings)
{
    TraceScope scope("cxPowerOff");
    gCxWakeArmed=true;
    g830.power={};
    const Sm8750GpuPowerStatus status=Sm8750GpuPowerOff(&g830.power_io,&g830.power);
    (void)Sm8750GpuPowerReadGdsc(&g830.power_io,gGdscAfterPowerOff);
    if(warnings)*warnings=g830.power.warnings;
    return scope.end(status==Sm8750GpuPowerOk?kIOReturnSuccess:kIOReturnIOError);
}
IOReturn opSmmuRestore(void *)
{
    TraceScope scope("smmuRestore");
    return scope.end(g830.smmu.restore());
}
void opCxTimerSeed(void *)
{
    TraceScope scope("cxTimerSeed");
    a830CxTimerLost(g830.cx_timer);
    IOReturn r;
    {
        TraceQuiet quiet("cx timer seed: AO_COUNTER 3d9e200/204 writes not logged");
        r=a830CxTimerSeed(g830.cx_timer);
    }
    traceNote("cx timer seed",2,uint32_t(r),g830.cx_timer.seeds);
}
IOReturn opGmuStart(void *,const A830GmuStartArgs *args,uint16_t *step)
{
    TraceScope scope("gmuStart");
    Adreno830Failure f={};
    /* S4 reload: the DDR blocks again only after CX lost power (the TCM blocks are written by B4 of every boot). */
    if(args->cxLost) {
        const IOReturn r=A830GmuFirmware::load(g830.gmu_blocks,g830.gmu_io,g830.gmu_memory,A830GmuLoadDdr);
        if(r!=kIOReturnSuccess) {if(step)*step=A830S4StepGmuFirmware;return scope.end(r);}
    }
    g830.gmu_memory.clear(1u<<NativeAdrenoGmuRegionLog|1u<<NativeAdrenoGmuRegionHfi);
    Adreno830Failure ignored={};
    hfiInit(&g830,g830.hfi.layout(),&ignored);
    const IOReturn r=gmuStartOnce(&g830,args->level,args->bus,args->ifpc,&f,nullptr);
    recordGmu();
    if(r!=kIOReturnSuccess) {
        if(step)*step=f.step;
        g830.failure=f;g830.failure.stage=A830SGmu;
        return scope.end(r);
    }
    g830.level=args->level;g830.bus=args->bus;
    /* P2: with IFPC on (FEATURE_CTRL{IFPC,1,0x1680}) the GPU top half keeps GX up and polls the AHB fence (4.12.1, 4.17). */
    g830.irq.setIfpc(args->ifpc);
    return scope.end(kIOReturnSuccess);
}
/* The last CX gate check's words, for the low-failed console line (the exit journal holds them too, but it dies with a reset;
 * gpu-r3d-c's console delivered lines at +1.9 and +2.8 ms after the expiry). flags (A830CxGate.h): bit0 cxOn, bit1 the three
 * windows mapped, bit2/3/4 the GDSC/AHB/CX_GMU read answered, bit5 AHB on only by its running clock (ENABLE clear, CLK_OFF clear),
 * bit8 accessible; seq counts the checks, at-us is when the last one ran. */
static uint32_t gCxLastGdsc,gCxLastAhb,gCxLastClock,gCxLastFlags,gCxLastSeq;
static uint64_t gCxLastAtUs;
bool cxAccessible()
{
    uint32_t gdsc=0,ahb=0,clock=0;
    const bool cxOn=g830.power_state.cxOn(),
        windows=mapped(A830WinGmu) && mapped(A830WinGpu) && mapped(A830WinRscc);
    uint32_t flags=(cxOn?1u:0u)|(windows?2u:0u);
    /* In order, short-circuit (a word not reached stays 0 and its read bit clear). AHB_CBCR counts as on when its clock runs, by
     * our enable or another voter's (A830CxGate.h: gpu-607d1 read 08000000 at the expiry, ENABLE clear with the clock running,
     * and the ENABLE-only test sent the exit strict and then unsafe). */
    bool accessible=cxOn && windows;
    if(accessible) {
        const bool read=!powerRead(nullptr,Sm8750GpuGpuCc,SM8750_GPUCC_CX_CFG_GDSCR,&gdsc) && gdsc!=UINT32_MAX;
        flags|=read?A830CxFlagReadGdsc:0u;
        accessible=read && (gdsc&SM8750_GDSC_CFG_POWER_UP_COMPLETE);
    }
    if(accessible) {
        const bool read=!powerRead(nullptr,Sm8750GpuGpuCc,SM8750_GPUCC_AHB_CBCR,&ahb) && ahb!=UINT32_MAX;
        flags|=read?A830CxFlagReadAhb:0u;
        accessible=read && a830CxAhbOn(ahb);
        flags|=accessible && a830CxAhbByRunningClock(ahb)?A830CxFlagAhbRunning:0u;
    }
    if(accessible) {
        const bool read=!powerRead(nullptr,Sm8750GpuGpuCc,SM8750_GPUCC_CX_GMU_CBCR,&clock) && clock!=UINT32_MAX;
        flags|=read?A830CxFlagReadCxGmu:0u;
        accessible=read && a830CxGmuOn(clock);
    }
    flags|=accessible?A830CxFlagAccessible:0u;
    gCxLastGdsc=gdsc;gCxLastAhb=ahb;gCxLastClock=clock;gCxLastFlags=flags;gCxLastAtUs=nowUs();++gCxLastSeq;
    return accessible;
}

IOReturn opGmuForceOff(void *)
{
    TraceScope scope("gmuForceOff");
    const IOReturn r=g830.gmu.forceOff();
    g830.hfi.stop();
    return scope.end(r);
}
bool opRecoveryCxAccessible(void *) {return cxAccessible();}

IOReturn quiesceForRecovery()
{
    g830.hfi.stop();
    const IOReturn irq=g830.irq.quiesceForRecovery();
    if(irq!=kIOReturnSuccess)return irq;
    /* Wait up to 100 ms in 50 us steps for IRQ bottom-half users (a6xx_gmu.c shutdown quiesce). */
    for(unsigned waited=0;!g830.irq.recoveryUsersDrained();waited+=50) {
        if(waited>=100000)return kIOReturnTimeout;
        os().sleep_us(50);
    }
    return kIOReturnSuccess;
}

IOReturn opPrepareCxCollapse(void *)
{
    TraceScope scope("prepareCxCollapse");
    const IOReturn quiesced=quiesceForRecovery();
    if(quiesced!=kIOReturnSuccess)return scope.end(quiesced);
    uint32_t gdsc=0;
    if(powerRead(nullptr,Sm8750GpuGpuCc,SM8750_GPUCC_CX_CFG_GDSCR,&gdsc) || gdsc==UINT32_MAX)
        return scope.end(kIOReturnIOError);
    if(gdsc&SM8750_GDSC_CFG_POWER_UP_COMPLETE) {
        bool reset=false;
        if(cxAccessible()) {
            uint32_t value=0;
            if(writeDword(A8XX_GMUAO_AHB_FENCE_STATUS_CLR,A830_AHB_FENCE_STATUS_CLR_VALUE) &&
               writeDword(A8XX_GMUAO_AHB_FENCE_CTRL,A830_AHB_FENCE_CTRL_ALLOW)) {
                powerWinBarrier(nullptr);
                if(writeDword(A8XX_GMUCX_CM3_SYSRESET,A830_GMU_CM3_SYSRESET_ASSERT)) {
                    powerWinBarrier(nullptr);
                    reset=readDword(A8XX_GMUCX_CM3_SYSRESET,&value) && value==A830_GMU_CM3_SYSRESET_ASSERT;
                }
            }
            /* With CM3 held, reuse the GBIF/GX/RSCC shutdown without requiring RSCC acknowledgement. */
            if(reset)(void)g830.gmu.forceOff();
        }
        if(!reset) {
            /* Assert GPU_CC GMU_BCR bit 0 before dropping GMU clocks (Linux gpucc-sm8750.c:406). */
            uint32_t value=0;
            const uint32_t reg=SM8750_GPUCC_GMU_BCR;
            if(powerRead(nullptr,Sm8750GpuGpuCc,reg,&value) || value==UINT32_MAX ||
               powerWrite(nullptr,Sm8750GpuGpuCc,reg,value|1u))return scope.end(kIOReturnIOError);
            powerWinBarrier(nullptr);
            if(powerRead(nullptr,Sm8750GpuGpuCc,reg,&value) || value==UINT32_MAX || !(value&1u))
                return scope.end(kIOReturnIOError);
        }
        IOReturn result=g830.gmu.collapseGxForCxOff();
        if(g830.gx_voter.held || g830.gx_voter.gfx_hlvl || g830.gx_voter.gmxc_hlvl)
            if(A830GmuGxVote(&g830.gx_voter,0))result=kIOReturnIOError;
        if(result!=kIOReturnSuccess)return scope.end(result);
    }
    return scope.end(kIOReturnSuccess);
}

IOReturn opRsccSleep(void *)
{
    TraceScope scope("rsccSleep");
    return scope.end(g830.gmu.rsccSleep());
}
IOReturn opOobSet(void *) {uint32_t ack=0;return g830.gmu.oobSet(&ack);}
void opOobClear(void *) {g830.gmu.oobClear();}
IOReturn opHfiSend(void *,uint8_t id,const uint32_t *payload,uint8_t dwords)
{
    TraceScope scope("hfiSend");
    return scope.end(g830.hfi.send(id,payload,dwords,nullptr));
}
IOReturn opCpStart(void *,uint16_t *step)
{
    TraceScope scope("cpStart");
    Adreno830Failure f={};
    IOReturn r=cpStartOnce(&g830,&f);
    if(r!=kIOReturnSuccess) {
        if(step)*step=f.step;
        g830.failure=f;g830.failure.stage=A830SCp;
        return scope.end(r);
    }
    g830.fence.wakeAll();
    return scope.end(kIOReturnSuccess);
}
IOReturn opSecureResume(void *,uint16_t *step)
{
    TraceScope scope("secureResume");
    IOReturn r=g830.zap.resume(A830ZapResumeSecureMode);
    if(r!=kIOReturnSuccess) {if(step)*step=A830ZapStepRemoteState;return scope.end(r);}
    if((r=g830.cp.finishSecure(nullptr,A830_T_CP_IDLE_US))!=kIOReturnSuccess) {
        if(step)*step=g830.cp.failure().step;
        return scope.end(r);
    }
    A830ClockPair clocks{};
    if((r=pairClocks(&clocks))!=kIOReturnSuccess) {if(step)*step=A830S8StepTimer;return scope.end(r);}
    g830.gpu.setClock(clocks.gpu,clocks.cpu);
    g830.gmu.oobClear();
    return scope.end(kIOReturnSuccess);
}
void opIrqEnable(void *,uint32_t lines,bool enable)
{
    if(lines&A830PowerIrqGpu) {
        if(enable)g830.irq.restore();
        else g830.irq.quiesce(true);
    }
    if(lines&A830PowerIrqCxHost) {
        if(enable)g830.irq.cxGuard().resume();
        else g830.irq.cxGuard().suspend();
    }
    if((lines&(A830PowerIrqHfi|A830PowerIrqGmu)) && enable)g830.gmu.reenableInterrupts();
}
uint32_t opLastSubmitted(void *) {return g830.rings.submitted();}
uint32_t opRetired(void *) {return g830.rings.retired();}
void ropGate(void *,uint8_t gate)
{
    if(gate==A830GateRecovering) {traceRecoveryGate(gate);g830.gpu.halt(true);return;}
    if(gate==A830GateLost)g830.gpu.lose();
    else {g830.gpu.halt(false);g830.irq.kickRetire();}
    traceRecoveryGate(gate);
}
uint32_t ropPlan(void *,bool blame,uint32_t *replayed) {g830.rings.wipe();return g830.gpu.rewind(blame,replayed);}
void ropIrqRestore(void *)
{
    TraceScope scope("irqRestore");
    g830.irq.restore();
    g830.gmu.reenableInterrupts();
}
IOReturn ropReadPipe(void *,uint8_t pipe,uint32_t reg,uint32_t *value) {return g830.cp.readPipe(pipe,reg,value);}
/* The hang verdict's snapshot (A830Recovery, before the status block is written and before the GMU is forced off): the SMMU
 * bank registers when CX is powered (GX pipe fault registers are read inside A830Recovery::capture under gxOn). */
void ropSnapshot(void *,A830HangSnapshot *snapshot)
{
    TraceScope scope("snapshot");
    if(snapshot->cxOn) {
        const uint8_t banks[2]={g830.board->cb_gpu,g830.board->cb_gmu};
        for(unsigned i=0;i<2;++i) {
            const uint64_t cb=g830.smmu.contextOffset(banks[i]);
            snapshot->smmuFsr[i]=smmuRead(uint32_t(cb+A830_SMMU_CB_FSR));
            snapshot->smmuFar[i]=smmuFar(cb);
        }
    }
    adreno830_board_hang_snapshot(snapshot);
}
void powerFaultSink(void *,uint8_t cause,uint64_t detail) {g830.recovery.report(cause,detail);}
/* The power state machine and the recovery, bound once (S8; started in S10). */
void bindPower(Adreno830Device *d)
{
    if(d->power_bound)return;
    d->power_bound=true;
    d->power_mutex=os().mutex_alloc?os().mutex_alloc():nullptr;
    d->power_win={nullptr,powerWinRead,powerWinWrite,powerWinBarrier};
    d->power_env={nullptr,envNowNs,envSleepUs,envDelayUs,envLock,envUnlock,envWait,envWake,envStartThread,envWaitEvent,envWakeEvent};
    d->power_ops={nullptr,opCxPowerOn,opCxPowerOff,opSmmuRestore,opCxTimerSeed,opGmuStart,opGmuForceOff,opRsccSleep,opOobSet,
                  opOobClear,opHfiSend,opCpStart,opSecureResume,opIrqEnable,opLastSubmitted,opRetired,opPrepareCxCollapse,
                  opCxLostFound,opGxSupply};
    d->recovery_ops={nullptr,ropGate,ropIrqRestore,ropReadPipe,ropSnapshot,ropPlan,opRecoveryCxAccessible};
    /* P0 by default (ARCHITECTURE 4.17): no slumber, no IFPC; the machine still owns the transitions the recovery runs.
     * pagani-gpu-slumber selects P1 (1: full collapse, 2: keeping CX), pagani-gpu-ifpc P2 and pagani-gpu-ahbto the CX_AHB
     * timeout detection of each GMU start (IMPLEMENTATION_PLAN M13 c, e, f). */
    const Adreno830Board::Adreno830Knobs &knobs=d->board->knobs;
    A830PowerConfig power;
    power.slumber=knobs.slumber==1?A830SlumberFull:knobs.slumber==2?A830SlumberCxKeep:A830SlumberOff;
    power.ifpc=knobs.ifpc!=0;power.ahbTimeout=knobs.ahbto!=0;power.defaultLevel=d->level;power.defaultBus=d->bus;
    /* pagani-screenoff bit 1: slumber while the display is off (bit 3: the full collapse instead of keeping CX). */
    power.screenSlumber=!(knobs.screenoff&2u)?A830SlumberOff:(knobs.screenoff&8u)?A830SlumberFull:A830SlumberCxKeep;
    gIdle=A830IdleConfig{};
    adreno830_board_idle(&gIdle);
    if(!(d->board->flags&(1u<<Adreno830KnobSlumber))) {
        power.slumber=A830SlumberFull;
        power.idleMs=gIdle.idleMs;
    }
    d->power_state.init(power,d->power_win,d->power_env,d->power_ops);
    d->power_state.setFaultSink(powerFaultSink,nullptr);
    d->recovery.init(A830RecoveryConfig{},d->power_win,d->power_env,d->power_ops,d->recovery_ops,&d->power_state);
    d->power_state.start(d->level,d->bus);
}
/* The DCVS's GX_BW_PERF_VOTE. An error answer of the GMU (HFI status) comes back as it is, with a line (the first 8, then every
 * 10th, 100th, ...): the DCVS keeps the level and votes again with its next decision. No answer, or a GMU fault or NMI while
 * waiting for it, is A830ReturnNotResponding: the GMU failed, the DCVS hands it to the recovery. */
uint32_t gVoteRefusals;
IOReturn dcvsPerfVote(void *,uint8_t level,uint32_t bw)
{
    const uint8_t bus=uint8_t(bw&0xff);
    IOReturn r;
    if(bw&0x100u) {
        const uint32_t top=adreno830_ddr_kbps(g830.board->ddr_levels-1u);
        const uint64_t ab=uint64_t(bw>>16)*top*4ull/65536ull;
        r=g830.hfi.perfVote(level,bus,uint32_t(ab));
    } else r=g830.hfi.perfVote(level,bus);
    if(r==kIOReturnSuccess)return r;
    const A830HfiFailure &why=g830.hfi.failure();
    if(why.reason!=A830ReasonHfiStatus)return A830ReturnNotResponding;
    const uint32_t count=++gVoteRefusals;
#ifndef ADRENO830_HOST_TEST
    uint64_t mark=1;
    while(mark<count)mark*=10;
    if(count<=8 || mark==count)
        IOLog("Sm8750Gpu: gpu dcvs: the GMU refused GX_BW_PERF_VOTE level %u bus %u (status %#x, refusal %u): the level stays, "
              "the next decision votes again\n",unsigned(level),unsigned(bus),unsigned(why.value),count);
#endif
    return r;
}
/* ===== The idle GPU (A830Idle.h) =============================================================================================== */
uint32_t railVlvl(const Sm8750RpmhArc &arc,uint32_t hlvl) {return hlvl<arc.count?arc.vlvl[hlvl]:0;}
void idleEvent(A830IdleEvent event)
{
    const Sm8750RpmhHost &h=g830.host;
    const Sm8750BandwidthRate ddr=Sm8750Bandwidth().report().sent;
    event.ddrAverage=ddr.average;event.ddrPeak=ddr.peak;
    event.cxVlvl=h.res?railVlvl(h.res->cx,h.cx_hlvl):0;
    event.mxVlvl=h.res?railVlvl(h.res->mx,h.mx_hlvl):0;
    adreno830_board_idle_event(&event);
}
/* From here on the GMU votes what the GPU needs, through the GPU's own RSC. This processor's votes fall from what the boot asked for to what
 * everybody else needs. No retry for the rails: the boot's votes are only dearer. */
void hostVotesToNeeds()
{
    Sm8750RpmhHost &h=g830.host;
    const IOReturn started=Sm8750Bandwidth().start(h.drv2,h.res);
    int rc=Sm8750RpmhHostRailsIdle(&h,A830HostMxVlvl,A830PanelCxVlvl);
    if(!rc)rc=started;
    A830IdleEvent e{};e.kind=A830IdleEventFloor;e.result=rc;
    idleEvent(e);
}
/* The slumbers and wakes A830PowerState counted since the last look, a line for some of them, and the minute's summary. */
struct SlumberReport {
    uint64_t periodStart,sleptNs;
    uint32_t entries,wakes,periodEntries,periodWakes,maxWakeUs;
} gSlumbers;
void reportSlumbers(uint64_t now)
{
    SlumberReport &r=gSlumbers;
    const A830PowerStats &ps=g830.power_state.stats();
    if(!r.periodStart)r.periodStart=now;
    while(r.entries<ps.entries) {
        ++r.entries;++r.periodEntries;
        A830IdleEvent e{};e.kind=A830IdleEventSlumber;e.count=r.entries;e.us=ps.lastEntryUs;e.ms=gIdle.idleMs;
        if(A830IdleLogged(r.entries))idleEvent(e);
    }
    while(r.wakes<ps.wakes) {
        ++r.wakes;++r.periodWakes;
        if(ps.lastWakeUs>r.maxWakeUs)r.maxWakeUs=ps.lastWakeUs;
        A830IdleEvent e{};e.kind=A830IdleEventWake;e.count=r.wakes;e.us=ps.lastWakeUs;e.ms=(ps.sleptNs-r.sleptNs)/1000000u;
        if(A830IdleLogged(r.wakes))idleEvent(e);
    }
    r.sleptNs=ps.sleptNs;
    if(now-r.periodStart<60000000000ull)return;
    if(r.periodEntries || r.periodWakes) {
        A830IdleEvent e{};e.kind=A830IdleEventSummary;e.ms=(now-r.periodStart)/1000000u;
        e.slumbers=r.periodEntries;e.wakes=r.periodWakes;e.maxWakeUs=r.maxWakeUs;
        idleEvent(e);
    }
    r.periodStart=now;r.periodEntries=r.periodWakes=r.maxWakeUs=0;
}
uint32_t runtimeIrqWanted=1;
void dcvsPollFaults(void *)
{
    g830.irq.setUserEnabled(__atomic_load_n(&runtimeIrqWanted,__ATOMIC_ACQUIRE)!=0,g830.board->irq_gpu);
    if(g830.gmu.interruptsOff() || !g830.gmu.interruptsWired())g830.gmu.pollFatal();
    g830.smmu.poll();
    if(g830.fence.polling())g830.power_state.noteRetired();   /* no fence interrupt does */
    if(g830.rings.failed())gpuRingFailed(nullptr);
    else if(g830.rings.overdue(a830Now()))g830.recovery.report(A830FaultWatchdog,g830.rings.current());
}
void dcvsEverySecond(void *)
{
    g830.gpu.tick();
    reportSlumbers(envNowNs(nullptr));
    adreno830_status_memory(uint32_t(g830.gpu.wiredBytes()>>20),uint32_t(g830.budget_bytes>>20));
}
IOReturn stageDcvs(Adreno830Device *d,Adreno830Failure *f)
{
    const Adreno830Board *b=d->board;
    adreno830_status_step(A830S10StepPower);
    bindPower(d);
    adreno830_status_step(A830S10StepDcvs);
    A830DcvsConfig config;
    __atomic_store_n(&runtimeIrqWanted,b->knobs.irq!=0,__ATOMIC_RELEASE);
    config.governor=b->knobs.dcvs!=0;
    config.minMhz=b->knobs.dcvs_min_mhz;
    config.fixedLevel=uint8_t(b->knobs.perf);
    config.acd=d->acd_running;   /* The AOP and GMU acknowledged ACD. */
    config.abVote=d->hfi.abSupported();
    config.initialLevel=d->level;config.initialBus=d->bus;
    const A830DcvsTable table={d->votes.level,d->votes.levels,b->ddr_kbps,b->ddr_levels};
    config.idleWindowMs=gIdle.windowMs;
    gSlumbers={};
    hostVotesToNeeds();
    A830DcvsOps ops={nullptr,dcvsPerfVote,dcvsPollFaults,dcvsEverySecond};
    d->tsens_io={nullptr,tsensRead};
    IOReturn r=d->dcvs.init(config,table,d->power_win,d->power_env,ops,&d->power_state,&d->recovery,
                            mapped(A830WinTsensTm)?&d->tsens_io:nullptr);
    if(r!=kIOReturnSuccess)return refuse(f,A830S10StepDcvs,A830ReasonArgument,0,r,0,r);
    /* machdep.sm8750_gpu_max_available_mhz: the ceiling in effect, not the table top (they differ when ACD is off). */
    const uint8_t top=d->dcvs.knobCeiling();
    d->oppMax.publishKhz(d->dcvs.khz(top));
#ifndef ADRENO830_HOST_TEST
    IOLog("Sm8750Gpu: gpu dcvs: ceiling %u MHz (GMU level %u of %u, table top %u MHz)%s\n",unsigned(d->dcvs.khz(top)/1000),
          unsigned(top),unsigned(table.count),unsigned(table.levels[table.count-1].khz/1000),
          (d->dcvs.stats().ceilingWhy&A830DcvsCeilingAcdOff)?": ACD off, the fastest level without an ACD value":"");
#endif
    /* pagani-gpu-dcvs=0: one GX_BW_PERF_VOTE {perf, bus} and the level stays; =1: the governor. The service thread starts
     * in both modes (recovery, watchdog, fault polls, the status rows). */
    if((r=d->dcvs.start())!=kIOReturnSuccess)
        return refuse(f,A830S10StepDcvs,A830ReasonHfiStatus,b->knobs.perf,r,busOfLevel(uint8_t(b->knobs.perf)),r);
    return kIOReturnSuccess;
}

using Stage=IOReturn (*)(Adreno830Device *,Adreno830Failure *);
const Stage stages[A830StageCount]={stageInputs,stagePower,stageSecureCx,stageSmmu,stageFirmware,stageGmu,stageCp,stageZap,
                                    stageFence,stageMetal,stageDcvs};

bool stopAfter(const Adreno830Board *board,uint8_t stage) {return board->knobs.stop!=Adreno830StopNever && stage>=board->knobs.stop;}

/* A failure after S3: the claimed streams back to FAULT and the banks disabled, so no live route points at tables nobody
 * maintains (4.5.7). Not after S9 published: the services own the device then. */
void rollbackStreams(uint8_t stage)
{
    if(g830.smmu_claimed && stage>=A830SSmmu && !g830.published) {
        g830.smmu.releaseAll();
        g830.smmu_claimed=false;
    }
}

/* S0..S10 in order: the first failure stops the bring-up (written once the late GMU report and the stream rollback are
 * done), pagani-gpu-stop stops after its stage, else the GPU runs. Each stage gets its begin and end trace lines. */
IOReturn runStages(const Adreno830Board *board)
{
    for(uint8_t stage=A830SInputs;stage<A830StageCount;++stage) {
        adreno830_status_begin(stage);
        traceStageBegin(stage);
        const uint64_t begin=nowUs();
        Adreno830Failure failure={};
        const IOReturn result=stages[stage](&g830,&failure);
        const uint64_t elapsed=nowUs()-begin;
        adreno830_status_end(stage,uint32_t(elapsed>UINT32_MAX?UINT32_MAX:elapsed));
        const bool stop=result==kIOReturnSuccess && stopAfter(board,stage);
        traceStageEnd(stage,result,failure,elapsed,stop);
        if(result!=kIOReturnSuccess) {
            failure.stage=stage;failure.ior=result;
            g830.failure=failure;
            rollbackStreams(stage);
            adreno830_status_fail(stage,failure.step,failure.reason,result,failure.reg,failure.value,failure.expect);
            return result;
        }
        if(stop) {
            adreno830_status_stop(stage,A830ReasonStopped);
            return kIOReturnSuccess;
        }
    }
    g830.running=true;
    adreno830_status_running();
    return kIOReturnSuccess;
}
}

/* ===== Entry and accessors =========================================================================================== */
extern "C" IOReturn adreno830_start(const Adreno830Board *board)
{
    if(__atomic_exchange_n(&g830.started,true,__ATOMIC_ACQ_REL))return kIOReturnBusy;
#if !defined(ADRENO830_HOST_TEST)
    if(!cmdDbHeap)cmdDbHeap=IONewZeroData(Sm8750CmdDb,1);
    if(!cmdDbHeap)return kIOReturnNoMemory;
#endif
    g830.board=board;g830.started_us=nowUs();
    adreno830_status_reset();
    const bool known=board && board->magic==Adreno830BoardMagic && board->version==Adreno830BoardVersion;
    adreno830_status_mode(known?board->knobs.status:1);
    if(!osTable || !osTable->now_us || !osTable->map) {
        Adreno830Failure failure={};
        refuse(&failure,A830S0StepBoard,A830ReasonArgument,0,0,0,kIOReturnNotReady);
        adreno830_status_fail(A830SInputs,failure.step,failure.reason,failure.ior,0,0,0);
        return kIOReturnNotReady;
    }
    /* pagani-gpu-trace: the bring-up is the first trace scope (A830Trace.h); its last line names the outcome. */
    traceOpen(board);
    const IOReturn result=runStages(board);
    traceClose(result);
    return result;
}

const Adreno830Os *adreno830_os(void) {return osTable;}
const Adreno830Mmio *adreno830_window(unsigned id) {return id<A830WinCount?&g830.win[id]:nullptr;}
const Adreno830Board *adreno830_board(void) {return g830.board;}
#if !defined(ADRENO830_HOST_TEST)
const Sm8750CmdDb *adreno830_cmd_db(void) {return cmdDbHeap && cmdDbSnapshot.bytes?&cmdDbSnapshot:nullptr;}
#else
const Sm8750CmdDb *adreno830_cmd_db(void) {return cmdDbSnapshot.bytes?&cmdDbSnapshot:nullptr;}
#endif
const Sm8750RpmhResources *adreno830_rpmh_resources(void) {return g830.rpmh.gfx.present?&g830.rpmh:nullptr;}
const Sm8750SocInfo *adreno830_soc_info(void) {return g830.soc.id?&g830.soc:nullptr;}
const Sm8750GpuLevelTable *adreno830_levels(void) {return g830.levels.count?&g830.levels:nullptr;}
const Sm8750RpmhIo *adreno830_drv2_io(void) {return g830.drv2_io.read?&g830.drv2_io:nullptr;}
Sm8750RpmhHost *adreno830_rpmh_host(void) {return g830.host.drv2?&g830.host:nullptr;}
const Sm8750GpuPowerIo *adreno830_power_io(void) {return g830.power_io.read32?&g830.power_io:nullptr;}
Sm8750Scm *adreno830_scm(void) {return g830.scm.ops?&g830.scm:nullptr;}
uint32_t adreno830_ddr_kbps(unsigned level)
{
    const Adreno830Board *b=g830.board;
    return b && b->ddr_kbps && level<b->ddr_levels?b->ddr_kbps[level]:0;
}
const Adreno830Failure *adreno830_last_failure(void) {return &g830.failure;}
bool adreno830_running(void) {return __atomic_load_n(&g830.running,__ATOMIC_ACQUIRE);}

/* ===== UniXNU-piano: the system suspend (A830Suspend.h, sm8750-gpu-suspend=1) ================================================= */
namespace {
/* The rails as the suspend found them at PreSleep, put back at PostResume (or kOn). */
struct SuspendSaved {bool valid;uint32_t mx,cx;} gSaved;
/* (os() here, inside the unnamed namespace: at file scope the kernel's namespace os makes the name ambiguous) */
void suspendSleepUs(uint32_t us) {os().sleep_us(us);}
void reportVotes(A830SuspendReport *r,bool after)
{
    const Sm8750RpmhHost &h=g830.host;
    const uint32_t ddr=Sm8750Bandwidth().report().sent.peak;
    const uint32_t cx=h.res && (h.held&Sm8750RpmhHeldRails)?railVlvl(h.res->cx,h.cx_hlvl):0;
    const uint32_t mx=h.res && (h.held&Sm8750RpmhHeldRails)?railVlvl(h.res->mx,h.mx_hlvl):0;
    if(after) {r->ddrAfter=ddr;r->cxAfter=cx;r->mxAfter=mx;}
    else {r->ddrBefore=ddr;r->cxBefore=cx;r->mxBefore=mx;}
}
}

/* Step 1 (kOff): the gate, the quiet, the full slumber (A830PowerState::suspend). */
extern "C" int32_t adreno830_suspend_gpu(A830SuspendReport *report)
{
    A830SuspendReport local{};
    A830SuspendReport *r=report?report:&local;
    *r=A830SuspendReport{};
    if(!g830.power_bound || !adreno830_running()) {r->result=kIOReturnNotReady;return r->result;}
    const uint64_t begin=nowUs();
    A830PowerState::SuspendInfo info{};
    IOReturn result;
    for(;;) {
        /* A reported recovery runs first (on the DCVS thread; it brings the GPU up again): the GPU goes down after it, idle. */
        while(g830.recovery.pending() || g830.recovery.busy())suspendSleepUs(1000);
        if(g830.recovery.lost()) {result=A830ReturnNotResponding;break;}
        result=g830.power_state.suspend(&info);
        if(result!=kIOReturnSuccess || !g830.recovery.pending())break;
        /* A hang reported while the GPU went down: up again for its recovery, then down once more. */
        (void)g830.power_state.resume(false,nullptr);
    }
    const uint64_t spent=nowUs()-begin;
    info.waitedUs=uint32_t(spent>info.entryUs?spent-info.entryUs:0);
    r->result=result;r->waitedUs=info.waitedUs;r->entryUs=info.entryUs;r->warnings=info.warnings;
    r->alreadyAsleep=info.alreadyAsleep;
    r->cxCollapsed=result==kIOReturnSuccess && !g830.power_state.cxOn() && !(info.warnings&Sm8750GpuOffCxStillOn);
    r->powerPhase=g830.power_state.phase();
    reportVotes(r,false);reportVotes(r,true);
    return result;
}

/* Step 2 (PreSleep): the DDR to the keepalive minimum or the display's need, then the rails (A830Suspend.h). Only with the GPU
 * suspended; a failure puts back what went down. */
extern "C" int32_t adreno830_suspend_votes(uint8_t scanout,const A830SuspendConfig *config,A830SuspendReport *report)
{
    A830SuspendReport local{};
    A830SuspendReport *r=report?report:&local;
    *r=A830SuspendReport{};
    Sm8750RpmhHost &h=g830.host;
    if(!config || !g830.power_bound || !h.drv2 || !h.res || !g830.power_state.suspended()) {r->result=kIOReturnNotReady;return r->result;}
    const uint64_t begin=nowUs();
    reportVotes(r,false);
    gSaved={true,h.mx_hlvl,h.cx_hlvl};
    int rc=Sm8750Bandwidth().park(scanout!=A830ScanoutStopped);
    if(!rc && (h.held&Sm8750RpmhHeldRails)) {
        const uint32_t mx=A830SuspendRailHlvl(h.res->mx.vlvl,h.res->mx.count,h.mx_hlvl,
                                              A830SuspendRailVlvl(config->railVlvl,scanout,A830HostMxVlvl));
        const uint32_t cx=A830SuspendRailHlvl(h.res->cx.vlvl,h.res->cx.count,h.cx_hlvl,
                                              A830SuspendRailVlvl(config->railVlvl,scanout,A830PanelCxVlvl));
        rc=Sm8750RpmhHostRailsSet(&h,mx,cx);
    }
    if(rc) {
        /* What went down comes back (rails first, then the DDR), best effort; the suspend goes on with the votes as they were. */
        (void)Sm8750RpmhHostRailsSet(&h,gSaved.mx,gSaved.cx);
        (void)Sm8750Bandwidth().unpark();
        gSaved.valid=false;
        r->rpmh=rc;r->result=kIOReturnIOError;
    }
    r->votesUs=uint32_t(nowUs()-begin);
    reportVotes(r,true);
    r->powerPhase=g830.power_state.phase();
    return r->result;
}

/* Step 3 (PostResume) or 4 (kOn): the rails as found, then the DDR as needed now. Nothing to do when nothing went down. */
extern "C" int32_t adreno830_resume_votes(A830SuspendReport *report)
{
    A830SuspendReport local{};
    A830SuspendReport *r=report?report:&local;
    *r=A830SuspendReport{};
    Sm8750RpmhHost &h=g830.host;
    if(!gSaved.valid) {reportVotes(r,false);reportVotes(r,true);return kIOReturnSuccess;}
    const uint64_t begin=nowUs();
    reportVotes(r,false);
    int rc=Sm8750RpmhHostRailsSet(&h,gSaved.mx,gSaved.cx);
    if(!rc)rc=Sm8750Bandwidth().unpark();
    if(!rc)gSaved.valid=false;
    r->rpmh=rc;r->result=rc?kIOReturnIOError:kIOReturnSuccess;
    r->votesUs=uint32_t(nowUs()-begin);
    reportVotes(r,true);
    return r->result;
}

/* Step 4 (kOn): the gate open, the GPU woken now with `wake` (A830PowerState::resume). */
extern "C" int32_t adreno830_resume_gpu(bool wake,A830SuspendReport *report)
{
    A830SuspendReport local{};
    A830SuspendReport *r=report?report:&local;
    *r=A830SuspendReport{};
    if(!g830.power_bound) {r->result=kIOReturnNotReady;return r->result;}
    uint32_t us=0;
    r->result=g830.power_state.resume(wake,&us);
    g830.irq.kickRetire();     /* what was submitted while the gate was shut */
    r->wakeUs=us;
    r->cx=gCxWake;
    r->powerPhase=g830.power_state.phase();
    reportVotes(r,false);reportVotes(r,true);
    return r->result;
}

extern "C" void adreno830_host_votes(uint32_t *cxVlvl,uint32_t *mxVlvl)
{
    A830SuspendReport r{};
    reportVotes(&r,true);
    *cxVlvl=r.cxAfter;*mxVlvl=r.mxAfter;
}
extern "C" const A830RsccSnap *adreno830_last_rscc_snap(void)
{
    if(!g830.power_bound)return nullptr;
    const A830RsccSnap &s=g830.power_state.lastRsccSnap();
    return s.valid?&s:nullptr;
}

#ifdef ADRENO830_HOST_TEST
/* Host tests: a fresh device (the static object is rebuilt in place) and the host's kernel services. */
extern "C" void adreno830_start_reset(void)
{
    g830.~Adreno830Device();
    new (&g830) Adreno830Device();
    gSaved=SuspendSaved{};   /* UniXNU-piano */

    memset(&cmdDbSnapshot,0,sizeof cmdDbSnapshot);
    traceReset();
}
void adreno830_set_os(const Adreno830Os *table) {osTable=table;}
Adreno830Device *adreno830_device_for_test(void) {return &g830;}
#endif

extern "C" uint32_t erhai_gpu_max_mhz(void)
{
    return g830.oppMax.mhz();
}
/* The fused bin's GPU levels in kHz, lowest first, up to erhai_gpu_max_mhz (the thermal cooling states). Returns how many (at most
 * capacity written); 0 before S0 selected the table. Lock-free. */
extern "C" uint32_t erhai_gpu_levels_khz(uint32_t *khz,uint32_t capacity)
{
    const uint32_t top=erhai_gpu_max_mhz()*1000u;
    uint32_t n=0;
    for(uint32_t i=0;top && i<g830.votes.levels;++i)
        if(g830.votes.level[i].khz<=top) {
            if(khz && n<capacity)khz[n]=g830.votes.level[i].khz;
            ++n;
        }
    return n;
}
extern "C" uint32_t erhai_gpu_irq_control(int value)
{
    if(value>=0)__atomic_store_n(&runtimeIrqWanted,uint32_t(value),__ATOMIC_RELEASE);
    return __atomic_load_n(&runtimeIrqWanted,__ATOMIC_ACQUIRE);
}
extern "C" uint32_t erhai_gpu_irq_active(void)
{
    return g830.irq.attached() && !g830.irq.off() && !g830.irq.polled();
}

extern "C" uint64_t erhai_gpu_irq_diagnostic(unsigned which)
{
    switch(which) {
    case 0:return g830.irq.attached();
    case 1:return g830.irq.off();
    case 2:return g830.irq.polled();
    case 3:return g830.irq.gpuGuard().platformCount();
    case 4:return g830.irq.fenceIrqs();
    case 5:return g830.fence.irqSeq();
    case 6:return a830_selftest_last.attach_result;
    default:return __atomic_load_n(&adreno830_status.late_wakeups,__ATOMIC_RELAXED);
    }
}

extern "C" void erhai_gpu_gmu_power_state(uint32_t *rpmh_state,uint32_t *gx_pwr_clk)
{
    uint32_t rpmh=0xFFu,gx=0x3u;
    if(g830.power_state.accessBegin(false)) {
        rpmh=powerWinRead(nullptr,A830PowerWinGmu,A830_GMU_REG_BYTE(A8XX_GMUCX_RPMH_POWER_STATE));
        gx=powerWinRead(nullptr,A830PowerWinGmu,A830_GMU_REG_BYTE(A8XX_GMUCX_GFX_PWR_CLK_STATUS));
        g830.power_state.accessEnd(false);
    }
    if(rpmh_state)*rpmh_state=rpmh;
    if(gx_pwr_clk)*gx_pwr_clk=gx;
}
