/* SPDX-License-Identifier: MIT */
/* The recovery (A830Recovery.h) and its software watchdog against a register model: what a hang costs, in which order the GPU comes
 * back, which failures are final, and that a long computation is no hang. */
#include "A830PowerFakes.h"

static A830PowerState gPower;
static A830Recovery gRecovery;

static void boot(const A830RecoveryConfig &config=A830RecoveryConfig{},const A830PowerConfig &power=A830PowerConfig{})
{
    resetAll();
    CHECK(gPower.init(power,gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    CHECK(gRecovery.init(config,gIo,gPowerEnv,gPowerOps,gRecoveryOps,&gPower)==kIOReturnSuccess);
    gPower.start(4,3);
    gOps.lastSubmitted=120;gOps.retired=117;gOps.jobs=2;
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=0x00800004u;
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_INT_0_STATUS))=A8XX_RBBM_INT_0_HANG_DETECT;
    gHw.at(A830PowerWinGpu,G(A8XX_CP_RB_RPTR))=0x140;
    gHw.at(A830PowerWinGpu,G(A8XX_CP_RB_WPTR))=0x1c0;
    gPipeRegs[A8XX_CP_IB1_BASE]=0x20004000;gPipeRegs[A8XX_CP_IB1_BASE_HI]=0;gPipeRegs[A8XX_CP_IB1_REM_SIZE]=0x30;
}

static void testInit()
{
    resetAll();
    A830PowerState power;
    CHECK(power.init(A830PowerConfig{},gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    A830Recovery r;
    CHECK(r.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,nullptr)==kIOReturnBadArgument);
    A830PowerOps ops=gPowerOps;ops.gmuForceOff=nullptr;
    CHECK(r.init(A830RecoveryConfig{},gIo,gPowerEnv,ops,gRecoveryOps,&power)==kIOReturnBadArgument);
    A830RecoveryOps rops=gRecoveryOps;rops.gate=nullptr;
    CHECK(r.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,rops,&power)==kIOReturnBadArgument);
    A830RecoveryConfig c;c.stuckMs=100;
    CHECK(r.init(c,gIo,gPowerEnv,gPowerOps,gRecoveryOps,&power)==kIOReturnBadArgument);
    rops.gate=gRecoveryOps.gate;rops.readPipe=nullptr;rops.snapshot=nullptr;rops.irqRestore=nullptr;
    CHECK(r.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,rops,&power)==kIOReturnSuccess);
}

static void testMinimalRecovery()
{
    boot();
    gPipeRegs[A8XX_CP_HW_FAULT_STATUS_PIPE]=0x11;
    gPipeRegs[A8XX_CP_INTERRUPT_STATUS_PIPE]=0x22;
    gPipeRegs[A8XX_CP_PIPE_STATUS_PIPE]=0x33;
    gPipeRegs[A8XX_CP_PROTECT_STATUS_PIPE]=0x44;
    const size_t before=gHw.log.size();
    CHECK(gRecovery.recover(A830FaultHang,0x800000)==kIOReturnSuccess);
    /* Operation order. */
    const std::vector<std::string> expected={"gate:1","snapshot","gmuForceOff","plan","gmuStart","cpStart",
                                             "secureResume","irq:3f:on","irqRestore","gate:0"};
    std::vector<std::string> ops;
    for(const auto &c:gOps.calls)if(c!="readPipe")ops.push_back(c);
    CHECK(ops==expected);
    CHECK(gOps.count("cxTimerSeed")==0 && gOps.count("smmuRestore")==0 && gOps.count("cxPowerOn")==0 &&
          gOps.count("cxPowerOff")==0);
    /* GMU started at the DCVS target (here the start level), after the RSCC sleep of forceOff; CX stayed up. */
    CHECK(gOps.lastArgs.level==4 && gOps.lastArgs.bus==3 && gOps.lastArgs.rsccWake && !gOps.lastArgs.cxLost);
    /* Registers: mask 0 before the GBIF halt, the halt order, RBBM_GBIF_HALT not released (hw_init does it). */
    const long mask=gHw.writeAt(A830PowerWinGpu,G(A8XX_RBBM_INT_0_MASK),0,before);
    const long gx=gHw.writeAt(A830PowerWinGpu,G(A8XX_RBBM_GBIF_HALT),A8XX_RBBM_GBIF_HALT_GX,before);
    const long client=gHw.writeAt(A830PowerWinGpu,G(A8XX_GBIF_HALT),A8XX_GBIF_HALT_CLIENT,before);
    const long arb=gHw.writeAt(A830PowerWinGpu,G(A8XX_GBIF_HALT),A8XX_GBIF_HALT_ARB,before);
    const long release=gHw.writeAt(A830PowerWinGpu,G(A8XX_GBIF_HALT),0,before);
    CHECK(mask>=0 && gx>mask && client>gx && arb>client && release>arb);
    CHECK(gHw.writeAt(A830PowerWinGpu,G(A8XX_RBBM_GBIF_HALT),0,before)<0);
    /* Snapshot. */
    const A830HangSnapshot &s=gRecovery.snapshot();
    CHECK(s.cause==A830FaultHang && s.detail==0x800000 && s.cxOn && s.gxOn && s.rbbmStatus==0x00800004u);
    CHECK(s.int0Status==A8XX_RBBM_INT_0_HANG_DETECT && s.cpRptr==0x140 && s.cpWptr==0x1c0 && s.ib1Base==0x20004000 &&
          s.ib1Rem==0x30 && s.fence==117 && s.lastSubmitted==120 && s.smmuFsr[0]==2);
    CHECK(s.pipeHwFault[0]==0x11 && s.pipeIntStatus[0]==0x22 && s.pipeStatus[0]==0x33 && s.pipeProtect[0]==0x44);
    CHECK(adreno830_status.reg==A830_GPU_REG_PHYS(A8XX_RBBM_STATUS) && adreno830_status.expect==(uint64_t(120)<<32|117));
    /* Status: RECOVER S5/S6/S7, RUN; counters. */
    CHECK(gStatus.lost.empty());
    bool s5=false,s6=false,s7=false;
    for(const auto &r:gStatus.recovering) {s5|=r[0]==A830SGmu;s6|=r[0]==A830SCp;s7|=r[0]==A830SZap;}
    CHECK(s5 && s6 && s7 && gStatus.running==1 && adreno830_status.state==A830Done);
    CHECK(adreno830_status.recoveries==1 && adreno830_status.hangs==1 && adreno830_status.faults==1);
    CHECK(gRecovery.stats().recoveries==1 && gRecovery.stats().jobsFailed==1 && gRecovery.stats().jobsReplayed==2 && !gRecovery.lost());
    CHECK(gPower.phase()==A830PowerActive && gPower.votedLevel()==4 && !gPower.rsccSlept() && gOps.oobDepth==0);
}

static void testGxOff()
{
    /* GX already collapsed: no GX register is touched (synchronous external abort), GBIF halt skips the GX side. */
    boot();
    gHw.at(A830PowerWinGmu,M(A8XX_GMUCX_GFX_PWR_CLK_STATUS))=A8XX_GMUCX_GFX_PWR_CLK_STATUS_GX_OFF;
    const size_t before=gHw.log.size();
    bool gxTouched=false;
    gHw.readHook=[&](uint8_t window,uint32_t offset,uint32_t *) {
        if(window==A830PowerWinGpu && offset<G(0x3C00))gxTouched=true;   /* RBBM/CP (GX); GBIF (0x3C00+) is CX */
        return false;
    };
    gOps.during=[&](const std::string &name) {if(name=="gmuStart")gHw.readHook=nullptr;};
    CHECK(gRecovery.recover(A830FaultGmuWatchdog,0)==kIOReturnSuccess);
    CHECK(!gxTouched && !gRecovery.snapshot().gxOn && gRecovery.snapshot().rbbmStatus==0);
    CHECK(gOps.count("readPipe")==0 && gRecovery.snapshot().pipeHwFault[0]==0 && gRecovery.snapshot().pipeStatus[0]==0);
    CHECK(gHw.writeAt(A830PowerWinGpu,G(A8XX_RBBM_GBIF_HALT),A8XX_RBBM_GBIF_HALT_GX,before)<0);
    CHECK(gHw.writeAt(A830PowerWinGpu,G(A8XX_RBBM_INT_0_MASK),0,before)<0);
    CHECK(adreno830_status.hangs==0);
}

static void testManyHangs()
{
    /* How often the GPU hung is no reason to give it up. */
    boot();
    for(unsigned i=0;i<150;++i) {
        CHECK(gRecovery.recover(A830FaultHang,i)==kIOReturnSuccess);
        gEnv.now+=1000000000ull;
    }
    CHECK(gRecovery.stats().recoveries==150 && !gRecovery.lost() && gPower.phase()==A830PowerActive);
}

static void testCauseMatrix()
{
    /* Only a hang a client's job can produce (the hang detector, CP_HW_ERROR, the watchdog) costs one its job. */
    struct Case {uint8_t cause;bool hang,blame;};
    const Case cases[]={{A830FaultHang,true,true},{A830FaultCpHwError,false,true},
                        {A830FaultWatchdog,true,true},{A830FaultGmu,false,false},
                        {A830FaultGmuWatchdog,false,false},{A830FaultWptrFence,false,false},
                        {A830FaultSelfTest,true,false},{A830FaultSlumber,false,false},
                        {A830FaultWake,false,false},{A830FaultHfi,false,false}};
    static_assert(sizeof cases/sizeof cases[0]==A830FaultCount-1,"every cause");
    for(const Case &c:cases) {
        boot();
        CHECK(gRecovery.recover(c.cause,7)==kIOReturnSuccess && !gRecovery.lost());
        CHECK(adreno830_status.hangs==(c.hang?1u:0u) && adreno830_status.recoveries==1 && gStatus.running==1);
        CHECK(gOps.gates.front()==A830GateRecovering && gOps.gates.back()==A830GateOpen);
        CHECK(gOps.blamed==c.blame && gRecovery.stats().jobsFailed==(c.blame?1u:0u));
    }
    CHECK(!A830FaultBlamesClient(A830FaultNone) && !A830FaultBlamesClient(A830FaultCount));
    boot();
    CHECK(gRecovery.recover(A830FaultNone,0)==kIOReturnBadArgument && gRecovery.recover(A830FaultCount,0)==kIOReturnBadArgument);
}

static void testFailedRecovery()
{
    struct Case {const char *op;uint8_t stage;};
    const Case cases[]={{"gmuStart",A830SGmu},{"cpStart",A830SCp},{"secureResume",A830SZap}};
    for(const Case &c:cases) {
        boot();
        gOps.fail[c.op]=kIOReturnTimeout;
        gOps.failStep=0x41;
        CHECK(gRecovery.recover(A830FaultHang,0)==kIOReturnTimeout);
        CHECK(gRecovery.lost() && gPower.phase()==A830PowerLost && gOps.gates.back()==A830GateLost);
        CHECK(gStatus.lost.back()[0]==c.stage && gStatus.lost.back()[1]==0x41 && gStatus.lost.back()[3]==uint32_t(kIOReturnTimeout));
        CHECK(gOps.count("gate:0")==0 && gRecovery.stats().failures==1);
    }
    /* GBIF timeouts are recorded and the restart goes on. */
    boot();
    gHw.gbifAck=false;gHw.rbbmGbifAck=false;
    CHECK(gRecovery.recover(A830FaultHang,0)==kIOReturnSuccess && gRecovery.stats().gbifTimeouts==3);
    /* Lost is final: reports and recover() do nothing. */
    boot();
    gOps.fail["cpStart"]=kIOReturnTimeout;
    CHECK(gRecovery.recover(A830FaultHang,0)!=kIOReturnSuccess);
    gOps.calls.clear();
    gRecovery.report(A830FaultHang,4);
    CHECK(!gRecovery.pending() && gRecovery.recover(A830FaultHang,4)==A830ReturnNotResponding && gOps.calls.empty());
    CHECK(gPower.acquire()==A830ReturnNotResponding);
}

static void testReports()
{
    boot();
    gRecovery.report(A830FaultNone,0);
    gRecovery.report(A830FaultCount,0);
    CHECK(!gRecovery.pending() && gEnv.wakes==0);
    adreno830_recovery_report(A830FaultCpHwError,0x200);
    CHECK(gRecovery.pending() && gEnv.wakes==1);
    gRecovery.report(A830FaultHang,0x800000);
    CHECK(gRecovery.stats().coalesced==1 && gEnv.wakes==1);
    CHECK(gRecovery.runPending()==kIOReturnSuccess && !gRecovery.pending());
    CHECK(gRecovery.snapshot().cause==A830FaultCpHwError && gRecovery.snapshot().detail==0x200);
    CHECK(gRecovery.runPending()==kIOReturnSuccess && gRecovery.stats().recoveries==1);
    /* A report from inside a running recovery is coalesced into it. */
    gOps.during=[&](const std::string &name) {if(name=="cpStart")gRecovery.report(A830FaultWptrFence,0);};
    gEnv.now+=61ull*1000000000;
    CHECK(gRecovery.recover(A830FaultHang,0)==kIOReturnSuccess && !gRecovery.pending() && gRecovery.stats().coalesced==2);
    gOps.during=nullptr;
    /* declareLost: final without an attempt. */
    boot();
    gRecovery.declareLost(A830FaultWptrFence,0,kIOReturnTimeout);
    CHECK(gRecovery.lost() && gOps.count("gmuStart")==0 && gOps.gates.back()==A830GateLost);
    CHECK(gStatus.lost.back()[2]==A830ReasonTimeout && gStatus.lost.back()[3]==uint32_t(kIOReturnTimeout));
}

static void testWatchdog()
{
    boot();
    /* Nothing in flight: never fires. */
    gOps.retired=gOps.lastSubmitted;
    for(unsigned i=0;i<20;++i) {CHECK(!gRecovery.watchdogTick(gEnv.now));gEnv.now+=500000000ull;}
    /* In flight with progress every check: never fires. */
    gOps.retired=110;
    for(unsigned i=0;i<20;++i) {
        gHw.at(A830PowerWinGpu,G(A8XX_CP_RB_RPTR))=0x100+i*4;
        CHECK(!gRecovery.watchdogTick(gEnv.now));
        gEnv.now+=500000000ull;
    }
    /* Progress only in IB1_REM: still progress. */
    for(unsigned i=0;i<10;++i) {
        gPipeRegs[A8XX_CP_IB1_REM_SIZE]=0x400-i;
        CHECK(!gRecovery.watchdogTick(gEnv.now));
        gEnv.now+=500000000ull;
    }
    /* The CP stands still and nothing behind it works: a hang after half a second. */
    const auto ticksUntilHang=[](unsigned limit) {
        unsigned ticks=0;
        while(ticks<limit && !gRecovery.watchdogTick(gEnv.now)) {++ticks;gEnv.now+=250000000ull;}
        return ticks;
    };
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=A8XX_RBBM_STATUS_CP_BUSY;
    CHECK(ticksUntilHang(100)<=3 && gRecovery.pending());
    CHECK(gRecovery.runPending()==kIOReturnSuccess && gRecovery.stats().watchdogHangs==1 && adreno830_status.hangs==1);
    /* The CP stands still because a dispatch runs (the status of a long computation on the tablet): seconds of it are no hang. */
    gOps.retired=110;
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=0x00fe1507;
    CHECK(ticksUntilHang(36)==36 && !gRecovery.pending());
    /* A pause between two dispatches of it, seen by chance, neither. */
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=A8XX_RBBM_STATUS_CP_BUSY;
    CHECK(!gRecovery.watchdogTick(gEnv.now));
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=0x00fe1507;
    /* A shader that never ends is one, in the end. */
    const unsigned rest=ticksUntilHang(100);
    CHECK(rest>0 && rest<100 && gRecovery.pending());
    CHECK(gRecovery.runPending()==kIOReturnSuccess);
    /* Not active (slumber or recovering): no register is read. */
    A830PowerConfig full;full.slumber=A830SlumberFull;
    boot(A830RecoveryConfig{},full);
    gPower.markLost();
    const size_t logged=gHw.log.size();
    CHECK(!gRecovery.watchdogTick(gEnv.now) && gHw.log.size()==logged);
}

/* An idle GPU: no pending interrupt, RBBM_STATUS idle, everything retired. */
static void quiet()
{
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_INT_0_STATUS))=0;
    gHw.at(A830PowerWinGpu,G(A8XX_RBBM_STATUS))=0;
    gOps.retired=gOps.lastSubmitted;
}

static void testSlumberInteraction()
{
    /* A wake failure goes to the recovery through the fault sink; CX is off, so the recovery powers it up, restores
     * the SMMU and re-seeds the CX timer before the GMU, and starts at the DCVS target. */
    A830PowerConfig full;full.slumber=A830SlumberFull;
    boot(A830RecoveryConfig{},full);
    quiet();
    CHECK(!gPower.waitStill());                        /* up: what was unmapped leaves the TLB now */
    CHECK(gPower.enterSlumber(A830SlumberFull)==kIOReturnSuccess && !gPower.cxOn() && gPower.cxLost());
    CHECK(gPower.waitStill());
    gPower.setTarget(1,2);
    gOps.fail["gmuStart"]=kIOReturnTimeout;
    CHECK(gPower.acquire()==A830ReturnNotResponding && gRecovery.pending() && gPower.phase()==A830PowerRecovering);
    /* The wake had powered CX up before the GMU failed: the recovery sees CX on and does the minimal path. */
    gOps.calls.clear();
    CHECK(gRecovery.runPending()==kIOReturnSuccess && gPower.phase()==A830PowerActive);
    CHECK(gOps.count("gmuForceOff")==1 && gOps.lastArgs.level==1 && gRecovery.snapshot().cause==A830FaultWake);
    CHECK(gOps.count("smmuRestore")==0 && gOps.count("cxTimerSeed")==0 && gOps.count("cxPowerOn")==0);   /* done by the wake */
    CHECK(gOps.lastArgs.cxLost);   /* but the GMU start after the collapse still reloads the whole firmware */
    CHECK(gPower.acquire()==kIOReturnSuccess);
    gPower.release();
    /* CX power-up itself failed during the wake: the recovery powers up, restores SMMU and timer (CX was lost). */
    boot(A830RecoveryConfig{},full);
    quiet();
    CHECK(gPower.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    gOps.fail["cxPowerOn"]=kIOReturnTimeout;
    CHECK(gPower.acquire()==A830ReturnNotResponding && gRecovery.pending());
    gOps.calls.clear();
    CHECK(gRecovery.runPending()==kIOReturnSuccess);
    const size_t on=gOps.index("cxPowerOn"),smmu=gOps.index("smmuRestore"),timer=gOps.index("cxTimerSeed"),gmu=gOps.index("gmuStart");
    CHECK(on<smmu && smmu<timer && timer<gmu && gOps.count("gmuForceOff")==0 && gOps.lastArgs.cxLost);
    CHECK(gPower.cxOn() && !gPower.cxLost());
    /* A slumber entry failure (S6) also recovers. */
    boot(A830RecoveryConfig{},full);
    quiet();
    gHw.at(A830PowerWinGmu,M(A8XX_GMUAO_GPU_CX_BUSY_STATUS))=A830_GMU_CX_BUSY_KGSL;
    CHECK(gPower.enterSlumber(A830SlumberFull)==kIOReturnTimeout && gRecovery.pending());
    gHw.at(A830PowerWinGmu,M(A8XX_GMUAO_GPU_CX_BUSY_STATUS))=0;
    CHECK(gRecovery.runPending()==kIOReturnSuccess && gPower.phase()==A830PowerActive && gRecovery.snapshot().cause==A830FaultSlumber);
}

int main()
{
    testInit();
    testMinimalRecovery();
    testGxOff();
    testManyHangs();
    testCauseMatrix();
    testFailedRecovery();
    testReports();
    testWatchdog();
    testSlumberInteraction();
    std::printf("hang recovery: ok (%u checks)\n",gChecks);
    return 0;
}
