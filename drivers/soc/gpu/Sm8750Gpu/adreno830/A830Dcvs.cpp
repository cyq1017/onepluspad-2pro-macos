/* SPDX-License-Identifier: MIT */
#include "A830Dcvs.h"
#include "A830Regs.h"
#include "Adreno830Status.h"
#if !defined(GPU_HOST_TEST)
#include "FrameTrace.h"   /* erhai: the frame timeline ring (Sm8750Gpu.cpp), off by default */
extern "C" ErhaiTraceRing erhai_trace_gpu;
#endif

extern "C" {__attribute__((weak)) volatile uint32_t pagani_screen_state;}

namespace {
constexpr uint64_t NsPerMs=1000000,NsPerS=1000000000;
A830Dcvs *gDcvs;
uint32_t gExternalCeilingKhz;   /* UniXNU-piano: adreno830_dcvs_set_ceiling's kHz (any thread), read by init and the service tick */

constexpr uint32_t gmuReg(uint32_t dword) {return A830_GMU_REG_BYTE(dword);}
/* 19.2 MHz XO ticks to ns: 1e9 / 19.2e6 = 625 / 12. */
constexpr uint64_t ticksToNs(uint64_t ticks) {return ticks*625/12;}
static_assert(ticksToNs(A830_XO_HZ)==NsPerS,"XO tick length");

uint64_t ms(uint32_t value) {return uint64_t(value)*NsPerMs;}
uint8_t max8(uint8_t a,uint8_t b) {return a>b?a:b;}
uint8_t min8(uint8_t a,uint8_t b) {return a<b?a:b;}

void threadBody(void *argument) {static_cast<A830Dcvs *>(argument)->run();}
}

/* ---- set-up ------------------------------------------------------------------------------------------------------ */

IOReturn A830Dcvs::init(const A830DcvsConfig &config,const A830DcvsTable &table,const A830PowerIo &io,const A830PowerEnv &env,
                        const A830DcvsOps &ops,A830PowerState *power,A830Recovery *recovery,const Sm8750TsensIo *tsens)
{
    if(!power || !io.read32 || !env.nowNs || !env.wake || !env.lock || !env.unlock || !ops.perfVote)return kIOReturnBadArgument;
    if(!table.levels || !table.count || table.count>Adreno830LevelMax || !table.ddrKbps || !table.ddrLevels)
        return kIOReturnBadArgument;
    for(unsigned i=0;i<table.count;++i) {
        const Adreno830Level &level=table.levels[i];
        if(!level.khz || (i && level.khz<table.levels[i-1].khz) || level.bus>=table.ddrLevels ||
           level.bus_max>=table.ddrLevels || level.bus>level.bus_max)
            return kIOReturnBadArgument;
    }
    if(!config.windowMs || config.initialLevel<1 || config.initialLevel>table.count ||
       config.initialBus>=table.ddrLevels)
        return kIOReturnBadArgument;
    config_=config;table_=table;io_=io;env_=env;ops_=ops;power_=power;recovery_=recovery;tsens_=tsens;
    stats_={};
    refusedLevel_=refusedBus_=0;refusedWindow_=0;
    Sm8750ThermalInit(&thermal_);
    level_=config.initialLevel;bus_=config.initialBus;
    floor_=levelAtLeast(config.minMhz*1000u);
    setAcd(config.acd);
    __atomic_store_n(&published_,0u,__ATOMIC_RELEASE);
    governor_=A830Governor{};
    levelSince_=0;haveSample_=false;lastBusyPermille_=0;khzNs_=0;idle_=false;
    submits_=seenSubmits_=inputEvents_=inputSeen_=0;
    lastSubmitNs_=touchUntil_=0;
    boostKhz_=boostCapKhz_=0;boostUntilNs_=boostCapUntilNs_=0;
    nextStatus_=nextWatchdog_=0;residencyStart_=lastAccount_=0;statusBusyNs_=statusNs_=0;
    for(auto &ns:residencyNs_)ns=0;
    /* UniXNU-piano: a ceiling set before S10 holds from the first vote (pagani-gpu-dcvs=0's at start included). */
    {
        const uint32_t khz=__atomic_load_n(&gExternalCeilingKhz,__ATOMIC_ACQUIRE);
        externalCeiling_=khz?levelAtMost(khz):0;
    }
    power_->setTarget(level_,bus_);
    updateWakeTargets();
    initialized_=true;started_=false;
    return kIOReturnSuccess;
}

void A830Dcvs::setAcd(bool running)
{
    config_.acd=running;
    /* The selected table's top, lowered only by a hardware precondition (ACD). */
    uint32_t maxKhz=table_.levels[table_.count-1].khz;
    uint8_t why=0;
    if(!running) {
        /* A level with a qcom,acd-level runs only with ACD (the AOSS QMP message and the GMU's ACD table, S1/S5): without it the
         * fastest level that has none. */
        uint32_t withoutAcd=table_.levels[0].khz;
        for(unsigned i=0;i<table_.count;++i)
            if(!table_.levels[i].acd)withoutAcd=table_.levels[i].khz;
        if(maxKhz>withoutAcd) {maxKhz=withoutAcd;why|=A830DcvsCeilingAcdOff;}
    }
    knobCeiling_=levelAtMost(maxKhz);
    stats_.ceilingWhy=why;
    if(floor_>knobCeiling_)floor_=knobCeiling_;
}

IOReturn A830Dcvs::start()
{
    if(!initialized_)return kIOReturnNotReady;
    if(started_)return kIOReturnBusy;
    const uint64_t now=env_.nowNs(env_.context);
    lastAccount_=residencyStart_=levelSince_=now;
    nextStatus_=now+ms(config_.statusMs);
    nextWatchdog_=now+(recovery_?ms(recovery_->config().watchdogPeriodMs):0);
    /* pagani-gpu-dcvs=0: one vote of pagani-gpu-perf now (S10, M7); the thread keeps it under the ceilings. */
    if(!config_.governor)vote(now,fixedLevel(),busOf(fixedLevel()),0);
    __atomic_store_n(&gDcvs,this,__ATOMIC_RELEASE);
    started_=true;
    if(!env_.startThread)return kIOReturnSuccess;   /* host tests drive serviceTick() themselves */
    const IOReturn result=env_.startThread(env_.context,threadBody,this);
    if(result!=kIOReturnSuccess)started_=false;
    return result;
}

void A830Dcvs::run()
{
    for(;;) {
        const uint64_t now=env_.nowNs(env_.context);
        env_.wait(env_.context,serviceTick(now));
    }
}

/* ---- level arithmetic ---------------------------------------------------------------------------------------------- */

uint8_t A830Dcvs::levelAtLeast(uint32_t khz) const
{
    for(uint8_t level=1;level<=table_.count;++level)
        if(table_.levels[level-1].khz>=khz)return level;
    return table_.count;
}

uint8_t A830Dcvs::levelAtMost(uint32_t khz) const
{
    uint8_t found=1;
    for(uint8_t level=1;level<=table_.count;++level)
        if(table_.levels[level-1].khz<=khz)found=level;
    return found;
}

uint8_t A830Dcvs::busOf(uint8_t level) const
{
    if(level<1 || level>table_.count)return 0;
    return table_.levels[level-1].bus;
}

uint8_t A830Dcvs::ceiling() const
{
    uint8_t ceiling=knobCeiling_;
    if(externalCeiling_)ceiling=min8(ceiling,externalCeiling_);
    if(const uint32_t cap=boostCap(env_.nowNs(env_.context)))ceiling=min8(ceiling,levelAtMost(cap));
    return ceiling?ceiling:1;
}

uint8_t A830Dcvs::fixedLevel() const
{
    uint8_t level=config_.fixedLevel;
    if(level<1)level=1;
    if(level>table_.count)level=table_.count;
    return min8(level,ceiling());
}

uint32_t A830Dcvs::abQuantize(uint32_t abKbps,uint32_t topKbps)
{
    /* KGSL adreno_gmu_bus_ab_quantize: AB in 1/65536 of the DDR maximum (top level x 4 channels), at least 1 when
     * non-zero, at most 0xFFFE; [15:8] = 1 marks it valid. The caller ORs the IB bus level into [7:0]. */
    if(!topKbps)return A830_HFI_BW_NO_AB;
    const uint64_t maximum=uint64_t(topKbps)*A830_DDR_CHANNELS;
    uint64_t vote=uint64_t(abKbps)*65536u/maximum;
    if(vote>0xfffe)vote=0xfffe;
    if(abKbps && !vote)vote=1;
    return uint32_t(vote)<<16|1u<<8;
}

void A830Dcvs::updateWakeTargets()
{
    const uint8_t top=ceiling();
    const uint8_t submit=min8(max8(levelAtLeast(governor_.khz()),floor_),top);
    const uint8_t touch=min8(max8(levelAtLeast(config_.touchBoostKhz),floor_),top);
    power_->setWakeTargets(submit,busOf(submit),touch,busOf(touch));
}

/* ---- hooks -------------------------------------------------------------------------------------------------------- */

void A830Dcvs::noteSubmit()
{
    const uint64_t now=env_.nowNs(env_.context);
    __atomic_fetch_add(&submits_,1u,__ATOMIC_SEQ_CST);
    const uint64_t previous=__atomic_exchange_n(&lastSubmitNs_,now,__ATOMIC_ACQ_REL);
    /* One inside a burst at the lowest level is a frame demand did not cover (machdep.sm8750_gpu_busy). */
    const bool burst=now-previous>=ms(config_.burstGapMs);
    if(burst)__atomic_fetch_add(&stats_.burstStarts,1u,__ATOMIC_RELAXED);
    else if(__atomic_load_n(&level_,__ATOMIC_ACQUIRE)<=1)__atomic_fetch_add(&stats_.lowSubmits,1u,__ATOMIC_RELAXED);
    if(__atomic_load_n(&idle_,__ATOMIC_SEQ_CST))env_.wake(env_.context);
}

void A830Dcvs::noteInput()
{
    __atomic_fetch_add(&inputEvents_,1u,__ATOMIC_RELEASE);
    env_.wake(env_.context);
}

void A830Dcvs::noteFrame(uint64_t since,uint64_t done,uint64_t due,uint64_t period)
{
    governor_.shown(done);
    if(!due)return;
    /* The frame before this one was the GPU's work until then. */
    if(since<frameDone_)since=frameDone_;
    if(done>frameDone_)frameDone_=done;
    const bool two=since<__atomic_load_n(&levelSince_,__ATOMIC_ACQUIRE);
    const uint32_t ran=two?0:khz(__atomic_load_n(&level_,__ATOMIC_ACQUIRE));
    governor_.frame(ran,khz(ceiling()),since,done,due,period);
#if !defined(GPU_HOST_TEST)
    if(ran && done>since && due>since)
        erhaiTrace(&erhai_trace_gpu,kErhaiTraceGpuFrame,ran/1000,uint32_t((done-since)/1000),uint32_t((due-since)/1000));
#endif
}

uint32_t A830Dcvs::boostCap(uint64_t now) const
{
    const uint32_t cap=__atomic_load_n(&boostCapKhz_,__ATOMIC_ACQUIRE);
    return cap && now<__atomic_load_n(&boostCapUntilNs_,__ATOMIC_ACQUIRE)?cap:0;
}

void A830Dcvs::requestBoost(uint32_t khz,uint32_t holdMs,uint32_t capKhz)
{
    if(!khz)khz=config_.touchBoostKhz;
    if(!holdMs)holdMs=config_.touchHoldMs;
    if(holdMs>5000)holdMs=5000;
    const uint64_t now=env_.nowNs(env_.context),until=now+ms(holdMs);
    if(capKhz) {
        /* the lowest cap of the caps in force, until the latest of their ends */
        const uint32_t held=boostCap(now);
        __atomic_store_n(&boostCapKhz_,held && held<capKhz?held:capKhz,__ATOMIC_RELEASE);
        if(until>__atomic_load_n(&boostCapUntilNs_,__ATOMIC_ACQUIRE))__atomic_store_n(&boostCapUntilNs_,until,__ATOMIC_RELEASE);
    }
    /* Racing callers are benign: at worst a request's floor is the other's for its hold. */
    const uint64_t end=__atomic_load_n(&boostUntilNs_,__ATOMIC_ACQUIRE);
    const uint32_t floor=__atomic_load_n(&boostKhz_,__ATOMIC_ACQUIRE);
    __atomic_store_n(&boostKhz_,now>=end?khz:(khz>floor?khz:floor),__ATOMIC_RELEASE);
    if(until>end)__atomic_store_n(&boostUntilNs_,until,__ATOMIC_RELEASE);
    __atomic_fetch_add(&stats_.boostRequests,1u,__ATOMIC_RELAXED);
    env_.wake(env_.context);
}

void A830Dcvs::park()
{
    if(!__atomic_exchange_n(&parked_,1u,__ATOMIC_ACQ_REL))env_.wake(env_.context);
}

void A830Dcvs::noteCeiling() {
    env_.wake(env_.context);
}

/* ---- service thread ------------------------------------------------------------------------------------------------ */

uint64_t A830Dcvs::serviceTick(uint64_t now)
{
    if(!initialized_)return now+ms(1000);
    account(now);
    /* 1. A pending recovery first: nothing else may touch the GPU meanwhile. */
    if(recovery_ && recovery_->pending()) {
        recovery_->runPending();
        haveSample_=false;   /* the GMU busy counter restarted with the GMU */
        now=env_.nowNs(env_.context);
        /* The phase on return no longer describes the time spent restarting the GMU. */
        residencyNs_[0]+=now-lastAccount_;
        stats_.levelNs[0]+=now-lastAccount_;
        lastAccount_=now;
    }
    if(recovery_ && recovery_->lost()) {
        publishThermal(false);
        if(now>=nextStatus_)nextStatus_=now+ms(config_.statusMs);
        return nextStatus_;
    }
    /* A reset is coming (park()): the knob ceiling and the floor go to the lowest level for the rest of the boot. */
    if(__atomic_load_n(&parked_,__ATOMIC_ACQUIRE) && (knobCeiling_!=1 || floor_!=1)) {
        knobCeiling_=1;floor_=1;
        updateWakeTargets();
    }
    /* UniXNU-piano: the external ceiling as last set (adreno830_dcvs_set_ceiling); the vote below goes under it at once. */
    {
        const uint32_t khz=__atomic_load_n(&gExternalCeilingKhz,__ATOMIC_ACQUIRE);
        const uint8_t want=khz?levelAtMost(khz):0;
        if(want!=externalCeiling_) {externalCeiling_=want;updateWakeTargets();}
    }
    /* 2. The display's power (the screen rule, pagani-screenoff bit 1), then touches: boost, and the slumber pre-wake. */
    if(power_->config().screenSlumber!=A830SlumberOff) {
        const bool off=(__atomic_load_n(&pagani_screen_state,__ATOMIC_ACQUIRE)&1u)!=0;
        /* The display is back: its first frames get the touch boost. */
        if(!off && power_->screenOff())touchUntil_=now+ms(config_.touchHoldMs);
        power_->setScreenOff(off,now);
    }
    sampleInput(now);
    /* 3. Slumber, pre-wake, IFPC switch. */
    uint64_t next=power_->tick(now);
    const bool active=power_->phase()==A830PowerActive;
    if(active) {
        /* After a wake or a recovery the GMU runs what it was started with. */
        if(power_->votedLevel()!=level_ || power_->votedBus()!=bus_) {
            bus_=power_->votedBus();
            __atomic_store_n(&level_,power_->votedLevel(),__ATOMIC_RELEASE);
            __atomic_store_n(&levelSince_,now,__ATOMIC_RELEASE);
        }
        const uint32_t submits=__atomic_load_n(&submits_,__ATOMIC_ACQUIRE);
        if(idle_ && submits!=seenSubmits_) {
            uint32_t clock;
            measure(now,&clock);                       /* the pause is no part of the first window */
            __atomic_store_n(&idle_,false,__ATOMIC_RELEASE);
        }
        const auto period=[&] {return ms(idle_ && config_.idleWindowMs?config_.idleWindowMs:config_.windowMs);};
        if(!haveSample_ || now-lastSample_>=period())window(now);
        const uint8_t level=wanted(now);
        vote(now,level,busOf(level),lastBusyPermille_);
        seenSubmits_=submits;
        const auto lookAt=[&](uint64_t when) {if(when>now && when<next)next=when;};
        lookAt(lastSample_+period());
        lookAt(touchUntil_);
        lookAt(__atomic_load_n(&boostUntilNs_,__ATOMIC_ACQUIRE));
        /* A submission that still saw the GPU busy woke nobody. */
        if(idle_ && __atomic_load_n(&submits_,__ATOMIC_SEQ_CST)!=submits)next=now;
    } else {
        /* Asleep, or being recovered: no register, no vote. The next GMU start gets the floor or a boost still running (HFI M9;
         * A830PowerState raises it for the submission or the touch that wakes the GPU). */
        haveSample_=false;
        publishThermal(false);   /* no sensor read while asleep: the CPU governor sees no GPU limit */
        governor_.pause();
        __atomic_store_n(&idle_,true,__ATOMIC_RELEASE);
        const uint8_t level=wanted(now);
        power_->setTarget(level,busOf(level));
    }
    /* 5. Hang watchdog every 500 ms while work is in flight. */
    if(recovery_) {
        const uint64_t period=ms(recovery_->config().watchdogPeriodMs);
        if(now>=nextWatchdog_) {recovery_->watchdogTick(now);nextWatchdog_=now+period;}
        if(power_->inFlight() && nextWatchdog_<next)next=nextWatchdog_;
    }
    /* 6. Once a second: status rows, memory row, unwired fault lines. */
    if(now>=nextStatus_) {periodic(now);nextStatus_=now+ms(config_.statusMs);}
    if(nextStatus_<next)next=nextStatus_;
    return next>now?next:now+ms(1);
}

void A830Dcvs::sampleInput(uint64_t now)
{
    const uint32_t inputs=__atomic_load_n(&inputEvents_,__ATOMIC_ACQUIRE);
    if(inputs==inputSeen_)return;
    inputSeen_=inputs;
    /* The screen rule: touches on the dark display neither boost nor pre-wake (A830PowerState::noteTouch ignores them too). */
    if(power_->config().screenSlumber!=A830SlumberOff && power_->screenOff())return;
    touchUntil_=now+ms(config_.touchHoldMs);
    power_->noteTouch();
}

uint64_t A830Dcvs::readBusy()
{
    /* High, low, high: a carry between the two halves shows as a changed high word; then the low word is re-read. */
    const uint32_t high=io_.read32(io_.context,A830PowerWinGmu,gmuReg(A8XX_GMUCX_POWER_COUNTER_XOCLK_H_0));
    uint32_t low=io_.read32(io_.context,A830PowerWinGmu,gmuReg(A8XX_GMUCX_POWER_COUNTER_XOCLK_L_0));
    const uint32_t high2=io_.read32(io_.context,A830PowerWinGmu,gmuReg(A8XX_GMUCX_POWER_COUNTER_XOCLK_H_0));
    if(high2!=high)low=io_.read32(io_.context,A830PowerWinGmu,gmuReg(A8XX_GMUCX_POWER_COUNTER_XOCLK_L_0));
    return uint64_t(high2)<<32|low;
}

void A830Dcvs::account(uint64_t now)
{
    if(now>lastAccount_) {
        const uint64_t ns=now-lastAccount_;
        const uint8_t at=power_->phase()==A830PowerActive && level_<=Adreno830LevelMax?level_:0;
        residencyNs_[at]+=ns;
        stats_.levelNs[at]+=ns;
        khzNs_+=khz(level_)*ns;
    }
    lastAccount_=now;
}

bool A830Dcvs::measure(uint64_t now,uint32_t *clock)
{
    account(now);
    const uint64_t khzNs=khzNs_,ticks=lastTicks_,from=lastSample_;
    const bool had=haveSample_;
    khzNs_=0;
    haveSample_=power_->accessBegin(false);
    if(!haveSample_)return false;
    lastTicks_=readBusy();
    power_->accessEnd(false);
    lastSample_=now;
    if(!had || now<=from)return false;
    const uint64_t span=now-from;
    uint64_t busyNs=ticksToNs(lastTicks_-ticks);
    if(busyNs>span)busyNs=span;
    __atomic_store_n(&stats_.busyNs,stats_.busyNs+busyNs,__ATOMIC_RELAXED);
    if(level_<=1)__atomic_store_n(&stats_.lowBusyNs,stats_.lowBusyNs+busyNs,__ATOMIC_RELAXED);
    statusBusyNs_+=busyNs;statusNs_+=span;
    lastBusyPermille_=uint32_t(busyNs*1000/span);
    *clock=uint32_t(khzNs/span);
    return true;
}

void A830Dcvs::window(uint64_t now)
{
    uint32_t clock;
    if(!measure(now,&clock))return;
    ++stats_.windows;
    sampleThermal();
    if(idle_)return;
    const uint64_t submitted=__atomic_load_n(&lastSubmitNs_,__ATOMIC_ACQUIRE);
    if(!power_->inFlight() && now>submitted && now-submitted>=ms(config_.idleMs)) {
        governor_.pause();
        updateWakeTargets();
        __atomic_store_n(&idle_,true,__ATOMIC_SEQ_CST);
        return;
    }
    governor_.window(now,clock,lastBusyPermille_);
}

uint8_t A830Dcvs::wanted(uint64_t now) const
{
    if(!config_.governor)return fixedLevel();
    uint8_t level=idle_?floor_:max8(levelAtLeast(governor_.khz()),floor_);
    if(now<touchUntil_)level=max8(level,levelAtLeast(config_.touchBoostKhz));
    if(now<__atomic_load_n(&boostUntilNs_,__ATOMIC_ACQUIRE))level=max8(level,levelAtLeast(__atomic_load_n(&boostKhz_,__ATOMIC_ACQUIRE)));
    return min8(level,ceiling());
}

void A830Dcvs::vote(uint64_t now,uint8_t level,uint8_t bus,uint32_t busyPermille)
{
    if(!level || level>table_.count)return;
    power_->setTarget(level,bus);    /* sent as HFI M9 if the GMU starts before this vote goes out */
    if(level==level_ && bus==bus_)return;
    /* The GMU refused this very vote: it goes again with the next window's decision, not on every tick before it. */
    if(level==refusedLevel_ && bus==refusedBus_ && stats_.windows==refusedWindow_)return;
    /* bw: the bus level under KGSL's no-AB mark 0xFFFF0000; the AB vote replaces the mark when the GMU takes one. */
    uint32_t bw=bus|A830_HFI_BW_NO_AB;
    if(config_.abVote) {
        const uint32_t ddr=bus<table_.ddrLevels?table_.ddrKbps[bus]:0;
        bw=abQuantize(uint32_t(uint64_t(ddr)*A830_DDR_CHANNELS*busyPermille/1000),table_.ddrKbps[table_.ddrLevels-1])|bus;
    }
    power_->lock();
    IOReturn result=kIOReturnNotResponding;
    /* Under the mutex no power transition runs; only an Active GMU takes a vote (asleep: target recorded above). */
    const bool active=power_->phase()==A830PowerActive;
    if(active)result=ops_.perfVote(ops_.context,level,bw);
    if(active && result==kIOReturnSuccess)power_->noteVoted(level,bus);
    power_->unlock();
    if(!active)return;
    if(result!=kIOReturnSuccess) {
        ++stats_.voteFailures;
        adreno830_status_add32(&adreno830_status.vote_failures,1);
        /* The GPU stays at the level the GMU acknowledged last (Linux a6xx_gmu_set_freq: dev_err, gmu->freq unchanged). No answer
         * at all (no ACK, a GMU fault: kIOReturnNotResponding from the perfVote op) is a GMU failure: the recovery's. An error
         * answer is logged by the op; the next window's decision votes again. */
        if(result==kIOReturnNotResponding && recovery_) {
            ++stats_.voteTimeouts;
            recovery_->report(A830FaultHfi,uint32_t(result));
            return;
        }
        refusedLevel_=level;refusedBus_=bus;refusedWindow_=stats_.windows;
        return;
    }
    refusedLevel_=refusedBus_=0;
    account(now);
    bus_=bus;
    __atomic_store_n(&level_,level,__ATOMIC_RELEASE);
    __atomic_store_n(&levelSince_,now,__ATOMIC_RELEASE);
#if !defined(GPU_HOST_TEST)
    erhaiTrace(&erhai_trace_gpu,kErhaiTraceGpuFreq,khz(level)/1000,0,uint32_t(level)|uint32_t(bus)<<8|1u<<16);
#endif
    ++stats_.votes;
    adreno830_status_add32(&adreno830_status.votes,1);
}

void A830Dcvs::sampleThermal()
{
    Sm8750TsensSample sample;
    const int read=Sm8750TsensReadGpu(tsens_,&sample);
    Sm8750ThermalUpdate(&thermal_,read,&sample);   /* the zone (Unknown, Critical) and the last usable reading: reported only */
    if(thermal_.ever_valid)stats_.tempDeci=thermal_.last_deci;
    stats_.zone=uint8_t(thermal_.zone);
    stats_.limiting=externalCeiling_ && externalCeiling_<knobCeiling_;
    publishThermal(true);
}

void A830Dcvs::publishThermal(bool active)
{
    uint32_t flags=0;
    if(active && thermal_.zone!=Sm8750ThermalUnknown) {
        flags|=A830ThermalValid;
        if(stats_.limiting)flags|=A830ThermalLimiting;
        if(thermal_.zone==Sm8750ThermalCritical)flags|=A830ThermalEmergency;
    }
    const int32_t deci=thermal_.ever_valid?thermal_.last_deci:0;
    __atomic_store_n(&published_,uint32_t(uint16_t(int16_t(deci)))|flags<<16,__ATOMIC_RELEASE);
}

int32_t A830Dcvs::thermalState(uint32_t *flags) const
{
    const uint32_t word=__atomic_load_n(&published_,__ATOMIC_ACQUIRE);
    if(flags)*flags=word>>16;
    return int16_t(uint16_t(word));
}

void A830Dcvs::periodic(uint64_t now)
{
    const bool active=power_->phase()==A830PowerActive;
    /* Residency of the last window (10 s) in permille, by GMU level. */
    account(now);
    if(now-residencyStart_>=ms(config_.residencyMs)) {
        uint64_t total=0;
        for(const uint64_t ns:residencyNs_)total+=ns;
        for(unsigned i=0;i<=Adreno830LevelMax;++i) {
            stats_.residency[i]=total?uint32_t(residencyNs_[i]*1000/total):0;
            residencyNs_[i]=0;
        }
        residencyStart_=now;
    }
    stats_.busyPermille=uint16_t(statusNs_?statusBusyNs_*1000/statusNs_:0);
    statusBusyNs_=statusNs_=0;
    if(ops_.everySecond)ops_.everySecond(ops_.context);
    if(!active)return;   /* asleep: the SLP row is A830PowerState's; no CX register may be read */
    if(ops_.pollFaults && power_->accessBegin(false)) {
        ops_.pollFaults(ops_.context);
        power_->accessEnd(false);
    }
    uint16_t residency[Adreno830LevelMax];
    for(unsigned i=0;i<table_.count;++i)residency[i]=uint16_t(stats_.residency[i+1]);
    if(thermal_.ever_valid)adreno830_status_temperature(stats_.tempDeci);   /* " <t>C" at the end of the RUN row */
    adreno830_status_dcvs(khz(level_)/1000,stats_.busyPermille,level_,bus_,khz(floor_)/1000,khz(ceiling())/1000,1,table_.count,
                          residency);
#if !defined(GPU_HOST_TEST)
    erhaiTrace(&erhai_trace_gpu,kErhaiTraceGpuFreq,khz(level_)/1000,stats_.busyPermille,uint32_t(level_)|uint32_t(bus_)<<8);
#endif
}

/* ---- C hooks ------------------------------------------------------------------------------------------------------ */

extern "C" void adreno830_dcvs_frame(uint64_t since,uint64_t done,uint64_t due,uint64_t period)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))dcvs->noteFrame(since,done,due,period);
}

extern "C" int adreno830_dcvs_boost(uint32_t mhz_or_level,uint32_t hold_ms)
{
    A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE);
    if(!dcvs)return -1;
    uint32_t khz=0;
    if(mhz_or_level && mhz_or_level<=Adreno830LevelMax)khz=dcvs->khz(uint8_t(mhz_or_level));
    else if(mhz_or_level)khz=mhz_or_level*1000u;
    dcvs->requestBoost(khz,hold_ms);
    return 0;
}

extern "C" int adreno830_dcvs_boost_capped(uint32_t mhz_or_level,uint32_t hold_ms,uint32_t cap_mhz)
{
    A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE);
    if(!dcvs)return -1;
    if(cap_mhz && (cap_mhz<160 || cap_mhz>1100))return -2;
    uint32_t khz=0;
    if(mhz_or_level && mhz_or_level<=Adreno830LevelMax)khz=dcvs->khz(uint8_t(mhz_or_level));
    else if(mhz_or_level)khz=mhz_or_level*1000u;
    dcvs->requestBoost(khz,hold_ms,cap_mhz*1000u);
    return 0;
}

extern "C" uint32_t adreno830_dcvs_boost_requests(void)
{
    A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE);
    return dcvs?__atomic_load_n(&dcvs->stats().boostRequests,__ATOMIC_RELAXED):0;
}

extern "C" bool adreno830_dcvs_busy(A830DcvsBusy *out)
{
    *out={};
    A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE);
    if(!dcvs)return false;
    const A830DcvsStats &s=dcvs->stats();
    out->busyNs=__atomic_load_n(&s.busyNs,__ATOMIC_RELAXED);out->lowBusyNs=__atomic_load_n(&s.lowBusyNs,__ATOMIC_RELAXED);
    out->submits=dcvs->submissions();out->bursts=__atomic_load_n(&s.burstStarts,__ATOMIC_RELAXED);
    out->lowSubmits=__atomic_load_n(&s.lowSubmits,__ATOMIC_RELAXED);
    for(uint8_t level=0;level==0 || dcvs->khz(level);++level)
        out->level[out->levels++]={dcvs->khz(level)/1000,__atomic_load_n(&s.levelNs[level],__ATOMIC_RELAXED)};
    return true;
}

extern "C" void adreno830_dcvs_submit(void)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))dcvs->noteSubmit();
}

extern "C" void sm8750_gpu_input_boost(void)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))dcvs->noteInput();
}

extern "C" void adreno830_dcvs_park(void)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))dcvs->park();
}

extern "C" void adreno830_dcvs_park_if_above(uint32_t requiredKhz)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE)) {
        // A cleared external ceiling permits the top OPP; all slots share DCVS rounding.
        const uint32_t khz=__atomic_load_n(&gExternalCeilingKhz,__ATOMIC_ACQUIRE);
        const uint8_t level=dcvs->levelAtMost(khz?khz:UINT32_MAX);
        if(dcvs->khz(level)>requiredKhz)dcvs->park();
    }
}

/* UniXNU-piano (A830Dcvs.h): stored for the service tick, which this wakes once the DCVS runs. */
extern "C" void adreno830_dcvs_set_ceiling(uint32_t khz)
{
    if(__atomic_exchange_n(&gExternalCeilingKhz,khz,__ATOMIC_ACQ_REL)==khz)return;
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))dcvs->noteCeiling();
}

/* PaganiArmCpu's governor (pagani-cpufreq=2) reads these from its own thread every 20 ms; ArmCpu.cpp has weak defaults. */
extern "C" int32_t adreno830_thermal_state(uint32_t *flags)
{
    if(A830Dcvs *dcvs=__atomic_load_n(&gDcvs,__ATOMIC_ACQUIRE))return dcvs->thermalState(flags);
    if(flags)*flags=0;
    return 0;
}

extern "C" uint32_t adreno830_cpu_hint(void)
{
    return uint32_t(__atomic_load_n(&adreno830_status.submits,__ATOMIC_RELAXED));
}
