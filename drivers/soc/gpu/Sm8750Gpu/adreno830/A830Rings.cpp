/* SPDX-License-Identifier: MIT */
#include "A830Rings.h"
#include "A830Regs.h"
#include "AdrenoPM4.h"
#include <string.h>

/* struct a6xx_preempt_record (a6xx_gpu.h), gen8_cp_preemption_record (adreno_gen8.h): the head of a record; the rest is the CP's. */
struct A830Rings::Record {
    uint32_t magic,info,error,data,cntl,rptr,wptr,reserved;
    uint64_t rptr_addr,rbase,counter,bv_rptr_addr;
};
static_assert(GpuBufferLowRing==GpuBufferRing+1 && GpuBufferLowMemptrs==GpuBufferMemptrs+1 &&
    GpuBufferLowRecord==GpuBufferRecord+1,"a ring's buffers are found by its number");

IOReturn A830Rings::attach(const NativeAdrenoRingIo &io,const NativeAdrenoGpuBuffer *buffers,uint64_t ttbr0)
{
    if(!lock_.init() || !(turn_over_=a830CallAllocate([](void *self,void *) {static_cast<A830Rings *>(self)->look();},this)))
        return kIOReturnNoMemory;
    const auto cpu=[&](unsigned buffer) {return const_cast<void *>(buffers[buffer].cpu);};
    io_=io;
    io_.more_cookie=this;
    io_.more=[](void *self) {
        static_cast<A830Rings *>(self)->look();
        return static_cast<A830Rings *>(self)->failed()?kIOReturnTimeout:kIOReturnSuccess;
    };
    /* struct a7xx_cp_smmu_info. Every program has the same tables, so a switch writes the address the context bank has already, with
     * its ASID as CP_SMMU_TABLE_UPDATE would (a6xx_set_pagetable). */
    const struct {uint32_t magic,reserved;uint64_t ttbr0;uint32_t asid,context_idr,context_bank;} smmu=
        {A830_PREEMPT_SMMU_INFO_MAGIC,0,ttbr0,A830_PREEMPT_SMMU_INFO_ASID,0,0};
    memcpy(cpu(GpuBufferSmmuInfo),&smmu,sizeof smmu);
    smmu_iova_=buffers[GpuBufferSmmuInfo].iova;
    /* gen8_preemption_prepare_postamble(): clears the performance counters. Linux has the A6XX registers here on this GPU, too. */
    uint32_t postamble[11]={0,1,0,1,0,3,A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS,0,1,1,0};   /* 3: until equal */
    if(AdrenoPM4Type4(A8XX_RBBM_PERFCTR_SRAM_INIT_CMD,1,&postamble[0])!=AdrenoPM4Success ||
       AdrenoPM4Type4(A8XX_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD,1,&postamble[2])!=AdrenoPM4Success ||
       AdrenoPM4Type7(A8XX_PM4_CP_WAIT_REG_MEM,6,&postamble[4])!=AdrenoPM4Success)return kIOReturnIOError;
    memcpy(cpu(GpuBufferPostamble),postamble,sizeof postamble);
    for(unsigned r=0;r<Count;++r) {
        const NativeAdrenoGpuBuffer &ring=buffers[GpuBufferRing+r],&memptrs=buffers[GpuBufferMemptrs+r];
        record_[r]=static_cast<Record *>(cpu(GpuBufferRecord+r));
        record_iova_[r]=buffers[GpuBufferRecord+r].iova;
        /* The halves of the numbers: whoever sees one knows the ring. */
        const IOReturn status=ring_[r].attach(&io_,cpu(GpuBufferRing+r),size_t(ring.bytes),ring.iova,cpu(GpuBufferMemptrs+r),
            size_t(memptrs.bytes),memptrs.iova,{record_iova_[r],buffers[GpuBufferPostamble].iova,11,r==Low,r<<31});
        if(status)return status;
    }
    return kIOReturnSuccess;
}

void A830Rings::restart()
{
    for(unsigned r=0;r<Count;++r) {
        (void)ring_[r].recover();
        const uint64_t memptrs=ring_[r].memptrsIova();
        *record_[r]={A830_PREEMPT_RECORD_MAGIC,0,0,0,A830_CP_RB_CNTL_VALUE,0,0,0,memptrs+A830_MEMPTRS_RPTR,ring_[r].ringIova(),0,
            memptrs+A830_MEMPTRS_BV_RPTR};
    }
    (void)io_.write32(io_.cookie,A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE,0);   /* of a switch that never ended */
    GpuHeld held(lock_);
    __atomic_store_n(&current_,uint32_t(High),__ATOMIC_RELEASE);
    __atomic_store_n(&switching_,0u,__ATOMIC_RELEASE);
    __atomic_store_n(&failed_,false,__ATOMIC_RELEASE);
    stopped_=false;waiting_=0;
}

void A830Rings::wipe()
{
    for(Record *record:record_)memset(static_cast<void *>(record),0,A830_PREEMPT_RECORD_BYTES);
}

void A830Rings::look()
{
    GpuHeld held(lock_);
    if(stopped_ || (switching_ && !arrived()))return;
    if(ring_[current_].catchUp() || (turn() && leave())) {
        stopped_=true;
        __atomic_store_n(&failed_,true,__ATOMIC_RELEASE);
    }
}

/* Whether the CP is to go to the other ring. */
bool A830Rings::turn()
{
    const bool high=busy(High),low=busy(Low);
    const uint64_t now=a830Now();
    if(current_==Low)return high && (!low || now>=low_until_);
    if(!high || !low) {waiting_=0;return low;}
    if(!waiting_)waiting_=now;
    return now-waiting_>=a830NsToAbs(PatienceNs);
}

/* a8xx_preempt_trigger(). The GMU must not take the power between these writes. */
IOReturn A830Rings::leave()
{
    const unsigned to=!current_;
    NativeAdrenoRing &ring=ring_[current_];
    record_[to]->wptr=ring_[to].give();
    if(io_.barrier(io_.cookie) || io_.write32(io_.cookie,A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE,1))return kIOReturnIOError;
    IOReturn status=ring.writeFenced(A8XX_CP_CONTEXT_SWITCH_SMMU_INFO,smmu_iova_,2,A830_AHB_FENCE_STATUS_WRITEDROPPED1);
    if(!status)status=ring.writeFenced(A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR,record_iova_[to],2,
        A830_AHB_FENCE_STATUS_WRITEDROPPED1);
    asked_=a830Now();
    __atomic_store_n(&switching_,1u,__ATOMIC_RELEASE);
    if(!status)status=ring.writeFenced(A8XX_CP_CONTEXT_SWITCH_CNTL,A830_CP_CONTEXT_SWITCH_CNTL_VALUE,1,
        A830_AHB_FENCE_STATUS_WRITEDROPPED1);
    return status;
}

/* a8xx_preempt_irq(). A look can come at any time, not only with the interrupt at the end: the CP clears STOP as it begins to save, and BUSY
 * when it has restored the other ring, with the write pointer of the record. */
bool A830Rings::arrived()
{
    uint32_t cntl;
    if(io_.read32(io_.cookie,A8XX_CP_CONTEXT_SWITCH_CNTL,&cntl) ||
       cntl&(A8XX_CP_CONTEXT_SWITCH_CNTL_STOP|A8XX_CP_CONTEXT_SWITCH_CNTL_BUSY))return false;
    (void)io_.write32(io_.cookie,A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE,0);
    __atomic_store_n(&current_,uint32_t(!current_),__ATOMIC_RELEASE);
    __atomic_store_n(&switching_,0u,__ATOMIC_RELEASE);
    const uint64_t now=a830Now();
    if(waiting_) {
        low_until_=now+a830NsToAbs(TurnNs);
        a830CallEnterDelayed(turn_over_,low_until_);
        waiting_=0;
    } else low_until_=0;
    const uint32_t us=uint32_t(a830AbsToNs(now-asked_)/1000);
    if(times_.add(us))times_.longest=us;
    return true;
}
