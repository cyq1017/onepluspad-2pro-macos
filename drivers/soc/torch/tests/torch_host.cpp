// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "TorchCore.h"
#include <assert.h>
#include <stdio.h>
using namespace sm8750torch;
struct Fake {
    uint8_t reg[256] = {}; unsigned writes=0, reads=0; bool corrupt=false;
    uint8_t hotAtLowest = 0, thrsh1Lowered = 0xff;   // STATUS2 bits the module reports with both thresholds at their lowest
    static bool read(void *p, uint8_t r, uint8_t *v, unsigned n) {
        auto &f=*static_cast<Fake *>(p); ++f.reads;
        memcpy(v,f.reg+r,n); if (f.corrupt && r==kRegItarget0) *v ^= 1;
        if (r==kRegStatus2 && n==1 && f.hotAtLowest && f.reg[kRegThermThrsh2]==0) { *v |= f.hotAtLowest; f.thrsh1Lowered = f.reg[kRegThermThrsh1]; }
        return true;
    }
    static bool write(void *p,uint8_t r,uint8_t v) {
        auto &f=*static_cast<Fake *>(p); ++f.writes; f.reg[r]=v; return true;
    }
    Bus bus() { return {this,read,write}; }
};
int main() {
    static_assert(kDefaultLevel==0 && kOnMa==1000 && kHardMaxMa==1000);
    static_assert(kSm8750ChannelMask==0x0f && kPair0Mask==0x09 && kPair1Mask==0x06);
    Fake f; Controller c(f.bus());
    for (unsigned ma=20;ma<=1000;ma+=20) {
        auto r=c.on(itargetForMa(ma),clampForMa(1000));
        assert(r.ok && r.writes==r.readbacks && f.reg[kRegChanEn]==0x0f);
        for(unsigned ch=0;ch<4;++ch) assert(f.reg[kRegItarget0+ch]==ma/20-1);
        assert(maForItarget(itargetForMa(ma))==ma);
    }
    f.corrupt=true; assert(!c.on(19,49).ok); f.corrupt=false;
    auto off=c.off(); assert(off.ok && off.writes==off.readbacks && !f.reg[kRegChanEn]);
    Torch torch(f.bus());
    assert(torch.request(1,400,1).lit);
    f.reg[kRegStatus2]=kSts2Otst1;
    assert(!torch.poll(2).lit && !f.reg[kRegChanEn]);
    Fake hot; hot.reg[kRegStatus2]=kSts2Otst2; Torch guarded(hot.bus());
    assert(!guarded.request(1,400,1).lit);
    Fake shorted; shorted.reg[kRegStatus1]=1; Torch fault(shorted.bus());
    assert(!fault.request(1,400,1).lit && !shorted.reg[kRegChanEn]);
    // erhai under Linux, both LEDs lit: the second pair's channels read open, the real-time fault bit set. It stays on.
    Fake open; open.reg[kRegStatus1]=0x28; open.reg[kRegIntRtSts]=0x49; Torch half(open.bus());
    assert(half.request(1,kOnMa,0).lit && half.poll(1000).lit && open.reg[kRegChanEn]==0x0f);
    // No duration: lit until turned off, at the rated current when none is asked for.
    Fake idle; Torch steady(idle.bus());
    assert(steady.request(1,kOnMa,0).lit && steady.poll(1000000).lit && steady.ma()==kOnMa);
    // Warm at the lowest thresholds: OTST2 allows 500 mA in all, OTST1 1000 mA; the thresholds go back as found.
    Fake warm; warm.reg[kRegThermThrsh1]=5; warm.reg[kRegThermThrsh2]=4; warm.hotAtLowest=kSts2Otst2; Torch derated(warm.bus());
    auto lit=derated.request(1,kOnMa,0);
    assert(lit.lit && lit.ma==500 && lit.ceilingMa==500 && warm.reg[kRegThermThrsh1]==5 && warm.reg[kRegThermThrsh2]==4);
    assert(warm.thrsh1Lowered==0);
    Fake v01; v01.hotAtLowest=kSts2Otst1; Torch older(v01.bus()); Survey s01; s01.revision=kRevisionV0p1; older.checkBootState(0,s01);
    assert(older.request(1,kOnMa,0).ma==1000 && v01.thrsh1Lowered==kOtst1MinV0p1);
    // Thermal derating failure while already lit must report lit=true, keep ma and ceilingMa unchanged, and expose step failure.
    struct ThermalFail {
        Fake base;
        bool failThrsh1 = false;
        bool failRestore = false;
        unsigned thrsh1Writes = 0;
        static bool read(void *p, uint8_t r, uint8_t *v, unsigned n) {
            auto &tf = *static_cast<ThermalFail *>(p);
            if (tf.failThrsh1 && r == kRegThermThrsh1) return false;
            return Fake::read(&tf.base, r, v, n);
        }
        static bool write(void *p, uint8_t r, uint8_t v) {
            auto &tf = *static_cast<ThermalFail *>(p);
            if (r == kRegThermThrsh1) {
                ++tf.thrsh1Writes;
                if (tf.failRestore && tf.thrsh1Writes >= 2) return false;
            }
            return Fake::write(&tf.base, r, v);
        }
        Bus bus() { return {this, read, write}; }
    };
    ThermalFail tf;
    Torch stayedLit(tf.bus());
    assert(stayedLit.request(1, 400, 0).lit && stayedLit.ma() == 400);
    tf.failThrsh1 = true;
    auto refused = stayedLit.request(2, 800, 0);
    assert(refused.reason == Reason::writeFailed && !refused.steps.ok && refused.steps.failedReg == kRegThermThrsh1);
    assert(!refused.cleanedUp && refused.lit && refused.ma == 400 && refused.ceilingMa == kHardMaxMa);
    assert(tf.base.reg[kRegChanEn] == 0x0f && stayedLit.lit() && stayedLit.ma() == 400);
    // Restore failure after lowering thresholds with OTST2 set must also preserve lit/ma and not overwrite ceilingMa.
    tf.failThrsh1 = false;
    tf.thrsh1Writes = 0;
    tf.failRestore = true;
    tf.base.hotAtLowest = kSts2Otst2;
    tf.base.reg[kRegThermThrsh1] = 5;
    tf.base.reg[kRegThermThrsh2] = 4;
    auto restoreFailed = stayedLit.request(3, 800, 0);
    assert(restoreFailed.reason == Reason::writeFailed && !restoreFailed.steps.ok && !restoreFailed.cleanedUp);
    assert(restoreFailed.lit && restoreFailed.ma == 400);
    assert(tf.base.reg[kRegChanEn] == 0x0f && stayedLit.lit() && stayedLit.ma() == 400);
    puts("four-channel torch: PASS");
}
