// SPDX-License-Identifier: GPL-2.0-only
// Register and power sequences adapted from sound/soc/codecs/aw88261.c,
// linux-sm8750 658c139dd9f3f51acd019545febb65f7a7956be2.
// Copyright (c) 2023 awinic Technology CO., LTD
// Original authors: Jimmy Zhang and Weidong Wang.
#include "Hardware.h"
#include "ErhaiAudioBoard.h"
#include "AwRegisters.h"
#include "AwSysst.h"
#include "AwProfile.h"
#include "Sm8750BitI2c.h"
namespace erhai {
namespace {
struct Pin { Mmio reg; uint32_t ctl, io; };
struct Bus { Pin sda,scl; sm8750i2c::BitI2c io; };
Bus buses[2];
Pin tdm[4];
bool force[6];
bool busMuxed;
unsigned identified;
bool foreign(uint32_t ctl) {
    return (ctl & (1u << 11)) && !(ctl & (1u << 12));
}
uint32_t i2cCtl(uint32_t found, bool low) {
    return (found & ~0x23fu) | 3u | (low ? 0x200u : 0u);
}
void delayUs(void *, unsigned us) {
    uint64_t interval = 0;
    nanoseconds_to_absolutetime(uint64_t(us) * 1000, &interval);
    const uint64_t start = mach_absolute_time();
    while (mach_absolute_time() - start < interval) asm volatile("yield");
}
bool mapPin(Pin &pin, unsigned number) {
    if (pin.reg.map) return true;
    if (!pin.reg.open(ERHAI_AUDIO_TLMM+number*0x1000,4096)) return false;
    pin.ctl=pin.reg.read(0); pin.io=pin.reg.read(4);
    if (foreign(pin.ctl)) {
        IOLog("ErhaiAudio: gpio%u is routed to island TLMM (ctl %#x), refusing\n", number, pin.ctl);
        pin.reg.close();
        return false;
    }
    return true;
}
void restore(Pin &pin) {
    if (!pin.reg.map) return;
    pin.reg.write(4,pin.io&2); pin.reg.write(0,pin.ctl); pin.reg.close();
}
void line(Pin &pin,bool high) {
    pin.reg.write(0, i2cCtl(pin.ctl, !high));
}
// Shared i2c_master_hub_0 (0x9c0000) also carries charger_pd's sc8547a and backlight buses;
// mux GPIO 72/73 and 80/81 only during an I2C burst and restore i2chub0_se4/se9 immediately after.
void ensureMuxed() {
    if (busMuxed) return;
    for (auto &b : buses) {
        b.sda.reg.write(4, 0);
        b.scl.reg.write(4, 0);
        line(b.sda, true);
        line(b.scl, true);
    }
    busMuxed = true;
    delayUs(nullptr, 12);
}
void finishBurst() {
    if (!busMuxed) return;
    for (auto &b : buses) {
        b.sda.reg.write(4, b.sda.io & 2u);
        b.sda.reg.write(0, b.sda.ctl);
        b.scl.reg.write(4, b.scl.io & 2u);
        b.scl.reg.write(0, b.scl.ctl);
    }
    busMuxed = false;
}
bool read(unsigned n, unsigned reg, unsigned &value) {
    ensureMuxed();
    uint8_t cmd=reg, bytes[2]={};
    if(buses[n/3].io.writeRead(0x34+n%3,&cmd,1,bytes,2)!=sm8750i2c::I2c::ok) return false;
    value=(unsigned(bytes[0])<<8)|bytes[1]; return true;
}
bool write(unsigned n,unsigned reg,unsigned value) {
    ensureMuxed();
    uint8_t bytes[3]={uint8_t(reg),uint8_t(value>>8),uint8_t(value)};
    return buses[n/3].io.write(0x34+n%3,bytes,3)==sm8750i2c::I2c::ok;
}
bool update(unsigned n,unsigned reg,unsigned keep,unsigned value) {
    unsigned cur=0;
    return read(n,reg,cur) && write(n,reg,(cur&keep)|value);
}
int signed10(unsigned v) { return (v & 0x1ff) - int(v & 0x200); }
bool preset(unsigned n) {
    unsigned dbg=0;
    for(auto entry:profile[erhai_amp_channels[n]]) {
        unsigned value=entry.value;
        switch(entry.reg) {
        case AW88261_VSNTM1_REG: continue;
        case AW88261_SYSCTRL_REG: value|=0x4103; break;
        case AW88261_I2SCTRL3_REG: value &= AW88261_I2STXEN_MASK; break;
        case AW88261_DBGCTRL_REG: dbg=value; break;
        }
        if(!write(n,entry.reg,value)) return false;
    }
    unsigned hi,lo,vhi,vlo;
    if (!read(n,AW88261_EFRH4_REG,hi)||!read(n,AW88261_EFRL4_REG,lo)||
        !read(n,AW88261_EFRH3_REG,vhi)||!read(n,AW88261_EFRL3_REG,vlo)) return false;
    force[n] = (((dbg&AW88261_OR_VALUE) ? (vhi|vlo) : (vhi&vlo)) & ~AW88261_TEMH_MASK)==0;
    const int i=1000+signed10(hi&lo), v=1000+signed10(vhi&vlo);
    return write(n,AW88261_VSNTM1_REG,8192*i/v);
}
bool configureTdm(unsigned n) {
    const unsigned ch=erhai_amp_channels[n];
    return update(n,AW88261_I2SCTRL2_REG,AW88261_SLOT_NUM_MASK & AW88261_I2S_TX_SLOTVLD_MASK &
            AW88261_I2S_RXL_SLOTVLD_MASK & AW88261_I2S_RXR_SLOTVLD_MASK,
            AW88261_SLOT_NUM_TDM8S_VALUE | ch<<AW88261_I2S_TX_SLOTVLD_START_BIT |
            ch<<AW88261_I2S_RXL_SLOTVLD_START_BIT | ch<<AW88261_I2S_RXR_SLOTVLD_START_BIT) &&
        update(n,AW88261_PLLCTRL1_REG,AW88261_CCO_MUX_MASK,AW88261_CCO_MUX_BYPASS_VALUE) &&
        update(n,AW88261_I2SCTRL1_REG,AW88261_I2SSR_MASK & AW88261_I2SBCK_MASK & AW88261_I2SFS_MASK & AW88261_I2SMD_MASK,
            AW88261_I2SSR_48KHZ_VALUE|AW88261_I2SBCK_64FS_VALUE|AW88261_I2SFS_32_BITS_VALUE|AW88261_I2SMD_MSB_JUSTIFIED_VALUE) &&
        update(n,AW88261_SYSCTRL_REG,AW88261_BCKINV_MASK,AW88261_BCKINV_INVERTED_VALUE);
}
bool boost(unsigned n) {
    if (!force[n]) return true;
    return update(n,AW88261_BSTCTRL3_REG,AW88261_FORCE_PWM_MASK,AW88261_FORCE_PWM_FORCEMINUS_PWM_VALUE) &&
        update(n,AW88261_BSTCTRL5_REG,AW88261_BST_OS_WIDTH_MASK,AW88261_BST_OS_WIDTH_50NS_VALUE) &&
        update(n,AW88261_BSTCTRL6_REG,AW88261_BST_LOOPR_MASK,AW88261_BST_LOOPR_340K_VALUE) &&
        update(n,AW88261_BSTCTRL7_REG,AW88261_RSQN_DLY_MASK,AW88261_RSQN_DLY_35NS_VALUE) &&
        update(n,AW88261_BSTCTRL8_REG,AW88261_BURST_SSMODE_MASK,AW88261_BURST_SSMODE_FAST_VALUE) &&
        update(n,AW88261_BSTCTRL9_REG,AW88261_BST_BURST_MASK,AW88261_BST_BURST_30MA_VALUE);
}
// Checked only while starting, as Linux does.
bool status(unsigned n) {
    unsigned value=0;
    for(unsigned i=0; i<10; ++i) {
        if(!read(n,AW88261_SYSST_REG,value)) return false;
        if(aw88261_sysst_ready(value)) return true;
        IOSleep(2);   // aw88261_dev_check_sysst: 10 reads 2 ms apart
    }
    IOLog("ErhaiAudio: amp %u SYSST %#x\n",erhai_amp_channels[n],value);
    return false;
}
}
bool tdmPins(bool enable) {
    if(!enable) { for(auto &pin:tdm) restore(pin); return true; }
    for(unsigned i=0; i<4; ++i) {
        Pin &pin=tdm[i];
        if(!mapPin(pin,erhai_tdm_pins[i])) { tdmPins(false); return false; }
        unsigned cfg=(pin.ctl&~0x3ffu)|(2u<<6)|(1u<<2)|(i==3?1u:0u);
        pin.reg.write(0,cfg);
        if(pin.reg.read(0)!=cfg) { tdmPins(false); return false; }
    }
    return true;
}
bool ampsProbe() {
    identified=0;
    bool programmed=false;
    for(unsigned i=0;i<2;++i) {
        auto &b=buses[i];
        if(!mapPin(b.sda,erhai_i2c_pins[2*i])||!mapPin(b.scl,erhai_i2c_pins[2*i+1])) goto failed;
        b.io.configure({&b,[](void *p,bool h){line(static_cast<Bus*>(p)->sda,h);},
            [](void *p,bool h){line(static_cast<Bus*>(p)->scl,h);},
            [](void *p){return bool(static_cast<Bus*>(p)->sda.reg.read(4)&1);},
            [](void *p){return bool(static_cast<Bus*>(p)->scl.reg.read(4)&1);},
            delayUs},3,2000);
    }
    for(unsigned n=0;n<6;++n) {
        unsigned id=0;
        if(!read(n,AW88261_ID_REG,id)||id!=0x2113) {
            IOLog("ErhaiAudio: amp probe bus %u address %#x id %#x\n",n/3,0x34+n%3,id); goto failed;
        }
        ++identified;
    }
    programmed=true;
    for(unsigned n=0;n<6;++n) {
        if(!write(n,AW88261_ID_REG,AW88261_SOFT_RESET_VALUE)) goto failed;
        IOSleep(2);
        if(!preset(n)) goto failed;
    }
    finishBurst();
    IOLog("ErhaiAudio: all six AW88261 identified, Music profile loaded, I2C hub pins restored\n");
    return true;
failed:
    if(programmed) ampsOff(nullptr);
    finishBurst();
    for(auto &b:buses) { restore(b.sda); restore(b.scl); }
    identified=0;
    return false;
}
int ampsOff(void *) {
    bool ok=true;
    for(unsigned n=0;n<identified;++n) {
        bool muted=update(n,AW88261_SYSCTRL_REG,~0x4100u,0x4100);
        bool feedback=update(n,AW88261_I2SCTRL3_REG,AW88261_I2STXEN_MASK,0);
        IOSleep(1);
        bool off=update(n,AW88261_SYSCTRL_REG,~3u,3);
        ok=ok && muted && feedback && off;
    }
    finishBurst();
    return ok?0:-1;
}
int ampsOn(void *) {
    if(identified!=6) return -1;
    for(unsigned n=0;n<identified;++n) {
        if(!update(n,AW88261_SYSCTRL_REG,~1u,0)) goto failure;
        IOSleep(2);
        if(!configureTdm(n)||!status(n)||!update(n,AW88261_SYSCTRL_REG,~2u,0)) goto failure;
        IOSleep(1);
        if(!status(n)||!boost(n)||!update(n,AW88261_I2SCTRL3_REG,AW88261_I2STXEN_MASK,AW88261_I2STXEN_ENABLE_VALUE)) goto failure;
    }
    for(unsigned n=0;n<identified;++n) if(!update(n,AW88261_SYSCTRL_REG,~0x4100u,0)) goto failure;
    finishBurst();
    return 0;
failure:
    ampsOff(nullptr); return -1;
}
}
