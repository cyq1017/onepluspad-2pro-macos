// SPDX-License-Identifier: GPL-2.0-only
#include "SmartSens.h"
#include "ErhaiCameraIsp.h"
#include "CameraLease.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
using namespace erhaicamera;
// Board fixtures: sm8750-erhai.dts, erhai-v0.12.2. Production consumes DT properties.
constexpr BoardSensor rear{0x36,1,24000000,4,600000000,4,115,116,0,0x88c};
constexpr BoardSensor front{0x10,4,24000000,5,368000000,4,4,5,7,0};
struct Model {
    Sensor sensor;
    std::vector<std::string> events;
    std::map<unsigned, unsigned> regs;
    unsigned operations=0, failAt=0, elapsed=0, resetAt=0;
    bool released=false, clock=false, rails[8]={};
    bool op() { return ++operations != failAt; }
    bool vote(Rail r, bool on) {
        assert(!shared(r) || on);
        events.push_back(std::string(on ? "+" : "-")+std::to_string(unsigned(r)));
        rails[unsigned(r)]=on;
        return op();
    }
    bool reset(const BoardSensor &b, bool high) {
        assert(sensor==Sensor::rear ? b.resetPpid==0x88c : b.reset==7 && b.resetPpid==0);
        assert(!high || clock);
        released=high; resetAt=elapsed; events.push_back(high ? "release" : "assert"); return op();
    }
    bool mclk(unsigned n, unsigned hz, bool on) {
        assert(n==(sensor==Sensor::rear ? 1u : 4u) && hz==24000000);
        clock=on; events.push_back(on ? "clock+" : "clock-"); return op();
    }
    void delay(unsigned us) { elapsed+=us; }
    bool read(unsigned address, unsigned reg, unsigned bytes, uint32_t &value) {
        assert(address==(sensor==Sensor::rear ? 0x36u : 0x10u));
        assert(reg==0x3107 && bytes==2 && released && clock && elapsed-resetAt>=12000);
        assert(rails[0] && rails[sensor==Sensor::rear ? 1 : 2] && rails[3]);
        value=chipId(sensor); events.push_back("id"); return op();
    }
    bool write(unsigned address, unsigned reg, unsigned bytes, unsigned value) {
        assert(address==(sensor==Sensor::rear ? 0x36u : 0x10u));
        assert(clock && released);
        if (!op()) return false;
        for (unsigned i=0;i<bytes;++i) regs[reg+i]=(value >> ((bytes-1-i)*8))&255;
        return true;
    }
};
void sensorTests(Sensor sensor, const BoardSensor &board) {
    Model m{sensor, {}, {}}; SmartSens<Model> s(m, board, sensor);
    assert(s.powerOn() && s.identify());
    assert(!s.start());
    const std::vector<std::string> start={sensor==Sensor::rear ? "+5" : "+6","+7","assert","+0",sensor==Sensor::rear ? "+1" : "+2","+3","clock+","release","id"};
    assert(m.events==start);
    for (bool bin : {false,true}) {
        assert(s.configure(bin)); auto expected=mode(sensor,bin);
        assert(((m.regs[0x3208]<<8)|m.regs[0x3209])==expected.width);
        assert(((m.regs[0x320a]<<8)|m.regs[0x320b])==expected.height);
        assert(((m.regs[0x320e]<<8)|m.regs[0x320f])==expected.vts);
    }
    assert(s.controls(1000,16384)); assert(m.regs[sensor==Sensor::rear ? 0x3e09 : 0x3e08]==15 && m.regs[0x3e07]==128);
    assert(((m.regs[0x3e00]<<16)|(m.regs[0x3e01]<<8)|m.regs[0x3e02])==32000);
    assert(s.start() && m.regs[0x0100]==1);
    for (auto rail : {Rail::phyRear,Rail::phyFront,Rail::phyPll}) {
        assert(s.vote(rail,true)); auto before=m.operations;
        assert(s.vote(rail,false) && m.operations==before && m.rails[unsigned(rail)]);
    }
    assert(s.powerOff());
    assert(m.regs[0x0100]==0 && !m.clock && !m.released);
    assert(m.events[m.events.size()-3]=="-3");
    assert(m.events[m.events.size()-2]==(sensor==Sensor::rear ? "-1" : "-2"));
    assert(m.events.back()=="-0");
    for (unsigned fault=1;fault<=9;++fault) {
        Model broken{sensor, {}, {}}; broken.failAt=fault;
        SmartSens<Model> attempt(broken,board,sensor);
        assert(!attempt.powerOn() || !attempt.identify());
        assert(!broken.clock && !broken.released);
        for (unsigned i=0;i<5;++i) assert(!broken.rails[i]);
    }
    // After a failed stream-off followed by hardware reset, powerOff() must not write 0x0100 while held in reset.
    Model resetAfterFail{sensor, {}, {}};
    SmartSens<Model> stopped(resetAfterFail, board, sensor);
    assert(stopped.powerOn() && stopped.identify() && stopped.configure() && stopped.start());
    resetAfterFail.failAt = resetAfterFail.operations + 1;
    assert(!stopped.stop());
    assert(resetAfterFail.reset(board, false));
    stopped.resetAsserted();
    resetAfterFail.failAt = 0;
    assert(stopped.powerOff());
    assert(!resetAfterFail.clock && !resetAfterFail.released);
    for (unsigned i=0;i<5;++i) assert(!resetAfterFail.rails[i]);
}
void ispTests() {
    // Verify canonical Bayer phase/channel/red-offset consistency across all 4 orders.
    static const int expectedOrder[4][4] = {{0, 1, 1, 2}, {1, 0, 2, 1}, {1, 2, 0, 1}, {2, 1, 1, 0}};
    for (uint32_t phase = 0; phase < 4; ++phase) {
        uint32_t rRow = 9, rCol = 9;
        sm8750BayerRedOffset(phase, &rRow, &rCol);
        assert(sm8750BayerPhase(phase, rRow, rCol) == 0u);
        assert(sm8750BayerChannel(phase, rRow, rCol) == 0);
        for (uint32_t y = 0; y < 2; ++y)
            for (uint32_t x = 0; x < 2; ++x)
                assert(sm8750BayerChannel(phase, y, x) == expectedOrder[phase][y * 2 + x]);
    }
    constexpr uint32_t w=32,h=16,stride=w/4*5,ow=w/2,oh=h/2;
    uint8_t raw[h*stride]={},bgra[ow*oh*4]; uint16_t lin[w*h];
    for (unsigned phase=0;phase<4;++phase) {
        for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
            unsigned channel=sm8750BayerChannel(phase,y%2,x%2);
            unsigned base=(x<w/2 ? 160u : 320u);
            unsigned value=64u+(channel==1 ? base*3u/2u : base);
            auto *g=raw+y*stride+x/4*5;
            g[x%4]=value>>2; g[4]=uint8_t((g[4]&~(3u<<(2*(x%4))))|((value&3)<<(2*(x%4))));
        }
        ErhaiIspAwbState awb{};
        assert(erhaiIspRenderEx(raw,sizeof raw,w,h,stride,phase,64,1,lin,w*h,&awb,1.0f,nullptr,
                                0,bgra,ow*4,nullptr,0,ow,oh)==0);
        for (size_t i=0;i<size_t(ow)*oh;++i) assert(bgra[4*i+3]==255 && bgra[4*i]>0);
        // Rotated 180 degrees: right bright half lands on output left; left dim half lands on output right.
        const uint8_t *left = bgra + ((size_t)(oh/2)*ow + ow/4)*4;
        const uint8_t *right = bgra + ((size_t)(oh/2)*ow + ow*3/4)*4;
        assert(left[1] > right[1] + 20);
        assert(awb.gainR > 1.3f && awb.gainB > 1.3f);
        assert(std::abs(int(left[0]) - int(left[1])) < 24 && std::abs(int(left[1]) - int(left[2])) < 24);
        // Wrong Bayer phase (1-bit horizontal or vertical shift) misreads G as R/B and inverts AWB gains.
        for (unsigned flip : {1u, 2u}) {
            ErhaiIspAwbState wrongAwb{};
            assert(erhaiIspRenderEx(raw,sizeof raw,w,h,stride,phase^flip,64,1,lin,w*h,&wrongAwb,1.0f,nullptr,
                                    0,bgra,ow*4,nullptr,0,ow,oh)==0);
            assert(wrongAwb.gainR < 0.85f && wrongAwb.gainB < 0.85f);
        }
    }
}
// The sensors' colour filter is BGGR (CameraLease.h). A red patch and a blue patch read through
// that filter must stay red and blue under the order the kext reports, and swap under RGGB.
static void colourTests() {
    constexpr uint32_t w=32,h=16,stride=w/4*5,ow=w/2,oh=h/2;
    static_assert(sm8750camera::kSensorBayer==kSm8750CameraBGGR);
    uint8_t raw[h*stride]={},bgra[ow*oh*4]; uint16_t lin[w*h];
    for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
        const unsigned channel=sm8750BayerChannel(kSm8750CameraBGGR,y%2,x%2);   // the physical filter
        static const unsigned red[3]={600,150,120}, blue[3]={120,170,600};
        const unsigned value=64+(x<w/2 ? red : blue)[channel];
        auto *g=raw+y*stride+x/4*5;
        g[x%4]=value>>2; g[4]=uint8_t((g[4]&~(3u<<(2*(x%4))))|((value&3)<<(2*(x%4))));
    }
    const uint8_t *left = bgra + ((size_t)(oh/2)*ow + ow/4)*4;
    const uint8_t *right = bgra + ((size_t)(oh/2)*ow + ow*3/4)*4;
    ErhaiIspAwbState awb{};
    assert(erhaiIspRenderEx(raw,sizeof raw,w,h,stride,sm8750camera::kSensorBayer,64,1,lin,w*h,&awb,1.0f,nullptr,
                            0,bgra,ow*4,nullptr,0,ow,oh)==0);
    // Rotated 180 degrees into BGRA: raw right (blue) is on left (B > R), raw left (red) is on right (R > B).
    assert(left[0] > left[2] + 40 && right[2] > right[0] + 40);
    awb = {};
    assert(erhaiIspRenderEx(raw,sizeof raw,w,h,stride,kSm8750CameraRGGB,64,1,lin,w*h,&awb,1.0f,nullptr,
                            0,bgra,ow*4,nullptr,0,ow,oh)==0);
    // Under RGGB the channels swap: left becomes red (R > B), right becomes blue (B > R).
    assert(left[2] > left[0] + 40 && right[0] > right[2] + 40);
}
static void srgbAndDeterminismTests() {
    assert(sm8750SrgbOetf(NAN) == 0.f && sm8750SrgbOetf(-1.f) == 0.f && sm8750SrgbOetf(0.f) == 0.f);
    assert(sm8750SrgbOetf(1.f) == 1.f && sm8750SrgbOetf(2.f) == 1.f && sm8750SrgbOetf(INFINITY) == 1.f);
    assert(sm8750SrgbOetf(0.5f) > 0.72f && sm8750SrgbOetf(0.5f) < 0.75f);
    // Ramp frame through erhaiIspRenderEx must be deterministic across repeated runs.
    const uint32_t w = 2104, h = 1560, stride = ((w / 4 * 5) + 15) & ~15u, ow = w / 2, oh = h / 2;
    std::vector<uint8_t> raw(size_t(stride) * h);
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t g = 0; g < w / 4; ++g) {
            uint8_t *q = raw.data() + size_t(y) * stride + g * 5;
            q[4] = 0;
            for (uint32_t k = 0; k < 4; ++k) {
                const uint32_t v = ((g * 4 + k) * 1024u / w + y) & 1023u;
                q[k] = uint8_t(v >> 2);
                q[4] |= uint8_t((v & 3u) << (2 * k));
            }
        }
    std::vector<uint16_t> lin(size_t(w) * h);
    std::vector<uint8_t> bgra1(size_t(ow) * oh * 4u), bgra2(size_t(ow) * oh * 4u);
    ErhaiIspAwbState st{}, again{};
    assert(erhaiIspRenderEx(raw.data(), raw.size(), w, h, stride, sm8750camera::kSensorBayer, 64, 1,
                            lin.data(), lin.size(), &st, 1.0f, nullptr, 0, bgra1.data(), size_t(ow) * 4u,
                            nullptr, 0, ow, oh) == 0);
    assert(erhaiIspRenderEx(raw.data(), raw.size(), w, h, stride, sm8750camera::kSensorBayer, 64, 1,
                            lin.data(), lin.size(), &again, 1.0f, nullptr, 0, bgra2.data(), size_t(ow) * 4u,
                            nullptr, 0, ow, oh) == 0);
    assert(!std::memcmp(&st, &again, sizeof st) && bgra1 == bgra2);
}
int main() {
    assert(phyTimerRcg(4)==0x10084 && phyTimerBranch(4)==0x1009c && phyBranch(4)==0x100a0);
    assert(phyTimerRcg(5)==0x100a4 && phyTimerBranch(5)==0x100bc && phyBranch(5)==0x100c0);
    sensorTests(Sensor::rear,rear); sensorTests(Sensor::front,front); ispTests(); colourTests(); srgbAndDeterminismTests();
    puts("camera_sensor_host: sensor sequencing, failure cleanup, shared rails, tables, controls, ISP and colour order passed");
}
