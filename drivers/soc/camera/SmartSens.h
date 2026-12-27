// SPDX-License-Identifier: GPL-2.0-only
// Hardware reference: yzddmr6/linux-sm8750 at 658c139dd9f3f51acd019545febb65f7a7956be2,
// drivers/media/i2c/sc1300cs.c and sc820cs.c. Register tables retain their provenance.
// Gain encoding reference: Copyright (C) 2015, 2018 MediaTek Inc.
// Origin: https://github.com/oppo-source/android_kernel_oppo_mt6835
// commit 9c93b939b3198a82775bbe3fb74f6e647b533825 (GPL-2.0).
#pragma once
#include "SmartSensTables.h"
#include <stddef.h>
namespace erhaicamera {
enum class Sensor { rear, front };
enum class Rail { dovdd, rearDvdd, frontDvdd, avdd, vaf, phyRear, phyFront, phyPll };
constexpr bool shared(Rail r) { return r == Rail::phyRear || r == Rail::phyFront || r == Rail::phyPll; }
// The adapter resolves these board properties from its device-tree node.
struct BoardSensor {
    unsigned address, mclk, mclkHz, phy, linkHz, lanes;
    unsigned sda, scl, reset, resetPpid;
};
struct Mode { unsigned width, height, hts, vts, pixelRate; };
constexpr Mode mode(Sensor s, bool bin) {
    return s == Sensor::rear ? Mode{bin ? 2104u : 4160u, bin ? 1560u : 3120u, 1250, 3200, 480000000}
                            : Mode{bin ? 1632u : 3264u, bin ? 1224u : 2448u, 1760, 2500, 264000000};
}
constexpr unsigned chipId(Sensor s) { return s == Sensor::rear ? 0xc658 : 0xd154; }
constexpr unsigned phyTimerRcg(unsigned phy) { return 0x10004 + 0x20 * phy; }
constexpr unsigned phyTimerBranch(unsigned phy) { return phyTimerRcg(phy) + 0x18; }
constexpr unsigned phyBranch(unsigned phy) { return phyTimerRcg(phy) + 0x1c; }
// One owner serializes both sensors, including shared sensor supplies. The Ops
// adapter must hold the service's sequence lock for this object's entire life.
// A failed vote is considered acquired: cleanup still withdraws our own vote.
template<class Ops> class SmartSens {
    Ops &io;
    const BoardSensor &board;
    Sensor sensor;
    unsigned rails = 0;
    bool clock = false, resetOwned = false, powered = false, streaming = false, configured = false;
    Rail rail(unsigned n) const {
        return n == 0 ? Rail::dovdd : n == 1 ? (sensor == Sensor::rear ? Rail::rearDvdd : Rail::frontDvdd) : Rail::avdd;
    }
    template<size_t N> bool table(const Register (&entries)[N]) {
        for (const auto &r : entries) if (!io.write(board.address, r.address, 1, r.value)) return false;
        return true;
    }
public:
    SmartSens(Ops &ops, const BoardSensor &b, Sensor s): io(ops), board(b), sensor(s) {}
    bool vote(Rail r, bool on) { return shared(r) && !on ? true : io.vote(r, on); }
    // Supplies and clock, reset held; identify() once the bus is up.
    bool powerOn() {
        if (powered || rails || clock || resetOwned) return false;
        if (!vote(sensor == Sensor::rear ? Rail::phyRear : Rail::phyFront, true) || !vote(Rail::phyPll, true)) return false;
        resetOwned = true;
        if (!io.reset(board, false)) { powerOff(); return false; }
        for (unsigned i = 0; i != 3; ++i) {
            ++rails;
            if (!vote(rail(i), true)) { powerOff(); return false; }
            io.delay(1500);
        }
        clock = true;
        if (!io.mclk(board.mclk, board.mclkHz, true)) { powerOff(); return false; }
        io.delay(1500);
        return true;
    }
    bool identify() {
        if (!clock || powered) return false;
        if (!io.reset(board, true)) { powerOff(); return false; }
        io.delay(12000);
        uint32_t id = 0;
        if (!io.read(board.address, 0x3107, 2, id) || id != chipId(sensor)) { powerOff(); return false; }
        powered = true;
        return true;
    }
    bool controls(unsigned exposure, unsigned gain) {
        const Mode m = mode(sensor, true);
        const unsigned margin = sensor == Sensor::rear ? 5 : 4;
        if (!powered || exposure < (sensor == Sensor::rear ? 4u : 2u) || exposure > m.vts - margin ||
            (sensor == Sensor::rear && (exposure & 1)) || gain < 1024 || gain > 16384) return false;
        unsigned stage = 0;
        while (stage < 4 && gain >= (2048u << stage)) ++stage;
        constexpr unsigned coarse[] = {0, 8, 9, 11, 15};
        return io.write(board.address, 0x3e00, 3, exposure << 5) &&
               io.write(board.address, sensor == Sensor::rear ? 0x3e09u : 0x3e08u, 1, coarse[stage]) &&
               io.write(board.address, 0x3e07, 1, (gain >> stage) >> 3);
    }
    // Native BGGR output (CameraLease.h kSensorBayer); user-space ISP rotates the finished image by 180 degrees.
    bool configure(bool bin = true) {
        if (!powered || streaming) return false;
        configured = false;
        if (!io.write(board.address, 0x0103, 1, 1)) return false;
        io.delay(11000);
        bool ok = sensor == Sensor::rear ? table(sc1300cs_mode) : table(sc820cs_mode);
        if (ok && bin) ok = sensor == Sensor::rear ? table(sc1300cs_binning) : table(sc820cs_binning);
        const Mode m = mode(sensor, bin);
        configured = ok && io.write(board.address, 0x320c, 2, m.hts) && io.write(board.address, 0x320e, 2, m.vts) &&
               io.write(board.address, 0x3221, 1, 0) && controls(1000, 1024);
        return configured;
    }
    bool start() {
        if (!powered || !configured || streaming) return false;
        streaming = true;
        return io.write(board.address, 0x0100, 1, 1);
    }
    bool stop() {
        if (!streaming) return true;
        if (!io.write(board.address, 0x0100, 1, 0)) return false;
        streaming = false;
        return true;
    }
    void resetAsserted() { streaming = configured = false; }
    bool powerOff() {
        bool ok = true;
        if (streaming) { ok = io.write(board.address, 0x0100, 1, 0); streaming = false; }
        if (clock) { ok = io.mclk(board.mclk, board.mclkHz, false) && ok; clock = false; io.delay(5500); }
        if (resetOwned) { ok = io.reset(board, false) && ok; resetOwned = false; io.delay(1500); }
        while (rails) { ok = vote(rail(--rails), false) && ok; io.delay(1500); }
        powered = configured = false;
        return ok;
    }
};
}
