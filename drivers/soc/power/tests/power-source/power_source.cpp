// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for PowerSource.cpp property publication and stale reset.
#include "../../PowerSource.cpp"
#include <assert.h>
#include <stdio.h>

using namespace erhaipower;

static PbmState makeBattery(int32_t vbatUv, int32_t currentUa, bool online) {
    PbmState b = {};
    auto set = [&](int field, int32_t val) {
        b.value[field] = val;
        b.valid |= pagani_bm_bit(field);
    };
    set(PbmStatus, currentUa < 0 ? 1 : 2);
    set(PbmPresent, 1);
    set(PbmCapacity, 8200);
    set(PbmVoltage, vbatUv);
    set(PbmCurrent, currentUa);
    set(PbmTemperature, 3120);
    set(PbmChargeCounter, 9840000);
    set(PbmDesign, 12140000);
    set(PbmFull, 12000000);
    set(PbmUsbOnline, online ? 1 : 0);
    set(PbmUsbVoltage, 5000000);
    set(PbmUsbCurrent, 1500000);
    set(PbmUsbAdapter, 17);
    set(PbmUsbCurrentMax, 2000000);
    set(PbmUsbInputLimit, 1500000);
    return b;
}

static const OSNumber *chargerReason() {
    auto *data = dynamic_cast<const OSDictionary *>(erhaipower::published->psProperty("ChargerData"));
    return data ? dynamic_cast<const OSNumber *>(data->getObject("NotChargingReason")) : nullptr;
}

static void checkReason(uint64_t expected) {
    const OSNumber *nested = chargerReason();
    assert(nested && nested->bits() == 64 && nested->value() == expected);
}

int main() {
    IOService owner;
    Sm8750ChargeContract contract = {};
    ChargeView view;
    view.modelKnown = true;
    view.online = true;
    view.enabled = true;
    view.limitHeld = true;
    PbmState battery = makeBattery(4000000, -1500000, true);

    assert(publish(&owner, battery, contract, view, 10000));
    assert(published && published->isCharging() == false);
    const OSBoolean *full = dynamic_cast<const OSBoolean *>(published->psProperty("FullyCharged"));
    assert(full && full->getValue() == false);
    checkReason(0x01000000u);

    view.limitHeld = false;
    assert(publish(&owner, battery, contract, view, 10000));
    assert(published->isCharging() == true);
    checkReason(0);

    view.limitHeld = true;
    assert(publish(&owner, battery, contract, view, 10000));
    checkReason(0x01000000u);
    invalidate();
    const OSBoolean *valid = dynamic_cast<const OSBoolean *>(published->psProperty("TelemetryValid"));
    assert(valid && valid->getValue() == false);
    checkReason(0);

    PbmState offline = makeBattery(4000000, 1500000, false);
    view.online = false;
    view.limitHeld = true;
    assert(publish(&owner, offline, contract, view, 10000));
    assert(published->isCharging() == false);
    checkReason(0);

    // Readings go out once a second, what the system acts on at once.
    const unsigned before = published->statusUpdates;
    offline.value[PbmVoltage] -= 10000;
    assert(publish(&owner, offline, contract, view, 10250) && published->statusUpdates == before);
    offline.value[PbmCapacity] -= 100;
    assert(publish(&owner, offline, contract, view, 10500) && published->statusUpdates == before + 1);
    assert(publish(&owner, offline, contract, view, 11499) && published->statusUpdates == before + 1);
    assert(publish(&owner, offline, contract, view, 11500) && published->statusUpdates == before + 2);
    view.online = true;
    assert(publish(&owner, battery, contract, view, 11600) && published->statusUpdates == before + 3);

    // Weak 5 V burst (~40 Hz, issue #618): oscillating voltage/current readings emit once per second.
    view.limitHeld = false;
    PbmState weak = makeBattery(4000000, -1500000, true);
    assert(publish(&owner, weak, contract, view, 20000));
    const unsigned burstBase = published->statusUpdates;
    for (uint64_t dt = 25; dt < 1000; dt += 25) {
        weak.value[PbmUsbVoltage] = (dt % 50 == 0) ? 4971000 : 4260000;
        weak.value[PbmUsbCurrent] = (dt % 50 == 0) ? 397000 : 0;
        weak.value[PbmVoltage] = (dt % 50 == 0) ? 4000000 : 3990000;
        assert(publish(&owner, weak, contract, view, 20000 + dt));
        assert(published->statusUpdates == burstBase);
    }
    weak.value[PbmUsbVoltage] = 4260000;
    assert(publish(&owner, weak, contract, view, 20999) && published->statusUpdates == burstBase);
    assert(publish(&owner, weak, contract, view, 21000) && published->statusUpdates == burstBase + 1);
    for (uint64_t dt = 25; dt < 1000; dt += 25) {
        weak.value[PbmUsbVoltage] = (dt % 50 == 0) ? 4971000 : 4260000;
        weak.value[PbmUsbCurrent] = (dt % 50 == 0) ? 397000 : 0;
        weak.value[PbmVoltage] = (dt % 50 == 0) ? 4000000 : 3990000;
        assert(publish(&owner, weak, contract, view, 21000 + dt));
        assert(published->statusUpdates == burstBase + 1);
    }
    assert(publish(&owner, weak, contract, view, 22000) && published->statusUpdates == burstBase + 2);

    // Charging state flips announce immediately even with online and percent unchanged.
    const unsigned chgBase = published->statusUpdates;
    view.limitHeld = true;
    assert(publish(&owner, weak, contract, view, 22100) && published->isCharging() == false);
    assert(published->statusUpdates == chgBase + 1);
    view.limitHeld = false;
    assert(publish(&owner, weak, contract, view, 22200) && published->isCharging() == true);
    assert(published->statusUpdates == chgBase + 2);
    weak.value[PbmStatus] = 2;
    weak.value[PbmCurrent] = 1500000;
    assert(publish(&owner, weak, contract, view, 22300) && published->isCharging() == false);
    assert(published->statusUpdates == chgBase + 3);

    // External power transitions announce immediately with percent and charging unchanged.
    assert(publish(&owner, weak, contract, view, 24000));
    const unsigned extBase = published->statusUpdates;
    view.online = false;
    weak.value[PbmUsbOnline] = 0;
    assert(publish(&owner, weak, contract, view, 24100) && published->statusUpdates == extBase + 1);
    view.online = true;
    weak.value[PbmUsbOnline] = 1;
    assert(publish(&owner, weak, contract, view, 24200) && published->statusUpdates == extBase + 2);

    // Low-battery reserve settling on a weak source flips external and warn within 1 ms (percent unchanged).
    view.online = false;
    weak.value[PbmUsbOnline] = 0;
    assert(publish(&owner, weak, contract, view, 29000));
    view.online = true;
    PbmState low = makeBattery(3700000, 1500000, true);
    low.value[PbmCapacity] = 1000;
    low.value[PbmChargeCounter] = 1200000;
    assert(publish(&owner, low, contract, view, 30000));
    assert(publish(&owner, low, contract, view, 59999));
    const unsigned warnBase = published->statusUpdates;
    assert(publish(&owner, low, contract, view, 60000) && published->statusUpdates == warnBase + 1);

    // Critical-battery drop offline and weak-source settling announce immediately.
    view.online = false;
    low.value[PbmUsbOnline] = 0;
    low.value[PbmCapacity] = 300;
    low.value[PbmChargeCounter] = 360000;
    assert(publish(&owner, low, contract, view, 61000));
    const unsigned critBase = published->statusUpdates;
    low.value[PbmCapacity] = 200;
    low.value[PbmChargeCounter] = 240000;
    assert(publish(&owner, low, contract, view, 61100) && published->statusUpdates == critBase + 1);

    view.online = true;
    low.value[PbmUsbOnline] = 1;
    assert(publish(&owner, low, contract, view, 70000));
    assert(publish(&owner, low, contract, view, 99999));
    const unsigned weakCritBase = published->statusUpdates;
    assert(publish(&owner, low, contract, view, 100000) && published->statusUpdates == weakCritBase + 1);
    // Clearing draining at 2% with r.drawn latched flips only r.critical (true -> false).
    low.value[PbmCurrent] = 0;
    assert(publish(&owner, low, contract, view, 100100) && published->statusUpdates == weakCritBase + 2);

    // invalidate() resets the 1 s gate so both stale and immediate recovery announce.
    view.online = false;
    low.value[PbmUsbOnline] = 0;
    low.value[PbmCapacity] = 8200;
    low.value[PbmChargeCounter] = 9840000;
    assert(publish(&owner, low, contract, view, 101000));
    const unsigned staleBase = published->statusUpdates;
    invalidate();
    valid = dynamic_cast<const OSBoolean *>(published->psProperty("TelemetryValid"));
    assert(valid && valid->getValue() == false && published->statusUpdates == staleBase + 1);
    assert(publish(&owner, low, contract, view, 101200));
    valid = dynamic_cast<const OSBoolean *>(published->psProperty("TelemetryValid"));
    assert(valid && valid->getValue() == true && published->statusUpdates == staleBase + 2);

    // invalidate() must clear reserve settle latch so a negotiating charger gets a fresh 30 s window.
    view.online = true;
    low.value[PbmUsbOnline] = 1;
    low.value[PbmStatus] = 1;
    low.value[PbmCurrent] = 1500000;
    low.value[PbmCapacity] = 200;
    low.value[PbmChargeCounter] = 240000;
    assert(publish(&owner, low, contract, view, 110000));
    assert(published->externalConnected() && !published->atCriticalLevel());
    assert(publish(&owner, low, contract, view, 140000));
    assert(!published->externalConnected() && published->atCriticalLevel());
    const unsigned emergBefore = getPMRootDomain()->emergencies;
    invalidate();
    assert(publish(&owner, low, contract, view, 140100));
    assert(published->externalConnected() && !published->atCriticalLevel());
    assert(getPMRootDomain()->emergencies == emergBefore);
    assert(publish(&owner, low, contract, view, 170099));
    assert(published->externalConnected() && !published->atCriticalLevel());
    assert(publish(&owner, low, contract, view, 170100));
    assert(!published->externalConnected() && published->atCriticalLevel());
    assert(getPMRootDomain()->emergencies == emergBefore + 1);

    // wake() must likewise clear reserve settle latch while keeping offline <= 2% immediately critical.
    const unsigned wakeBase = published->statusUpdates;
    erhaipower::wake();
    assert(publish(&owner, low, contract, view, 170200));
    assert(published->externalConnected() && !published->atCriticalLevel());
    assert(published->statusUpdates == wakeBase + 1);
    assert(getPMRootDomain()->emergencies == emergBefore + 1);
    assert(publish(&owner, low, contract, view, 200199));
    assert(published->externalConnected() && !published->atCriticalLevel());
    assert(publish(&owner, low, contract, view, 200200));
    assert(!published->externalConnected() && published->atCriticalLevel());
    assert(getPMRootDomain()->emergencies == emergBefore + 2);
    erhaipower::wake();
    view.online = false;
    low.value[PbmUsbOnline] = 0;
    assert(publish(&owner, low, contract, view, 200300));
    assert(!published->externalConnected() && published->atCriticalLevel());
    assert(getPMRootDomain()->emergencies == emergBefore + 3);

    puts("PowerSource: ChargerData NotChargingReason is 64-bit, resets on release/stale, and announces at bounded rate");
    return 0;
}
