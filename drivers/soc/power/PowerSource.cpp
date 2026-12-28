// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapted from UniXNU-xiaomipad8pro Sm8750Battery.cpp, commit 3365412e.
// Copyright (c) 2026 Leo Zhang. The OPLUS fields report the complete pack.
#include "PowerSource.h"
#include "PowerSourceMap.h"
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSString.h>
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>

// macOS 27.3's powerd reads the battery per pack and per bank: the pack's BatteryData, then each AppleSmartBatteryBank child's
// (_readPackAndBankBatteryData, every 250 ms while a bank is missing). This pack is one bank.
class AppleSmartBatteryPack : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryPack)
};
OSDefineMetaClassAndStructors(AppleSmartBatteryPack, IOService)
class AppleSmartBatteryBank : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryBank)
};
OSDefineMetaClassAndStructors(AppleSmartBatteryBank, IOService)

class AppleSmartBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(AppleSmartBattery)
    AppleSmartBatteryPack *pack = nullptr;
    AppleSmartBatteryBank *bank = nullptr;
    OSString *packSerial = nullptr;
    erhaipower::PackCycles packCycles;
    erhaipower::Reserve reserveState;
    erhaipower::ReserveView reported = {true, false, false, 65535};
    uint64_t updated = 0;
    int64_t updatedPercent = -1;
    bool updatedCharging = false;
    void property(const char *name, OSObject *value) {
        const OSSymbol *key = OSSymbol::withCString(name);
        if (key && value) setPSProperty(key, value);
        OSSafeReleaseNULL(key);
    }
    void number(const char *name, int64_t value) {
        OSNumber *n = OSNumber::withNumber((uint64_t)value, 32);
        property(name, n);
        OSSafeReleaseNULL(n);
    }
    static void adapterNumber(OSDictionary *dict, const char *name, uint32_t value) {
        OSNumber *n = OSNumber::withNumber(value, 32);
        if (n) { dict->setObject(name, n); n->release(); }
    }
    static void telemetryNumber(OSDictionary *dict, const char *name, int64_t value) {
        OSNumber *n = OSNumber::withNumber((uint64_t)value, 64);
        if (n) { dict->setObject(name, n); n->release(); }
    }
    void chargeReason(uint64_t reason) {
        // powerd reads ChargerData[NotChargingReason].
        if (OSDictionary *data = OSDictionary::withCapacity(1)) {
            telemetryNumber(data, "NotChargingReason", (int64_t)reason);
            property("ChargerData", data);
            data->release();
        }
    }
public:
    void free() override {
        OSSafeReleaseNULL(bank);
        OSSafeReleaseNULL(pack);
        OSSafeReleaseNULL(packSerial);
        IOPMPowerSource::free();
    }
    void initPackSerial() { packSerial = OSString::withCString(erhaipower::kPackSerial); }
    void registerPack() {
        if (pack) pack->registerService(kIOServiceSynchronous);
        if (bank) bank->registerService(kIOServiceSynchronous);
    }
    static uint32_t familyCode(erhaipower::AdapterKind k) {
        switch (k) {
        case erhaipower::AdapterKind::UsbHost: return kIOPSFamilyCodeUSBHost;
        case erhaipower::AdapterKind::UsbCdp: return kIOPSFamilyCodeUSBChargingPortDownstream;
        case erhaipower::AdapterKind::Dedicated:
        case erhaipower::AdapterKind::QuickCharge: return kIOPSFamilyCodeUSBChargingPortDedicated;
        case erhaipower::AdapterKind::Supervooc: return kIOPSFamilyCodeUSBCBrick;
        case erhaipower::AdapterKind::UsbPd:
        case erhaipower::AdapterKind::UsbPdPps: return kIOPSFamilyCodeUSBCPD;
        case erhaipower::AdapterKind::TypeC: return kIOPSFamilyCodeUSBCTypeC;
        case erhaipower::AdapterKind::None: default: return kIOPSFamilyCodeDisconnected;
        }
    }
    void adapter(const erhaipower::PowerValues &p) {
        OSDictionary *details = OSDictionary::withCapacity(10);
        if (!details) return;
        if (p.online) {
            adapterNumber(details, kIOPMPSAdapterDetailsFamilyKey, familyCode(p.adapterKind));
            adapterNumber(details, kIOPMPSAdapterDetailsVoltage, p.mv);
            adapterNumber(details, kIOPMPSAdapterDetailsAmperageKey, p.ma);
            adapterNumber(details, kIOPMPSAdapterDetailsWattsKey, p.watts);
            adapterNumber(details, kIOPMPSAdapterDetailsPMUConfigurationKey, p.ma);
            adapterNumber(details, kIOPMPSAdapterDetailsIDKey, 0);
            details->setObject("IsWireless", kOSBooleanFalse);
            if (p.description && p.description[0]) {
                if (OSString *desc = OSString::withCString(p.description)) {
                    details->setObject(kIOPMPSAdapterDetailsDescriptionKey, desc);
                    desc->release();
                }
            }
            if (p.hvcCount) {
                if (OSArray *menu = OSArray::withCapacity(p.hvcCount)) {
                    for (unsigned i = 0; i < p.hvcCount; ++i) {
                        if (OSDictionary *entry = OSDictionary::withCapacity(3)) {
                            adapterNumber(entry, "Index", i);
                            adapterNumber(entry, "MaxCurrent", p.hvcMenu[i].maxMa);
                            adapterNumber(entry, "MaxVoltage", p.hvcMenu[i].maxMv);
                            menu->setObject(entry);
                            entry->release();
                        }
                    }
                    details->setObject("UsbHvcMenu", menu);
                    adapterNumber(details, "UsbHvcHvcIndex", p.hvcIndex);
                    menu->release();
                }
            }
        }
        property("AdapterContractKnown", p.contractKnown ? kOSBooleanTrue : kOSBooleanFalse);
        property(kIOPMPSAdapterDetailsKey, details);
        if (OSArray *raw = OSArray::withCapacity(p.online ? 1 : 0)) {
            if (p.online) raw->setObject(details);
            property("AppleRawAdapterDetails", raw);
            raw->release();
        }
        details->release();
    }
    void powerTelemetry(const erhaipower::PowerValues &p) {
        OSDictionary *telemetry = OSDictionary::withCapacity(5);
        if (!telemetry) return;
        if (p.valid) {
            telemetryNumber(telemetry, "SystemVoltageIn", (int64_t)p.systemVoltageInMv);
            telemetryNumber(telemetry, "SystemCurrentIn", (int64_t)p.systemCurrentInMa);
            telemetryNumber(telemetry, "SystemPowerIn", (int64_t)p.systemPowerInMw);
            telemetryNumber(telemetry, "BatteryPower", p.batteryPowerMw);
            telemetryNumber(telemetry, "SystemLoad", (int64_t)p.systemLoadMw);
        }
        property("PowerTelemetryData", telemetry);
        telemetry->release();
    }
    bool apply(const PbmState &b, const Sm8750ChargeContract &c, const erhaipower::ChargeView &view, uint64_t now) {
        bool newPack = false;
        const int32_t *v = b.value;
        auto p = erhaipower::mapPower(b, c, view, now);
        packCycles.update(p.hasCycleCount, p.cycleCount);
        // Development only (never in the default boot-args): erhai-battery-percent=N reports N % in place of the
        // gauge, to test the low-battery path without draining the pack. Voltage, current and charge stay the gauge's.
        uint32_t testPercent = 0;
        if (PE_parse_boot_argn("erhai-battery-percent", &testPercent, sizeof(testPercent)) && testPercent <= 100) {
            p.percent = testPercent;
            number("TestPercent", testPercent);
        }
        const bool online = p.online;
        const int64_t net = -(int64_t)v[PbmCurrent] * erhaipower::kCell.series;
        const bool charging = p.charging;
        setBatteryInstalled(v[PbmPresent] != 0);
        const auto r = erhaipower::reserve(reserveState, p, now);
        setExternalConnected(r.external);
        setExternalChargeCapable(online && ((pagani_bm_has(&b, PbmUsbCurrent) && v[PbmUsbCurrent] > 0)
            || (pagani_bm_has(&b, PbmUsbCurrentMax) && v[PbmUsbCurrentMax] > 0)
            || charging || (sm8750_contract_status_fresh(&c, now) && c.connected && c.sink)));
        setIsCharging(charging);
        chargeReason(erhaipower::notChargingReason(p, view));
        setAtWarnLevel(r.warn);
        setAtCriticalLevel(r.critical);
        OSString *device = OSString::withCString("oplus-battmgr");
        OSString *manufacturer = OSString::withCString("OnePlus");
        property("DeviceName", device); property("Manufacturer", manufacturer);
        if (packSerial) property("Serial", packSerial);
        OSSafeReleaseNULL(device); OSSafeReleaseNULL(manufacturer);
        setCurrentCapacity((unsigned)p.percent);
        setMaxCapacity(100);
        setVoltage(v[PbmVoltage] / 1000);
        setAmperage((int)(net / 1000));
        number("InstantAmperage", net / 1000);
        number("Temperature", v[PbmTemperature]);
        if (OSDictionary *batteryData = OSDictionary::withCapacity(17)) {
            telemetryNumber(batteryData, "Temperature", (int64_t)v[PbmTemperature]);
            telemetryNumber(batteryData, "VirtualTemperature", (int64_t)v[PbmTemperature]);
            adapterNumber(batteryData, "Voltage", (uint32_t)p.voltageMv);
            adapterNumber(batteryData, "StateOfCharge", (uint32_t)p.percent);
            adapterNumber(batteryData, "DesignCapacity", (uint32_t)p.designMah);
            adapterNumber(batteryData, "FullChargeCapacity", (uint32_t)p.fullMah);
            adapterNumber(batteryData, "MaxCapacity", (uint32_t)p.fullMah);
            adapterNumber(batteryData, "RemainingCapacity", (uint32_t)p.rawMah);
            adapterNumber(batteryData, "NominalChargeCapacity", (uint32_t)p.fullMah);
            adapterNumber(batteryData, "AppleRawCurrentCapacity", (uint32_t)p.rawMah);
            adapterNumber(batteryData, "AppleRawMaxCapacity", (uint32_t)p.fullMah);
            adapterNumber(batteryData, "AvgTimeToEmpty", p.toEmpty);
            telemetryNumber(batteryData, "AverageCurrent", (int64_t)p.amperageMa);
            telemetryNumber(batteryData, "InstantAmperage", (int64_t)p.amperageMa);
            adapterNumber(batteryData, "FullyCharged", p.full ? 1u : 0u);
            if (packCycles.known) adapterNumber(batteryData, "CycleCount", packCycles.count);
            if (packSerial) batteryData->setObject("Serial", packSerial);
            property("BatteryData", batteryData);
            if (pack) {
                pack->setProperty("BatteryData", batteryData);
                bank->setProperty("BatteryData", batteryData);
            } else if (packSerial && packCycles.known) {
                AppleSmartBatteryPack *candidate = OSTypeAlloc(AppleSmartBatteryPack);
                AppleSmartBatteryBank *child = OSTypeAlloc(AppleSmartBatteryBank);
                bool childAttached = false;
                if (candidate && candidate->init() && child && child->init() &&
                    candidate->setProperty("ID", (uint64_t)0, 32) &&
                    candidate->setProperty("BankCount", (uint64_t)1, 32) &&
                    candidate->setProperty("BatteryData", batteryData) &&
                    child->setProperty("ID", (uint64_t)0, 32) &&
                    child->setProperty("BatteryData", batteryData) &&
                    (childAttached = child->attach(candidate)) && candidate->attach(this)) {
                    pack = candidate;
                    bank = child;
                    newPack = true;
                } else {
                    if (childAttached) child->detach(candidate);
                    OSSafeReleaseNULL(child);
                    OSSafeReleaseNULL(candidate);
                }
            }
            batteryData->release();
        }
        number("DesignCapacity", v[PbmDesign] / 1000);
        number("AppleRawCurrentCapacity", v[PbmChargeCounter] / 1000);
        number("AppleRawMaxCapacity", v[PbmFull] / 1000);
        number("NominalChargeCapacity", v[PbmFull] / 1000);
        if (packCycles.known) setCycleCount((int)packCycles.count);
        number("AvgTimeToFull", p.toFull);
        number("AvgTimeToEmpty", p.toEmpty);
        setTimeRemaining(r.remaining);
        property("FullyCharged", p.full ? kOSBooleanTrue : kOSBooleanFalse);
        property("AppleRawExternalConnected", online ? kOSBooleanTrue : kOSBooleanFalse);
        property("built-in", kOSBooleanTrue);
        property("TelemetryValid", kOSBooleanTrue);
        adapter(p);
        powerTelemetry(p);
        clock_sec_t sec; clock_usec_t usec;
        clock_get_calendar_microtime(&sec, &usec);
        if (sec > 0) number("UpdateTime", sec);
        if (r.external != reported.external || r.critical != reported.critical)
            IOLog("ErhaiPower: battery %lld%%, %d mA: %s%s\n", p.percent, p.amperageMa,
                  r.external ? "external power" : online ? "on battery, the source does not carry the load" : "on battery",
                  r.critical ? ", critical: emergency sleep" : "");
        if (r.external != reported.external || r.warn != reported.warn || r.critical != reported.critical ||
            charging != updatedCharging || p.percent != updatedPercent) updated = 0;
        updatedCharging = charging;
        updatedPercent = p.percent;
        reported = r;
        // As AppleSmartBattery does on every poll at the critical level: IOPMrootDomain drops the repeats.
        if (r.critical)
            if (IOPMrootDomain *root = getPMRootDomain()) root->receivePowerNotification(kIOPMPowerEmergency);
        return newPack;
    }
    // An update wakes powerd and everything that watches the battery: at once for what they act on, readings once a second.
    void update(uint64_t now) {
        if (updated && now - updated < 1000) return;
        updated = now;
        updateStatus();
    }
    void stale() {
        updated = 0;
        reserveState = {};
        property("TelemetryValid", kOSBooleanFalse);
        chargeReason(0);
        adapter({});
        powerTelemetry({});
        updateStatus();
    }
    void wake() { reserveState = {}; }
};
OSDefineMetaClassAndStructors(AppleSmartBattery, IOPMPowerSource)

namespace erhaipower {
static AppleSmartBattery *published;

void invalidate() { if (published) published->stale(); }
void wake() { if (published) published->wake(); }

bool publish(IOService *owner, const PbmState &b, const Sm8750ChargeContract &c, const ChargeView &view, uint64_t now) {
    const int fields[] = {PbmStatus, PbmPresent, PbmCapacity, PbmVoltage, PbmCurrent, PbmTemperature,
                          PbmChargeCounter, PbmDesign, PbmFull, PbmUsbOnline};
    for (int field : fields) if (!pagani_bm_has(&b, field)) return false;
    if (!mapPower(b, c, view, now).valid) return false;
    if (published) {
        const bool newPack = published->apply(b, c, view, now);
        if (newPack) published->registerPack();
        published->update(now);
        return true;
    }
    AppleSmartBattery *battery = OSTypeAlloc(AppleSmartBattery);
    if (!battery || !battery->init()) { OSSafeReleaseNULL(battery); return false; }
    battery->initPackSerial();
    if (!battery->attach(owner)) { battery->release(); return false; }
    const bool newPack = battery->apply(b, c, view, now);
    if (newPack) battery->registerPack();
    battery->update(now);
    published = battery;
    battery->registerService();
    return true;
}
}
