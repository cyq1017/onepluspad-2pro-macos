// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal IOKit/libkern host fixture for testing PowerSource.cpp property publication.
#pragma once
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <map>
#include <string>
#include <vector>

#define OSDeclareDefaultStructors(name)
#define OSDefineMetaClassAndStructors(name, base)
#define OSTypeAlloc(type) (new type())
#define OSDynamicCast(type, value) dynamic_cast<type *>(value)
#define OSSafeReleaseNULL(value) do { if ((value) != nullptr) (value)->release(); (value) = nullptr; } while (0)

class OSObject {
public:
    mutable unsigned refs = 1;
    virtual ~OSObject() = default;
    void retain() const { ++refs; }
    virtual void release() const {
        assert(refs > 0);
        if (--refs == 0) delete this;
    }
};

class OSBoolean : public OSObject {
    bool value_;
public:
    explicit OSBoolean(bool value) : value_(value) { refs = ~0u; }
    void release() const override {}
    bool getValue() const { return value_; }
};

inline OSBoolean kOSBooleanTrueStorage{true};
inline OSBoolean kOSBooleanFalseStorage{false};
inline OSBoolean *const kOSBooleanTrue = &kOSBooleanTrueStorage;
inline OSBoolean *const kOSBooleanFalse = &kOSBooleanFalseStorage;

class OSNumber : public OSObject {
    uint64_t value_;
    unsigned bits_;
public:
    OSNumber(uint64_t value, unsigned bits) : value_(value), bits_(bits) {}
    static OSNumber *withNumber(uint64_t value, unsigned bits) { return new OSNumber(value, bits); }
    uint64_t unsigned64BitValue() const { return value_; }
    unsigned numberOfBits() const { return bits_; }
    uint64_t value() const { return value_; }
    unsigned bits() const { return bits_; }
};

class OSString : public OSObject {
    std::string value_;
public:
    explicit OSString(const char *value) : value_(value ? value : "") {}
    static OSString *withCString(const char *value) { return new OSString(value); }
    const std::string &string() const { return value_; }
};

class OSSymbol : public OSObject {
    std::string value_;
public:
    explicit OSSymbol(const char *value) : value_(value ? value : "") {}
    static OSSymbol *withCString(const char *value) { return new OSSymbol(value); }
    const std::string &string() const { return value_; }
};

class OSArray : public OSObject {
    std::vector<OSObject *> items_;
public:
    static OSArray *withCapacity(unsigned) { return new OSArray(); }
    bool setObject(OSObject *value) {
        if (!value) return false;
        value->retain();
        items_.push_back(value);
        return true;
    }
    ~OSArray() override {
        for (OSObject *item : items_) item->release();
    }
};

class OSDictionary : public OSObject {
    std::map<std::string, OSObject *> items_;
public:
    static OSDictionary *withCapacity(unsigned) { return new OSDictionary(); }
    bool setObject(const char *key, OSObject *value) {
        if (!key || !value) return false;
        auto found = items_.find(key);
        if (found != items_.end()) found->second->release();
        value->retain();
        items_[key] = value;
        return true;
    }
    bool setObject(const OSSymbol *key, OSObject *value) {
        return key && setObject(key->string().c_str(), value);
    }
    OSObject *getObject(const char *key) const {
        auto found = items_.find(key ? key : "");
        return found == items_.end() ? nullptr : found->second;
    }
    OSObject *getObject(const OSSymbol *key) const {
        return key ? getObject(key->string().c_str()) : nullptr;
    }
    ~OSDictionary() override {
        for (auto &item : items_) item.second->release();
    }
};

class IOService : public OSObject {
    std::map<std::string, OSObject *> properties_;
public:
    bool registered_ = false;
    virtual bool init() { return true; }
    virtual void free() {}
    bool attach(IOService *) { return true; }
    void detach(IOService *) {}
    void registerService(unsigned = 0) { registered_ = true; }
    bool setProperty(const char *key, OSObject *value) {
        if (!key || !value) return false;
        auto found = properties_.find(key);
        if (found != properties_.end()) found->second->release();
        value->retain();
        properties_[key] = value;
        return true;
    }
    bool setProperty(const char *key, uint64_t value, unsigned bits) {
        OSNumber *number = OSNumber::withNumber(value, bits);
        const bool ok = setProperty(key, number);
        number->release();
        return ok;
    }
    ~IOService() override {
        for (auto &property : properties_) property.second->release();
    }
};

class IOPMPowerSource : public IOService {
    std::map<std::string, OSObject *> psProperties_;
    bool charging_ = false;
    bool external_ = false;
    bool warn_ = false;
    bool critical_ = false;
public:
    unsigned statusUpdates = 0;
    ~IOPMPowerSource() override {
        for (auto &property : psProperties_) property.second->release();
    }
    void setPSProperty(const OSSymbol *key, OSObject *value) {
        assert(key && value);
        auto found = psProperties_.find(key->string());
        if (found != psProperties_.end()) found->second->release();
        value->retain();
        psProperties_[key->string()] = value;
    }
    OSObject *psProperty(const char *key) const {
        auto found = psProperties_.find(key ? key : "");
        return found == psProperties_.end() ? nullptr : found->second;
    }
    void setBatteryInstalled(bool) {}
    void setExternalConnected(bool value) { external_ = value; }
    bool externalConnected() const { return external_; }
    void setExternalChargeCapable(bool) {}
    void setIsCharging(bool value) { charging_ = value; }
    bool isCharging() const { return charging_; }
    void setAtWarnLevel(bool value) { warn_ = value; }
    bool atWarnLevel() const { return warn_; }
    void setAtCriticalLevel(bool value) { critical_ = value; }
    bool atCriticalLevel() const { return critical_; }
    void setCurrentCapacity(unsigned) {}
    void setMaxCapacity(unsigned) {}
    void setVoltage(int) {}
    void setAmperage(int) {}
    void setCycleCount(int) {}
    void setTimeRemaining(int) {}
    void updateStatus() { ++statusUpdates; }
};

class IOPMrootDomain : public OSObject {
public:
    unsigned emergencies = 0;
    void receivePowerNotification(unsigned event) {
        if (event == 32) ++emergencies;
    }
};

inline IOPMrootDomain *getPMRootDomain() {
    static IOPMrootDomain root;
    return &root;
}

using clock_sec_t = uint32_t;
using clock_usec_t = uint32_t;

inline void clock_get_calendar_microtime(clock_sec_t *sec, clock_usec_t *usec) {
    *sec = 1;
    *usec = 0;
}

inline bool PE_parse_boot_argn(const char *, void *, int) { return false; }
inline void IOLog(const char *, ...) {}

enum { kIOServiceSynchronous = 2, kIOPMPowerEmergency = 32 };
enum {
    kIOPSFamilyCodeDisconnected = 0,
    kIOPSFamilyCodeUSBHost = 1,
    kIOPSFamilyCodeUSBChargingPortDedicated = 2,
    kIOPSFamilyCodeUSBChargingPortDownstream = 3,
    kIOPSFamilyCodeUSBCBrick = 4,
    kIOPSFamilyCodeUSBCTypeC = 5,
    kIOPSFamilyCodeUSBCPD = 6,
};

#define kIOPMPSAdapterDetailsKey                 "AdapterDetails"
#define kIOPMPSAdapterDetailsFamilyKey           "FamilyCode"
#define kIOPMPSAdapterDetailsVoltage             "AdapterVoltage"
#define kIOPMPSAdapterDetailsAmperageKey         "Current"
#define kIOPMPSAdapterDetailsWattsKey            "Watts"
#define kIOPMPSAdapterDetailsPMUConfigurationKey "PMUConfiguration"
#define kIOPMPSAdapterDetailsIDKey               "AdapterID"
#define kIOPMPSAdapterDetailsDescriptionKey      "Description"
