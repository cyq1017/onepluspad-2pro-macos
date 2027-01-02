// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pairs the keyboard cover over Bluetooth, so that it goes on typing off the tablet. Its advertisements name no service, so macOS does
// not list it as a keyboard; it advertises some five seconds after it was attached. Connected, macOS finds the keyboard, asks the user
// whether to pair it, and from then on connects it by itself. While the cover is attached its battery is listed as an accessory's.
#import <CoreBluetooth/CoreBluetooth.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/ps/IOPowerSources.h>
#include <IOKit/ps/IOPSKeys.h>
#include <notify.h>
#include "CoverScan.h"

// Bluetooth Core 5.4, Vol 3, Part C, Appendix A: scan_fast_period, the window of a scan the user started.
static const int64_t kScanSeconds = 31;

static NSString *const kKnownCover = @"cover";

// IOKit's side for the owner of a battery, which the SDK leaves out (IOPowerSourcesPrivate.h, IOPSKeysPrivate.h).
typedef struct OpaqueIOPSPowerSourceID *IOPSPowerSourceID;
extern IOReturn IOPSCreatePowerSource(IOPSPowerSourceID *source);
extern IOReturn IOPSSetPowerSourceDetails(IOPSPowerSourceID source, CFDictionaryRef details);
extern IOReturn IOPSReleasePowerSource(IOPSPowerSourceID source);
#define kIOPSAccessoryType "Accessory Source"
#define kIOPSAccessoryCategoryKey "Accessory Category"
#define kIOPSAccessoryIdentifierKey "Accessory Identifier"
#define kIOPSAccNotifyAttach "com.apple.system.accpowersources.attach"
enum { kIOPSSourceForAccessories = 4 };
extern CFTypeRef IOPSCopyPowerSourcesByType(int type);

static NSString *const kBattery = @"org.erhai.cover";

// "OnePlus Pad 2 Pro Keyboard"; the same tablet is also sold as an OPPO.
static bool isCover(NSString *name) { return [name containsString:@" Pad "] && [name hasSuffix:@"Keyboard"]; }

// The cover's own numbers (ErhaiKeyboard.json), which it keeps when the user renames it.
static bool isCoverHardware(NSDictionary *details) {
    return [details[@kIOPSVendorIDKey] isEqual:@0x22d9] && [details[@kIOPSProductIDKey] isEqual:@0x3869];
}

// Connected over Bluetooth, the cover has its battery in the system's list already.
static bool listedOverBluetooth(void) {
    CFTypeRef info = IOPSCopyPowerSourcesByType(kIOPSSourceForAccessories);
    if (!info) return false;
    bool listed = false;
    for (id source in CFBridgingRelease(IOPSCopyPowerSourcesList(info))) {
        NSDictionary *details = (__bridge NSDictionary *)IOPSGetPowerSourceDescription(info, (__bridge CFTypeRef)source);
        listed |= (isCoverHardware(details) || isCover(details[@kIOPSNameKey])) &&
                  ![details[@kIOPSAccessoryIdentifierKey] isEqual:kBattery];
    }
    CFRelease(info);
    return listed;
}

@interface Cover : NSObject <CBCentralManagerDelegate>
- (void)found:(io_iterator_t)services;
- (void)keyboardChanged;
@end

static void appeared(void *cover, io_iterator_t services) {
    [(__bridge Cover *)cover found:services];
}

static void message(void *cover, io_service_t service, natural_t type, void *argument) {
    (void)service, (void)type, (void)argument;
    [(__bridge Cover *)cover keyboardChanged];
}

@implementation Cover {
    CBCentralManager *central;
    CBPeripheral *peer;
    IONotificationPortRef port;
    io_service_t keyboard;
    io_object_t interest;
    CoverScan scanState;
    IOPSPowerSourceID battery;
}

- (instancetype)init {
    self = [super init];
    port = IONotificationPortCreate(kIOMainPortDefault);
    IONotificationPortSetDispatchQueue(port, dispatch_get_main_queue());
    io_iterator_t services = 0;
    IOServiceAddMatchingNotification(port, kIOFirstMatchNotification, IOServiceMatching("ErhaiKeyboard"), appeared, (__bridge void *)self,
                                     &services);
    [self found:services];
    int token;
    notify_register_dispatch(kIOPSAccNotifyAttach, &token, dispatch_get_main_queue(), ^(int which) {
        (void)which;
        [self publishBattery];
    });
    return self;
}

- (void)found:(io_iterator_t)services {
    for (io_service_t service; (service = IOIteratorNext(services));) {
        keyboard = service;
        IOServiceAddInterestNotification(port, service, kIOGeneralInterest, message, (__bridge void *)self, &interest);
        [self keyboardChanged];
    }
}

- (NSNumber *)property:(CFStringRef)name {
    return CFBridgingRelease(IORegistryEntryCreateCFProperty(keyboard, name, NULL, 0));
}

- (void)publishBattery {
    NSNumber *percent = listedOverBluetooth() ? nil : [self property:CFSTR("CoverBatteryPercent")];
    if (!percent) {
        if (battery) IOPSReleasePowerSource(battery);
        battery = NULL;
        return;
    }
    IOReturn status = battery ? kIOReturnSuccess : IOPSCreatePowerSource(&battery);
    if (status == kIOReturnSuccess)
        status = IOPSSetPowerSourceDetails(battery, (__bridge CFDictionaryRef)@{
            @kIOPSNameKey : @"OnePlus Pad 2 Pro Keyboard",
            @kIOPSTypeKey : @kIOPSAccessoryType,
            @kIOPSAccessoryCategoryKey : @"Keyboard",
            @kIOPSAccessoryIdentifierKey : kBattery,
            @kIOPSTransportTypeKey : @kIOPSSerialTransportType,
            @kIOPSIsPresentKey : @YES,
            @kIOPSCurrentCapacityKey : percent,
            @kIOPSMaxCapacityKey : @100,
            @kIOPSPowerSourceStateKey : @kIOPSACPowerValue,
            @kIOPSIsChargingKey : @([self property:CFSTR("CoverBatteryCharging")].boolValue),
        });
    if (status != kIOReturnSuccess) NSLog(@"the cover's battery is not listed: %#x", status);
}

- (void)keyboardChanged {
    [self publishBattery];
    const bool now = [self property:CFSTR("erhai-keyboard-attached")].boolValue;
    const CoverScanAction action = coverSetAttached(&scanState, now);
    if (action.stopScan) [central stopScan];
    if (!action.startLook) return;
    // A tablet without a cover leaves Bluetooth alone.
    if (!central) central = [[CBCentralManager alloc] initWithDelegate:self queue:nil];
    [self look];
}

- (void)afterGeneration:(uint64_t)generation {
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, kScanSeconds * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
        const CoverScanAction action = coverTimerFired(&self->scanState, generation);
        if (action.stopScan) [self->central stopScan];
        if (action.startScan && self->peer.state != CBPeripheralStateConnected) [self scan];
    });
}

// The cover met before needs no scan: its connection waits until it answers. Another one is looked for when it does not.
- (void)look {
    if (central.state != CBManagerStatePoweredOn) return;
    [central stopScan];
    NSString *known = [NSUserDefaults.standardUserDefaults stringForKey:kKnownCover];
    NSUUID *identifier = known ? [[NSUUID alloc] initWithUUIDString:known] : nil;
    CBPeripheral *p = identifier ? [central retrievePeripheralsWithIdentifiers:@[ identifier ]].firstObject : nil;
    if (!p) return [self scan];
    [self connect:p];
    const CoverScanAction action = coverStartKnown(&scanState);
    if (action.timerGeneration) [self afterGeneration:action.timerGeneration];
}

- (void)scan {
    const CoverScanAction action = coverStartScan(&scanState);
    if (action.startScan) [central scanForPeripheralsWithServices:nil options:nil];
    if (action.timerGeneration) [self afterGeneration:action.timerGeneration];
}

- (void)connect:(CBPeripheral *)p {
    if (peer && peer != p) [central cancelPeripheralConnection:peer];
    peer = p;
    [central connectPeripheral:p options:nil];
}

- (void)centralManagerDidUpdateState:(CBCentralManager *)manager {
    const CoverScanAction action = coverBluetoothChanged(&scanState, manager.state == CBManagerStatePoweredOn);
    if (action.startLook) [self look];
}

- (void)centralManager:(CBCentralManager *)manager didDiscoverPeripheral:(CBPeripheral *)p
     advertisementData:(NSDictionary<NSString *, id> *)data RSSI:(NSNumber *)rssi {
    (void)rssi;
    NSString *name = data[CBAdvertisementDataLocalNameKey] ?: p.name;
    if (!isCover(name)) return;
    const CoverScanAction action = coverDidDiscover(&scanState);
    if (action.stopScan) [manager stopScan];
    [self connect:p];
}

- (void)centralManager:(CBCentralManager *)manager didConnectPeripheral:(CBPeripheral *)p {
    (void)manager;
    [NSUserDefaults.standardUserDefaults setObject:p.identifier.UUIDString forKey:kKnownCover];
    NSLog(@"connected");
}

- (void)centralManager:(CBCentralManager *)manager didFailToConnectPeripheral:(CBPeripheral *)p error:(NSError *)error {
    (void)manager, (void)p;
    NSLog(@"could not connect: %@", error);
}
@end

int main(void) {
    @autoreleasepool {
        CFBridgingRetain([Cover new]);
        dispatch_main();
    }
}
