// SPDX-License-Identifier: BSD-2-Clause-Patent
// Turns the pen on: connects to it over Bluetooth, sends the commands PenSession.h describes and sets the touch controller's scan
// type. Bluetooth is first used once a pen was attached or the app is opened, so a tablet without a pen never looks for one.
#import <AppKit/AppKit.h>
#import <CoreBluetooth/CoreBluetooth.h>
#include <IOKit/IOKitLib.h>
#include <notify.h>
#include "PenSession.h"

// Bluetooth Core 5.4, Vol 3, Part C, Appendix A: scan_fast_period, the window of a scan the user started.
static const NSTimeInterval kScanSeconds = 30.72;

static __kindof CBAttribute *find(NSArray<CBAttribute *> *attributes, const char *uuid) {
    CBUUID *wanted = [CBUUID UUIDWithString:@(uuid)];
    for (CBAttribute *a in attributes)
        if ([a.UUID isEqual:wanted]) return a;
    return nil;
}

// WindowServer moves the cursor with the pen on the display the cursor is on, not on the one the pen touches.
static void cursorToPanel(void) {
    CGDirectDisplayID ids[8];
    uint32_t n = 0;
    CGEventRef now = CGEventCreate(NULL);
    CGGetDisplaysWithPoint(CGEventGetLocation(now), 1, ids, &n);
    CFRelease(now);
    if (n && CGDisplayIsBuiltin(ids[0])) return;
    CGGetActiveDisplayList(8, ids, &n);
    for (uint32_t i = 0; i < n; ++i) {
        if (!CGDisplayIsBuiltin(ids[i])) continue;
        const CGRect panel = CGDisplayBounds(ids[i]);
        CGWarpMouseCursorPosition(CGPointMake(CGRectGetMidX(panel), CGRectGetMidY(panel)));
        CGAssociateMouseAndMouseCursorPosition(true);  // ends the pause in cursor events that follows a warp
    }
}

@interface Pen : NSObject <NSApplicationDelegate, CBCentralManagerDelegate, CBPeripheralDelegate>
- (void)dockChanged;
@end

static void chargerMessage(void *pen, io_service_t service, natural_t type, void *argument) {
    (void)service, (void)type, (void)argument;
    [(__bridge Pen *)pen dockChanged];
}

@implementation Pen {
    PenSession session;
    CBCentralManager *central;
    CBPeripheral *peer;
    CBCharacteristic *version, *commands;
    NSTimer *scanEnd;
    NSString *stage, *failure;
    unsigned acknowledged;
    io_service_t charger;
    io_object_t interest;
    int scanTypeToken;
}

- (void)applicationDidFinishLaunching:(NSNotification *)note {
    (void)note;
    stage = @"no pen yet";
    charger = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ErhaiPenCharger"));
    IONotificationPortRef port = IONotificationPortCreate(kIOMainPortDefault);
    IONotificationPortSetDispatchQueue(port, dispatch_get_main_queue());
    IOServiceAddInterestNotification(port, charger, kIOGeneralInterest, chargerMessage, (__bridge void *)self, &interest);
    notify_register_dispatch(kPenScanTypeChangedNotification, &scanTypeToken, dispatch_get_main_queue(), ^(int token) {
        (void)token;
        [self send:(PenFrames){0}];
    });
    [NSWorkspace.sharedWorkspace.notificationCenter addObserverForName:NSWorkspaceDidWakeNotification object:nil queue:nil
                                                            usingBlock:^(NSNotification *n) { (void)n; [self send:penActivate(&self->session)]; }];
    [NSEvent addGlobalMonitorForEventsMatchingMask:NSEventMaskTabletProximity handler:^(NSEvent *event) {
        if (event.enteringProximity) cursorToPanel();
    }];
    session.type = (int)[NSUserDefaults.standardUserDefaults integerForKey:@"PenType"];
    if (self.remembered) [self useBluetooth];
    [self dockChanged];
    [self send:(PenFrames){0}];
    [self record:nil error:nil];
}

- (BOOL)applicationShouldHandleReopen:(NSApplication *)app hasVisibleWindows:(BOOL)visible {
    (void)app, (void)visible;
    [self useBluetooth];
    [self scan];
    return NO;
}

- (NSUUID *)remembered {
    NSString *text = [NSUserDefaults.standardUserDefaults stringForKey:@"Pen"];
    return text ? [[NSUUID alloc] initWithUUIDString:text] : nil;
}

- (void)record:(NSString *)now error:(NSError *)error {
    if (now) stage = now;
    if (error) failure = error.localizedDescription;
    [NSUserDefaults.standardUserDefaults setObject:@{
        @"Process": @(getpid()), @"Radio": @(central.state), @"Stage": stage,
        @"Name": peer.name ?: @"", @"Firmware": @(session.firmware), @"Acknowledged": @(acknowledged), @"Error": failure ?: @"",
    } forKey:@"State"];
}

- (void)send:(PenFrames)out {
    NSNumber *choice = [NSUserDefaults.standardUserDefaults objectForKey:@"ScanType"];
    const int type = penScanType(session.docked, choice ? choice.intValue : -1, session.type);
    io_service_t touch = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ErhaiTouchHID"));
    IORegistryEntrySetCFProperty(touch, CFSTR("ErhaiPenType"), (__bridge CFNumberRef)@(type));
    IORegistryEntrySetCFProperty(touch, CFSTR("ErhaiPenInUse"), penInUse(&session, type) ? kCFBooleanTrue : kCFBooleanFalse);
    IOObjectRelease(touch);
    for (unsigned i = 0; i < out.count; ++i)
        [peer writeValue:[NSData dataWithBytes:out.frame[i].bytes length:out.frame[i].size]
            forCharacteristic:commands type:CBCharacteristicWriteWithResponse];
}

- (void)dockChanged {
    NSDictionary *state = CFBridgingRelease(IORegistryEntryCreateCFProperty(charger, CFSTR("PenCharger"), NULL, 0));
    const bool docked = [state[@"Attached"] boolValue];
    if (docked == session.docked) return;
    [self send:penDock(&session, docked)];
    if (docked) [self useBluetooth];
    else if (!session.linked) [self seek];
}

- (void)useBluetooth {
    if (!central) central = [[CBCentralManager alloc] initWithDelegate:self queue:nil];
}

// The pen of last time needs no scan: the connection waits until it advertises.
- (void)seek {
    if (central.state != CBManagerStatePoweredOn) return;
    CBPeripheral *known = [central retrieveConnectedPeripheralsWithServices:@[[CBUUID UUIDWithString:@kPenService]]].firstObject;
    if (!known && self.remembered) known = [central retrievePeripheralsWithIdentifiers:@[self.remembered]].firstObject;
    if (known) [self connect:known];
    [self scan];
}

- (void)scan {
    if (central.state != CBManagerStatePoweredOn || session.docked) return;
    [central scanForPeripheralsWithServices:nil options:nil];
    [scanEnd invalidate];
    scanEnd = [NSTimer scheduledTimerWithTimeInterval:kScanSeconds repeats:NO block:^(NSTimer *t) { (void)t; [self->central stopScan]; }];
    if (!peer) [self record:@"looking for a pen" error:nil];
}

- (void)connect:(CBPeripheral *)p {
    if (peer && peer != p) [central cancelPeripheralConnection:peer];
    peer = p;
    if (penUnlink(&session)) [self send:(PenFrames){0}];
    [central connectPeripheral:p options:nil];
    [self record:@"waiting for the pen to answer" error:nil];
}

- (void)centralManagerDidUpdateState:(CBCentralManager *)manager {
    // Every peripheral of before is invalid once the radio went off.
    if (manager.state != CBManagerStatePoweredOn) {
        peer = nil;
        if (penUnlink(&session)) [self send:(PenFrames){0}];
    }
    [self record:manager.state == CBManagerStatePoweredOn ? @"no pen yet" : @"Bluetooth is not available" error:nil];
    [self seek];
}

- (void)centralManager:(CBCentralManager *)manager didDiscoverPeripheral:(CBPeripheral *)p
     advertisementData:(NSDictionary<NSString *, id> *)data RSSI:(NSNumber *)rssi {
    (void)manager, (void)rssi;
    NSString *name = data[CBAdvertisementDataLocalNameKey] ?: p.name;
    if (penIsCandidate(name.UTF8String)) [self connect:p];
}

- (void)centralManager:(CBCentralManager *)manager didConnectPeripheral:(CBPeripheral *)p {
    if (p != peer) return;
    [manager stopScan];
    version = commands = nil;
    p.delegate = self;
    [p discoverServices:nil];
    [self record:@"connected, reading its services" error:nil];
}

- (void)centralManager:(CBCentralManager *)manager didFailToConnectPeripheral:(CBPeripheral *)p error:(NSError *)error {
    (void)manager;
    if (p == peer) [self record:@"could not connect" error:error];
}

- (void)centralManager:(CBCentralManager *)manager didDisconnectPeripheral:(CBPeripheral *)p error:(NSError *)error {
    (void)manager;
    if (p != peer) return;
    if (session.linked) [self connect:p];
    [self record:nil error:error];
}

- (void)peripheral:(CBPeripheral *)p didDiscoverServices:(NSError *)error {
    CBService *pen = find(p.services, kPenService), *information = find(p.services, kPenDeviceInformation);
    if (pen) {
        [p discoverCharacteristics:nil forService:information ?: pen];
        return;
    }
    // A pen keeps one pairing per tablet: after it was paired in the other system it connects and offers nothing.
    [self record:[@"no command service, forget the pen in Bluetooth settings and lift it again; it offers: " stringByAppendingString:
                     [[p.services valueForKeyPath:@"UUID.UUIDString"] componentsJoinedByString:@" "] ?: @""] error:error];
    [central cancelPeripheralConnection:p];
}

- (void)peripheral:(CBPeripheral *)p didDiscoverCharacteristicsForService:(CBService *)service error:(NSError *)error {
    CBService *pen = find(p.services, kPenService);
    if (service != pen) {
        version = find(service.characteristics, kPenFirmwareRevision);
        [p discoverCharacteristics:nil forService:pen];
        return;
    }
    commands = find(service.characteristics, kPenCommands);
    [self record:commands ? @"asking for the pen's reports" : @"the pen has no command characteristic" error:error];
    if (commands) [p setNotifyValue:YES forCharacteristic:commands];
}

- (void)peripheral:(CBPeripheral *)p didUpdateNotificationStateForCharacteristic:(CBCharacteristic *)c error:(NSError *)error {
    if (error || !c.isNotifying) {
        [self record:@"could not subscribe to pen commands" error:error];
        [central cancelPeripheralConnection:p];
        return;
    }
    NSUserDefaults *store = NSUserDefaults.standardUserDefaults;
    penLinked(&session, [p.identifier isEqual:self.remembered] ? (int)[store integerForKey:@"PenType"] : 0);
    [store setObject:p.identifier.UUIDString forKey:@"Pen"];
    [store setInteger:session.type forKey:@"PenType"];
    [self record:@"ready" error:error];
    if (version) [p readValueForCharacteristic:version];
    else [self send:penFirmwareRead(&session, NULL)];
}

- (void)peripheral:(CBPeripheral *)p didUpdateValueForCharacteristic:(CBCharacteristic *)c error:(NSError *)error {
    (void)p;
    if (c == version) {
        NSString *text = c.value ? [[NSString alloc] initWithData:c.value encoding:NSUTF8StringEncoding] : nil;
        [self send:penFirmwareRead(&session, text.UTF8String)];
    } else {
        penReceived(&session, c.value.bytes, c.value.length);
        [self send:(PenFrames){0}];
    }
    [NSUserDefaults.standardUserDefaults setInteger:session.type forKey:@"PenType"];
    [self record:nil error:error];
}

- (void)peripheral:(CBPeripheral *)p didWriteValueForCharacteristic:(CBCharacteristic *)c error:(NSError *)error {
    (void)p, (void)c;
    if (!error) ++acknowledged;
    [self record:nil error:error];
}
@end

int main(void) {
    @autoreleasepool {
        static Pen *pen;  // the application does not retain its delegate
        pen = [Pen new];
        NSApplication.sharedApplication.delegate = pen;
        [NSApp run];
    }
}
