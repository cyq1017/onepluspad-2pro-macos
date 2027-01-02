// SPDX-License-Identifier: BSD-2-Clause-Patent
// The on-screen keyboard, one in each login session and one at the login window, started by launchd. It types as a HID keyboard, and
// turns into a trackpad, which is a HID mouse. On a desktop it is an input method of the palette kind as well, which works beside the
// user's own and hears whenever the focus enters or leaves a client. Whether there is a real keyboard, or a locked screen, is
// erhai-osk's business: it sets the mode.
#import <AppKit/AppKit.h>
#import <Carbon/Carbon.h>
#import <InputMethodKit/InputMethodKit.h>
#import <IOKit/hid/IOHIDLib.h>
#import <IOKit/hidsystem/IOHIDUserDevice.h>
#import <QuartzCore/QuartzCore.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <notify.h>
#include "OskPolicy.h"
#import "ScreenshotKeys.h"
#include "TouchPad.h"

// From one field to the next the focus leaves and enters, up to 0.26 s apart on this tablet: the keyboard waits that long to lower.
static const NSTimeInterval kNextField = 0.3;
// When to look at what a finger did, in seconds after it came down. Most fingers have lifted at the first, and applications have moved
// the focus at the second; the Finder's field for a new name takes until the fourth.
static const NSTimeInterval kLooks[] = {0.1, 0.25, 0.4, 0.6, 1.0};
// At these AppKit is made to look for a new text field, with the time until then to let the finger lift.
static const NSTimeInterval kNudges[] = {0.25, 0.6};
// How often it is seen whether a real keyboard is typed on while ours is up, and what a key of ours takes at most to be one.
static const NSTimeInterval kTyping = 0.5, kKeyComes = 0.2;
// The system ignores a caps lock shorter than 75 ms (IOHIDFamily IOHIDKeyboardFilter.mm, kCapsLockDelayMS).
static const NSTimeInterval kCapsLockHold = 0.1;

@interface NSEvent (ErhaiTouchKeyboard)
// Tells when a finger comes down in another process.
+ (id)addBackgroundTouchMonitorWithHandler:(void (^)(void))handler;
@end

// Exported by HIToolbox. TISEnableInputSource asks the user for an input method that is not the system's; option 2 enables it
// directly (macOS 27.3, TSMEnableInputSourceWithOptions).
extern OSStatus TISEnableInputSourceWithOptions(TISInputSourceRef source, uint32_t options);

// HIServices'.
extern AXError _AXUIElementGetWindow(AXUIElementRef element, CGWindowID *window);

// SkyLight's.
extern int SLSMainConnectionID(void);
extern uint64_t SLSSpaceCreate(int connection, int one, int zero);
extern CGError SLSSpaceSetAbsoluteLevel(int connection, uint64_t space, int level);
extern CGError SLSShowSpaces(int connection, CFArrayRef spaces);
extern CGError SLSSpaceAddWindowsAndRemoveFromSpaces(int connection, uint64_t space, CFArrayRef windows, int kinds);

// The lock screen is in a space at absolute level 300 (loginwindow, kSLSSpaceAbsoluteLevelScreenLock), before every window of
// the desktop's, whatever that window's own level.
static void putAboveLockScreen(NSArray<NSWindow *> *windows) {
    const int connection = SLSMainConnectionID();
    const uint64_t space = SLSSpaceCreate(connection, 1, 0);
    SLSSpaceSetAbsoluteLevel(connection, space, 400);
    SLSShowSpaces(connection, (__bridge CFArrayRef)@[@(space)]);
    SLSSpaceAddWindowsAndRemoveFromSpaces(connection, space, (__bridge CFArrayRef)[windows valueForKey:@"windowNumber"], 7);
}

static OSStatus selectAsInputMethod(void) {
    CFDictionaryRef ours = (__bridge CFDictionaryRef)@{(__bridge id)kTISPropertyBundleID: @TOUCH_KEYBOARD_ID};
    NSArray *sources = CFBridgingRelease(TISCreateInputSourceList(ours, true));
    if (!sources.count) {
        TISRegisterInputSource((__bridge CFURLRef)[NSURL fileURLWithPath:@TOUCH_KEYBOARD_APP]);
        sources = CFBridgingRelease(TISCreateInputSourceList(ours, true));
    }
    TISInputSourceRef source = (__bridge TISInputSourceRef)sources.firstObject;
    const OSStatus error = source ? TISEnableInputSourceWithOptions(source, 2) : paramErr;
    return error ? error : TISSelectInputSource(source);
}

// What each key says on the current keyboard layout, with these modifiers of HIToolbox down.
static NSArray<NSString *> *legendsWith(UInt32 modifiers) {
    TISInputSourceRef source = TISCopyCurrentKeyboardLayoutInputSource();
    CFDataRef layout = TISGetInputSourceProperty(source, kTISPropertyUnicodeKeyLayoutData);
    NSMutableArray *legends = [NSMutableArray new];
    for (unsigned key = 0; key < kTouchKeyCount; ++key) {
        UniChar text[4];
        UniCharCount length = 0;
        UInt32 dead = 0;
        if (layout && kTouchKeys[key].mac != kTouchNoCode)
            UCKeyTranslate((const UCKeyboardLayout *)CFDataGetBytePtr(layout), kTouchKeys[key].mac, kUCKeyActionDown, modifiers >> 8,
                           LMGetKbdType(), kUCKeyTranslateNoDeadKeysMask, &dead, 4, &length, text);
        [legends addObject:kTouchKeys[key].name ? @(kTouchKeys[key].name) : [NSString stringWithCharacters:text length:length]];
    }
    CFRelease(source);
    return legends;
}

static CGDirectDisplayID displayOf(NSScreen *screen) {
    return [screen.deviceDescription[@"NSScreenNumber"] unsignedIntValue];
}

static NSScreen *builtinScreen(void) {
    for (NSScreen *screen in NSScreen.screens)
        if (CGDisplayIsBuiltin(displayOf(screen))) return screen;
    return nil;
}

// What is on the screen: how many fingers, none when it cannot be told, and for one of them where it is, or was when it left.
typedef struct {
    unsigned count;
    BOOL down;
    double x, y;  // from the top left corner of the main display
} Contact;

static CFIndex valueOf(IOHIDDeviceRef device, IOHIDElementRef element) {
    IOHIDValueRef value = NULL;
    return IOHIDDeviceGetValue(device, element, &value) || !value ? 0 : IOHIDValueGetIntegerValue(value);
}

// The report has the axes of the display before it is turned, here 0 to 1. The degrees are clockwise.
static CGPoint turned(CGPoint p, double degrees) {
    switch ((int)degrees) {
        case 90: return CGPointMake(1 - p.y, p.x);
        case 180: return CGPointMake(1 - p.x, 1 - p.y);
        case 270: return CGPointMake(p.y, 1 - p.x);
    }
    return p;
}

// AppKit tells that a finger came down in another application, but not where. The touch screen's last report stays with its HID
// device: reading it asks nothing of the driver, and nothing runs while a finger moves.
static Contact touchScreenContact(void) {
    static IOHIDDeviceRef screen;
    static NSArray *identifiers;  // of the slots a finger can have in the report; 0 is an empty slot's (TouchScreenHid.h)
    Contact now = {0};
    if (!screen) {
        const io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("Sm8750TouchScreen"));
        IOHIDDeviceRef found = service ? IOHIDDeviceCreate(NULL, service) : NULL;
        if (service) IOObjectRelease(service);
        const IOReturn error = found ? IOHIDDeviceOpen(found, kIOHIDOptionsTypeNone) : kIOReturnNoDevice;
        if (error) {
            NSLog(@"no touch screen to read: %#x", error);
            if (found) CFRelease(found);
            return now;
        }
        screen = found;
        NSDictionary *which = @{@kIOHIDElementUsagePageKey: @(kHIDPage_Digitizer),
                                @kIOHIDElementUsageKey: @(kHIDUsage_Dig_ContactIdentifier)};
        identifiers = CFBridgingRelease(IOHIDDeviceCopyMatchingElements(screen, (__bridge CFDictionaryRef)which, kIOHIDOptionsTypeNone));
    }
    const CGDirectDisplayID display = displayOf(builtinScreen());
    const CGRect bounds = CGDisplayBounds(display);
    for (id identifier in identifiers) {
        if (!valueOf(screen, (__bridge IOHIDElementRef)identifier)) continue;
        ++now.count;
        int32_t x = 0, y = 0, max = 0;
        for (id part in (__bridge NSArray *)IOHIDElementGetChildren(IOHIDElementGetParent((__bridge IOHIDElementRef)identifier))) {
            IOHIDElementRef element = (__bridge IOHIDElementRef)part;
            const CFIndex value = valueOf(screen, element);
            switch (IOHIDElementGetUsage(element)) {
                case kHIDUsage_Dig_TipSwitch: now.down = value != 0; break;
                case kHIDUsage_GD_X: x = (int32_t)value; max = (int32_t)IOHIDElementGetLogicalMax(element); break;
                case kHIDUsage_GD_Y: y = (int32_t)value; break;
            }
        }
        const CGPoint place = turned(CGPointMake((double)x / max, (double)y / max), CGDisplayRotation(display));
        now.x = bounds.origin.x + bounds.size.width * place.x;
        now.y = bounds.origin.y + bounds.size.height * place.y;
    }
    return now;
}

static CGFloat topOf(CGFloat y) {
    // AppKit measures from the bottom of the main display.
    return NSMaxY(NSScreen.screens.firstObject.frame) - y;
}

// Of a window: the application, 0 for none.
static pid_t ownerOf(CGWindowID window) {
    NSArray *found = CFBridgingRelease(CGWindowListCopyWindowInfo(kCGWindowListOptionIncludingWindow, window));
    return [found.firstObject[(__bridge id)kCGWindowOwnerPID] intValue];
}

static pid_t ownerAt(Contact finger) {
    return ownerOf((CGWindowID)[NSWindow windowNumberAtPoint:NSMakePoint(finger.x, topOf(finger.y)) belowWindowWithWindowNumber:0]);
}

static id attributeOf(id element, CFStringRef name, CFTypeID type) {
    CFTypeRef value = NULL;
    AXUIElementCopyAttributeValue((__bridge AXUIElementRef)element, name, &value);
    id attribute = CFBridgingRelease(value);
    return value && CFGetTypeID(value) == type ? attribute : nil;
}

static BOOL hasRole(id element, NSArray *roles) {
    return [roles containsObject:attributeOf(element, kAXRoleAttribute, CFStringGetTypeID()) ?: @""];
}

static CGRect boxOf(id element) {
    CGRect box = CGRectZero;
    id origin = attributeOf(element, kAXPositionAttribute, AXValueGetTypeID()), size = attributeOf(element, kAXSizeAttribute, AXValueGetTypeID());
    if (origin) AXValueGetValue((__bridge AXValueRef)origin, kAXValueTypeCGPoint, &box.origin);
    if (size) AXValueGetValue((__bridge AXValueRef)size, kAXValueTypeCGSize, &box.size);
    return box;
}

// The part of LOOK that the application tells, of a finger that came down on a window of UNDER. It may take its time to answer.
// What was under the finger as it came down, inmost first, each with its role. Asked then: the tap can open a window over the place,
// or close the one it was in.
static NSArray *partsAt(Contact finger) {
    id everything = CFBridgingRelease(AXUIElementCreateSystemWide());
    AXUIElementSetMessagingTimeout((__bridge AXUIElementRef)everything, (float)kNextField);
    AXUIElementRef front = NULL;
    AXUIElementCopyElementAtPosition((__bridge AXUIElementRef)everything, (float)finger.x, (float)finger.y, &front);
    NSMutableArray *parts = [NSMutableArray new];
    for (id part = CFBridgingRelease(front); part; part = attributeOf(part, kAXParentAttribute, AXUIElementGetTypeID()))
        [parts addObject:@[part, attributeOf(part, kAXRoleAttribute, CFStringGetTypeID()) ?: @""]];
    return parts;
}

// Whether the finger came down on something to press that is not in TEXT. A button in a field, which clears it, is one to press. A
// link in it is text.
static BOOL onButton(NSArray *parts, id text) {
    NSArray *buttons = @[(__bridge id)kAXButtonRole, (__bridge id)kAXCheckBoxRole, (__bridge id)kAXRadioButtonRole,
                         (__bridge id)kAXPopUpButtonRole, (__bridge id)kAXMenuButtonRole, (__bridge id)kAXMenuItemRole];
    BOOL link = NO;
    for (NSArray *part in parts) {
        if (CFEqual((__bridge CFTypeRef)part[0], (__bridge CFTypeRef)text)) return NO;
        if ([buttons containsObject:part[1]]) return YES;
        link |= [part[1] isEqual:@"AXLink"];
    }
    return link;
}

static void askApplication(ErhaiOskLook *look, pid_t under, NSArray *parts) {
    id everything = CFBridgingRelease(AXUIElementCreateSystemWide());
    AXUIElementSetMessagingTimeout((__bridge AXUIElementRef)everything, (float)kNextField);
    id text = attributeOf(everything, kAXFocusedUIElementAttribute, AXUIElementGetTypeID());
    if (!text) return;
    if (hasRole(text, @[@"AXWebArea"])) look->focus = ERHAI_OSK_PAGE;
    if (!hasRole(text, @[(__bridge id)kAXTextFieldRole, (__bridge id)kAXTextAreaRole, (__bridge id)kAXComboBoxRole])) return;
    look->focus = ERHAI_OSK_FIELD;
    CGRect box = boxOf(text);
    look->box = (ErhaiOskRect){box.origin.x, box.origin.y, box.size.width, box.size.height};
    if (!CGRectContainsPoint(CGRectInset(box, -ERHAI_OSK_TARGET / 2, -ERHAI_OSK_TARGET / 2), CGPointMake(look->x, look->y))) return;
    for (id part = text; (part = attributeOf(part, kAXParentAttribute, AXUIElementGetTypeID()));)
        if (hasRole(part, @[(__bridge id)kAXScrollAreaRole])) box = CGRectIntersection(box, boxOf(part));
    look->box = (ErhaiOskRect){box.origin.x, box.origin.y, box.size.width, box.size.height};
    // Web content is another process's in the application's window.
    CGWindowID own = kCGNullWindowID;
    _AXUIElementGetWindow((__bridge AXUIElementRef)(attributeOf(text, kAXWindowAttribute, AXUIElementGetTypeID()) ?: text), &own);
    look->here = own == kCGNullWindowID || ownerOf(own) == under;
    look->covered = onButton(parts, text);
}

@interface KeyView : NSView
@property TouchPart part;
- (void)touches:(NSEvent *)event;
- (void)forgetFingers;
@end

@interface KeyTouches : NSGestureRecognizer
@end

@interface TouchKeyboardController : IMKInputController
@end

@interface Keyboard : NSObject <CAAnimationDelegate>
@property (readonly) BOOL showsPad;
- (void)pressPad:(PadPart)part at:(NSTimeInterval)time;
- (void)liftPad:(PadPart)part at:(NSTimeInterval)time;
- (void)movePad:(NSSize)way at:(NSTimeInterval)time;
- (BOOL)isHeld:(PadPart)part;
- (void)press:(unsigned)key at:(NSTimeInterval)time;
- (void)lift:(unsigned)key at:(NSTimeInterval)time;
- (void)enter:(TouchKeyboardController *)controller;
- (void)leave:(TouchKeyboardController *)controller;
- (BOOL)isOn:(unsigned)key;
- (NSString *)legend:(unsigned)key;
@end

static Keyboard *keyboard;

@implementation TouchKeyboardController
- (void)activateServer:(id)sender {
    (void)sender;
    [keyboard enter:self];
}

- (void)deactivateServer:(id)sender {
    (void)sender;
    [keyboard leave:self];
}
@end

// AppKit gives a finger to gesture recognizers only, and to a view without one the clicks it makes of it.
@implementation KeyTouches
- (void)touchesBeganWithEvent:(NSEvent *)event {
    [(KeyView *)self.view touches:event];
    if (self.state == NSGestureRecognizerStatePossible) self.state = NSGestureRecognizerStateBegan;
}

- (void)touchesMovedWithEvent:(NSEvent *)event {
    [(KeyView *)self.view touches:event];
}

- (void)touchesEndedWithEvent:(NSEvent *)event {
    [(KeyView *)self.view touches:event];
    if (![event touchesMatchingPhase:NSTouchPhaseTouching inView:self.view].count) self.state = NSGestureRecognizerStateEnded;
}

- (void)touchesCancelledWithEvent:(NSEvent *)event {
    [self touchesEndedWithEvent:event];
}
@end

@implementation KeyView {
    NSMutableDictionary<id<NSCopying>, NSNumber *> *fingers;  // the key under each, or the part of the trackpad
    NSMutableDictionary<id<NSCopying>, NSValue *> *places;    // of those on its surface, the last one
    NSEvent *seen;
}

- (instancetype)initWithFrame:(NSRect)frame {
    self = [super initWithFrame:frame];
    fingers = [NSMutableDictionary new];
    places = [NSMutableDictionary new];
    self.wantsLayer = YES;
    KeyTouches *touches = [[KeyTouches alloc] initWithTarget:nil action:nil];
    touches.allowedTouchTypes = NSTouchTypeMaskDirect;
    [self addGestureRecognizer:touches];
    self.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
    return self;
}

- (BOOL)isFlipped {
    return YES;
}

- (void)forgetFingers {
    [fingers removeAllObjects];
    [places removeAllObjects];
}

- (void)lift:(id<NSCopying>)finger at:(NSTimeInterval)time {
    NSNumber *key = fingers[finger];
    if (!key) return;
    [fingers removeObjectForKey:finger];
    [places removeObjectForKey:finger];
    if (keyboard.showsPad) [keyboard liftPad:key.unsignedIntValue at:time];
    else [keyboard lift:key.unsignedIntValue at:time];
}

- (PadPart)padAt:(NSPoint)p {
    return pad_hit((float)p.x, (float)p.y, (float)self.bounds.size.width, (float)self.bounds.size.height);
}

- (void)press:(id<NSCopying>)finger point:(NSPoint)p at:(NSTimeInterval)time {
    [self lift:finger at:time];
    if (keyboard.showsPad) {
        const PadPart part = [self padAt:p];
        if (part == kPadParts) return;
        fingers[finger] = @(part);
        if (part == kPadSurface) places[finger] = @(p);
        [keyboard pressPad:part at:time];
        return;
    }
    const NSSize size = self.bounds.size;
    const unsigned key = touch_hit((float)p.x, (float)p.y, self.part, (float)size.width, (float)size.height);
    if (key == kTouchKeyCount) return;
    fingers[finger] = @(key);
    [keyboard press:key at:time];
}

// One event can carry a finger that lifts and one that lands, and then comes twice.
- (void)touches:(NSEvent *)event {
    if (event == seen) return;
    seen = event;
    for (NSTouch *t in [event touchesMatchingPhase:NSTouchPhaseEnded | NSTouchPhaseCancelled inView:self])
        [self lift:(id<NSCopying>)t.identity at:event.timestamp];
    for (NSTouch *t in places.count ? [event touchesMatchingPhase:NSTouchPhaseMoved inView:self] : nil) {
        NSValue *before = places[(id<NSCopying>)t.identity];
        if (!before) continue;
        const NSPoint p = [t locationInView:self];
        places[(id<NSCopying>)t.identity] = @(p);
        [keyboard movePad:NSMakeSize(p.x - before.pointValue.x, p.y - before.pointValue.y) at:event.timestamp];
    }
    for (NSTouch *t in [event touchesMatchingPhase:NSTouchPhaseBegan inView:self])
        [self press:(id<NSCopying>)t.identity point:[t locationInView:self] at:event.timestamp];
}

- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    (void)event;
    return YES;
}

// A pen comes as a mouse, and a mouse may type as well.
- (void)mouseDown:(NSEvent *)event {
    const NSPoint p = [self convertPoint:event.locationInWindow fromView:nil];
    // The pointer may be over the trackpad that moves it, and would press the button it is clicked with.
    if (keyboard.showsPad && [self padAt:p] < kPadKeys) return;
    [self press:@"mouse" point:p at:event.timestamp];
}

- (void)mouseUp:(NSEvent *)event {
    [self lift:@"mouse" at:event.timestamp];
}

// The cap of a key in its CELL, and on it a text or the system's SYMBOL of that name.
- (void)drawCap:(NSRect)cell on:(BOOL)on legend:(NSString *)legend size:(CGFloat)size symbol:(BOOL)symbol {
    const CGFloat unit = self.bounds.size.height / kTouchRows;
    const NSRect cap = NSInsetRect(cell, unit * 0.05, unit * 0.05);
    [on ? NSColor.controlAccentColor : NSColor.controlColor setFill];
    [[NSBezierPath bezierPathWithRoundedRect:cap xRadius:unit * 0.12 yRadius:unit * 0.12] fill];
    if (!legend) return;

    NSColor *ink = on ? NSColor.alternateSelectedControlTextColor : NSColor.controlTextColor;
    if (symbol) {
        NSImageSymbolConfiguration *look = [[NSImageSymbolConfiguration configurationWithPointSize:unit * size weight:NSFontWeightRegular]
            configurationByApplyingConfiguration:[NSImageSymbolConfiguration configurationWithHierarchicalColor:ink]];
        NSImage *image = [[NSImage imageWithSystemSymbolName:legend accessibilityDescription:nil] imageWithSymbolConfiguration:look];
        const NSSize extent = image.size;
        [image drawInRect:NSMakeRect(NSMidX(cap) - extent.width / 2, NSMidY(cap) - extent.height / 2, extent.width, extent.height)
                 fromRect:NSZeroRect operation:NSCompositingOperationSourceOver fraction:1 respectFlipped:YES hints:nil];
    } else {
        NSDictionary *look = @{NSFontAttributeName: [NSFont systemFontOfSize:unit * size], NSForegroundColorAttributeName: ink};
        const NSSize extent = [legend sizeWithAttributes:look];
        [legend drawAtPoint:NSMakePoint(NSMidX(cap) - extent.width / 2, NSMidY(cap) - extent.height / 2) withAttributes:look];
    }
}

- (void)drawRect:(NSRect)dirty {
    const float width = (float)self.bounds.size.width, height = (float)self.bounds.size.height;
    [NSColor.unemphasizedSelectedContentBackgroundColor setFill];
    NSRectFill(dirty);
    if (keyboard.showsPad) {
        for (unsigned part = 0; part < kPadParts; ++part) {
            const TouchRect r = pad_rect(part, width, height);
            NSString *legend = part == kPadKeys ? @"keyboard" : part == kPadHide ? @"keyboard.chevron.compact.down" : nil;
            [self drawCap:NSMakeRect(r.x, r.y, r.w, r.h) on:[keyboard isHeld:part] legend:legend size:0.24 symbol:YES];
        }
        return;
    }
    for (unsigned key = 0; key < kTouchKeyCount; ++key) {
        const TouchRect r = touch_rect(key, self.part, width, height);
        const NSRect cell = NSMakeRect(r.x, r.y, r.w, r.h);
        if (!NSIntersectsRect(cell, dirty)) continue;  // nor one without width, the other half's
        [self drawCap:cell on:[keyboard isOn:key]
               legend:kTouchKeys[key].usage == kTouchSpace ? nil : [keyboard legend:key]
                 size:kTouchKeys[key].name ? 0.24 : 0.4 symbol:touch_is_symbol(key)];
    }
}
@end

// AppKit looks for a new text field after an event of the application's queue, and what a finger does never passes through that:
// a web page, one view with many fields, would keep the focus change to itself until the next key. An event without a meaning, the
// one a script launches a running application with, makes AppKit look.
static void nudgeApplication(void) {
    const pid_t front = NSWorkspace.sharedWorkspace.frontmostApplication.processIdentifier;
    NSAppleEventDescriptor *nothing = [NSAppleEventDescriptor
        appleEventWithEventClass:kASAppleScriptSuite eventID:kASLaunchEvent
                targetDescriptor:[NSAppleEventDescriptor descriptorWithProcessIdentifier:front]
                        returnID:kAutoGenerateReturnID transactionID:kAnyTransactionID];
    [nothing sendEventWithOptions:NSAppleEventSendNoReply | NSAppleEventSendNeverInteract timeout:0 error:nil];
}

static NSTimeInterval uptime(void) {
    return NSProcessInfo.processInfo.systemUptime;
}

static void after(NSTimeInterval seconds, dispatch_block_t block) {
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(seconds * NSEC_PER_SEC)), dispatch_get_main_queue(), block);
}

static ErhaiOskRect caretOf(TouchKeyboardController *controller) {
    NSRect line = NSZeroRect;
    [(id<IMKTextInput>)controller.client attributesForCharacterIndex:0 lineHeightRectangle:&line];
    return (ErhaiOskRect){NSMinX(line), topOf(NSMaxY(line)), NSWidth(line), NSHeight(line)};
}

@implementation Keyboard {
    IMKServer *server;
    IOHIDUserDeviceRef device, mouse;
    id fingers, pens;  // the monitors of presses in other applications
    int modeToken, seenToken;
    TouchState state;
    PadState pad;
    NSTimeInterval since[kTouchKeyCount];
    BOOL capsLock;
    NSArray<NSString *> *legends;

    NSStatusItem *item;
    // The whole keyboard or its left half, and the right half.
    NSArray<NSPanel *> *panels;
    NSArray<KeyView *> *views;
    BOOL split;  // wanted; in portrait it is whole all the same
    BOOL shown, atTop;

    ErhaiOskRise rise;
    NSTimeInterval lastKey;  // when one was last typed here, or its icon pressed, in the system's uptime
    NSTimer *typing;
    // Of the clients that have the focus, the last one to get it last. There can be two: the panel that offers a password comes beside
    // the password's field, and the next client before the last one leaves. Weak: one that dies with its application does not leave,
    // but the server lets go of it.
    NSPointerArray *entered;
    ErhaiOskRect typed;  // where the text is, empty when nothing tells

    // The last finger, or the pen: how to read it, and what there was when it came down.
    Contact (^contact)(void), press;
    NSTimeInterval pressed;
    pid_t under;  // whose window was in front there
    __weak TouchKeyboardController *textBefore;
    ErhaiOskRect caretBefore;
    dispatch_queue_t applications;  // where they are asked
    NSArray *partsBelow;            // there: what the finger came down on
}

- (instancetype)init {
    self = [super init];
    const BOOL desktop = getuid() != 0;  // launchd runs the login window's as root
    entered = [NSPointerArray weakObjectsPointerArray];
    lastKey = uptime();
    applications = dispatch_queue_create(TOUCH_KEYBOARD_ID ".applications", DISPATCH_QUEUE_SERIAL);
    if (desktop) {
        server = [[IMKServer alloc] initWithName:@TOUCH_KEYBOARD_ID "_Connection" bundleIdentifier:@TOUCH_KEYBOARD_ID];
        const OSStatus error = selectAsInputMethod();
        if (error) {
            // Without a device erhai-osk takes the system's keyboard, and launchd tries again.
            NSLog(@"not an input method: %d", (int)error);
            exit(1);
        }
    }
    [self publish];
    panels = @[[self newPanel], [self newPanel]];
    views = @[panels[0].contentView.subviews[0], panels[1].contentView.subviews[0]];
    putAboveLockScreen(panels);
    split = [NSUserDefaults.standardUserDefaults boolForKey:@"split"];

    if (desktop) {
        NSString *name = [NSBundle.mainBundle objectForInfoDictionaryKey:@"CFBundleDisplayName"];
        item = [NSStatusBar.systemStatusBar statusItemWithLength:NSSquareStatusItemLength];
        item.button.image = [NSImage imageWithSystemSymbolName:@"keyboard" accessibilityDescription:name];
        item.button.toolTip = name;
        item.button.target = self;
        item.button.action = @selector(toggle);
    }

    [NSNotificationCenter.defaultCenter addObserver:self selector:@selector(screenChanged)
                                               name:NSApplicationDidChangeScreenParametersNotification object:nil];
    NSNotificationCenter *workspace = NSWorkspace.sharedWorkspace.notificationCenter;
    [workspace addObserver:self selector:@selector(letGo) name:NSWorkspaceWillSleepNotification object:nil];
    [workspace addObserver:self selector:@selector(letGo) name:NSWorkspaceSessionDidResignActiveNotification object:nil];
    [workspace addObserver:self selector:@selector(screenChanged) name:NSWorkspaceScreensDidWakeNotification object:nil];
    // AppKit holds these back from an application that is not active, and this one never is.
    [NSDistributedNotificationCenter.defaultCenter addObserver:self selector:@selector(relabel)
                                                          name:(__bridge NSString *)kTISNotifySelectedKeyboardInputSourceChanged object:nil
                                            suspensionBehavior:NSNotificationSuspensionBehaviorDeliverImmediately];
    [self relabel];
    fingers = [NSEvent addBackgroundTouchMonitorWithHandler:^{ [self touchedElsewhere:^{ return touchScreenContact(); }]; }];
    // A pen comes as a mouse, and selects where a finger scrolls: how far it goes does not matter.
    pens = [NSEvent addGlobalMonitorForEventsMatchingMask:NSEventMaskLeftMouseDown handler:^(NSEvent *event) {
        if (event.subtype != NSEventSubtypeTabletPoint) return;
        const CGPoint at = CGEventGetLocation(event.CGEvent);
        [self touchedElsewhere:^{ return (Contact){1, (NSEvent.pressedMouseButtons & 1) != 0, at.x, at.y}; }];
    }];
    if (desktop) watchScreenshotKeys(^{ [self takeScreenshot]; });
    notify_register_check([NSString stringWithFormat:@ERHAI_OSK_SEEN_FORMAT, getuid()].UTF8String, &seenToken);
    notify_register_dispatch([NSString stringWithFormat:@ERHAI_OSK_MODE_FORMAT, getuid()].UTF8String, &modeToken, dispatch_get_main_queue(), ^(int token) {
        (void)token;
        [self readMode];
    });
    [self readMode];
    return self;
}


- (NSPanel *)newPanel {
    NSPanel *panel = [[NSPanel alloc] initWithContentRect:NSZeroRect styleMask:NSWindowStyleMaskBorderless | NSWindowStyleMaskNonactivatingPanel
                                                  backing:NSBackingStoreBuffered defer:NO];
    panel.level = kCGAssistiveTechHighWindowLevel;
    panel.collectionBehavior = NSWindowCollectionBehaviorCanJoinAllSpaces | NSWindowCollectionBehaviorFullScreenAuxiliary |
                               NSWindowCollectionBehaviorStationary | NSWindowCollectionBehaviorIgnoresCycle;
    panel.hidesOnDeactivate = NO;
    panel.canBecomeVisibleWithoutLogin = YES;
    panel.animationBehavior = NSWindowAnimationBehaviorNone;
    panel.opaque = NO;
    panel.backgroundColor = NSColor.clearColor;
    panel.contentView.wantsLayer = YES;
    [panel.contentView addSubview:[[KeyView alloc] initWithFrame:panel.contentView.bounds]];
    return panel;
}

#pragma mark Keys

- (void)publish {
    NSDictionary *properties = @{
        @kIOHIDReportDescriptorKey: [NSData dataWithBytes:kTouchDescriptor length:sizeof(kTouchDescriptor)],
        @kIOHIDProductKey: @TOUCH_KEYBOARD_PRODUCT,
        // Every login session has a keyboard, and all of them see each other's.
        @kIOHIDSerialNumberKey: @(getuid()).stringValue,
        @kIOHIDBuiltInKey: @YES,
        // IOHIDEventDriver::parseKeyboardElement takes the Globe key only from a keyboard with this property.
        @"AppleVendorSupported": @YES,
    };
    device = IOHIDUserDeviceCreateWithProperties(NULL, (__bridge CFDictionaryRef)properties, IOHIDUserDeviceOptionsCreateOnActivate);
    if (!device) {
        NSLog(@"the system refused the HID keyboard");
        exit(1);
    }
    IOHIDUserDeviceRegisterSetReportBlock(device, ^(IOHIDReportType type, uint32_t identifier, const uint8_t *report, CFIndex length) {
        (void)type, (void)identifier;
        const BOOL lit = length > 0 && report[0] & 1;
        dispatch_async(dispatch_get_main_queue(), ^{
            self->capsLock = lit;
            [self relabel];
        });
        return kIOReturnSuccess;
    });
    // Not the main queue: the system waits for the answer to a report, and the main thread may be waiting for an application.
    IOHIDUserDeviceSetDispatchQueue(device, dispatch_queue_create(TOUCH_KEYBOARD_ID, DISPATCH_QUEUE_SERIAL));
    IOHIDUserDeviceActivate(device);
}

- (void)publishMouse {
    NSDictionary *properties = @{
        @kIOHIDReportDescriptorKey: [NSData dataWithBytes:kPadDescriptor length:sizeof(kPadDescriptor)],
        @kIOHIDProductKey: @"ErhaiTouchPad",
        @kIOHIDBuiltInKey: @YES,
    };
    mouse = IOHIDUserDeviceCreateWithProperties(NULL, (__bridge CFDictionaryRef)properties, IOHIDUserDeviceOptionsCreateOnActivate);
    if (!mouse) {
        NSLog(@"the system refused the HID mouse");
        return;
    }
    IOHIDUserDeviceSetDispatchQueue(mouse, dispatch_queue_create(TOUCH_KEYBOARD_ID ".mouse", DISPATCH_QUEUE_SERIAL));
    IOHIDUserDeviceActivate(mouse);
}

- (void)send:(const TouchReport *)reports count:(unsigned)count {
    for (unsigned i = 0; i < count; ++i)
        IOHIDUserDeviceHandleReportWithTimeStamp(device, mach_absolute_time(), (const uint8_t *)&reports[i], sizeof(TouchReport));
    if (count) lastKey = uptime();
}

- (void)send:(TouchReports)out {
    [self send:out.report count:out.count];
}

- (void)press:(unsigned)key at:(NSTimeInterval)time {
    since[key] = time;
    if (kTouchKeys[key].usage == kTouchHide || kTouchKeys[key].usage == kTouchPad) return;
    const uint8_t before = state.now.modifiers;
    [self send:touch_down(&state, key)];
    [self redraw:key from:before];
}

- (void)lift:(unsigned)key at:(NSTimeInterval)time {
    const NSTimeInterval held = time - since[key];
    // The time after which AppKit's press gesture takes a press for more than a click.
    const BOOL tapped = held < NSEvent.doubleClickInterval;
    if (kTouchKeys[key].usage == kTouchHide) {
        if (tapped) {
            erhai_osk_put(&rise, false, false);
        } else {
            split = !split;
            [NSUserDefaults.standardUserDefaults setBool:split forKey:@"split"];
            [self letGo];
        }
        [self settle];
        [self answer];
        return;
    }
    if (kTouchKeys[key].usage == kTouchPad) {
        [self showPad:YES];
        return;
    }
    if (kTouchKeys[key].usage == kTouchCapsLock && held < kCapsLockHold)
        after(kCapsLockHold - held, ^{ [self up:key tapped:tapped]; });
    else
        [self up:key tapped:tapped];
}

- (void)up:(unsigned)key tapped:(BOOL)tapped {
    const uint8_t before = state.now.modifiers;
    [self send:touch_up(&state, key, tapped)];
    [self redraw:key from:before];
}

- (void)showPad:(BOOL)shows {
    if (!mouse) [self publishMouse];
    if (!mouse) return;
    _showsPad = shows;
    [self letGo];
    // What is clicked with it may take the focus from the text: that lowers only the keys.
    erhai_osk_put(&rise, true, !shows && self.textClient != nil);
    [self settle];
}

- (void)click:(uint8_t)buttons move:(PadSteps)steps {
    const PadReport report = {buttons, steps.x, steps.y};
    IOHIDUserDeviceHandleReportWithTimeStamp(mouse, mach_absolute_time(), (const uint8_t *)&report, sizeof(report));
}

- (void)pressPad:(PadPart)part at:(NSTimeInterval)time {
    pad_down(&pad, part, time);
    if (!pad_button(part)) return;
    [self click:pad.held move:(PadSteps){0, 0}];
    views[0].needsDisplay = YES;
}

- (void)liftPad:(PadPart)part at:(NSTimeInterval)time {
    const uint8_t tapped = pad_up(&pad, part, time);
    if (tapped) [self click:pad.held | tapped move:(PadSteps){0, 0}];
    if (tapped || pad_button(part)) [self click:pad.held move:(PadSteps){0, 0}];
    if (pad_button(part)) views[0].needsDisplay = YES;
    if (part == kPadKeys) [self showPad:NO];
    if (part != kPadHide) return;
    erhai_osk_put(&rise, false, false);
    [self settle];
    [self answer];
}

- (void)movePad:(NSSize)way at:(NSTimeInterval)time {
    pad_move(&pad, (float)way.width, (float)way.height, time);
    const PadSteps one = pad_take(&pad, 1, kPadCounts), two = pad_take(&pad, 2, 1);
    if (one.x || one.y) [self click:pad.held move:one];
    if (!two.x && !two.y) return;
    // By the point, which the wheel of a HID mouse cannot. The content goes with the fingers.
    CGEventRef scroll = CGEventCreateScrollWheelEvent2(NULL, kCGScrollEventUnitPixel, 2, two.y, two.x, 0);
    CGEventPost(kCGHIDEventTap, scroll);
    CFRelease(scroll);
}

- (BOOL)isHeld:(PadPart)part {
    return (pad.held & pad_button(part)) != 0;
}

// As a real keyboard would: what the shortcut does stays the user's to set.
- (void)takeScreenshot {
    NSDictionary *session = CFBridgingRelease(CGSessionCopyCurrentDictionary());
    if (!session || [session[@"CGSSessionScreenIsLocked"] boolValue]) return;  // there they are erhai-osk's
    [self letGo];
    TouchReport reports[4];
    touch_shortcut(0x0a, 0x20, reports);  // left Shift and Command, and 3
    [self send:reports count:4];
}

- (void)letGo {
    for (KeyView *view in views) [view forgetFingers];
    [self send:touch_release(&state)];
    if (pad.held) [self click:0 move:(PadSteps){0, 0}];
    memset(&pad, 0, sizeof(pad));
    [self relabel];
}

- (void)redraw:(unsigned)key from:(uint8_t)modifiers {
    if (modifiers != state.now.modifiers) {
        [self relabel];
        return;
    }
    for (KeyView *view in views) {
        const TouchRect r = touch_rect(key, view.part, (float)view.bounds.size.width, (float)view.bounds.size.height);
        [view setNeedsDisplayInRect:NSMakeRect(r.x, r.y, r.w, r.h)];
    }
}

- (void)relabel {
    const uint8_t down = state.now.modifiers;
    // Bits 1 and 5, 2 and 6: the left and right shift and option.
    legends = legendsWith((down & 0x22 ? shiftKey : 0) | (down & 0x44 ? optionKey : 0) | (capsLock ? alphaLock : 0));
    for (KeyView *view in views) view.needsDisplay = YES;
}

- (BOOL)isOn:(unsigned)key {
    return state.fingers[key] || state.now.modifiers & touch_modifier(key) || (capsLock && kTouchKeys[key].usage == kTouchCapsLock);
}

- (NSString *)legend:(unsigned)key {
    return legends[key];
}

#pragma mark Coming and going

// The system tells how long ago the last key was, but not whose. One of ours that is held repeats.
- (void)heedRealKeyboard {
    if (rise.real || touch_holds(&state)) return;
    if (uptime() - CGEventSourceSecondsSinceLastEventType(kCGEventSourceStateHIDSystemState, kCGEventKeyDown) <= lastKey + kKeyComes) return;
    erhai_osk_typed(&rise);
    [self settle];
}

- (void)touchedElsewhere:(Contact (^)(void))reader {
    [self heedRealKeyboard];
    contact = reader;
    press = contact();
    pressed = uptime();
    erhai_osk_touched(&rise, press.count == 1 && !_showsPad && ![NSUserDefaults.standardUserDefaults boolForKey:@"IconOnly"]);  // the switch in boards/erhai/status-profile.json5
    if (rise.up != shown) [self settle];
    [self answer];
    if (!erhai_osk_by_tap(&rise)) return;
    const unsigned finger = rise.finger;
    if (rise.watched) {
        under = ownerAt(press);
        const Contact down = press;
        dispatch_async(applications, ^{ self->partsBelow = partsAt(down); });
        textBefore = self.textClient;
        caretBefore = caretOf(textBefore);
        for (unsigned i = 0; i < sizeof(kNudges) / sizeof(kNudges[0]); ++i) after(kNudges[i], ^{ nudgeApplication(); });
        for (unsigned i = 0; i < sizeof(kLooks) / sizeof(kLooks[0]); ++i)
            after(kLooks[i], ^{ if (self->rise.finger == finger) [self look]; });
    }
    after(kLooks[sizeof(kLooks) / sizeof(kLooks[0]) - 1], ^{
        erhai_osk_unwatch(&self->rise, finger);
        [self lowerWithoutText];  // a page can drop its focus without a word
    });
}

// The client that what is typed goes to, asked anew each time: what it is changes while it has the focus.
- (TouchKeyboardController *)textClient {
    for (NSUInteger i = entered.count; i--;) {
        TouchKeyboardController *controller = (__bridge id)[entered pointerAtIndex:i];
        if (!controller) continue;
        id<IMKTextInput> client = controller.client;
        // Without a field in the focus the length is INT_MAX. The Finder's icons take text too, to select a file by its name.
        if (client.length != INT_MAX && ![client.validAttributesForMarkedText containsObject:@"__NSUsesFloatingInputWindow"]) return controller;
    }
    return nil;
}

// At what the last finger did.
- (void)look {
    if (!rise.watched || (rise.up && rise.text)) return;
    TouchKeyboardController *text = self.textClient;
    const Contact now = contact();
    NSCursor *pointer = NSCursor.currentSystemCursor, *beam = NSCursor.IBeamCursor;
    const ErhaiOskLook seen = {
        .fingers = now.count,
        .x = press.x,
        .y = press.y,
        .moved = hypot(now.x - press.x, now.y - press.y),
        .after = uptime() - pressed,
        .down = now.down,
        .text = text != nil,
        .same = text && text == textBefore,
        .caret = caretOf(text),
        .before = caretBefore,
        .beam = NSEqualSizes(pointer.image.size, beam.image.size) && NSEqualPoints(pointer.hotSpot, beam.hotSpot),
    };
    const enum ErhaiOskTap tap = erhai_osk_tap(&seen);
    if (tap == ERHAI_OSK_NO_TAP) rise.watched = false;
    if (tap != ERHAI_OSK_TAPS) return;
    const unsigned finger = rise.finger;
    const pid_t owner = under;
    dispatch_async(applications, ^{
        ErhaiOskLook told = seen;
        askApplication(&told, owner, self->partsBelow);
        if (!erhai_osk_in_text(&told)) return;
        dispatch_async(dispatch_get_main_queue(), ^{
            if (self->rise.finger != finger) return;
            erhai_osk_tapped(&self->rise, finger);
            self->typed = told.caret.height > 0 ? told.caret : told.box;
            [self settle];
        });
    });
}

- (void)forget:(TouchKeyboardController *)controller {
    for (NSUInteger i = entered.count; i--;) {
        const void *one = [entered pointerAtIndex:i];
        if (!one || one == (__bridge void *)controller) [entered removePointerAtIndex:i];
    }
}

- (void)enter:(TouchKeyboardController *)controller {
    [self forget:controller];
    [entered addPointer:(__bridge void *)controller];
    // The client is still busy with the focus change it reports.
    dispatch_async(dispatch_get_main_queue(), ^{
        [self look];
        if (self->rise.up) [self follow];
        [self lowerWithoutText];
    });
}

- (void)leave:(TouchKeyboardController *)controller {
    [self forget:controller];
    [self lowerWithoutText];
}

- (void)lowerWithoutText {
    if (!rise.up || !rise.text) return;
    after(kNextField, ^{
        if (self.textClient) return;
        erhai_osk_left(&self->rise);
        [self settle];
    });
}

// Around where the text is now.
- (void)follow {
    typed = caretOf(self.textClient);
    [self settle];
}

- (void)toggle {
    erhai_osk_toggle(&rise, self.textClient != nil);
    lastKey = uptime();
    [self follow];
}

- (void)readMode {
    uint64_t asked = 0;
    notify_get_state(modeToken, &asked);
    erhai_osk_set_mode(&rise, (enum ErhaiOskMode)(asked & ERHAI_OSK_MODE_BITS));
    if (erhai_osk_locked_mode(rise.mode)) _showsPad = NO;  // there is a password to type
    [self screenChanged];
}

- (void)screenChanged {
    [self letGo];
    [self settle];
    // The slide up, and the lock screen's own coming.
    after(1, ^{ [self answer]; });
}

// The window list is in order from the front.
- (BOOL)isBeforeLockScreen {
    for (NSDictionary *window in CFBridgingRelease(CGWindowListCopyWindowInfo(kCGWindowListOptionOnScreenOnly, kCGNullWindowID))) {
        if ([window[(__bridge id)kCGWindowOwnerName] isEqual:@"loginwindow"]) return NO;
        if ([window[(__bridge id)kCGWindowNumber] integerValue] == panels[0].windowNumber) return YES;
    }
    return NO;
}

// To erhai-osk, which takes the system's keyboard for one that does not show.
- (void)answer {
    uint64_t asked = 0;
    notify_get_state(modeToken, &asked);
    const BOOL shows = erhai_osk_locked_mode(rise.mode) && shown && [self isBeforeLockScreen];
    const uint64_t answer = erhai_osk_answer(&rise, asked, shows);
    if (!answer) return;
    notify_set_state(seenToken, answer);
    notify_post([NSString stringWithFormat:@ERHAI_OSK_SEEN_FORMAT, getuid()].UTF8String);
}

- (void)settle {
    NSScreen *screen = builtinScreen();
    const BOOL raise = screen && rise.up;
    if (raise) {
        NSRect place = screen.frame;
        const CGFloat across = place.size.width, tall = place.size.height;
        const BOOL halves = split && !_showsPad && across > tall;
        place.size.height = touch_height((float)(halves ? tall : across), (float)tall);
        // Not over the password, which is in the lower half. The caret may have no width, and then intersects nothing.
        const NSRect text = NSMakeRect(typed.x, topOf(typed.y + typed.height), typed.width, typed.height);
        // The trackpad stays where the keys were: it would go from under the fingers with the focus it moves.
        if (!_showsPad) atTop = erhai_osk_locked_mode(rise.mode) || (typed.height > 0 && NSIntersectsRect(NSInsetRect(text, -1, -1), place));
        if (atTop) place.origin.y = NSMaxY(screen.visibleFrame) - place.size.height;
        views[0].part = halves ? kTouchLeftHalf : kTouchWhole;
        views[1].part = kTouchRightHalf;
        if (halves) place.size.width = tall * kTouchPartQuarters[kTouchLeftHalf] / kTouchRowQuarters;
        [panels[0] setFrame:place display:YES];
        place.size.width = tall * kTouchPartQuarters[kTouchRightHalf] / kTouchRowQuarters;
        place.origin.x = NSMaxX(screen.frame) - place.size.width;
        [panels[1] setFrame:place display:YES];
        if (shown && !halves) [panels[1] orderOut:nil];
        else if (shown) [panels[1] orderFrontRegardless];
    }
    if (raise == shown) return;
    shown = raise;
    [typing invalidate];
    typing = shown ? [NSTimer scheduledTimerWithTimeInterval:kTyping target:self selector:@selector(heedRealKeyboard) userInfo:nil repeats:YES] : nil;

    for (KeyView *view in views) {
        CALayer *layer = view.layer;
        const CGFloat height = view.frame.size.height, below = layer.superlayer.contentsAreFlipped ? height : -height;
        const CGFloat away = atTop ? -below : below;
        CABasicAnimation *slide = [CABasicAnimation animationWithKeyPath:@"transform.translation.y"];
        slide.fromValue = [layer animationForKey:@"slide"] ? [layer.presentationLayer valueForKeyPath:slide.keyPath] : @(shown ? away : 0);
        slide.toValue = @(shown ? 0 : away);
        slide.duration = NSAnimationContext.currentContext.duration;
        slide.timingFunction = [CAMediaTimingFunction functionWithName:kCAMediaTimingFunctionEaseInEaseOut];
        slide.fillMode = kCAFillModeBoth;
        slide.removedOnCompletion = shown;
        slide.delegate = self;
        [layer addAnimation:slide forKey:@"slide"];
        // Before the slide is there, the window would show the keyboard already up.
        if (shown && (view == views[0] || views[0].part == kTouchLeftHalf)) [view.window orderFrontRegardless];
    }
}

- (void)animationDidStop:(CAAnimation *)slide finished:(BOOL)finished {
    (void)finished;
    // Only the slide down stays when it is over.
    if (slide.removedOnCompletion || shown) return;
    for (KeyView *view in views) {
        [view.window orderOut:nil];
        [view.layer removeAnimationForKey:@"slide"];
    }
    _showsPad = NO;
    [self letGo];
}
@end

// Where the running keyboard has its keys, in points from the top left corner of the main display, for a test to touch them. The
// halves are two windows.
static int printLayout(void) {
    CGDirectDisplayID displays[8];
    uint32_t count = 0;
    CGGetActiveDisplayList(8, displays, &count);
    for (uint32_t i = 0; i < count; ++i) {
        const CGRect r = CGDisplayBounds(displays[i]);
        if (!CGDisplayIsBuiltin(displays[i])) continue;
        printf("display %g %g %g %g rotation %g\n", r.origin.x, r.origin.y, r.size.width, r.size.height,
               CGDisplayRotation(displays[i]));
    }
    NSArray *plain = legendsWith(0), *shifted = legendsWith(shiftKey);
    unsigned found = 0;
    CGRect at[2] = {CGRectZero, CGRectZero};
    for (NSDictionary *window in CFBridgingRelease(CGWindowListCopyWindowInfo(kCGWindowListOptionOnScreenOnly, kCGNullWindowID))) {
        const pid_t owner = [window[(__bridge id)kCGWindowOwnerPID] intValue];
        if (found < 2 && [window[(__bridge id)kCGWindowLayer] intValue] == kCGAssistiveTechHighWindowLevel &&
            [[NSRunningApplication runningApplicationWithProcessIdentifier:owner].bundleIdentifier isEqual:@TOUCH_KEYBOARD_ID])
            CGRectMakeWithDictionaryRepresentation((__bridge CFDictionaryRef)window[(__bridge id)kCGWindowBounds], &at[found++]);
    }
    for (unsigned i = 0; i < found; ++i) {
        const TouchPart part = found == 1 ? kTouchWhole : at[i].origin.x < at[1 - i].origin.x ? kTouchLeftHalf : kTouchRightHalf;
        printf("keyboard %g %g %g %g\n", at[i].origin.x, at[i].origin.y, at[i].size.width, at[i].size.height);
        for (unsigned key = 0; key < kTouchKeyCount; ++key) {
            const TouchRect r = touch_rect(key, part, (float)at[i].size.width, (float)at[i].size.height);
            if (!r.w) continue;
            printf("key %#x %.1f %.1f %s %s\n", kTouchKeys[key].usage, at[i].origin.x + r.x + r.w / 2, at[i].origin.y + r.y + r.h / 2,
                   [plain[key] UTF8String], [shifted[key] UTF8String]);
        }
    }
    if (found) return 0;
    puts("keyboard hidden");
    return 1;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc == 2 && !strcmp(argv[1], "--layout")) return printLayout();
        // launchd starts it, and the text input system may have before: the second waits here, to take over when the first ends.
        NSString *lock = [NSTemporaryDirectory() stringByAppendingPathComponent:@TOUCH_KEYBOARD_ID];
        open(lock.fileSystemRepresentation, O_CREAT | O_EXLOCK | O_CLOEXEC, 0600);
        [NSApplication sharedApplication];
        keyboard = [Keyboard new];
        [NSApp run];
    }
}
