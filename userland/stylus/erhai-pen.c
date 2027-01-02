// SPDX-License-Identifier: BSD-2-Clause-Patent
// The user's choice of scan type, kept in the preferences of ErhaiPen.app, and on one screen how far the pen got.
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <libproc.h>
#include <notify.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include "PenSession.h"

#define APP CFSTR("org.erhai.pen")

static int number(CFTypeRef value, int missing) {
    int v = missing;
    if (value && CFGetTypeID(value) == CFNumberGetTypeID()) CFNumberGetValue(value, kCFNumberIntType, &v);
    if (value && CFGetTypeID(value) == CFBooleanGetTypeID()) v = CFBooleanGetValue(value);
    return v;
}

static int property(io_service_t service, CFStringRef key) {
    CFTypeRef value = IORegistryEntryCreateCFProperty(service, key, NULL, 0);
    const int v = number(value, -1);
    if (value) CFRelease(value);
    return v;
}

static int preference(CFStringRef key, int missing) {
    CFTypeRef value = CFPreferencesCopyAppValue(key, APP);
    const int v = number(value, missing);
    if (value) CFRelease(value);
    return v;
}

static bool docked(void) {
    io_service_t charger = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ErhaiPenCharger"));
    CFDictionaryRef state = IORegistryEntryCreateCFProperty(charger, CFSTR("PenCharger"), NULL, 0);
    const bool attached = state && number(CFDictionaryGetValue(state, CFSTR("Attached")), 0) == 1;
    if (state) CFRelease(state);
    IOObjectRelease(charger);
    return attached;
}

static const char *text(CFDictionaryRef state, CFStringRef key, char *out, size_t size) {
    CFStringRef value = CFDictionaryGetValue(state, key);
    if (!value || !CFStringGetCString(value, out, (CFIndex)size, kCFStringEncodingUTF8) || !out[0]) return "none";
    return out;
}

static void status(io_service_t touch) {
    static const char *const radio[] = {"not used yet", "resetting", "unsupported", "unauthorized", "off", "on"};
    CFDictionaryRef state = CFPreferencesCopyAppValue(CFSTR("State"), APP);
    char a[512], b[512], name[2 * MAXCOMLEN + 1] = "";
    if (state) {
        const unsigned power = (unsigned)number(CFDictionaryGetValue(state, CFSTR("Radio")), 0);
        proc_name(number(CFDictionaryGetValue(state, CFSTR("Process")), 0), name, sizeof(name));
        printf("app        %s\n", strcmp(name, "ErhaiPen") ? "not running, the next four lines are its last" : "running");
        printf("bluetooth  %s\n", power < 6 ? radio[power] : "unknown");
        printf("pen        %s: %s\n", text(state, CFSTR("Name"), a, sizeof(a)), text(state, CFSTR("Stage"), b, sizeof(b)));
        printf("firmware   %s, scan type %d\n", text(state, CFSTR("Firmware"), a, sizeof(a)), preference(CFSTR("PenType"), 0));
        printf("commands   %d acknowledged; last error: %s\n", number(CFDictionaryGetValue(state, CFSTR("Acknowledged")), 0),
               text(state, CFSTR("Error"), a, sizeof(a)));
        CFRelease(state);
    } else {
        puts("app        has not run for this user");
    }
    printf("tablet     pen %s\n", docked() ? "attached, scan off" : "not attached");
    const int choice = preference(CFSTR("ScanType"), -1);
    printf("scan       type %d, chosen by %s; %s%s\n", property(touch, CFSTR("ErhaiPenType")), choice < 0 ? "the pen" : "erhai-pen",
           property(touch, CFSTR("ErhaiPenScanError")) == 1 ? "the last change failed" : "no error",
           property(touch, CFSTR("TouchDisplayAsleep")) == 1 ? ", screen off" : "");
    char line[768] = "";
    size_t size = sizeof(line);
    sysctlbyname("machdep.erhai_touch_native", line, &size, NULL, 0);
    const char *frames = strstr(line, "penframes=");
    printf("frames     %s\n", frames ? frames : "not reported");
}

static int choose(io_service_t touch, int choice) {
    CFNumberRef value = choice < 0 ? NULL : CFNumberCreate(NULL, kCFNumberIntType, &choice);
    CFPreferencesSetAppValue(CFSTR("ScanType"), value, APP);
    if (value) CFRelease(value);
    CFPreferencesAppSynchronize(APP);
    const bool attached = docked();
    const int type = penScanType(attached, choice, preference(CFSTR("PenType"), 0));
    value = CFNumberCreate(NULL, kCFNumberIntType, &type);
    const kern_return_t rc = IORegistryEntrySetCFProperty(touch, CFSTR("ErhaiPenType"), value);
    CFRelease(value);
    if (rc != KERN_SUCCESS) {
        fprintf(stderr, "Pen request failed: 0x%x\n", rc);
        return 1;
    }
    if (!type) IORegistryEntrySetCFProperty(touch, CFSTR("ErhaiPenInUse"), kCFBooleanFalse);
    notify_post(kPenScanTypeChangedNotification);
    if (attached) puts("The pen is attached; this applies once it is lifted.");
    else if (choice < 0 && !type) puts("No pen has told its type yet; this applies once one connects.");
    return 0;
}

int main(int argc, char **argv) {
    const char *verb = argc > 1 ? argv[1] : "";
    int choice = -1;
    if (argc == 3 && !strcmp(verb, "on") && argv[2][0] >= '1' && argv[2][0] <= '6' && !argv[2][1]) {
        choice = argv[2][0] - '0';
    } else if (argc != 2 || (strcmp(verb, "status") && strcmp(verb, "on") && strcmp(verb, "off"))) {
        fprintf(stderr, "Usage: erhai-pen status|on [1-6]|off\n");
        return 2;
    }
    io_service_t touch = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ErhaiTouchHID"));
    if (!touch) {
        fprintf(stderr, "Touch controller unavailable\n");
        return 1;
    }
    int result = 0;
    if (!strcmp(verb, "off")) choice = 0;
    if (strcmp(verb, "status")) result = choose(touch, choice);
    else status(touch);
    IOObjectRelease(touch);
    return result;
}
