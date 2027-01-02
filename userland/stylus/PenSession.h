// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#ifdef __cplusplus
extern "C" {
#endif

// What the tablet tells the pen over Bluetooth, and the scan type the touch controller needs for it.
// The pen's own GATT service; the frames below are the stock system's on its one characteristic (#245, #564).
#define kPenService "18092DBC-2A69-11EC-8D3D-0242AC130003"
#define kPenCommands "18093046-2A69-11EC-8D3D-0242AC130003"
// Device Information Service, Firmware Revision String (Bluetooth SIG assigned numbers).
#define kPenDeviceInformation "180A"
#define kPenFirmwareRevision "2A26"
#define kPenScanTypeChangedNotification "org.erhai.pen.scan-type-changed"

typedef struct {
    uint8_t size, bytes[5];
} PenFrame;

typedef struct {
    unsigned count;
    PenFrame frame[3];
} PenFrames;

static const PenFrame kPenStart = {5, {0x2c, 0x90, 0x01, 0x01, 0x01}};     // send to the screen, at 120 Hz
static const PenFrame kPenLifted = {4, {0x2c, 0x39, 0x01, 0x01}};
static const PenFrame kPenDocked = {4, {0x2c, 0x38, 0x01, 0x01}};
static const PenFrame kPenAskFirmware = {4, {0x2c, 0x06, 0x01, 0x05}};     // the reply adds five bytes

typedef struct {
    bool docked, linked;
    bool rests;             // on the table, says the pen
    int type;               // scan type of this pen, 0 while it is not known
    char firmware[16];
} PenSession;

// An undocked pen advertises its name and nothing else, so names choose what to connect to; kPenService then decides.
static inline bool penIsCandidate(const char *name) {
    static const char *const known[] = {"OnePlus Pencil", "OnePlus Stylo", "OnePlus Pad Go 2 Stylo", "OPPO Pencil", "realme Pencil"};
    for (unsigned i = 0; name && i < sizeof(known) / sizeof(known[0]); ++i)
        if (!strncasecmp(name, known[i], strlen(known[i]))) return true;
    return false;
}

// The stock system's choice by firmware prefix (#567), but for the OPPO Pencil 2 (Type-C), which reports under type 5 only (#1158);
// 0 for text that is no firmware version.
static inline int penTypeForFirmware(const char *v) {
    static const struct { const char *prefix; int type; } types[] = {
        {"4857", 1}, {"4D45.03", 3}, {"5357.01", 4}, {"4D45.04", 5}, {"4D45.05.00.1C", 5}, {"4D45.05", 6}, {"4D45", 2},
    };
    for (unsigned i = 0; i < 4; ++i)
        if (!v || !isxdigit((unsigned char)v[i])) return 0;
    if (v[4] != '.') return 0;
    for (unsigned i = 0; i < sizeof(types) / sizeof(types[0]); ++i)
        if (!strncasecmp(v, types[i].prefix, strlen(types[i].prefix))) return types[i].type;
    return 1;
}

static inline void penAdd(PenFrames *out, PenFrame frame) { out->frame[out->count++] = frame; }

static inline PenFrames penActivate(PenSession *s) {
    PenFrames out;
    out.count = 0;
    if (!s->linked) return out;
    if (s->docked) {
        penAdd(&out, kPenDocked);
    } else {
        penAdd(&out, kPenStart);
        penAdd(&out, kPenLifted);
    }
    return out;
}

// REMEMBERED is the type found on an earlier link to this same pen, 0 for another one.
static inline void penLinked(PenSession *s, int remembered) {
    s->linked = true;
    s->rests = false;
    s->type = remembered;
    s->firmware[0] = '\0';
}

// A link going away changes the screen's in-use signal even if the pen never reports being put down.
static inline bool penUnlink(PenSession *s) {
    const bool linked = s->linked;
    s->linked = false;
    return linked;
}

static inline void penTakeFirmware(PenSession *s, const char *version) {
    const int type = penTypeForFirmware(version);
    if (!type) return;
    s->type = type;
    snprintf(s->firmware, sizeof(s->firmware), "%s", version);
}

// The standard firmware revision was read, or VERSION is NULL. The pen writes without a known type once the user picks one, so
// the commands do not wait for it.
static inline PenFrames penFirmwareRead(PenSession *s, const char *version) {
    penTakeFirmware(s, version);
    PenFrames out = penActivate(s);
    if (!s->firmware[0]) penAdd(&out, kPenAskFirmware);
    return out;
}

static inline PenFrames penDock(PenSession *s, bool docked) {
    s->docked = docked;
    s->rests = false;
    return penActivate(s);
}

// The pen also reports kPenStart with a last byte of 1 when it is picked up and 0 when it rests. That gets no answer: written to
// the pen, the frame that ends in 0 tells it to stop sending to the screen.
static inline void penReceived(PenSession *s, const uint8_t *bytes, size_t size) {
    if (size >= kPenStart.size && !memcmp(bytes, kPenStart.bytes, kPenStart.size - 1)) s->rests = !bytes[kPenStart.size - 1];
    if (size < 9 || memcmp(bytes, kPenAskFirmware.bytes, 4)) return;
    char version[sizeof(s->firmware)];
    snprintf(version, sizeof(version), "%02X%02X.%02X.%02X.%02X", bytes[4], bytes[5], bytes[6], bytes[7], bytes[8]);
    penTakeFirmware(s, version);
}

// CHOICE is the user's: a type, 0 for off, or -1 to go by the pen.
static inline int penScanType(bool docked, int choice, int type) {
    return docked ? 0 : choice >= 0 ? choice : type;
}

static inline bool penInUse(const PenSession *s, int scanType) { return s->linked && !s->rests && scanType > 0; }

#ifdef __cplusplus
}
#endif
