// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Pure state machine for erhai-cover's Bluetooth lookup and scan timer.
typedef struct {
    bool attached;
    bool scanning;
    uint64_t generation;
} CoverScan;

typedef struct {
    bool stopScan;
    bool startLook;
    bool startScan;
    uint64_t timerGeneration; // non-zero when caller should schedule afterAScan for this generation
} CoverScanAction;

static inline CoverScanAction coverSetAttached(CoverScan *s, bool attached) {
    CoverScanAction a = {false, false, false, 0};
    if (s->attached == attached) return a;
    s->attached = attached;
    if (!attached) {
        ++s->generation;
        a.stopScan = true;
        s->scanning = false;
        return a;
    }
    a.startLook = true;
    return a;
}

static inline CoverScanAction coverBluetoothChanged(CoverScan *s, bool poweredOn) {
    CoverScanAction a = {false, false, false, 0};
    if (!poweredOn) {
        ++s->generation;
        s->scanning = false;
        return a;
    }
    if (s->attached) a.startLook = true;
    return a;
}

static inline CoverScanAction coverStartKnown(CoverScan *s) {
    CoverScanAction a = {false, false, false, 0};
    if (!s->attached) return a;
    a.stopScan = s->scanning;
    s->scanning = false;
    a.timerGeneration = ++s->generation;
    return a;
}

static inline CoverScanAction coverStartScan(CoverScan *s) {
    CoverScanAction a = {false, false, false, 0};
    if (!s->attached) return a;
    s->scanning = true;
    a.startScan = true;
    a.timerGeneration = ++s->generation;
    return a;
}

static inline CoverScanAction coverTimerFired(CoverScan *s, uint64_t generation) {
    CoverScanAction a = {false, false, false, 0};
    if (generation != s->generation || !s->attached) return a;
    if (s->scanning) {
        s->scanning = false;
        a.stopScan = true;
    } else {
        a.startScan = true;
    }
    return a;
}

static inline CoverScanAction coverDidDiscover(CoverScan *s) {
    CoverScanAction a = {false, false, false, 0};
    ++s->generation;
    if (s->scanning) {
        s->scanning = false;
        a.stopScan = true;
    }
    return a;
}

#ifdef __cplusplus
}
#endif
